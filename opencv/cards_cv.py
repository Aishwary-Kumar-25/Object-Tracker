import cv2
import serial
import time
from ultralytics import YOLO
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageTk

# ==========================================
# 1. SYSTEM CONFIGURATION (UPDATE THESE!)
# ==========================================
BLUETOOTH_PORT = 'COM5'          # From your Bluetooth settings
CAMERA_URL = 'http://172.23.34.78:4747/video'
MODEL_PATH = 'opencv/best.pt'           # Your trained YOLOv8 model

# The exact names of the cards as defined in your YOLO training data
CARD_CLASSES = ["Ac", "Ad", "As", "Ah",
                "Kc", "Kd", "Ks", "Kh", 
                "Qc", "Qd", "Qs", "Qh", 
                "Jc", "Jd", "Js", "Jh", 
                "10c", "10d", "10s", "10h",
                "9c", "9d", "9s", "9h",
                "8c", "8d", "8s", "8h",
                "7c", "7d", "7s", "7h",
                "6c", "6d", "6s", "6h",
                "5c", "5d", "5s", "5h",
                "4c", "4d", "4s", "4h",
                "3c", "3d", "3s", "3h",
                "2c", "2d", "2s", "2h"
                ] # Add whatever else your model outputs

# Optimal distance tuning
TARGET_WIDTH = 150 # The bounding box width (in pixels) when the card is at the perfect distance

# ==========================================
# 2. INITIALIZE BLUETOOTH & AI
# ==========================================
try:
    esp32 = serial.Serial(BLUETOOTH_PORT, 115200, timeout=1)
    print("Bluetooth Connected!")
except Exception as e:
    print(f"Bluetooth Error: {e}")
    esp32 = None

print("Loading YOLO Model...")
model = YOLO(MODEL_PATH)
cap = cv2.VideoCapture(CAMERA_URL)

# ==========================================
# 3. DASHBOARD LOGIC
# ==========================================
class TrackingDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("Autonomous Tracker Dashboard")
        self.is_tracking = False
        
        self.missed_frames = 0
        self.MAX_MISSED_FRAMES = 5
        
        # --- OPTIMIZATION VARIABLES ---
        self.missed_frames = 0
        self.MAX_MISSED_FRAMES = 5
        
        # --- SHOCK ABSORBER (SMOOTHING) ---
        self.smooth_errX = 0.0
        self.smooth_errSize = 0.0
        self.alpha = 0.3  # 30% new data, 70% old data (Lower = smoother, but slightly slower reaction)
        # --- UI LAYOUT ---
        # Control Panel
        controls = tk.Frame(root)
        controls.pack(pady=10)

        tk.Label(controls, text="Select Target Card:", font=("Arial", 12)).grid(row=0, column=0, padx=10)
        
        self.target_dropdown = ttk.Combobox(controls, values=CARD_CLASSES, state="readonly", font=("Arial", 12))
        self.target_dropdown.current(0) # Set default to first item
        self.target_dropdown.grid(row=0, column=1, padx=10)

        self.start_btn = tk.Button(controls, text="START ROBOT", bg="green", fg="white", font=("Arial", 12, "bold"), command=self.toggle_tracking)
        self.start_btn.grid(row=0, column=2, padx=10)

        self.telemetry_label = tk.Label(root, text="System: STANDBY", font=("Arial", 14))
        self.telemetry_label.pack(pady=10)
        
        # Video Feed
        self.video_label = tk.Label(root)
        self.video_label.pack(pady=10)


        # Start Video Loop AFTER the UI has fully loaded (100ms delay)
        self.root.after(100, self.update_video)

    def toggle_tracking(self):
        self.is_tracking = not self.is_tracking
        if self.is_tracking:
            self.start_btn.config(text="STOP ROBOT", bg="red")
            if esp32: esp32.write(b'<START>')
        else:
            self.start_btn.config(text="START ROBOT", bg="green")
            if esp32: esp32.write(b'<STOP>')
            self.telemetry_label.config(text="System: STANDBY | Motors Stopped")

    def update_video(self):
        ret, frame = cap.read()
        if ret:
            frame = cv2.resize(frame, (640, 480))
            # Get the selected target name from the dropdown
            selected_target_name = self.target_dropdown.get()
            
            # Run YOLO inference
            results = model(frame, conf=0.6, verbose=False)[0]
            
            target_found = False
            frame_center_x = frame.shape[1] // 2
            # --- TARGET GROUPING LOGIC ---
            matching_boxes = []

            # 1. Gather all detections that match our selected card
            for box in results.boxes:
                class_id = int(box.cls[0])
                class_name = model.names[class_id]

                if class_name == selected_target_name:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    matching_boxes.append((x1, y1, x2, y2))

            # 2. Process the detections if we found any
            if len(matching_boxes) > 0:
                target_found = True

                if len(matching_boxes) >= 2:
                    # SCENARIO A: Multiple corners visible
                    # Find the absolute min and max coordinates to wrap the whole card
                    min_x = min([b[0] for b in matching_boxes])
                    min_y = min([b[1] for b in matching_boxes])
                    max_x = max([b[2] for b in matching_boxes])
                    max_y = max([b[3] for b in matching_boxes])

                    obj_center_x = (min_x + max_x) // 2
                    obj_width = max_x - min_x
                    
                    # Draw a large yellow box around the whole card
                    cv2.rectangle(frame, (min_x, min_y), (max_x, max_y), (0, 255, 255), 2)
                    cv2.putText(frame, f"LOCKED (FULL): {selected_target_name}", (min_x, min_y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

                else:
                    # SCENARIO B: Only one corner visible
                    x1, y1, x2, y2 = matching_boxes[0]
                    obj_center_x = (x1 + x2) // 2
                    
                    corner_width = x2 - x1
                    # Multiply the corner width by 4 to simulate the full card width.
                    # (You may need to tweak '4' depending on how large your boxes are!)
                    obj_width = corner_width * 4 

                    # Draw a standard green box around the single corner
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    cv2.putText(frame, f"LOCKED (PARTIAL): {selected_target_name}", (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                # 3. Calculate Errors for the ESP32
                raw_errX = obj_center_x - frame_center_x
                raw_errSize = obj_width - TARGET_WIDTH

                # 4. Apply the Shock Absorber (Low-Pass Filter)
                self.smooth_errX = (self.alpha * raw_errX) + ((1.0 - self.alpha) * self.smooth_errX)
                self.smooth_errSize = (self.alpha * raw_errSize) + ((1.0 - self.alpha) * self.smooth_errSize)

                # Convert back to integers for the ESP32
                errX = int(self.smooth_errX)
                errSize = int(self.smooth_errSize)

                # 4. Transmit to Robot
                if self.is_tracking and esp32:
                    command = f"<{errX},{errSize}>"
                    esp32.write(command.encode())
                    
                if self.is_tracking:
                    self.telemetry_label.config(text=f"Tracking {selected_target_name} | errX: {errX} | errSize: {errSize}")
                    

            # If target wasn't found in this frame
            # --- JITTER & LATENCY OPTIMIZATION ---
            if target_found:
                self.missed_frames = 0 # Reset patience counter
            else:
                self.missed_frames += 1 # Count the missed frame
                
                # Only trigger the search protocol if we missed 5 frames in a row
                if self.missed_frames > self.MAX_MISSED_FRAMES and self.is_tracking:
                    if esp32: esp32.write(b'<999,999>')
                    self.telemetry_label.config(text="TARGET LOST! Waiting for timeout...")
                elif self.is_tracking:
                    # Target flickered, but we are being patient
                    self.telemetry_label.config(text="Target flickering... holding steady.")

            # Draw permanent center crosshair
            cv2.line(frame, (frame_center_x, 0), (frame_center_x, frame.shape[0]), (255, 0, 0), 1)

            # Convert OpenCV image to Tkinter format
            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img = ImageTk.PhotoImage(image=Image.fromarray(frame_rgb))
            self.video_label.config(image=img)
            self.video_label.image = img

        # Run this function again in 15 milliseconds
        self.root.after(15, self.update_video)

# ==========================================
# 4. START APPLICATION
# ==========================================
if __name__ == "__main__":
    root = tk.Tk()
    app = TrackingDashboard(root)
    
    # Handle window close cleanly
    def on_closing():
        if esp32: esp32.close()
        cap.release()
        root.destroy()
        
    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()