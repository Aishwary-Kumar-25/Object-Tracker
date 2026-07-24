import cv2
import time
import asyncio
import threading
import queue
from bleak import BleakClient, BleakScanner
from ultralytics import YOLO
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageTk

# ==========================================
# 1. SYSTEM CONFIGURATION
# ==========================================
# For zero latency, plug phone into PC via USB and use 0 or 1.
# If you must use Wi-Fi, change this back to 'http://172.23.22.144:4747/video'
CAMERA_URL = 0 

# Use the standard Nano model (It will auto-download if missing!)
MODEL_PATH = 'opencv/yolov8n.pt' 

# The exact UUIDs from the ESP32 code
BLE_NAME = "ESP32_Robot"
CHARACTERISTIC_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8"

# Target classes from the standard COCO dataset
TARGET_CLASSES = ["sports ball", "apple", "bottle", "cell phone"]
TARGET_WIDTH = 150 # The physical width in pixels where the robot should stop

# ==========================================
# 2. BLE BACKGROUND THREAD (QUEUE-BASED)
# ==========================================
cmd_queue = queue.Queue()

async def ble_async_loop():
    print(f"Scanning for BLE device named '{BLE_NAME}'...")
    
    device = await BleakScanner.find_device_by_name(BLE_NAME, timeout=10.0)
    if not device:
        print("BLE Robot not found! Make sure it is powered on.")
        return

    print(f"Found {device.name}. Connecting...")
    
    async with BleakClient(device) as client:
        print("BLE Connected Successfully!")
        while True:
            if not cmd_queue.empty():
                cmd = cmd_queue.get()
                try:
                    # response=False for high-speed streaming without lagging the connection
                    await client.write_gatt_char(CHARACTERISTIC_UUID, cmd.encode(), response=False)
                except Exception as e:
                    print(f"BLE Send Error: {e}")
            
            await asyncio.sleep(0.005) # Check queue every 5ms

# Start the BLE background thread
threading.Thread(target=lambda: asyncio.run(ble_async_loop()), daemon=True).start()

print("Loading YOLO Model...")
model = YOLO(MODEL_PATH)
cap = cv2.VideoCapture(CAMERA_URL)

# ==========================================
# 3. DASHBOARD LOGIC
# ==========================================
class TrackingDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("Autonomous Ball Tracker (BLE)")
        self.is_tracking = False
        
        # --- OPTIMIZATION VARIABLES ---
        self.missed_frames = 0
        self.MAX_MISSED_FRAMES = 5
        
        # --- SHOCK ABSORBER (SMOOTHING) ---
        self.smooth_errX = 0.0
        self.smooth_errSize = 0.0
        self.alpha = 0.3  

        # --- UI LAYOUT ---
        controls = tk.Frame(root)
        controls.pack(pady=10)

        tk.Label(controls, text="Select Target:", font=("Arial", 12)).grid(row=0, column=0, padx=10)
        
        self.target_dropdown = ttk.Combobox(controls, values=TARGET_CLASSES, state="readonly", font=("Arial", 12))
        self.target_dropdown.current(0) 
        self.target_dropdown.grid(row=0, column=1, padx=10)

        self.start_btn = tk.Button(controls, text="START ROBOT", bg="green", fg="white", font=("Arial", 12, "bold"), command=self.toggle_tracking)
        self.start_btn.grid(row=0, column=2, padx=10)

        self.telemetry_label = tk.Label(root, text="System: STANDBY", font=("Arial", 14))
        self.telemetry_label.pack(pady=10)
        
        self.video_label = tk.Label(root)
        self.video_label.pack(pady=10)

        self.root.after(100, self.update_video)

    def toggle_tracking(self):
        self.is_tracking = not self.is_tracking
        if self.is_tracking:
            self.start_btn.config(text="STOP ROBOT", bg="red")
            self.send_ble_command('<START>')
        else:
            self.start_btn.config(text="START ROBOT", bg="green")
            self.send_ble_command('<STOP>')
            self.telemetry_label.config(text="System: STANDBY | Motors Stopped")

    def send_ble_command(self, command_str):
        cmd_queue.put(command_str)

    def update_video(self):
        ret, frame = cap.read()
        if ret:
            # Resize for faster AI processing
            frame = cv2.resize(frame, (640, 480))
            selected_target_name = self.target_dropdown.get()
            
            # AI Inference
            results = model(frame, conf=0.4, verbose=False)[0]
            
            target_found = False
            frame_center_x = frame.shape[1] // 2
            best_box = None
            max_area = 0

            # 1. Gather the largest matching target
            for box in results.boxes:
                class_id = int(box.cls[0])
                class_name = model.names[class_id]
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                
                # We only care about the selected target (e.g., sports ball)
                if class_name == selected_target_name:
                    area = (x2 - x1) * (y2 - y1)
                    if area > max_area:
                        max_area = area
                        best_box = (x1, y1, x2, y2)
                else:
                    # Draw what the AI sees but ignores in red
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 1)
                    cv2.putText(frame, class_name, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)

            # 2. Process the target
            if best_box:
                target_found = True
                x1, y1, x2, y2 = best_box
                
                # New, cleaner math for the ball
                obj_center_x = (x1 + x2) // 2
                obj_width = x2 - x1 
                
                # Draw the tracked ball in green
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(frame, "TRACKING", (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                # 3. Calculate Errors with Shock Absorber
                raw_errX = obj_center_x - frame_center_x
                raw_errSize = obj_width - TARGET_WIDTH

                self.smooth_errX = (self.alpha * raw_errX) + ((1.0 - self.alpha) * self.smooth_errX)
                self.smooth_errSize = (self.alpha * raw_errSize) + ((1.0 - self.alpha) * self.smooth_errSize)

                errX = int(self.smooth_errX)
                errSize = int(self.smooth_errSize)

                # 4. Update UI and send to ESP32
                if self.is_tracking:
                    self.send_ble_command(f"<{errX},{errSize}>")
                    self.telemetry_label.config(text=f"Tracking {selected_target_name} | errX: {errX} | errSize: {errSize}")

            # 5. Handle Missed Frames
            if target_found:
                self.missed_frames = 0
            else:
                self.missed_frames += 1
                if self.missed_frames > self.MAX_MISSED_FRAMES and self.is_tracking:
                    self.send_ble_command('<999,999>')
                    self.telemetry_label.config(text="TARGET LOST! Waiting for timeout...")

            # Draw Center Crosshair
            cv2.line(frame, (frame_center_x, 0), (frame_center_x, frame.shape[0]), (255, 0, 0), 1)

            # Render to Tkinter
            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img = ImageTk.PhotoImage(image=Image.fromarray(frame_rgb))
            self.video_label.config(image=img)
            self.video_label.image = img

        # Run as fast as possible to feed the ESP32 smooth data
        self.root.after(10, self.update_video) 

# ==========================================
# 4. START APPLICATION
# ==========================================
if __name__ == "__main__":
    root = tk.Tk()
    app = TrackingDashboard(root)
    
    def on_closing():
        cap.release()
        root.destroy()
        
    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()