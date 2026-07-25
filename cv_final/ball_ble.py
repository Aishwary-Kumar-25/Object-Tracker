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

CAMERA_URL = "http://10.199.143.114:4747/video"
MODEL_PATH = 'yolov8n.pt'
BLE_NAME = "ESP32_Robot"
CHARACTERISTIC_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8"
TARGET_CLASSES = ["sports ball", "apple", "bottle", "cell phone"]
TARGET_WIDTH = 150
INFER_SIZE = 320

KNOWN_WIDTH_CM = 7.0
FOCAL_LENGTH_PX = 600

BG_DARK = "#121417"
BG_PANEL = "#1c1f24"
ACCENT = "#4f9dff"
GREEN = "#3ddc84"
RED = "#ff5c5c"
YELLOW = "#ffcc4d"
TEXT_MAIN = "#e6e8eb"
TEXT_DIM = "#8b929a"

cmd_queue = queue.Queue()

ble_lock = threading.Lock()
ble_status = "Scanning..."
ble_status_color = "dim"


def set_ble_status(text, color):
    global ble_status, ble_status_color
    with ble_lock:
        ble_status = text
        ble_status_color = color


def get_ble_status():
    with ble_lock:
        return ble_status, ble_status_color


async def ble_async_loop():
    print(f"Scanning for BLE device named '{BLE_NAME}'...")
    set_ble_status("Scanning...", "dim")
    device = await BleakScanner.find_device_by_name(BLE_NAME, timeout=10.0)
    if not device:
        print("BLE Robot not found! Make sure it is powered on.")
        set_ble_status("Not found", "red")
        return
    print(f"Found {device.name}. Connecting...")
    set_ble_status("Connecting...", "yellow")
    try:
        async with BleakClient(device) as client:
            print("BLE Connected Successfully!")
            set_ble_status("Connected", "green")
            while True:
                while not cmd_queue.empty():
                    cmd = cmd_queue.get()
                    try:
                        await client.write_gatt_char(CHARACTERISTIC_UUID, cmd.encode(), response=False)
                    except Exception as e:
                        print(f"BLE Send Error: {e}")
                        set_ble_status("Send error", "red")
                await asyncio.sleep(0.002)
    except Exception as e:
        print(f"BLE Connection Error: {e}")
        set_ble_status("Disconnected", "red")


threading.Thread(target=lambda: asyncio.run(ble_async_loop()), daemon=True).start()

print("Loading YOLO Model...")
model = YOLO(MODEL_PATH)


class FrameGrabber:
    def __init__(self, src):
        self.cap = cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.lock = threading.Lock()
        self.frame = None
        self.running = True
        self.thread = threading.Thread(target=self._update, daemon=True)
        self.thread.start()

    def _update(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                with self.lock:
                    self.frame = frame

    def read(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def release(self):
        self.running = False
        self.thread.join(timeout=1)
        self.cap.release()


grabber = FrameGrabber(CAMERA_URL)


class TrackingDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("Autonomous Ball Tracker")
        self.root.configure(bg=BG_DARK)
        self.root.geometry("1080x760")
        self.root.minsize(920, 680)

        self.is_tracking = False
        self.missed_frames = 0
        self.MAX_MISSED_FRAMES = 5
        self.smooth_errX = 0.0
        self.smooth_errSize = 0.0
        self.alpha = 0.3

        self.last_errX = 1
        self.search_start_time = None
        
        self.fps_counter = 0
        self.fps_last_time = time.time()
        self.fps_value = 0
        self.infer_ms = 0

        self.stat_vars = {}

        self._build_style()
        self._build_ui()

        self.root.after(50, self.update_video)
        self.root.after(300, self.poll_ble_status)

    def _build_style(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass

        style.configure("TCombobox",
                         fieldbackground=BG_PANEL,
                         background=BG_PANEL,
                         foreground=TEXT_MAIN,
                         arrowcolor=TEXT_MAIN,
                         bordercolor=BG_PANEL)
        style.map("TCombobox", fieldbackground=[("readonly", BG_PANEL)])

    def _build_ui(self):
        header = tk.Frame(self.root, bg=BG_DARK)
        header.pack(fill="x", padx=24, pady=(20, 10))

        tk.Label(header, text="AUTONOMOUS BALL TRACKER", font=("Segoe UI", 18, "bold"),
                 bg=BG_DARK, fg=TEXT_MAIN).pack(side="left")

        self.status_dot = tk.Canvas(header, width=14, height=14, bg=BG_DARK, highlightthickness=0)
        self.status_dot.pack(side="right", padx=(0, 8))
        self.status_dot_id = self.status_dot.create_oval(2, 2, 12, 12, fill=TEXT_DIM, outline="")

        self.status_text = tk.Label(header, text="STANDBY", font=("Segoe UI", 11, "bold"),
                                     bg=BG_DARK, fg=TEXT_DIM)
        self.status_text.pack(side="right")

        controls = tk.Frame(self.root, bg=BG_PANEL, bd=0)
        controls.pack(fill="x", padx=24, pady=(0, 16))

        inner = tk.Frame(controls, bg=BG_PANEL)
        inner.pack(fill="x", padx=16, pady=14)

        tk.Label(inner, text="Target", font=("Segoe UI", 10), bg=BG_PANEL, fg=TEXT_DIM).grid(
            row=0, column=0, sticky="w", padx=(0, 10))

        self.target_dropdown = ttk.Combobox(inner, values=TARGET_CLASSES, state="readonly",
                                             font=("Segoe UI", 11), width=16)
        self.target_dropdown.current(0)
        self.target_dropdown.grid(row=0, column=1, sticky="w")
        
        tk.Label(inner, text="Park Dist:", font=("Segoe UI", 10), bg=BG_PANEL, fg=TEXT_DIM).grid(row=0, column=2, padx=(20, 5))
        self.target_width_var = tk.IntVar(value=100) # Default parking size
        self.width_slider = ttk.Scale(inner, from_=60, to_=250, variable=self.target_width_var, orient="horizontal", length=120)
        self.width_slider.grid(row=0, column=3, sticky="w", padx=(0, 20))

        self.start_btn = tk.Button(inner, text="START", bg=GREEN, fg="#0a0a0a",
                                    font=("Segoe UI", 11, "bold"), bd=0, relief="flat",
                                    activebackground="#33c46f", cursor="hand2",
                                    padx=24, pady=8, command=self.toggle_tracking)
        self.start_btn.grid(row=0, column=4, padx=(24, 0))

        self.fps_label = tk.Label(inner, text="FPS: --", font=("Segoe UI", 10),
                                   bg=BG_PANEL, fg=TEXT_DIM)
        self.fps_label.grid(row=0, column=5, padx=(24, 0))

        inner.grid_columnconfigure(4, weight=1)

        telemetry_frame = tk.Frame(self.root, bg=BG_PANEL)
        telemetry_frame.pack(fill="x", padx=24, pady=(0, 16))
        self.telemetry_label = tk.Label(telemetry_frame, text="System idle. Press START to begin tracking.",
                                         font=("Segoe UI", 11), bg=BG_PANEL, fg=TEXT_MAIN,
                                         anchor="w", padx=16, pady=10)
        self.telemetry_label.pack(fill="x")

        body = tk.Frame(self.root, bg=BG_DARK)
        body.pack(fill="both", expand=True, padx=24, pady=(0, 24))

        video_frame = tk.Frame(body, bg=BG_PANEL, bd=0)
        video_frame.pack(side="left", fill="both", expand=True)

        self.video_label = tk.Label(video_frame, bg="#000000")
        self.video_label.pack(fill="both", expand=True, padx=10, pady=10)

        stats_frame = tk.Frame(body, bg=BG_DARK, width=260)
        stats_frame.pack(side="right", fill="y", padx=(16, 0))
        stats_frame.pack_propagate(False)

        self._build_stats_panel(stats_frame)

    def _stats_section(self, parent, title):
        card = tk.Frame(parent, bg=BG_PANEL)
        card.pack(fill="x", pady=(0, 12))
        tk.Label(card, text=title, font=("Segoe UI", 10, "bold"), bg=BG_PANEL, fg=ACCENT,
                 anchor="w", padx=14).pack(fill="x", pady=(10, 4))
        return card

    def _stat_row(self, card, key, label):
        row = tk.Frame(card, bg=BG_PANEL)
        row.pack(fill="x", padx=14, pady=2)
        tk.Label(row, text=label, font=("Segoe UI", 9), bg=BG_PANEL, fg=TEXT_DIM,
                 anchor="w", width=11).pack(side="left")
        value_label = tk.Label(row, text="--", font=("Segoe UI", 9, "bold"), bg=BG_PANEL, fg=TEXT_MAIN,
                                anchor="w")
        value_label.pack(side="left", fill="x", expand=True)
        self.stat_vars[key] = value_label

    def _build_stats_panel(self, parent):
        det_card = self._stats_section(parent, "DETECTION")
        self._stat_row(det_card, "confidence", "Confidence")
        self._stat_row(det_card, "box", "Box (x1,y1,x2,y2)")
        self._stat_row(det_card, "width_px", "Width (px)")
        self._stat_row(det_card, "distance", "Est. distance")
        tk.Frame(det_card, bg=BG_PANEL, height=8).pack()

        sys_card = self._stats_section(parent, "SYSTEM")
        self._stat_row(sys_card, "ble", "BLE link")
        self._stat_row(sys_card, "infer_ms", "Inference")
        self._stat_row(sys_card, "resolution", "Resolution")
        self._stat_row(sys_card, "fps_full", "FPS")
        tk.Frame(sys_card, bg=BG_PANEL, height=8).pack()

        self.stat_vars["resolution"].config(text="640x480")

    def _set_status(self, text, color):
        self.status_text.config(text=text, fg=color)
        self.status_dot.itemconfig(self.status_dot_id, fill=color)

    def toggle_tracking(self):
        self.is_tracking = not self.is_tracking
        if self.is_tracking:
            self.start_btn.config(text="STOP", bg=RED, activebackground="#e04b4b")
            self._set_status("TRACKING", GREEN)
            self.search_start_time = None  
            self.missed_frames = 0            
            self.send_ble_command('<START>')
        else:
            self.start_btn.config(text="START", bg=GREEN, activebackground="#33c46f")
            self._set_status("STANDBY", TEXT_DIM)
            self.send_ble_command('<STOP>')
            self.telemetry_label.config(text="System idle. Motors stopped.")

    def send_ble_command(self, command_str):
        cmd_queue.put(command_str)

    def _update_fps(self):
        self.fps_counter += 1
        now = time.time()
        elapsed = now - self.fps_last_time
        if elapsed >= 1.0:
            self.fps_value = self.fps_counter / elapsed
            self.fps_counter = 0
            self.fps_last_time = now
            self.fps_label.config(text=f"FPS: {self.fps_value:.0f}")
            self.stat_vars["fps_full"].config(text=f"{self.fps_value:.0f}")

    def poll_ble_status(self):
        text, color_key = get_ble_status()
        color_map = {"dim": TEXT_DIM, "yellow": YELLOW, "green": GREEN, "red": RED}
        color = color_map.get(color_key, TEXT_DIM)
        self.stat_vars["ble"].config(text=text, fg=color)
        self.root.after(300, self.poll_ble_status)

    def update_video(self):
        frame = grabber.read()
        if frame is not None:
            self._update_fps()
            frame = cv2.resize(frame, (640, 480))
            selected_target_name = self.target_dropdown.get()

            infer_start = time.time()
            results = model(frame, conf=0.4, imgsz=INFER_SIZE, verbose=False)[0]
            self.infer_ms = (time.time() - infer_start) * 1000.0
            self.stat_vars["infer_ms"].config(text=f"{self.infer_ms:.0f} ms")

            target_found = False
            frame_center_x = frame.shape[1] // 2
            best_box = None
            best_conf = 0.0
            max_area = 0

            for box in results.boxes:
                class_id = int(box.cls[0])
                class_name = model.names[class_id]
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                conf = float(box.conf[0])

                if class_name == selected_target_name:
                    area = (x2 - x1) * (y2 - y1)
                    if area > max_area:
                        max_area = area
                        best_box = (x1, y1, x2, y2)
                        best_conf = conf
                else:
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (90, 90, 90), 1)
                    cv2.putText(frame, class_name, (x1, y1 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 90, 90), 1)

            if best_box:
                target_found = True
                x1, y1, x2, y2 = best_box

                obj_center_x = (x1 + x2) // 2
                obj_width = x2 - x1

                cv2.rectangle(frame, (x1, y1), (x2, y2), (79, 220, 132), 2)
                cv2.putText(frame, "TRACKING", (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (79, 220, 132), 2)

                raw_errX = frame_center_x - obj_center_x
                raw_errSize = self.target_width_var.get() - obj_width

                self.smooth_errX = (self.alpha * raw_errX) + ((1.0 - self.alpha) * self.smooth_errX)
                self.smooth_errSize = (self.alpha * raw_errSize) + ((1.0 - self.alpha) * self.smooth_errSize)

                errX = int(self.smooth_errX)
                errSize = int(self.smooth_errSize)

                self.last_errX = 1 if errX >= 0 else -1
                
                self.stat_vars["confidence"].config(text=f"{best_conf * 100:.0f}%")
                self.stat_vars["box"].config(text=f"{x1},{y1},{x2},{y2}")
                self.stat_vars["width_px"].config(text=f"{obj_width}")
                if obj_width > 0:
                    real_widths = {
                        "sports ball": 7.0, 
                        "apple": 7.5, 
                        "bottle": 6.5, 
                        "cell phone": 7.5
                    }
                    # Automatically grabs the correct width based on the dropdown
                    actual_cm = real_widths.get(selected_target_name, 7.0) 
                    
                    dist_cm = (actual_cm * FOCAL_LENGTH_PX) / obj_width
                    self.stat_vars["distance"].config(text=f"~{dist_cm:.0f} cm")
                else:
                    self.stat_vars["distance"].config(text="--")

                if self.is_tracking:
                    self.send_ble_command(f"<{errX},{errSize}>")
                    self.telemetry_label.config(
                        text=f"Tracking {selected_target_name}   |   errX: {errX}   |   errSize: {errSize}")

            if target_found:
                self.missed_frames = 0
                self.search_start_time = None # Reset the stopwatch because we see the ball!
            else:
                self.missed_frames += 1
                self.stat_vars["confidence"].config(text="--")
                self.stat_vars["box"].config(text="--")
                self.stat_vars["width_px"].config(text="--")
                self.stat_vars["distance"].config(text="--")
                
                if self.missed_frames > self.MAX_MISSED_FRAMES and self.is_tracking:
                    
                    # Start the stopwatch the moment we lose the target
                    if self.search_start_time is None:
                        self.search_start_time = time.time()
                    
                    # If 5 seconds pass without seeing the ball, STOP
                    if time.time() - self.search_start_time > 5.0:
                        self.send_ble_command('<999,999>')
                        self._set_status("TARGET LOST", YELLOW)
                        self.telemetry_label.config(text="Target lost. Auto-stopped system.")
                        self.toggle_tracking() # Automatically clicks the UI button to STOP
                    
                    # Otherwise, SPIN to search for it!
                    else:
                        # 80 forces a spin. Positive for left, negative for right.
                        spin_speed = 185 if self.last_errX > 0 else -185
                        
                        # Send fake coordinates: (spin_speed for errX, 0 for errSize so it doesn't move forward)
                        self.send_ble_command(f"<{spin_speed},0>")
                        
                        self._set_status("SEARCHING", YELLOW)
                        self.telemetry_label.config(text="Target lost! Spinning to search...")
                
                elif self.is_tracking:
                    self._set_status("TRACKING", GREEN)

            cv2.line(frame, (frame_center_x, 0), (frame_center_x, frame.shape[0]), (79, 157, 255), 1)

            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img = ImageTk.PhotoImage(image=Image.fromarray(frame_rgb))
            self.video_label.config(image=img)
            self.video_label.image = img

        self.root.after(5, self.update_video)


if __name__ == "__main__":
    root = tk.Tk()
    app = TrackingDashboard(root)

    def on_closing():
        grabber.release()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()