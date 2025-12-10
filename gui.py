import asyncio
import threading
import queue
import math
import random
from dataclasses import dataclass
from typing import Optional

import customtkinter as ctk
from tkinter import messagebox

from bleak import BleakClient

# ==========================
# BLE / Protocol Config
# ==========================

DEVICE_ADDRESS = "78:04:73:03:1D:AC"  # your HC-08 MAC
UART_CHAR_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"


# ==========================
# Data model
# ==========================

@dataclass
class Sample:
    t_sec: float
    motor_mA: float
    led_mA: float
    object_present: bool
    overcurrent: bool


# ==========================
# BLE Worker (background)
# ==========================

class BleWorker:
    def __init__(self, address: str, char_uuid: str,
                 sample_queue: queue.Queue, status_queue: queue.Queue):
        self.address = address
        self.char_uuid = char_uuid
        self.sample_queue = sample_queue
        self.status_queue = status_queue
        self._line_buffer = ""
        self._stop_event = threading.Event()

    def stop(self):
        self._stop_event.set()

    def _notification_handler(self, sender: int, data: bytearray):
        chunk = data.decode("utf-8", errors="ignore")
        self._line_buffer += chunk

        while "\n" in self._line_buffer:
            line, self._line_buffer = self._line_buffer.split("\n", 1)
            line = line.strip()
            if not line:
                continue

            # Comment / debug lines from STM32
            if line.startswith("#"):
                self.status_queue.put(line)
                continue

            self._handle_csv_line(line)

    def _handle_csv_line(self, line: str):
        parts = line.split(",")
        if len(parts) != 5:
            # Log but don't die
            self.status_queue.put(f"# Bad CSV: {line}")
            return

        try:
            t_ms        = int(parts[0].strip())
            motor_mA    = float(parts[1].strip())
            led_mA      = float(parts[2].strip())
            object_flag = int(parts[3].strip())
            oc_flag     = int(parts[4].strip())
        except ValueError:
            self.status_queue.put(f"# Parse error: {line}")
            return

        if not math.isfinite(motor_mA):
            motor_mA = 0.0
        if not math.isfinite(led_mA):
            led_mA = 0.0

        sample = Sample(
            t_sec=t_ms / 1000.0,
            motor_mA=motor_mA,
            led_mA=led_mA,
            object_present=(object_flag == 1),
            overcurrent=(oc_flag == 1),
        )
        self.sample_queue.put(sample)

    async def _run_async(self):
        self.status_queue.put("# Connecting to BLE...")
        try:
            async with BleakClient(self.address) as client:
                connected = client.is_connected
                self.status_queue.put(f"# Connected property: {connected}")
                if not connected:
                    self.status_queue.put("# Failed to connect (is_connected False).")
                    return

                self.status_queue.put("# Connected to device.")
                await client.start_notify(self.char_uuid, self._notification_handler)
                self.status_queue.put("# Notifications started.")

                while not self._stop_event.is_set():
                    await asyncio.sleep(0.2)

                self.status_queue.put("# Stopping notifications...")
                try:
                    await client.stop_notify(self.char_uuid)
                except Exception as e:
                    self.status_queue.put(f"# stop_notify error: {e}")

        except Exception as e:
            self.status_queue.put(f"# BLE error: {repr(e)}")

        self.status_queue.put("# BLE worker exiting.")

    def run(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._run_async())
        finally:
            loop.close()


# ==========================
# CustomTkinter GUI
# ==========================

class GateMonitorApp(ctk.CTk):
    def __init__(self):
        super().__init__()

        ctk.set_appearance_mode("dark")
        ctk.set_default_color_theme("dark-blue")

        self.title("Gate Monitor")
        self.geometry("800x550")
        self.resizable(False, False)

        self.sample_queue: queue.Queue[Sample] = queue.Queue()
        self.status_queue: queue.Queue[str] = queue.Queue()
        self.latest_sample: Optional[Sample] = None

        self.ble_worker: Optional[BleWorker] = None
        self.ble_thread: Optional[threading.Thread] = None

        self.demo_enabled = True
        self.demo_time = 0.0

        self._build_ui()

        # Always start BLE, even if demo is on
        self._start_ble()
        self.after(100, self._poll_queues)

        # Start demo overlay (can be disabled with switch)
        self._demo_tick()

    def _build_ui(self):
        # Top: connection status + demo toggle
        top_frame = ctk.CTkFrame(self, corner_radius=10)
        top_frame.pack(side="top", fill="x", padx=8, pady=(8, 4))

        conn_text = ctk.CTkLabel(top_frame, text="Connection:", font=ctk.CTkFont(size=12, weight="bold"))
        conn_text.pack(side="left", padx=(8, 4))

        self.conn_label = ctk.CTkLabel(top_frame, text="Connecting...", text_color="orange")
        self.conn_label.pack(side="left")

        self.demo_switch = ctk.CTkSwitch(
            top_frame,
            text="Demo overlay",
            command=self._toggle_demo
        )
        self.demo_switch.select()  # start in ON state
        self.demo_switch.pack(side="right", padx=8)

        # Center: readings
        center = ctk.CTkFrame(self, corner_radius=10)
        center.pack(side="top", fill="both", expand=True, padx=8, pady=4)

        left = ctk.CTkFrame(center, fg_color="transparent")
        left.pack(side="left", fill="both", expand=True, padx=(8, 4), pady=8)

        font_main = ctk.CTkFont(size=12)

        self.time_var  = ctk.StringVar(value="t = ---.--- s")
        self.motor_var = ctk.StringVar(value="Motor: ---.- mA")
        self.led_var   = ctk.StringVar(value="LED:   ---.- mA")
        self.ir_var    = ctk.StringVar(value="IR: ---")
        self.oc_var    = ctk.StringVar(value="Overcurrent: ---")

        ctk.CTkLabel(left, textvariable=self.time_var,  font=font_main).pack(anchor="w", pady=1)
        ctk.CTkLabel(left, textvariable=self.motor_var, font=font_main).pack(anchor="w", pady=1)
        ctk.CTkLabel(left, textvariable=self.led_var,   font=font_main).pack(anchor="w", pady=1)
        ctk.CTkLabel(left, textvariable=self.ir_var,    font=font_main).pack(anchor="w", pady=1)
        ctk.CTkLabel(left, textvariable=self.oc_var,    font=font_main).pack(anchor="w", pady=1)

        right = ctk.CTkFrame(center, fg_color="transparent")
        right.pack(side="right", fill="both", expand=True, padx=(4, 8), pady=8)

        ctk.CTkLabel(right, text="FAULT STATUS", font=ctk.CTkFont(size=11, weight="bold")).pack(pady=(0, 4))

        self.status_canvas = ctk.CTkCanvas(right, width=75, height=75, highlightthickness=0, bg="#1e1e1e")
        self.status_canvas.pack(pady=4)
        self.status_circle = self.status_canvas.create_oval(10, 10, 70, 70, fill="grey", outline="")

        self.status_text = ctk.CTkLabel(right, text="UNKNOWN", font=ctk.CTkFont(size=12, weight="bold"))
        self.status_text.pack(pady=2)

        # Bottom: small log
        bottom = ctk.CTkFrame(self, corner_radius=10)
        bottom.pack(side="bottom", fill="x", padx=8, pady=(4, 8))

        ctk.CTkLabel(bottom, text="Log:", font=ctk.CTkFont(size=10)).pack(anchor="w", padx=6, pady=(4, 0))

        self.log_box = ctk.CTkTextbox(bottom, height=200, font=ctk.CTkFont(size=9))
        self.log_box.pack(fill="x", padx=6, pady=(2, 4))
        self.log_box.configure(state="disabled")

        self._append_log("# App started. BLE + demo overlay active.")

    # =======================
    # BLE + Queues
    # =======================

    def _start_ble(self):
        self.ble_worker = BleWorker(
            address=DEVICE_ADDRESS,
            char_uuid=UART_CHAR_UUID,
            sample_queue=self.sample_queue,
            status_queue=self.status_queue,
        )
        self.ble_thread = threading.Thread(target=self.ble_worker.run, daemon=True)
        self.ble_thread.start()

    def _poll_queues(self):
        # Status messages
        while not self.status_queue.empty():
            msg = self.status_queue.get_nowait()
            self._append_log(msg)

            if "Connected to device" in msg or "Connected property: True" in msg:
                self.conn_label.configure(text="Connected", text_color="green")
            if "Failed to connect" in msg or "BLE error" in msg:
                self.conn_label.configure(text="Disconnected", text_color="red")

        # Samples
        while not self.sample_queue.empty():
            sample = self.sample_queue.get_nowait()
            self.latest_sample = sample
            # Real data always wins over demo when it arrives
            self._update_display(sample)

        self.after(100, self._poll_queues)

    # =======================
    # Demo / fake data
    # =======================

    def _toggle_demo(self):
        self.demo_enabled = bool(self.demo_switch.get())
        if self.demo_enabled:
            self._append_log("# Demo overlay ENABLED.")
        else:
            self._append_log("# Demo overlay DISABLED.")

    def _demo_tick(self):
        """Periodically generate fake samples if demo is enabled.
        Real BLE samples will overwrite these when they come in."""
        if self.demo_enabled:
            self.demo_time += 0.5
            t = self.demo_time

            motor = 200 + 150 * math.sin(t / 3.0)
            led   = 50 + 40 * math.sin(t / 1.5)

            # Fake IR: present for 4 seconds, clear for 4 seconds
            object_present = (int(t) % 8 < 4)

            # Random short overcurrent spikes
            overcurrent = (random.random() < 0.05)

            demo_sample = Sample(
                t_sec=t,
                motor_mA=motor,
                led_mA=led,
                object_present=object_present,
                overcurrent=overcurrent,
            )

            # Only overwrite display if no very recent real sample OR just for visual fun
            self._update_display(demo_sample)

        self.after(500, self._demo_tick)  # run every 0.5 s

    # =======================
    # UI helpers
    # =======================

    def _append_log(self, line: str):
        self.log_box.configure(state="normal")
        self.log_box.insert("end", line + "\n")
        self.log_box.see("end")
        self.log_box.configure(state="disabled")

    def _update_display(self, s: Sample):
        self.time_var.set(f"t = {s.t_sec:6.2f} s")
        self.motor_var.set(f"Motor: {s.motor_mA:6.1f} mA")
        self.led_var.set(f"LED:   {s.led_mA:6.1f} mA")

        self.ir_var.set("IR: OBJECT" if s.object_present else "IR: CLEAR")
        self.oc_var.set("Overcurrent: YES" if s.overcurrent else "Overcurrent: NO")

        if s.overcurrent:
            color = "red"
            text = "FAULT"
        elif s.object_present:
            color = "yellow"
            text = "CAR"
        else:
            color = "green"
            text = "NORMAL"

        self.status_canvas.itemconfig(self.status_circle, fill=color)
        self.status_text.configure(text=text)

    def on_close(self):
        if messagebox.askokcancel("Quit", "Close gate monitor?"):
            if self.ble_worker:
                self.ble_worker.stop()
            self.destroy()


def main():
    app = GateMonitorApp()
    app.protocol("WM_DELETE_WINDOW", app.on_close)
    app.mainloop()


if __name__ == "__main__":
    main()
