#!/usr/bin/env python3
"""
STM32F446RE Modbus PWM 4CH Control GUI
Communicates over USART2 (115200 baud) with the STM32 firmware.

Dependencies:
    pip install pyserial
    (Linux also requires python3-tk: sudo apt install python3-tk)
"""

import os
import queue
import re
import threading
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, simpledialog, ttk

import serial
import serial.tools.list_ports

STAT_RE = re.compile(
    r"STAT\s+SBUS=(\d+)\s+STABLE=(\d+)\s+VALID=(\d+)\s+FAILSAFE=(\d+)\s+TARGET=([\d.]+)\s+CURRENT=([\d.]+)\s+FREQ=([\d.]+)\s+MODE=(\w+)(?:\s+POWER=(\w+))?"
)
CFG_RE = re.compile(
    r"CFG\s+FREQ=([\d.]+)\s+STEP=([\d.]+)\s+INTERVAL=(\d+)\s+DEADBAND=(\d+)\s+MODE=(\w+)\s+MANUAL_DUTY=([\d.]+)(?:\s+MIN_DUTY=([\d.]+)\s+MAX_DUTY=([\d.]+))?(?:\s+POWER=(\w+))?"
)


class PWMControlGUI:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("STM32 Modbus PWM 4CH Controller")
        self.root.geometry("1120x620")
        self.root.minsize(900, 520)

        self.ser: serial.Serial | None = None
        self.rx_queue: queue.Queue[str] = queue.Queue()
        self.stop_event = threading.Event()
        self.reader_thread: threading.Thread | None = None

        self._build_vars()
        self._build_ui()
        self.refresh_ports()

        self.root.after(50, self._poll_rx_queue)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_vars(self) -> None:
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")
        self.conn_status_var = tk.StringVar(value="Disconnected")

        # Live telemetry
        self.sbus_var = tk.StringVar(value="--")
        self.stable_sbus_var = tk.StringVar(value="--")
        self.sbus_link_var = tk.StringVar(value="--")
        self.target_duty_var = tk.StringVar(value="-- %")
        self.current_duty_var = tk.StringVar(value="-- %")
        self.live_freq_var = tk.StringVar(value="-- Hz")
        self.live_mode_var = tk.StringVar(value="--")
        self.live_power_var = tk.StringVar(value="--")
        self.duty_bar_var = tk.DoubleVar(value=0.0)

        # Controls
        self.mode_var = tk.StringVar(value="SBUS")
        self.power_var = tk.StringVar(value="ON")
        self.manual_duty_var = tk.DoubleVar(value=0.0)
        self.manual_duty_entry_var = tk.StringVar(value="0.0")
        self.freq_var = tk.StringVar(value="250.0")
        self.step_var = tk.StringVar(value="5.0")
        self.interval_var = tk.StringVar(value="50")
        self.deadband_var = tk.StringVar(value="10")
        self.min_duty_var = tk.StringVar(value="0.0")
        self.max_duty_var = tk.StringVar(value="100.0")
        self.hide_stat_var = tk.BooleanVar(value=True)

    def _build_ui(self) -> None:
        pad = {"padx": 8, "pady": 5}

        # --- Connection Frame ---
        conn_frame = ttk.LabelFrame(self.root, text="Serial Connection (USART2)")
        conn_frame.pack(fill="x", **pad)

        ttk.Label(conn_frame, text="Port:").pack(side="left", padx=(8, 4), pady=6)
        self.port_combo = ttk.Combobox(
            conn_frame, textvariable=self.port_var, width=22, state="readonly"
        )
        self.port_combo.pack(side="left", padx=4, pady=6)

        ttk.Button(conn_frame, text="Refresh", command=self.refresh_ports).pack(
            side="left", padx=4, pady=6
        )

        ttk.Label(conn_frame, text="Baud:").pack(side="left", padx=(10, 4), pady=6)
        ttk.Entry(conn_frame, textvariable=self.baud_var, width=8).pack(
            side="left", padx=4, pady=6
        )

        self.connect_btn = ttk.Button(
            conn_frame, text="Connect", command=self.toggle_connection
        )
        self.connect_btn.pack(side="left", padx=8, pady=6)

        ttk.Label(conn_frame, textvariable=self.conn_status_var).pack(
            side="right", padx=10, pady=6
        )

        # --- Two-Column Body (Controls Left, Serial Log Right) ---
        body_frame = ttk.Frame(self.root)
        body_frame.pack(fill="both", expand=True, padx=8, pady=(0, 6))
        body_frame.columnconfigure(0, weight=0)
        body_frame.columnconfigure(1, weight=1)
        body_frame.rowconfigure(0, weight=1)

        left_col = ttk.Frame(body_frame)
        left_col.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        right_col = ttk.Frame(body_frame)
        right_col.grid(row=0, column=1, sticky="nsew")

        # --- Live Telemetry Frame ---
        tele_frame = ttk.LabelFrame(left_col, text="Live Telemetry")
        tele_frame.pack(fill="x", pady=(0, 6))

        grid_items = [
            ("SBUS CH3:", self.sbus_var, 0, 0),
            ("Stable CH3:", self.stable_sbus_var, 0, 2),
            ("SBUS Link:", self.sbus_link_var, 0, 4),
            ("Target Duty:", self.target_duty_var, 1, 0),
            ("Current Duty:", self.current_duty_var, 1, 2),
            ("Frequency:", self.live_freq_var, 1, 4),
        ]
        for label_text, var, r, c in grid_items:
            ttk.Label(tele_frame, text=label_text).grid(
                row=r, column=c, sticky="e", padx=(10, 4), pady=4
            )
            ttk.Label(
                tele_frame, textvariable=var, width=12, font=("TkDefaultFont", 10, "bold")
            ).grid(row=r, column=c + 1, sticky="w", padx=(0, 10), pady=4)

        self.duty_bar = ttk.Progressbar(
            tele_frame, variable=self.duty_bar_var, maximum=100.0
        )
        self.duty_bar.grid(row=2, column=0, columnspan=6, sticky="ew", padx=10, pady=(2, 8))
        for col in range(6):
            tele_frame.columnconfigure(col, weight=1)

        # --- Control Mode & Duty Frame ---
        mode_frame = ttk.LabelFrame(left_col, text="Control Mode & Duty Cycle (CH1)")
        mode_frame.pack(fill="x", pady=(0, 6))

        ttk.Radiobutton(
            mode_frame,
            text="AXL Remote (SBUS)",
            variable=self.mode_var,
            value="SBUS",
            command=lambda: self.send_command("MODE=SBUS"),
        ).grid(row=0, column=0, padx=10, pady=6, sticky="w")

        ttk.Radiobutton(
            mode_frame,
            text="Manual (GUI)",
            variable=self.mode_var,
            value="MANUAL",
            command=lambda: self.send_command("MODE=MANUAL"),
        ).grid(row=0, column=1, padx=10, pady=6, sticky="w")

        ttk.Label(mode_frame, text="Power (PC0):").grid(
            row=0, column=2, padx=(16, 4), pady=6, sticky="e"
        )
        power_box = ttk.Frame(mode_frame)
        power_box.grid(row=0, column=3, padx=6, pady=6, sticky="w")
        ttk.Radiobutton(
            power_box,
            text="ON",
            variable=self.power_var,
            value="ON",
            command=lambda: self.send_command("POWER=ON"),
        ).pack(side="left", padx=(0, 6))
        ttk.Radiobutton(
            power_box,
            text="OFF",
            variable=self.power_var,
            value="OFF",
            command=lambda: self.send_command("POWER=OFF"),
        ).pack(side="left")

        ttk.Label(mode_frame, text="Manual Duty (%):").grid(
            row=1, column=0, padx=10, pady=6, sticky="w"
        )
        duty_scale = ttk.Scale(
            mode_frame,
            from_=0.0,
            to=100.0,
            variable=self.manual_duty_var,
            command=self._on_duty_slider,
        )
        duty_scale.grid(row=1, column=1, sticky="ew", padx=6, pady=6)

        ttk.Entry(mode_frame, textvariable=self.manual_duty_entry_var, width=8).grid(
            row=1, column=2, padx=4, pady=6
        )
        ttk.Button(mode_frame, text="Set Duty", command=self.apply_duty).grid(
            row=1, column=3, padx=8, pady=6
        )
        mode_frame.columnconfigure(1, weight=1)

        # --- Parameters Frame ---
        param_frame = ttk.LabelFrame(left_col, text="PWM, Ramp & SBUS Parameters")
        param_frame.pack(fill="x", pady=(0, 6))

        params = [
            ("Frequency (Hz, 1-20000):", self.freq_var, "FREQ"),
            ("Ramp Step (%, 0.1-100):", self.step_var, "STEP"),
            ("Ramp Interval (ms, 10-5000):", self.interval_var, "INTERVAL"),
            ("SBUS Deadband (counts, 0-500):", self.deadband_var, "DEADBAND"),
            ("SBUS Min Duty (%, 0-100):", self.min_duty_var, "MIN_DUTY"),
            ("SBUS Max Duty (%, e.g. 83.3 for 10V/12V):", self.max_duty_var, "MAX_DUTY"),
        ]
        for idx, (label, var, cmd_key) in enumerate(params):
            ttk.Label(param_frame, text=label).grid(
                row=idx, column=0, sticky="w", padx=10, pady=4
            )
            ttk.Entry(param_frame, textvariable=var, width=12).grid(
                row=idx, column=1, sticky="w", padx=6, pady=4
            )
            ttk.Button(
                param_frame,
                text="Apply",
                command=lambda k=cmd_key, v=var: self.send_command(f"{k}={v.get().strip()}"),
            ).grid(row=idx, column=2, padx=6, pady=4)

        btn_row = ttk.Frame(param_frame)
        btn_row.grid(row=len(params), column=0, columnspan=3, sticky="ew", padx=10, pady=6)
        ttk.Button(btn_row, text="Apply All Settings", command=self.apply_all).pack(
            side="left", padx=(0, 8)
        )
        ttk.Button(
            btn_row, text="Read From STM32 (GET)", command=lambda: self.send_command("GET")
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            btn_row, text="Save Checkpoint (.txt)", command=self.save_checkpoint
        ).pack(side="left")

        # --- Serial Log Frame ---
        log_frame = ttk.LabelFrame(right_col, text="Serial Log")
        log_frame.pack(fill="both", expand=True)

        log_toolbar = ttk.Frame(log_frame)
        log_toolbar.pack(fill="x", padx=6, pady=(4, 0))
        ttk.Checkbutton(
            log_toolbar, text="Hide repetitive STAT lines", variable=self.hide_stat_var
        ).pack(side="left")
        ttk.Button(log_toolbar, text="Clear Log", command=self._clear_log).pack(
            side="right"
        )

        self.log_text = tk.Text(log_frame, height=10, state="disabled", wrap="word")
        scroll = ttk.Scrollbar(log_frame, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scroll.set)
        self.log_text.pack(side="left", fill="both", expand=True, padx=(6, 0), pady=6)
        scroll.pack(side="right", fill="y", padx=(0, 6), pady=6)

    def refresh_ports(self) -> None:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connection(self) -> None:
        if self.ser and self.ser.is_open:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("No Port", "Select a serial port first.")
            return
        try:
            baud = int(self.baud_var.get().strip())
            self.ser = serial.Serial(port, baud, timeout=0.1)
        except Exception as exc:
            messagebox.showerror("Connection Failed", str(exc))
            return

        self.stop_event.clear()
        self.reader_thread = threading.Thread(target=self._serial_reader, daemon=True)
        self.reader_thread.start()

        self.connect_btn.configure(text="Disconnect")
        self.conn_status_var.set(f"Connected ({port})")
        self._append_log(f"[GUI] Connected to {port} @ {baud}\n")
        self.send_command("GET")

    def _disconnect(self) -> None:
        self.stop_event.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.connect_btn.configure(text="Connect")
        self.conn_status_var.set("Disconnected")
        self._append_log("[GUI] Disconnected\n")

    def _serial_reader(self) -> None:
        while not self.stop_event.is_set() and self.ser and self.ser.is_open:
            try:
                raw = self.ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self.rx_queue.put(line)
            except Exception as exc:
                self.rx_queue.put(f"[GUI ERROR] {exc}")
                break

    def _poll_rx_queue(self) -> None:
        while not self.rx_queue.empty():
            line = self.rx_queue.get_nowait()
            self._handle_rx_line(line)
        self.root.after(50, self._poll_rx_queue)

    def _handle_rx_line(self, line: str) -> None:
        stat_m = STAT_RE.match(line)
        if stat_m:
            sbus, stable, valid, failsafe, target, current, freq, mode, power = stat_m.groups()
            self.sbus_var.set(sbus)
            self.stable_sbus_var.set(stable)
            if valid == "0":
                self.sbus_link_var.set("NO SIGNAL")
            elif failsafe == "1":
                self.sbus_link_var.set("FAILSAFE")
            else:
                self.sbus_link_var.set("OK")
            self.target_duty_var.set(f"{float(target):.1f} %")
            self.current_duty_var.set(f"{float(current):.1f} %")
            self.duty_bar_var.set(float(current))
            self.live_freq_var.set(f"{float(freq):.1f} Hz")
            self.live_mode_var.set(mode)
            if power is not None:
                self.live_power_var.set(power)
                self.power_var.set(power)
            if self.hide_stat_var.get():
                return

        cfg_m = CFG_RE.match(line)
        if cfg_m:
            freq, step, interval, deadband, mode, m_duty, mn_duty, mx_duty, power = cfg_m.groups()
            self.freq_var.set(freq)
            self.step_var.set(step)
            self.interval_var.set(interval)
            self.deadband_var.set(deadband)
            self.mode_var.set(mode)
            self.manual_duty_var.set(float(m_duty))
            self.manual_duty_entry_var.set(m_duty)
            if mn_duty is not None:
                self.min_duty_var.set(mn_duty)
            if mx_duty is not None:
                self.max_duty_var.set(mx_duty)
            if power is not None:
                self.power_var.set(power)
                self.live_power_var.set(power)

        self._append_log(line + "\n")

    def send_command(self, cmd: str) -> None:
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Not Connected", "Connect to the STM32 serial port first.")
            return
        try:
            self.ser.write((cmd + "\n").encode("utf-8"))
            self._append_log(f">>> {cmd}\n")
        except Exception as exc:
            messagebox.showerror("Send Error", str(exc))

    def _on_duty_slider(self, value: str) -> None:
        self.manual_duty_entry_var.set(f"{float(value):.1f}")

    def apply_duty(self) -> None:
        val_str = self.manual_duty_entry_var.get().strip()
        try:
            val = float(val_str)
            self.manual_duty_var.set(max(0.0, min(100.0, val)))
        except ValueError:
            messagebox.showerror("Invalid Duty", "Enter a number between 0 and 100.")
            return
        self.mode_var.set("MANUAL")
        self.send_command(f"DUTY={val:.2f}")

    def apply_all(self) -> None:
        for cmd in (
            f"FREQ={self.freq_var.get().strip()}",
            f"STEP={self.step_var.get().strip()}",
            f"INTERVAL={self.interval_var.get().strip()}",
            f"DEADBAND={self.deadband_var.get().strip()}",
            f"MIN_DUTY={self.min_duty_var.get().strip()}",
            f"MAX_DUTY={self.max_duty_var.get().strip()}",
        ):
            self.send_command(cmd)

    def save_checkpoint(self) -> None:
        note = simpledialog.askstring(
            "Save Checkpoint",
            "Optional note for this working checkpoint:",
            parent=self.root,
        )
        if note is None:
            return

        checkpoint_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "checkpoints.txt"
        )
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        entry = (
            f"========================================\n"
            f"Timestamp   : {timestamp}\n"
            f"Note        : {note.strip() or '(none)'}\n"
            f"Mode        : {self.mode_var.get()}\n"
            f"Power (PC0) : {self.power_var.get()}\n"
            f"Manual Duty : {self.manual_duty_entry_var.get().strip()} %\n"
            f"Frequency   : {self.freq_var.get().strip()} Hz\n"
            f"Ramp Step   : {self.step_var.get().strip()} %\n"
            f"Interval    : {self.interval_var.get().strip()} ms\n"
            f"SBUS Deadband: {self.deadband_var.get().strip()} counts\n"
            f"SBUS Min Duty: {self.min_duty_var.get().strip()} %\n"
            f"SBUS Max Duty: {self.max_duty_var.get().strip()} %\n"
            f"Live SBUS CH3: {self.sbus_var.get()} (Stable: {self.stable_sbus_var.get()}, Link: {self.sbus_link_var.get()})\n"
            f"Live Duty   : Target={self.target_duty_var.get()}, Current={self.current_duty_var.get()}\n"
            f"========================================\n\n"
        )
        try:
            with open(checkpoint_path, "a", encoding="utf-8") as f:
                f.write(entry)
            self._append_log(f"[GUI] Checkpoint saved to {checkpoint_path}\n")
        except Exception as exc:
            messagebox.showerror("Save Failed", str(exc))

    def _append_log(self, text: str) -> None:
        self.log_text.configure(state="normal")
        self.log_text.insert("end", text)
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _clear_log(self) -> None:
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")

    def _on_close(self) -> None:
        self._disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    PWMControlGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
