#!/usr/bin/env python3
"""
STM32F446RE Aerowash Control GUI
Communicates over USART2 (115200 baud) with the STM32 firmware:
  - Waveshare PWM 4CH (Slave ID 2) + per-channel MAX_DUTY1..4
  - Waveshare Relay 8CH (Slave ID 1) individual CH1..CH8 + ALL OFF
  - Contactor (PC0) & Curtis 1253 PB9 (TIM4_CH4)
  - AXL SBUS telemetry & manual override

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
    r"STAT\s+CH2=(\d+)\s+CH4=(\d+)\s+VALID=(\d+)\s+FAILSAFE=(\d+)\s+"
    r"CUR1=([\d.]+)\s+CUR2=([\d.]+)\s+CUR3=([\d.]+)\s+CUR4=([\d.]+)\s+FREQ=([\d.]+)"
    r"(?:\s+RELAY=0x([0-9A-Fa-f]+))?"
    r"(?:\s+CONTACTOR=(\d+))?"
    r"(?:\s+ARMED=(\d+))?"
    r"(?:\s+ESTOP=(\d+))?"
    r"(?:\s+CURTIS=([\d.]+))?"
)

CFG_RE = re.compile(
    r"CFG\s+FREQ=([\d.]+)\s+STEP=([\d.]+)\s+INTERVAL=(\d+)\s+DEADBAND=(\d+)\s+"
    r"MODE=(\w+)\s+MANUAL_DUTY=([\d.]+)\s+MIN_DUTY=([\d.]+)\s+MAX_DUTY=([\d.]+)"
    r"(?:\s+MAX_DUTY1=([\d.]+)\s+MAX_DUTY2=([\d.]+)\s+MAX_DUTY3=([\d.]+)\s+MAX_DUTY4=([\d.]+))?"
    r"(?:\s+CURTIS=([\d.]+))?"
    r"(?:\s+CONTACTOR=(\d+))?"
    r"(?:\s+RELAY=0x([0-9A-Fa-f]+))?"
)

RELAY_OK_RE = re.compile(r"OK\s+RELAY(?:\d+|_ALL)=\w+\s+RELAY=0x([0-9A-Fa-f]+)")

RELAY_LABELS = [
    (1, "CH1: MOSFET Power"),
    (2, "CH2: Tower RED"),
    (3, "CH3: Tower YELLOW"),
    (4, "CH4: Tower GREEN"),
    (5, "CH5: Buzzer"),
    (6, "CH6: Spare / KS"),
    (7, "CH7: Curtis SPD1 (25%)"),
    (8, "CH8: Curtis SPD2 (+25%)"),
]


class PWMControlGUI:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Aerowash STM32F446RE Controller (PWM 4CH + Relay 8CH + Curtis)")
        self.root.geometry("1260x780")
        self.root.minsize(1040, 660)

        self.ser: serial.Serial | None = None
        self.rx_queue: queue.Queue[str] = queue.Queue()
        self.stop_event = threading.Event()
        self.reader_thread: threading.Thread | None = None
        self._slider_after_ids: list[str | None] = [None, None, None, None]

        self._build_vars()
        self._build_ui()
        self.refresh_ports()

        self.root.after(50, self._poll_rx_queue)
        self.root.after(500, self._auto_poll_status)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_vars(self) -> None:
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")
        self.conn_status_var = tk.StringVar(value="Disconnected")
        self.auto_poll_var = tk.BooleanVar(value=True)

        # Live telemetry
        self.sbus_ch2_var = tk.StringVar(value="--")
        self.sbus_ch4_var = tk.StringVar(value="--")
        self.sbus_link_var = tk.StringVar(value="--")
        self.system_state_var = tk.StringVar(value="--")
        self.live_freq_var = tk.StringVar(value="-- Hz")
        self.live_contactor_var = tk.StringVar(value="--")
        self.live_curtis_var = tk.StringVar(value="-- %")

        self.ch_duty_vars = [tk.StringVar(value="0.0 %") for _ in range(4)]
        self.ch_bar_vars = [tk.DoubleVar(value=0.0) for _ in range(4)]

        # Relay states (CH1..CH8)
        self.relay_state_vars = [tk.StringVar(value="OFF") for _ in range(8)]

        # Mode & actuators
        self.mode_var = tk.StringVar(value="SBUS")
        self.manual_ch_vars = [tk.DoubleVar(value=0.0) for _ in range(4)]
        self.manual_ch_entry_vars = [tk.StringVar(value="0.0") for _ in range(4)]
        self.curtis_duty_var = tk.StringVar(value="0.0")

        # Parameters
        self.freq_var = tk.StringVar(value="150.0")
        self.step_var = tk.StringVar(value="5.0")
        self.interval_var = tk.StringVar(value="50")
        self.deadband_var = tk.StringVar(value="10")
        self.min_duty_var = tk.StringVar(value="0.0")
        self.max_duty_ch_vars = [tk.StringVar(value="100.0") for _ in range(4)]
        self.hide_stat_var = tk.BooleanVar(value=True)

    def _build_ui(self) -> None:
        pad = {"padx": 8, "pady": 4}

        # --- Connection Frame ---
        conn_frame = ttk.LabelFrame(self.root, text="Serial Connection (USART2)")
        conn_frame.pack(fill="x", **pad)

        ttk.Label(conn_frame, text="Port:").pack(side="left", padx=(8, 4), pady=5)
        self.port_combo = ttk.Combobox(
            conn_frame, textvariable=self.port_var, width=22, state="readonly"
        )
        self.port_combo.pack(side="left", padx=4, pady=5)

        ttk.Button(conn_frame, text="Refresh", command=self.refresh_ports).pack(
            side="left", padx=4, pady=5
        )

        ttk.Label(conn_frame, text="Baud:").pack(side="left", padx=(10, 4), pady=5)
        ttk.Entry(conn_frame, textvariable=self.baud_var, width=8).pack(
            side="left", padx=4, pady=5
        )

        self.connect_btn = ttk.Button(
            conn_frame, text="Connect", command=self.toggle_connection
        )
        self.connect_btn.pack(side="left", padx=8, pady=5)

        ttk.Checkbutton(
            conn_frame, text="Auto-Poll (500 ms)", variable=self.auto_poll_var
        ).pack(side="left", padx=10, pady=5)

        ttk.Label(conn_frame, textvariable=self.conn_status_var).pack(
            side="right", padx=10, pady=5
        )

        # --- Main Two-Column Layout ---
        body_frame = ttk.Frame(self.root)
        body_frame.pack(fill="both", expand=True, padx=8, pady=(0, 6))
        body_frame.columnconfigure(0, weight=0)
        body_frame.columnconfigure(1, weight=1)
        body_frame.rowconfigure(0, weight=1)

        # Scrollable left control column
        left_wrap = ttk.Frame(body_frame)
        left_wrap.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        left_canvas = tk.Canvas(left_wrap, highlightthickness=0, width=620)
        left_scroll = ttk.Scrollbar(left_wrap, orient="vertical", command=left_canvas.yview)
        left_col = ttk.Frame(left_canvas)
        left_col.bind(
            "<Configure>",
            lambda e: left_canvas.configure(scrollregion=left_canvas.bbox("all")),
        )
        left_canvas.create_window((0, 0), window=left_col, anchor="nw")
        left_canvas.configure(yscrollcommand=left_scroll.set)
        left_canvas.pack(side="left", fill="both", expand=True)
        left_scroll.pack(side="right", fill="y")

        right_col = ttk.Frame(body_frame)
        right_col.grid(row=0, column=1, sticky="nsew")

        # --- 1. Live Telemetry Frame ---
        tele_frame = ttk.LabelFrame(left_col, text="Live Telemetry")
        tele_frame.pack(fill="x", pady=(0, 6))

        top_tele = [
            ("SBUS CH2:", self.sbus_ch2_var, 0, 0),
            ("SBUS CH4:", self.sbus_ch4_var, 0, 2),
            ("SBUS Link:", self.sbus_link_var, 0, 4),
            ("System:", self.system_state_var, 1, 0),
            ("Contactor:", self.live_contactor_var, 1, 2),
            ("PWM Freq:", self.live_freq_var, 1, 4),
        ]
        for label_text, var, r, c in top_tele:
            ttk.Label(tele_frame, text=label_text).grid(
                row=r, column=c, sticky="e", padx=(8, 4), pady=3
            )
            ttk.Label(
                tele_frame, textvariable=var, width=10, font=("TkDefaultFont", 9, "bold")
            ).grid(row=r, column=c + 1, sticky="w", padx=(0, 8), pady=3)

        for ch in range(4):
            row_idx = 2 + ch
            ttk.Label(tele_frame, text=f"PWM CH{ch + 1}:").grid(
                row=row_idx, column=0, sticky="e", padx=(8, 4), pady=2
            )
            ttk.Progressbar(
                tele_frame, variable=self.ch_bar_vars[ch], maximum=100.0
            ).grid(row=row_idx, column=1, columnspan=4, sticky="ew", padx=4, pady=2)
            ttk.Label(
                tele_frame,
                textvariable=self.ch_duty_vars[ch],
                width=9,
                font=("TkDefaultFont", 9, "bold"),
            ).grid(row=row_idx, column=5, sticky="w", padx=(4, 8), pady=2)

        ttk.Label(tele_frame, text="Curtis PB9:").grid(
            row=6, column=0, sticky="e", padx=(8, 4), pady=(2, 6)
        )
        ttk.Label(
            tele_frame,
            textvariable=self.live_curtis_var,
            font=("TkDefaultFont", 9, "bold"),
        ).grid(row=6, column=1, sticky="w", padx=4, pady=(2, 6))

        for col in range(6):
            tele_frame.columnconfigure(col, weight=1)

        # --- 2. Mode, Contactor & Curtis PB9 Frame ---
        mode_frame = ttk.LabelFrame(left_col, text="Mode, Contactor (PC0) & Curtis (PB9)")
        mode_frame.pack(fill="x", pady=(0, 6))

        ttk.Radiobutton(
            mode_frame,
            text="AXL Remote (SBUS)",
            variable=self.mode_var,
            value="SBUS",
            command=lambda: self.send_command("MODE=SBUS"),
        ).grid(row=0, column=0, padx=8, pady=5, sticky="w")

        ttk.Radiobutton(
            mode_frame,
            text="Manual (GUI)",
            variable=self.mode_var,
            value="MANUAL",
            command=lambda: self.send_command("MODE=MANUAL"),
        ).grid(row=0, column=1, padx=8, pady=5, sticky="w")

        ttk.Label(mode_frame, text="Contactor (PC0):").grid(
            row=0, column=2, padx=(10, 4), pady=5, sticky="e"
        )
        cont_box = ttk.Frame(mode_frame)
        cont_box.grid(row=0, column=3, padx=6, pady=5, sticky="w")
        ttk.Button(
            cont_box, text="ON", width=5, command=lambda: self.send_command("CONTACTOR=ON")
        ).pack(side="left", padx=(0, 4))
        ttk.Button(
            cont_box, text="OFF", width=5, command=lambda: self.send_command("CONTACTOR=OFF")
        ).pack(side="left")

        for ch in range(4):
            row_idx = 1 + ch
            ttk.Label(mode_frame, text=f"Manual CH{ch + 1} (%):").grid(
                row=row_idx, column=0, padx=8, pady=3, sticky="w"
            )
            ttk.Scale(
                mode_frame,
                from_=0.0,
                to=100.0,
                variable=self.manual_ch_vars[ch],
                command=lambda val, c=ch: self._on_ch_slider(c, val),
            ).grid(row=row_idx, column=1, sticky="ew", padx=6, pady=3)
            ttk.Entry(mode_frame, textvariable=self.manual_ch_entry_vars[ch], width=8).grid(
                row=row_idx, column=2, padx=4, pady=3
            )
            ttk.Button(
                mode_frame, text="Set", command=lambda c=ch: self.apply_ch_duty(c)
            ).grid(row=row_idx, column=3, padx=8, pady=3)

        ttk.Button(mode_frame, text="All PWM 0%", command=self.zero_all_manual).grid(
            row=5, column=0, padx=8, pady=5, sticky="w"
        )
        ttk.Label(mode_frame, text="Curtis PB9 (%):").grid(
            row=5, column=1, padx=8, pady=5, sticky="e"
        )
        ttk.Entry(mode_frame, textvariable=self.curtis_duty_var, width=8).grid(
            row=5, column=2, padx=4, pady=5
        )
        ttk.Button(
            mode_frame,
            text="Set PB9",
            command=lambda: self.send_command(f"CURTIS={self.curtis_duty_var.get().strip()}"),
        ).grid(row=5, column=3, padx=8, pady=5)

        mode_frame.columnconfigure(1, weight=1)

        # --- 3. PWM, Ramp & Per-Channel Max Duty Frame ---
        param_frame = ttk.LabelFrame(
            left_col, text="PWM, Ramp & Per-Channel Max Duty (CH1..CH4)"
        )
        param_frame.pack(fill="x", pady=(0, 6))

        params = [
            ("Frequency (Hz, 1-20000):", self.freq_var, "FREQ"),
            ("Ramp Step (%, 0.1-100):", self.step_var, "STEP"),
            ("Ramp Interval (ms, 10-5000):", self.interval_var, "INTERVAL"),
            ("SBUS Deadband (counts, 0-500):", self.deadband_var, "DEADBAND"),
            ("Min Duty (%, 0-100):", self.min_duty_var, "MIN_DUTY"),
            ("PWM CH1 Max Duty (%):", self.max_duty_ch_vars[0], "MAX_DUTY1"),
            ("PWM CH2 Max Duty (%):", self.max_duty_ch_vars[1], "MAX_DUTY2"),
            ("PWM CH3 Max Duty (%):", self.max_duty_ch_vars[2], "MAX_DUTY3"),
            ("PWM CH4 Max Duty (%):", self.max_duty_ch_vars[3], "MAX_DUTY4"),
        ]
        for idx, (label, var, cmd_key) in enumerate(params):
            ttk.Label(param_frame, text=label).grid(
                row=idx, column=0, sticky="w", padx=10, pady=3
            )
            ttk.Entry(param_frame, textvariable=var, width=12).grid(
                row=idx, column=1, sticky="w", padx=6, pady=3
            )
            ttk.Button(
                param_frame,
                text="Apply",
                command=lambda k=cmd_key, v=var: self.send_command(f"{k}={v.get().strip()}"),
            ).grid(row=idx, column=2, padx=6, pady=3)

        btn_row = ttk.Frame(param_frame)
        btn_row.grid(row=len(params), column=0, columnspan=3, sticky="ew", padx=10, pady=6)
        ttk.Button(btn_row, text="Apply All Settings", command=self.apply_all).pack(
            side="left", padx=(0, 8)
        )
        ttk.Button(btn_row, text="Sync (GET + STAT?)", command=self.sync_from_stm32).pack(
            side="left", padx=(0, 8)
        )
        ttk.Button(btn_row, text="Save Checkpoint (.txt)", command=self.save_checkpoint).pack(
            side="left"
        )

        # --- 4. Relay 8CH Control Frame (Right Column Top - Always Visible) ---
        relay_frame = ttk.LabelFrame(right_col, text="Relay 8CH Control (Slave ID 1)")
        relay_frame.pack(fill="x", pady=(0, 6))

        for idx, (ch_num, ch_label) in enumerate(RELAY_LABELS):
            r = idx // 2
            c_base = (idx % 2) * 4
            ttk.Label(relay_frame, text=ch_label).grid(
                row=r, column=c_base, sticky="w", padx=(8, 4), pady=3
            )
            ttk.Button(
                relay_frame,
                text="ON",
                width=4,
                command=lambda c=ch_num: self.send_command(f"RELAY{c}=ON"),
            ).grid(row=r, column=c_base + 1, padx=2, pady=3)
            ttk.Button(
                relay_frame,
                text="OFF",
                width=4,
                command=lambda c=ch_num: self.send_command(f"RELAY{c}=OFF"),
            ).grid(row=r, column=c_base + 2, padx=2, pady=3)
            ttk.Label(
                relay_frame,
                textvariable=self.relay_state_vars[ch_num - 1],
                width=4,
                font=("TkDefaultFont", 8, "bold"),
            ).grid(row=r, column=c_base + 3, padx=(2, 10), pady=3)

        ttk.Button(
            relay_frame,
            text="ALL RELAYS OFF",
            command=lambda: self.send_command("RELAY_ALL=OFF"),
        ).grid(row=4, column=0, columnspan=8, sticky="ew", padx=8, pady=(4, 6))

        # --- Serial Log Frame (Right Column Bottom) ---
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
        self.sync_from_stm32()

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

    def _auto_poll_status(self) -> None:
        if self.ser and self.ser.is_open and self.auto_poll_var.get():
            try:
                self.ser.write(b"STAT?\n")
            except Exception:
                pass
        self.root.after(500, self._auto_poll_status)

    def _update_relay_mask(self, hex_mask: str) -> None:
        try:
            mask = int(hex_mask, 16)
        except ValueError:
            return
        for ch in range(8):
            self.relay_state_vars[ch].set("ON" if (mask & (1 << ch)) else "OFF")

    def _handle_rx_line(self, line: str) -> None:
        stat_m = STAT_RE.match(line)
        if stat_m:
            (
                ch2, ch4, valid, failsafe,
                c1, c2, c3, c4, freq,
                relay_hex, contactor, armed, estop, curtis,
            ) = stat_m.groups()
            self.sbus_ch2_var.set(ch2)
            self.sbus_ch4_var.set(ch4)
            if valid == "0":
                self.sbus_link_var.set("NO SIGNAL")
            elif failsafe == "1":
                self.sbus_link_var.set("FAILSAFE")
            else:
                self.sbus_link_var.set("OK")

            for idx, val_str in enumerate((c1, c2, c3, c4)):
                val = float(val_str)
                self.ch_duty_vars[idx].set(f"{val:.1f} %")
                self.ch_bar_vars[idx].set(val)

            self.live_freq_var.set(f"{float(freq):.1f} Hz")
            if relay_hex is not None:
                self._update_relay_mask(relay_hex)
            if contactor is not None:
                self.live_contactor_var.set("ON" if contactor == "1" else "OFF")
            if estop == "1":
                self.system_state_var.set("E-STOP")
            elif armed is not None:
                self.system_state_var.set("ARMED" if armed == "1" else "WAITING")
            if curtis is not None:
                self.live_curtis_var.set(f"{float(curtis):.1f} %")

            if self.hide_stat_var.get():
                return

        cfg_m = CFG_RE.match(line)
        if cfg_m:
            (
                freq, step, interval, deadband, mode, m_duty, mn_duty, mx_duty,
                m1, m2, m3, m4, curtis, contactor, relay_hex,
            ) = cfg_m.groups()
            self.freq_var.set(freq)
            self.step_var.set(step)
            self.interval_var.set(interval)
            self.deadband_var.set(deadband)
            self.mode_var.set(mode)
            self.min_duty_var.set(mn_duty)

            for idx, m_val in enumerate((m1, m2, m3, m4)):
                self.max_duty_ch_vars[idx].set(m_val if m_val is not None else mx_duty)

            if curtis is not None:
                self.curtis_duty_var.set(curtis)
                self.live_curtis_var.set(f"{float(curtis):.1f} %")
            if contactor is not None:
                self.live_contactor_var.set("ON" if contactor == "1" else "OFF")
            if relay_hex is not None:
                self._update_relay_mask(relay_hex)

        relay_m = RELAY_OK_RE.match(line)
        if relay_m:
            self._update_relay_mask(relay_m.group(1))

        if line.startswith("OK CONTACTOR=ON"):
            self.live_contactor_var.set("ON")
        elif line.startswith("OK CONTACTOR=OFF"):
            self.live_contactor_var.set("OFF")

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

    def sync_from_stm32(self) -> None:
        self.send_command("GET")
        self.send_command("STAT?")

    def _on_ch_slider(self, ch_idx: int, value: str) -> None:
        val = float(value)
        self.manual_ch_entry_vars[ch_idx].set(f"{val:.1f}")
        if not self.ser or not self.ser.is_open:
            return
        if self._slider_after_ids[ch_idx] is not None:
            self.root.after_cancel(self._slider_after_ids[ch_idx])
        self._slider_after_ids[ch_idx] = self.root.after(
            100, lambda c=ch_idx, v=val: self._send_slider_duty(c, v)
        )

    def _send_slider_duty(self, ch_idx: int, val: float) -> None:
        self._slider_after_ids[ch_idx] = None
        if self.ser and self.ser.is_open:
            self.mode_var.set("MANUAL")
            self.send_command(f"DUTY{ch_idx + 1}={val:.2f}")

    def apply_ch_duty(self, ch_idx: int) -> None:
        val_str = self.manual_ch_entry_vars[ch_idx].get().strip()
        try:
            val = float(val_str)
            self.manual_ch_vars[ch_idx].set(max(0.0, min(100.0, val)))
        except ValueError:
            messagebox.showerror("Invalid Duty", "Enter a number between 0 and 100.")
            return
        self.mode_var.set("MANUAL")
        self.send_command(f"DUTY{ch_idx + 1}={val:.2f}")

    def zero_all_manual(self) -> None:
        for ch in range(4):
            self.manual_ch_vars[ch].set(0.0)
            self.manual_ch_entry_vars[ch].set("0.0")
        self.mode_var.set("MANUAL")
        self.send_command("DUTY=0.00")

    def apply_all(self) -> None:
        cmds = [
            f"FREQ={self.freq_var.get().strip()}",
            f"STEP={self.step_var.get().strip()}",
            f"INTERVAL={self.interval_var.get().strip()}",
            f"DEADBAND={self.deadband_var.get().strip()}",
            f"MIN_DUTY={self.min_duty_var.get().strip()}",
        ]
        for idx, var in enumerate(self.max_duty_ch_vars):
            cmds.append(f"MAX_DUTY{idx + 1}={var.get().strip()}")
        for cmd in cmds:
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
        relay_summary = ", ".join(
            f"CH{i + 1}={self.relay_state_vars[i].get()}" for i in range(8)
        )
        entry = (
            f"========================================\n"
            f"Timestamp    : {timestamp}\n"
            f"Note         : {note.strip() or '(none)'}\n"
            f"Mode         : {self.mode_var.get()} | System: {self.system_state_var.get()}\n"
            f"Contactor    : {self.live_contactor_var.get()} | Curtis PB9: {self.curtis_duty_var.get().strip()} %\n"
            f"Manual Duty  : {', '.join(v.get().strip() + '%' for v in self.manual_ch_entry_vars)}\n"
            f"Frequency    : {self.freq_var.get().strip()} Hz\n"
            f"Ramp Step    : {self.step_var.get().strip()} % | Interval: {self.interval_var.get().strip()} ms\n"
            f"Deadband     : {self.deadband_var.get().strip()} | Min Duty: {self.min_duty_var.get().strip()} %\n"
            f"Max Duty CH1..4: {', '.join(v.get().strip() + '%' for v in self.max_duty_ch_vars)}\n"
            f"Relays       : {relay_summary}\n"
            f"Live SBUS    : CH2={self.sbus_ch2_var.get()}, CH4={self.sbus_ch4_var.get()}, Link={self.sbus_link_var.get()}\n"
            f"Live PWM     : {', '.join(v.get() for v in self.ch_duty_vars)}\n"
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
