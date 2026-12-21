#!/usr/bin/env python3
"""
AeroWash — Modbus RTU Device Manager (USB-to-RS485)
Responsive Light-Theme GUI with separate menus/views for:
  - Modbus PWM 4CH (Waveshare)
  - Modbus Relay 8CH (D) (Waveshare)

Dependencies:
    pip install pyserial
    (Linux also requires python3-tk: sudo apt install python3-tk)
"""

import queue
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk

import serial
import serial.tools.list_ports

BAUD_OPTIONS = [4800, 9600, 19200, 38400, 57600, 115200]
BAUD_TO_CODE = {4800: 0, 9600: 1, 19200: 2, 38400: 3, 57600: 4, 115200: 5}
CODE_TO_BAUD = {v: k for k, v in BAUD_TO_CODE.items()}

PARITY_OPTIONS = ["None", "Even", "Odd"]
PARITY_TO_CODE = {"None": 0, "Even": 1, "Odd": 2}
CODE_TO_PARITY = {v: k for k, v in PARITY_TO_CODE.items()}
SERIAL_PARITY_MAP = {
    "None": serial.PARITY_NONE,
    "Even": serial.PARITY_EVEN,
    "Odd": serial.PARITY_ODD,
}

RELAY_MODES = [
    "0: Normal (Modbus)",
    "1: Linkage (Follow DI)",
    "2: Toggle (Pulse DI)",
    "3: Edge Trigger (Level Change)",
]

# --- Clean Light Industrial Palette ---
BG_APP = "#f1f5f9"
BG_CARD = "#ffffff"
BG_INPUT = "#ffffff"
BG_LOG = "#f8fafc"
BG_HEADER = "#ffffff"
BORDER = "#cbd5e1"
TEXT_MAIN = "#0f172a"
TEXT_MUTED = "#475569"
ACCENT = "#0284c7"
ACCENT_HOVER = "#0369a1"
GREEN = "#16a34a"
GREEN_HOVER = "#15803d"
RED = "#dc2626"
RED_HOVER = "#b91c1c"
BADGE_OFF_BG = "#e2e8f0"
BADGE_OFF_FG = "#334155"


def modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def append_crc(frame: bytes) -> bytes:
    crc = modbus_crc16(frame)
    return frame + bytes((crc & 0xFF, (crc >> 8) & 0xFF))


def verify_crc(frame: bytes) -> bool:
    if len(frame) < 5:
        return False
    calc = modbus_crc16(frame[:-2])
    rx_crc = frame[-2] | (frame[-1] << 8)
    return calc == rx_crc


def fmt_hex(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


class ModbusDeviceGUI:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("AeroWash — Modbus RTU Device Manager")
        self.root.geometry("1160x790")
        self.root.minsize(780, 560)
        self.root.configure(bg=BG_APP)

        self.ser: serial.Serial | None = None
        self.bus_lock = threading.Lock()
        self.log_queue: queue.Queue[tuple[str, str]] = queue.Queue()
        self.active_module = "PWM"

        self._setup_styles()
        self._build_vars()
        self._build_menubar()
        self._build_ui()
        self.refresh_ports()
        self.select_module("PWM")

        self.root.after(50, self._poll_logs)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _setup_styles(self) -> None:
        style = ttk.Style(self.root)
        style.theme_use("clam")

        style.configure(".", background=BG_CARD, foreground=TEXT_MAIN, font=("Segoe UI", 9))
        style.configure("App.TFrame", background=BG_APP)
        style.configure("Card.TFrame", background=BG_CARD)
        style.configure(
            "Card.TLabelframe",
            background=BG_CARD,
            foreground=ACCENT,
            bordercolor=BORDER,
            relief="solid",
            borderwidth=1,
        )
        style.configure(
            "Card.TLabelframe.Label",
            background=BG_CARD,
            foreground=ACCENT,
            font=("Segoe UI", 9, "bold"),
        )
        style.configure("TLabel", background=BG_CARD, foreground=TEXT_MAIN)
        style.configure("Muted.TLabel", background=BG_CARD, foreground=TEXT_MUTED)
        style.configure(
            "Val.TLabel", background=BG_CARD, foreground=ACCENT, font=("Segoe UI", 10, "bold")
        )

        style.configure(
            "TEntry",
            fieldbackground=BG_INPUT,
            foreground=TEXT_MAIN,
            insertcolor=TEXT_MAIN,
            bordercolor=BORDER,
        )
        style.configure(
            "TCombobox",
            fieldbackground=BG_INPUT,
            background=BG_APP,
            foreground=TEXT_MAIN,
            arrowcolor=TEXT_MAIN,
            bordercolor=BORDER,
        )
        style.map(
            "TCombobox",
            fieldbackground=[("readonly", BG_INPUT)],
            foreground=[("readonly", TEXT_MAIN)],
        )

        style.configure(
            "TButton",
            background="#e2e8f0",
            foreground=TEXT_MAIN,
            borderwidth=0,
            padding=(10, 5),
            font=("Segoe UI", 9, "bold"),
        )
        style.map("TButton", background=[("active", "#cbd5e1")])

        style.configure("Accent.TButton", background=ACCENT, foreground="#ffffff")
        style.map("Accent.TButton", background=[("active", ACCENT_HOVER)])

        style.configure("Success.TButton", background=GREEN, foreground="#ffffff")
        style.map("Success.TButton", background=[("active", GREEN_HOVER)])

        style.configure("Danger.TButton", background=RED, foreground="#ffffff")
        style.map("Danger.TButton", background=[("active", RED_HOVER)])

        style.configure(
            "NavActive.TButton",
            background=ACCENT,
            foreground="#ffffff",
            padding=(16, 7),
            font=("Segoe UI", 9, "bold"),
        )
        style.map("NavActive.TButton", background=[("active", ACCENT_HOVER)])

        style.configure(
            "NavIdle.TButton",
            background="#e2e8f0",
            foreground=TEXT_MUTED,
            padding=(16, 7),
            font=("Segoe UI", 9, "bold"),
        )
        style.map("NavIdle.TButton", background=[("active", "#cbd5e1")])

        style.configure("TCheckbutton", background=BG_CARD, foreground=TEXT_MAIN)
        style.map("TCheckbutton", background=[("active", BG_CARD)])
        style.configure("Horizontal.TScale", background=BG_CARD, troughcolor="#e2e8f0")

    def _build_vars(self) -> None:
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="9600")
        self.parity_var = tk.StringVar(value="None")
        self.conn_status_var = tk.StringVar(value="DISCONNECTED")

        self.active_heading_var = tk.StringVar(value="Modbus PWM 4CH — Configuration & Output Test")
        self.slave_id_var = tk.StringVar(value="2")

        self.info_id_var = tk.StringVar(value="--")
        self.info_fw_var = tk.StringVar(value="--")
        self.info_baud_var = tk.StringVar(value="--")
        self.info_parity_var = tk.StringVar(value="--")

        self.new_slave_id_var = tk.StringVar(value="2")
        self.use_broadcast_var = tk.BooleanVar(value=False)
        self.new_baud_var = tk.StringVar(value="9600")
        self.new_parity_var = tk.StringVar(value="None")
        self.scan_max_var = tk.StringVar(value="10")

        self.pwm_freq_vars = [tk.StringVar(value="1000.0") for _ in range(4)]
        self.pwm_duty_vars = [tk.DoubleVar(value=0.0) for _ in range(4)]
        self.pwm_duty_entry_vars = [tk.StringVar(value="0.0") for _ in range(4)]

        self.relay_state_vars = [tk.StringVar(value="--") for _ in range(8)]
        self.relay_mode_vars = [tk.StringVar(value=RELAY_MODES[0]) for _ in range(8)]
        self.relay_all_mode_var = tk.StringVar(value=RELAY_MODES[0])
        self.di_state_vars = [tk.StringVar(value="--") for _ in range(8)]

        self.relay_badges: list[tk.Label] = []
        self.di_badges: list[tk.Label] = []

    def _build_menubar(self) -> None:
        menubar = tk.Menu(self.root)

        file_menu = tk.Menu(menubar, tearoff=0)
        file_menu.add_command(label="Refresh Ports", command=self.refresh_ports)
        file_menu.add_command(label="Connect / Disconnect", command=self.toggle_connection)
        file_menu.add_separator()
        file_menu.add_command(label="Exit", command=self._on_close)
        menubar.add_cascade(label="File", menu=file_menu)

        module_menu = tk.Menu(menubar, tearoff=0)
        module_menu.add_command(
            label="Modbus PWM 4CH", command=lambda: self.select_module("PWM")
        )
        module_menu.add_command(
            label="Modbus Relay 8CH (D)", command=lambda: self.select_module("RELAY")
        )
        module_menu.add_separator()
        module_menu.add_command(label="Scan RS485 Bus", command=self.scan_bus)
        module_menu.add_command(label="Read Device Info", command=self.read_device_info)
        menubar.add_cascade(label="Module", menu=module_menu)

        help_menu = tk.Menu(menubar, tearoff=0)
        help_menu.add_command(
            label="About",
            command=lambda: messagebox.showinfo(
                "About",
                "AeroWash Modbus RTU Device Manager\n"
                "Supports Waveshare Modbus RTU PWM 4CH & Relay 8CH (D) over USB-to-RS485.",
            ),
        )
        menubar.add_cascade(label="Help", menu=help_menu)

        self.root.config(menu=menubar)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(2, weight=1)

        # --- Clean Header Banner ---
        header = tk.Frame(
            self.root,
            bg=BG_HEADER,
            pady=10,
            padx=16,
            highlightbackground=BORDER,
            highlightthickness=1,
        )
        header.grid(row=0, column=0, sticky="ew")

        title_col = tk.Frame(header, bg=BG_HEADER)
        title_col.pack(side="left")
        tk.Label(
            title_col,
            text="AeroWash Modbus RTU Manager",
            bg=BG_HEADER,
            fg=TEXT_MAIN,
            font=("Segoe UI", 14, "bold"),
        ).pack(anchor="w")
        tk.Label(
            title_col,
            text="USB-to-RS485 Configuration, Diagnostics & Output Control",
            bg=BG_HEADER,
            fg=TEXT_MUTED,
            font=("Segoe UI", 9),
        ).pack(anchor="w")

        self.status_pill = tk.Label(
            header,
            textvariable=self.conn_status_var,
            bg=RED,
            fg="#ffffff",
            padx=12,
            pady=4,
            font=("Segoe UI", 8, "bold"),
        )
        self.status_pill.pack(side="right")

        # --- Separate Module Navigation Menu Bar ---
        nav_bar = tk.Frame(
            self.root,
            bg=BG_CARD,
            pady=6,
            padx=14,
            highlightbackground=BORDER,
            highlightthickness=1,
        )
        nav_bar.grid(row=1, column=0, sticky="ew")

        ttk.Label(nav_bar, text="Select Device Menu:", style="Muted.TLabel").pack(
            side="left", padx=(0, 10)
        )
        self.btn_nav_pwm = ttk.Button(
            nav_bar,
            text="Modbus PWM 4CH",
            style="NavActive.TButton",
            command=lambda: self.select_module("PWM"),
        )
        self.btn_nav_pwm.pack(side="left", padx=(0, 6))

        self.btn_nav_relay = ttk.Button(
            nav_bar,
            text="Modbus Relay 8CH (D)",
            style="NavIdle.TButton",
            command=lambda: self.select_module("RELAY"),
        )
        self.btn_nav_relay.pack(side="left")

        ttk.Label(
            nav_bar,
            textvariable=self.active_heading_var,
            style="Val.TLabel",
        ).pack(side="right", padx=6)

        # --- Responsive Paned Body (Top Controls + Bottom Frame Log) ---
        paned = tk.PanedWindow(
            self.root,
            orient="vertical",
            bg=BG_APP,
            sashwidth=6,
            sashrelief="flat",
        )
        paned.grid(row=2, column=0, sticky="nsew", padx=8, pady=6)

        top_scroll_wrap = ttk.Frame(paned, style="App.TFrame")
        top_scroll_wrap.columnconfigure(0, weight=1)
        top_scroll_wrap.rowconfigure(0, weight=1)

        self.main_canvas = tk.Canvas(top_scroll_wrap, bg=BG_APP, highlightthickness=0)
        v_scroll = ttk.Scrollbar(top_scroll_wrap, orient="vertical", command=self.main_canvas.yview)
        self.main_canvas.configure(yscrollcommand=v_scroll.set)
        self.main_canvas.grid(row=0, column=0, sticky="nsew")
        v_scroll.grid(row=0, column=1, sticky="ns")

        content = ttk.Frame(self.main_canvas, style="App.TFrame")
        content.columnconfigure(0, weight=1)
        self._canvas_win = self.main_canvas.create_window((0, 0), window=content, anchor="nw")

        content.bind(
            "<Configure>",
            lambda _e: self.main_canvas.configure(scrollregion=self.main_canvas.bbox("all")),
        )
        self.main_canvas.bind(
            "<Configure>",
            lambda e: self.main_canvas.itemconfigure(self._canvas_win, width=e.width),
        )

        # --- 1. Connection Bar ---
        conn_frame = ttk.LabelFrame(
            content, text="USB-to-RS485 Serial Interface", style="Card.TLabelframe"
        )
        conn_frame.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        conn_frame.columnconfigure(1, weight=1)

        ttk.Label(conn_frame, text="Port:").grid(row=0, column=0, padx=(10, 4), pady=6, sticky="e")
        self.port_combo = ttk.Combobox(
            conn_frame, textvariable=self.port_var, width=18, state="readonly"
        )
        self.port_combo.grid(row=0, column=1, padx=4, pady=6, sticky="ew")
        ttk.Button(conn_frame, text="Refresh", command=self.refresh_ports).grid(
            row=0, column=2, padx=4, pady=6
        )

        ttk.Label(conn_frame, text="Baud:").grid(row=0, column=3, padx=(10, 4), pady=6, sticky="e")
        ttk.Combobox(
            conn_frame,
            textvariable=self.baud_var,
            values=[str(b) for b in BAUD_OPTIONS],
            width=8,
            state="readonly",
        ).grid(row=0, column=4, padx=4, pady=6)

        ttk.Label(conn_frame, text="Parity:").grid(row=0, column=5, padx=(8, 4), pady=6, sticky="e")
        ttk.Combobox(
            conn_frame,
            textvariable=self.parity_var,
            values=PARITY_OPTIONS,
            width=7,
            state="readonly",
        ).grid(row=0, column=6, padx=4, pady=6)

        self.connect_btn = ttk.Button(
            conn_frame, text="Connect", style="Accent.TButton", command=self.toggle_connection
        )
        self.connect_btn.grid(row=0, column=7, padx=10, pady=6)

        # --- 2. Device Info & Configuration ---
        top_frame = ttk.Frame(content, style="App.TFrame")
        top_frame.grid(row=1, column=0, sticky="ew", pady=(0, 6))
        top_frame.columnconfigure(0, weight=1)
        top_frame.columnconfigure(1, weight=1)

        dev_frame = ttk.LabelFrame(
            top_frame, text="Current Device Status & Bus Scanner", style="Card.TLabelframe"
        )
        dev_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 4))
        for c in (1, 3):
            dev_frame.columnconfigure(c, weight=1)

        ttk.Label(dev_frame, text="Target Slave ID:").grid(
            row=0, column=0, sticky="e", padx=6, pady=4
        )
        ttk.Entry(dev_frame, textvariable=self.slave_id_var, width=8).grid(
            row=0, column=1, sticky="w", padx=4, pady=4
        )
        ttk.Button(
            dev_frame, text="Read Device Info", style="Accent.TButton", command=self.read_device_info
        ).grid(row=0, column=2, columnspan=2, sticky="w", padx=6, pady=4)

        ttk.Label(dev_frame, text="Current ID:", style="Muted.TLabel").grid(
            row=1, column=0, sticky="e", padx=6, pady=2
        )
        ttk.Label(dev_frame, textvariable=self.info_id_var, style="Val.TLabel").grid(
            row=1, column=1, sticky="w", padx=4, pady=2
        )
        ttk.Label(dev_frame, text="FW Version:", style="Muted.TLabel").grid(
            row=1, column=2, sticky="e", padx=6, pady=2
        )
        ttk.Label(dev_frame, textvariable=self.info_fw_var, style="Val.TLabel").grid(
            row=1, column=3, sticky="w", padx=4, pady=2
        )

        ttk.Label(dev_frame, text="Baud Rate:", style="Muted.TLabel").grid(
            row=2, column=0, sticky="e", padx=6, pady=2
        )
        ttk.Label(dev_frame, textvariable=self.info_baud_var, style="Val.TLabel").grid(
            row=2, column=1, sticky="w", padx=4, pady=2
        )
        ttk.Label(dev_frame, text="Parity:", style="Muted.TLabel").grid(
            row=2, column=2, sticky="e", padx=6, pady=2
        )
        ttk.Label(dev_frame, textvariable=self.info_parity_var, style="Val.TLabel").grid(
            row=2, column=3, sticky="w", padx=4, pady=2
        )

        ttk.Label(dev_frame, text="Scan 1..").grid(row=3, column=0, sticky="e", padx=6, pady=4)
        ttk.Entry(dev_frame, textvariable=self.scan_max_var, width=8).grid(
            row=3, column=1, sticky="w", padx=4, pady=4
        )
        ttk.Button(dev_frame, text="Scan RS485 Bus", command=self.scan_bus).grid(
            row=3, column=2, columnspan=2, sticky="w", padx=6, pady=4
        )

        self.scan_chips_frame = ttk.Frame(dev_frame, style="Card.TFrame")
        self.scan_chips_frame.grid(row=4, column=0, columnspan=4, sticky="ew", padx=6, pady=(0, 6))

        cfg_frame = ttk.LabelFrame(
            top_frame,
            text="Change Slave ID (0x4000) & Serial Settings (0x2000)",
            style="Card.TLabelframe",
        )
        cfg_frame.grid(row=0, column=1, sticky="nsew", padx=(4, 0))
        cfg_frame.columnconfigure(2, weight=1)

        ttk.Label(cfg_frame, text="New Slave ID (1–247):").grid(
            row=0, column=0, sticky="e", padx=6, pady=5
        )
        ttk.Entry(cfg_frame, textvariable=self.new_slave_id_var, width=7).grid(
            row=0, column=1, sticky="w", padx=4, pady=5
        )
        ttk.Checkbutton(
            cfg_frame,
            text="Broadcast (0x00, 1 slave)",
            variable=self.use_broadcast_var,
        ).grid(row=0, column=2, padx=4, pady=5, sticky="w")
        ttk.Button(
            cfg_frame, text="Write Slave ID", style="Accent.TButton", command=self.write_slave_id
        ).grid(row=0, column=3, padx=6, pady=5)

        ttk.Label(cfg_frame, text="New Baud:").grid(row=1, column=0, sticky="e", padx=6, pady=5)
        ttk.Combobox(
            cfg_frame,
            textvariable=self.new_baud_var,
            values=[str(b) for b in BAUD_OPTIONS],
            width=8,
            state="readonly",
        ).grid(row=1, column=1, sticky="w", padx=4, pady=5)

        ttk.Label(cfg_frame, text="New Parity:").grid(row=1, column=2, sticky="e", padx=6, pady=5)
        ttk.Combobox(
            cfg_frame,
            textvariable=self.new_parity_var,
            values=PARITY_OPTIONS,
            width=8,
            state="readonly",
        ).grid(row=1, column=3, sticky="w", padx=6, pady=5)

        ttk.Button(
            cfg_frame,
            text="Write Baud & Parity (Saved in EEPROM)",
            command=self.write_serial_params,
        ).grid(row=2, column=0, columnspan=2, sticky="ew", padx=(8, 4), pady=8)

        ttk.Button(
            cfg_frame,
            text="Reset to Factory Defaults",
            style="Danger.TButton",
            command=self.factory_reset_module,
        ).grid(row=2, column=2, columnspan=2, sticky="ew", padx=(4, 8), pady=8)

        # --- 3. Separate Module Views (Switched via Menu / Nav Bar) ---
        self.module_container = ttk.Frame(content, style="App.TFrame")
        self.module_container.grid(row=2, column=0, sticky="ew")
        self.module_container.columnconfigure(0, weight=1)

        self.pwm_view = ttk.LabelFrame(
            self.module_container,
            text="Modbus PWM 4CH — Frequency, Duty Cycle & Output Test",
            style="Card.TLabelframe",
        )
        self.relay_view = ttk.LabelFrame(
            self.module_container,
            text="Modbus Relay 8CH (D) — Outputs, Channel Modes & Digital Inputs",
            style="Card.TLabelframe",
        )

        self._build_pwm_view()
        self._build_relay_view()

        # --- 4. Bottom Frame Log (Resizable via PanedWindow) ---
        log_frame = ttk.LabelFrame(
            paned, text="Modbus RTU Frame Monitor", style="Card.TLabelframe"
        )
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(1, weight=1)

        log_bar = ttk.Frame(log_frame, style="Card.TFrame")
        log_bar.grid(row=0, column=0, columnspan=2, sticky="ew", padx=8, pady=(4, 0))
        ttk.Label(log_bar, text="Live Hex TX / RX & Diagnostics", style="Muted.TLabel").pack(
            side="left"
        )
        ttk.Button(log_bar, text="Clear Log", command=self._clear_log).pack(side="right")

        self.log_text = tk.Text(
            log_frame,
            height=7,
            state="disabled",
            wrap="word",
            bg=BG_LOG,
            fg=TEXT_MAIN,
            insertbackground=TEXT_MAIN,
            relief="solid",
            bd=1,
            font=("Consolas", 9),
            padx=8,
            pady=6,
        )
        self.log_text.tag_configure("tx", foreground="#0369a1")
        self.log_text.tag_configure("rx", foreground="#15803d")
        self.log_text.tag_configure("err", foreground="#dc2626")
        self.log_text.tag_configure("info", foreground="#b45309")

        log_scroll = ttk.Scrollbar(log_frame, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=log_scroll.set)
        self.log_text.grid(row=1, column=0, sticky="nsew", padx=(8, 0), pady=6)
        log_scroll.grid(row=1, column=1, sticky="ns", padx=(0, 8), pady=6)

        paned.add(top_scroll_wrap, stretch="always", minsize=340)
        paned.add(log_frame, stretch="never", minsize=130)

    def _build_pwm_view(self) -> None:
        self.pwm_view.columnconfigure(0, weight=1)
        top_bar = ttk.Frame(self.pwm_view, style="Card.TFrame")
        top_bar.grid(row=0, column=0, sticky="ew", padx=10, pady=8)
        ttk.Button(
            top_bar, text="Read CH1..CH4", style="Accent.TButton", command=self.pwm_read_all
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            top_bar, text="Write All CH1..CH4", style="Success.TButton", command=self.pwm_write_all
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            top_bar, text="All Channels 0%", style="Danger.TButton", command=self.pwm_zero_all
        ).pack(side="left")

        grid = ttk.Frame(self.pwm_view, style="Card.TFrame")
        grid.grid(row=1, column=0, sticky="ew", padx=10, pady=(0, 10))
        grid.columnconfigure(3, weight=1)

        for ch in range(4):
            ttk.Label(grid, text=f"CH{ch + 1} Freq (Hz):").grid(
                row=ch, column=0, padx=6, pady=5, sticky="e"
            )
            ttk.Entry(grid, textvariable=self.pwm_freq_vars[ch], width=9).grid(
                row=ch, column=1, padx=4, pady=5
            )
            ttk.Label(grid, text="Duty (%):").grid(
                row=ch, column=2, padx=(10, 4), pady=5, sticky="e"
            )
            ttk.Scale(
                grid,
                from_=0.0,
                to=100.0,
                variable=self.pwm_duty_vars[ch],
                command=lambda v, c=ch: self.pwm_duty_entry_vars[c].set(f"{float(v):.1f}"),
            ).grid(row=ch, column=3, sticky="ew", padx=6, pady=5)
            ttk.Entry(grid, textvariable=self.pwm_duty_entry_vars[ch], width=8).grid(
                row=ch, column=4, padx=4, pady=5
            )
            ttk.Button(
                grid,
                text="Write CH",
                style="Accent.TButton",
                command=lambda c=ch: self.pwm_write_channel(c),
            ).grid(row=ch, column=5, padx=4, pady=5)
            ttk.Button(
                grid,
                text="0%",
                width=4,
                style="Danger.TButton",
                command=lambda c=ch: self.pwm_zero_channel(c),
            ).grid(row=ch, column=6, padx=4, pady=5)

    def _build_relay_view(self) -> None:
        self.relay_view.columnconfigure(0, weight=1)
        top_bar = ttk.Frame(self.relay_view, style="Card.TFrame")
        top_bar.grid(row=0, column=0, sticky="ew", padx=10, pady=8)
        ttk.Button(
            top_bar, text="Read Relays (0x01)", style="Accent.TButton", command=self.relay_read_all
        ).pack(side="left", padx=(0, 6))
        ttk.Button(
            top_bar, text="Read Modes (0x03)", style="Accent.TButton", command=self.relay_read_modes
        ).pack(side="left", padx=(0, 6))
        ttk.Button(
            top_bar,
            text="Read Inputs DI (0x02)",
            style="Accent.TButton",
            command=self.relay_read_inputs,
        ).pack(side="left", padx=(0, 16))
        ttk.Button(
            top_bar,
            text="All ON",
            style="Success.TButton",
            command=lambda: self.relay_write_all(0xFF00),
        ).pack(side="left", padx=3)
        ttk.Button(
            top_bar,
            text="All OFF",
            style="Danger.TButton",
            command=lambda: self.relay_write_all(0x0000),
        ).pack(side="left", padx=3)
        ttk.Button(
            top_bar, text="All Toggle", command=lambda: self.relay_write_all(0x5500)
        ).pack(side="left", padx=3)

        mode_all_bar = ttk.Frame(self.relay_view, style="Card.TFrame")
        mode_all_bar.grid(row=1, column=0, sticky="ew", padx=10, pady=(0, 6))
        ttk.Label(mode_all_bar, text="Batch Mode (CH1..CH8):").pack(side="left", padx=(0, 6))
        ttk.Combobox(
            mode_all_bar,
            textvariable=self.relay_all_mode_var,
            values=RELAY_MODES,
            width=26,
            state="readonly",
        ).pack(side="left", padx=(0, 6))
        ttk.Button(
            mode_all_bar, text="Apply Mode to All", command=self.relay_set_all_modes
        ).pack(side="left")

        grid = ttk.Frame(self.relay_view, style="Card.TFrame")
        grid.grid(row=2, column=0, sticky="ew", padx=10, pady=(0, 10))
        grid.columnconfigure(5, weight=1)

        headers = [
            "Channel",
            "Relay",
            "ON",
            "OFF",
            "Toggle",
            "Channel Mode (0x1000..0x1007)",
            "Apply",
            "DI State",
        ]
        for c, h in enumerate(headers):
            ttk.Label(grid, text=h, style="Muted.TLabel").grid(row=0, column=c, padx=4, pady=3)

        self.relay_badges.clear()
        self.di_badges.clear()
        for ch in range(8):
            r = ch + 1
            ttk.Label(grid, text=f"CH{ch + 1}").grid(row=r, column=0, padx=8, pady=2)

            r_badge = tk.Label(
                grid,
                textvariable=self.relay_state_vars[ch],
                width=5,
                bg=BADGE_OFF_BG,
                fg=BADGE_OFF_FG,
                font=("Segoe UI", 8, "bold"),
                pady=2,
            )
            r_badge.grid(row=r, column=1, padx=4, pady=2)
            self.relay_badges.append(r_badge)

            ttk.Button(
                grid,
                text="ON",
                width=4,
                style="Success.TButton",
                command=lambda c=ch: self.relay_write_ch(c + 1, 0xFF00),
            ).grid(row=r, column=2, padx=2, pady=2)
            ttk.Button(
                grid,
                text="OFF",
                width=4,
                style="Danger.TButton",
                command=lambda c=ch: self.relay_write_ch(c + 1, 0x0000),
            ).grid(row=r, column=3, padx=2, pady=2)
            ttk.Button(
                grid,
                text="Toggle",
                width=6,
                command=lambda c=ch: self.relay_write_ch(c + 1, 0x5500),
            ).grid(row=r, column=4, padx=2, pady=2)
            ttk.Combobox(
                grid,
                textvariable=self.relay_mode_vars[ch],
                values=RELAY_MODES,
                state="readonly",
            ).grid(row=r, column=5, sticky="ew", padx=6, pady=2)
            ttk.Button(
                grid,
                text="Set Mode",
                style="Accent.TButton",
                command=lambda c=ch: self.relay_set_mode(c + 1),
            ).grid(row=r, column=6, padx=4, pady=2)

            di_badge = tk.Label(
                grid,
                textvariable=self.di_state_vars[ch],
                width=6,
                bg=BADGE_OFF_BG,
                fg=BADGE_OFF_FG,
                font=("Segoe UI", 8, "bold"),
                pady=2,
            )
            di_badge.grid(row=r, column=7, padx=6, pady=2)
            self.di_badges.append(di_badge)

    def select_module(self, module: str) -> None:
        self.active_module = module
        if module == "PWM":
            self.relay_view.grid_forget()
            self.pwm_view.grid(row=0, column=0, sticky="ew")
            self.btn_nav_pwm.configure(style="NavActive.TButton")
            self.btn_nav_relay.configure(style="NavIdle.TButton")
            self.active_heading_var.set("Modbus PWM 4CH — Active View")
            if self.slave_id_var.get().strip() == "1":
                self.slave_id_var.set("2")
        else:
            self.pwm_view.grid_forget()
            self.relay_view.grid(row=0, column=0, sticky="ew")
            self.btn_nav_pwm.configure(style="NavIdle.TButton")
            self.btn_nav_relay.configure(style="NavActive.TButton")
            self.active_heading_var.set("Modbus Relay 8CH (D) — Active View")
            if self.slave_id_var.get().strip() == "2":
                self.slave_id_var.set("1")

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
            messagebox.showwarning("No Port", "Select a USB-to-RS485 serial port first.")
            return
        try:
            baud = int(self.baud_var.get())
            parity = SERIAL_PARITY_MAP[self.parity_var.get()]
            self.ser = serial.Serial(port, baudrate=baud, parity=parity, timeout=0.15)
        except Exception as exc:
            messagebox.showerror("Connection Failed", str(exc))
            return

        self.connect_btn.configure(text="Disconnect", style="Danger.TButton")
        self.conn_status_var.set(f"CONNECTED  ({port} @ {baud})")
        self.status_pill.configure(bg=GREEN)
        self._log(f"[GUI] Connected to {port} @ {baud} {self.parity_var.get()}\n", "info")

    def _disconnect(self) -> None:
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.connect_btn.configure(text="Connect", style="Accent.TButton")
        self.conn_status_var.set("DISCONNECTED")
        self.status_pill.configure(bg=RED)
        self._log("[GUI] Disconnected\n", "info")

    def _get_slave_id(self) -> int | None:
        try:
            sid = int(self.slave_id_var.get().strip())
            if 1 <= sid <= 247:
                return sid
        except ValueError:
            pass
        messagebox.showerror("Invalid Slave ID", "Enter a Slave ID between 1 and 247.")
        return None

    def _modbus_exchange(self, pdu: bytes, slave_id: int, timeout_s: float = 0.25) -> bytes | None:
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Not Connected", "Connect to USB-to-RS485 first.")
            return None

        tx = append_crc(bytes([slave_id]) + pdu)
        with self.bus_lock:
            self.ser.reset_input_buffer()
            self.ser.write(tx)
            self.ser.flush()
            self._log(f"TX: {fmt_hex(tx)}\n", "tx")

            deadline = time.monotonic() + timeout_s
            rx = bytearray()
            last_rx = time.monotonic()
            while time.monotonic() < deadline:
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if chunk:
                    rx.extend(chunk)
                    last_rx = time.monotonic()
                    deadline = min(deadline, last_rx + 0.04)
                elif rx and (time.monotonic() - last_rx) >= 0.03:
                    break

        rx_bytes = bytes(rx)
        self._log(
            f"RX: {fmt_hex(rx_bytes) if rx_bytes else '(timeout)'}\n",
            "rx" if rx_bytes else "err",
        )
        if not rx_bytes:
            return None
        if not verify_crc(rx_bytes):
            self._log("[ERR] CRC mismatch\n", "err")
            return None
        if slave_id != 0 and rx_bytes[0] != slave_id:
            self._log(f"[ERR] Unexpected slave ID {rx_bytes[0]}\n", "err")
            return None
        if rx_bytes[1] & 0x80:
            exc_code = rx_bytes[2] if len(rx_bytes) > 2 else 0
            self._log(f"[ERR] Modbus exception 0x{exc_code:02X}\n", "err")
            return None
        return rx_bytes

    def read_device_info(self) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return

        rx_id = self._modbus_exchange(bytes([0x03, 0x40, 0x00, 0x00, 0x01]), sid)
        if rx_id and len(rx_id) >= 7:
            self.info_id_var.set(str((rx_id[3] << 8) | rx_id[4]))

        rx_fw = self._modbus_exchange(bytes([0x03, 0x80, 0x00, 0x00, 0x01]), sid)
        if rx_fw and len(rx_fw) >= 7:
            ver = (rx_fw[3] << 8) | rx_fw[4]
            self.info_fw_var.set(f"V{ver // 100}.{ver % 100:02d}")

        rx_ser = self._modbus_exchange(bytes([0x03, 0x20, 0x00, 0x00, 0x01]), sid)
        if rx_ser and len(rx_ser) >= 7:
            parity_code = rx_ser[3]
            baud_code = rx_ser[4]
            p_name = CODE_TO_PARITY.get(parity_code, f"Code {parity_code}")
            b_val = CODE_TO_BAUD.get(baud_code, 0)
            self.info_parity_var.set(p_name)
            self.info_baud_var.set(str(b_val) if b_val else f"Code {baud_code}")
            if p_name in PARITY_OPTIONS:
                self.new_parity_var.set(p_name)
            if b_val in BAUD_OPTIONS:
                self.new_baud_var.set(str(b_val))

        if self.active_module == "RELAY":
            self.relay_read_all()
            self.relay_read_modes()
            self.relay_read_inputs()
        else:
            self.pwm_read_all()

    def _render_scan_chips(self, found: list[tuple[int, str]]) -> None:
        for child in self.scan_chips_frame.winfo_children():
            child.destroy()
        if not found:
            ttk.Label(
                self.scan_chips_frame, text="No devices found on RS485.", style="Muted.TLabel"
            ).pack(side="left")
            return
        ttk.Label(self.scan_chips_frame, text="Found:", style="Muted.TLabel").pack(
            side="left", padx=(0, 6)
        )
        for sid, fw in found:
            ttk.Button(
                self.scan_chips_frame,
                text=f"ID {sid} ({fw})",
                style="Success.TButton",
                command=lambda s=sid: self._select_scanned_id(s),
            ).pack(side="left", padx=3)

    def _select_scanned_id(self, sid: int) -> None:
        self.slave_id_var.set(str(sid))
        self.read_device_info()

    def scan_bus(self) -> None:
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Not Connected", "Connect to USB-to-RS485 first.")
            return
        try:
            max_id = max(1, min(247, int(self.scan_max_var.get().strip())))
        except ValueError:
            messagebox.showerror("Invalid Range", "Enter max ID between 1 and 247.")
            return

        def worker() -> None:
            self._log(f"[SCAN] Scanning Slave IDs 1..{max_id}...\n", "info")
            found: list[tuple[int, str]] = []
            for sid in range(1, max_id + 1):
                rx = self._modbus_exchange(
                    bytes([0x03, 0x80, 0x00, 0x00, 0x01]), sid, timeout_s=0.10
                )
                if rx and len(rx) >= 7:
                    ver = (rx[3] << 8) | rx[4]
                    fw = f"V{ver // 100}.{ver % 100:02d}"
                    found.append((sid, fw))
                    self._log(f"[SCAN] Found Slave ID {sid} ({fw})\n", "info")
            self.root.after(0, lambda f=found: self._render_scan_chips(f))
            if found:
                first_id = str(found[0][0])
                self.root.after(0, lambda: self.slave_id_var.set(first_id))

        threading.Thread(target=worker, daemon=True).start()

    def write_slave_id(self) -> None:
        try:
            new_id = int(self.new_slave_id_var.get().strip())
            if not (1 <= new_id <= 247):
                raise ValueError
        except ValueError:
            messagebox.showerror("Invalid ID", "New Slave ID must be 1..247.")
            return

        tx_id = 0 if self.use_broadcast_var.get() else self._get_slave_id()
        if tx_id is None:
            return

        pdu = bytes([0x06, 0x40, 0x00, (new_id >> 8) & 0xFF, new_id & 0xFF])
        rx = self._modbus_exchange(pdu, tx_id)
        if rx:
            self.slave_id_var.set(str(new_id))
            self.info_id_var.set(str(new_id))
            self._log(f"[OK] Slave ID changed to {new_id}\n", "info")

    def write_serial_params(self) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        p_code = PARITY_TO_CODE[self.new_parity_var.get()]
        b_code = BAUD_TO_CODE[int(self.new_baud_var.get())]
        pdu = bytes([0x06, 0x20, 0x00, p_code, b_code])
        rx = self._modbus_exchange(pdu, sid)
        if rx:
            self._log(
                f"[OK] Saved Baud={self.new_baud_var.get()}, Parity={self.new_parity_var.get()} to EEPROM.\n",
                "info",
            )

    def factory_reset_module(self) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        mod_name = "PWM 4CH" if self.active_module == "PWM" else "Relay 8CH (D)"
        if not messagebox.askyesno(
            "Confirm Factory Reset",
            f"Reset {mod_name} (Slave ID {sid}) to defaults?\n\n"
            "• Outputs: All OFF / 0%\n"
            "• Relay Modes (if Relay): Normal (0)\n"
            "• Baud / Parity: 9600 / None\n"
            "• Slave ID: 1",
        ):
            return

        if self.active_module == "RELAY":
            self._modbus_exchange(bytes([0x05, 0x00, 0xFF, 0x00, 0x00]), sid)
            for ch in range(8):
                self.relay_mode_vars[ch].set(RELAY_MODES[0])
                reg = 0x1000 + ch
                self._modbus_exchange(bytes([0x06, (reg >> 8) & 0xFF, reg & 0xFF, 0x00, 0x00]), sid)
            self.relay_read_all()
        else:
            for ch in range(4):
                self.pwm_freq_vars[ch].set("1000.0")
            self.pwm_zero_all()

        self._modbus_exchange(bytes([0x06, 0x20, 0x00, 0x00, 0x01]), sid)
        rx_id = self._modbus_exchange(bytes([0x06, 0x40, 0x00, 0x00, 0x01]), sid)
        if rx_id:
            self.slave_id_var.set("1")
            self.info_id_var.set("1")
            self.new_baud_var.set("9600")
            self.new_parity_var.set("None")
            self._log(f"[OK] {mod_name} reset to factory defaults (ID=1, 9600 8N1).\n", "info")

    def pwm_read_all(self) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        rx = self._modbus_exchange(bytes([0x03, 0x00, 0x00, 0x00, 12]), sid)
        if not rx or len(rx) < 29:
            return
        data = rx[3:27]
        for ch in range(4):
            off = ch * 6
            freq_x100 = (
                (data[off] << 24)
                | (data[off + 1] << 16)
                | (data[off + 2] << 8)
                | data[off + 3]
            )
            duty_x100 = (data[off + 4] << 8) | data[off + 5]
            self.pwm_freq_vars[ch].set(f"{freq_x100 / 100.0:.2f}")
            duty = duty_x100 / 100.0
            self.pwm_duty_vars[ch].set(duty)
            self.pwm_duty_entry_vars[ch].set(f"{duty:.1f}")

    def pwm_write_channel(self, ch_idx: int) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        try:
            freq = float(self.pwm_freq_vars[ch_idx].get().strip())
            duty = float(self.pwm_duty_entry_vars[ch_idx].get().strip())
            if not (1.0 <= freq <= 200000.0 and 0.0 <= duty <= 100.0):
                raise ValueError
        except ValueError:
            messagebox.showerror("Invalid Value", "Freq: 1..200000 Hz, Duty: 0..100 %.")
            return

        self.pwm_duty_vars[ch_idx].set(duty)
        freq_x100 = int(round(freq * 100.0))
        duty_x100 = int(round(duty * 100.0))
        reg = ch_idx * 3
        pdu = bytes([
            0x10, (reg >> 8) & 0xFF, reg & 0xFF, 0x00, 0x03, 0x06,
            (freq_x100 >> 24) & 0xFF, (freq_x100 >> 16) & 0xFF,
            (freq_x100 >> 8) & 0xFF, freq_x100 & 0xFF,
            (duty_x100 >> 8) & 0xFF, duty_x100 & 0xFF,
        ])
        self._modbus_exchange(pdu, sid)

    def pwm_zero_channel(self, ch_idx: int) -> None:
        self.pwm_duty_vars[ch_idx].set(0.0)
        self.pwm_duty_entry_vars[ch_idx].set("0.0")
        self.pwm_write_channel(ch_idx)

    def pwm_write_all(self) -> None:
        for ch in range(4):
            self.pwm_write_channel(ch)

    def pwm_zero_all(self) -> None:
        for ch in range(4):
            self.pwm_zero_channel(ch)

    def relay_read_all(self) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        rx = self._modbus_exchange(bytes([0x01, 0x00, 0x00, 0x00, 0x08]), sid)
        if rx and len(rx) >= 6:
            mask = rx[3]
            for ch in range(8):
                is_on = bool(mask & (1 << ch))
                self.relay_state_vars[ch].set("ON" if is_on else "OFF")
                self.relay_badges[ch].configure(
                    bg=GREEN if is_on else BADGE_OFF_BG,
                    fg="#ffffff" if is_on else BADGE_OFF_FG,
                )

    def relay_write_ch(self, ch_num: int, val: int) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        pdu = bytes([0x05, 0x00, ch_num - 1, (val >> 8) & 0xFF, val & 0xFF])
        rx = self._modbus_exchange(pdu, sid)
        if rx:
            self.relay_read_all()

    def relay_write_all(self, val: int) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        pdu = bytes([0x05, 0x00, 0xFF, (val >> 8) & 0xFF, val & 0xFF])
        rx = self._modbus_exchange(pdu, sid)
        if rx:
            self.relay_read_all()

    def relay_read_modes(self) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        rx = self._modbus_exchange(bytes([0x03, 0x10, 0x00, 0x00, 0x08]), sid)
        if rx and len(rx) >= 21:
            for ch in range(8):
                mode_val = (rx[3 + ch * 2] << 8) | rx[4 + ch * 2]
                if 0 <= mode_val < len(RELAY_MODES):
                    self.relay_mode_vars[ch].set(RELAY_MODES[mode_val])

    def relay_set_mode(self, ch_num: int) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        mode_idx = int(self.relay_mode_vars[ch_num - 1].get().split(":")[0])
        reg = 0x1000 + (ch_num - 1)
        pdu = bytes([0x06, (reg >> 8) & 0xFF, reg & 0xFF, 0x00, mode_idx])
        self._modbus_exchange(pdu, sid)

    def relay_set_all_modes(self) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        mode_idx = int(self.relay_all_mode_var.get().split(":")[0])
        for ch in range(8):
            self.relay_mode_vars[ch].set(RELAY_MODES[mode_idx])
            reg = 0x1000 + ch
            self._modbus_exchange(bytes([0x06, (reg >> 8) & 0xFF, reg & 0xFF, 0x00, mode_idx]), sid)

    def relay_read_inputs(self) -> None:
        sid = self._get_slave_id()
        if sid is None:
            return
        rx = self._modbus_exchange(bytes([0x02, 0x00, 0x00, 0x00, 0x08]), sid)
        if rx and len(rx) >= 6:
            mask = rx[3]
            for ch in range(8):
                high = bool(mask & (1 << ch))
                self.di_state_vars[ch].set("HIGH" if high else "LOW")
                self.di_badges[ch].configure(
                    bg=ACCENT if high else BADGE_OFF_BG,
                    fg="#ffffff" if high else BADGE_OFF_FG,
                )

    def _log(self, text: str, tag: str = "") -> None:
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.log_queue.put((f"[{stamp}] {text}", tag))

    def _poll_logs(self) -> None:
        while not self.log_queue.empty():
            msg, tag = self.log_queue.get_nowait()
            self.log_text.configure(state="normal")
            if tag:
                self.log_text.insert("end", msg, tag)
            else:
                self.log_text.insert("end", msg)
            self.log_text.see("end")
            self.log_text.configure(state="disabled")
        self.root.after(50, self._poll_logs)

    def _clear_log(self) -> None:
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")

    def _on_close(self) -> None:
        self._disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    ModbusDeviceGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
