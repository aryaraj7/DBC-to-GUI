#!/usr/bin/env python3
"""
CAN Dashboard  —  TS Master-style GUI
======================================
Tabs:
  1. CAN Messages   — live raw hex table
  2. Decoded Signals — DBC-decoded values, real-time
  3. Signal Map      — DBC structure: messages → signals with all properties
  4. ToF 4×4 Grid   — VL53L5CX colour-coded distance grid

Supported CAN interfaces:
  - TOSUN TC1001  : --interface tosun   (requires libTSCANAPI, Windows/Linux)
  - SLCAN/CANable : --interface slcan   --channel COM3  (or /dev/ttyUSBx)
  - PEAK PCAN     : --interface pcan    --channel PCAN_USBBUS1
  - SocketCAN     : --interface socketcan --channel can0
  - Virtual demo  : --interface virtual  (simulated ToF data, no hardware)

Requirements:
    pip install python-can cantools
    pip install libTSCANAPI          (only for TOSUN TC1001)
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import struct
import threading
import time
import math
import random
import sys
import os
from ctypes import c_size_t, c_int, c_uint8
from collections import OrderedDict
from dataclasses import dataclass, field

# ── Dependency gate ────────────────────────────────────────────────────────────
_MISSING = []
try:
    import can
except ImportError:
    _MISSING.append("python-can")
try:
    import cantools
except ImportError:
    _MISSING.append("cantools")

if _MISSING:
    _r = tk.Tk(); _r.withdraw()
    messagebox.showerror(
        "Missing packages",
        "Please install the following and restart:\n\n"
        f"  pip install {' '.join(_MISSING)}")
    _r.destroy(); sys.exit(1)

# ── Optional TOSUN support ────────────────────────────────────────────────────
HAS_TOSUN = False
try:
    from libTSCANAPI import (
        initialize_lib_tsmaster, finalize_lib_tscan,
        tsapp_connect, tsapp_disconnect_all,
        tsapp_configure_baudrate_can,
        tsapp_receive_can_msgs,
        CYCONFIGURATION,
        CYCONFIGURATION as _cy,
        TLIBCAN,
    )
    HAS_TOSUN = True
except ImportError:
    pass
except Exception:
    pass


# ══════════════════════════════════════════════════════════════════════════════
#  CAN bus wrappers  (TOSUN + Virtual demo)
# ══════════════════════════════════════════════════════════════════════════════

class _SimpleMsg:
    """Lightweight CAN message compatible with python-can's Message."""
    __slots__ = ("arbitration_id", "dlc", "data", "timestamp")

    def __init__(self, arb_id, dlc, data, timestamp=0.0):
        self.arbitration_id = arb_id
        self.dlc = dlc
        self.data = data
        self.timestamp = timestamp


class TosunBus:
    """Wrapper around libTSCANAPI that presents a python-can-like interface.
    Works on Windows and Linux only (requires libTSCAN native library)."""

    def __init__(self, channel: str = "", bitrate: int = 500_000):
        if not HAS_TOSUN:
            raise RuntimeError(
                "libTSCANAPI is not installed or not supported on this OS.\n\n"
                "Install with:  pip install libTSCANAPI\n"
                "Supported on:  Windows 64-bit, Linux 64-bit")

        initialize_lib_tsmaster(True, False)
        self._handle = c_size_t(0)
        serial = channel.encode() if channel else b""
        ret = tsapp_connect(serial, self._handle)
        if ret != 0:
            raise RuntimeError(
                f"TOSUN connect failed (code {ret}).\n"
                "Check that TC1001 is plugged in and not in use by TS Master.")

        kbaud = bitrate // 1000
        tsapp_configure_baudrate_can(self._handle, 0, kbaud, True)
        self._alive = True

    def recv(self, timeout: float = 1.0):
        if not self._alive:
            return None
        buf = (TLIBCAN * 1)()
        buf_size = c_int(1)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            buf_size.value = 1
            tsapp_receive_can_msgs(self._handle, buf, buf_size, 0, 0xFF)
            if buf_size.value > 0:
                m = buf[0]
                dlc = min(m.FDLC, 8)
                data = bytes(m.FData[:dlc])
                return _SimpleMsg(m.FIdentifier, dlc, data,
                                  m.FTimeUs / 1_000_000.0)
            time.sleep(0.001)
        return None

    def shutdown(self):
        if self._alive:
            self._alive = False
            try:
                tsapp_disconnect_all()
                finalize_lib_tscan()
            except Exception:
                pass


class VirtualToFBus:
    """Simulates a VL53L5CX sensor sending CAN messages for GUI testing.
    No hardware required — generates realistic distance data."""

    def __init__(self, bitrate: int = 500_000):
        self._alive = True
        self._t0 = time.monotonic()
        self._frame = 0
        self._q: list[_SimpleMsg] = []
        self._next_gen = 0.0

    def _generate_frame(self):
        """Generate one set of CAN messages (0x411–0x415) with simulated data."""
        t = time.monotonic() - self._t0
        ts = time.monotonic()
        self._frame += 1

        for row in range(4):
            payload = bytearray(8)
            for col in range(4):
                zone = row * 4 + col
                # Simulate varying distances per zone
                base = 80 + 60 * math.sin(t * 0.5 + zone * 0.4)
                wave = 40 * math.sin(t * 1.2 + zone * 0.7)
                dist = int(max(5, min(400, base + wave)))

                # Occasionally simulate no-target or sigma-high
                r = random.random()
                if r < 0.03:
                    status = 3; dist = 511  # No target
                elif r < 0.06:
                    status = 1              # Sigma high
                else:
                    status = 0              # Valid

                word = (dist & 0x1FF) | ((status & 0x03) << 9)
                struct.pack_into('<H', payload, col * 2, word)

            msg_id = 0x411 + row
            self._q.append(_SimpleMsg(msg_id, 8, bytes(payload), ts))

        # Status message (0x415)
        status_payload = bytearray(7)
        status_payload[0] = 16          # resolution = 16 zones
        status_payload[1] = 10          # frequency = 10 Hz
        status_payload[2] = 0           # sensor status = OK
        struct.pack_into('<H', status_payload, 3, self._frame & 0xFFFF)
        struct.pack_into('<H', status_payload, 5, 0)  # error count
        self._q.append(_SimpleMsg(0x415, 7, bytes(status_payload), ts))

    def recv(self, timeout: float = 1.0):
        if not self._alive:
            return None
        now = time.monotonic()
        # Generate a new batch every 100ms (10 Hz)
        if now >= self._next_gen:
            self._generate_frame()
            self._next_gen = now + 0.1

        if self._q:
            return self._q.pop(0)

        # Wait a bit then check again
        time.sleep(min(0.02, timeout))
        return None

    def shutdown(self):
        self._alive = False


# ── Palette ────────────────────────────────────────────────────────────────────
C_BG      = "#1e1e2e"
C_PANEL   = "#252535"
C_PANEL2  = "#181825"
C_SEL     = "#313150"
C_FG      = "#cdd6f4"
C_FG2     = "#a6adc8"
C_ACCENT  = "#89b4fa"
C_GREEN   = "#a6e3a1"
C_YELLOW  = "#f9e2af"
C_RED     = "#f38ba8"
C_BORDER  = "#45475a"

# ── Font sizes ─────────────────────────────────────────────────────────────────
F_BASE    = 15
F_SMALL   = 14
F_HEADING = 15
F_BOLD    = 15
F_TINY    = 13

# ── ToF status map ─────────────────────────────────────────────────────────────
_STATUS_MAP = {"Valid": 0, "Sigma_High": 1, "Error": 2, "No_Target": 3}


# ══════════════════════════════════════════════════════════════════════════════
#  Shared data model
# ══════════════════════════════════════════════════════════════════════════════

@dataclass
class MsgEntry:
    arb_id:    int
    name:      str   = ""
    dlc:       int   = 0
    data:      bytes = b""
    count:     int   = 0
    last_ts:   float = 0.0
    period_ms: float = 0.0
    decoded:   dict  = field(default_factory=dict)


class AppState:
    def __init__(self):
        self._lock      = threading.Lock()
        self.messages:  OrderedDict[int, MsgEntry] = OrderedDict()
        self.connected  = False
        self.total_msgs = 0
        self.msg_rate   = 0
        self._rate_n    = 0
        self._rate_ts   = time.monotonic()

    def on_message(self, msg, db=None):
        now = time.monotonic()
        arb = msg.arbitration_id
        raw = bytes(msg.data)
        with self._lock:
            if arb not in self.messages:
                name = ""
                if db:
                    try:
                        name = db.get_message_by_frame_id(arb).name
                    except Exception:
                        pass
                self.messages[arb] = MsgEntry(
                    arb_id=arb, name=name, dlc=msg.dlc,
                    data=raw, count=1, last_ts=now)
            else:
                e           = self.messages[arb]
                e.period_ms = (now - e.last_ts) * 1000
                e.last_ts   = now
                e.dlc       = msg.dlc
                e.data      = raw
                e.count    += 1
                if db and e.name:
                    try:
                        e.decoded = db.decode_message(arb, raw)
                    except Exception:
                        pass
            self.total_msgs += 1
            self._rate_n    += 1
            elapsed = now - self._rate_ts
            if elapsed >= 1.0:
                self.msg_rate = int(self._rate_n / elapsed)
                self._rate_n  = 0
                self._rate_ts = now

    def snapshot(self):
        with self._lock:
            return (list(self.messages.values()),
                    self.connected, self.msg_rate, self.total_msgs)

    def set_connected(self, v: bool):
        with self._lock:
            self.connected = v

    def clear(self):
        with self._lock:
            self.messages.clear()
            self.total_msgs = 0
            self._rate_n    = 0


# ══════════════════════════════════════════════════════════════════════════════
#  ToF zone cell widget
# ══════════════════════════════════════════════════════════════════════════════

def _zone_style(dist: int, status: int):
    if status == 3 or dist >= 511:
        return "#161b22", "#2e3440", "#2e3440", "NO TARGET", "#3a3a5a"
    if status == 2:
        return "#200000", "#ff4444", "#cc2222", "ERROR", "#ff6666"
    if   dist <=  50: bg, dc = "#400000", "#ff7070"
    elif dist <= 100: bg, dc = "#402000", "#ff9944"
    elif dist <= 200: bg, dc = "#383500", "#f0d000"
    elif dist <= 300: bg, dc = "#003018", "#44ee88"
    else:             bg, dc = "#001535", "#449eff"
    if status == 1:
        return bg, dc, dc, "SIGMA HIGH", "#ffcc00"
    return bg, dc, dc, "VALID", dc


class ZoneCell(tk.Frame):
    W, H = 190, 155

    def __init__(self, parent, zone_idx: int):
        super().__init__(parent, width=self.W, height=self.H,
                         bg=C_PANEL, highlightbackground=C_BORDER,
                         highlightthickness=1)
        self.pack_propagate(False)
        self._lbl_z = tk.Label(self, text=f"Z{zone_idx}",
                                font=("Helvetica", F_TINY, "bold"),
                                fg="#44446a", bg=C_PANEL, anchor="w")
        self._lbl_z.pack(anchor="nw", padx=8, pady=(8, 0))
        self._lbl_d = tk.Label(self, text="---",
                                font=("Helvetica", 32, "bold"),
                                fg="#2e3440", bg=C_PANEL)
        self._lbl_d.pack(expand=True)
        self._lbl_u = tk.Label(self, text="",
                                font=("Helvetica", F_BASE),
                                fg="#2e3440", bg=C_PANEL)
        self._lbl_u.pack()
        self._lbl_s = tk.Label(self, text="NO TARGET",
                                font=("Helvetica", F_TINY),
                                fg="#3a3a5a", bg=C_PANEL)
        self._lbl_s.pack(pady=(0, 8))

    def refresh(self, dist: int, status: int):
        bg, dc, uc, st, sc = _zone_style(dist, status)
        hb = "#2a3040" if (status != 3 and dist < 511) else C_BORDER
        self.configure(bg=bg, highlightbackground=hb)
        self._lbl_z.configure(bg=bg)
        self._lbl_s.configure(text=st, fg=sc, bg=bg)
        if status == 3 or dist >= 511:
            self._lbl_d.configure(text="---", fg=dc, bg=bg)
            self._lbl_u.configure(text="", fg=uc, bg=bg)
        else:
            self._lbl_d.configure(text=str(dist), fg=dc, bg=bg)
            self._lbl_u.configure(text="cm", fg=uc, bg=bg)


# ══════════════════════════════════════════════════════════════════════════════
#  Dark theme
# ══════════════════════════════════════════════════════════════════════════════

def _apply_theme(root):
    s = ttk.Style(root)
    s.theme_use("clam")
    BASE_FONT = ("Helvetica", F_BASE)
    BOLD_FONT = ("Helvetica", F_BOLD, "bold")

    s.configure(".",
                 background=C_BG, foreground=C_FG,
                 bordercolor=C_BORDER, font=BASE_FONT)
    s.configure("TFrame",     background=C_BG)
    s.configure("TLabel",     background=C_BG, foreground=C_FG, font=BASE_FONT)
    s.configure("TButton",    background=C_PANEL, foreground=C_FG,
                bordercolor=C_BORDER, padding=(10, 5), font=BASE_FONT)
    s.map("TButton",          background=[("active", C_SEL)])

    s.configure("Go.TButton", background="#1c4a1c", foreground=C_GREEN,
                bordercolor=C_GREEN, padding=(12, 6), font=BOLD_FONT)
    s.map("Go.TButton",       background=[("active", "#245a24")])
    s.configure("Stop.TButton", background="#3d0000", foreground=C_RED,
                bordercolor=C_RED, padding=(12, 6), font=BOLD_FONT)
    s.map("Stop.TButton",     background=[("active", "#4d0000")])

    s.configure("TEntry",     fieldbackground=C_PANEL, foreground=C_FG,
                bordercolor=C_BORDER, insertcolor=C_FG, font=BASE_FONT)
    s.configure("TCombobox",  fieldbackground=C_PANEL, foreground=C_FG,
                background=C_PANEL, bordercolor=C_BORDER,
                arrowcolor=C_FG2, font=BASE_FONT)
    s.map("TCombobox",        fieldbackground=[("readonly", C_PANEL)])

    s.configure("TNotebook",  background=C_BG, bordercolor=C_BORDER,
                tabmargins=[2, 2, 0, 0])
    s.configure("TNotebook.Tab", background=C_PANEL2, foreground=C_FG2,
                padding=(20, 9), bordercolor=C_BORDER, font=BASE_FONT)
    s.map("TNotebook.Tab",
          background=[("selected", C_BG), ("active", C_PANEL)],
          foreground=[("selected", C_FG)])

    s.configure("Treeview",   background=C_PANEL, foreground=C_FG,
                fieldbackground=C_PANEL, rowheight=36,
                bordercolor=C_BORDER, font=BASE_FONT)
    s.configure("Treeview.Heading", background=C_PANEL2, foreground=C_ACCENT,
                bordercolor=C_BORDER, font=BOLD_FONT)
    s.map("Treeview",
          background=[("selected", C_SEL)],
          foreground=[("selected", C_FG)])

    s.configure("TScrollbar", background=C_PANEL, bordercolor=C_BORDER,
                arrowcolor=C_FG2, troughcolor=C_PANEL2)
    s.configure("TSeparator", background=C_BORDER)
    s.configure("TPanedwindow", background=C_BORDER)


# ══════════════════════════════════════════════════════════════════════════════
#  Main application
# ══════════════════════════════════════════════════════════════════════════════

class CANDashboard(tk.Tk):

    REFRESH_MS = 100

    def __init__(self):
        super().__init__()
        self.title("CAN Dashboard")
        self.geometry("1440x880")
        self.minsize(1100, 680)
        self.configure(bg=C_BG)
        _apply_theme(self)

        self.state       = AppState()
        self.db          = None
        self.bus         = None
        self._stop_evt   = threading.Event()
        self._can_thread = None

        self._build_toolbar()
        self._build_notebook()
        self._build_statusbar()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self._schedule_refresh()

    # ── TOOLBAR ───────────────────────────────────────────────────────────────

    def _build_toolbar(self):
        tb = ttk.Frame(self, padding=(12, 10, 12, 10))
        tb.pack(fill="x", side="top")

        ttk.Label(tb, text="DBC File:", font=("Helvetica", F_BASE)).pack(side="left")
        self._dbc_var = tk.StringVar(value="No file loaded")
        ttk.Entry(tb, textvariable=self._dbc_var,
                  state="readonly", width=26,
                  font=("Helvetica", F_BASE)).pack(side="left", padx=(4, 2))
        ttk.Button(tb, text="Browse…",
                   command=self._browse_dbc).pack(side="left", padx=(0, 14))

        ttk.Separator(tb, orient="vertical").pack(
            side="left", fill="y", padx=6, pady=3)

        ttk.Label(tb, text="Interface:", font=("Helvetica", F_BASE)).pack(side="left", padx=(6, 2))
        _iface_list = ["tosun", "slcan", "pcan", "socketcan",
                       "kvaser", "vector", "virtual (demo)"]
        self._iface_var = tk.StringVar(value="tosun")
        iface_cb = ttk.Combobox(tb, textvariable=self._iface_var, width=14,
                     values=_iface_list,
                     state="readonly",
                     font=("Helvetica", F_BASE))
        iface_cb.pack(side="left", padx=(0, 8))
        iface_cb.bind("<<ComboboxSelected>>", self._on_iface_change)

        ttk.Label(tb, text="Channel:", font=("Helvetica", F_BASE)).pack(side="left", padx=(0, 2))
        self._ch_var = tk.StringVar(value="(auto-detect)")
        self._ch_entry = ttk.Entry(tb, textvariable=self._ch_var,
                  width=22,
                  font=("Helvetica", F_BASE))
        self._ch_entry.pack(side="left", padx=(0, 8))

        ttk.Label(tb, text="Bitrate:", font=("Helvetica", F_BASE)).pack(side="left", padx=(0, 2))
        self._br_var = tk.StringVar(value="500000")
        ttk.Combobox(tb, textvariable=self._br_var, width=9,
                     values=["125000","250000","500000","1000000"],
                     state="readonly",
                     font=("Helvetica", F_BASE)).pack(side="left", padx=(0, 14))

        ttk.Separator(tb, orient="vertical").pack(
            side="left", fill="y", padx=6, pady=3)

        self._conn_btn = ttk.Button(tb, text="▶  Connect",
                                     style="Go.TButton",
                                     command=self._toggle_connect)
        self._conn_btn.pack(side="left", padx=(6, 4))

        ttk.Button(tb, text="Clear",
                   command=self._clear).pack(side="left", padx=4)

    # ── NOTEBOOK ──────────────────────────────────────────────────────────────

    def _build_notebook(self):
        self._nb = ttk.Notebook(self)
        self._nb.pack(fill="both", expand=True, padx=8, pady=(4, 0))
        self._build_tab_messages()
        self._build_tab_signals()
        self._build_tab_sigmap()
        self._build_tab_tof()

    # ── Tab 1: CAN Messages ───────────────────────────────────────────────────

    def _build_tab_messages(self):
        f = ttk.Frame(self._nb)
        self._nb.add(f, text="   CAN Messages   ")

        cols = ("id","name","dlc","data","count","period")
        tv   = ttk.Treeview(f, columns=cols,
                             show="headings", selectmode="browse")
        for cid, hdr, w, anc in [
            ("id",     "ID",            90,  "center"),
            ("name",   "Message Name", 190,  "w"),
            ("dlc",    "DLC",           55,  "center"),
            ("data",   "Data  (Hex)",  340,  "w"),
            ("count",  "Count",         80,  "center"),
            ("period", "Cycle Time",   100,  "center"),
        ]:
            tv.heading(cid, text=hdr)
            tv.column(cid, width=w, anchor=anc, stretch=(cid == "data"))

        vsb = ttk.Scrollbar(f, orient="vertical", command=tv.yview)
        tv.configure(yscrollcommand=vsb.set)
        tv.pack(side="left", fill="both", expand=True)
        vsb.pack(side="right", fill="y")
        tv.tag_configure("alt", background="#1a1a2a")
        self._msg_tree = tv

    # ── Tab 2: Decoded Signals ────────────────────────────────────────────────

    def _build_tab_signals(self):
        f = ttk.Frame(self._nb)
        self._nb.add(f, text="   Decoded Signals   ")

        self._sig_placeholder = ttk.Label(
            f, text="Load a DBC file to see decoded signal values.",
            foreground=C_FG2, background=C_BG,
            font=("Helvetica", F_BASE + 2))
        self._sig_placeholder.pack(expand=True)

        tv = ttk.Treeview(f, columns=("value","unit","raw"),
                           show="tree headings", selectmode="browse")
        tv.heading("#0",    text="Message  /  Signal")
        tv.column( "#0",    width=320, anchor="w")
        tv.heading("value", text="Value")
        tv.column( "value", width=160, anchor="center")
        tv.heading("unit",  text="Unit")
        tv.column( "unit",  width=90,  anchor="center")
        tv.heading("raw",   text="Raw")
        tv.column( "raw",   width=100, anchor="center")

        vsb = ttk.Scrollbar(f, orient="vertical", command=tv.yview)
        tv.configure(yscrollcommand=vsb.set)

        tv.tag_configure("msg_hdr", foreground=C_ACCENT,
                          font=("Helvetica", F_BOLD, "bold"))
        tv.tag_configure("valid",   foreground=C_GREEN)
        tv.tag_configure("warning", foreground=C_YELLOW)
        tv.tag_configure("err",     foreground=C_RED)
        tv.tag_configure("notgt",   foreground="#6c7086")
        tv.tag_configure("normal",  foreground=C_FG)
        tv.tag_configure("alt",     background="#1a1a2a")

        tv.pack(side="left", fill="both", expand=True)
        vsb.pack(side="right", fill="y")
        tv.pack_forget()
        vsb.pack_forget()

        self._sig_tree = tv
        self._sig_vsb  = vsb

    # ── Tab 3: Signal Map (DBC structure viewer) ──────────────────────────────

    def _build_tab_sigmap(self):
        outer = ttk.Frame(self._nb)
        self._nb.add(outer, text="   Signal Map   ")

        self._sigmap_placeholder = ttk.Label(
            outer, text="Load a DBC file to view the signal map.",
            foreground=C_FG2, background=C_BG,
            font=("Helvetica", F_BASE + 2))
        self._sigmap_placeholder.pack(expand=True)

        # PanedWindow — messages top, signals bottom
        self._sigmap_pane = ttk.PanedWindow(outer, orient="vertical")

        # ── Top pane: CAN Messages ─────────────────────────────────────────
        top_frame = ttk.Frame(self._sigmap_pane)
        self._sigmap_pane.add(top_frame, weight=1)

        top_hdr = ttk.Label(top_frame, text="CAN Messages",
                             foreground=C_ACCENT,
                             font=("Helvetica", F_BOLD, "bold"),
                             padding=(8, 4))
        top_hdr.pack(anchor="w")

        msg_cols = ("name","can_id","type","dlc","comment")
        self._sm_msg_tree = ttk.Treeview(
            top_frame, columns=msg_cols,
            show="headings", selectmode="browse", height=5)

        for cid, hdr, w, anc in [
            ("name",    "Name",       160, "w"),
            ("can_id",  "CAN ID",     90,  "center"),
            ("type",    "Type",       100, "center"),
            ("dlc",     "DLC",        55,  "center"),
            ("comment", "Comment",    500, "w"),
        ]:
            self._sm_msg_tree.heading(cid, text=hdr)
            self._sm_msg_tree.column(cid, width=w, anchor=anc,
                                      stretch=(cid == "comment"))

        msg_vsb = ttk.Scrollbar(top_frame, orient="vertical",
                                 command=self._sm_msg_tree.yview)
        self._sm_msg_tree.configure(yscrollcommand=msg_vsb.set)
        self._sm_msg_tree.pack(side="left", fill="both", expand=True)
        msg_vsb.pack(side="right", fill="y")
        self._sm_msg_tree.tag_configure("alt", background="#1a1a2a")
        self._sm_msg_tree.bind("<<TreeviewSelect>>", self._on_sigmap_msg_select)

        # ── Bottom pane: CAN Signals ───────────────────────────────────────
        bot_frame = ttk.Frame(self._sigmap_pane)
        self._sigmap_pane.add(bot_frame, weight=2)

        self._sm_sig_hdr = ttk.Label(
            bot_frame, text="CAN Signals",
            foreground=C_ACCENT,
            font=("Helvetica", F_BOLD, "bold"),
            padding=(8, 4))
        self._sm_sig_hdr.pack(anchor="w")

        sig_cols = ("name","type","order","mode","start",
                    "length","factor","offset","min","max","unit")
        self._sm_sig_tree = ttk.Treeview(
            bot_frame, columns=sig_cols,
            show="headings", selectmode="browse")

        for cid, hdr, w, anc in [
            ("name",   "Name",    180, "w"),
            ("type",   "Type",    100, "center"),
            ("order",  "Order",    90, "center"),
            ("mode",   "Mode",     80, "center"),
            ("start",  "Start",    70, "center"),
            ("length", "Length",   75, "center"),
            ("factor", "Factor",   75, "center"),
            ("offset", "Offset",   75, "center"),
            ("min",    "Min",      75, "center"),
            ("max",    "Max",      75, "center"),
            ("unit",   "Unit",     70, "center"),
        ]:
            self._sm_sig_tree.heading(cid, text=hdr)
            self._sm_sig_tree.column(cid, width=w, anchor=anc,
                                      stretch=(cid == "name"))

        sig_vsb = ttk.Scrollbar(bot_frame, orient="vertical",
                                 command=self._sm_sig_tree.yview)
        sig_hsb = ttk.Scrollbar(bot_frame, orient="horizontal",
                                 command=self._sm_sig_tree.xview)
        self._sm_sig_tree.configure(
            yscrollcommand=sig_vsb.set,
            xscrollcommand=sig_hsb.set)
        self._sm_sig_tree.pack(side="left", fill="both", expand=True)
        sig_vsb.pack(side="right", fill="y")
        sig_hsb.pack(side="bottom", fill="x")
        self._sm_sig_tree.tag_configure("alt", background="#1a1a2a")

    # ── Tab 4: ToF 4×4 Grid ──────────────────────────────────────────────────

    def _build_tab_tof(self):
        outer = ttk.Frame(self._nb)
        self._nb.add(outer, text="   ToF  4×4  Grid   ")

        self._tof_placeholder = ttk.Label(
            outer,
            text="Load the VL53L5CX DBC file to enable the live distance grid.",
            foreground=C_FG2, background=C_BG,
            font=("Helvetica", F_BASE + 2))
        self._tof_placeholder.pack(expand=True)

        self._tof_wrap = tk.Frame(outer, bg=C_BG)
        self._tof_cells: list[ZoneCell] = []
        for row in range(4):
            for col in range(4):
                cell = ZoneCell(self._tof_wrap, zone_idx=row * 4 + col)
                cell.grid(row=row, column=col, padx=6, pady=6)
                self._tof_cells.append(cell)

        self._tof_legend = tk.Frame(outer, bg=C_BG)
        tk.Label(self._tof_legend, text="Scale:",
                 font=("Helvetica", F_TINY), fg=C_FG2, bg=C_BG
                 ).pack(side="left", padx=(0, 4))
        for color, lbl in [
            ("#ff7070","≤ 50 cm"), ("#ff9944","≤ 100 cm"),
            ("#f0d000","≤ 200 cm"), ("#44ee88","≤ 300 cm"),
            ("#449eff","> 300 cm"), ("#ff4444","Error"),
            ("#3a3a5a","No Target")]:
            tk.Label(self._tof_legend, text="■", font=("Helvetica", 15),
                     fg=color, bg=C_BG).pack(side="left")
            tk.Label(self._tof_legend, text=lbl,
                     font=("Helvetica", F_TINY),
                     fg=C_FG2, bg=C_BG).pack(side="left", padx=(1, 10))

    # ── STATUS BAR ────────────────────────────────────────────────────────────

    def _build_statusbar(self):
        sb = tk.Frame(self, bg=C_PANEL2, height=36)
        sb.pack(fill="x", side="bottom")
        sb.pack_propagate(False)

        def _lbl(text):
            l = tk.Label(sb, text=text, bg=C_PANEL2,
                         fg=C_FG2, font=("Helvetica", F_SMALL))
            l.pack(side="left", padx=(12, 0))
            return l

        def _sep():
            tk.Frame(sb, bg=C_BORDER, width=1).pack(
                side="left", fill="y", pady=5, padx=6)

        self._sb_conn  = _lbl("● Disconnected")
        self._sb_conn.configure(fg=C_RED)
        _sep()
        self._sb_rate  = _lbl("0 msg/s")
        _sep()
        self._sb_total = _lbl("Total: 0")
        _sep()
        self._sb_dbc   = _lbl("DBC: not loaded")

    # ── TOOLBAR HELPERS ─────────────────────────────────────────────────────

    def _on_iface_change(self, _event=None):
        """Update channel hint when interface selection changes."""
        iface = self._iface_var.get()
        hints = {
            "tosun":          "(auto-detect)",
            "slcan":          "COM3",
            "pcan":           "PCAN_USBBUS1",
            "socketcan":      "can0",
            "kvaser":         "0",
            "vector":         "0",
            "virtual (demo)": "(no hardware)",
        }
        self._ch_var.set(hints.get(iface, ""))
        is_virtual = "virtual" in iface
        is_tosun = iface == "tosun"
        state = "disabled" if is_virtual else "normal"
        self._ch_entry.configure(state=state)

    # ── ACTIONS ───────────────────────────────────────────────────────────────

    def _browse_dbc(self):
        path = filedialog.askopenfilename(
            title="Select DBC File",
            filetypes=[("DBC files","*.dbc"),("All files","*.*")])
        if not path:
            return
        try:
            db = cantools.database.load_file(path)
        except Exception as exc:
            messagebox.showerror("DBC Load Error", str(exc))
            return

        self.db   = db
        name      = os.path.basename(path)
        n_msg     = len(db.messages)
        n_sig     = sum(len(m.signals) for m in db.messages)
        self._dbc_var.set(name)
        self._sb_dbc.configure(
            text=f"DBC: {name}  ({n_msg} messages,  {n_sig} signals)")

        self._populate_sig_tree()
        self._populate_sigmap()

        tof_ids = {0x411, 0x412, 0x413, 0x414}
        if any(m.frame_id in tof_ids for m in db.messages):
            self._tof_placeholder.pack_forget()
            self._tof_wrap.pack(expand=True, pady=14)
            self._tof_legend.pack(pady=(0, 12))

        self._sig_placeholder.pack_forget()
        self._sig_tree.pack(side="left", fill="both", expand=True)
        self._sig_vsb.pack(side="right", fill="y")

    # Decoded Signals tree (Tab 2)
    def _populate_sig_tree(self):
        tv = self._sig_tree
        tv.delete(*tv.get_children())
        for msg in sorted(self.db.messages, key=lambda m: m.frame_id):
            msg_iid = f"msg_{msg.frame_id}"
            tv.insert("", "end",
                       iid=msg_iid,
                       text=f"0x{msg.frame_id:03X}  {msg.name}",
                       values=("", "", ""),
                       open=True, tags=("msg_hdr",))
            for i, sig in enumerate(msg.signals):
                tv.insert(msg_iid, "end",
                           iid=f"sig_{msg.frame_id}_{sig.name}",
                           text=f"    {sig.name}",
                           values=("—", sig.unit or "", "—"),
                           tags=("alt" if i % 2 else "normal",))

    # Signal Map (Tab 3)
    def _populate_sigmap(self):
        # Show paned window, hide placeholder
        self._sigmap_placeholder.pack_forget()
        self._sigmap_pane.pack(fill="both", expand=True, padx=4, pady=4)

        tv = self._sm_msg_tree
        tv.delete(*tv.get_children())
        for i, msg in enumerate(sorted(self.db.messages,
                                        key=lambda m: m.frame_id)):
            tag = "alt" if i % 2 else ""
            tv.insert("", "end",
                       iid=str(msg.frame_id),
                       values=(
                           msg.name,
                           f"0x{msg.frame_id:03X}",
                           "Standard",
                           msg.length,
                           msg.comment or "",
                       ),
                       tags=(tag,))

        # Auto-select first message
        children = tv.get_children()
        if children:
            tv.selection_set(children[0])
            tv.focus(children[0])
            self._load_sigmap_signals(int(children[0]))

    def _on_sigmap_msg_select(self, event):
        sel = self._sm_msg_tree.selection()
        if sel:
            self._load_sigmap_signals(int(sel[0]))

    def _load_sigmap_signals(self, frame_id: int):
        try:
            msg = self.db.get_message_by_frame_id(frame_id)
        except Exception:
            return

        self._sm_sig_hdr.configure(
            text=f"CAN Signals  ({msg.name})")

        tv = self._sm_sig_tree
        tv.delete(*tv.get_children())

        for i, sig in enumerate(msg.signals):
            sig_type  = "Signed"   if sig.is_signed   else "Unsigned"
            byte_ord  = "Intel"    if sig.byte_order == "little_endian" else "Motorola"
            factor    = sig.scale  if sig.scale  is not None else 1
            offset    = sig.offset if sig.offset is not None else 0
            mn        = sig.minimum if sig.minimum is not None else ""
            mx        = sig.maximum if sig.maximum is not None else ""
            unit      = sig.unit or ""
            tag       = "alt" if i % 2 else ""

            tv.insert("", "end",
                       values=(
                           sig.name,
                           sig_type,
                           byte_ord,
                           "Signal",
                           sig.start,
                           sig.length,
                           factor,
                           offset,
                           mn,
                           mx,
                           unit,
                       ),
                       tags=(tag,))

    def _toggle_connect(self):
        if self.bus is not None or \
                (self._can_thread and self._can_thread.is_alive()):
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        iface   = self._iface_var.get().strip()
        channel = self._ch_var.get().strip()
        # Clean up placeholder text
        if channel in ("(auto-detect)", "(no hardware)"):
            channel = ""
        try:
            bitrate = int(self._br_var.get())
        except ValueError:
            messagebox.showerror("Error", "Invalid bitrate.")
            return
        self._stop_evt.clear()
        self._can_thread = threading.Thread(
            target=self._can_loop,
            args=(iface, channel, bitrate),
            daemon=True)
        self._can_thread.start()
        self._conn_btn.configure(text="■  Disconnect", style="Stop.TButton")

    def _disconnect(self):
        self._stop_evt.set()
        if self.bus:
            try:
                self.bus.shutdown()
            except Exception:
                pass
            self.bus = None
        self.state.set_connected(False)
        self._conn_btn.configure(text="▶  Connect", style="Go.TButton")

    def _clear(self):
        self.state.clear()
        self._msg_tree.delete(*self._msg_tree.get_children())
        if self.db:
            for msg in self.db.messages:
                for sig in msg.signals:
                    iid = f"sig_{msg.frame_id}_{sig.name}"
                    if self._sig_tree.exists(iid):
                        self._sig_tree.set(iid, "value", "—")
                        self._sig_tree.set(iid, "raw",   "—")

    # ── CAN THREAD ────────────────────────────────────────────────────────────

    def _can_loop(self, iface, channel, bitrate):
        try:
            if "virtual" in iface:
                self.bus = VirtualToFBus(bitrate=bitrate)
            elif iface == "tosun":
                self.bus = TosunBus(channel=channel, bitrate=bitrate)
            else:
                self.bus = can.interface.Bus(interface=iface,
                                              channel=channel,
                                              bitrate=bitrate)
        except Exception as exc:
            err = str(exc)
            self.after(0, lambda: messagebox.showerror(
                "CAN Connection Failed",
                f"Could not open bus:\n\n{err}\n\n"
                "Supported interfaces:\n"
                "  tosun         (TOSUN TC1001, auto-detect)\n"
                "  slcan  + COM3  (CANable USB)\n"
                "  pcan   + PCAN_USBBUS1\n"
                "  socketcan + can0  (Linux)\n"
                "  virtual (demo)  (no hardware)"))
            self.after(0, lambda: self._conn_btn.configure(
                text="▶  Connect", style="Go.TButton"))
            return

        self.state.set_connected(True)
        try:
            while not self._stop_evt.is_set():
                msg = self.bus.recv(timeout=0.1)
                if msg:
                    self.state.on_message(msg, db=self.db)
        finally:
            try:
                self.bus.shutdown()
            except Exception:
                pass
            self.bus = None
            self.state.set_connected(False)

    # ── REFRESH LOOP ──────────────────────────────────────────────────────────

    def _schedule_refresh(self):
        self._refresh()
        self.after(self.REFRESH_MS, self._schedule_refresh)

    def _refresh(self):
        msgs, connected, rate, total = self.state.snapshot()

        if connected:
            self._sb_conn.configure(text="● Connected",    fg=C_GREEN)
        else:
            self._sb_conn.configure(text="● Disconnected", fg=C_RED)
        self._sb_rate.configure(text=f"{rate} msg/s")
        self._sb_total.configure(text=f"Total: {total}")

        try:
            tab = self._nb.index(self._nb.select())
        except Exception:
            tab = 0

        if tab == 0:
            self._refresh_messages(msgs)
        elif tab == 1:
            self._refresh_signals(msgs)
        elif tab == 3:
            self._refresh_tof(msgs)
        # Tab 2 (Signal Map) is static — no live refresh needed

    def _refresh_messages(self, msgs):
        tv = self._msg_tree
        for i, m in enumerate(msgs):
            hex_str = " ".join(f"{b:02X}" for b in m.data)
            period  = f"{m.period_ms:.0f} ms" if m.count > 1 else "—"
            tag     = "alt" if i % 2 else ""
            vals    = (f"0x{m.arb_id:03X}", m.name or "—",
                       m.dlc, hex_str, m.count, period)
            iid = str(m.arb_id)
            if tv.exists(iid):
                tv.item(iid, values=vals, tags=(tag,))
            else:
                tv.insert("", "end", iid=iid, values=vals, tags=(tag,))

    def _refresh_signals(self, msgs):
        if not self.db:
            return
        tv = self._sig_tree
        for m in msgs:
            if not m.decoded:
                continue
            try:
                raw_dec = self.db.decode_message(
                    m.arb_id, m.data, scaling=False, decode_choices=False)
            except Exception:
                raw_dec = {}
            for sig_name, value in m.decoded.items():
                iid = f"sig_{m.arb_id}_{sig_name}"
                if not tv.exists(iid):
                    continue
                val_str = (f"{value:.3f}"
                           if isinstance(value, float) and value != int(value)
                           else str(value))
                raw_val = raw_dec.get(sig_name)
                raw_str = (f"0x{int(raw_val):X}"
                           if isinstance(raw_val, (int, float)) else "—")
                vl  = val_str.lower()
                tag = ("valid"   if "valid"     in vl else
                       "warning" if "sigma"     in vl else
                       "err"     if "error"     in vl else
                       "notgt"   if "no_target" in vl else "normal")
                cur = tv.item(iid, "tags")
                alt = "alt" if "alt" in cur else ""
                tv.item(iid,
                        values=(val_str, tv.set(iid, "unit"), raw_str),
                        tags=((tag, alt) if alt else (tag,)))

    def _refresh_tof(self, msgs):
        if not self.db:
            return
        zones    = [(0, 3)] * 16
        row_base = {0x411: 0, 0x412: 4, 0x413: 8, 0x414: 12}
        for m in msgs:
            if m.arb_id not in row_base or not m.decoded:
                continue
            base = row_base[m.arb_id]
            for i in range(4):
                z      = base + i
                dist   = int(m.decoded.get(f"ToF_Z{z}_Dist",   511))
                s_val  =     m.decoded.get(f"ToF_Z{z}_Status",   3)
                status = (_STATUS_MAP.get(s_val, 3)
                           if isinstance(s_val, str) else int(s_val))
                zones[z] = (dist, status)
        for i, (dist, status) in enumerate(zones):
            self._tof_cells[i].refresh(dist, status)

    # ── CLOSE ─────────────────────────────────────────────────────────────────

    def _on_close(self):
        self._disconnect()
        self.destroy()


# ── Entry point ────────────────────────────────────────────────────────────────

def main():
    CANDashboard().mainloop()

if __name__ == "__main__":
    main()
