#!/usr/bin/env python3
"""
VL53L5CX 4x4 ToF Sensor — CAN GUI Dashboard
Displays real-time distance data from 16 zones in a color-coded 4x4 grid.

Requirements:
    pip install python-can

Usage:
    python3 tof_dashboard.py --interface <iface> --channel <ch> --bitrate <br>

Common interface / channel combos:
    SLCAN / CANable USB (macOS) : --interface slcan    --channel /dev/tty.usbmodemXXXX
    PEAK PCAN USB               : --interface pcan     --channel PCAN_USBBUS1
    SocketCAN (Linux)           : --interface socketcan --channel can0
    Kvaser                      : --interface kvaser   --channel 0
    Vector                      : --interface vector   --channel 0
"""

import tkinter as tk
import struct
import threading
import sys
import argparse

try:
    import can
except ImportError:
    print("ERROR: python-can not found.  Run:  pip install python-can")
    sys.exit(1)

# ── CAN message IDs ────────────────────────────────────────────────────────────
MSG_ROW_BASE = {0x411: 0, 0x412: 4, 0x413: 8, 0x414: 12}
MSG_STATUS   = 0x415

# ── Sensor health labels ───────────────────────────────────────────────────────
SENSOR_STATUS_LABEL = {0: "OK", 1: "Init Error", 2: "I2C Error", 3: "FW Fail"}

# ── Palette ────────────────────────────────────────────────────────────────────
C_BG     = "#0d1117"
C_PANEL  = "#161b22"
C_BORDER = "#30363d"
C_TEXT   = "#e6edf3"
C_DIM    = "#8b949e"
C_GREEN  = "#3fb950"
C_RED    = "#f85149"


# ── Helpers ────────────────────────────────────────────────────────────────────

def cell_style(dist: int, status: int):
    """
    Returns (cell_bg, dist_color, unit_color, status_text, status_color)
    based on zone distance and measurement status.
    """
    if status == 3 or dist >= 511:          # No target / invalid
        return "#161b22", "#2e3440", "#2e3440", "NO TARGET", "#3a3a5a"
    if status == 2:                          # Error
        return "#200000", "#ff4444", "#cc2222", "ERROR", "#ff6666"

    # Distance-based colour gradient (valid or sigma-high reading)
    if   dist <=  50:  bg, dc = "#400000", "#ff7070"
    elif dist <= 100:  bg, dc = "#402000", "#ff9944"
    elif dist <= 200:  bg, dc = "#383500", "#f0d000"
    elif dist <= 300:  bg, dc = "#003018", "#44ee88"
    else:              bg, dc = "#001535", "#449eff"

    if status == 1:                          # Sigma high — keep distance colour, warn
        return bg, dc, dc, "SIGMA HIGH", "#ffcc00"
    return bg, dc, dc, "VALID", dc


def parse_row(data: bytes):
    """Parse 4 zone readings from an 8-byte payload.
    Each zone is a 16-bit LE word: bits[8:0]=dist, bits[10:9]=status."""
    out = []
    for i in range(4):
        word   = struct.unpack_from('<H', data, i * 2)[0]
        dist   = word & 0x1FF
        status = (word >> 9) & 0x03
        out.append((dist, status))
    return out


def parse_status_msg(data: bytes):
    return {
        'resolution':    data[0],
        'freq':          data[1],
        'sensor_status': data[2],
        'frame_count':   struct.unpack_from('<H', data, 3)[0],
        'error_count':   struct.unpack_from('<H', data, 5)[0],
    }


# ── Zone cell widget ───────────────────────────────────────────────────────────

class ZoneCell(tk.Frame):
    """A single zone display card showing distance + status."""

    W, H = 148, 118

    def __init__(self, parent, zone_idx: int):
        super().__init__(parent,
                         width=self.W, height=self.H,
                         bg=C_PANEL,
                         highlightbackground=C_BORDER,
                         highlightthickness=1)
        self.pack_propagate(False)

        # Zone number (top-left corner)
        self._lbl_zone = tk.Label(
            self, text=f"Z{zone_idx}",
            font=("Helvetica", 8, "bold"),
            fg="#44446a", bg=C_PANEL, anchor="w")
        self._lbl_zone.pack(anchor="nw", padx=8, pady=(7, 0))

        # Distance value — large centred number
        self._lbl_dist = tk.Label(
            self, text="---",
            font=("Helvetica", 26, "bold"),
            fg="#2e3440", bg=C_PANEL)
        self._lbl_dist.pack(expand=True, pady=0)

        # Unit label  ( "cm" )
        self._lbl_unit = tk.Label(
            self, text="",
            font=("Helvetica", 10),
            fg="#2e3440", bg=C_PANEL)
        self._lbl_unit.pack()

        # Status text (bottom)
        self._lbl_status = tk.Label(
            self, text="NO TARGET",
            font=("Helvetica", 8),
            fg="#3a3a5a", bg=C_PANEL)
        self._lbl_status.pack(pady=(0, 7))

    def refresh(self, dist: int, status: int):
        bg, dc, uc, st, sc = cell_style(dist, status)
        hb = "#2a3040" if (status != 3 and dist < 511) else C_BORDER

        self.configure(bg=bg, highlightbackground=hb)
        self._lbl_zone.configure(bg=bg)
        self._lbl_status.configure(text=st, fg=sc, bg=bg)

        if status == 3 or dist >= 511:
            self._lbl_dist.configure(text="---", fg=dc, bg=bg)
            self._lbl_unit.configure(text="", fg=uc, bg=bg)
        else:
            self._lbl_dist.configure(text=str(dist), fg=dc, bg=bg)
            self._lbl_unit.configure(text="cm", fg=uc, bg=bg)


# ── Main dashboard window ──────────────────────────────────────────────────────

class Dashboard(tk.Tk):

    REFRESH_MS = 50   # 20 fps

    def __init__(self, iface: str, channel: str, bitrate: int):
        super().__init__()
        self.title("VL53L5CX  ToF  Sensor  —  Dashboard")
        self.configure(bg=C_BG)
        self.resizable(False, False)

        # ── Shared state (CAN thread writes, UI thread reads) ──────────────────
        self._lock        = threading.Lock()
        self._zones       = [(0, 3)] * 16   # (dist, status)
        self._sensor_info = None
        self._connected   = False
        self._msg_count   = 0

        self._build_ui()
        self._start_can(iface, channel, bitrate)
        self._schedule_refresh()

    # ── UI ─────────────────────────────────────────────────────────────────────

    def _build_ui(self):
        # ── Header ────────────────────────────────────────────────────────────
        hdr = tk.Frame(self, bg=C_PANEL, padx=16, pady=10)
        hdr.pack(fill="x")

        tk.Label(hdr,
                 text="VL53L5CX  4×4  ToF  Sensor  Dashboard",
                 font=("Helvetica", 14, "bold"),
                 fg=C_TEXT, bg=C_PANEL).pack(side="left")

        self._lbl_conn = tk.Label(hdr, text="● CONNECTING…",
                                   font=("Helvetica", 10),
                                   fg="#888888", bg=C_PANEL)
        self._lbl_conn.pack(side="right")

        # ── 4×4 Zone grid ──────────────────────────────────────────────────────
        grid_wrap = tk.Frame(self, bg=C_BG, padx=14, pady=14)
        grid_wrap.pack()

        # Column headers
        tk.Label(grid_wrap, text="", bg=C_BG, width=0).grid(
            row=0, column=0, columnspan=4)
        for col, txt in enumerate(["◄ Left", "", "", "Right ►"]):
            tk.Label(grid_wrap, text=txt,
                     font=("Helvetica", 8), fg=C_DIM, bg=C_BG
                     ).grid(row=0, column=col, sticky="ew")

        # Row headers + cells
        self._cells: list[ZoneCell] = []
        for row in range(4):
            row_lbl = "Top" if row == 0 else ("Bottom" if row == 3 else "")
            tk.Label(grid_wrap, text=row_lbl,
                     font=("Helvetica", 8), fg=C_DIM, bg=C_BG,
                     width=4).grid(row=row + 1, column=0, sticky="e", padx=(0, 4))
            for col in range(4):
                cell = ZoneCell(grid_wrap, zone_idx=row * 4 + col)
                cell.grid(row=row + 1, column=col, padx=4, pady=4)
                self._cells.append(cell)

        # ── Distance colour legend ─────────────────────────────────────────────
        legend = tk.Frame(self, bg=C_BG, padx=18, pady=2)
        legend.pack(fill="x")

        tk.Label(legend, text="Scale:",
                 font=("Helvetica", 8), fg=C_DIM, bg=C_BG
                 ).pack(side="left", padx=(0, 4))
        for color, label in [
            ("#ff7070", "≤ 50 cm"),
            ("#ff9944", "≤ 100 cm"),
            ("#f0d000", "≤ 200 cm"),
            ("#44ee88", "≤ 300 cm"),
            ("#449eff", "> 300 cm"),
            ("#ff4444", "Error"),
            ("#3a3a5a", "No Target"),
        ]:
            tk.Label(legend, text="■", font=("Helvetica", 11),
                     fg=color, bg=C_BG).pack(side="left")
            tk.Label(legend, text=label, font=("Helvetica", 8),
                     fg=C_DIM, bg=C_BG).pack(side="left", padx=(1, 10))

        # ── Status / info bar ──────────────────────────────────────────────────
        sbar = tk.Frame(self, bg=C_PANEL, padx=14, pady=8)
        sbar.pack(fill="x")

        self._inf: dict[str, tk.Label] = {}
        for key, init in [
            ("sensor", "Sensor: —"),
            ("res",    "Resolution: —"),
            ("freq",   "Freq: —"),
            ("frames", "Frames: —"),
            ("errors", "Errors: —"),
            ("msgs",   "CAN msgs: 0"),
        ]:
            lbl = tk.Label(sbar, text=init,
                           font=("Helvetica", 9),
                           fg=C_DIM, bg=C_PANEL)
            lbl.pack(side="left", padx=10)
            self._inf[key] = lbl

        sep = tk.Frame(sbar, bg=C_BORDER, width=1)
        sep.pack(side="left", fill="y", padx=4)

    # ── Refresh loop ───────────────────────────────────────────────────────────

    def _schedule_refresh(self):
        self._refresh()
        self.after(self.REFRESH_MS, self._schedule_refresh)

    def _refresh(self):
        with self._lock:
            zones       = list(self._zones)
            sensor_info = self._sensor_info
            connected   = self._connected
            msg_count   = self._msg_count

        # Connection dot
        if connected:
            self._lbl_conn.configure(text="● LIVE", fg=C_GREEN)
        else:
            self._lbl_conn.configure(text="● CONNECTING…", fg="#888888")

        # Zone cells
        for i, (dist, status) in enumerate(zones):
            self._cells[i].refresh(dist, status)

        # Info bar
        self._inf["msgs"].configure(text=f"CAN msgs: {msg_count}")
        if sensor_info:
            ss     = sensor_info["sensor_status"]
            ss_lbl = SENSOR_STATUS_LABEL.get(ss, "?")
            ss_col = C_GREEN if ss == 0 else C_RED
            self._inf["sensor"].configure(
                text=f"Sensor: {ss_lbl}", fg=ss_col)
            self._inf["res"].configure(
                text=f"Res: {sensor_info['resolution']} zones", fg=C_DIM)
            self._inf["freq"].configure(
                text=f"Freq: {sensor_info['freq']} Hz", fg=C_DIM)
            self._inf["frames"].configure(
                text=f"Frames: {sensor_info['frame_count']}", fg=C_DIM)
            self._inf["errors"].configure(
                text=f"Errors: {sensor_info['error_count']}", fg=C_DIM)

    # ── CAN reader thread ──────────────────────────────────────────────────────

    def _start_can(self, iface: str, channel: str, bitrate: int):
        t = threading.Thread(
            target=self._can_loop,
            args=(iface, channel, bitrate),
            daemon=True)
        t.start()

    def _can_loop(self, iface: str, channel: str, bitrate: int):
        while True:
            try:
                bus = can.interface.Bus(interface=iface,
                                        channel=channel,
                                        bitrate=bitrate)
            except Exception as exc:
                print(f"[CAN] Connect failed: {exc} — retrying in 3 s…")
                threading.Event().wait(3)
                continue

            print(f"[CAN] Connected:  {iface} / {channel}  @  {bitrate} bps")
            with self._lock:
                self._connected = True

            try:
                while True:
                    msg = bus.recv(timeout=1.0)
                    if msg is None:
                        continue

                    arb = msg.arbitration_id
                    raw = bytes(msg.data)

                    if arb in MSG_ROW_BASE:
                        parsed = parse_row(raw)
                        base   = MSG_ROW_BASE[arb]
                        with self._lock:
                            for j, (d, s) in enumerate(parsed):
                                self._zones[base + j] = (d, s)
                            self._msg_count += 1

                    elif arb == MSG_STATUS:
                        info = parse_status_msg(raw)
                        with self._lock:
                            self._sensor_info = info

            except Exception as exc:
                print(f"[CAN] Error: {exc} — reconnecting…")
            finally:
                try:
                    bus.shutdown()
                except Exception:
                    pass
                with self._lock:
                    self._connected = False


# ── Entry point ────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="VL53L5CX ToF Sensor — CAN GUI Dashboard",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--interface", "-i", default="slcan",
                        help="python-can interface type  (default: slcan)")
    parser.add_argument("--channel", "-c", default="/dev/tty.usbmodem1",
                        help="CAN channel / device path  (default: /dev/tty.usbmodem1)")
    parser.add_argument("--bitrate", "-b", type=int, default=500000,
                        help="CAN bus bitrate in bps      (default: 500000)")
    args = parser.parse_args()

    print(f"Starting dashboard — interface={args.interface}  "
          f"channel={args.channel}  bitrate={args.bitrate}")
    Dashboard(args.interface, args.channel, args.bitrate).mainloop()


if __name__ == "__main__":
    main()
