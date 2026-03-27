#!/usr/bin/env python3
"""
VL53L5CX 4x4 ToF Sensor - CAN Live Terminal Display
Reads CAN messages 0x411-0x415 and renders a live 4x4 distance grid.

Usage:
    python3 tof_can_terminal.py [--interface IFACE] [--channel CH] [--bitrate BR]

Common interface/channel combos:
    SocketCAN (Linux):   --interface socketcan --channel can0
    PEAK PCAN USB:       --interface pcan --channel PCAN_USBBUS1
    CANable/SLCAN USB:   --interface slcan --channel /dev/tty.usbmodem1
    Kvaser:              --interface kvaser --channel 0
    Vector:              --interface vector --channel 0
"""

import sys
import time
import struct
import argparse

try:
    import can
except ImportError:
    print("python-can not found. Install with:  pip install python-can")
    sys.exit(1)

# ── CAN message IDs ────────────────────────────────────────────────────────────
MSG_ROW0   = 0x411   # Zones  0-3  (top row)
MSG_ROW1   = 0x412   # Zones  4-7
MSG_ROW2   = 0x413   # Zones  8-11
MSG_ROW3   = 0x414   # Zones 12-15 (bottom row)
MSG_STATUS = 0x415   # Sensor status

# ── Zone status codes ──────────────────────────────────────────────────────────
STATUS_LABEL = {0: "Valid", 1: "SigHi", 2: "Error", 3: "NoTgt"}
STATUS_COLOR = {
    0: "\033[32m",   # green  - valid
    1: "\033[33m",   # yellow - sigma high
    2: "\033[31m",   # red    - error
    3: "\033[90m",   # grey   - no target
}
RESET = "\033[0m"
BOLD  = "\033[1m"

# ── Sensor status codes ────────────────────────────────────────────────────────
SENSOR_STATUS_LABEL = {0: "OK", 1: "Init_Error", 2: "I2C_Error", 3: "FW_Fail"}


def parse_row(data: bytes):
    """
    Parse 4 zones from an 8-byte CAN payload.
    Each zone is a 16-bit little-endian word:
        bits [8:0]  = distance (cm)
        bits [10:9] = status
        bits [15:11]= reserved
    """
    zones = []
    for i in range(4):
        word = struct.unpack_from('<H', data, i * 2)[0]
        dist   = word & 0x1FF           # bits 8..0
        status = (word >> 9) & 0x03     # bits 10..9
        zones.append((dist, status))
    return zones


def parse_status_msg(data: bytes):
    """Parse 0x415 ToF_Status message."""
    resolution   = data[0]
    freq         = data[1]
    sensor_st    = data[2]
    frame_count  = struct.unpack_from('<H', data, 3)[0]
    error_count  = struct.unpack_from('<H', data, 5)[0]
    return resolution, freq, sensor_st, frame_count, error_count


def fmt_zone(dist: int, status: int) -> str:
    """Format one zone cell (7 chars wide)."""
    color = STATUS_COLOR.get(status, "")
    if status == 3 or dist == 511:
        return f"{color}  --- {RESET}"
    return f"{color}{dist:4d}cm{RESET}"


def render(zones, sensor_info, timestamp: str, msg_count: int):
    """Render the full terminal screen."""
    # Move cursor to top-left (no full clear to avoid flicker)
    print("\033[H", end="")

    # ── Header ────────────────────────────────────────────────────────────────
    print(f"{BOLD}{'='*52}{RESET}")
    print(f"{BOLD}   VL53L5CX 4x4 ToF Sensor  |  CAN Live View{RESET}")
    print(f"{BOLD}{'='*52}{RESET}")
    print()

    # ── 4x4 grid ──────────────────────────────────────────────────────────────
    col_labels = "    Col0      Col1      Col2      Col3  "
    print(f"  {col_labels}")
    sep = "  +---------+---------+---------+---------+"

    for row in range(4):
        print(sep)
        base = row * 4
        cells = [fmt_zone(zones[base + c][0], zones[base + c][1]) for c in range(4)]
        print(f"R{row} | {cells[0]} | {cells[1]} | {cells[2]} | {cells[3]} |")

    print(sep)
    print()

    # ── Legend ────────────────────────────────────────────────────────────────
    print("  Legend: "
          f"{STATUS_COLOR[0]}Valid{RESET}  "
          f"{STATUS_COLOR[1]}SigHi (sigma too high){RESET}  "
          f"{STATUS_COLOR[2]}Error{RESET}  "
          f"{STATUS_COLOR[3]}NoTgt (no target){RESET}")
    print()

    # ── Sensor status bar ─────────────────────────────────────────────────────
    if sensor_info:
        res, freq, ss, fc, ec = sensor_info
        ss_label = SENSOR_STATUS_LABEL.get(ss, f"Unknown({ss})")
        ss_color = "\033[32m" if ss == 0 else "\033[31m"
        print(f"  Sensor: {ss_color}{ss_label}{RESET}  |  "
              f"Resolution: {res} zones  |  "
              f"Freq: {freq} Hz")
        print(f"  Frames received: {fc}  |  CAN errors: {ec}")
    else:
        print("  Sensor status: waiting for 0x415 ...")

    print()
    print(f"  Messages: {msg_count}  |  Updated: {timestamp}  |  Ctrl+C to quit")
    print()


def open_bus(interface: str, channel: str, bitrate: int) -> can.BusABC:
    try:
        bus = can.interface.Bus(interface=interface, channel=channel, bitrate=bitrate)
        return bus
    except Exception as exc:
        print(f"\n[ERROR] Could not open CAN bus: {exc}\n")
        print("Check your interface/channel settings. Examples:")
        print("  SLCAN (CANable USB, macOS):  --interface slcan --channel /dev/tty.usbmodemXXXX")
        print("  PEAK PCAN USB:               --interface pcan --channel PCAN_USBBUS1")
        print("  SocketCAN (Linux):           --interface socketcan --channel can0")
        print("  Kvaser:                      --interface kvaser --channel 0")
        print("  Vector:                      --interface vector --channel 0")
        sys.exit(1)


def main():
    parser = argparse.ArgumentParser(
        description="VL53L5CX CAN Terminal Display",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument("--interface", "-i", default="slcan",
                        help="python-can interface (default: slcan)")
    parser.add_argument("--channel", "-c", default="/dev/tty.usbmodem1",
                        help="CAN channel / device (default: /dev/tty.usbmodem1)")
    parser.add_argument("--bitrate", "-b", type=int, default=500000,
                        help="CAN bitrate in bps (default: 500000)")
    args = parser.parse_args()

    print(f"Connecting: interface={args.interface}  channel={args.channel}  bitrate={args.bitrate}")
    bus = open_bus(args.interface, args.channel, args.bitrate)
    print("Connected. Waiting for CAN messages ...\n")
    time.sleep(0.3)

    # Initial state: all zones = no target
    zones = [(0, 3)] * 16
    sensor_info = None
    msg_count = 0

    # Clear screen once before entering live loop
    print("\033[2J", end="")

    try:
        while True:
            msg = bus.recv(timeout=0.5)
            if msg is None:
                # Timeout - redraw anyway so timestamp stays fresh
                render(zones, sensor_info, time.strftime("%H:%M:%S"), msg_count)
                continue

            arb_id = msg.arbitration_id

            if arb_id == MSG_ROW0:
                zones[0:4]   = parse_row(msg.data)
            elif arb_id == MSG_ROW1:
                zones[4:8]   = parse_row(msg.data)
            elif arb_id == MSG_ROW2:
                zones[8:12]  = parse_row(msg.data)
            elif arb_id == MSG_ROW3:
                zones[12:16] = parse_row(msg.data)
            elif arb_id == MSG_STATUS:
                sensor_info = parse_status_msg(msg.data)
            else:
                continue  # ignore unrelated messages

            msg_count += 1
            render(zones, sensor_info, time.strftime("%H:%M:%S"), msg_count)

    except KeyboardInterrupt:
        print("\n\nStopped by user.")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
