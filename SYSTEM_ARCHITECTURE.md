# VL53L5CX ToF Sensor — CAN Dashboard System Architecture

## 1. System Overview

This project displays real-time distance data from a **VL53L5CX 4x4 Time-of-Flight sensor** on a PC GUI dashboard. The sensor communicates with an **NXP S32K144** microcontroller via I2C, which processes the data and transmits it over **CAN bus** to a PC through a **TOSUN TC1001** USB-to-CAN adapter.

```
┌──────────────┐    I2C     ┌──────────────────────────┐   CAN Bus    ┌──────────────┐    USB     ┌──────────────┐
│  VL53L5CX    │──────────► │  SmartWheels Micro EV3   │────────────► │  TOSUN       │──────────► │  PC          │
│  ToF Sensor  │  SDA,SCL   │  (NXP S32K144)           │  CAN_H,      │  TC1001      │  USB HID   │  Python GUI  │
│  4x4 Grid    │  RST,GND   │  CAN FD Transceiver      │  CAN_L       │  USB-CAN     │            │  Dashboard   │
│              │  3.3V       │  Cortex M4F @112MHz      │              │  Adapter     │            │              │
└──────────────┘            └──────────────────────────┘              └──────────────┘            └──────────────┘
```

---

## 2. Hardware Components

### 2.1 VL53L5CX ToF Sensor (ST Microelectronics)
- **Type**: Multi-zone Time-of-Flight ranging sensor
- **Mode**: 4x4 (16 zones), each zone provides distance + status
- **Range**: 0–400 cm (valid), 511 = no target / invalid
- **Interface**: I2C (up to 1 MHz)
- **Pins used**: PWR, GND, SDA, SCL, INT, RST

### 2.2 SmartWheels Micro EV3 (NXP S32K144)
- **MCU**: NXP S32K144 ASIL-B, ARM Cortex-M4F @ 112 MHz
- **Memory**: 512KB Flash, 64KB RAM, 4KB EEPROM
- **CAN**: Integrated CAN 2.0B / FD Transceiver (on-board, no external transceiver needed)
- **Debugger**: Integrated Segger J-Link + USB-UART
- **Power**: USB Type-C (powers board + sensor)
- **Other**: 1.3" OLED display, BNO055 IMU, 2 switches, 1 pot, 1 RGB LED

### 2.3 TOSUN TC1001 USB-to-CAN Adapter
- **Type**: USB HID (driverless — no driver installation required)
- **USB**: Vendor ID 0x5453, Product ID 0x0001
- **Connector**: DB9 (standard CAN pinout)
- **DB9 Pinout**:
  - Pin 2: CAN_L
  - Pin 3: GND
  - Pin 5: Shield
  - Pin 7: CAN_H
- **Software**: TS Master (Windows/Linux), libTSCANAPI (Windows/Linux)
- **Protocol**: Proprietary USB HID (usage_page 0xFFA0)

---

## 3. Hardware Wiring

### 3.1 VL53L5CX → S32K144 (I2C Connection)

| VL53L5CX Pin | S32K144 Pin | Function         |
|--------------|-------------|------------------|
| SDA          | A1          | I2C Data         |
| SCL          | A0          | I2C Clock        |
| RST          | A16         | Reset (GPIO)     |
| GND          | GND         | Ground           |
| VCC (3.3V)   | 3.3V        | Power Supply     |

> **Note**: The VL53L5CX runs at 3.3V logic level. The SmartWheels board has switchable 3.3V/5V logic — ensure it is set to **3.3V**.

### 3.2 S32K144 → TOSUN TC1001 (CAN Bus Connection)

| S32K144 CAN Pin | DB9 Pin | TC1001 Label | Function     |
|------------------|---------|--------------|--------------|
| CAN_H            | Pin 7   | CAN_H        | CAN High     |
| CAN_L            | Pin 2   | CAN_L        | CAN Low      |
| GND              | Pin 3   | GND          | Ground       |

> **Note**: The S32K144 has an **integrated CAN transceiver**, so no external transceiver (e.g., MCP2551, TJA1050) is needed. Connect CAN_H and CAN_L directly.

### 3.3 TOSUN TC1001 → PC

| TC1001  | PC         | Function            |
|---------|------------|---------------------|
| USB     | USB Port   | Power + Data (HID)  |

> The TC1001 is driverless — it enumerates as a USB HID device immediately on Windows, Linux, and macOS.

---

## 4. Data Flow

```
Step 1: SENSOR ACQUISITION
    VL53L5CX measures distances for all 16 zones (4x4 grid)
    Each zone produces: distance (0–511 cm) + status (0–3)
        ↓

Step 2: I2C TRANSFER
    S32K144 reads all 16 zone results via I2C from VL53L5CX
    Triggered periodically (e.g., every 100ms)
        ↓

Step 3: CAN ENCODING (on S32K144 firmware)
    S32K144 packs zone data into 5 CAN messages:

    ┌─────────────────────────────────────────────────────────┐
    │ 0x411 (ToF_Row0): Zones 0–3   (top row)    — 8 bytes   │
    │ 0x412 (ToF_Row1): Zones 4–7                — 8 bytes   │
    │ 0x413 (ToF_Row2): Zones 8–11               — 8 bytes   │
    │ 0x414 (ToF_Row3): Zones 12–15 (bottom row) — 8 bytes   │
    │ 0x415 (ToF_Status): Sensor health info     — 7 bytes   │
    └─────────────────────────────────────────────────────────┘

    Zone encoding (per zone, 16-bit little-endian):
        bits [8:0]   = distance in cm (0–511)
        bits [10:9]  = status (0=Valid, 1=Sigma_High, 2=Error, 3=No_Target)
        bits [15:11] = reserved
        ↓

Step 4: CAN TRANSMISSION
    S32K144 transmits messages on CAN bus @ 500 kbps
    Cycle time: 100ms per message
        ↓

Step 5: USB-CAN BRIDGE
    TOSUN TC1001 receives CAN frames on DB9 side
    Forwards them over USB (HID) to the PC
        ↓

Step 6: PC SOFTWARE
    Python GUI reads CAN frames via TOSUN API (libTSCANAPI)
    Decodes zone data using DBC file definitions
    Displays real-time 4x4 distance grid with color coding
```

---

## 5. CAN Message Definitions (DBC)

### 5.1 Message Summary

| ID     | Name       | DLC | Cycle | Description                    |
|--------|------------|-----|-------|--------------------------------|
| 0x411  | ToF_Row0   | 8   | 100ms | Zones 0–3 (top row)            |
| 0x412  | ToF_Row1   | 8   | 100ms | Zones 4–7                      |
| 0x413  | ToF_Row2   | 8   | 100ms | Zones 8–11                     |
| 0x414  | ToF_Row3   | 8   | 100ms | Zones 12–15 (bottom row)       |
| 0x415  | ToF_Status | 7   | 100ms | Sensor status & diagnostics    |

### 5.2 Zone Signal Layout (per zone in Row messages)

Each zone occupies 16 bits (2 bytes, little-endian):

```
Bit:  15  14  13  12  11  10   9   8   7   6   5   4   3   2   1   0
      ├── reserved ──┤  ├status┤  ├────── distance (cm) ──────────┤
```

### 5.3 Status Message (0x415) Layout

| Byte(s) | Signal          | Type     | Description                         |
|---------|-----------------|----------|-------------------------------------|
| 0       | Resolution      | uint8    | Number of zones (16 for 4x4)        |
| 1       | Frequency       | uint8    | Measurement frequency in Hz         |
| 2       | Sensor_Status   | uint8    | 0=OK, 1=Init_Error, 2=I2C_Error, 3=FW_Fail |
| 3–4     | Frame_Count     | uint16LE | Running frame counter               |
| 5–6     | Error_Count     | uint16LE | Cumulative error counter            |

### 5.4 Status Values

| Value | Label       | GUI Color  | Meaning                              |
|-------|-------------|------------|--------------------------------------|
| 0     | Valid       | Green      | Good measurement                     |
| 1     | Sigma_High  | Yellow     | Measurement OK but confidence is low |
| 2     | Error       | Red        | Measurement failed                   |
| 3     | No_Target   | Grey       | No target detected in zone           |

### 5.5 Distance Color Scale (GUI)

| Range       | Color   | Hex       |
|-------------|---------|-----------|
| ≤ 50 cm     | Red     | #ff7070   |
| ≤ 100 cm    | Orange  | #ff9944   |
| ≤ 200 cm    | Yellow  | #f0d000   |
| ≤ 300 cm    | Green   | #44ee88   |
| > 300 cm    | Blue    | #449eff   |
| Error       | Red     | #ff4444   |
| No Target   | Grey    | #3a3a5a   |

---

## 6. Software Stack

### 6.1 S32K144 Firmware (already programmed)
- Reads VL53L5CX via I2C
- Encodes 16 zones into CAN messages (0x411–0x415)
- Transmits on CAN bus @ 500 kbps, 100ms cycle

### 6.2 PC Software (Python GUI)

| Component          | Library/Tool     | Purpose                          |
|--------------------|------------------|----------------------------------|
| CAN Interface      | libTSCANAPI      | Communicate with TOSUN TC1001    |
| CAN Abstraction    | python-can       | Unified CAN bus API              |
| DBC Parsing        | cantools          | Decode CAN signals from DBC file |
| GUI Framework      | tkinter + ttk    | Dashboard window and widgets     |
| Threading          | threading         | CAN reader runs in background    |

### 6.3 Platform Support for TOSUN TC1001

| Platform       | Library          | Status      |
|----------------|------------------|-------------|
| Windows 64-bit | libTSCANAPI      | Supported   |
| Windows 32-bit | TSMasterAPI      | Supported   |
| Linux 64-bit   | libTSCANAPI      | Supported   |
| macOS          | —                | Not supported (proprietary HID protocol) |

> **macOS limitation**: The TOSUN TC1001 uses a proprietary USB HID protocol (VID 0x5453, PID 0x0001, usage_page 0xFFA0). While macOS detects the device as a USB HID device (driverless), the communication protocol is encapsulated in TOSUN's closed-source `libTSH` library, which is only available for Windows (.dll) and Linux (.so). There is no macOS (.dylib) build.

---

## 7. Process: Connecting GUI to Hardware

### Step 1: Verify Hardware Connections
- VL53L5CX powered (green LED on) and connected via I2C to S32K144
- S32K144 powered via USB-C (red LEDs on) with firmware running
- TC1001 connected via DB9 to S32K144 CAN pins, USB to PC
- TC1001 "CAN" and "Link" LEDs should light up when CAN traffic flows

### Step 2: Verify CAN Traffic (using TS Master)
- Open TS Master on Windows/Linux
- Select TC1001 device, set bitrate to 500 kbps
- Start receive — you should see messages 0x411, 0x412, 0x413, 0x414, 0x415
- Confirm data is changing (zone distances vary with objects in front of sensor)

### Step 3: Install Python Dependencies
```bash
pip install python-can cantools libTSCANAPI
```

### Step 4: Run the Dashboard
```bash
python can_dashboard.py
```
1. Click **Load DBC** → select `tof_vl53l5cx_dbc.dbc`
2. Select interface:
   - **tosun** — for TOSUN TC1001 (auto-detects device)
   - **virtual (demo)** — simulated ToF data, no hardware needed
   - **slcan / pcan / socketcan** — for other CAN adapters
3. Set bitrate: **500000**
4. Click **Connect**

> **Quick test (no hardware):** Select "virtual (demo)" and click Connect. The GUI will display simulated sensor data immediately.

### Step 5: View Live Data
- **CAN Messages tab**: Raw message view (ID, DLC, data bytes, timing)
- **Decoded Signals tab**: All 16 zone distances + statuses decoded via DBC
- **Signal Map tab**: DBC signal definitions (name, type, start bit, factor, etc.)
- **ToF 4x4 Grid tab**: Visual color-coded 4x4 distance grid

---

## 8. File Inventory

| File                      | Description                                        |
|---------------------------|----------------------------------------------------|
| `tof_vl53l5cx_dbc.dbc`   | DBC file — CAN message/signal definitions          |
| `can_dashboard.py`       | Main GUI dashboard (TS Master style, 4 tabs)       |
| `tof_dashboard.py`       | Standalone ToF grid dashboard (tkinter, simpler)   |
| `tof_can_terminal.py`    | Terminal-based live display (ANSI colors, no GUI)   |
| `CLAUDE.md`              | Project context for Claude Code                    |
| `SYSTEM_ARCHITECTURE.md` | This document                                      |

---

## 9. Architecture Diagram

```
    ┌─────────────────────────────────────────────────────────────────┐
    │                         PC (Windows/Linux)                      │
    │                                                                 │
    │  ┌──────────────┐    ┌───────────┐    ┌──────────────────────┐  │
    │  │ can_dashboard │◄──│ python-can│◄──│  libTSCANAPI         │  │
    │  │   .py (GUI)   │   │           │   │  (TOSUN driver)      │  │
    │  │              │    │           │    │                      │  │
    │  │ ┌──────────┐ │   │           │    └──────────┬───────────┘  │
    │  │ │ cantools │ │    └───────────┘               │              │
    │  │ │ (DBC     │ │                                │ USB HID      │
    │  │ │  parser) │ │                                │              │
    │  │ └──────────┘ │                                │              │
    │  └──────────────┘                                │              │
    └──────────────────────────────────────────────────┼──────────────┘
                                                       │
                                              ┌────────▼────────┐
                                              │  TOSUN TC1001   │
                                              │  USB-to-CAN     │
                                              │  (DB9 connector)│
                                              └────────┬────────┘
                                                       │ CAN Bus
                                              CAN_H (pin7), CAN_L (pin2)
                                                       │
                                    ┌──────────────────▼──────────────────┐
                                    │     SmartWheels Micro EV3           │
                                    │     NXP S32K144 @ 112MHz           │
                                    │                                     │
                                    │  ┌─────────────┐  ┌──────────────┐ │
                                    │  │ CAN FD      │  │ I2C Master   │ │
                                    │  │ Transceiver │  │              │ │
                                    │  │ (integrated)│  │ A0=SCL       │ │
                                    │  │             │  │ A1=SDA       │ │
                                    │  │ CAN_H ──────│  │ A16=RST      │ │
                                    │  │ CAN_L ──────│  │              │ │
                                    │  └─────────────┘  └──────┬───────┘ │
                                    │                          │         │
                                    └──────────────────────────┼─────────┘
                                                               │ I2C
                                                    ┌──────────▼──────────┐
                                                    │    VL53L5CX         │
                                                    │    ToF Imager       │
                                                    │    4x4 (16 zones)   │
                                                    │                     │
                                                    │  SDA, SCL, RST      │
                                                    │  GND, 3.3V          │
                                                    └─────────────────────┘
```

---

## 10. Known Limitations

1. **macOS not supported** for TOSUN TC1001 — use Windows or Linux
2. **CAN bus bitrate** must match between S32K144 firmware and TC1001 (500 kbps)
3. **No CAN termination** discussed — ensure 120Ω termination resistors are present at both ends of the CAN bus (the SmartWheels board may have one built-in; the TC1001 may also have one — check documentation)
4. **I2C pull-ups** — the VL53L5CX breakout board typically includes pull-up resistors; verify if the SmartWheels board also has them to avoid double pull-ups

---

## 11. Next Steps

1. **Update `can_dashboard.py`** to use `libTSCANAPI` as the CAN interface for TOSUN TC1001
2. **Add virtual/demo mode** for testing the GUI without hardware
3. **Test on Windows/Linux** where TOSUN TC1001 is fully supported
4. **Verify CAN termination** — check if 120Ω resistors are present
