# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

CAN bus GUI application for displaying real-time data from a VL53L5CX Time-of-Flight multizone sensor. The DBC file defines the CAN message layout; the tool used for CAN interaction is **TS Master**.

## DBC Structure

- **Sensor**: S32K144 + VL53L5CX ToF (4x4 mode, 16 zones)
- **Bus**: Standard CAN, 100ms cycle time per message
- **Messages**:
  - `0x411` (1041) ToF_Row0 — Zones 0-3 (top row)
  - `0x412` (1042) ToF_Row1 — Zones 4-7
  - `0x413` (1043) ToF_Row2 — Zones 8-11
  - `0x414` (1044) ToF_Row3 — Zones 12-15 (bottom row)
  - `0x415` (1045) ToF_Status — Resolution, frequency, sensor health, frame/error counters
- **Zone encoding** (per zone, 16-bit LE): `bit[8:0]` = distance (cm), `bit[10:9]` = status, `bit[15:11]` = reserved
- **Status values**: 0=Valid, 1=Sigma_High, 2=Error, 3=No_Target
- **Distance range**: 0-400 cm valid, 511 = invalid/no target
