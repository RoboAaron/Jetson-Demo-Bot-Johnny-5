# Robot Physical Characteristics

Authoritative source: [`johnny5_bringup/config/robot_params.yaml`](../../johnny5_bringup/config/robot_params.yaml)

## Overview

This document summarizes Johnny 5's physical dimensions, motor specs, and safety limits. All values are defined once in `robot_params.yaml` and referenced across ROS 2 nodes, Python tests, and documentation.

## Dimensions

- **Wheel radius**: 0.08255 m (6.5" hoverboard hub motors, confirmed from BOM)
- **Wheel separation**: 0.30 m (~12", tentative — measure on hardware)
- **Chassis (base plate)**: 8" × 8" (0.203 m × 0.203 m, confirmed)
- **Chassis height**: ~11" (0.28 m, tentative — 3 plates + standoffs)

## Motors & Power

- **ESC**: FSESC6.7 Pro (dual motor controllers)
- **Max motor current**: 50 A per motor
- **Motor poles**: 14 (hoverboard hub motors)
- **Battery**: 10S LiPo (30-42V)
- **CAN interface**: `can0` @ 500 kbps
- **CAN IDs**: Left ESC = 1, Right ESC = 2

## Velocity Limits

- **Max linear velocity**: 3.5 m/s (~8 mph target)
- **Max angular velocity**: 3.0 rad/s

## Safety

- **Max tilt angle**: 25° (firmware safety cutoff, see `balance_state_logic.h`)
- **Watchdog timeout**: 500 ms (ROS 2 side)
- **Firmware failsafes** (PBI-3):
  - Command timeout: 250ms (zero velocity) / 1000ms (disable motors)
  - Latched tip-over stop: motors stay disabled after 25° cutoff until 'o' re-arm
  - Remote kill: PS3 Circle button disables motors via ESP32→Jetson→Teensy path

## Update Policy

Values marked `[TENTATIVE]` in `robot_params.yaml` are estimates. Measure on hardware and update the YAML file, then regenerate this documentation with:

```bash
# After updating robot_params.yaml, verify:
python3 tests/python/test_robot_params.py
```

Do not duplicate physical constants in multiple files. Reference `robot_params.yaml` as the single source of truth.
