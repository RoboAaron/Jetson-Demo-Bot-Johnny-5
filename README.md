# Jetson Demo Bot - Johnny 5

Self-balancing robot platform using a Teensy 4.1 for real-time control and Jetson for higher-level features.

## System Overview

### Hardware

- Jetson AGX Orin: higher-level compute, ROS2 stack, integration tooling
- Teensy 4.1: hard real-time balance and motor control loops
- BNO085 IMU: fused orientation + gyro data
- Dual FSESC motor controllers: current control over UART
- LDROBOT LiDAR: mapping/navigation integration path

### Communication

- Jetson <-> Teensy: USB serial at 2,000,000 baud
- Teensy <-> ESCs: UART at 115200 baud
- Teensy <-> IMU: I2C

## Current Control Status

- The active balance firmware is `teensy_balance_cascaded/teensy_balance_cascaded.ino`.
- The robot balances, holds its heading and returns to its spot after a light push (first floor run, 2026-12-29). Slopes are untested, and steering is not built.
- Fixes behind the stable standing:
  - BNO085 reset recovery fixes (`wasReset()` report re-enable sequence)
  - PID state-reset fix for `PID_v1` MANUAL->AUTOMATIC transitions
  - dither-based low-speed drive assist replacing step-style stiction compensation
  - field-tuned defaults + settings version bump (`SETTINGS_MAGIC`)
- Current focus: the push test facing uphill and downhill. See the [status and game plan](docs/STATUS_AND_GAME_PLAN.md).

## Quick Start

### Flash Teensy firmware (Linux)

```bash
cd teensy_balance_cascaded
arduino-cli compile --fqbn teensy:avr:teensy41 .
teensy_loader_cli --mcu=TEENSY41 -w -v teensy_balance_cascaded.ino.hex
```

### Run tuning GUI

```bash
python3 tuning_code/robot_tuning_gui.py
```

Important: only one host can own the Teensy USB connection at a time (Jetson or development laptop).

## Repository Layout

```text
teensy_balance_cascaded/        Active balance firmware
tuning_code/                    GUI + comms + log evaluation tools
ldrobot_lidar_ros2/             LiDAR setup and ROS2 launch/config scripts
firmware/                       Firmware design docs and patch artifacts
archive/                        Old firmware kept for reference. Do not flash
docs/delivery/                  Backlog, PBI/task tracking, implementation records
docs/hardware/                  Wiring and hardware integration notes
docs/setup/                     Setup/config guides
```

## Setup Entry Points

- Jetson/Linux setup guide: `setup_ubuntu_dev.md`
- Windows host setup script: `setup_windows_dev.bat`
- FSESC setup notes: `docs/setup/setup_fsesc_config.md`
- Hardware direction map: `docs/hardware/motor_direction_configuration.md`

## Planning and Design Docs

- **Current state and game plan: [`docs/STATUS_AND_GAME_PLAN.md`](docs/STATUS_AND_GAME_PLAN.md)**
- **Goals, requirements and roadmap: [`docs/PROJECT_GOALS_AND_ROADMAP.md`](docs/PROJECT_GOALS_AND_ROADMAP.md)**
- Plans for stuck wheels, heading and Jetson driving: [`docs/CONTROL_PLANS.md`](docs/CONTROL_PLANS.md)
- Backlog (source of truth): `docs/delivery/backlog.md`
- PBI-4 balance work: `docs/delivery/4/prd.md`
- Task index for PBI-4: `docs/delivery/4/tasks.md`
- Balance roadmap: `docs/delivery/4/BALANCE_TUNING_ROADMAP.md`

## Branching Note

`main` holds consolidated releases. Current work is on `work/safety-containment-20261226`, which is well ahead of `main` as of 2026-12-28. The `v0.1-balance-working` tag marks the milestone where the balance loop reached stable field behavior.

## Testing

### Running Tests Locally

The repository includes CI and hardware-free tests to catch broken firmware or ROS changes before they reach the robot.

#### Python Serial Protocol Tests

Tests the Jetson-to-Teensy serial protocol parser (`tuning_code/teensy_comms.py`):

```bash
# Install dependencies
pip3 install pytest pyserial

# Run Python tests
pytest tests/ -v
pytest jetson/tests jetson/ros2/test -v
```

Coverage:
- `#VEL` command format validation
- `R:` telemetry parsing (cascaded, single-loop, all historical formats)
- `SYNC:` and `GAINS:` parameter synchronization
- Communication statistics parsing

#### Firmware Logic Tests

Tests balance state machine and PID re-arm logic without hardware:

```bash
cd tests/firmware
cmake .
make
./firmware_tests
```

Coverage:
- IMU settle timing and conditions
- Balance state transitions (angle limits, safety cutoff)
- PID freeze/rearm logic (the `rearmBalancePID()` state-reset fix from 4-8)
- Motor arming conditions and ramp scaling

**How it works:** The testable logic lives in `teensy_balance_cascaded/balance_state_logic.h`. The firmware includes it directly, and the tests use it via a symlink (`tests/firmware/balance_logic.h`). This guarantees tests always verify the actual code that runs on the robot, with zero risk of drift.

#### Firmware Compilation

Compile the Teensy firmware to verify library dependencies and catch syntax errors:

```bash
# Install Arduino CLI
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | sh

# Install Teensy core
arduino-cli config init
arduino-cli core update-index --additional-urls https://www.pjrc.com/teensy/package_teensy_index.json
arduino-cli core install teensy:avr --additional-urls https://www.pjrc.com/teensy/package_teensy_index.json

# Install libraries (pinned versions)
arduino-cli lib install "Adafruit BNO08x@1.2.4"
arduino-cli lib install "PID@1.2.1"
# Note: VescUart requires manual installation from VescUart.zip

# Compile firmware
arduino-cli compile --fqbn teensy:avr:teensy41 teensy_balance_cascaded/teensy_balance_cascaded.ino
```

#### ROS 2 Build Test

Build ROS 2 packages without hardware dependencies (requires ROS 2 Humble):

```bash
source /opt/ros/humble/setup.bash

# Create a workspace
mkdir -p test_ws/src
cp -r jetson/ros2 test_ws/src/balance_bridge
cp -r johnny5_sensor_fusion test_ws/src/
cp -r johnny5_description test_ws/src/
cp -r johnny5_bringup test_ws/src/

# Build
cd test_ws
colcon build --symlink-install
```

**Note:** `johnny5_gazebo` is skipped in CI due to heavy Gazebo dependencies; test locally if needed.

### Continuous Integration

GitHub Actions runs all tests automatically on every push and pull request:
- ✓ Teensy firmware compilation (main firmware + variants)
- ✓ ROS 2 package builds (balance_bridge, sensor_fusion, description, bringup)
- ✓ Python protocol tests (teensy_comms.py)
- ✓ Firmware logic tests (balance state machine)

See `.github/workflows/ci.yml` for details.
