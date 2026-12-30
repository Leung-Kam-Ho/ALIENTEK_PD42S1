# alientek-pd42s1

Python library and CLI to control the **ALIENTEK (正点原子) PD42S1** FOC closed-loop stepper motor driver over its **USB Type-C** virtual serial port (or TTL/RS485 UART).

Implements the official ALIENTEK PD42S1 custom binary serial protocol (`0xC5 ... 0x5C`, 8-bit additive checksum, big-endian payloads, `51200 counts/rev`).

## Hardware Setup

1. Supply **12–32 V DC** (recommended $\ge 3\text{ A}$) to the PD42S1 motor power input.
2. Connect the **USB Type-C** port to your computer. On firmware **V1.5+** (tested on **FW V1.7 / HW V1.0**), the onboard Nationstech `N32G43x` MCU enumerates as a USB CDC virtual serial port (`VID 0x19F5`, `PID 0x5740`, e.g. `/dev/cu.usbmodemN32G43x1` on macOS).
3. Ensure the driver is using the **ALIENTEK custom protocol** (default; if Modbus-RTU is enabled on the OLED menu, set `MODBUS -> Disable`).

## Installation

Using [`uv`](https://docs.astral.sh/uv/):

```bash
uv sync
```

Or with `pip`:

```bash
pip install -e .
```

## CLI Usage (`alientek-pd42s1`)

### Global Options (placed before the subcommand)

| Flag | Default | Description |
| :--- | :--- | :--- |
| `-p`, `--port PATH` | auto-detect | Serial port path (e.g. `/dev/cu.usbmodemN32G43x1`) |
| `-a`, `--address N` | `1` | Slave address (`1..255`) |
| `-b`, `--baudrate N` | `115200` | UART baudrate |
| `-g`, `--gear-ratio R` | `1.0` | Gearbox reduction ratio (motor turns per 1 output turn, e.g. `4` for 1:4) |
| `-o`, `--offset COUNTS` | `0` | Software zero offset in raw encoder counts (e.g. `27308` means raw `27308` = `0°`) |

### All CLI Commands

```bash
# --- Discovery & Telemetry ---
uv run alientek-pd42s1 ports                                        # List connected PD42S1 Type-C ports
uv run alientek-pd42s1 -g 4 -o 27308 info                           # Full version, telemetry, PID, config & homing dump
uv run alientek-pd42s1 -g 4 -o 27308 status                         # One-line live status readout
uv run alientek-pd42s1 -g 4 -o 27308 status --watch 0.2             # Continuous live status polling (every 0.2 s)

# --- Enable / Disable / Stop / Fault Recovery ---
uv run alientek-pd42s1 enable                                       # Engage closed-loop holding torque (0xFA 0x00)
uv run alientek-pd42s1 disable                                      # Release motor shaft / freewheel (0xFA 0x01)
uv run alientek-pd42s1 stop --accel 100                             # Smoothly decelerate to 0 RPM (0xF1)
uv run alientek-pd42s1 estop                                        # Immediate hard brake stop (0xFC)
uv run alientek-pd42s1 zero                                         # Zero hardware position, error & pulse counter (0xF8)
uv run alientek-pd42s1 clear                                        # Clear brake/fault/stall/disabled state (0xFB)
uv run alientek-pd42s1 unlock-stall                                 # Unlock stall protection flag (0xF9)

# --- Absolute Position Control (0xF2) ---
# Target flag is one of: --deg DEG | --rev REV | --counts COUNTS
# Optional flags: --rpm 300 | --accel 50 | --wait | --timeout 30.0
uv run alientek-pd42s1 -g 4 -o 27308 move-abs --deg 0 --rpm 300 --wait
uv run alientek-pd42s1 -g 4 -o 27308 move-abs --deg 90 --rpm 300 --accel 50 --wait
uv run alientek-pd42s1 -g 4 -o 27308 move-abs --rev 0.5 --rpm 300 --wait
uv run alientek-pd42s1 move-abs --counts 51200 --rpm 300 --wait --timeout 15

# --- Relative Position Control (0xF3) ---
# Target flag is one of: --deg DEG | --rev REV | --counts COUNTS
# Optional flags: --rpm 300 | --accel 50 | --wait | --timeout 30.0
uv run alientek-pd42s1 -g 4 move-rel --deg 90 --rpm 120 --accel 50 --wait
uv run alientek-pd42s1 -g 4 move-rel --deg -90 --rpm 120 --wait
uv run alientek-pd42s1 -g 4 move-rel --rev 1.0 --rpm 300 --wait
uv run alientek-pd42s1 move-rel --counts -12800 --rpm 300 --wait

# --- Speed & Torque Control ---
uv run alientek-pd42s1 speed 180 --accel 50                         # Continuous CW at 180 motor RPM (0xF1)
uv run alientek-pd42s1 speed -180 --accel 50                        # Continuous CCW at 180 motor RPM (0xF1)
uv run alientek-pd42s1 torque 400                                   # Torque mode +400 mA (-3000..3000) (0xF0)

# --- Work Mode & Homing ---
# Modes: position | speed | torque | pulse | pwm-position | pwm-torque | pwm-speed
uv run alientek-pd42s1 mode position                                # Switch driver work mode (0x62)
uv run alientek-pd42s1 home nearest                                 # Start homing: single | nearest | multi (0x92)
uv run alientek-pd42s1 home-abort                                   # Abort in-progress homing (0x93)

# --- System Commands ---
uv run alientek-pd42s1 save                                         # Save RAM parameters to Flash/EEPROM (0x04)
uv run alientek-pd42s1 restart                                      # Soft-reboot driver (0x02)
uv run alientek-pd42s1 calibrate                                    # Auto-calibrate encoder (UNLOADED shaft only! 0x01)
```

## Python API

```python
import time
from alientek_pd42s1 import PD42S1

with PD42S1(gear_ratio=4.0, zero_offset=27308) as motor:  # raw pos 27308 = logical 0 deg
    ver = motor.get_version()
    status = motor.get_system_status()
    print(
        f"PD42S1 {ver.firmware} | Vbus={status.bus_voltage_v:.2f} V | "
        f"Output Pos={motor.get_position_degrees():.2f} deg"
    )

    motor.enable()

    # Closed-loop position moves (+90 deg output = 360 deg motor with 1:4 gear)
    motor.move_absolute_degrees(0, speed_rpm=300, acceleration=50, wait=True)
    motor.move_absolute_degrees(90, speed_rpm=300, acceleration=50, wait=True)
    motor.move_relative_degrees(-90, speed_rpm=300, acceleration=50, wait=True)

    # Gear ratio & zero offset can also be changed dynamically
    motor.gear_ratio = 4.0
    motor.zero_offset = 27308
    # Or capture the current physical position as software zero:
    # motor.set_zero_offset_here()

    # Continuous speed mode (speed_rpm is motor RPM)
    motor.set_speed(60.0, acceleration=40)
    time.sleep(2.0)
    motor.stop()
```

### Method Overview

- **Telemetry (`0x20`–`0x32`)**: `get_version()`, `get_bus_voltage()`, `get_phase_current()`, `get_electrical_params()`, `get_flux()`, `get_speed()`, `get_position()`, `get_raw_position()`, `get_position_degrees()`, `get_position_revolutions()`, `get_position_error()`, `get_pulse_count()`, `get_motor_state()`, `is_enabled()`, `is_in_position()`, `is_stalled()`, `get_stall_current()`, `get_system_status()`, `get_config()`, `get_current_pid()`, `get_speed_pid()`, `get_position_pid()`, `set_zero_offset_here()`
- **Motion (`0xF0`–`0xFC`)**: `set_torque()`, `set_speed()`, `move_absolute()`, `move_absolute_degrees()`, `move_absolute_revolutions()`, `move_relative()`, `move_relative_degrees()`, `move_relative_revolutions()`, `wait_until_in_position()`, `stop()`, `emergency_stop()`, `enable()`, `disable()`, `set_enabled()`, `zero_position()`, `unlock_stall()`, `clear_status()`
- **Configuration (`0x60`–`0x73`)**: `set_work_mode()`, `set_position_pid()`, `set_speed_pid()`, `set_max_torque()`, `set_microstep()`, `set_target_current()`, `set_stall_protection()`, `set_stall_current()`, `set_address()`, `set_group_address()`, `set_uart_baudrate()`, `set_can_baudrate()`, `set_can_id()`, `set_protocol()`, `set_dir_polarity()`, `set_en_polarity()`, `set_echo()`, `set_key_lock()`, `set_auto_screen_off()`, `set_io_start_level()`
- **Homing (`0x90`–`0x96`)**: `set_home_zero()`, `set_homing_params()`, `start_homing()`, `abort_homing()`, `get_homing_config()`, `set_homing_timeout()`, `get_homing_state()`
- **System (`0x01`–`0x04`)**: `calibrate_encoder()` (unloaded motor only!), `restart()`, `factory_reset()`, `save_parameters()`
- **Raw Protocol**: `send_command()`

> **Note:** By default `auto_switch_mode=True` automatically sends `set_work_mode()` (`0x62`) before `set_torque()`, `set_speed()`, `move_absolute()`, or `move_relative()` so commands work even if the driver booted in `PULSE` mode. Pass `auto_switch_mode=False` if you prefer to manage modes manually.

## Examples

- **[examples/sweep_90.py](examples/sweep_90.py)** — Continuously sweeps between `-90°` and `+90°` (returns to `0°` on `Ctrl+C`):
  ```bash
  uv run python examples/sweep_90.py
  # Customize speed, pause, gear ratio, offset, or finite cycle count:
  uv run python examples/sweep_90.py -g 4 -o 27308 --rpm 200 --pause 0.5 --cycles 5
  ```
- **[examples/slider_control.py](examples/slider_control.py)** — Real-time **Web UI** angle slider (`http://127.0.0.1:8765`, stdlib HTTP + SSE, zero extra deps) with live SVG dial, RPM/accel tuning, live gear ratio & offset controls, presets, `Set Zero Here`, and Enable/Disable toggle:
  ```bash
  uv run python examples/slider_control.py
  # Or restrict range to -90°..+90° / listen on LAN:
  uv run python examples/slider_control.py -g 4 -o 27308 --min-deg -90 --max-deg 90 --host 0.0.0.0
  ```

## Documentation

- **[Python API & CLI Reference](docs/api.md)** — Full method signatures, `gear_ratio` & `zero_offset` rules, dataclasses, exceptions, and complete per-command CLI documentation
- **[PD42S1 Serial Protocol Reference](docs/protocol.md)** — Complete `0xC5 ... 0x5C` frame spec, checksum, error codes, and every command table (`0x01`–`0xFC`)

## Testing

```bash
uv run pytest -v
```
