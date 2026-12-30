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

## CLI Usage

The package installs the `alientek-pd42s1` command. By default it auto-detects the connected PD42S1 USB Type-C port (override with `-p /dev/cu.usbmodem...`, `-a <addr>`, `-b <baud>`).

```bash
# Detect connected PD42S1 Type-C ports
uv run alientek-pd42s1 ports

# Print version, live telemetry, configuration, and homing settings
uv run alientek-pd42s1 info

# Live telemetry (poll every 0.2 s)
uv run alientek-pd42s1 status --watch 0.2

# Enable / disable motor holding torque
uv run alientek-pd42s1 enable
uv run alientek-pd42s1 disable

# Relative position move (+90 degrees at 120 RPM, wait until complete)
uv run alientek-pd42s1 move-rel --deg 90 --rpm 120 --wait

# Absolute position move (1 full revolution = 51200 counts)
uv run alientek-pd42s1 move-abs --rev 1.0 --rpm 300 --wait

# With a 1:4 reduction gearbox (4x counts per output revolution = 204800 counts/rev)
uv run alientek-pd42s1 --gear-ratio 4 info
uv run alientek-pd42s1 --gear-ratio 4 move-abs --deg 90 --rpm 300 --wait

# Continuous speed control (negative = CCW)
uv run alientek-pd42s1 speed 180 --accel 50
uv run alientek-pd42s1 stop

# Torque (Iq current) control in mA (-3000..3000)
uv run alientek-pd42s1 torque 400

# Zero position counter / clear faults / immediate hard brake
uv run alientek-pd42s1 zero
uv run alientek-pd42s1 clear
uv run alientek-pd42s1 estop
```

## Python API

```python
import time
from alientek_pd42s1 import PD42S1

with PD42S1(gear_ratio=4.0) as motor:  # gear_ratio=1.0 by default; 4.0 for a 1:4 gearbox
    ver = motor.get_version()
    status = motor.get_system_status()
    print(
        f"PD42S1 {ver.firmware} | Vbus={status.bus_voltage_v:.2f} V | "
        f"Output Pos={motor.get_position_degrees():.2f} deg"
    )

    motor.enable()

    # Relative closed-loop position move (+90 deg output = 360 deg motor with 1:4 gear)
    motor.move_relative_degrees(90, speed_rpm=300, acceleration=50, wait=True)
    motor.move_absolute_degrees(0, speed_rpm=300, acceleration=50, wait=True)

    # Gear ratio can also be changed anytime
    motor.gear_ratio = 1.0

    # Continuous speed mode (speed_rpm is motor RPM)
    motor.set_speed(60.0, acceleration=40)
    time.sleep(2.0)
    motor.stop()
```

### Key Methods

- **Telemetry (`0x20`–`0x32`)**: `get_version()`, `get_bus_voltage()`, `get_phase_current()`, `get_electrical_params()`, `get_flux()`, `get_speed()`, `get_position()`, `get_position_degrees()`, `get_position_error()`, `get_motor_state()`, `is_enabled()`, `is_in_position()`, `is_stalled()`, `get_system_status()`, `get_config()`, `get_current_pid()`, `get_speed_pid()`, `get_position_pid()`
- **Motion (`0xF0`–`0xFC`)**: `set_torque()`, `set_speed()`, `move_absolute()`, `move_absolute_degrees()`, `move_relative()`, `move_relative_degrees()`, `wait_until_in_position()`, `stop()`, `emergency_stop()`, `enable()`, `disable()`, `zero_position()`, `unlock_stall()`, `clear_status()`
- **Configuration (`0x60`–`0x73`)**: `set_work_mode()`, `set_position_pid()`, `set_speed_pid()`, `set_max_torque()`, `set_microstep()`, `set_stall_protection()`, `set_stall_current()`, `set_address()`, `set_uart_baudrate()`, `set_can_baudrate()`, `set_protocol()`, `set_key_lock()`, `set_auto_screen_off()`
- **Homing (`0x90`–`0x96`)**: `set_home_zero()`, `set_homing_params()`, `start_homing()`, `abort_homing()`, `get_homing_config()`, `set_homing_timeout()`, `get_homing_state()`
- **System (`0x01`–`0x04`)**: `calibrate_encoder()` (unloaded motor only!), `restart()`, `factory_reset()`, `save_parameters()`

> **Note:** By default `auto_switch_mode=True` automatically sends `set_work_mode()` (`0x62`) before `set_torque()`, `set_speed()`, `move_absolute()`, or `move_relative()` so commands work even if the driver booted in `PULSE` mode. Pass `auto_switch_mode=False` if you prefer to manage modes manually.

## Protocol Summary

- **Serial settings**: `115200 8N1` (default), slave address `0x01`
- **Frame format**: `[0xC5] [Addr] [Cmd] [Data...] [Checksum] [0x5C]`
- **Checksum**: `sum(frame[:-2]) & 0xFF`
- **Byte order**: Big-endian (`>f` IEEE-754 float, `>h`/`>H` 16-bit, `>i`/`>I` 32-bit)
- **Encoder resolution**: `51200` counts per mechanical revolution
- **Result codes** (response Byte 1): `0x01` OK, `0xE1` frame too short, `0xE2` bad head, `0xE3` bad tail, `0xE4` checksum error, `0xE5` unsupported command, `0xE6` illegal data

## Documentation

- **[Python API & CLI Reference](docs/api.md)** — Full method signatures, `gear_ratio` scaling rules, dataclasses, exceptions, and CLI flags
- **[PD42S1 Serial Protocol Reference](docs/protocol.md)** — Complete `0xC5 ... 0x5C` frame spec, checksum, error codes, and every command table (`0x01`–`0xFC`)

## Testing

```bash
uv run pytest -v
```
