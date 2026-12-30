# Python API & CLI Reference

Complete usage reference for the `alientek_pd42s1` Python package and every `alientek-pd42s1` CLI command.

---

## 1. Connecting (`PD42S1`)

```python
from alientek_pd42s1 import PD42S1, find_port, list_ports

print(list_ports())  # e.g. ['/dev/cu.usbmodemN32G43x1']

with PD42S1(
    port=None,              # Auto-detects Type-C N32G43x port if None
    address=1,              # Slave address 1..255
    baudrate=115200,        # UART baudrate
    timeout=0.5,            # Per-command reply timeout (seconds)
    gear_ratio=4.0,         # Motor turns per 1 output turn (e.g. 4.0 for 1:4 gearbox)
    zero_offset=27308,      # Raw encoder count corresponding to logical 0 (default 0)
    auto_switch_mode=True,  # Sends 0x62 mode switch before motion commands
) as motor:
    ...
```

### Properties

| Property | Type | Description |
| :--- | :--- | :--- |
| `motor.port` | `str` | Serial device path |
| `motor.address` | `int` | Active slave address (`1..255`) |
| `motor.gear_ratio` | `float` | Read/write gearbox reduction ratio (`> 0`). Default `1.0`. |
| `motor.zero_offset` | `int` | Read/write software zero offset in raw encoder counts (logical `0` = raw `zero_offset`). Default `0`. |
| `motor.counts_per_rev` | `float` | Encoder counts per output revolution (`51200 * gear_ratio`). |

### Unit Conventions (`gear_ratio` & `zero_offset`)

| Unit / Method Group | Scaled by `gear_ratio`? | Shifted by `zero_offset`? | Example (`gear_ratio=4.0`, `zero_offset=27308`) |
| :--- | :--- | :--- | :--- |
| `get_position_degrees()` / `move_absolute_degrees()` | **Yes** | **Yes** | `0°` ↔ raw `27308`; `90°` ↔ raw `78508` |
| `get_position_revolutions()` / `move_absolute_revolutions()` | **Yes** | **Yes** | `0.0 rev` ↔ raw `27308`; `1.0 rev` ↔ raw `232108` |
| `move_relative_degrees()` / `move_relative_revolutions()` | **Yes** | No (relative delta) | `+90°` moves `+51200` counts |
| `get_position()` / `move_absolute(counts)` | No (native counts) | **Yes** | logical `0` ↔ raw `27308` |
| `get_raw_position()` / `SystemStatus.position` | No (native counts) | No (raw hardware) | raw `27308` |
| `move_relative(delta)` | No (native counts) | No (relative delta) | `+51200` moves `+51200` counts |
| `speed_rpm` / `get_speed()` | No (native motor RPM) | No | `300 RPM` motor = `75 RPM` output |

---

## 2. Motion Control Methods

```python
# Enable / disable power stage
motor.enable()                  # 0xFA (0x00) - engage closed-loop holding torque
motor.disable()                 # 0xFA (0x01) - release shaft (freewheel)
motor.set_enabled(True)

# Absolute position control (0xF2; adds zero_offset automatically)
motor.move_absolute_degrees(0.0, speed_rpm=300, acceleration=50, wait=True, timeout=30.0)
motor.move_absolute_degrees(90.0, speed_rpm=300, acceleration=50, wait=True)
motor.move_absolute_revolutions(1.0, speed_rpm=300, acceleration=50, wait=True)
motor.move_absolute(51200, speed_rpm=300, acceleration=50, wait=True)

# Relative position control (0xF3)
motor.move_relative_degrees(-45.0, speed_rpm=300, acceleration=50, wait=True)
motor.move_relative_revolutions(-0.25, speed_rpm=300, acceleration=50, wait=True)
motor.move_relative(-12800, speed_rpm=300, acceleration=50, wait=True)

# Wait for an async move (wait=False) to complete; raises on stall or timeout
motor.wait_until_in_position(timeout=30.0, poll_interval=0.05)

# Continuous speed mode (0xF1; signed motor RPM in [-6000, 6000], acceleration 0..200)
motor.set_speed(120.0, acceleration=50)
motor.set_speed(-120.0, acceleration=50)
motor.stop(acceleration=100)    # Smoothly ramps to 0 RPM

# Torque (Iq current) mode (0xF0; signed mA in [-3000, 3000])
motor.set_torque(500)
motor.set_torque(-500)

# Zeroing, faults & emergency stop
motor.zero_position()           # 0xF8 - zero hardware position, error, and pulse counter
motor.set_zero_offset_here()    # Software zero: sets motor.zero_offset = motor.get_raw_position()
motor.unlock_stall()            # 0xF9 - clear stall lock
motor.clear_status()            # 0xFB - clear brake / fault / stall / disabled flags
motor.emergency_stop()          # 0xFC - immediate hard brake (call clear_status/disable after)
```

---

## 3. Telemetry & Read Methods

| Method | Return Type | Description |
| :--- | :--- | :--- |
| `get_version()` | `VersionInfo` | `.firmware` (`"V1.7"`), `.hardware` (`"V1.0"`), `.firmware_raw`, `.hardware_raw` |
| `get_system_status()` | `SystemStatus` | All real-time telemetry in one round-trip (`0x31`): voltage, current, R/L/flux, speed, position, target, error, pulses, flags |
| `get_config()` | `DriverConfig` | All configuration parameters in one round-trip (`0x32`): mode, baudrates, microstep, max torque, PIDs, stall settings |
| `get_bus_voltage()` | `float` | DC supply voltage (`V`) |
| `get_phase_current()` | `int` | Real-time phase current (`mA`) |
| `get_electrical_params()` | `ElectricalParams` | `.resistance_ohm`, `.inductance_mh` |
| `get_flux()` | `float` | Magnetic flux (`mWb`) |
| `get_speed()` | `int` | Real-time motor speed (`RPM`) |
| `get_position()` | `int` | Logical position in counts (`raw - zero_offset`) |
| `get_raw_position()` | `int` | Unshifted raw hardware encoder count |
| `set_zero_offset_here()` | `int` | Sets `zero_offset` to current raw encoder position and returns it |
| `get_position_degrees()` | `float` | Output-shaft angle (`deg`, adjusted by `zero_offset` and `gear_ratio`) |
| `get_position_revolutions()` | `float` | Output-shaft revolutions (adjusted by `zero_offset` and `gear_ratio`) |
| `get_position_error()` | `int` | Tracking error (counts) |
| `get_pulse_count()` | `int` | Cumulative external input pulses |
| `get_motor_state()` | `MotorState` | `STOPPED`, `COMPLETED`, `RUNNING`, `OVERLOAD`, `STALLED`, `UNDERVOLTAGE`, `DISABLED` |
| `is_enabled()` | `bool` | `True` if holding torque is active |
| `is_in_position()` | `bool` | `True` if target position reached |
| `is_stalled()` | `bool` | `True` if stall protection tripped |
| `get_stall_current()` | `int` | Stall current threshold (`mA`) |
| `get_current_pid()` | `CurrentPID` | `.q_p`, `.q_i`, `.d_p`, `.d_i` |
| `get_speed_pid()` | `LoopPID` | `.p`, `.i`, `.d` |
| `get_position_pid()` | `LoopPID` | `.p`, `.i`, `.d` |

---

## 4. Configuration, Homing, System & Raw Methods

### Configuration (call `save_parameters()` to persist to Flash)

- `set_work_mode(mode: WorkMode)` — `POSITION`, `SPEED`, `TORQUE`, `PULSE`, `PWM_POSITION`, `PWM_TORQUE`, `PWM_SPEED` (`0x62`)
- `set_position_pid(p, i, d)` (`0x63`) / `set_speed_pid(p, i, d)` (`0x73`)
- `set_max_torque(current_ma)` (`0..3000`, `0x64`)
- `set_microstep(microstep)` (`1..256`, `0x65`)
- `set_target_current(current_ma)` (`-3000..3000`, `0x66`)
- `set_stall_protection(enabled: bool)` (`0x6A`) / `set_stall_current(current_ma)` (`0..3000`, `0x6B`)
- `set_address(new_address)` (`1..255`, `0x60`) / `set_group_address(group_address)` (`0x61`)
- `set_uart_baudrate(bps)` (`0x67`) / `set_can_baudrate(kbps)` (`125|250|500|1000`, `0x68`) / `set_can_id(can_id)` (`0x6C`)
- `set_protocol(ProtocolType.CUSTOM | ProtocolType.MODBUS_RTU)` (`0x69`)
- `set_dir_polarity(low_is_cw)` (`0x6D`) / `set_en_polarity(high_is_enable)` (`0x6E`) / `set_io_start_level(high_level)` (`0x72`)
- `set_echo(enabled)` (`0x6F`) / `set_key_lock(locked)` (`0x70`) / `set_auto_screen_off(enabled)` (`0x71`)

### Homing

- `set_home_zero(position=0)` (`0x90`)
- `set_homing_params(limit_mode: HomingLimitMode, direction: Direction, speed: int, limit_current_ma: int)` (`0x91`)
- `start_homing(mode: HomingMode = HomingMode.NEAREST)` (`0x92`)
- `abort_homing()` (`0x93`)
- `get_homing_config() -> HomingConfig` (`0x94`)
- `set_homing_timeout(timeout_ms: int)` (`0x95`)
- `get_homing_state() -> HomingState` (`0x96`)

### System & Raw Transport

- `save_parameters()` — Save RAM config to Flash (`0x04`)
- `restart()` — Soft reboot (`0x02`)
- `factory_reset()` — Restore factory defaults (`0x03`)
- `calibrate_encoder(timeout=30.0) -> CalibrationState` — Auto-calibrate encoder (**unloaded shaft only!** `0x01`)
- `send_command(command, payload=b"", *, expect_reply=True, expected_ok_length=None, timeout=None) -> ParsedFrame | None` — Low-level framed command sender

---

## 5. Exceptions

All exceptions inherit from `PD42S1Error`:

- `ProtocolError` — Malformed frame, wrong address/command, or unexpected payload length
  - `ChecksumError` — 8-bit additive checksum mismatch
- `CommandError` — Driver replied with non-OK `ResultCode` (`.command`, `.result_code`)
- `ResponseTimeoutError` — Subclass of both `PD42S1Error` and built-in `TimeoutError`

---

## 6. Helper Functions

```python
from alientek_pd42s1 import (
    COUNTS_PER_REV,          # 51200
    degrees_to_counts,
    counts_to_degrees,
    revolutions_to_counts,
    counts_to_revolutions,
)

degrees_to_counts(90.0, gear_ratio=4.0)       # -> 51200
counts_to_degrees(51200, gear_ratio=4.0)      # -> 90.0
revolutions_to_counts(1.0, gear_ratio=4.0)    # -> 204800
counts_to_revolutions(204800, gear_ratio=4.0) # -> 1.0
```

---

## 7. Complete CLI Reference (`alientek-pd42s1`)

### Global Options (place before the subcommand)

```text
alientek-pd42s1 [-p PORT] [-a ADDRESS] [-b BAUDRATE] [-g GEAR_RATIO] [-o OFFSET] <command> [options]
```

| Flag | Default | Description |
| :--- | :--- | :--- |
| `-p`, `--port PATH` | auto-detect | Serial port path (e.g. `/dev/cu.usbmodemN32G43x1`) |
| `-a`, `--address N` | `1` | Slave address (`1..255`) |
| `-b`, `--baudrate N` | `115200` | UART baudrate |
| `-g`, `--gear-ratio R` | `1.0` | Gearbox reduction ratio (e.g. `4` for 1:4) |
| `-o`, `--offset COUNTS` | `0` | Software zero offset in raw encoder counts (e.g. `27308`) |

---

### Discovery & Telemetry

#### `ports`
List detected PD42S1 USB Type-C serial ports (`VID 0x19F5 / PID 0x5740` or `N32G43x`). Exits with code `1` if none are found.
```bash
uv run alientek-pd42s1 ports
```

#### `info`
Print firmware/hardware version, gear ratio, zero offset, bus voltage, phase current, R/L/flux, logical and raw position, speed, run state, driver config, position/speed PIDs, stall protection, and homing configuration.
```bash
uv run alientek-pd42s1 -g 4 -o 27308 info
```

#### `status [-w SEC | --watch SEC]`
Print one-line live telemetry (`Vbus`, `I`, `Speed`, `Pos`, `Err`, `State`, `En`, `InPos`, `Stall`). Pass `-w` / `--watch` with an interval in seconds to poll continuously until `Ctrl+C`.
```bash
uv run alientek-pd42s1 -g 4 -o 27308 status
uv run alientek-pd42s1 -g 4 -o 27308 status --watch 0.2
```

---

### Power Stage, Stop & Fault Control

#### `enable`
Engage closed-loop holding torque (`0xFA 0x00`).
```bash
uv run alientek-pd42s1 enable
```

#### `disable`
Release motor power stage so the shaft spins freely (`0xFA 0x01`).
```bash
uv run alientek-pd42s1 disable
```

#### `stop [--accel 0..200]`
Smoothly decelerate to `0 RPM` via speed control (`0xF1`). Default `--accel 100`.
```bash
uv run alientek-pd42s1 stop
uv run alientek-pd42s1 stop --accel 50
```

#### `estop`
Immediate hard-brake stop (`0xFC`). Avoid holding hard-brake for long periods (can heat motor); follow with `clear` or `disable`.
```bash
uv run alientek-pd42s1 estop
```

#### `zero`
Zero the driver's hardware position counter, tracking error, and pulse count (`0xF8`).
```bash
uv run alientek-pd42s1 zero
```

#### `clear`
Clear fault, hard-brake, stall, and disabled flags (`0xFB`).
```bash
uv run alientek-pd42s1 clear
```

#### `unlock-stall`
Clear the stall protection lock (`0xF9`).
```bash
uv run alientek-pd42s1 unlock-stall
```

---

### Motion Commands

#### `move-abs (--deg DEG | --rev REV | --counts COUNTS) [--rpm 300] [--accel 50] [--wait] [--timeout 30.0]`
Move to an absolute target position (`0xF2`). Automatically switches to `POSITION` mode and adds `-o/--offset` to the target. `--deg` and `--rev` are scaled by `-g/--gear-ratio`; `--counts` is logical counts; `--rpm` is motor RPM (`0..6000`).
```bash
uv run alientek-pd42s1 -g 4 -o 27308 move-abs --deg 0 --rpm 300 --wait
uv run alientek-pd42s1 -g 4 -o 27308 move-abs --deg 90 --rpm 300 --accel 50 --wait --timeout 15
uv run alientek-pd42s1 -g 4 -o 27308 move-abs --rev -0.5 --rpm 200 --wait
uv run alientek-pd42s1 -o 27308 move-abs --counts 51200 --rpm 300 --wait
```

#### `move-rel (--deg DEG | --rev REV | --counts COUNTS) [--rpm 300] [--accel 50] [--wait] [--timeout 30.0]`
Move by a signed relative displacement (`0xF3`). `--deg` and `--rev` are scaled by `-g/--gear-ratio`; negative values rotate CCW.
```bash
uv run alientek-pd42s1 -g 4 move-rel --deg 90 --rpm 120 --accel 50 --wait
uv run alientek-pd42s1 -g 4 move-rel --deg -90 --rpm 120 --wait
uv run alientek-pd42s1 -g 4 move-rel --rev 1.0 --rpm 300 --wait
uv run alientek-pd42s1 move-rel --counts -12800 --rpm 300 --wait
```

#### `speed RPM [--accel 50]`
Spin continuously at a signed target motor speed (`-6000..6000 RPM`, `0xF1`). `--accel` is `0..200` (`0` = direct start).
```bash
uv run alientek-pd42s1 speed 180 --accel 50
uv run alientek-pd42s1 speed -180 --accel 50
```

#### `torque CURRENT_MA`
Drive in FOC torque (`Iq` current) mode (`-3000..3000 mA`, `0xF0`). Negative values apply reverse torque.
```bash
uv run alientek-pd42s1 torque 400
uv run alientek-pd42s1 torque -400
```

---

### Mode, Homing & System Commands

#### `mode {position,speed,torque,pulse,pwm-position,pwm-torque,pwm-speed}`
Switch the driver's operating mode (`0x62`).
```bash
uv run alientek-pd42s1 mode position
uv run alientek-pd42s1 mode pulse
```

#### `home [single | nearest | multi]`
Trigger a homing sequence (`0x92`). Defaults to `nearest` if omitted.
```bash
uv run alientek-pd42s1 home
uv run alientek-pd42s1 home single
uv run alientek-pd42s1 home multi
```

#### `home-abort`
Force-abort an in-progress homing sequence (`0x93`).
```bash
uv run alientek-pd42s1 home-abort
```

#### `save`
Persist current RAM configuration parameters to onboard Flash/EEPROM (`0x04`).
```bash
uv run alientek-pd42s1 save
```

#### `restart`
Soft-reboot the driver MCU without erasing saved parameters (`0x02`).
```bash
uv run alientek-pd42s1 restart
```

#### `calibrate`
Run magnetic encoder auto-calibration (`0x01`). **Motor shaft must be completely unloaded before running.**
```bash
uv run alientek-pd42s1 calibrate
```
