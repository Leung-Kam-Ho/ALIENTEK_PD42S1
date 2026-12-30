# Python API & CLI Reference

Complete usage reference for the `alientek_pd42s1` Python package and `alientek-pd42s1` CLI.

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
| `motor.counts_per_rev` | `float` | Encoder counts per output revolution (`51200 * gear_ratio`). |

### Unit Conventions with `gear_ratio`

| Unit / Method Group | Scaled by `gear_ratio`? | Example (`gear_ratio=4.0`) |
| :--- | :--- | :--- |
| `*_degrees` (`get_position_degrees`, `move_absolute_degrees`, `move_relative_degrees`) | **Yes** | `90°` output = `51200` counts (1 motor rev) |
| `*_revolutions` (`get_position_revolutions`, `move_absolute_revolutions`, `move_relative_revolutions`) | **Yes** | `1.0` rev output = `204800` counts (4 motor revs) |
| Raw counts (`get_position`, `move_absolute`, `move_relative`, `SystemStatus.position`) | No (native encoder counts) | `51200` counts = 1 motor rev |
| `speed_rpm` / `get_speed()` | No (native motor RPM) | `300 RPM` motor = `75 RPM` output |

---

## 2. Motion Control Methods

```python
# Enable / disable power stage
motor.enable()                  # 0xFA (0x00) - engage closed-loop holding torque
motor.disable()                 # 0xFA (0x01) - release shaft (freewheel)
motor.set_enabled(True)

# Position control (absolute & relative)
motor.move_absolute_degrees(90.0, speed_rpm=300, acceleration=50, wait=True, timeout=30.0)
motor.move_relative_degrees(-45.0, speed_rpm=300, acceleration=50, wait=True)
motor.move_absolute_revolutions(1.0, speed_rpm=300, acceleration=50, wait=True)
motor.move_relative_revolutions(-0.25, speed_rpm=300, acceleration=50, wait=True)

# Raw encoder counts (51200 counts/motor rev)
motor.move_absolute(51200, speed_rpm=300, acceleration=50, wait=True)
motor.move_relative(-12800, speed_rpm=300, acceleration=50, wait=True)

# Wait for an async move (wait=False) to complete; raises on stall or timeout
motor.wait_until_in_position(timeout=30.0, poll_interval=0.05)

# Continuous speed mode (signed RPM in [-6000, 6000], acceleration 0..200)
motor.set_speed(120.0, acceleration=50)
motor.set_speed(-120.0, acceleration=50)
motor.stop(acceleration=100)    # Smoothly ramps to 0 RPM

# Torque (Iq current) mode (signed mA in [-3000, 3000])
motor.set_torque(500)
motor.set_torque(-500)

# Zeroing, faults & emergency stop
motor.zero_position()           # 0xF8 - zero position, error, and pulse counter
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
| `get_position()` | `int` | Real-time position (raw encoder counts) |
| `get_position_degrees()` | `float` | Output-shaft angle (`deg`, scaled by `gear_ratio`) |
| `get_position_revolutions()` | `float` | Output-shaft revolutions (scaled by `gear_ratio`) |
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

## 4. Configuration, Homing & System Methods

### Configuration (call `save_parameters()` to persist to Flash)

- `set_work_mode(mode: WorkMode)` — `POSITION`, `SPEED`, `TORQUE`, `PULSE`, `PWM_POSITION`, `PWM_TORQUE`, `PWM_SPEED`
- `set_position_pid(p, i, d)` / `set_speed_pid(p, i, d)`
- `set_max_torque(current_ma)` (`0..3000`)
- `set_microstep(microstep)` (`1..256`)
- `set_target_current(current_ma)` (`-3000..3000`)
- `set_stall_protection(enabled: bool)` / `set_stall_current(current_ma)` (`0..3000`)
- `set_address(new_address)` (`1..255`) / `set_group_address(group_address)`
- `set_uart_baudrate(bps)` / `set_can_baudrate(kbps)` (`125|250|500|1000`) / `set_can_id(can_id)`
- `set_protocol(ProtocolType.CUSTOM | ProtocolType.MODBUS_RTU)`
- `set_dir_polarity(low_is_cw)` / `set_en_polarity(high_is_enable)` / `set_io_start_level(high_level)`
- `set_echo(enabled)` / `set_key_lock(locked)` / `set_auto_screen_off(enabled)`

### Homing

- `set_home_zero(position=0)`
- `set_homing_params(limit_mode: HomingLimitMode, direction: Direction, speed: int, limit_current_ma: int)`
- `start_homing(mode: HomingMode = HomingMode.NEAREST)`
- `abort_homing()`
- `get_homing_config() -> HomingConfig`
- `set_homing_timeout(timeout_ms: int)`
- `get_homing_state() -> HomingState`

### System

- `save_parameters()` — Save RAM config to Flash (`0x04`)
- `restart()` — Soft reboot (`0x02`)
- `factory_reset()` — Restore factory defaults (`0x03`)
- `calibrate_encoder(timeout=30.0) -> CalibrationState` — Auto-calibrate encoder (**unloaded shaft only!**)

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

degrees_to_counts(90.0, gear_ratio=4.0)      # -> 51200
counts_to_degrees(51200, gear_ratio=4.0)     # -> 90.0
revolutions_to_counts(1.0, gear_ratio=4.0)   # -> 204800
counts_to_revolutions(204800, gear_ratio=4.0)# -> 1.0
```

---

## 7. CLI Reference (`alientek-pd42s1`)

### Global Options (place before the subcommand)

| Flag | Default | Description |
| :--- | :--- | :--- |
| `-p`, `--port PATH` | auto-detect | Serial port path (e.g. `/dev/cu.usbmodemN32G43x1`) |
| `-a`, `--address N` | `1` | Slave address (`1..255`) |
| `-b`, `--baudrate N` | `115200` | UART baudrate |
| `-g`, `--gear-ratio R` | `1.0` | Gearbox reduction ratio (e.g. `4` for 1:4) |

### Subcommands

| Command | Description |
| :--- | :--- |
| `ports` | List detected PD42S1 USB Type-C ports |
| `info` | Print firmware/hardware version, telemetry, config, PIDs, and homing config |
| `status [-w SEC]` | Print one-line live telemetry (add `-w 0.2` to poll continuously) |
| `enable` / `disable` | Enable holding torque or release shaft |
| `move-abs (--deg D \| --rev R \| --counts C) [--rpm 300] [--accel 50] [--wait]` | Move to absolute position |
| `move-rel (--deg D \| --rev R \| --counts C) [--rpm 300] [--accel 50] [--wait]` | Move by relative offset |
| `speed RPM [--accel 50]` | Run continuously at signed motor RPM |
| `torque MA` | Drive in torque mode at signed current (`-3000..3000 mA`) |
| `stop [--accel 100]` | Smoothly decelerate to 0 RPM |
| `estop` | Immediate hard brake stop (`0xFC`) |
| `zero` | Zero position, error, and pulse count (`0xF8`) |
| `clear` | Clear fault/brake/stall/disabled status (`0xFB`) |
| `unlock-stall` | Clear stall protection flag (`0xF9`) |
| `mode {position,speed,torque,pulse,pwm-position,pwm-torque,pwm-speed}` | Switch driver work mode (`0x62`) |
| `home [single\|nearest\|multi]` / `home-abort` | Start or abort homing |
| `save` / `restart` / `calibrate` | Persist parameters, soft-reboot, or calibrate encoder (unloaded) |
