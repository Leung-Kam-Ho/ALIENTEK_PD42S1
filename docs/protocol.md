# ALIENTEK PD42S1 Serial Protocol Reference

Reference for the custom binary serial protocol used by the **ALIENTEK (正点原子) PD42S1** FOC closed-loop stepper motor driver over **USB Type-C** (virtual COM port, firmware V1.5+) or **TTL / RS485 UART**.

Verified against the official ALIENTEK PD42S1 User Manual and live hardware (**FW V1.7 / HW V1.0**).

---

## 1. Physical Layer & Serial Settings

| Parameter | Value |
| :--- | :--- |
| USB Type-C Controller | Nationstech `N32G43x` (USB CDC Virtual COM Port) |
| USB VID / PID | `0x19F5` (6645) / `0x5740` (22336) |
| Default Baudrate | `115200 bps` (configurable `0..3000000`) |
| Framing | `8N1` (8 data bits, no parity, 1 stop bit) |
| Default Slave Address | `0x01` (range `1..255`) |
| Encoder Resolution | `51200` counts / motor revolution (`360°`) |
| Byte Order | **Big-endian** (MSB first) for all multi-byte integers and IEEE-754 `float`s |
| Power Supply | `12–32 V DC` external motor supply (recommended $\ge 3\text{ A}$) |

> **Protocol Selection:** Ensure **Modbus-RTU** is disabled on the driver (`MODBUS -> Disable` on the OLED menu, or Command `0x69` with `0x00`) to use this custom binary protocol.

---

## 2. Frame Format

Every request (host → driver) and response (driver → host) uses the same envelope:

```text
+------+------+------+------------------+----------+------+
| 0xC5 | Addr | Cmd  | Data (0..N bytes)| Checksum | 0x5C |
+------+------+------+------------------+----------+------+
```

| Field | Length | Description |
| :--- | :--- | :--- |
| **Head** | 1 byte | Fixed `0xC5` |
| **Addr** | 1 byte | Slave address (`0x01`..`0xFF`) |
| **Cmd** | 1 byte | Function code |
| **Data** | $N$ bytes | Command payload (host → driver) or `[ResultByte, Payload...]` (driver → host) |
| **Checksum** | 1 byte | 8-bit additive checksum: `sum(Head..Data) & 0xFF` |
| **Tail** | 1 byte | Fixed `0x5C` |

### Response Result Codes (`Byte 1` of Response Data)

| Code | Name | Meaning |
| :--- | :--- | :--- |
| `0x01` | `OK` | Command accepted and executed |
| `0xE1` | `FRAME_TOO_SHORT` | Frame shorter than minimum length |
| `0xE2` | `HEADER_ERROR` | Frame head is not `0xC5` |
| `0xE3` | `TAIL_ERROR` | Frame tail is not `0x5C` |
| `0xE4` | `CHECKSUM_ERROR` | Checksum mismatch |
| `0xE5` | `UNSUPPORTED_COMMAND` | Unknown or unsupported function code |
| `0xE6` | `ILLEGAL_DATA` | Invalid parameter value or state |

Error replies are always 6 bytes: `C5 <addr> <cmd> <err> <chk> 5C`.

---

## 3. System Commands (`0x01`–`0x04`)

| Cmd | Name | TX Payload | RX Payload (after `Result`) | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `0x01` | Calibrate Encoder | *(none)* | `uint8 cal_state` (`0`=Idle, `1`=Calibrating, `2`=Failed, `3`=Succeeded) | **Motor must be unloaded!** |
| `0x02` | Soft Restart | *(none)* | *(none)* | Reboots MCU; keeps saved Flash parameters |
| `0x03` | Factory Reset | *(none)* | *(none)* | Restores factory defaults |
| `0x04` | Save Parameters | *(none)* | *(none)* | Persists current RAM config to Flash/EEPROM |

---

## 4. Telemetry & Read Commands (`0x20`–`0x32`)

All read commands send an empty TX payload: `C5 <addr> <cmd> <chk> 5C`.

| Cmd | Name | RX Payload (after `Result`) | Units / Encoding |
| :--- | :--- | :--- | :--- |
| `0x20` | Read Version | `uint8 fw`, `uint8 hw` | Divide by `10` (e.g. `0x11 = 17` → `V1.7`, `0x0A = 10` → `V1.0`) |
| `0x21` | Read Flux | `float32` (4 B) | `mWb` |
| `0x22` | Read Phase R & L | `float32 R`, `float32 L` (8 B) | `Ohm`, `mH` |
| `0x23` | Read Phase Current | `int16` (2 B) | `mA` |
| `0x24` | Read Bus Voltage | `float32` (4 B) | `V` |
| `0x25` | Read Current Loop PID | `float32 q_p, q_i, d_p, d_i` (16 B) | FOC Q/D-axis PI gains |
| `0x26` | Read Speed Loop PID | `uint32 P, I, D` (12 B) | Integer gains |
| `0x27` | Read Position Loop PID | `uint32 P, I, D` (12 B) | Integer gains |
| `0x28` | Read Pulse Count | `uint32` (4 B) | Cumulative input pulses |
| `0x29` | Read Speed | `int16` (2 B) | `RPM` (signed) |
| `0x2A` | Read Position | `int32` (4 B) | Encoder counts (`51200` / rev) |
| `0x2B` | Read Position Error | `int32` (4 B) | Encoder counts |
| `0x2C` | Read Motor State | `uint8` (1 B) | `0`=Stopped, `1`=Completed, `2`=Running, `3`=Overload, `4`=Stalled, `5`=Undervoltage, `8`=Disabled |
| `0x2D` | Read Stall Flag | `uint8` (1 B) | `0`=OK, `1`=Stalled |
| `0x2E` | Read Stall Current | `int16` (2 B) | `mA` |
| `0x2F` | Read Enable Status | `uint8` (1 B) | `0`=Enabled, `1`=Disabled |
| `0x30` | Read In-Position Flag | `uint8` (1 B) | `0`=Moving/Not in position, `1`=In position |
| `0x31` | Read System Status | 40 B (see below) | Single-frame telemetry snapshot (46 B total frame) |
| `0x32` | Read All Config | 30 B / 44 B (see below) | Single-frame config dump (50 B total on FW V1.7) |

### `0x31` System Status Layout (40 bytes after `Result`, struct `>fhfffhiiiIBBBB`)

| Offset | Length | Type | Field |
| :--- | :--- | :--- | :--- |
| `0..3` | 4 | `float32` | Bus voltage (`V`) |
| `4..5` | 2 | `int16` | Phase current (`mA`) |
| `6..9` | 4 | `float32` | Magnetic flux (`mWb`) |
| `10..13` | 4 | `float32` | Phase resistance (`Ohm`) |
| `14..17` | 4 | `float32` | Phase inductance (`mH`) |
| `18..19` | 2 | `int16` | Real-time speed (`RPM`) |
| `20..23` | 4 | `int32` | Target position (counts) |
| `24..27` | 4 | `int32` | Real-time position (counts) |
| `28..31` | 4 | `int32` | Position error (counts) |
| `32..35` | 4 | `uint32` | Cumulative pulse count |
| `36` | 1 | `uint8` | Enable status (`0`=Enabled, `1`=Disabled) |
| `37` | 1 | `uint8` | In-position flag (`0`=No, `1`=Yes) |
| `38` | 1 | `uint8` | Stall flag (`0`=No, `1`=Yes) |
| `39` | 1 | `uint8` | Address mode (`0`=Slave, `1`=Group) |

### `0x32` All Config Layout (44 bytes on FW V1.7 after `Result`)

| Offset | Length | Type | Field |
| :--- | :--- | :--- | :--- |
| `0` | 1 | `uint8` | Work mode (`0`=Position, `1`=Speed, `2`=Torque, `3`=Pulse, `4`=PWM Pos, `5`=PWM Torque, `6`=PWM Speed) |
| `1` | 1 | `uint8` | Echo flag (`0`=Echo ON, `1`=Echo OFF) |
| `2..5` | 4 | `uint32` | UART baudrate (`bps`) |
| `6..7` | 2 | `uint16` | CAN baudrate (`kbps`) |
| `8` | 1 | `uint8` | DIR pin polarity (`0`=High is CW, `1`=Low is CW) |
| `9` | 1 | `uint8` | EN pin polarity (`0`=Low enable, `1`=High enable) |
| `10..11` | 2 | `uint16` | Microstep (`1..256`) |
| `12..13` | 2 | `uint16` | Max torque current (`mA`, `0..3000`) |
| `14..25` | 12 | `uint32 × 3` | Position PID (`P`, `I`, `D`) |
| `26..27` | 2 | `int16` | Stall current threshold (`mA`) |
| `28` | 1 | `uint8` | Stall protection (`0`=OFF, `1`=ON) |
| `29` | 1 | `uint8` | Hardware key lock (`0`=Unlocked, `1`=Locked) |
| `30..41` | 12 | `uint32 × 3` | Speed PID (`P`, `I`, `D`) *(FW V1.1+)* |
| `42` | 1 | `uint8` | Auto screen off (`0`=OFF, `1`=ON) *(FW V1.x+)* |
| `43` | 1 | `uint8` | IO start/stop level (`0`=Low, `1`=High) *(FW V1.x+)* |

---

## 5. Configuration Commands (`0x60`–`0x73`)

Configuration changes apply immediately in RAM; send `0x04` (`SAVE_PARAMETERS`) to persist across power cycles.

| Cmd | Name | TX Payload | Valid Values / Notes |
| :--- | :--- | :--- | :--- |
| `0x60` | Set Slave Address | `uint8 addr` | `1..255` |
| `0x61` | Set Group Address | `uint8 addr` | `1..255` |
| `0x62` | Set Work Mode | `uint8 mode` | `0`=Position, `1`=Speed, `2`=Torque, `3`=Pulse, `4..6`=PWM modes |
| `0x63` | Set Position PID | `uint32 P, I, D` (12 B) | Position-loop gains |
| `0x64` | Set Max Torque | `uint16 mA` | `0..3000 mA` |
| `0x65` | Set Microstep | `uint16 sub` | `1..256` |
| `0x66` | Set Target Current | `int16 mA` | `-3000..3000 mA` |
| `0x67` | Set UART Baudrate | `uint32 bps` | `0..3000000` (default `115200`) |
| `0x68` | Set CAN Baudrate | `uint16 kbps` | `125`, `250`, `500`, `1000` |
| `0x69` | Set Protocol | `uint8 proto` | `0`=ALIENTEK Custom, `1`=Modbus-RTU |
| `0x6A` | Set Stall Protection | `uint8 en` | `0`=Disable, `1`=Enable |
| `0x6B` | Set Stall Current | `uint16 mA` | `0..3000 mA` |
| `0x6C` | Set CAN Extended ID | `uint32 id` | 29-bit extended CAN ID |
| `0x6D` | Set DIR Polarity | `uint8 pol` | `0`=High CW, `1`=Low CW (pulse mode) |
| `0x6E` | Set EN Polarity | `uint8 pol` | `0`=Low enable, `1`=High enable (pulse mode) |
| `0x6F` | Set Command Echo | `uint8 flag` | `0`=Echo ON, `1`=Echo OFF |
| `0x70` | Set Key Lock | `uint8 lock` | `0`=Unlocked, `1`=Locked |
| `0x71` | Set Auto Screen Off | `uint8 en` | `0`=OFF, `1`=ON |
| `0x72` | Set IO Start Level | `uint8 lvl` | `0`=Low, `1`=High |
| `0x73` | Set Speed PID | `uint32 P, I, D` (12 B) | Speed-loop gains (FW V1.1+) |

---

## 6. Homing & Limit Commands (`0x90`–`0x96`)

| Cmd | Name | TX Payload | RX Payload (after `Result`) |
| :--- | :--- | :--- | :--- |
| `0x90` | Set Home Zero | `int32 zero_pos` (4 B) | *(none)* |
| `0x91` | Set Homing Params | `uint8 limit_mode`, `uint8 dir`, `int32 speed`, `uint16 limit_mA` (8 B) | Echoes params |
| `0x92` | Start Homing | `uint8 mode` (`0`=Single-turn, `1`=Nearest, `2`=Multi-turn) | `uint8 mode` |
| `0x93` | Abort Homing | *(none)* | *(none)* |
| `0x94` | Read Homing Config | *(none)* | 17 B: `>BBhiIiB` (`auto_home`, `state`, `limit_mA`, `left_zero`, `timeout_ms`, `right_zero`, `sw_status`) |
| `0x95` | Set Homing Timeout | `uint32 timeout_ms` (4 B) | Echoes `timeout_ms` |
| `0x96` | Read Homing State | *(none)* | `uint8 state` (`0`=Idle, `1`=Running, `2`=Completed, `3`=Failed) |

`limit_mode` values for `0x91`: `0` = Left sensorless (stall), `1` = Right sensorless, `2` = Left limit switch, `3` = Right limit switch.

---

## 7. Motion & Control Commands (`0xF0`–`0xFC`)

| Cmd | Name | TX Payload | Notes |
| :--- | :--- | :--- | :--- |
| `0xF0` | Torque Mode | `uint8 dir` (`0`=CW, `1`=CCW), `uint16 current_mA` (`0..3000`) | Example CW 1000 mA: `C5 01 F0 00 03 E8 A1 5C` |
| `0xF1` | Speed Mode | `uint8 dir`, `uint8 accel` (`0..200`), `float32 rpm` (`0.1..6000`) | Example CW accel=100 600 RPM: `C5 01 F1 00 64 44 16 00 00 75 5C` |
| `0xF2` | Absolute Position | `uint8 dir`, `uint8 accel` (`0..200`), `uint16 rpm` (`0..6000`), `uint32 pos` | Example CW accel=100 2000 RPM 512000: `C5 01 F2 00 64 07 D0 00 07 D0 00 CA 5C` |
| `0xF3` | Relative Position | `uint8 dir`, `uint8 accel` (`0..200`), `uint16 rpm` (`0..6000`), `uint32 delta` | Same payload structure as `0xF2` |
| `0xF4` | Pulse Mode Control | *(mode trigger)* | Hardware `EN`/`STP`/`DIR` control |
| `0xF8` | Zero Position | *(none)* | Resets position, error, and pulse count to 0 |
| `0xF9` | Unlock Stall | *(none)* | Clears stall protection lock |
| `0xFA` | Enable Control | `uint8 flag` (`0`=Enable, `1`=Disable) | `1` releases holding torque (freewheel) |
| `0xFB` | Clear Status | *(none)* | Clears fault/brake/stall/disabled states |
| `0xFC` | Emergency Stop | *(none)* | Immediate hard brake; **may heat motor if held** — follow with `0xFB` or `0xFA 01` |

### Important Hardware Notes
- **Single-turn encoder**: On power-up, position initializes to the single-turn magnetic encoder angle `[0, 51199]`. Multi-turn counts are tracked while powered on and reset on power cycle unless homed.
- **Acceleration `0`**: Setting `accel = 0` disables soft-ramp acceleration (direct start). Higher values (`1..200`) produce faster acceleration ramps.
- **Absolute position repeat**: Re-sending the exact same absolute target while already at that position is ignored until a new target is sent or position is zeroed.
