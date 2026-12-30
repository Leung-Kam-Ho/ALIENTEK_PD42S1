"""ALIENTEK (正点原子) PD42S1 FOC closed-loop stepper driver serial protocol.

Implements the custom binary frame protocol documented in the official
PD42S1 User Manual (frame head 0xC5, tail 0x5C, 8-bit additive checksum,
big-endian numeric payloads).
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum

# Frame constants
FRAME_HEAD = 0xC5
FRAME_TAIL = 0x5C
MIN_FRAME_LENGTH = 6  # head + addr + cmd + result/data + checksum + tail

# Default serial / device parameters
DEFAULT_BAUDRATE = 115200
DEFAULT_ADDRESS = 0x01
COUNTS_PER_REV = 51200  # 1 revolution = 51200 encoder counts

# Nationstech N32G43x USB CDC Virtual COM Port identifiers used by PD42S1 Type-C
USB_VID = 0x19F5  # 6645 ("NATIONS")
USB_PID = 0x5740  # 22336 ("N32G43x Port")


class PD42S1Error(Exception):
    """Base exception for all PD42S1 errors."""


class ProtocolError(PD42S1Error):
    """Raised when a received frame is malformed or unexpected."""


class ChecksumError(ProtocolError):
    """Raised when a received frame fails 8-bit additive checksum verification."""


class ResponseTimeoutError(PD42S1Error, TimeoutError):
    """Raised when the driver does not reply before the timeout expires."""


class CommandError(PD42S1Error):
    """Raised when the driver returns a non-OK result code."""

    def __init__(self, command: int, result_code: int) -> None:
        self.command = command
        self.result_code = result_code
        try:
            name = ResultCode(result_code).name
        except ValueError:
            name = f"UNKNOWN(0x{result_code:02X})"
        super().__init__(
            f"Command 0x{command:02X} failed with result 0x{result_code:02X} ({name})"
        )


class Command(IntEnum):
    """PD42S1 custom protocol function codes."""

    # System commands (0x01 - 0x04)
    CALIBRATE_ENCODER = 0x01
    RESTART = 0x02
    FACTORY_RESET = 0x03
    SAVE_PARAMETERS = 0x04

    # Read-only parameter & telemetry commands (0x20 - 0x32)
    READ_VERSION = 0x20
    READ_FLUX = 0x21
    READ_ELECTRICAL_PARAMS = 0x22
    READ_PHASE_CURRENT = 0x23
    READ_BUS_VOLTAGE = 0x24
    READ_CURRENT_PID = 0x25
    READ_SPEED_PID = 0x26
    READ_POSITION_PID = 0x27
    READ_PULSE_COUNT = 0x28
    READ_SPEED = 0x29
    READ_POSITION = 0x2A
    READ_POSITION_ERROR = 0x2B
    READ_MOTOR_STATE = 0x2C
    READ_STALL_FLAG = 0x2D
    READ_STALL_CURRENT = 0x2E
    READ_ENABLE_STATUS = 0x2F
    READ_IN_POSITION_FLAG = 0x30
    READ_SYSTEM_STATUS = 0x31
    READ_ALL_CONFIG = 0x32

    # Configuration write commands (0x60 - 0x73)
    SET_ADDRESS = 0x60
    SET_GROUP_ADDRESS = 0x61
    SET_WORK_MODE = 0x62
    SET_POSITION_PID = 0x63
    SET_MAX_TORQUE = 0x64
    SET_MICROSTEP = 0x65
    SET_TARGET_CURRENT = 0x66
    SET_UART_BAUDRATE = 0x67
    SET_CAN_BAUDRATE = 0x68
    SET_PROTOCOL = 0x69
    SET_STALL_PROTECTION = 0x6A
    SET_STALL_CURRENT = 0x6B
    SET_CAN_ID = 0x6C
    SET_DIR_POLARITY = 0x6D
    SET_EN_POLARITY = 0x6E
    SET_ECHO = 0x6F
    SET_KEY_LOCK = 0x70
    SET_AUTO_SCREEN_OFF = 0x71
    SET_IO_START_LEVEL = 0x72
    SET_SPEED_PID = 0x73

    # Homing & limit commands (0x90 - 0x96)
    SET_HOME_ZERO = 0x90
    SET_HOMING_PARAMS = 0x91
    START_HOMING = 0x92
    ABORT_HOMING = 0x93
    READ_HOMING_CONFIG = 0x94
    SET_HOMING_TIMEOUT = 0x95
    READ_HOMING_STATE = 0x96

    # Motion & control commands (0xF0 - 0xFC)
    TORQUE_CONTROL = 0xF0
    SPEED_CONTROL = 0xF1
    ABS_POSITION_CONTROL = 0xF2
    REL_POSITION_CONTROL = 0xF3
    PULSE_MODE_CONTROL = 0xF4
    PWM_POSITION_CONTROL = 0xF5
    PWM_TORQUE_CONTROL = 0xF6
    PWM_SPEED_CONTROL = 0xF7
    ZERO_POSITION = 0xF8
    UNLOCK_STALL = 0xF9
    ENABLE_CONTROL = 0xFA
    CLEAR_STATUS = 0xFB
    EMERGENCY_STOP = 0xFC


class ResultCode(IntEnum):
    """Operation result codes returned in response Byte 1."""

    OK = 0x01
    FRAME_TOO_SHORT = 0xE1
    HEADER_ERROR = 0xE2
    TAIL_ERROR = 0xE3
    CHECKSUM_ERROR = 0xE4
    UNSUPPORTED_COMMAND = 0xE5
    ILLEGAL_DATA = 0xE6


class WorkMode(IntEnum):
    """Driver operating modes (Command 0x62)."""

    POSITION = 0
    SPEED = 1
    TORQUE = 2
    PULSE = 3
    PWM_POSITION = 4
    PWM_TORQUE = 5
    PWM_SPEED = 6


class MotorState(IntEnum):
    """Motor run state returned by Command 0x2C."""

    STOPPED = 0
    COMPLETED = 1
    RUNNING = 2
    OVERLOAD = 3
    STALLED = 4
    UNDERVOLTAGE = 5
    DISABLED = 8


class Direction(IntEnum):
    """Rotation direction flag."""

    CW = 0  # Forward / positive
    CCW = 1  # Reverse / negative


class ProtocolType(IntEnum):
    """Serial communication protocol selector (Command 0x69)."""

    CUSTOM = 0
    MODBUS_RTU = 1


class HomingMode(IntEnum):
    """Homing trigger modes (Command 0x92)."""

    SINGLE_TURN = 0
    NEAREST = 1
    MULTI_TURN = 2


class HomingLimitMode(IntEnum):
    """Homing limit modes (Command 0x91)."""

    LEFT_SENSORLESS = 0
    RIGHT_SENSORLESS = 1
    LEFT_LIMIT_SWITCH = 2
    RIGHT_LIMIT_SWITCH = 3


class HomingState(IntEnum):
    """Homing progress state (Command 0x96)."""

    IDLE = 0
    RUNNING = 1
    COMPLETED = 2
    FAILED = 3


class CalibrationState(IntEnum):
    """Encoder calibration state (Command 0x01)."""

    IDLE = 0
    CALIBRATING = 1
    FAILED = 2
    SUCCEEDED = 3


# Known response frame lengths (including head, addr, cmd, result, payload, chk, tail)
# when result == ResultCode.OK (0x01). Error responses are always 6 bytes.
EXPECTED_OK_FRAME_LENGTHS: dict[int, int] = {
    Command.CALIBRATE_ENCODER: 7,
    Command.RESTART: 6,
    Command.FACTORY_RESET: 6,
    Command.SAVE_PARAMETERS: 6,
    Command.READ_VERSION: 8,
    Command.READ_FLUX: 10,
    Command.READ_ELECTRICAL_PARAMS: 14,
    Command.READ_PHASE_CURRENT: 8,
    Command.READ_BUS_VOLTAGE: 10,
    Command.READ_CURRENT_PID: 22,
    Command.READ_SPEED_PID: 18,
    Command.READ_POSITION_PID: 18,
    Command.READ_PULSE_COUNT: 10,
    Command.READ_SPEED: 8,
    Command.READ_POSITION: 10,
    Command.READ_POSITION_ERROR: 10,
    Command.READ_MOTOR_STATE: 7,
    Command.READ_STALL_FLAG: 7,
    Command.READ_STALL_CURRENT: 8,
    Command.READ_ENABLE_STATUS: 7,
    Command.READ_IN_POSITION_FLAG: 7,
    Command.READ_SYSTEM_STATUS: 46,
    # Command.READ_ALL_CONFIG (0x32) varies by firmware version (37B on early FW, 50B on V1.7)
    Command.READ_HOMING_CONFIG: 23,
    Command.READ_HOMING_STATE: 7,
    Command.TORQUE_CONTROL: 6,
    Command.SPEED_CONTROL: 6,
    Command.ABS_POSITION_CONTROL: 6,
    Command.REL_POSITION_CONTROL: 6,
    Command.PULSE_MODE_CONTROL: 6,
    Command.PWM_POSITION_CONTROL: 6,
    Command.PWM_TORQUE_CONTROL: 6,
    Command.PWM_SPEED_CONTROL: 6,
    Command.ZERO_POSITION: 6,
    Command.UNLOCK_STALL: 6,
    Command.ENABLE_CONTROL: 6,
    Command.CLEAR_STATUS: 6,
    Command.EMERGENCY_STOP: 6,
}


@dataclass(frozen=True, slots=True)
class VersionInfo:
    """Firmware and hardware version numbers (Command 0x20)."""

    firmware_raw: int
    hardware_raw: int

    @property
    def firmware(self) -> str:
        return f"V{self.firmware_raw / 10:.1f}"

    @property
    def hardware(self) -> str:
        return f"V{self.hardware_raw / 10:.1f}"


@dataclass(frozen=True, slots=True)
class ElectricalParams:
    """Motor phase resistance (Ohm) and phase inductance (mH) (Command 0x22)."""

    resistance_ohm: float
    inductance_mh: float


@dataclass(frozen=True, slots=True)
class CurrentPID:
    """FOC current-loop Q/D-axis PI parameters (Command 0x25)."""

    q_p: float
    q_i: float
    d_p: float
    d_i: float


@dataclass(frozen=True, slots=True)
class LoopPID:
    """Integer PID parameters for speed or position loop (Commands 0x26 / 0x27)."""

    p: int
    i: int
    d: int


@dataclass(frozen=True, slots=True)
class SystemStatus:
    """Full read-only telemetry snapshot (Command 0x31)."""

    bus_voltage_v: float
    phase_current_ma: int
    flux_mwb: float
    resistance_ohm: float
    inductance_mh: float
    speed_rpm: int
    target_position: int
    position: int
    position_error: int
    pulse_count: int
    enabled: bool
    in_position: bool
    stalled: bool
    group_address_mode: bool

    @property
    def position_degrees(self) -> float:
        return counts_to_degrees(self.position)

    @property
    def target_position_degrees(self) -> float:
        return counts_to_degrees(self.target_position)

    def output_position_degrees(
        self,
        gear_ratio: float = 1.0,
        zero_offset: int = 0,
    ) -> float:
        return counts_to_degrees(self.position - zero_offset, gear_ratio=gear_ratio)

    def output_target_position_degrees(
        self,
        gear_ratio: float = 1.0,
        zero_offset: int = 0,
    ) -> float:
        return counts_to_degrees(self.target_position - zero_offset, gear_ratio=gear_ratio)


@dataclass(frozen=True, slots=True)
class DriverConfig:
    """Full driver configuration snapshot (Command 0x32)."""

    work_mode: WorkMode
    echo_enabled: bool
    uart_baudrate: int
    can_baudrate_kbps: int
    dir_low_is_cw: bool
    en_high_is_enable: bool
    microstep: int
    max_torque_ma: int
    position_pid: LoopPID
    stall_current_ma: int
    stall_protection_enabled: bool
    key_locked: bool
    speed_pid: LoopPID | None = None
    auto_screen_off: bool | None = None
    io_start_high: bool | None = None


@dataclass(frozen=True, slots=True)
class HomingConfig:
    """Homing configuration and limit state (Command 0x94)."""

    power_on_auto_home: bool
    state: HomingState
    limit_current_ma: int
    left_limit_zero: int
    timeout_ms: int
    right_limit_zero: int
    limit_switch_status: int


@dataclass(frozen=True, slots=True)
class ParsedFrame:
    """Decoded response frame from the PD42S1."""

    address: int
    command: int
    result: int
    data: bytes


def compute_checksum(data: bytes) -> int:
    """Return the 8-bit additive checksum (sum of bytes mod 256)."""
    return sum(data) & 0xFF


def build_frame(address: int, command: int, payload: bytes = b"") -> bytes:
    """Encode a PD42S1 command frame: [0xC5][addr][cmd][payload][chk][0x5C]."""
    if not (0 <= address <= 0xFF):
        raise ValueError(f"Address must be in 0..255, got {address}")
    if not (0 <= command <= 0xFF):
        raise ValueError(f"Command must be in 0..255, got {command}")
    body = bytes([FRAME_HEAD, address, command]) + payload
    checksum = compute_checksum(body)
    return body + bytes([checksum, FRAME_TAIL])


def parse_frame(raw: bytes) -> ParsedFrame:
    """Validate and decode a raw PD42S1 response frame."""
    if len(raw) < MIN_FRAME_LENGTH:
        raise ProtocolError(
            f"Frame too short ({len(raw)} bytes, minimum {MIN_FRAME_LENGTH}): {raw.hex(' ')}"
        )
    if raw[0] != FRAME_HEAD:
        raise ProtocolError(
            f"Invalid frame head 0x{raw[0]:02X} (expected 0x{FRAME_HEAD:02X}): {raw.hex(' ')}"
        )
    if raw[-1] != FRAME_TAIL:
        raise ProtocolError(
            f"Invalid frame tail 0x{raw[-1]:02X} (expected 0x{FRAME_TAIL:02X}): {raw.hex(' ')}"
        )
    expected_chk = compute_checksum(raw[:-2])
    actual_chk = raw[-2]
    if actual_chk != expected_chk:
        raise ChecksumError(
            f"Checksum mismatch: got 0x{actual_chk:02X}, expected 0x{expected_chk:02X} "
            f"for frame {raw.hex(' ')}"
        )
    return ParsedFrame(
        address=raw[1],
        command=raw[2],
        result=raw[3],
        data=raw[4:-2],
    )


def _validate_gear_ratio(gear_ratio: float) -> float:
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be > 0, got {gear_ratio}")
    return float(gear_ratio)


def degrees_to_counts(degrees: float, gear_ratio: float = 1.0) -> int:
    """Convert output-shaft angle in degrees to encoder counts (51200 * gear_ratio counts/rev)."""
    ratio = _validate_gear_ratio(gear_ratio)
    return round(degrees * COUNTS_PER_REV * ratio / 360.0)


def counts_to_degrees(counts: int, gear_ratio: float = 1.0) -> float:
    """Convert encoder counts to output-shaft angle in degrees."""
    ratio = _validate_gear_ratio(gear_ratio)
    return counts * 360.0 / (COUNTS_PER_REV * ratio)


def revolutions_to_counts(revolutions: float, gear_ratio: float = 1.0) -> int:
    """Convert output-shaft revolutions to encoder counts (51200 * gear_ratio counts/rev)."""
    ratio = _validate_gear_ratio(gear_ratio)
    return round(revolutions * COUNTS_PER_REV * ratio)


def counts_to_revolutions(counts: int, gear_ratio: float = 1.0) -> float:
    """Convert encoder counts to output-shaft revolutions."""
    ratio = _validate_gear_ratio(gear_ratio)
    return counts / (COUNTS_PER_REV * ratio)


# --- Payload decoders ---


def decode_version(data: bytes) -> VersionInfo:
    if len(data) != 2:
        raise ProtocolError(f"Expected 2 version bytes, got {len(data)}")
    return VersionInfo(firmware_raw=data[0], hardware_raw=data[1])


def decode_electrical_params(data: bytes) -> ElectricalParams:
    if len(data) != 8:
        raise ProtocolError(f"Expected 8 electrical param bytes, got {len(data)}")
    r, l_mh = struct.unpack(">ff", data)
    return ElectricalParams(resistance_ohm=r, inductance_mh=l_mh)


def decode_current_pid(data: bytes) -> CurrentPID:
    if len(data) != 16:
        raise ProtocolError(f"Expected 16 current PID bytes, got {len(data)}")
    qp, qi, dp, di = struct.unpack(">ffff", data)
    return CurrentPID(q_p=qp, q_i=qi, d_p=dp, d_i=di)


def decode_loop_pid(data: bytes) -> LoopPID:
    if len(data) != 12:
        raise ProtocolError(f"Expected 12 loop PID bytes, got {len(data)}")
    p, i, d = struct.unpack(">III", data)
    return LoopPID(p=p, i=i, d=d)


def decode_system_status(data: bytes) -> SystemStatus:
    """Decode Command 0x31 payload (40 bytes after Byte1 result)."""
    if len(data) != 40:
        raise ProtocolError(f"Expected 40 system status bytes, got {len(data)}")
    (
        bus_v,
        current_ma,
        flux,
        res_ohm,
        ind_mh,
        speed_rpm,
        target_pos,
        pos,
        pos_err,
        pulses,
        en_flag,
        in_pos_flag,
        stall_flag,
        addr_mode,
    ) = struct.unpack(">fhfffhiiiIBBBB", data)
    return SystemStatus(
        bus_voltage_v=bus_v,
        phase_current_ma=current_ma,
        flux_mwb=flux,
        resistance_ohm=res_ohm,
        inductance_mh=ind_mh,
        speed_rpm=speed_rpm,
        target_position=target_pos,
        position=pos,
        position_error=pos_err,
        pulse_count=pulses,
        enabled=(en_flag == 0),
        in_position=(in_pos_flag != 0),
        stalled=(stall_flag != 0),
        group_address_mode=(addr_mode != 0),
    )


def decode_driver_config(data: bytes) -> DriverConfig:
    """Decode Command 0x32 payload (30B on early firmware, 44B on V1.7+)."""
    if len(data) < 30:
        raise ProtocolError(f"Expected at least 30 config bytes, got {len(data)}")
    (
        mode_raw,
        echo_flag,
        uart_baud,
        can_baud,
        dir_flag,
        en_flag,
        microstep,
        max_torque,
        pos_p,
        pos_i,
        pos_d,
        stall_curr,
        stall_prot,
        key_lock,
    ) = struct.unpack(">BBIHBBHHIIIhBB", data[:30])

    speed_pid: LoopPID | None = None
    auto_screen_off: bool | None = None
    io_start_high: bool | None = None

    if len(data) >= 42:
        sp, si, sd = struct.unpack(">III", data[30:42])
        speed_pid = LoopPID(p=sp, i=si, d=sd)
    if len(data) >= 43:
        auto_screen_off = data[42] != 0
    if len(data) >= 44:
        io_start_high = data[43] != 0

    return DriverConfig(
        work_mode=WorkMode(mode_raw),
        echo_enabled=(echo_flag == 0),
        uart_baudrate=uart_baud,
        can_baudrate_kbps=can_baud,
        dir_low_is_cw=(dir_flag != 0),
        en_high_is_enable=(en_flag != 0),
        microstep=microstep,
        max_torque_ma=max_torque,
        position_pid=LoopPID(p=pos_p, i=pos_i, d=pos_d),
        stall_current_ma=stall_curr,
        stall_protection_enabled=(stall_prot != 0),
        key_locked=(key_lock != 0),
        speed_pid=speed_pid,
        auto_screen_off=auto_screen_off,
        io_start_high=io_start_high,
    )


def decode_homing_config(data: bytes) -> HomingConfig:
    """Decode Command 0x94 payload (17 bytes after Byte1 result)."""
    if len(data) != 17:
        raise ProtocolError(f"Expected 17 homing config bytes, got {len(data)}")
    auto_home, state_raw, limit_curr, left_zero, timeout_ms, right_zero, sw_status = (
        struct.unpack(">BBhiIiB", data)
    )
    return HomingConfig(
        power_on_auto_home=(auto_home != 0),
        state=HomingState(state_raw),
        limit_current_ma=limit_curr,
        left_limit_zero=left_zero,
        timeout_ms=timeout_ms,
        right_limit_zero=right_zero,
        limit_switch_status=sw_status,
    )
