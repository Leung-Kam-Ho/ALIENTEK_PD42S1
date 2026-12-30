"""Unit tests for the PD42S1 client and CLI using an in-memory mock transport."""

from __future__ import annotations

import struct

import pytest

from alientek_pd42s1.client import PD42S1
from alientek_pd42s1.protocol import (
    Command,
    CommandError,
    Direction,
    FRAME_HEAD,
    FRAME_TAIL,
    ResponseTimeoutError,
    ResultCode,
    WorkMode,
    compute_checksum,
)


def make_reply(addr: int, cmd: int, result: int = ResultCode.OK, data: bytes = b"") -> bytes:
    body = bytes([FRAME_HEAD, addr, cmd, result]) + data
    return body + bytes([compute_checksum(body), FRAME_TAIL])


class FakeSerial:
    """Deterministic in-memory SerialLike transport for testing."""

    def __init__(self, responses: list[bytes] | None = None) -> None:
        self.port = "/dev/fake"
        self.is_open = True
        self.tx_log: list[bytes] = []
        self._queue: list[bytearray] = [bytearray(r) for r in (responses or [])]
        self._rx = bytearray()

    @property
    def in_waiting(self) -> int:
        return len(self._rx)

    def write(self, data: bytes) -> int:
        self.tx_log.append(bytes(data))
        if self._queue:
            self._rx.extend(self._queue.pop(0))
        return len(data)

    def flush(self) -> None:
        pass

    def reset_input_buffer(self) -> None:
        self._rx.clear()

    def read(self, size: int = 1) -> bytes:
        if not self._rx:
            return b""
        out = bytes(self._rx[:size])
        del self._rx[:size]
        return out

    def close(self) -> None:
        self.is_open = False


def test_frame_with_embedded_5c_byte_in_payload() -> None:
    """Ensure a payload containing 0x5C (FRAME_TAIL) does not truncate fixed-length reads."""
    # Position = 0x00005C00 contains 0x5C inside the 4-byte int32!
    pos_val = 0x00005C00
    reply = make_reply(0x01, Command.READ_POSITION, ResultCode.OK, struct.pack(">i", pos_val))
    ser = FakeSerial([reply])
    motor = PD42S1(serial_conn=ser)
    assert motor.get_position() == pos_val


def test_leading_noise_is_discarded() -> None:
    reply = b"\x00\xff\x12" + make_reply(0x01, Command.READ_VERSION, ResultCode.OK, bytes([17, 10]))
    ser = FakeSerial([reply])
    motor = PD42S1(serial_conn=ser)
    ver = motor.get_version()
    assert ver.firmware == "V1.7"
    assert ver.hardware == "V1.0"


def test_command_error_raises() -> None:
    ser = FakeSerial([make_reply(0x01, Command.READ_VERSION, ResultCode.UNSUPPORTED_COMMAND)])
    motor = PD42S1(serial_conn=ser)
    with pytest.raises(CommandError) as exc_info:
        motor.get_version()
    assert exc_info.value.result_code == ResultCode.UNSUPPORTED_COMMAND


def test_timeout_raises() -> None:
    ser = FakeSerial([])
    motor = PD42S1(serial_conn=ser, timeout=0.05)
    with pytest.raises(ResponseTimeoutError):
        motor.get_version()


def test_motion_commands_and_auto_mode_switch() -> None:
    ser = FakeSerial(
        [
            make_reply(0x01, Command.SET_WORK_MODE),
            make_reply(0x01, Command.SPEED_CONTROL),
            make_reply(0x01, Command.SET_WORK_MODE),
            make_reply(0x01, Command.REL_POSITION_CONTROL),
            make_reply(0x01, Command.SET_WORK_MODE),
            make_reply(0x01, Command.TORQUE_CONTROL),
            make_reply(0x01, Command.ENABLE_CONTROL),
            make_reply(0x01, Command.ENABLE_CONTROL),
        ]
    )
    motor = PD42S1(serial_conn=ser, auto_switch_mode=True)

    # Signed negative speed -> CCW
    motor.set_speed(-600.0, acceleration=100)
    assert ser.tx_log[0][2] == Command.SET_WORK_MODE
    assert ser.tx_log[0][3] == WorkMode.SPEED
    assert ser.tx_log[1] == bytes.fromhex("C5 01 F1 01 64 44 16 00 00 76 5C")

    # Relative move -90 deg -> CCW, 12800 counts
    motor.move_relative_degrees(-90.0, speed_rpm=300, acceleration=50)
    assert ser.tx_log[2][3] == WorkMode.POSITION
    assert ser.tx_log[3][2] == Command.REL_POSITION_CONTROL
    assert ser.tx_log[3][3] == Direction.CCW
    assert struct.unpack(">BBHI", ser.tx_log[3][3:-2]) == (Direction.CCW, 50, 300, 12800)

    # Torque -500 mA -> CCW, 500 mA
    motor.set_torque(-500)
    assert ser.tx_log[4][3] == WorkMode.TORQUE
    assert struct.unpack(">BH", ser.tx_log[5][3:-2]) == (Direction.CCW, 500)

    # Enable (0x00) and Disable (0x01)
    motor.enable()
    assert ser.tx_log[6][3] == 0x00
    motor.disable()
    assert ser.tx_log[7][3] == 0x01


def test_parameter_validation() -> None:
    motor = PD42S1(serial_conn=FakeSerial())
    with pytest.raises(ValueError):
        motor.set_speed(7000)
    with pytest.raises(ValueError):
        motor.set_speed(100, acceleration=201)
    with pytest.raises(ValueError):
        motor.set_torque(3500)
    with pytest.raises(ValueError):
        motor.set_microstep(512)
    with pytest.raises(ValueError):
        motor.set_can_baudrate(333)
    with pytest.raises(ValueError):
        motor.gear_ratio = 0.0
    with pytest.raises(ValueError):
        PD42S1(serial_conn=FakeSerial(), gear_ratio=-1.0)


def test_gear_ratio_scaling() -> None:
    """Verify 1:4 gearbox scales degree/revolution moves and readouts by 4x."""
    ser = FakeSerial(
        [
            make_reply(0x01, Command.SET_WORK_MODE),
            make_reply(0x01, Command.ABS_POSITION_CONTROL),
            make_reply(0x01, Command.SET_WORK_MODE),
            make_reply(0x01, Command.REL_POSITION_CONTROL),
            make_reply(0x01, Command.READ_POSITION, ResultCode.OK, struct.pack(">i", 51200)),
            make_reply(0x01, Command.READ_POSITION, ResultCode.OK, struct.pack(">i", 204800)),
        ]
    )
    motor = PD42S1(serial_conn=ser, gear_ratio=4.0)
    assert motor.gear_ratio == 4.0
    assert motor.counts_per_rev == 204800.0

    # Absolute +90 deg at output -> 51200 motor counts (1 full motor rev)
    motor.move_absolute_degrees(90.0, speed_rpm=300, acceleration=50)
    assert struct.unpack(">BBHI", ser.tx_log[1][3:-2]) == (Direction.CW, 50, 300, 51200)

    # Relative -0.5 output rev -> CCW, 102400 motor counts (2 motor revs)
    motor.move_relative_revolutions(-0.5, speed_rpm=300, acceleration=50)
    assert struct.unpack(">BBHI", ser.tx_log[3][3:-2]) == (Direction.CCW, 50, 300, 102400)

    # Readout: 51200 counts -> 90 deg output; 204800 counts -> 1.0 output rev
    assert motor.get_position_degrees() == pytest.approx(90.0)
    assert motor.get_position_revolutions() == pytest.approx(1.0)

    # Changing gear_ratio dynamically updates counts_per_rev
    motor.gear_ratio = 2.0
    assert motor.counts_per_rev == 102400.0


def test_zero_offset() -> None:
    """Verify zero_offset shifts absolute targets and logical position readouts."""
    offset = 27308
    ser = FakeSerial(
        [
            make_reply(0x01, Command.SET_WORK_MODE),
            make_reply(0x01, Command.ABS_POSITION_CONTROL),
            make_reply(0x01, Command.SET_WORK_MODE),
            make_reply(0x01, Command.ABS_POSITION_CONTROL),
            make_reply(0x01, Command.SET_WORK_MODE),
            make_reply(0x01, Command.ABS_POSITION_CONTROL),
            make_reply(0x01, Command.READ_POSITION, ResultCode.OK, struct.pack(">i", offset)),
            make_reply(0x01, Command.READ_POSITION, ResultCode.OK, struct.pack(">i", offset + 51200)),
            make_reply(0x01, Command.READ_POSITION, ResultCode.OK, struct.pack(">i", offset)),
        ]
    )
    motor = PD42S1(serial_conn=ser, gear_ratio=4.0, zero_offset=offset)
    assert motor.zero_offset == offset

    # Logical 0 deg -> raw target 26453 (CW)
    motor.move_absolute_degrees(0.0, speed_rpm=300, acceleration=50)
    assert struct.unpack(">BBHI", ser.tx_log[1][3:-2]) == (Direction.CW, 50, 300, offset)

    # Logical +90 deg (with 1:4 gear) -> raw target 26453 + 51200 = 77653 (CW)
    motor.move_absolute_degrees(90.0, speed_rpm=300, acceleration=50)
    assert struct.unpack(">BBHI", ser.tx_log[3][3:-2]) == (Direction.CW, 50, 300, offset + 51200)

    # Logical -90 deg -> raw target 26453 - 51200 = -24747 -> CCW, 24747
    motor.move_absolute_degrees(-90.0, speed_rpm=300, acceleration=50)
    assert struct.unpack(">BBHI", ser.tx_log[5][3:-2]) == (Direction.CCW, 50, 300, 51200 - offset)

    # Readout at raw == offset -> logical 0 counts / 0.0 deg
    assert motor.get_position() == 0
    # Readout at raw == offset + 51200 -> logical 90.0 deg
    assert motor.get_position_degrees() == pytest.approx(90.0)
    # get_raw_position() returns unshifted hardware count
    assert motor.get_raw_position() == offset
