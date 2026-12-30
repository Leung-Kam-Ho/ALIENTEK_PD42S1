"""Unit tests for PD42S1 wire protocol encoding/decoding and test vectors."""

from __future__ import annotations

import math
import struct

import pytest

from alientek_pd42s1.protocol import (
    COUNTS_PER_REV,
    ChecksumError,
    Command,
    Direction,
    HomingState,
    MotorState,
    ProtocolError,
    ResultCode,
    WorkMode,
    build_frame,
    compute_checksum,
    counts_to_degrees,
    counts_to_revolutions,
    decode_current_pid,
    decode_driver_config,
    decode_electrical_params,
    decode_homing_config,
    decode_loop_pid,
    decode_system_status,
    decode_version,
    degrees_to_counts,
    parse_frame,
    revolutions_to_counts,
)


def test_manual_vector_speed_control() -> None:
    """Official manual F1H example: CW, accel=100 (0x64), speed=600.0 RPM."""
    payload = struct.pack(">BBf", Direction.CW, 100, 600.0)
    frame = build_frame(0x01, Command.SPEED_CONTROL, payload)
    assert frame == bytes.fromhex("C5 01 F1 00 64 44 16 00 00 75 5C")

    ack = parse_frame(bytes.fromhex("C5 01 F1 01 B8 5C"))
    assert ack.address == 0x01
    assert ack.command == Command.SPEED_CONTROL
    assert ack.result == ResultCode.OK
    assert ack.data == b""


def test_manual_vector_abs_position() -> None:
    """Official manual F2H example: CW, accel=100, speed=2000 RPM, pos=512000."""
    payload = struct.pack(">BBHI", Direction.CW, 100, 2000, 512000)
    frame = build_frame(0x01, Command.ABS_POSITION_CONTROL, payload)
    assert frame == bytes.fromhex("C5 01 F2 00 64 07 D0 00 07 D0 00 CA 5C")

    ack = parse_frame(bytes.fromhex("C5 01 F2 01 B9 5C"))
    assert ack.result == ResultCode.OK


def test_manual_vector_torque_control() -> None:
    """Official manual F0H example: CW, 1000 mA."""
    payload = struct.pack(">BH", Direction.CW, 1000)
    frame = build_frame(0x01, Command.TORQUE_CONTROL, payload)
    assert frame == bytes.fromhex("C5 01 F0 00 03 E8 A1 5C")

    ack = parse_frame(bytes.fromhex("C5 01 F0 01 B7 5C"))
    assert ack.result == ResultCode.OK


def test_live_captured_frames_fw_v17() -> None:
    """Verify decoding against real frames captured from PD42S1 FW V1.7 / HW V1.0."""
    # 0x20 version
    f_ver = parse_frame(bytes.fromhex("c5 01 20 01 11 0a 02 5c"))
    ver = decode_version(f_ver.data)
    assert ver.firmware == "V1.7"
    assert ver.hardware == "V1.0"

    # 0x22 electrical params
    f_elec = parse_frame(bytes.fromhex("c5 01 22 01 3f db 81 68 40 82 23 79 4a 5c"))
    elec = decode_electrical_params(f_elec.data)
    assert math.isclose(elec.resistance_ohm, 1.714887, rel_tol=1e-4)
    assert math.isclose(elec.inductance_mh, 4.06683, rel_tol=1e-4)

    # 0x25 current PID
    f_cpid = parse_frame(
        bytes.fromhex("c5 01 25 01 3a 83 12 6f 36 c9 53 9c 3b a3 d7 0a 37 27 c5 ac a6 5c")
    )
    cpid = decode_current_pid(f_cpid.data)
    assert math.isclose(cpid.q_p, 0.001, rel_tol=1e-3)
    assert math.isclose(cpid.d_p, 0.005, rel_tol=1e-3)

    # 0x26 speed PID & 0x27 position PID
    spid = decode_loop_pid(
        parse_frame(bytes.fromhex("c5 01 26 01 00 00 00 06 00 00 00 2d 00 00 00 14 34 5c")).data
    )
    assert (spid.p, spid.i, spid.d) == (6, 45, 20)

    ppid = decode_loop_pid(
        parse_frame(bytes.fromhex("c5 01 27 01 00 00 03 20 00 00 00 14 00 00 01 2c 52 5c")).data
    )
    assert (ppid.p, ppid.i, ppid.d) == (800, 20, 300)

    # 0x31 system status (46 bytes)
    f_sys = parse_frame(
        bytes.fromhex(
            "c5 01 31 01 41 3f 34 e7 ff eb 40 52 e5 95 3f db 81 68 40 82 23 79 "
            "00 00 00 00 8e e3 00 00 8e e3 00 00 00 00 00 00 00 00 00 01 00 00 cd 5c"
        )
    )
    sys_st = decode_system_status(f_sys.data)
    assert math.isclose(sys_st.bus_voltage_v, 11.9504, rel_tol=1e-3)
    assert sys_st.phase_current_ma == -21
    assert sys_st.speed_rpm == 0
    assert sys_st.position == 0x8EE3
    assert sys_st.target_position == 0x8EE3
    assert sys_st.position_error == 0
    assert sys_st.pulse_count == 0
    assert sys_st.enabled is True
    assert sys_st.in_position is True
    assert sys_st.stalled is False
    assert sys_st.group_address_mode is False

    # 0x32 all config (50 bytes on FW V1.7)
    f_cfg = parse_frame(
        bytes.fromhex(
            "c5 01 32 01 03 00 00 01 c2 00 01 f4 00 01 00 10 0b b8 00 00 03 20 "
            "00 00 00 14 00 00 01 2c 09 c4 01 00 00 00 00 06 00 00 00 2d 00 00 00 14 00 00 01 5c"
        )
    )
    cfg = decode_driver_config(f_cfg.data)
    assert cfg.work_mode == WorkMode.PULSE
    assert cfg.echo_enabled is True
    assert cfg.uart_baudrate == 115200
    assert cfg.can_baudrate_kbps == 500
    assert cfg.dir_low_is_cw is False
    assert cfg.en_high_is_enable is True
    assert cfg.microstep == 16
    assert cfg.max_torque_ma == 3000
    assert (cfg.position_pid.p, cfg.position_pid.i, cfg.position_pid.d) == (800, 20, 300)
    assert cfg.stall_current_ma == 2500
    assert cfg.stall_protection_enabled is True
    assert cfg.key_locked is False
    assert cfg.speed_pid is not None
    assert (cfg.speed_pid.p, cfg.speed_pid.i, cfg.speed_pid.d) == (6, 45, 20)
    assert cfg.auto_screen_off is False
    assert cfg.io_start_high is False

    # 0x94 homing config (23 bytes)
    f_home = parse_frame(
        bytes.fromhex(
            "c5 01 94 01 00 00 01 2c 00 00 00 00 00 00 27 10 00 00 00 00 00 bf 5c"
        )
    )
    home = decode_homing_config(f_home.data)
    assert home.power_on_auto_home is False
    assert home.state == HomingState.IDLE
    assert home.limit_current_ma == 300
    assert home.left_limit_zero == 0
    assert home.timeout_ms == 10000
    assert home.right_limit_zero == 0
    assert home.limit_switch_status == 0

    # 0x2C motor state
    f_state = parse_frame(bytes.fromhex("c5 01 2c 01 01 f4 5c"))
    assert MotorState(f_state.data[0]) == MotorState.COMPLETED

    # 0xE5 unsupported command error
    f_err = parse_frame(bytes.fromhex("c5 01 33 e5 de 5c"))
    assert f_err.result == ResultCode.UNSUPPORTED_COMMAND
    assert f_err.data == b""


def test_parse_frame_errors() -> None:
    with pytest.raises(ProtocolError):
        parse_frame(b"\xc5\x01\x20\x01\x5c")  # too short

    with pytest.raises(ProtocolError):
        parse_frame(b"\xaa\x01\x20\x01\x00\x5c")  # bad head

    with pytest.raises(ProtocolError):
        parse_frame(b"\xc5\x01\x20\x01\xe7\x5d")  # bad tail

    with pytest.raises(ChecksumError):
        parse_frame(b"\xc5\x01\x20\x01\x00\x5c")  # bad checksum


def test_unit_conversions() -> None:
    assert degrees_to_counts(360.0) == COUNTS_PER_REV
    assert degrees_to_counts(-90.0) == -COUNTS_PER_REV // 4
    assert math.isclose(counts_to_degrees(COUNTS_PER_REV), 360.0)
    assert revolutions_to_counts(2.5) == int(2.5 * COUNTS_PER_REV)
    assert math.isclose(counts_to_revolutions(COUNTS_PER_REV // 2), 0.5)
    assert compute_checksum(bytes([0xC5, 0x01, 0x20])) == 0xE6

    # 1:4 gearbox: 90 deg output = 360 deg motor = 51200 counts; 1 output rev = 204800 counts
    assert degrees_to_counts(90.0, gear_ratio=4.0) == COUNTS_PER_REV
    assert math.isclose(counts_to_degrees(COUNTS_PER_REV, gear_ratio=4.0), 90.0)
    assert revolutions_to_counts(1.0, gear_ratio=4.0) == 4 * COUNTS_PER_REV
    assert math.isclose(counts_to_revolutions(4 * COUNTS_PER_REV, gear_ratio=4.0), 1.0)

    with pytest.raises(ValueError):
        degrees_to_counts(90.0, gear_ratio=0.0)
    with pytest.raises(ValueError):
        counts_to_degrees(100, gear_ratio=-2.0)
