"""High-level serial client for the ALIENTEK (正点原子) PD42S1 stepper driver."""

from __future__ import annotations

import struct
import threading
import time
from typing import Protocol as TypingProtocol

import serial
from serial.tools import list_ports as serial_list_ports

from .protocol import (
    COUNTS_PER_REV,
    CalibrationState,
    Command,
    CommandError,
    CurrentPID,
    DEFAULT_ADDRESS,
    DEFAULT_BAUDRATE,
    Direction,
    DriverConfig,
    EXPECTED_OK_FRAME_LENGTHS,
    ElectricalParams,
    FRAME_HEAD,
    FRAME_TAIL,
    HomingConfig,
    HomingLimitMode,
    HomingMode,
    HomingState,
    LoopPID,
    MIN_FRAME_LENGTH,
    MotorState,
    ParsedFrame,
    ProtocolError,
    ProtocolType,
    ResponseTimeoutError,
    ResultCode,
    SystemStatus,
    USB_PID,
    USB_VID,
    VersionInfo,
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


class SerialLike(TypingProtocol):
    """Minimal serial transport interface (satisfied by ``serial.Serial``)."""

    @property
    def is_open(self) -> bool: ...
    @property
    def in_waiting(self) -> int: ...
    def read(self, size: int = 1) -> bytes: ...
    def write(self, data: bytes) -> int | None: ...
    def flush(self) -> None: ...
    def reset_input_buffer(self) -> None: ...
    def close(self) -> None: ...


def list_ports() -> list[str]:
    """Return device paths of connected PD42S1 USB Type-C ports."""
    matches: list[str] = []
    for info in serial_list_ports.comports():
        vid_pid_match = info.vid == USB_VID and info.pid == USB_PID
        desc = f"{info.description or ''} {info.product or ''} {info.serial_number or ''}"
        name_match = "N32G43" in desc or "N32G43" in info.device
        if vid_pid_match or name_match:
            matches.append(info.device)
    return matches


def find_port() -> str:
    """Auto-detect the first connected PD42S1 serial port.

    Raises ``FileNotFoundError`` if no PD42S1 Type-C device is detected.
    """
    ports = list_ports()
    if not ports:
        raise FileNotFoundError(
            "No ALIENTEK PD42S1 USB Type-C device found (expected VID=0x19F5, PID=0x5740 / N32G43x). "
            "Check the Type-C cable or specify the serial port explicitly."
        )
    return ports[0]


def _validate_range(name: str, value: float, low: float, high: float) -> None:
    if not (low <= value <= high):
        raise ValueError(f"{name} must be in [{low}, {high}], got {value}")


class PD42S1:
    """Controller for an ALIENTEK PD42S1 FOC closed-loop stepper motor driver.

    Example::

        with PD42S1() as motor:
            print(motor.get_version(), motor.get_bus_voltage())
            motor.enable()
            motor.move_relative_degrees(90, speed_rpm=120, wait=True)
    """

    def __init__(
        self,
        port: str | None = None,
        *,
        address: int = DEFAULT_ADDRESS,
        baudrate: int = DEFAULT_BAUDRATE,
        timeout: float = 0.5,
        gear_ratio: float = 1.0,
        zero_offset: int = 0,
        auto_switch_mode: bool = True,
        serial_conn: SerialLike | None = None,
    ) -> None:
        """Create a PD42S1 client.

        Args:
            port: Serial port path (e.g. ``/dev/cu.usbmodemN32G43x1`` or ``COM3``).
                If ``None`` and ``serial_conn`` is not supplied, auto-detects the
                connected PD42S1 Type-C port.
            address: Slave address (1..255, default 1).
            baudrate: UART baudrate (default 115200).
            timeout: Per-command response timeout in seconds.
            gear_ratio: Gearbox reduction ratio as motor turns per 1 output turn
                (e.g. ``4.0`` for a 1:4 reduction gearbox, where 1 output revolution
                requires ``4 * 51200 = 204800`` encoder counts). Applies to degree
                and revolution position methods; raw count methods and motor RPM
                remain in native motor units.
            zero_offset: Software zero offset in raw encoder counts (e.g. ``27308``
                when raw encoder position ``27308`` corresponds to mechanical ``0``).
                Logical position is ``raw - zero_offset``; absolute moves send
                ``target + zero_offset`` to the driver.
            auto_switch_mode: If True, automatically switches work mode via
                ``0x62`` when needed (not required on all firmware, safe no-op if
                already in matching mode).
            serial_conn: Optional pre-opened serial-like object (for testing or
                sharing a bus across multiple addresses).
        """
        _validate_range("address", address, 1, 255)
        self.address = address
        self.baudrate = baudrate
        self.timeout = timeout
        self.gear_ratio = gear_ratio
        self.zero_offset = zero_offset
        self.auto_switch_mode = auto_switch_mode
        self._lock = threading.RLock()
        self._owns_serial = serial_conn is None

        if serial_conn is not None:
            self._ser: SerialLike = serial_conn
            self.port = getattr(serial_conn, "port", "<custom>")
        else:
            self.port = port or find_port()
            self._ser = serial.Serial(
                port=self.port,
                baudrate=baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.05,
                write_timeout=timeout,
            )

    @property
    def gear_ratio(self) -> float:
        """Gearbox reduction ratio (motor revolutions per 1 output revolution)."""
        return self._gear_ratio

    @gear_ratio.setter
    def gear_ratio(self, value: float) -> None:
        if value <= 0:
            raise ValueError(f"gear_ratio must be > 0, got {value}")
        self._gear_ratio = float(value)

    @property
    def zero_offset(self) -> int:
        """Software zero offset in raw encoder counts (logical 0 = raw ``zero_offset``)."""
        return self._zero_offset

    @zero_offset.setter
    def zero_offset(self, value: int) -> None:
        self._zero_offset = int(value)

    @property
    def counts_per_rev(self) -> float:
        """Encoder counts per full output-shaft revolution (``51200 * gear_ratio``)."""
        return COUNTS_PER_REV * self._gear_ratio

    def close(self) -> None:
        """Close the underlying serial port if owned by this instance."""
        with self._lock:
            if self._owns_serial and self._ser.is_open:
                self._ser.close()

    def __enter__(self) -> PD42S1:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    # ------------------------------------------------------------------
    # Low-level transport
    # ------------------------------------------------------------------

    def send_command(
        self,
        command: int,
        payload: bytes = b"",
        *,
        expect_reply: bool = True,
        expected_ok_length: int | None = None,
        timeout: float | None = None,
    ) -> ParsedFrame | None:
        """Send a raw command frame and parse/validate the response."""
        frame = build_frame(self.address, int(command), payload)
        cmd_timeout = self.timeout if timeout is None else timeout
        ok_len = (
            expected_ok_length
            if expected_ok_length is not None
            else EXPECTED_OK_FRAME_LENGTHS.get(int(command))
        )

        with self._lock:
            self._ser.reset_input_buffer()
            self._ser.write(frame)
            self._ser.flush()

            if not expect_reply:
                return None

            raw = self._read_frame(int(command), ok_len, cmd_timeout)
            parsed = parse_frame(raw)

            if parsed.address != self.address:
                raise ProtocolError(
                    f"Address mismatch: got 0x{parsed.address:02X}, expected 0x{self.address:02X}"
                )
            if parsed.command != int(command):
                raise ProtocolError(
                    f"Command mismatch: got 0x{parsed.command:02X}, expected 0x{int(command):02X}"
                )
            if parsed.result != ResultCode.OK:
                raise CommandError(int(command), parsed.result)

            return parsed

    def _read_frame(
        self,
        expected_cmd: int,
        expected_ok_length: int | None,
        timeout: float,
    ) -> bytes:
        deadline = time.monotonic() + timeout
        buf = bytearray()

        while time.monotonic() < deadline:
            waiting = self._ser.in_waiting
            chunk = self._ser.read(waiting if waiting > 0 else 1)
            if chunk:
                buf.extend(chunk)
                # Discard any stray bytes before frame head
                if buf and buf[0] != FRAME_HEAD:
                    head_idx = buf.find(bytes([FRAME_HEAD]))
                    if head_idx == -1:
                        buf.clear()
                        continue
                    del buf[:head_idx]

                if len(buf) >= MIN_FRAME_LENGTH:
                    result_byte = buf[3]
                    # Non-OK replies are always 6 bytes: [C5][addr][cmd][err][chk][5C]
                    target_len = (
                        MIN_FRAME_LENGTH
                        if result_byte != ResultCode.OK
                        else expected_ok_length
                    )

                    if target_len is not None:
                        if len(buf) >= target_len:
                            candidate = bytes(buf[:target_len])
                            if (
                                candidate[-1] == FRAME_TAIL
                                and candidate[-2] == compute_checksum(candidate[:-2])
                            ):
                                return candidate
                            # Firmware may return a different length than expected;
                            # check if the full buffer already forms a valid frame.
                            if (
                                buf[-1] == FRAME_TAIL
                                and buf[-2] == compute_checksum(bytes(buf[:-2]))
                            ):
                                return bytes(buf)
                    else:
                        # Variable-length response (e.g., 0x32 or config echo):
                        # verify tail + checksum, then briefly wait for any trailing bytes.
                        if (
                            buf[-1] == FRAME_TAIL
                            and buf[-2] == compute_checksum(bytes(buf[:-2]))
                        ):
                            settle_until = min(deadline, time.monotonic() + 0.02)
                            while time.monotonic() < settle_until:
                                extra = self._ser.in_waiting
                                if extra > 0:
                                    buf.extend(self._ser.read(extra))
                                    break
                                time.sleep(0.002)
                            else:
                                return bytes(buf)
            else:
                # No new bytes this poll; if we already hold a valid variable-length frame, return it
                if (
                    len(buf) >= MIN_FRAME_LENGTH
                    and buf[0] == FRAME_HEAD
                    and buf[-1] == FRAME_TAIL
                    and buf[-2] == compute_checksum(bytes(buf[:-2]))
                ):
                    return bytes(buf)

        if buf:
            raise ProtocolError(
                f"Incomplete/invalid response for cmd 0x{expected_cmd:02X}: {bytes(buf).hex(' ')}"
            )
        raise ResponseTimeoutError(
            f"Timed out after {timeout:.2f}s waiting for reply to cmd 0x{expected_cmd:02X}"
        )

    # ------------------------------------------------------------------
    # System commands (0x01 - 0x04)
    # ------------------------------------------------------------------

    def calibrate_encoder(self, timeout: float = 30.0) -> CalibrationState:
        """Trigger encoder auto-calibration (Command 0x01).

        WARNING: Ensure the motor shaft is unloaded before calibrating!
        """
        resp = self.send_command(Command.CALIBRATE_ENCODER, timeout=timeout)
        assert resp is not None
        if len(resp.data) != 1:
            raise ProtocolError(f"Expected 1 calibration state byte, got {len(resp.data)}")
        return CalibrationState(resp.data[0])

    def restart(self) -> None:
        """Soft-reset / reboot the driver without erasing saved parameters (Command 0x02)."""
        self.send_command(Command.RESTART)

    def factory_reset(self) -> None:
        """Restore all parameters to factory defaults (Command 0x03)."""
        self.send_command(Command.FACTORY_RESET)

    def save_parameters(self) -> None:
        """Persist current configuration parameters to Flash/EEPROM (Command 0x04)."""
        self.send_command(Command.SAVE_PARAMETERS)

    # ------------------------------------------------------------------
    # Telemetry & parameter read commands (0x20 - 0x32)
    # ------------------------------------------------------------------

    def get_version(self) -> VersionInfo:
        """Read firmware and hardware version numbers (Command 0x20)."""
        resp = self.send_command(Command.READ_VERSION)
        assert resp is not None
        return decode_version(resp.data)

    def get_flux(self) -> float:
        """Read motor magnetic flux linkage in mWb (Command 0x21)."""
        resp = self.send_command(Command.READ_FLUX)
        assert resp is not None
        if len(resp.data) != 4:
            raise ProtocolError(f"Expected 4 flux bytes, got {len(resp.data)}")
        return struct.unpack(">f", resp.data)[0]

    def get_electrical_params(self) -> ElectricalParams:
        """Read phase resistance (Ohm) and inductance (mH) (Command 0x22)."""
        resp = self.send_command(Command.READ_ELECTRICAL_PARAMS)
        assert resp is not None
        return decode_electrical_params(resp.data)

    def get_phase_current(self) -> int:
        """Read real-time phase current in mA (Command 0x23)."""
        resp = self.send_command(Command.READ_PHASE_CURRENT)
        assert resp is not None
        if len(resp.data) != 2:
            raise ProtocolError(f"Expected 2 current bytes, got {len(resp.data)}")
        return struct.unpack(">h", resp.data)[0]

    def get_bus_voltage(self) -> float:
        """Read DC bus supply voltage in Volts (Command 0x24)."""
        resp = self.send_command(Command.READ_BUS_VOLTAGE)
        assert resp is not None
        if len(resp.data) != 4:
            raise ProtocolError(f"Expected 4 voltage bytes, got {len(resp.data)}")
        return struct.unpack(">f", resp.data)[0]

    def get_current_pid(self) -> CurrentPID:
        """Read FOC current-loop Q/D-axis PI parameters (Command 0x25)."""
        resp = self.send_command(Command.READ_CURRENT_PID)
        assert resp is not None
        return decode_current_pid(resp.data)

    def get_speed_pid(self) -> LoopPID:
        """Read speed-loop PID parameters (Command 0x26)."""
        resp = self.send_command(Command.READ_SPEED_PID)
        assert resp is not None
        return decode_loop_pid(resp.data)

    def get_position_pid(self) -> LoopPID:
        """Read position-loop PID parameters (Command 0x27)."""
        resp = self.send_command(Command.READ_POSITION_PID)
        assert resp is not None
        return decode_loop_pid(resp.data)

    def get_pulse_count(self) -> int:
        """Read cumulative input pulse count (Command 0x28)."""
        resp = self.send_command(Command.READ_PULSE_COUNT)
        assert resp is not None
        if len(resp.data) != 4:
            raise ProtocolError(f"Expected 4 pulse count bytes, got {len(resp.data)}")
        return struct.unpack(">I", resp.data)[0]

    def get_speed(self) -> int:
        """Read real-time motor speed in RPM (Command 0x29)."""
        resp = self.send_command(Command.READ_SPEED)
        assert resp is not None
        if len(resp.data) != 2:
            raise ProtocolError(f"Expected 2 speed bytes, got {len(resp.data)}")
        return struct.unpack(">h", resp.data)[0]

    def get_raw_position(self) -> int:
        """Read unshifted raw hardware encoder position in counts (51200 counts/rev) (Command 0x2A)."""
        resp = self.send_command(Command.READ_POSITION)
        assert resp is not None
        if len(resp.data) != 4:
            raise ProtocolError(f"Expected 4 position bytes, got {len(resp.data)}")
        return struct.unpack(">i", resp.data)[0]

    def get_position(self) -> int:
        """Read real-time position in encoder counts minus ``zero_offset`` (Command 0x2A)."""
        return self.get_raw_position() - self._zero_offset

    def set_zero_offset_here(self) -> int:
        """Set ``zero_offset`` to the current raw encoder position and return it."""
        self._zero_offset = self.get_raw_position()
        return self._zero_offset

    def get_position_degrees(self) -> float:
        """Read real-time output-shaft position in degrees (adjusted by ``zero_offset`` and ``gear_ratio``)."""
        return counts_to_degrees(self.get_position(), gear_ratio=self._gear_ratio)

    def get_position_revolutions(self) -> float:
        """Read real-time output-shaft position in revolutions (adjusted by ``zero_offset`` and ``gear_ratio``)."""
        return counts_to_revolutions(self.get_position(), gear_ratio=self._gear_ratio)

    def get_position_error(self) -> int:
        """Read real-time position tracking error in counts (Command 0x2B)."""
        resp = self.send_command(Command.READ_POSITION_ERROR)
        assert resp is not None
        if len(resp.data) != 4:
            raise ProtocolError(f"Expected 4 position error bytes, got {len(resp.data)}")
        return struct.unpack(">i", resp.data)[0]

    def get_motor_state(self) -> MotorState:
        """Read motor run state (Command 0x2C)."""
        resp = self.send_command(Command.READ_MOTOR_STATE)
        assert resp is not None
        if len(resp.data) != 1:
            raise ProtocolError(f"Expected 1 state byte, got {len(resp.data)}")
        return MotorState(resp.data[0])

    def is_stalled(self) -> bool:
        """Return True if stall protection has triggered (Command 0x2D)."""
        resp = self.send_command(Command.READ_STALL_FLAG)
        assert resp is not None
        if len(resp.data) != 1:
            raise ProtocolError(f"Expected 1 stall flag byte, got {len(resp.data)}")
        return resp.data[0] != 0

    def get_stall_current(self) -> int:
        """Read configured stall current threshold in mA (Command 0x2E)."""
        resp = self.send_command(Command.READ_STALL_CURRENT)
        assert resp is not None
        if len(resp.data) != 2:
            raise ProtocolError(f"Expected 2 stall current bytes, got {len(resp.data)}")
        return struct.unpack(">h", resp.data)[0]

    def is_enabled(self) -> bool:
        """Return True if the motor driver stage is enabled (Command 0x2F).

        In PD42S1 protocol: 0 = enabled, 1 = disabled.
        """
        resp = self.send_command(Command.READ_ENABLE_STATUS)
        assert resp is not None
        if len(resp.data) != 1:
            raise ProtocolError(f"Expected 1 enable status byte, got {len(resp.data)}")
        return resp.data[0] == 0

    def is_in_position(self) -> bool:
        """Return True if the motor has reached its target position (Command 0x30)."""
        resp = self.send_command(Command.READ_IN_POSITION_FLAG)
        assert resp is not None
        if len(resp.data) != 1:
            raise ProtocolError(f"Expected 1 in-position byte, got {len(resp.data)}")
        return resp.data[0] != 0

    def get_system_status(self) -> SystemStatus:
        """Read all real-time telemetry parameters in a single round-trip (Command 0x31)."""
        resp = self.send_command(Command.READ_SYSTEM_STATUS)
        assert resp is not None
        return decode_system_status(resp.data)

    def get_config(self) -> DriverConfig:
        """Read all driver configuration parameters in a single round-trip (Command 0x32)."""
        resp = self.send_command(Command.READ_ALL_CONFIG)
        assert resp is not None
        return decode_driver_config(resp.data)

    # ------------------------------------------------------------------
    # Configuration write commands (0x60 - 0x73)
    # ------------------------------------------------------------------

    def set_address(self, new_address: int) -> None:
        """Change the slave address (1..255) (Command 0x60) and update ``self.address``."""
        _validate_range("new_address", new_address, 1, 255)
        self.send_command(Command.SET_ADDRESS, struct.pack(">B", new_address))
        self.address = new_address

    def set_group_address(self, group_address: int) -> None:
        """Set multi-motor group address (1..255) (Command 0x61)."""
        _validate_range("group_address", group_address, 1, 255)
        self.send_command(Command.SET_GROUP_ADDRESS, struct.pack(">B", group_address))

    def set_work_mode(self, mode: WorkMode) -> None:
        """Set driver work mode (Command 0x62)."""
        self.send_command(Command.SET_WORK_MODE, struct.pack(">B", int(mode)))

    def set_position_pid(self, p: int, i: int, d: int) -> None:
        """Set position-loop PID gains (Command 0x63)."""
        self.send_command(Command.SET_POSITION_PID, struct.pack(">III", p, i, d))

    def set_speed_pid(self, p: int, i: int, d: int) -> None:
        """Set speed-loop PID gains (Command 0x73)."""
        self.send_command(Command.SET_SPEED_PID, struct.pack(">III", p, i, d))

    def set_max_torque(self, current_ma: int) -> None:
        """Set maximum torque/current limit for speed & position loops (0..3000 mA) (Command 0x64)."""
        _validate_range("current_ma", current_ma, 0, 3000)
        self.send_command(Command.SET_MAX_TORQUE, struct.pack(">H", current_ma))

    def set_microstep(self, microstep: int) -> None:
        """Set microstepping subdivision (1..256) (Command 0x65)."""
        _validate_range("microstep", microstep, 1, 256)
        self.send_command(Command.SET_MICROSTEP, struct.pack(">H", microstep))

    def set_target_current(self, current_ma: int) -> None:
        """Set signed target current (-3000..3000 mA) (Command 0x66)."""
        _validate_range("current_ma", current_ma, -3000, 3000)
        self.send_command(Command.SET_TARGET_CURRENT, struct.pack(">h", current_ma))

    def set_uart_baudrate(self, baudrate: int) -> None:
        """Set UART baudrate (0..3000000 bps) (Command 0x67)."""
        _validate_range("baudrate", baudrate, 0, 3_000_000)
        self.send_command(Command.SET_UART_BAUDRATE, struct.pack(">I", baudrate))

    def set_can_baudrate(self, kbps: int) -> None:
        """Set CAN bus baudrate in kbps (125, 250, 500, or 1000) (Command 0x68)."""
        if kbps not in (125, 250, 500, 1000):
            raise ValueError(f"CAN baudrate must be one of 125, 250, 500, 1000; got {kbps}")
        self.send_command(Command.SET_CAN_BAUDRATE, struct.pack(">H", kbps))

    def set_protocol(self, protocol: ProtocolType) -> None:
        """Switch serial protocol between Alientek Custom (0) and Modbus-RTU (1) (Command 0x69)."""
        self.send_command(Command.SET_PROTOCOL, struct.pack(">B", int(protocol)))

    def set_stall_protection(self, enabled: bool) -> None:
        """Enable or disable stall protection (Command 0x6A)."""
        self.send_command(Command.SET_STALL_PROTECTION, struct.pack(">B", 1 if enabled else 0))

    def set_stall_current(self, current_ma: int) -> None:
        """Set stall protection current threshold (0..3000 mA) (Command 0x6B)."""
        _validate_range("current_ma", current_ma, 0, 3000)
        self.send_command(Command.SET_STALL_CURRENT, struct.pack(">H", current_ma))

    def set_can_id(self, can_id: int) -> None:
        """Set 29-bit extended CAN frame ID (Command 0x6C)."""
        _validate_range("can_id", can_id, 0, (1 << 29) - 1)
        self.send_command(Command.SET_CAN_ID, struct.pack(">I", can_id))

    def set_dir_polarity(self, low_is_cw: bool) -> None:
        """Set DIR pin polarity for pulse mode (False=high is CW, True=low is CW) (Command 0x6D)."""
        self.send_command(Command.SET_DIR_POLARITY, struct.pack(">B", 1 if low_is_cw else 0))

    def set_en_polarity(self, high_is_enable: bool) -> None:
        """Set EN pin polarity for pulse mode (False=low enable, True=high enable) (Command 0x6E)."""
        self.send_command(Command.SET_EN_POLARITY, struct.pack(">B", 1 if high_is_enable else 0))

    def set_echo(self, enabled: bool) -> None:
        """Enable or disable command acknowledgement replies (Command 0x6F).

        In PD42S1 protocol: 0 = echo enabled, 1 = echo disabled.
        """
        self.send_command(
            Command.SET_ECHO,
            struct.pack(">B", 0 if enabled else 1),
            expect_reply=enabled,
        )

    def set_key_lock(self, locked: bool) -> None:
        """Lock or unlock the onboard hardware buttons (Command 0x70)."""
        self.send_command(Command.SET_KEY_LOCK, struct.pack(">B", 1 if locked else 0))

    def set_auto_screen_off(self, enabled: bool) -> None:
        """Enable or disable OLED auto screen-off (Command 0x71)."""
        self.send_command(Command.SET_AUTO_SCREEN_OFF, struct.pack(">B", 1 if enabled else 0))

    def set_io_start_level(self, high_level: bool) -> None:
        """Set IO start/stop active level (False=low, True=high) (Command 0x72)."""
        self.send_command(Command.SET_IO_START_LEVEL, struct.pack(">B", 1 if high_level else 0))

    # ------------------------------------------------------------------
    # Homing & limit commands (0x90 - 0x96)
    # ------------------------------------------------------------------

    def set_home_zero(self, position: int = 0) -> None:
        """Set homing zero reference position in counts (Command 0x90)."""
        self.send_command(Command.SET_HOME_ZERO, struct.pack(">i", position))

    def set_homing_params(
        self,
        limit_mode: HomingLimitMode,
        direction: Direction,
        speed: int,
        limit_current_ma: int,
    ) -> None:
        """Configure homing mode, direction, speed, and limit current (Command 0x91)."""
        _validate_range("limit_current_ma", limit_current_ma, 0, 3000)
        payload = struct.pack(">BBiH", int(limit_mode), int(direction), speed, limit_current_ma)
        self.send_command(Command.SET_HOMING_PARAMS, payload)

    def start_homing(self, mode: HomingMode = HomingMode.NEAREST) -> None:
        """Start a homing sequence (Command 0x92)."""
        self.send_command(Command.START_HOMING, struct.pack(">B", int(mode)))

    def abort_homing(self) -> None:
        """Force-abort an in-progress homing sequence (Command 0x93)."""
        self.send_command(Command.ABORT_HOMING)

    def get_homing_config(self) -> HomingConfig:
        """Read homing configuration and limit status (Command 0x94)."""
        resp = self.send_command(Command.READ_HOMING_CONFIG)
        assert resp is not None
        return decode_homing_config(resp.data)

    def set_homing_timeout(self, timeout_ms: int) -> None:
        """Set homing timeout in milliseconds (Command 0x95)."""
        _validate_range("timeout_ms", timeout_ms, 0, 0xFFFFFFFF)
        self.send_command(Command.SET_HOMING_TIMEOUT, struct.pack(">I", timeout_ms))

    def get_homing_state(self) -> HomingState:
        """Read current homing state (Command 0x96)."""
        resp = self.send_command(Command.READ_HOMING_STATE)
        assert resp is not None
        if len(resp.data) != 1:
            raise ProtocolError(f"Expected 1 homing state byte, got {len(resp.data)}")
        return HomingState(resp.data[0])

    # ------------------------------------------------------------------
    # Motion & motor control commands (0xF0 - 0xFC)
    # ------------------------------------------------------------------

    def set_torque(
        self,
        current_ma: int,
        *,
        direction: Direction | None = None,
    ) -> None:
        """Drive the motor in torque (Iq current) mode (Command 0xF0).

        Accepts either a signed ``current_ma`` (-3000..3000) with ``direction=None``
        or a non-negative ``current_ma`` (0..3000) with an explicit ``direction``.
        """
        if direction is None:
            _validate_range("current_ma", current_ma, -3000, 3000)
            direction = Direction.CCW if current_ma < 0 else Direction.CW
            magnitude = abs(current_ma)
        else:
            _validate_range("current_ma", current_ma, 0, 3000)
            magnitude = current_ma

        if self.auto_switch_mode:
            self.set_work_mode(WorkMode.TORQUE)
        payload = struct.pack(">BH", int(direction), magnitude)
        self.send_command(Command.TORQUE_CONTROL, payload)

    def set_speed(
        self,
        rpm: float,
        *,
        acceleration: int = 50,
        direction: Direction | None = None,
    ) -> None:
        """Drive the motor continuously at a target speed in RPM (Command 0xF1).

        Accepts either a signed ``rpm`` (-6000..6000) with ``direction=None``
        or a non-negative ``rpm`` (0..6000) with an explicit ``direction``.
        ``acceleration`` is 0..200 (0 = direct start, higher = faster ramp).
        """
        _validate_range("acceleration", acceleration, 0, 200)
        if direction is None:
            _validate_range("rpm", rpm, -6000.0, 6000.0)
            direction = Direction.CCW if rpm < 0 else Direction.CW
            speed_mag = abs(float(rpm))
        else:
            _validate_range("rpm", rpm, 0.0, 6000.0)
            speed_mag = float(rpm)

        if self.auto_switch_mode:
            self.set_work_mode(WorkMode.SPEED)
        payload = struct.pack(">BBf", int(direction), acceleration, speed_mag)
        self.send_command(Command.SPEED_CONTROL, payload)

    def move_absolute(
        self,
        position: int,
        *,
        speed_rpm: int = 300,
        acceleration: int = 50,
        direction: Direction | None = None,
        wait: bool = False,
        timeout: float = 30.0,
        poll_interval: float = 0.05,
    ) -> None:
        """Move to an absolute position in encoder counts (51200 counts/rev) (Command 0xF2).

        Adds ``zero_offset`` to ``position`` before sending the raw target to the driver,
        so ``position=0`` moves to raw count ``zero_offset``.
        If ``direction`` is omitted, negative targets select ``Direction.CCW`` and
        non-negative targets select ``Direction.CW`` with ``abs(raw_target)`` on the wire.
        """
        _validate_range("acceleration", acceleration, 0, 200)
        _validate_range("speed_rpm", speed_rpm, 0, 6000)
        if direction is None:
            raw_target = position + self._zero_offset
            wire_dir = Direction.CCW if raw_target < 0 else Direction.CW
            pos_mag = abs(raw_target)
        elif self._zero_offset != 0:
            signed_pos = -position if direction == Direction.CCW else position
            raw_target = signed_pos + self._zero_offset
            wire_dir = Direction.CCW if raw_target < 0 else Direction.CW
            pos_mag = abs(raw_target)
        else:
            wire_dir = direction
            pos_mag = position
        _validate_range("position", pos_mag, 0, 0xFFFFFFFF)

        if self.auto_switch_mode:
            self.set_work_mode(WorkMode.POSITION)
        payload = struct.pack(">BBHI", int(wire_dir), acceleration, speed_rpm, pos_mag)
        self.send_command(Command.ABS_POSITION_CONTROL, payload)

        if wait:
            self.wait_until_in_position(timeout=timeout, poll_interval=poll_interval)

    def move_absolute_degrees(
        self,
        degrees: float,
        *,
        speed_rpm: int = 300,
        acceleration: int = 50,
        wait: bool = False,
        timeout: float = 30.0,
        poll_interval: float = 0.05,
    ) -> None:
        """Move to an absolute output-shaft angle in degrees (scaled by ``gear_ratio``)."""
        self.move_absolute(
            degrees_to_counts(degrees, gear_ratio=self._gear_ratio),
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            wait=wait,
            timeout=timeout,
            poll_interval=poll_interval,
        )

    def move_absolute_revolutions(
        self,
        revolutions: float,
        *,
        speed_rpm: int = 300,
        acceleration: int = 50,
        wait: bool = False,
        timeout: float = 30.0,
        poll_interval: float = 0.05,
    ) -> None:
        """Move to an absolute output-shaft position in revolutions (scaled by ``gear_ratio``)."""
        self.move_absolute(
            revolutions_to_counts(revolutions, gear_ratio=self._gear_ratio),
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            wait=wait,
            timeout=timeout,
            poll_interval=poll_interval,
        )

    def move_relative(
        self,
        delta: int,
        *,
        speed_rpm: int = 300,
        acceleration: int = 50,
        direction: Direction | None = None,
        wait: bool = False,
        timeout: float = 30.0,
        poll_interval: float = 0.05,
    ) -> None:
        """Move by a relative offset in encoder counts (51200 counts/rev) (Command 0xF3).

        Accepts a signed ``delta`` when ``direction`` is omitted.
        """
        _validate_range("acceleration", acceleration, 0, 200)
        _validate_range("speed_rpm", speed_rpm, 0, 6000)
        if direction is None:
            direction = Direction.CCW if delta < 0 else Direction.CW
            delta_mag = abs(delta)
        else:
            delta_mag = delta
        _validate_range("delta", delta_mag, 0, 0xFFFFFFFF)

        if self.auto_switch_mode:
            self.set_work_mode(WorkMode.POSITION)
        payload = struct.pack(">BBHI", int(direction), acceleration, speed_rpm, delta_mag)
        self.send_command(Command.REL_POSITION_CONTROL, payload)

        if wait:
            self.wait_until_in_position(timeout=timeout, poll_interval=poll_interval)

    def move_relative_degrees(
        self,
        degrees: float,
        *,
        speed_rpm: int = 300,
        acceleration: int = 50,
        wait: bool = False,
        timeout: float = 30.0,
        poll_interval: float = 0.05,
    ) -> None:
        """Move by a relative output-shaft angle in degrees (scaled by ``gear_ratio``)."""
        self.move_relative(
            degrees_to_counts(degrees, gear_ratio=self._gear_ratio),
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            wait=wait,
            timeout=timeout,
            poll_interval=poll_interval,
        )

    def move_relative_revolutions(
        self,
        revolutions: float,
        *,
        speed_rpm: int = 300,
        acceleration: int = 50,
        wait: bool = False,
        timeout: float = 30.0,
        poll_interval: float = 0.05,
    ) -> None:
        """Move by a relative output-shaft offset in revolutions (scaled by ``gear_ratio``)."""
        self.move_relative(
            revolutions_to_counts(revolutions, gear_ratio=self._gear_ratio),
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            wait=wait,
            timeout=timeout,
            poll_interval=poll_interval,
        )

    def wait_until_in_position(
        self,
        timeout: float = 30.0,
        poll_interval: float = 0.05,
    ) -> None:
        """Block until the driver reports in-position (Command 0x30) or raises on stall/timeout."""
        # Allow a brief moment for the motion planner to clear the previous in-position flag.
        time.sleep(min(poll_interval, 0.02))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self.get_system_status()
            if status.stalled:
                raise PD42S1Error("Motor stalled while moving to target position")
            if status.in_position:
                return
            time.sleep(poll_interval)
        raise ResponseTimeoutError(f"Motor did not reach target position within {timeout:.2f}s")

    def zero_position(self) -> None:
        """Reset current position, position error, and pulse count to zero (Command 0xF8)."""
        self.send_command(Command.ZERO_POSITION)

    def unlock_stall(self) -> None:
        """Release stall protection lock (Command 0xF9)."""
        self.send_command(Command.UNLOCK_STALL)

    def set_enabled(self, enabled: bool) -> None:
        """Enable (True -> 0x00) or disable/release (False -> 0x01) motor power stage (Command 0xFA)."""
        self.send_command(Command.ENABLE_CONTROL, struct.pack(">B", 0 if enabled else 1))

    def enable(self) -> None:
        """Enable motor holding torque and closed-loop control."""
        self.set_enabled(True)

    def disable(self) -> None:
        """Disable motor driver output (shaft spins freely)."""
        self.set_enabled(False)

    def clear_status(self) -> None:
        """Clear fault/brake/stall/disabled status flags (Command 0xFB)."""
        self.send_command(Command.CLEAR_STATUS)

    def emergency_stop(self) -> None:
        """Immediate hard brake stop (Command 0xFC).

        Note: Per the ALIENTEK manual, holding hard-brake state can cause motor heating;
        call ``clear_status()`` or ``disable()`` afterward if staying stopped.
        """
        self.send_command(Command.EMERGENCY_STOP)

    def stop(self, acceleration: int = 100) -> None:
        """Smoothly decelerate to 0 RPM using speed control."""
        self.set_speed(0.0, acceleration=acceleration)
