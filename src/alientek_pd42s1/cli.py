"""Command-line interface for controlling the ALIENTEK PD42S1 stepper driver."""

from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Sequence

from .client import PD42S1, list_ports
from .protocol import (
    COUNTS_PER_REV,
    DEFAULT_ADDRESS,
    DEFAULT_BAUDRATE,
    HomingMode,
    PD42S1Error,
    WorkMode,
    counts_to_degrees,
    degrees_to_counts,
    revolutions_to_counts,
)

_MODE_MAP: dict[str, WorkMode] = {
    "position": WorkMode.POSITION,
    "speed": WorkMode.SPEED,
    "torque": WorkMode.TORQUE,
    "pulse": WorkMode.PULSE,
    "pwm-position": WorkMode.PWM_POSITION,
    "pwm-torque": WorkMode.PWM_TORQUE,
    "pwm-speed": WorkMode.PWM_SPEED,
}

_HOMING_MAP: dict[str, HomingMode] = {
    "single": HomingMode.SINGLE_TURN,
    "nearest": HomingMode.NEAREST,
    "multi": HomingMode.MULTI_TURN,
}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="alientek-pd42s1",
        description="Control an ALIENTEK (正点原子) PD42S1 FOC closed-loop stepper driver over USB Type-C / UART.",
    )
    parser.add_argument(
        "-p",
        "--port",
        default=None,
        help="Serial port path (auto-detected if omitted)",
    )
    parser.add_argument(
        "-a",
        "--address",
        type=int,
        default=DEFAULT_ADDRESS,
        help=f"Slave address 1..255 (default: {DEFAULT_ADDRESS})",
    )
    parser.add_argument(
        "-b",
        "--baudrate",
        type=int,
        default=DEFAULT_BAUDRATE,
        help=f"UART baudrate (default: {DEFAULT_BAUDRATE})",
    )
    parser.add_argument(
        "-g",
        "--gear-ratio",
        type=float,
        default=1.0,
        help="Gear reduction ratio (motor turns per 1 output turn, e.g. 4 for 1:4 gearbox; default: 1.0)",
    )
    parser.add_argument(
        "-o",
        "--offset",
        type=int,
        default=0,
        help="Software zero offset in raw encoder counts (e.g. 27308 means raw pos 27308 is 0 deg; default: 0)",
    )

    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ports", help="List detected PD42S1 USB serial ports")
    sub.add_parser("info", help="Print version, live telemetry, configuration, and homing settings")

    p_status = sub.add_parser("status", help="Show live motor telemetry")
    p_status.add_argument(
        "-w",
        "--watch",
        type=float,
        default=0.0,
        metavar="SEC",
        help="Poll continuously every SEC seconds (e.g. 0.2)",
    )

    sub.add_parser("enable", help="Enable motor holding torque")
    sub.add_parser("disable", help="Disable motor output (freewheel)")
    sub.add_parser("zero", help="Zero current position, error, and pulse count")
    sub.add_parser("clear", help="Clear fault/brake/stall/disabled status")
    sub.add_parser("unlock-stall", help="Clear stall protection flag")

    p_stop = sub.add_parser("stop", help="Smoothly decelerate motor to 0 RPM")
    p_stop.add_argument("--accel", type=int, default=100, help="Deceleration 0..200 (default: 100)")

    sub.add_parser("estop", help="Immediate hard brake stop (Command 0xFC)")

    p_speed = sub.add_parser("speed", help="Run continuously at target RPM (signed)")
    p_speed.add_argument("rpm", type=float, help="Target speed in RPM (-6000..6000)")
    p_speed.add_argument("--accel", type=int, default=50, help="Acceleration 0..200 (default: 50)")

    p_torque = sub.add_parser("torque", help="Run in torque mode at target current in mA (signed)")
    p_torque.add_argument("current_ma", type=int, help="Target current in mA (-3000..3000)")

    for name, help_text in (
        ("move-abs", "Move to an absolute position (counts or --deg)"),
        ("move-rel", "Move by a relative offset (counts or --deg)"),
    ):
        pm = sub.add_parser(name, help=help_text)
        group = pm.add_mutually_exclusive_group(required=True)
        group.add_argument("--counts", type=int, help=f"Position in counts ({COUNTS_PER_REV}/rev)")
        group.add_argument("--deg", type=float, help="Position in mechanical degrees")
        group.add_argument("--rev", type=float, help="Position in revolutions")
        pm.add_argument("--rpm", type=int, default=300, help="Move speed in RPM (default: 300)")
        pm.add_argument("--accel", type=int, default=50, help="Acceleration 0..200 (default: 50)")
        pm.add_argument("--wait", action="store_true", help="Wait until motor reaches target")
        pm.add_argument("--timeout", type=float, default=30.0, help="Wait timeout in seconds")

    p_mode = sub.add_parser("mode", help="Set driver work mode")
    p_mode.add_argument("work_mode", choices=sorted(_MODE_MAP.keys()))

    p_home = sub.add_parser("home", help="Trigger homing sequence")
    p_home.add_argument("homing_mode", choices=sorted(_HOMING_MAP.keys()), default="nearest", nargs="?")

    sub.add_parser("home-abort", help="Abort in-progress homing")
    sub.add_parser("save", help="Persist parameters to Flash/EEPROM")
    sub.add_parser("restart", help="Soft-reboot driver")
    sub.add_parser("calibrate", help="Run encoder auto-calibration (UNLOADED motor only!)")

    return parser


def _print_status_line(motor: PD42S1) -> None:
    st = motor.get_system_status()
    state = motor.get_motor_state()
    logical_pos = st.position - motor.zero_offset
    deg = st.output_position_degrees(motor.gear_ratio, motor.zero_offset)
    raw_part = f" [raw={st.position:+d}]" if motor.zero_offset != 0 else ""
    print(
        f"Vbus={st.bus_voltage_v:5.2f}V | "
        f"I={st.phase_current_ma:+5d}mA | "
        f"Speed={st.speed_rpm:+5d}RPM | "
        f"Pos={logical_pos:+9d} ({deg:+8.2f} deg){raw_part} | "
        f"Err={st.position_error:+5d} | "
        f"State={state.name} | "
        f"En={int(st.enabled)} InPos={int(st.in_position)} Stall={int(st.stalled)}"
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.cmd == "ports":
        ports = list_ports()
        if not ports:
            print("No PD42S1 USB serial ports detected.")
            return 1
        for p in ports:
            print(p)
        return 0

    try:
        with PD42S1(
            args.port,
            address=args.address,
            baudrate=args.baudrate,
            gear_ratio=args.gear_ratio,
            zero_offset=args.offset,
        ) as motor:
            if args.cmd == "info":
                ver = motor.get_version()
                st = motor.get_system_status()
                state = motor.get_motor_state()
                cfg = motor.get_config()
                homing = motor.get_homing_config()
                logical_pos = st.position - motor.zero_offset
                logical_target = st.target_position - motor.zero_offset
                out_deg = st.output_position_degrees(motor.gear_ratio, motor.zero_offset)
                print(f"Port:            {motor.port} (addr={motor.address})")
                print(f"Firmware / HW:   {ver.firmware} / {ver.hardware}")
                if motor.gear_ratio != 1.0:
                    print(
                        f"Gear Ratio:      1:{motor.gear_ratio:g} "
                        f"({motor.counts_per_rev:g} counts/output rev)"
                    )
                if motor.zero_offset != 0:
                    print(f"Zero Offset:     {motor.zero_offset} counts")
                print(f"Bus Voltage:     {st.bus_voltage_v:.2f} V")
                print(f"Phase Current:   {st.phase_current_ma} mA")
                print(
                    f"Motor Params:    R={st.resistance_ohm:.3f} Ohm, "
                    f"L={st.inductance_mh:.3f} mH, Flux={st.flux_mwb:.3f} mWb"
                )
                raw_suffix = f" [raw={st.position}]" if motor.zero_offset != 0 else ""
                print(
                    f"Position:        {logical_pos} counts ({out_deg:.2f} deg){raw_suffix}, "
                    f"Target={logical_target}, Error={st.position_error}"
                )
                print(f"Speed:           {st.speed_rpm} RPM")
                print(
                    f"Status:          {state.name} "
                    f"(enabled={st.enabled}, in_position={st.in_position}, stalled={st.stalled})"
                )
                print(
                    f"Config:          mode={cfg.work_mode.name}, microstep={cfg.microstep}, "
                    f"max_torque={cfg.max_torque_ma} mA, uart={cfg.uart_baudrate} bps, "
                    f"can={cfg.can_baudrate_kbps} kbps"
                )
                print(
                    f"Position PID:    P={cfg.position_pid.p}, I={cfg.position_pid.i}, D={cfg.position_pid.d}"
                )
                if cfg.speed_pid is not None:
                    print(
                        f"Speed PID:       P={cfg.speed_pid.p}, I={cfg.speed_pid.i}, D={cfg.speed_pid.d}"
                    )
                print(
                    f"Stall Prot:      enabled={cfg.stall_protection_enabled}, "
                    f"threshold={cfg.stall_current_ma} mA"
                )
                print(
                    f"Homing:          state={homing.state.name}, auto={homing.power_on_auto_home}, "
                    f"limit_I={homing.limit_current_ma} mA, timeout={homing.timeout_ms} ms"
                )

            elif args.cmd == "status":
                if args.watch > 0:
                    try:
                        while True:
                            _print_status_line(motor)
                            time.sleep(args.watch)
                    except KeyboardInterrupt:
                        pass
                else:
                    _print_status_line(motor)

            elif args.cmd == "enable":
                motor.enable()
                print("Motor enabled.")

            elif args.cmd == "disable":
                motor.disable()
                print("Motor disabled.")

            elif args.cmd == "zero":
                motor.zero_position()
                print("Position zeroed.")

            elif args.cmd == "clear":
                motor.clear_status()
                print("Status cleared.")

            elif args.cmd == "unlock-stall":
                motor.unlock_stall()
                print("Stall protection unlocked.")

            elif args.cmd == "stop":
                motor.stop(acceleration=args.accel)
                print("Motor stopped.")

            elif args.cmd == "estop":
                motor.emergency_stop()
                print("Emergency stop sent.")

            elif args.cmd == "speed":
                motor.set_speed(args.rpm, acceleration=args.accel)
                print(f"Speed set to {args.rpm} RPM (accel={args.accel}).")

            elif args.cmd == "torque":
                motor.set_torque(args.current_ma)
                print(f"Torque current set to {args.current_ma} mA.")

            elif args.cmd in ("move-abs", "move-rel"):
                if args.counts is not None:
                    counts = args.counts
                elif args.deg is not None:
                    counts = degrees_to_counts(args.deg, gear_ratio=motor.gear_ratio)
                else:
                    counts = revolutions_to_counts(args.rev, gear_ratio=motor.gear_ratio)

                out_deg = counts_to_degrees(counts, gear_ratio=motor.gear_ratio)
                if args.cmd == "move-abs":
                    motor.move_absolute(
                        counts,
                        speed_rpm=args.rpm,
                        acceleration=args.accel,
                        wait=args.wait,
                        timeout=args.timeout,
                    )
                    raw_info = (
                        f" [raw={counts + motor.zero_offset}]" if motor.zero_offset != 0 else ""
                    )
                    print(f"Moved to absolute {counts} counts ({out_deg:.2f} deg){raw_info}.")
                else:
                    motor.move_relative(
                        counts,
                        speed_rpm=args.rpm,
                        acceleration=args.accel,
                        wait=args.wait,
                        timeout=args.timeout,
                    )
                    print(f"Moved relative {counts:+d} counts ({out_deg:+.2f} deg).")

            elif args.cmd == "mode":
                mode = _MODE_MAP[args.work_mode]
                motor.set_work_mode(mode)
                print(f"Work mode set to {mode.name}.")

            elif args.cmd == "home":
                hm = _HOMING_MAP[args.homing_mode]
                motor.start_homing(hm)
                print(f"Started homing ({hm.name}).")

            elif args.cmd == "home-abort":
                motor.abort_homing()
                print("Homing aborted.")

            elif args.cmd == "save":
                motor.save_parameters()
                print("Parameters saved to Flash.")

            elif args.cmd == "restart":
                motor.restart()
                print("Driver restart command sent.")

            elif args.cmd == "calibrate":
                cal_state = motor.calibrate_encoder()
                print(f"Calibration result: {cal_state.name}")

    except (PD42S1Error, FileNotFoundError, ValueError, OSError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    return 0
