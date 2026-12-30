"""Example: continuously sweep the wheel between -90° and +90°.

Usage:
    uv run python examples/sweep_90.py
    uv run python examples/sweep_90.py --gear-ratio 4 --offset 27308 --rpm 200 --pause 0.5
    uv run python examples/sweep_90.py --cycles 5
"""

from __future__ import annotations

import argparse
import time

from alientek_pd42s1 import DEFAULT_ADDRESS, DEFAULT_BAUDRATE, PD42S1


def main() -> None:
    parser = argparse.ArgumentParser(description="Loop moving the PD42S1 between -90 and +90 degrees.")
    parser.add_argument("-p", "--port", default=None, help="Serial port (auto-detected if omitted)")
    parser.add_argument("-a", "--address", type=int, default=DEFAULT_ADDRESS, help="Slave address (default: 1)")
    parser.add_argument("-b", "--baudrate", type=int, default=DEFAULT_BAUDRATE, help="Baudrate (default: 115200)")
    parser.add_argument("-g", "--gear-ratio", type=float, default=4.0, help="Gear ratio (default: 4.0)")
    parser.add_argument("-o", "--offset", type=int, default=27308, help="Zero offset in raw counts (default: 27308)")
    parser.add_argument("--min-deg", type=float, default=-90.0, help="Lower angle in degrees (default: -90)")
    parser.add_argument("--max-deg", type=float, default=90.0, help="Upper angle in degrees (default: 90)")
    parser.add_argument("--rpm", type=int, default=300, help="Motor speed in RPM (default: 300)")
    parser.add_argument("--accel", type=int, default=50, help="Acceleration 0..200 (default: 50)")
    parser.add_argument("--pause", type=float, default=0.5, help="Pause in seconds at each end (default: 0.5)")
    parser.add_argument("--cycles", type=int, default=0, help="Number of cycles (0 = infinite until Ctrl+C)")
    args = parser.parse_args()

    with PD42S1(
        args.port,
        address=args.address,
        baudrate=args.baudrate,
        gear_ratio=args.gear_ratio,
        zero_offset=args.offset,
    ) as motor:
        print(
            f"Connected to {motor.port} | gear_ratio=1:{motor.gear_ratio:g} | "
            f"zero_offset={motor.zero_offset}"
        )
        print(
            f"Sweeping {args.min_deg:+.1f}° <-> {args.max_deg:+.1f}° "
            f"at {args.rpm} RPM (accel={args.accel}, pause={args.pause}s). Press Ctrl+C to stop."
        )
        motor.enable()

        cycle = 0
        try:
            while args.cycles == 0 or cycle < args.cycles:
                cycle += 1
                for target_deg in (args.min_deg, args.max_deg):
                    motor.move_absolute_degrees(
                        target_deg,
                        speed_rpm=args.rpm,
                        acceleration=args.accel,
                        wait=True,
                    )
                    pos_deg = motor.get_position_degrees()
                    raw_pos = motor.get_raw_position()
                    print(
                        f"[cycle {cycle}] target={target_deg:+6.1f}° | "
                        f"actual={pos_deg:+6.2f}° [raw={raw_pos}]"
                    )
                    if args.pause > 0:
                        time.sleep(args.pause)
        except KeyboardInterrupt:
            print("\nStopping — returning to 0°...")
            motor.move_absolute_degrees(0.0, speed_rpm=args.rpm, acceleration=args.accel, wait=True)
            print(f"Stopped at {motor.get_position_degrees():+.2f}° [raw={motor.get_raw_position()}].")


if __name__ == "__main__":
    main()
