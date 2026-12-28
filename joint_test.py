"""Send one MeArm joint in small steps to check direction and safe travel.

The Arduino firmware accepts commands such as ``b90``, ``r90``, ``f90`` and
``c90``, reports progress, and answers ``OK`` after the move.  This tool sends
one small step at a time and waits for that acknowledgement.

Run without ``--execute`` first to print the planned targets.  Confirmed
directions belong in ``mearm_ik.ServoCalibration``, not in guesses.
"""

from __future__ import annotations

import argparse
import sys

from arm_control import MeArmSerial, clamp_servo

JOINT_NAMES = {
    "b": "base",
    "r": "shoulder",
    "f": "elbow",
    "c": "claw",
}


def main() -> int:
    parser = argparse.ArgumentParser(description="Test one MeArm joint in small steps")
    parser.add_argument("--port", help="COM port, e.g. COM3")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--joint", choices=["b", "r", "f", "c"], default="b")
    parser.add_argument("--start", type=float, default=90.0)
    parser.add_argument("--end", type=float, help="Ramp from --start to --end, e.g. 60 to 42")
    parser.add_argument("--step", type=float, default=-10.0, help="Step in degrees, e.g. -2 or 5")
    parser.add_argument("--steps", type=int, default=2)
    parser.add_argument("--execute", action="store_true", help="Actually send commands")
    args = parser.parse_args()

    if abs(args.step) < 1.0 or abs(args.step) > 20.0:
        print("ERROR: --step must be between 1 and 20 degrees in magnitude", file=sys.stderr)
        return 2

    if args.end is not None:
        if (args.end - args.start) * args.step <= 0:
            print("ERROR: --step sign must point from --start toward --end", file=sys.stderr)
            return 2
        targets = []
        value = args.start
        while abs(value - args.end) > 1e-9:
            value = value + args.step
            if args.step > 0:
                value = min(value, args.end)
            else:
                value = max(value, args.end)
            targets.append(clamp_servo(value))
    else:
        targets = [clamp_servo(args.start + args.step * i) for i in range(1, args.steps + 1)]
    print(f"joint={JOINT_NAMES[args.joint]} ({args.joint}), start={args.start:.0f}, targets={targets}")

    if not args.execute:
        for target in targets:
            print(f"DRY RUN: would send {args.joint}{target:.0f}")
        print("Run with --port COMx --execute after clearing the arm.")
        return 0

    if not args.port:
        print("ERROR: --execute requires --port", file=sys.stderr)
        return 2

    arm = MeArmSerial(args.port, args.baud)
    try:
        # The firmware boots at 90 degrees.  Move to a non-default start angle
        # explicitly, and wait for OK, before starting the ramp.
        if abs(args.start - 90.0) > 0.5:
            print(f"Moving {JOINT_NAMES[args.joint]} to start angle {args.start:g} ...", flush=True)
            arm.send_joint(JOINT_NAMES[args.joint], args.start)
        for target in targets:
            print(f"Sending {args.joint}{target:.0f} (firmware speed, waiting for OK)...", flush=True)
            lines = arm.send_joint(JOINT_NAMES[args.joint], target, wait=True)
            for line in lines:
                print(f"  Arduino: {line}")

        print("\nRecord the observed direction (e.g. b+: CCW / CW) and the safe range.")
    finally:
        arm.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
