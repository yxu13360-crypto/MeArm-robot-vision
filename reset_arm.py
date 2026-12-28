"""Send the MeArm back to the firmware startup pose (all four joints 90 deg).

Usage:
    python reset_arm.py --port COM3
    python reset_arm.py --port COM3 --execute

Without --execute it only prints the commands.
"""

from __future__ import annotations

import argparse
import sys

from arm_control import MeArmSerial


def main() -> int:
    parser = argparse.ArgumentParser(description="Reset MeArm to all joints 90 degrees")
    parser.add_argument("--port", help="COM port, e.g. COM3")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--angle", type=float, default=90.0, help="Reset angle (default 90)")
    parser.add_argument("--execute", action="store_true", help="Actually send commands")
    args = parser.parse_args()
    if args.execute and not args.port:
        print("ERROR: --execute requires --port; add --port COM3", file=sys.stderr)
        return 2

    angle = round(args.angle)
    print(f"Reset target: b{angle}, r{angle}, f{angle}, c{angle}")

    if not args.execute:
        for letter in ("b", "r", "f", "c"):
            print(f"DRY RUN: would send {letter}{angle}")
        return 0

    arm = MeArmSerial(args.port, args.baud)
    try:
        # Move in this order: lift/lower arm first, then base, then claw.
        for joint in ("shoulder", "elbow", "base", "claw"):
            arm.send_joint(joint, angle)
        print("Reset commands sent.")
    finally:
        arm.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
