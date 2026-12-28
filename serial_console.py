"""Interactive serial console for the MeArm (keeps one COM port session open).

Opening the port resets the Arduino to 90 degrees.  After that, type single
commands here without reopening the port, for example:

    c0          open claw
    f68         set elbow servo
    r133        set shoulder servo
    b91.5       set base servo
    f60         lower elbow further (decrease f)
    status      query current target angles
    home        slow home: arm joints to 90 at 5 deg/s, then claw to 90
    quit        close the serial port

Usage:
    python serial_console.py --port COM4 --execute
"""

from __future__ import annotations

import argparse
import re
import sys

from arm_control import MeArmSerial

CHANNELS = {
    "b": "base",
    "r": "shoulder",
    "f": "elbow",
    "c": "claw",
}

JOINT_RE = re.compile(r"^([brfc])\s*(-?\d+(?:\.\d+)?)$")


def main() -> int:
    parser = argparse.ArgumentParser(description="Manual MeArm serial console")
    parser.add_argument("--port", help="COM port, e.g. COM4")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--execute", action="store_true", help="Open the serial port and accept commands")
    args = parser.parse_args()

    if not args.execute:
        print("DRY RUN: no serial port opened.")
        print("Use: python serial_console.py --port COM4 --execute")
        return 0
    if not args.port:
        print("ERROR: --execute requires --port COM4", file=sys.stderr)
        return 2

    print("Opening serial port; Arduino will reset all joints to 90 degrees.")
    arm = MeArmSerial(args.port, args.baud)
    print("Ready. Commands: b/r/f/c + angle, home, status, help, quit")
    print("Example: c0, f68, r133, b91.5, f60")
    try:
        while True:
            try:
                line = input("arm> ").strip()
            except EOFError:
                break
            if not line:
                continue
            command = line.lower()

            if command in ("quit", "exit", "q"):
                break
            if command in ("help", "h"):
                print("b/r/f/c + angle  move one joint and wait for OK")
                print("home              arm joints to 90 at 5 deg/s, then claw to 90")
                print("status            query current angles")
                print("quit              close the serial port")
                continue
            if command in ("status", "?"):
                try:
                    print(arm.query_status())
                except Exception as exc:
                    print("ERROR:", exc)
                continue

            if command == "home":
                print("Sending home (slow, all joints 90 deg); waiting for OK ...", flush=True)
                try:
                    for response in arm.return_home_slow():
                        print(response)
                except Exception as exc:
                    print("ERROR:", exc)
                    if isinstance(exc, TimeoutError):
                        break
                continue

            match = JOINT_RE.fullmatch(command)
            if not match:
                print("Unknown command. Use e.g. f60, r133, b91.5, c0, status, quit")
                continue

            letter, raw_angle = match.groups()
            angle = float(raw_angle)
            print(f"Sending {letter}{angle:g}; waiting for OK ...", flush=True)
            try:
                lines = arm.send_joint(CHANNELS[letter], angle)
            except Exception as exc:
                print("ERROR:", exc)
                # A timeout means the Arduino reset/lost sync; stop instead of
                # sending more commands into an unknown state.
                if isinstance(exc, TimeoutError):
                    break
                continue

            for response in lines:
                print(response)
    except KeyboardInterrupt:
        print("\nStopped by Ctrl+C.")
    finally:
        arm.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
