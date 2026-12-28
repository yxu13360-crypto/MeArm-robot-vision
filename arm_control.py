"""PC-side MeArm IK utility and USB-serial controller.

The Arduino sketch is expected to accept newline-terminated commands:
    b90    base servo
    r90    rear arm / shoulder servo
    f90    front arm / elbow servo
    c90    claw servo

Baud rate: 9600.  The firmware moves the base at 5 deg/s and the shoulder and
elbow at 10 deg/s, then replies "OK" after the movement finishes; this
controller waits for that ACK (with a generous timeout).  If the firmware
replies "ERR ...", the command is rejected.

By default this program only prints what it WOULD send.  Add --execute --port
COMx to actually move the arm.  Start with the arm clear of the table and test
one joint at a time before running a pick.
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from mearm_ik import (
    DEFAULT_BASE_X_MM,
    DEFAULT_BASE_Y_MM,
    DEFAULT_HEADING_DEG,
    SERVO_COMMAND_LETTER,
    IKSolution,
    MeArmGeometry,
    ServoCalibration,
    ServoLimits,
    paper_to_robot,
    servos_in_range,
    servos_within_limits,
    solve_paper_ik,
)

# Conservative speed used only to estimate the ACK timeout; shoulder/elbow
# now move faster (10 deg/s), so this leaves a larger safety margin.
SPEED_DEG_PER_SEC = 5.0
HOME_SPEED_DEG_PER_SEC = 5.0
HOME_ANGLE = 90.0
ACK_MARGIN_SEC = 5.0
# PC-side fallback for older firmware without the ``home`` command.
FALLBACK_HOME_STEP_DEG = 2.0
FALLBACK_ARM_EXTRA_DELAY_SEC = 0.2


def clamp_servo(value: float) -> float:
    return max(0.0, min(180.0, float(value)))


def parse_status_angles(status: str) -> dict[str, float]:
    """Parse ``status b=90.0 r=90.0 f=90.0 c=90.0`` into joint angles."""
    prefixes = {"b=": "base", "r=": "shoulder", "f=": "elbow", "c=": "claw"}
    parsed: dict[str, float] = {}
    for part in status.split():
        for prefix, joint in prefixes.items():
            if part.startswith(prefix):
                try:
                    parsed[joint] = float(part[len(prefix):])
                except ValueError:
                    pass
    return parsed


class MeArmSerial:
    def __init__(
        self,
        port: str,
        baud: int = 9600,
        initial_angle: float = 90.0,
        speed_deg_per_sec: float = SPEED_DEG_PER_SEC,
    ) -> None:
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("pyserial is not installed; run pip install pyserial") from exc

        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.speed_deg_per_sec = float(speed_deg_per_sec)
        # Opening the port usually resets the Arduino; wait for setup().
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.current = {
            "base": initial_angle,
            "shoulder": initial_angle,
            "elbow": initial_angle,
            "claw": initial_angle,
        }

    def close(self) -> None:
        self.ser.close()

    def query_status(self, timeout: float = 1.5) -> str:
        """Read the firmware's last target angles without sending motion."""
        self.ser.reset_input_buffer()
        self.ser.write(b"status\n")
        self.ser.flush()
        deadline = time.time() + timeout
        while time.time() < deadline:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if line.startswith("status "):
                return line
        raise TimeoutError("Arduino did not return a status line")

    def send_joint(
        self,
        joint: str,
        angle: float,
        wait: bool = True,
        timeout: float | None = None,
    ) -> list[str]:
        """Send one joint command; wait for OK and return Arduino debug lines.

        The firmware prints debug text and finally ``OK`` after the movement.
        A timeout or ``ERR`` raises instead of continuing blindly.
        """
        if joint not in SERVO_COMMAND_LETTER:
            raise ValueError(f"unknown joint: {joint}")
        target = round(clamp_servo(angle))
        command = f"{SERVO_COMMAND_LETTER[joint]}{target}\n"
        self.ser.write(command.encode("ascii"))
        self.ser.flush()

        if not wait:
            self.current[joint] = float(target)
            return []

        due = abs(target - self.current[joint]) / self.speed_deg_per_sec
        deadline = time.time() + (timeout if timeout is not None else due + ACK_MARGIN_SEC)
        lines: list[str] = []
        acknowledged = False
        while time.time() < deadline:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if not line:
                continue
            lines.append(line)
            if line == "OK":
                acknowledged = True
                break
            if line.startswith("ERR"):
                raise RuntimeError(f"Arduino rejected command: {line}")

        if not acknowledged:
            raise TimeoutError(
                f"No OK from Arduino for {command.strip()!r} within "
                f"{deadline - time.time() + 0:.1f}s; last lines: {lines[-3:]}"
            )

        self.current[joint] = float(target)
        return lines

    def return_home_slow(self, timeout: float | None = None) -> list[str]:
        """Ask the firmware to move all four joints to 90 deg at 5 deg/s.

        The firmware's ``home`` command is separate from ``reset`` and is
        intentionally slow.  It moves the three arm joints together first,
        then closes the empty claw only after they reach home; ``OK`` is
        printed when all joints arrive.
        If the board still runs an older sketch without ``home``, fall back to
        small b/r/f/c steps timed to stay at or below 5 deg/s.
        """
        self.ser.reset_input_buffer()
        self.ser.write(b"home\n")
        self.ser.flush()

        max_delta = max(
            abs(HOME_ANGLE - float(self.current[joint]))
            for joint in ("base", "shoulder", "elbow")
        )
        due = max_delta / HOME_SPEED_DEG_PER_SEC
        deadline = time.time() + (timeout if timeout is not None else due + ACK_MARGIN_SEC)
        lines: list[str] = []
        acknowledged = False
        while time.time() < deadline:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if not line:
                continue
            lines.append(line)
            if line == "OK":
                acknowledged = True
                break
            if line.startswith("ERR"):
                if "unknown joint: h" in line:
                    return self._fallback_home_slow()
                raise RuntimeError(f"Arduino rejected home command: {line}")

        if not acknowledged:
            raise TimeoutError(
                f"No OK from Arduino for 'home' within "
                f"{deadline - time.time() + 0:.1f}s; last lines: {lines[-3:]}"
            )

        self.current = {
            "base": HOME_ANGLE,
            "shoulder": HOME_ANGLE,
            "elbow": HOME_ANGLE,
            "claw": HOME_ANGLE,
        }
        return lines

    def _fallback_home_slow(self) -> list[str]:
        """Slowly home using b/r/f/c commands supported by older firmware.

        The normal ``home`` command in current firmware moves all three arm
        joints together at 5 deg/s.  For an older sketch, step each arm joint
        in small increments and add a pause after shoulder/elbow steps so the
        fallback is never faster than 5 deg/s.
        """
        print(
            "WARNING: board firmware has no 'home' command; using slow PC-side homing fallback. "
            "Flash the current firmware to use the built-in slow home command.",
            flush=True,
        )
        status = self.query_status()
        parsed = parse_status_angles(status)
        missing = [j for j in ("base", "shoulder", "elbow") if j not in parsed]
        if missing:
            raise RuntimeError(f"Could not parse current angles from status: {status!r}")
        self.current.update(parsed)

        lines: list[str] = []
        # Move the arm joints one at a time, then close the empty claw last.
        for joint in ("shoulder", "elbow", "base"):
            start = float(self.current[joint])
            delta = HOME_ANGLE - start
            if abs(delta) < 1e-9:
                continue
            steps = max(1, int(math.ceil(abs(delta) / FALLBACK_HOME_STEP_DEG)))
            for index in range(1, steps + 1):
                target = HOME_ANGLE if index == steps else start + delta * index / steps
                lines.extend(self.send_joint(joint, target))
                if joint in ("shoulder", "elbow"):
                    time.sleep(FALLBACK_ARM_EXTRA_DELAY_SEC)
        lines.extend(self.send_joint("claw", HOME_ANGLE))

        self.current = {
            "base": HOME_ANGLE,
            "shoulder": HOME_ANGLE,
            "elbow": HOME_ANGLE,
            "claw": HOME_ANGLE,
        }
        return lines

    def move_to_servos(
        self,
        servos: dict[str, float],
        claw: float | None = None,
        order: tuple[str, ...] = ("base", "shoulder", "elbow"),
    ) -> None:
        # Base first, then shoulder/elbow.  This is simple and safe when the
        # arm is starting from a raised pose, but it is not a coordinated path.
        for joint in order:
            self.send_joint(joint, servos[joint])
        if claw is not None:
            self.send_joint("claw", claw)


def print_solution(
    xp: float,
    yp: float,
    z: float,
    geometry: MeArmGeometry,
    calibration: ServoCalibration,
) -> tuple[IKSolution, dict[str, float] | None]:
    xr, yr, zr = paper_to_robot(
        xp, yp, z, DEFAULT_BASE_X_MM, DEFAULT_BASE_Y_MM, DEFAULT_HEADING_DEG
    )
    solution, servos = solve_paper_ik(
        xp,
        yp,
        z,
        geometry=geometry,
        calibration=calibration,
    )
    print(f"paper  : X={xp:.1f}, Y={yp:.1f}, Z={z:.1f} mm")
    print(
        f"robot  : X={xr:.1f}, Y={yr:.1f}, Z={zr:.1f} mm "
        f"(base at paper {DEFAULT_BASE_X_MM:.0f},{DEFAULT_BASE_Y_MM:.0f})"
    )
    if not solution.reachable:
        print(f"IK     : UNREACHABLE - {solution.reason}")
        return solution, None

    base_deg, shoulder_deg, elbow_deg = solution.geometric_deg() or (0, 0, 0)
    print(f"joints : base={base_deg:.1f}, shoulder={shoulder_deg:.1f}, elbow={elbow_deg:.1f} deg")
    assert servos is not None
    print(
        "servos : "
        + ", ".join(f"{joint}={value:.1f}" for joint, value in servos.items())
        + f", claw_open={calibration.claw_open:.0f}, claw_close={calibration.claw_close:.0f}"
    )
    if not servos_in_range(servos):
        print("WARNING: at least one servo angle is outside 0..180 deg.")
    elif not servos_within_limits(servos, limits=ServoLimits()):
        print("WARNING: at least one servo angle is outside the software limits.")
    return solution, servos


def main() -> int:
    parser = argparse.ArgumentParser(description="MeArm IK calculation and serial control")
    parser.add_argument("--list-ports", action="store_true", help="List serial ports and exit")
    parser.add_argument("--port", help="Serial port, e.g. COM3")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--execute", action="store_true", help="Actually open the port and move")
    parser.add_argument("--paper", nargs=3, type=float, metavar=("X", "Y", "Z"), help="Paper target in mm")
    parser.add_argument("--joint", choices=["b", "r", "f", "c"], help="Send a raw joint command")
    parser.add_argument("--angle", type=float, help="Servo angle for --joint")
    parser.add_argument("--open", action="store_true", help="Open the claw")
    parser.add_argument("--close", action="store_true", help="Close the claw")
    args = parser.parse_args()

    if args.list_ports:
        try:
            from serial.tools import list_ports
        except ImportError:
            print("pyserial is not installed.", file=sys.stderr)
            return 1
        ports = list(list_ports.comports())
        if not ports:
            print("No serial ports found.")
        for port in ports:
            print(f"{port.device}: {port.description}")
        return 0

    if args.execute and not args.port:
        print("ERROR: --execute requires --port", file=sys.stderr)
        return 2

    geometry = MeArmGeometry()
    calibration = ServoCalibration()
    arm: MeArmSerial | None = None

    if args.paper is None and args.joint is None and not args.open and not args.close:
        parser.print_help()
        return 0

    try:
        if args.execute and args.port:
            arm = MeArmSerial(args.port, args.baud)

        if args.open or args.close:
            if args.open and args.close:
                print("ERROR: use only one of --open or --close", file=sys.stderr)
                return 2
            target = calibration.claw_open if args.open else calibration.claw_close
            if arm:
                arm.send_joint("claw", target)
                print(f"claw -> {target:.0f}")
            else:
                print(f"DRY RUN: would send c{target:.0f}")

        if args.joint:
            if args.angle is None:
                print("ERROR: --joint requires --angle", file=sys.stderr)
                return 2
            target = clamp_servo(args.angle)
            if target != args.angle:
                print(f"WARNING: clamped {args.angle} to {target}")
            if arm:
                arm.send_joint(
                    {"b": "base", "r": "shoulder", "f": "elbow", "c": "claw"}[args.joint],
                    target,
                )
                print(f"{args.joint} -> {target:.0f}")
            else:
                print(f"DRY RUN: would send {args.joint}{target:.0f}")

        if args.paper:
            xp, yp, z = args.paper
            solution, servos = print_solution(xp, yp, z, geometry, calibration)
            if not solution.reachable or servos is None:
                return 1
            if not servos_in_range(servos):
                print("Not sending: servo angles outside 0..180. Calibrate ServoCalibration first.")
                return 1
            if not servos_within_limits(servos, limits=ServoLimits()):
                print("Not sending: servo angles outside the conservative software limits.")
                return 1
            if arm:
                arm.move_to_servos(servos)
                print("Sent arm joints.")
            else:
                print("DRY RUN: no serial port opened.")
    finally:
        if arm is not None:
            arm.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
