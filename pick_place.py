"""End-to-end pick-and-place for the vision + MeArm setup.

Flow:
    camera + ArUco + colour detection
      -> chosen cube's paper coordinate
      -> paper-to-robot + MeArm IK
      -> serial commands to the Arduino
      -> slow return home to all joints 90 deg

``--order red blue green`` can repeat the cycle for several colours in one
command.  Another colour can be picked once the previous cycle has returned
home.  ``--stack COLOR`` finds two cubes of that colour, picks the one with
the larger paper X and places it on the one with the smaller paper X.

The arm geometry and servo mapping are in mearm_ik.py.  Run without --execute
first to inspect the generated waypoints.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass, replace
from pathlib import Path

import cv2
import numpy as np

from aruco_calibration import PAPER_SIZE_MM, ArucoCalibrator, ArucoState
from camera_config import CAMERA_SOURCE
from camera_test import LatestFrameCamera, parse_source
from color_detect import annotate, detect_objects, filter_by_paper
from mearm_ik import (
    DEFAULT_BASE_X_MM,
    DEFAULT_BASE_Y_MM,
    MeArmGeometry,
    ServoCalibration,
    ServoLimits,
    solve_paper_ik,
    servos_in_range,
    servos_within_limits,
)

WINDOW = "robot-vision pick and place"

# Largest all-valid tabletop rectangle for the current model:
# H0=50, a2=c+a1-90 deg (from downward vertical), f=15+a2, elbow 10..120,
# shoulder 45..180, base 10..170, 10 mm side approach, pre-grasp Z=30.
# Every build_plan waypoint (including all three bins) passes at a 0.5 mm
# grid inside it.
WORK_X_MIN = 36.0
WORK_X_MAX = 244.0
WORK_Y_MIN = 32.0
WORK_Y_MAX = 83.0

# Paper coordinates of the drop zones; Z is height above the table.
# The release is kept at the current bin heights that passed the f>=10 limit.
BIN_POSITIONS: dict[str, tuple[float, float, float]] = {
    "red": (310.0, 150.0, 55.0),
    "green": (-40.0, 180.0, 55.0),
    "blue": (-40.0, 110.0, 40.0),
}

# Side approach: pre-grasp is 30 mm above the table and 10 mm closer to the
# base; the arm then extends radially and down to the cube at Z=10 mm.
Z_GRASP = 10.0
Z_PRE_GRASP = 30.0
SIDE_APPROACH_BACKOFF_MM = 10.0
SIDE_EXTENSION_STEPS = 10
Z_LIFT = 30.0
Z_LIFT_HIGH = 80.0
Z_BIN_APPROACH = 55.0
MIN_CUBE_AREA = 700.0  # filters out small coloured shadows/reflections

# Same-colour stacking: pick the cube with larger paper X, place it on the
# one with smaller paper X.  The lifted cube's centre is at Z=50 while
# transferring; it is lowered to Z=30 (one 20 mm cube height above the table)
# when placed on the lower cube.
CUBE_HEIGHT_MM = 20.0
STACK_LIFT_Z = 50.0
STACK_PLACE_Z = Z_GRASP + CUBE_HEIGHT_MM
# Split the horizontal transfer into small Cartesian steps at Z=50 so that
# sequential joint moves cannot dip far below the requested lift height.
STACK_TRANSFER_STEPS = 30

# The firmware writes the claw directly and returns OK before the jaws have
# physically reached the target.  Wait before moving the arm away.
CLAW_CLOSE_SETTLE_S = 0.8
CLAW_OPEN_SETTLE_S = 0.5

# A small offset can be used later to compensate for top-face/parallax error.
GRASP_OFFSET_X = 0.0
GRASP_OFFSET_Y = 0.0

SNAPSHOT_DIR = Path(__file__).resolve().parent / "snapshots"


def log(message: str) -> None:
    print(f"{time.strftime('%H:%M:%S')} {message}", flush=True)


@dataclass
class PickPlan:
    object_class: str
    target_x: float
    target_y: float
    waypoints: list[tuple[str, float, float, float, dict[str, float]]]
    claw_open: float
    claw_grasp: float
    mode: str = "pick_place"
    destination_x: float | None = None
    destination_y: float | None = None


def choose_candidate(
    frame,
    h,
    class_filter: str | None,
) -> tuple[tuple[str, float, float] | None, list[dict]]:
    detections, _ = detect_objects(frame, MIN_CUBE_AREA, 300000.0)
    detections = filter_by_paper(detections, h, PAPER_SIZE_MM)
    candidates: list[tuple[float, float, float, str]] = []
    for det in detections:
        if class_filter and det["class"] != class_filter:
            continue
        cx, cy = det["center"]
        p = h @ np.array([cx, cy, 1.0])
        xp, yp = float(p[0] / p[2]), float(p[1] / p[2])
        if not (WORK_X_MIN <= xp <= WORK_X_MAX and WORK_Y_MIN <= yp <= WORK_Y_MAX):
            continue
        # Prefer the cube closest to the arm base: less reach, less chance of
        # hitting the far edge of the workspace.
        distance = math.hypot(xp - DEFAULT_BASE_X_MM, yp - DEFAULT_BASE_Y_MM)
        candidates.append((distance, xp, yp, det["class"]))
    if not candidates:
        return None, detections
    candidates.sort(key=lambda item: item[0])
    _, xp, yp, cls = candidates[0]
    return (cls, xp, yp), detections


def describe_outside_candidates(
    h,
    detections: list[dict],
    class_filter: str | None = None,
) -> str:
    """Describe coloured cubes that were detected but fall outside WORK_*."""
    parts: list[str] = []
    for det in detections:
        if class_filter and det["class"] != class_filter:
            continue
        cx, cy = det["center"]
        p = h @ np.array([cx, cy, 1.0])
        xp, yp = float(p[0] / p[2]), float(p[1] / p[2])
        if WORK_X_MIN <= xp <= WORK_X_MAX and WORK_Y_MIN <= yp <= WORK_Y_MAX:
            continue
        parts.append(f"{det['class']} at ({xp:.1f},{yp:.1f})")
    return ", ".join(parts)


def build_plan(
    object_class: str,
    xp: float,
    yp: float,
    geometry: MeArmGeometry,
    calibration: ServoCalibration,
) -> PickPlan:
    gx = xp + GRASP_OFFSET_X
    gy = yp + GRASP_OFFSET_Y

    if object_class not in BIN_POSITIONS:
        raise ValueError(f"No bin configured for class {object_class!r}")
    if not (0.0 <= calibration.claw_open <= calibration.claw_grasp <= calibration.claw_close <= 120.0):
        raise ValueError(
            "Claw angles must satisfy 0 <= open <= grasp <= close <= 120; "
            f"got open={calibration.claw_open}, grasp={calibration.claw_grasp}, close={calibration.claw_close}"
        )
    bx, by, bz_drop = BIN_POSITIONS[object_class]

    dx = gx - DEFAULT_BASE_X_MM
    dy = gy - DEFAULT_BASE_Y_MM
    base_distance = math.hypot(dx, dy)
    if base_distance <= SIDE_APPROACH_BACKOFF_MM:
        raise ValueError(
            f"grasp target ({gx:.1f},{gy:.1f}) is too close to the base for a "
            f"{SIDE_APPROACH_BACKOFF_MM:.0f} mm side approach"
        )
    ux, uy = dx / base_distance, dy / base_distance
    pre_x = gx - SIDE_APPROACH_BACKOFF_MM * ux
    pre_y = gy - SIDE_APPROACH_BACKOFF_MM * uy

    targets = [
        ("pre_grasp", pre_x, pre_y, Z_PRE_GRASP),
    ]
    # Small intermediate radial steps at constant height avoid the
    # shoulder-first / elbow-last vertical drop of a single big move.
    for i in range(1, SIDE_EXTENSION_STEPS):
        s = i / SIDE_EXTENSION_STEPS
        targets.append(
            (f"extend_{i:02d}", pre_x + (gx - pre_x) * s, pre_y + (gy - pre_y) * s, Z_GRASP)
        )
    targets += [
        ("grasp", gx, gy, Z_GRASP),
        ("lift", gx, gy, Z_LIFT),
        ("lift_high", gx, gy, Z_LIFT_HIGH),
        ("bin_approach", bx, by, Z_BIN_APPROACH),
        ("bin_drop", bx, by, bz_drop),
        ("bin_retreat", bx, by, Z_BIN_APPROACH),
    ]

    waypoints: list[tuple[str, float, float, float, dict[str, float]]] = []
    for name, x, y, z in targets:
        solution, servos = solve_paper_ik(
            x,
            y,
            z,
            geometry=geometry,
            calibration=calibration,
        )
        if not solution.reachable or servos is None:
            raise ValueError(f"{name} at paper ({x:.1f},{y:.1f},{z:.1f}) unreachable: {solution.reason}")
        if not servos_in_range(servos):
            raise ValueError(
                f"{name} at paper ({x:.1f},{y:.1f},{z:.1f}) gives servo angles outside 0..180: {servos}"
            )
        if not servos_within_limits(servos, limits=ServoLimits()):
            raise ValueError(
                f"{name} at paper ({x:.1f},{y:.1f},{z:.1f}) is outside the conservative joint limits: {servos}"
            )
        waypoints.append((name, x, y, z, servos))

    return PickPlan(
        object_class=object_class,
        target_x=xp,
        target_y=yp,
        waypoints=waypoints,
        claw_open=calibration.claw_open,
        claw_grasp=calibration.claw_grasp,
    )


def build_stack_plan(
    object_class: str,
    source_x: float,
    source_y: float,
    destination_x: float,
    destination_y: float,
    geometry: MeArmGeometry,
    calibration: ServoCalibration,
) -> PickPlan:
    """Stack the larger-X cube of a colour onto the smaller-X cube."""
    if object_class not in BIN_POSITIONS:
        raise ValueError(f"Unknown cube colour for stacking: {object_class!r}")
    if not (0.0 <= calibration.claw_open <= calibration.claw_grasp <= calibration.claw_close <= 120.0):
        raise ValueError(
            "Claw angles must satisfy 0 <= open <= grasp <= close <= 120; "
            f"got open={calibration.claw_open}, grasp={calibration.claw_grasp}, close={calibration.claw_close}"
        )

    gx = source_x + GRASP_OFFSET_X
    gy = source_y + GRASP_OFFSET_Y
    tx = destination_x + GRASP_OFFSET_X
    ty = destination_y + GRASP_OFFSET_Y

    dx = gx - DEFAULT_BASE_X_MM
    dy = gy - DEFAULT_BASE_Y_MM
    base_distance = math.hypot(dx, dy)
    if base_distance <= SIDE_APPROACH_BACKOFF_MM:
        raise ValueError(
            f"stack source ({gx:.1f},{gy:.1f}) is too close to the base for a "
            f"{SIDE_APPROACH_BACKOFF_MM:.0f} mm side approach"
        )
    ux, uy = dx / base_distance, dy / base_distance
    pre_x = gx - SIDE_APPROACH_BACKOFF_MM * ux
    pre_y = gy - SIDE_APPROACH_BACKOFF_MM * uy

    targets = [
        ("pre_grasp", pre_x, pre_y, Z_PRE_GRASP),
    ]
    for i in range(1, SIDE_EXTENSION_STEPS):
        s = i / SIDE_EXTENSION_STEPS
        targets.append(
            (f"extend_{i:02d}", pre_x + (gx - pre_x) * s, pre_y + (gy - pre_y) * s, Z_GRASP)
        )
    targets += [
        ("grasp", gx, gy, Z_GRASP),
        ("lift", gx, gy, Z_LIFT),
        ("lift_high", gx, gy, STACK_LIFT_Z),
    ]
    for i in range(1, STACK_TRANSFER_STEPS):
        s = i / STACK_TRANSFER_STEPS
        targets.append(
            (
                f"stack_move_{i:02d}",
                gx + (tx - gx) * s,
                gy + (ty - gy) * s,
                STACK_LIFT_Z,
            )
        )
    targets += [
        ("stack_approach", tx, ty, STACK_LIFT_Z),
        ("stack_place", tx, ty, STACK_PLACE_Z),
        ("stack_retreat", tx, ty, STACK_LIFT_Z),
    ]

    waypoints: list[tuple[str, float, float, float, dict[str, float]]] = []
    for name, x, y, z in targets:
        solution, servos = solve_paper_ik(
            x,
            y,
            z,
            geometry=geometry,
            calibration=calibration,
        )
        if not solution.reachable or servos is None:
            raise ValueError(f"{name} at paper ({x:.1f},{y:.1f},{z:.1f}) unreachable: {solution.reason}")
        if not servos_in_range(servos):
            raise ValueError(
                f"{name} at paper ({x:.1f},{y:.1f},{z:.1f}) gives servo angles outside 0..180: {servos}"
            )
        if not servos_within_limits(servos, limits=ServoLimits()):
            raise ValueError(
                f"{name} at paper ({x:.1f},{y:.1f},{z:.1f}) is outside the conservative joint limits: {servos}"
            )
        waypoints.append((name, x, y, z, servos))

    return PickPlan(
        object_class=object_class,
        target_x=source_x,
        target_y=source_y,
        waypoints=waypoints,
        claw_open=calibration.claw_open,
        claw_grasp=calibration.claw_grasp,
        mode="stack",
        destination_x=destination_x,
        destination_y=destination_y,
    )


def print_plan(plan: PickPlan) -> None:
    if plan.mode == "stack" and plan.destination_x is not None and plan.destination_y is not None:
        print(
            f"\nStack {plan.object_class}: pick larger-X cube at paper "
            f"({plan.target_x:.1f}, {plan.target_y:.1f})  ->  place on smaller-X cube at "
            f"({plan.destination_x:.1f}, {plan.destination_y:.1f})"
        )
    else:
        print(f"\nSelected: {plan.object_class} at paper ({plan.target_x:.1f}, {plan.target_y:.1f}) mm")
    for name, x, y, z, servos in plan.waypoints:
        print(
            f"  {name:12s} paper=({x:6.1f},{y:6.1f},{z:5.1f})  "
            f"b={servos['base']:5.1f} r={servos['shoulder']:5.1f} f={servos['elbow']:5.1f}"
        )
    print(f"  claw open={plan.claw_open:.0f}, grasp={plan.claw_grasp:.0f}")
    print("  after cycle : slow home to all joints 90 deg (5 deg/s)")


def execute_plan(plan: PickPlan, port: str, baud: int) -> None:
    from arm_control import MeArmSerial

    arm = MeArmSerial(port, baud)
    try:
        log("Opened serial port; Arduino should be at the firmware startup pose.")
        arm.send_joint("claw", plan.claw_open)
        for index, (name, _x, _y, _z, servos) in enumerate(plan.waypoints):
            log(f"Moving to {name}")
            if index == 0 and name == "pre_grasp":
                # From reset (all 90°), moving the shoulder first would swing
                # the still-extended forearm outward, beyond the cube radius.
                # Bring the elbow to its pre-grasp angle first, then lower the
                # shoulder at the retracted radius.
                log("Initial pre-grasp: moving elbow before shoulder to avoid swing-out")
                arm.move_to_servos(servos, order=("base", "elbow", "shoulder"))
            else:
                arm.move_to_servos(servos)
            if name == "grasp":
                log("Closing claw to cube grip angle")
                arm.send_joint("claw", plan.claw_grasp)
                time.sleep(CLAW_CLOSE_SETTLE_S)
            if name in ("bin_drop", "stack_place"):
                log("Opening claw to place cube" if name == "stack_place" else "Opening claw")
                arm.send_joint("claw", plan.claw_open)
                time.sleep(CLAW_OPEN_SETTLE_S)
        log("Returning home slowly (all joints 90 deg, 5 deg/s)...")
        arm.return_home_slow()
        log("Home reached; cycle complete.")
    finally:
        arm.close()


def wait_for_plan(
    args: argparse.Namespace,
    camera: LatestFrameCamera,
    calibrator: ArucoCalibrator,
    geometry: MeArmGeometry,
    calibration: ServoCalibration,
    class_filter: str | None,
) -> tuple[PickPlan | None, str]:
    """Wait for one stable target and return its plan or a status string."""
    last_target: tuple[str, float, float] | None = None
    stable_count = 0
    started = time.time()
    last_status = 0.0
    aruco_state: ArucoState | None = None
    display_detections: list[dict] = []

    while time.time() - started < args.timeout:
        frame, _seq = camera.read_latest()
        if frame is None:
            time.sleep(0.05)
            continue

        aruco_state = calibrator.update(frame)
        if not aruco_state.stable or aruco_state.h is None:
            stable_count = 0
            last_target = None
            display_detections = []
        else:
            candidate, display_detections = choose_candidate(frame, aruco_state.h, class_filter)
            if candidate is None:
                stable_count = 0
                last_target = None
            else:
                cls, xp, yp = candidate
                if last_target and last_target[0] == cls:
                    shift = math.hypot(xp - last_target[1], yp - last_target[2])
                    stable_count = stable_count + 1 if shift <= 5.0 else 1
                else:
                    stable_count = 1
                last_target = (cls, xp, yp)

        now = time.time()
        if aruco_state and aruco_state.h is not None:
            if args.show:
                cv2.imshow(
                    WINDOW,
                    annotate(frame, display_detections, aruco_state.h, aruco_state),
                )
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    return None, "quit"

            if stable_count >= args.stable_target_frames and last_target is not None:
                cls, xp, yp = last_target
                try:
                    plan = build_plan(cls, xp, yp, geometry, calibration)
                except ValueError as exc:
                    log(f"Plan rejected: {exc}")
                    return None, "rejected"

                print_plan(plan)
                SNAPSHOT_DIR.mkdir(exist_ok=True)
                cv2.imwrite(
                    str(SNAPSHOT_DIR / "pick_target.jpg"),
                    annotate(frame, display_detections, aruco_state.h, aruco_state),
                )
                log("Saved target view to snapshots/pick_target.jpg")
                return plan, "ok"

        if now - last_status > 2.0:
            if aruco_state is None or aruco_state.h is None:
                log(f"Waiting for ArUco: {aruco_state.message if aruco_state else 'no frame'}")
            elif not aruco_state.stable:
                log(aruco_state.message)
            elif last_target is None:
                outside = (
                    describe_outside_candidates(aruco_state.h, display_detections, class_filter)
                    if aruco_state.h is not None
                    else ""
                )
                if outside:
                    log(f"Detected but outside safe work area: {outside}")
                else:
                    log("ArUco stable; no cube in workspace yet")
            else:
                log(
                    f"stabilizing {last_target[0]} at ({last_target[1]:.1f},{last_target[2]:.1f}) "
                    f"{stable_count}/{args.stable_target_frames}"
                )
            last_status = now

    wanted = class_filter or "any colour"
    log(f"Timeout: no stable target found ({wanted}).")
    return None, "timeout"


def get_stack_candidates(frame, h, color: str):
    """Return in-work and outside-work coordinates for one colour, sorted by X."""
    detections, _ = detect_objects(frame, MIN_CUBE_AREA, 300000.0)
    detections = filter_by_paper(detections, h, PAPER_SIZE_MM)
    inside: list[tuple[float, float]] = []
    outside: list[tuple[float, float]] = []
    for det in detections:
        if det["class"] != color:
            continue
        cx, cy = det["center"]
        p = h @ np.array([cx, cy, 1.0])
        xp, yp = float(p[0] / p[2]), float(p[1] / p[2])
        if WORK_X_MIN <= xp <= WORK_X_MAX and WORK_Y_MIN <= yp <= WORK_Y_MAX:
            inside.append((xp, yp))
        else:
            outside.append((xp, yp))
    inside.sort(key=lambda pt: pt[0])
    outside.sort(key=lambda pt: pt[0])
    return inside, outside, detections


def wait_for_stack_plan(
    args: argparse.Namespace,
    camera: LatestFrameCamera,
    calibrator: ArucoCalibrator,
    geometry: MeArmGeometry,
    calibration: ServoCalibration,
    color: str,
) -> tuple[PickPlan | None, str]:
    """Wait for exactly two stable same-colour cubes and build a stack plan."""
    last_pair: tuple[tuple[float, float], tuple[float, float]] | None = None
    stable_count = 0
    started = time.time()
    last_status = 0.0
    aruco_state: ArucoState | None = None
    display_detections: list[dict] = []

    while time.time() - started < args.timeout:
        frame, _seq = camera.read_latest()
        if frame is None:
            time.sleep(0.05)
            continue

        aruco_state = calibrator.update(frame)
        inside: list[tuple[float, float]] = []
        outside: list[tuple[float, float]] = []
        if not aruco_state.stable or aruco_state.h is None:
            stable_count = 0
            last_pair = None
            display_detections = []
        else:
            inside, outside, display_detections = get_stack_candidates(frame, aruco_state.h, color)
            if len(inside) == 2:
                destination = inside[0]  # smaller paper X
                source = inside[1]       # larger paper X
                if last_pair is not None:
                    shift = max(
                        math.hypot(source[0] - last_pair[0][0], source[1] - last_pair[0][1]),
                        math.hypot(destination[0] - last_pair[1][0], destination[1] - last_pair[1][1]),
                    )
                    stable_count = stable_count + 1 if shift <= 5.0 else 1
                else:
                    stable_count = 1
                last_pair = (source, destination)
            else:
                stable_count = 0
                last_pair = None

        now = time.time()
        if aruco_state and aruco_state.h is not None:
            if args.show:
                cv2.imshow(
                    WINDOW,
                    annotate(frame, display_detections, aruco_state.h, aruco_state),
                )
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    return None, "quit"

            if stable_count >= args.stable_target_frames and last_pair is not None:
                source, destination = last_pair
                try:
                    plan = build_stack_plan(
                        color,
                        source[0],
                        source[1],
                        destination[0],
                        destination[1],
                        geometry,
                        calibration,
                    )
                except ValueError as exc:
                    log(f"Stack plan rejected: {exc}")
                    return None, "rejected"

                print_plan(plan)
                SNAPSHOT_DIR.mkdir(exist_ok=True)
                cv2.imwrite(
                    str(SNAPSHOT_DIR / "stack_target.jpg"),
                    annotate(frame, display_detections, aruco_state.h, aruco_state),
                )
                log("Saved target view to snapshots/stack_target.jpg")
                return plan, "ok"

        if now - last_status > 2.0:
            if aruco_state is None or aruco_state.h is None:
                log(f"Waiting for ArUco: {aruco_state.message if aruco_state else 'no frame'}")
            elif not aruco_state.stable:
                log(aruco_state.message)
            elif len(inside) == 2:
                log(
                    f"stabilizing {color} stack: source ({inside[1][0]:.1f},{inside[1][1]:.1f}) "
                    f"-> destination ({inside[0][0]:.1f},{inside[0][1]:.1f}) "
                    f"{stable_count}/{args.stable_target_frames}"
                )
            elif len(inside) > 2:
                log(f"Need exactly 2 {color} cubes in safe work area; found {len(inside)}")
            elif outside:
                desc = ", ".join(f"{color} at ({x:.1f},{y:.1f})" for x, y in outside)
                log(f"Detected but outside safe work area: {desc}")
            elif inside:
                log(f"Need 2 {color} cubes in safe work area; found 1 at ({inside[0][0]:.1f},{inside[0][1]:.1f})")
            else:
                log(f"ArUco stable; waiting for two {color} cubes in workspace")
            last_status = now

    log(f"Timeout: no stable pair of {color} cubes found.")
    return None, "timeout"


def main() -> int:
    parser = argparse.ArgumentParser(description="Pick-and-place cycle(s) for the vision + MeArm setup")
    parser.add_argument("--source", default=CAMERA_SOURCE, help="Camera index or RTSP/HTTP URL")
    parser.add_argument("--port", help="Arduino serial port, e.g. COM3")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--execute", action="store_true", help="Actually open serial and move the arm")
    parser.add_argument(
        "--class",
        dest="class_filter",
        choices=["red", "green", "blue"],
        help="Pick only this colour (single cycle)",
    )
    parser.add_argument(
        "--order",
        "--sequence",
        dest="order",
        nargs="+",
        choices=["red", "green", "blue"],
        metavar="COLOR",
        help="Pick these colours in order (e.g. --order red blue green); do not combine with --class",
    )
    parser.add_argument(
        "--stack",
        dest="stack_color",
        choices=["red", "green", "blue"],
        metavar="COLOR",
        help="Stack two cubes of this colour: pick larger-X, place on smaller-X (lift Z=50)",
    )
    parser.add_argument("--timeout", type=float, default=30.0, help="Seconds to wait for each stable target")
    parser.add_argument("--stable-target-frames", type=int, default=3)
    parser.add_argument("--aruco-stable-frames", type=int, default=5)
    parser.add_argument("--show", action="store_true", help="Show the annotated camera view")
    parser.add_argument(
        "--grip-angle",
        type=float,
        help="Claw angle for gripping a 20 mm cube (default: ServoCalibration.claw_grasp)",
    )
    parser.add_argument("--width", type=int, default=800)
    parser.add_argument("--height", type=int, default=600)
    args = parser.parse_args()

    if args.stack_color and (args.class_filter or args.order):
        print("ERROR: --stack cannot be combined with --class or --order", file=sys.stderr)
        return 2
    if args.order and args.class_filter:
        print("ERROR: use either --class or --order, not both", file=sys.stderr)
        return 2
    if args.execute and not args.port:
        print("ERROR: --execute requires --port", file=sys.stderr)
        return 2

    geometry = MeArmGeometry()
    calibration = ServoCalibration()
    if args.grip_angle is not None:
        calibration = replace(calibration, claw_grasp=float(args.grip_angle))

    colors: list[str | None] = list(args.order) if args.order else [args.class_filter]
    multi = len(colors) > 1

    try:
        camera = LatestFrameCamera(parse_source(args.source), args.width, args.height)
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    calibrator = ArucoCalibrator(stable_frames=args.aruco_stable_frames)
    try:
        if args.stack_color:
            plan, status = wait_for_stack_plan(
                args, camera, calibrator, geometry, calibration, args.stack_color
            )
            if status == "quit":
                return 0
            if plan is None:
                return 1
            if not args.execute:
                print("DRY RUN: no serial port opened and no motion sent.")
                return 0
            try:
                execute_plan(plan, args.port, args.baud)
            except Exception as exc:
                print(f"ERROR during serial execution: {exc}", file=sys.stderr)
                return 1
            log("Stack complete; arm is home.")
            return 0

        for index, class_filter in enumerate(colors):
            if multi:
                log(f"=== Pick {index + 1}/{len(colors)}: {class_filter} ===")
            plan, status = wait_for_plan(
                args, camera, calibrator, geometry, calibration, class_filter
            )
            if status == "quit":
                return 0
            if plan is None:
                return 1
            if not args.execute:
                continue

            try:
                execute_plan(plan, args.port, args.baud)
            except Exception as exc:
                print(f"ERROR during serial execution: {exc}", file=sys.stderr)
                return 1

            if index + 1 < len(colors):
                log(f"Returned home; next target: {colors[index + 1]}")
    finally:
        camera.release()
        if args.show:
            cv2.destroyAllWindows()

    if not args.execute:
        print("DRY RUN: no serial port opened and no motion sent.")
    elif multi:
        log("Sequence complete; arm is home.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
