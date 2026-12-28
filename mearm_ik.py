"""MeArm geometry, inverse/forward kinematics and servo-angle mapping.

The defaults describe the current arm model.  The servo-horn offsets and
directions are nominal values: verify the real arm with small, single-joint
moves before using ``--execute``.

Coordinate frames
-----------------
Paper frame:
    X to the right, Y downward, millimetres, origin at the printed grid's
    top-left.  Z = 0 is the table; a 20 mm cube's centre is Z = 10 mm.

Robot frame:
    Origin at the base rotation axis on the tabletop.
    X forward, Y left, Z up, millimetres.

Base placement:
    base rotation axis at paper (X=140, Y=225) mm, facing the paper, i.e.
    robot +X points along paper -Y.  This puts the base 35 mm outside the
    midpoint of the paper's bottom edge.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Base at paper (140, 225), facing the paper.  heading is the direction of
# robot +X in the paper frame where paper Y points downward.
DEFAULT_BASE_X_MM = 140.0
DEFAULT_BASE_Y_MM = 225.0
DEFAULT_HEADING_DEG = -90.0

SERVO_COMMAND_LETTER = {
    "base": "b",
    "shoulder": "r",  # rear arm / 后臂
    "elbow": "f",     # front arm / 前臂
    "claw": "c",
}


@dataclass(frozen=True)
class MeArmGeometry:
    L1: float = 80.0          # shoulder to elbow (rear/upper arm)
    L2: float = 80.0          # elbow to wrist (front/forearm)
    L3a: float = 15.0         # base rotation axis to shoulder, horizontal
    L3b: float = 55.0         # wrist to grip point, horizontal (5.5 cm)
    # Corrected shoulder pivot height for the new arm.
    shoulder_height: float = 50.0

    @property
    def L3(self) -> float:
        return self.L3a + self.L3b


@dataclass(frozen=True)
class ServoCalibration:
    """servo = offset + scale * geometric_angle_deg.

    The defaults use the directions observed on the real arm:
      base servo     = 90 + base_angle
      shoulder servo = 180 - shoulder_angle
      elbow servo    = 15 + elbow_angle

    ``elbow_angle`` is the forearm angle measured from the downward vertical,
    positive toward the forward (+X) direction.
    The offsets are nominal defaults and may need calibration for a new arm.
    The claw defaults come from the sample sequence and the observed
    c 90->80 opening test:
      0 = open
      90 = measured working grip angle for a 20 mm cube
      120 = empty/full close (do NOT use this while a cube is between the jaws)
    """

    base_offset: float = 90.0
    base_scale: float = 1.0
    shoulder_offset: float = 180.0
    shoulder_scale: float = -1.0
    elbow_offset: float = 15.0
    elbow_scale: float = 1.0
    claw_open: float = 0.0
    claw_grasp: float = 90.0
    claw_close: float = 120.0


@dataclass(frozen=True)
class ServoLimits:
    """Conservative software limits, mirrored by the Arduino firmware."""

    base_min: float = 10.0
    base_max: float = 170.0
    shoulder_min: float = 45.0
    shoulder_max: float = 180.0
    elbow_min: float = 10.0
    elbow_max: float = 120.0
    claw_min: float = 0.0
    claw_max: float = 120.0

    def as_dict(self) -> dict[str, tuple[float, float]]:
        return {
            "base": (self.base_min, self.base_max),
            "shoulder": (self.shoulder_min, self.shoulder_max),
            "elbow": (self.elbow_min, self.elbow_max),
            "claw": (self.claw_min, self.claw_max),
        }


@dataclass
class IKSolution:
    reachable: bool
    reason: str
    x: float
    y: float
    z: float
    base_rad: float | None = None
    shoulder_rad: float | None = None
    elbow_rad: float | None = None
    wrist_r: float | None = None

    def geometric_deg(self) -> tuple[float, float, float] | None:
        if not self.reachable:
            return None
        assert self.base_rad is not None
        assert self.shoulder_rad is not None
        assert self.elbow_rad is not None
        return (
            math.degrees(self.base_rad),
            math.degrees(self.shoulder_rad),
            math.degrees(self.elbow_rad),
        )


def solve_ik(
    x: float,
    y: float,
    z: float,
    geometry: MeArmGeometry | None = None,
    elbow_branch: str = "up",
) -> IKSolution:
    """Solve IK for the grip point in the robot base frame.

    Default is the elbow-up branch (a1 = ang_p + b_angle,
    a2 = c_angle + a1 - pi/2).  Pass elbow_branch="down" for the other
    branch.  The returned shoulder angle is positive upward.  The returned
    elbow angle ``a2`` is measured from the downward vertical, positive toward
    the forward (+X) direction.
    """
    geom = geometry or MeArmGeometry()
    r = math.hypot(x, y)
    if r < 1e-6:
        return IKSolution(False, "target on base axis", x, y, z)

    base = math.atan2(y, x)
    z_rel = z - geom.shoulder_height
    wrist_r = r - geom.L3
    if wrist_r < 0:
        return IKSolution(
            False,
            f"target radius {r:.1f} mm is inside the {geom.L3:.1f} mm wrist/gripper offset",
            x,
            y,
            z,
        )

    distance = math.hypot(wrist_r, z_rel)
    if distance > geom.L1 + geom.L2 + 1e-6:
        return IKSolution(
            False,
            f"too far: wrist distance {distance:.1f} mm > {geom.L1 + geom.L2:.1f} mm",
            x,
            y,
            z,
        )
    if distance < 1e-6:
        return IKSolution(False, "wrist at shoulder axis", x, y, z)

    b_angle = math.acos(
        max(-1.0, min(1.0, (geom.L1**2 + distance**2 - geom.L2**2) / (2 * geom.L1 * distance)))
    )
    c_angle = math.acos(
        max(-1.0, min(1.0, (geom.L1**2 + geom.L2**2 - distance**2) / (2 * geom.L1 * geom.L2)))
    )
    ang_p = math.atan2(z_rel, wrist_r)
    if elbow_branch == "down":
        shoulder = ang_p - b_angle
        # Same a2 convention as the up branch: angle from downward vertical,
        # positive forward.
        elbow = shoulder - c_angle + 3.0 * math.pi / 2.0
    elif elbow_branch == "up":
        shoulder = ang_p + b_angle
        elbow = c_angle + shoulder - math.pi / 2.0
    else:
        return IKSolution(False, f"unknown elbow branch: {elbow_branch}", x, y, z)

    return IKSolution(
        True,
        "ok",
        x,
        y,
        z,
        base_rad=base,
        shoulder_rad=shoulder,
        elbow_rad=elbow,
        wrist_r=wrist_r,
    )


def forward_kinematics(
    base_rad: float,
    shoulder_rad: float,
    elbow_rad: float,
    geometry: MeArmGeometry | None = None,
) -> tuple[float, float, float]:
    """Return the grip point in the robot base frame.

    shoulder_rad is positive upward.  elbow_rad (a2) is measured from the
    downward vertical, positive toward the forward (+X) direction.
    """
    geom = geometry or MeArmGeometry()
    r_arm = geom.L1 * math.cos(shoulder_rad) + geom.L2 * math.sin(elbow_rad)
    z_rel = geom.L1 * math.sin(shoulder_rad) - geom.L2 * math.cos(elbow_rad)
    r = r_arm + geom.L3
    return r * math.cos(base_rad), r * math.sin(base_rad), z_rel + geom.shoulder_height


def paper_to_robot(
    xp: float,
    yp: float,
    z: float = 0.0,
    base_x: float = DEFAULT_BASE_X_MM,
    base_y: float = DEFAULT_BASE_Y_MM,
    heading_deg: float = DEFAULT_HEADING_DEG,
) -> tuple[float, float, float]:
    """Transform paper-mm coordinates to the robot base frame.

    heading_deg is the direction of robot +X in paper coordinates
    (paper X right, paper Y down).  The default -90 deg means robot +X points
    toward paper -Y, so the base is below the paper facing upward.
    """
    heading = math.radians(heading_deg)
    dx = xp - base_x
    dy = yp - base_y
    # forward = (cos h, sin h); left = (sin h, -cos h) for a Y-down paper frame.
    xr = dx * math.cos(heading) + dy * math.sin(heading)
    yr = dx * math.sin(heading) - dy * math.cos(heading)
    return xr, yr, z


def robot_to_paper(
    xr: float,
    yr: float,
    z: float = 0.0,
    base_x: float = DEFAULT_BASE_X_MM,
    base_y: float = DEFAULT_BASE_Y_MM,
    heading_deg: float = DEFAULT_HEADING_DEG,
) -> tuple[float, float, float]:
    heading = math.radians(heading_deg)
    xp = base_x + xr * math.cos(heading) + yr * math.sin(heading)
    yp = base_y + xr * math.sin(heading) - yr * math.cos(heading)
    return xp, yp, z


def map_angle_to_servo(angle_deg: float, offset: float, scale: float) -> float:
    return offset + scale * angle_deg


def servo_angles(
    solution: IKSolution,
    calibration: ServoCalibration | None = None,
) -> dict[str, float] | None:
    """Return base/shoulder/elbow servo degrees for a reachable solution."""
    if not solution.reachable:
        return None
    cal = calibration or ServoCalibration()
    angles = solution.geometric_deg()
    assert angles is not None
    base_deg, shoulder_deg, elbow_deg = angles
    return {
        "base": map_angle_to_servo(base_deg, cal.base_offset, cal.base_scale),
        "shoulder": map_angle_to_servo(shoulder_deg, cal.shoulder_offset, cal.shoulder_scale),
        "elbow": map_angle_to_servo(elbow_deg, cal.elbow_offset, cal.elbow_scale),
    }


def servos_in_range(servos: dict[str, float], margin: float = 0.0) -> bool:
    return all(margin <= value <= 180.0 - margin for value in servos.values())


def servos_within_limits(
    servos: dict[str, float],
    claw: float | None = None,
    limits: ServoLimits | None = None,
) -> bool:
    lim = limits or ServoLimits()
    ranges = lim.as_dict()
    for joint, (low, high) in ranges.items():
        if joint == "claw":
            if claw is None:
                continue
            value = float(claw)
        else:
            if joint not in servos:
                continue
            value = float(servos[joint])
        if not (low <= value <= high):
            return False
    return True


def solve_paper_ik(
    xp: float,
    yp: float,
    z: float = 10.0,
    *,
    geometry: MeArmGeometry | None = None,
    calibration: ServoCalibration | None = None,
    base_x: float = DEFAULT_BASE_X_MM,
    base_y: float = DEFAULT_BASE_Y_MM,
    heading_deg: float = DEFAULT_HEADING_DEG,
    elbow_branch: str = "up",
) -> tuple[IKSolution, dict[str, float] | None]:
    xr, yr, zr = paper_to_robot(xp, yp, z, base_x, base_y, heading_deg)
    solution = solve_ik(xr, yr, zr, geometry, elbow_branch=elbow_branch)
    servos = servo_angles(solution, calibration)
    return solution, servos
