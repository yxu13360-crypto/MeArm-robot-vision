"""Hardware-free smoke tests for the vision, geometry and planning core."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import cv2
import numpy as np

from aruco_calibration import MARKER_CENTERS_MM, ArucoCalibrator
from color_detect import detect_objects, pixel_to_paper
from mearm_ik import (
    MeArmGeometry,
    ServoCalibration,
    ServoLimits,
    forward_kinematics,
    robot_to_paper,
    servos_in_range,
    servos_within_limits,
    solve_paper_ik,
)
from pick_place import build_plan, build_stack_plan


class GeometryTests(unittest.TestCase):
    def setUp(self) -> None:
        self.geometry = MeArmGeometry()
        self.calibration = ServoCalibration()

    def test_round_trip_for_typical_workspace_points(self) -> None:
        points = [(134.5, 32.4, 10.0), (36.0, 32.0, 10.0), (244.0, 83.0, 10.0), (140.0, 70.0, 10.0)]
        for point in points:
            with self.subTest(point=point):
                solution, servos = solve_paper_ik(
                    *point,
                    geometry=self.geometry,
                    calibration=self.calibration,
                )
                self.assertTrue(solution.reachable, solution.reason)
                self.assertIsNotNone(servos)
                assert servos is not None
                self.assertTrue(servos_in_range(servos))
                self.assertTrue(servos_within_limits(servos, limits=ServoLimits()))

                # Geometric angles -> forward kinematics -> paper coordinates.
                x, y, z = forward_kinematics(
                    solution.base_rad,
                    solution.shoulder_rad,
                    solution.elbow_rad,
                    self.geometry,
                )
                xp, yp, zp = robot_to_paper(x, y, z)
                self.assertAlmostEqual(xp, point[0], places=6)
                self.assertAlmostEqual(yp, point[1], places=6)
                self.assertAlmostEqual(zp, point[2], places=6)

    def test_documented_green_example(self) -> None:
        _solution, servos = solve_paper_ik(
            134.5,
            32.4,
            10.0,
            geometry=self.geometry,
            calibration=self.calibration,
        )
        self.assertIsNotNone(servos)
        assert servos is not None
        self.assertEqual({name: round(value) for name, value in servos.items()}, {
            "base": 92,
            "shoulder": 162,
            "elbow": 51,
        })

    def test_unreachable_target_is_reported(self) -> None:
        solution, servos = solve_paper_ik(
            300.0,
            -150.0,
            10.0,
            geometry=self.geometry,
            calibration=self.calibration,
        )
        self.assertFalse(solution.reachable)
        self.assertIsNone(servos)


class PlannerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.geometry = MeArmGeometry()
        self.calibration = ServoCalibration()

    def assert_plan_is_within_limits(self, plan) -> None:
        for name, _x, _y, _z, servos in plan.waypoints:
            with self.subTest(waypoint=name):
                self.assertTrue(servos_in_range(servos))
                self.assertTrue(servos_within_limits(servos, limits=ServoLimits()))

    def test_normal_pick_place_plan(self) -> None:
        plan = build_plan("green", 134.5, 32.4, self.geometry, self.calibration)
        names = [waypoint[0] for waypoint in plan.waypoints]
        self.assertEqual(len(names), 16)
        self.assertEqual(
            names[:11],
            ["pre_grasp"] + [f"extend_{i:02d}" for i in range(1, 10)] + ["grasp"],
        )
        self.assertEqual(
            names[11:],
            ["lift", "lift_high", "bin_approach", "bin_drop", "bin_retreat"],
        )
        self.assertEqual(plan.mode, "pick_place")
        self.assertEqual((plan.object_class, plan.target_x, plan.target_y), ("green", 134.5, 32.4))
        self.assert_plan_is_within_limits(plan)
        by_name = {waypoint[0]: waypoint for waypoint in plan.waypoints}
        self.assertEqual(by_name["pre_grasp"][3], 30.0)
        self.assertEqual(by_name["grasp"][3], 10.0)
        self.assertEqual(by_name["bin_drop"][3], 55.0)

    def test_stack_plan_uses_50mm_transfer_and_30mm_place(self) -> None:
        plan = build_stack_plan(
            "red",
            200.0,
            50.0,
            120.0,
            50.0,
            self.geometry,
            self.calibration,
        )
        names = [waypoint[0] for waypoint in plan.waypoints]
        self.assertEqual(plan.mode, "stack")
        self.assertEqual(len(plan.waypoints), 45)
        moves = [waypoint for waypoint in plan.waypoints if waypoint[0].startswith("stack_move")]
        self.assertEqual(len(moves), 29)
        self.assertTrue(all(waypoint[3] == 50.0 for waypoint in moves))
        by_name = {waypoint[0]: waypoint for waypoint in plan.waypoints}
        self.assertEqual(by_name["lift_high"][3], 50.0)
        self.assertEqual(by_name["stack_place"][3], 30.0)
        self.assertEqual((by_name["stack_place"][1], by_name["stack_place"][2]), (120.0, 50.0))
        self.assert_plan_is_within_limits(plan)


class ColorDetectionTests(unittest.TestCase):
    def test_red_square_is_detected_by_centroid(self) -> None:
        frame = np.zeros((200, 200, 3), dtype=np.uint8)
        cv2.rectangle(frame, (50, 50), (150, 150), (0, 0, 255), -1)
        detections, mask = detect_objects(frame)
        reds = [item for item in detections if item["class"] == "red"]
        self.assertEqual(len(reds), 1)
        self.assertAlmostEqual(reds[0]["area"], 10000.0, delta=100.0)
        self.assertAlmostEqual(reds[0]["center"][0], 100.0, delta=1.0)
        self.assertAlmostEqual(reds[0]["center"][1], 100.0, delta=1.0)
        self.assertGreater(int(mask.sum()), 0)


class ArUcoGridTests(unittest.TestCase):
    def test_printable_grid_detects_all_markers_and_stabilizes(self) -> None:
        image = cv2.imread(str(ROOT / "assets" / "a4_aruco_grid_280x190.png"))
        self.assertIsNotNone(image)
        calibrator = ArucoCalibrator(stable_frames=5, max_center_shift_px=2.0)
        state = calibrator.update(image)
        self.assertEqual(sorted(state.centers), [0, 1, 2, 3])
        self.assertIsNotNone(state.h)
        assert state.h is not None
        for marker_id, center in state.centers.items():
            px, py = pixel_to_paper(state.h, *center)
            expected_x, expected_y = MARKER_CENTERS_MM[marker_id]
            self.assertAlmostEqual(px, expected_x, delta=0.1)
            self.assertAlmostEqual(py, expected_y, delta=0.1)
        for _ in range(4):
            state = calibrator.update(image)
        self.assertTrue(state.stable)


if __name__ == "__main__":
    unittest.main()
