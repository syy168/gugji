#!/usr/bin/env python3
"""不依赖 ROS2 的阶段三坐标变换单元测试。"""

import unittest

import numpy as np

from coordinate_transform_adapter import (
    adapt_tool_pose,
    build_report,
    invert_transform,
    pose_document_to_matrix,
    quaternion_xyzw_to_matrix,
    rotation_angle_deg,
)


class CoordinateTransformTests(unittest.TestCase):
    def test_inverse(self):
        transform = pose_document_to_matrix({
            "translation_m": [0.2, -0.1, 0.3],
            "quaternion_xyzw": [0.0, 0.0, np.sin(np.pi / 8), np.cos(np.pi / 8)],
        })
        self.assertTrue(np.allclose(transform @ invert_transform(transform), np.eye(4)))

    def test_equal_marker_pose_produces_identity_delta(self):
        base_camera = pose_document_to_matrix({
            "translation_m": [0.4, 0.1, 0.8],
            "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
        })
        camera_marker = pose_document_to_matrix({
            "translation_m": [0.1, -0.05, 0.5],
            "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
        })
        base_marker = base_camera @ camera_marker
        delta = base_marker @ invert_transform(base_marker)
        self.assertTrue(np.allclose(delta, np.eye(4)))

    def test_camera_x_translation_is_rotated_into_base(self):
        # 相机绕 base-Z 旋转 +90°，相机 +X 应映射为 base +Y。
        base_camera = np.eye(4)
        base_camera[:3, :3] = quaternion_xyzw_to_matrix(
            [0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)])
        reference_camera_marker = np.eye(4)
        current_camera_marker = np.eye(4)
        current_camera_marker[0, 3] = 0.02
        reference_base_marker = base_camera @ reference_camera_marker
        current_base_marker = base_camera @ current_camera_marker
        delta = current_base_marker @ invert_transform(reference_base_marker)
        self.assertTrue(np.allclose(delta[:3, 3], [0.0, 0.02, 0.0], atol=1e-9))

    def test_translation_only_keeps_tool_rotation(self):
        tool = np.eye(4)
        tool[:3, 3] = [0.3, 0.1, 0.2]
        delta = np.eye(4)
        delta[:3, 3] = [0.01, -0.02, 0.03]
        adapted = adapt_tool_pose(tool, delta, "translation_only")
        self.assertTrue(np.allclose(adapted[:3, :3], tool[:3, :3]))
        self.assertTrue(np.allclose(adapted[:3, 3], [0.31, 0.08, 0.23]))

    def test_rigid_6d_rotates_tool_with_marker(self):
        tool = np.eye(4)
        tool[0, 3] = 0.1
        delta = np.eye(4)
        delta[:3, :3] = quaternion_xyzw_to_matrix(
            [0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)])
        adapted = adapt_tool_pose(tool, delta, "rigid_6d")
        self.assertTrue(np.allclose(adapted[:3, 3], [0.0, 0.1, 0.0], atol=1e-9))
        self.assertAlmostEqual(rotation_angle_deg(adapted[:3, :3]), 90.0)

    def test_build_report_end_to_end(self):
        marker_pose = {
            "translation_m": [0.0, 0.0, 0.5],
            "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
        }
        baseline = {
            "pose_convention": "T_camera_marker", "camera_frame": "camera",
            "dictionary": "DICT_5X5_100", "marker_length_m": 0.05,
            "markers": {"11": marker_pose},
        }
        current_marker = dict(marker_pose)
        current_marker["translation_m"] = [0.01, 0.0, 0.5]
        current_marker["quality_ok"] = True
        current = {
            "pose_convention": "T_camera_marker", "camera_frame": "camera",
            "dictionary": "DICT_5X5_100", "marker_length_m": 0.05,
            "markers": {"11": current_marker},
        }
        frames = {
            "camera_frame": "camera",
            "arms": {"left": {
                "base_frame": "l_base",
                "base_to_camera": {
                    "translation_m": [0.0, 0.0, 0.0],
                    "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
                },
            }},
        }
        task = {
            "defaults": {"mode": "translation_only"},
            "keyframes": [{
                "name": "pick", "arm": "left", "marker_id": 11,
                "taught_tool_pose": {
                    "translation_m": [0.3, 0.1, 0.2],
                    "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
                },
            }],
        }
        report = build_report(baseline, current, frames, task)
        adapted = report["keyframes"][0]["adapted_base_to_tool"]["translation_m"]
        self.assertTrue(np.allclose(adapted, [0.31, 0.1, 0.2]))
        self.assertEqual(report["keyframes"][0]["ik_status"], "not_computed")


if __name__ == "__main__":
    unittest.main()
