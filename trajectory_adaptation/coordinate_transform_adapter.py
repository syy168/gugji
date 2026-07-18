#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""阶段三：基于 ArUco 位移的关键帧末端位姿适配（离线审查版）。

本程序只计算并保存坐标变换结果，不调用 IK，也不向机械臂发送指令。

变换约定：T_A_B 表示 B 坐标系在 A 坐标系中的位姿，满足 p_A=T_A_B*p_B。
"""

import argparse
import math
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml


def _vector(data, length, name):
    value = np.asarray(data, dtype=np.float64).reshape(-1)
    if value.size != length or not np.all(np.isfinite(value)):
        raise ValueError(f"{name} 必须包含 {length} 个有限数值")
    return value


def normalize_quaternion_xyzw(quaternion, name="quaternion_xyzw"):
    q = _vector(quaternion, 4, name)
    norm = float(np.linalg.norm(q))
    if norm < 1e-12:
        raise ValueError(f"{name} 的模长不能为 0")
    return q / norm


def quaternion_xyzw_to_matrix(quaternion):
    x, y, z, w = normalize_quaternion_xyzw(quaternion)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ], dtype=np.float64)


def matrix_to_quaternion_xyzw(rotation):
    r = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(r))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (r[2, 1] - r[1, 2]) / scale
        y = (r[0, 2] - r[2, 0]) / scale
        z = (r[1, 0] - r[0, 1]) / scale
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        scale = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / scale
        x = 0.25 * scale
        y = (r[0, 1] + r[1, 0]) / scale
        z = (r[0, 2] + r[2, 0]) / scale
    elif r[1, 1] > r[2, 2]:
        scale = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / scale
        x = (r[0, 1] + r[1, 0]) / scale
        y = 0.25 * scale
        z = (r[1, 2] + r[2, 1]) / scale
    else:
        scale = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / scale
        x = (r[0, 2] + r[2, 0]) / scale
        y = (r[1, 2] + r[2, 1]) / scale
        z = 0.25 * scale
    return normalize_quaternion_xyzw([x, y, z, w])


def rotation_vector_to_matrix(rotation_vector):
    vector = _vector(rotation_vector, 3, "rotation_vector_rad")
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3, dtype=np.float64)
    axis = vector / angle
    x, y, z = axis
    skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * skew + (1.0 - math.cos(angle)) * (skew @ skew)


def pose_document_to_matrix(pose, name="pose"):
    if not isinstance(pose, dict):
        raise ValueError(f"{name} 必须是映射")
    translation = pose.get("translation_m", pose.get("tvec"))
    if translation is None:
        raise ValueError(f"{name} 缺少 translation_m")
    if "quaternion_xyzw" in pose:
        rotation = quaternion_xyzw_to_matrix(pose["quaternion_xyzw"])
    elif "rotation_vector_rad" in pose:
        rotation = rotation_vector_to_matrix(pose["rotation_vector_rad"])
    elif "rvec" in pose:
        rotation = rotation_vector_to_matrix(pose["rvec"])
    elif "matrix" in pose:
        matrix = np.asarray(pose["matrix"], dtype=np.float64)
        if matrix.shape != (4, 4):
            raise ValueError(f"{name}.matrix 必须是 4x4")
        validate_transform(matrix, name)
        return matrix
    else:
        raise ValueError(f"{name} 缺少 quaternion_xyzw 或 rotation_vector_rad")
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = _vector(translation, 3, f"{name}.translation_m")
    validate_transform(transform, name)
    return transform


def validate_transform(transform, name="transform"):
    matrix = np.asarray(transform, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise ValueError(f"{name} 必须是有限的 4x4 矩阵")
    if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-8):
        raise ValueError(f"{name} 最后一行必须为 [0,0,0,1]")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5):
        raise ValueError(f"{name} 的旋转矩阵不正交")
    if not math.isclose(float(np.linalg.det(rotation)), 1.0, abs_tol=1e-5):
        raise ValueError(f"{name} 的旋转矩阵行列式不为 1")


def invert_transform(transform):
    validate_transform(transform)
    inverse = np.eye(4, dtype=np.float64)
    rotation = transform[:3, :3]
    inverse[:3, :3] = rotation.T
    inverse[:3, 3] = -(rotation.T @ transform[:3, 3])
    return inverse


def transform_to_document(transform, parent_frame, child_frame):
    validate_transform(transform)
    return {
        "parent_frame": parent_frame,
        "child_frame": child_frame,
        "translation_m": [float(v) for v in transform[:3, 3]],
        "quaternion_xyzw": [float(v) for v in matrix_to_quaternion_xyzw(transform[:3, :3])],
        "matrix": [[float(v) for v in row] for row in transform],
    }


def rotation_angle_deg(rotation):
    cosine = float(np.clip((np.trace(rotation) - 1.0) / 2.0, -1.0, 1.0))
    return math.degrees(math.acos(cosine))


def load_yaml(path):
    resolved = Path(path).expanduser().resolve()
    with open(resolved, "r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream) or {}
    if not isinstance(document, dict):
        raise ValueError(f"{resolved} 顶层必须是映射")
    return document, resolved


def marker_pose_from_baseline(document, marker_id):
    marker = document.get("markers", {}).get(str(marker_id))
    if marker is None:
        raise KeyError(f"基准文件不包含 marker {marker_id}")
    return pose_document_to_matrix(marker, f"baseline.marker[{marker_id}]")


def marker_pose_from_result(document, marker_id, require_quality=True):
    marker = document.get("markers", {}).get(str(marker_id))
    if marker is None:
        raise KeyError(f"当前结果不包含 marker {marker_id}")
    if require_quality and marker.get("quality_ok") is not True:
        raise ValueError(f"marker {marker_id} 的当前检测质量未通过，拒绝适配")
    return pose_document_to_matrix(marker, f"current.marker[{marker_id}]")


def camera_transform_for_arm(frames, arm_name, moment):
    arm = frames.get("arms", {}).get(arm_name)
    if arm is None:
        raise KeyError(f"坐标配置缺少 arms.{arm_name}")
    fixed = arm.get("base_to_camera")
    selected = arm.get(f"{moment}_base_to_camera", fixed)
    if selected is None:
        raise KeyError(
            f"arms.{arm_name} 缺少 {moment}_base_to_camera；固定相机可配置 base_to_camera")
    transform = pose_document_to_matrix(selected, f"arms.{arm_name}.{moment}_base_to_camera")
    return transform, str(arm.get("base_frame", f"{arm_name}_base"))


def adapt_tool_pose(taught_tool, delta_base, mode):
    if mode == "rigid_6d":
        return delta_base @ taught_tool
    if mode == "translation_only":
        adapted = taught_tool.copy()
        adapted[:3, 3] += delta_base[:3, 3]
        return adapted
    raise ValueError(f"未知适配模式: {mode}")


def validate_input_metadata(baseline, current, frames):
    """防止把不同相机、字典或标记尺寸的数据错误组合。"""
    for label, document in (("baseline", baseline), ("current", current)):
        convention = document.get("pose_convention")
        if convention not in (None, "T_camera_marker"):
            raise ValueError(f"{label}.pose_convention={convention!r}，预期 T_camera_marker")

    baseline_camera = baseline.get("camera_frame")
    current_camera = current.get("camera_frame")
    configured_camera = frames.get("camera_frame")
    known_camera_frames = [
        str(value) for value in (baseline_camera, current_camera, configured_camera) if value
    ]
    if known_camera_frames and len(set(known_camera_frames)) != 1:
        raise ValueError(f"相机坐标系不一致: {known_camera_frames}")

    baseline_dict = baseline.get("dictionary")
    current_dict = current.get("dictionary")
    if baseline_dict and current_dict and baseline_dict != current_dict:
        raise ValueError(f"ArUco 字典不一致: {baseline_dict} != {current_dict}")

    baseline_length = baseline.get("marker_length_m")
    current_length = current.get("marker_length_m")
    if baseline_length is not None and current_length is not None:
        if not math.isclose(float(baseline_length), float(current_length), abs_tol=1e-9):
            raise ValueError(
                f"Marker 尺寸不一致: {baseline_length}m != {current_length}m")


def build_report(baseline, current, frames, task, require_quality=True):
    validate_input_metadata(baseline, current, frames)
    defaults = task.get("defaults", {})
    default_mode = str(defaults.get("mode", "translation_only"))
    max_translation = float(defaults.get("max_translation_m", 0.10))
    max_rotation = float(defaults.get("max_rotation_deg", 15.0))
    keyframes = task.get("keyframes", [])
    if not keyframes:
        raise ValueError("任务文件至少需要一个 keyframe")

    report = {
        "schema_version": 1,
        "created": datetime.now().isoformat(timespec="milliseconds"),
        "status": "review_only_not_executable",
        "transform_convention": "T_A_B maps coordinates from frame B to frame A",
        "formula": {
            "reference_marker": "T_B_M_ref = T_B_C_ref * T_C_M_ref",
            "current_marker": "T_B_M_cur = T_B_C_cur * T_C_M_cur",
            "marker_delta": "Delta_B = T_B_M_cur * inverse(T_B_M_ref)",
            "rigid_tool_adaptation": "T_B_E_cur = Delta_B * T_B_E_ref",
        },
        "keyframes": [],
        "warnings": [
            "输出仅为末端目标位姿，尚未经过 IK、碰撞、限位、速度和双臂约束检查。",
            "禁止将本文件直接转换为真机运动指令。",
        ],
    }
    if not baseline.get("camera_frame") or not current.get("camera_frame"):
        report["warnings"].append(
            "至少一个视觉输入缺少 camera_frame（可能是旧版文件），无法完整验证相机坐标系一致性。")

    marker_cache = {}
    for index, keyframe in enumerate(keyframes):
        name = str(keyframe.get("name", f"keyframe_{index}"))
        arm_name = str(keyframe["arm"])
        marker_id = int(keyframe["marker_id"])
        mode = str(keyframe.get("mode", default_mode))
        cache_key = (arm_name, marker_id)

        if cache_key not in marker_cache:
            t_c_m_ref = marker_pose_from_baseline(baseline, marker_id)
            t_c_m_cur = marker_pose_from_result(current, marker_id, require_quality)
            t_b_c_ref, base_frame = camera_transform_for_arm(frames, arm_name, "reference")
            t_b_c_cur, current_base_frame = camera_transform_for_arm(frames, arm_name, "current")
            if current_base_frame != base_frame:
                raise ValueError(f"{arm_name} 的 reference/current base_frame 不一致")
            t_b_m_ref = t_b_c_ref @ t_c_m_ref
            t_b_m_cur = t_b_c_cur @ t_c_m_cur
            delta_base = t_b_m_cur @ invert_transform(t_b_m_ref)
            translation_norm = float(np.linalg.norm(delta_base[:3, 3]))
            angle = rotation_angle_deg(delta_base[:3, :3])
            if translation_norm > max_translation:
                raise ValueError(
                    f"{name}: 标记位移 {translation_norm:.4f}m 超过限制 {max_translation:.4f}m")
            if angle > max_rotation:
                raise ValueError(
                    f"{name}: 标记旋转 {angle:.2f}° 超过限制 {max_rotation:.2f}°")
            marker_cache[cache_key] = (
                delta_base, t_b_m_ref, t_b_m_cur, base_frame,
                translation_norm, angle)

        delta_base, t_b_m_ref, t_b_m_cur, base_frame, translation_norm, angle = \
            marker_cache[cache_key]
        taught_tool = pose_document_to_matrix(
            keyframe["taught_tool_pose"], f"keyframes[{index}].taught_tool_pose")
        adapted_tool = adapt_tool_pose(taught_tool, delta_base, mode)
        tool_frame = str(keyframe.get("tool_frame", f"{arm_name}_tool"))
        report["keyframes"].append({
            "name": name,
            "arm": arm_name,
            "marker_id": marker_id,
            "mode": mode,
            "base_frame": base_frame,
            "tool_frame": tool_frame,
            "marker_translation_norm_m": translation_norm,
            "marker_rotation_angle_deg": angle,
            "reference_base_to_marker": transform_to_document(
                t_b_m_ref, base_frame, f"aruco_{marker_id}_reference"),
            "current_base_to_marker": transform_to_document(
                t_b_m_cur, base_frame, f"aruco_{marker_id}_current"),
            "delta_in_base": transform_to_document(
                delta_base, base_frame, f"delta_marker_{marker_id}"),
            "taught_base_to_tool": transform_to_document(
                taught_tool, base_frame, tool_frame),
            "adapted_base_to_tool": transform_to_document(
                adapted_tool, base_frame, tool_frame),
            "ik_status": "not_computed",
        })
    return report


def parse_args():
    parser = argparse.ArgumentParser(
        description="离线计算 ArUco 位移引起的双臂关键帧末端位姿修正")
    parser.add_argument("--baseline", required=True, help="ArUco 基准 YAML")
    parser.add_argument("--current", required=True, help="当前 ArUco result.yaml")
    parser.add_argument("--frames", required=True, help="相机到左右臂基座的坐标配置 YAML")
    parser.add_argument("--task", required=True, help="待适配关键帧 YAML")
    parser.add_argument("--output", required=True, help="审查报告输出 YAML")
    parser.add_argument("--allow-low-quality", action="store_true",
                        help="允许使用 quality_ok=false 的检测，仅限离线调试")
    return parser.parse_args()


def main():
    args = parse_args()
    baseline, baseline_path = load_yaml(args.baseline)
    current, current_path = load_yaml(args.current)
    frames, frames_path = load_yaml(args.frames)
    task, task_path = load_yaml(args.task)
    report = build_report(
        baseline, current, frames, task,
        require_quality=not args.allow_low_quality)
    report["inputs"] = {
        "baseline": str(baseline_path), "current": str(current_path),
        "frames": str(frames_path), "task": str(task_path),
    }
    output = Path(args.output).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with open(output, "w", encoding="utf-8") as stream:
        yaml.safe_dump(report, stream, sort_keys=False, allow_unicode=True)
    print(f"已生成阶段三坐标变换审查报告: {output}")
    print(f"关键帧数量: {len(report['keyframes'])}")
    print("注意：报告尚未经过 IK 和安全检查，禁止直接驱动真机。")


if __name__ == "__main__":
    main()
