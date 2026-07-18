#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""不依赖 NumPy/SciPy 的保守关节轨迹平滑工具。"""

import math


# 7 点、二阶 Savitzky-Golay 平滑卷积系数。
SG7_ORDER2_COEFFICIENTS = (-2.0, 3.0, 6.0, 7.0, 6.0, 3.0, -2.0)
SG7_ORDER2_DIVISOR = 21.0


def smooth_joint_samples(samples, locked_edge_frames=5,
                         max_correction_deg=0.3):
    """平滑一组 N×DOF 关节角，并锁定边界和限制最大修改量。

    返回 `(smoothed, report)`；输入不会被修改。
    """
    if locked_edge_frames < 0:
        raise ValueError("locked_edge_frames 不能为负数")
    if max_correction_deg < 0:
        raise ValueError("max_correction_deg 不能为负数")
    if not samples:
        return [], {"frames": 0, "changed_frames": 0,
                    "max_correction_deg": 0.0, "mean_correction_deg": 0.0}

    dof = len(samples[0])
    if dof == 0:
        raise ValueError("关节数组不能为空")
    original = []
    for frame_index, frame in enumerate(samples):
        if len(frame) != dof:
            raise ValueError(f"第 {frame_index} 帧关节数量不一致")
        values = [float(value) for value in frame]
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"第 {frame_index} 帧包含非有限关节角")
        original.append(values)

    result = [list(frame) for frame in original]
    radius = len(SG7_ORDER2_COEFFICIENTS) // 2
    first = max(radius, locked_edge_frames)
    last_exclusive = min(len(original) - radius,
                         len(original) - locked_edge_frames)
    correction_sum = 0.0
    correction_count = 0
    maximum = 0.0
    changed_frames = set()

    for frame_index in range(first, last_exclusive):
        for joint_index in range(dof):
            fitted = sum(
                coefficient * original[frame_index + offset][joint_index]
                for offset, coefficient in zip(
                    range(-radius, radius + 1), SG7_ORDER2_COEFFICIENTS)
            ) / SG7_ORDER2_DIVISOR
            correction = fitted - original[frame_index][joint_index]
            correction = max(-max_correction_deg,
                             min(max_correction_deg, correction))
            result[frame_index][joint_index] += correction
            absolute = abs(correction)
            correction_sum += absolute
            correction_count += 1
            maximum = max(maximum, absolute)
            if absolute > 1e-12:
                changed_frames.add(frame_index)

    report = {
        "frames": len(original),
        "changed_frames": len(changed_frames),
        "max_correction_deg": maximum,
        "mean_correction_deg": (
            correction_sum / correction_count if correction_count else 0.0),
    }
    return result, report


def smooth_dual_arm_trajectory(trajectory, locked_edge_frames=5,
                               max_correction_deg=0.3):
    """平滑播放器格式的双臂轨迹，保持时间戳和缺失的左臂数据。"""
    output = [
        {
            "t": point["t"],
            "left_deg": (list(point["left_deg"])
                         if point.get("left_deg") is not None else None),
            "right_deg": list(point["right_deg"]),
        }
        for point in trajectory
    ]
    reports = {}
    for key in ("left_deg", "right_deg"):
        present = [(index, point[key]) for index, point in enumerate(output)
                   if point.get(key) is not None]
        if not present:
            continue
        indices, samples = zip(*present)
        smoothed, report = smooth_joint_samples(
            samples, locked_edge_frames=locked_edge_frames,
            max_correction_deg=max_correction_deg)
        for index, joints in zip(indices, smoothed):
            output[index][key] = joints
        reports[key] = report
    return output, reports
