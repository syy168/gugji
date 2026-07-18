#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""ArUco 可视化、基准采集和偏移记录工具。

按键:
  C  连续采集多帧并建立稳健基准
  P  保存原图、标注图、YAML 和 JSON
  S  保存当前 YAML 和 JSON 结果
  R  清除基准
  Q  退出
"""

import argparse
import csv
import json
import time
from collections import defaultdict, deque
from datetime import datetime
from pathlib import Path

import cv2
import cv_bridge
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


ARUCO_DICT_MAP = {
    name: getattr(cv2.aruco, name)
    for name in (
        "DICT_4X4_50", "DICT_4X4_100", "DICT_4X4_250", "DICT_4X4_1000",
        "DICT_5X5_50", "DICT_5X5_100", "DICT_5X5_250", "DICT_5X5_1000",
        "DICT_6X6_50", "DICT_6X6_100", "DICT_6X6_250", "DICT_6X6_1000",
        "DICT_7X7_50", "DICT_7X7_100", "DICT_7X7_250", "DICT_7X7_1000",
    )
}

RESULT_DIR = Path(__file__).resolve().parent.parent / "results"
WINDOW_NAME = "ArUco Pose and Offset Monitor"
POSE_HISTORY_SIZE = 20


def rotation_delta(rvec_current, rvec_reference):
    """返回 reference -> current 的相对旋转矩阵、旋转向量和旋转角。"""
    r_current, _ = cv2.Rodrigues(np.asarray(rvec_current, dtype=np.float64))
    r_reference, _ = cv2.Rodrigues(np.asarray(rvec_reference, dtype=np.float64))
    r_delta = r_current @ r_reference.T
    delta_rvec, _ = cv2.Rodrigues(r_delta)
    delta_rvec = delta_rvec.reshape(3)
    angle_deg = float(np.linalg.norm(delta_rvec) * 180.0 / np.pi)
    return r_delta, delta_rvec, angle_deg


def rotation_matrix_to_rpy_deg(rotation):
    """旋转矩阵转 XYZ 固定轴 roll/pitch/yaw，仅用于显示。"""
    sy = np.hypot(rotation[0, 0], rotation[1, 0])
    singular = sy < 1e-8
    if not singular:
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        pitch = np.arctan2(-rotation[2, 0], sy)
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = np.arctan2(-rotation[1, 2], rotation[1, 1])
        pitch = np.arctan2(-rotation[2, 0], sy)
        yaw = 0.0
    return np.rad2deg([roll, pitch, yaw])


def rotation_matrix_to_quaternion(rotation):
    """旋转矩阵转四元数 [x, y, z, w]。"""
    matrix = np.asarray(rotation, dtype=np.float64)
    trace = np.trace(matrix)
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(matrix)))
        if index == 0:
            scale = np.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
            w = (matrix[2, 1] - matrix[1, 2]) / scale
            x = 0.25 * scale
            y = (matrix[0, 1] + matrix[1, 0]) / scale
            z = (matrix[0, 2] + matrix[2, 0]) / scale
        elif index == 1:
            scale = np.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
            w = (matrix[0, 2] - matrix[2, 0]) / scale
            x = (matrix[0, 1] + matrix[1, 0]) / scale
            y = 0.25 * scale
            z = (matrix[1, 2] + matrix[2, 1]) / scale
        else:
            scale = np.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
            w = (matrix[1, 0] - matrix[0, 1]) / scale
            x = (matrix[0, 2] + matrix[2, 0]) / scale
            y = (matrix[1, 2] + matrix[2, 1]) / scale
            z = 0.25 * scale
    quaternion = np.array([x, y, z, w], dtype=np.float64)
    return quaternion / np.linalg.norm(quaternion)


def average_rotations(rvecs):
    """通过投影到 SO(3) 对多帧旋转矩阵做稳健平均。"""
    matrix_sum = np.zeros((3, 3), dtype=np.float64)
    for rvec in rvecs:
        rotation, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))
        matrix_sum += rotation
    u, _, vt = np.linalg.svd(matrix_sum)
    average = u @ vt
    if np.linalg.det(average) < 0:
        u[:, -1] *= -1
        average = u @ vt
    rvec, _ = cv2.Rodrigues(average)
    return rvec.reshape(3)


class ArucoOffsetMonitor(Node):
    """ArUco 实时检测、质量评估、基准采集和结果保存节点。"""

    def __init__(self, dict_name="DICT_5X5_100", marker_length=0.05,
                 image_topic="/camera/color/image_raw",
                 info_topic="/camera/color/camera_info", baseline_path=None,
                 marker_id=None, baseline_frames=30, filter_alpha=0.25,
                 max_reprojection_error=2.5, record_csv=False):
        super().__init__("aruco_offset_monitor")
        self.dict_name = dict_name
        self.marker_length = marker_length
        self.image_topic = image_topic
        self.info_topic = info_topic
        self.marker_id = marker_id
        self.baseline_frames = max(5, baseline_frames)
        self.filter_alpha = float(np.clip(filter_alpha, 0.01, 1.0))
        self.max_reprojection_error = max_reprojection_error
        self.bridge = cv_bridge.CvBridge()

        aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_MAP[dict_name])
        aruco_params = cv2.aruco.DetectorParameters()
        aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

        self.camera_matrix = None
        self.dist_coeffs = None
        self.camera_frame = ""
        self.frame_shape = None
        self.baseline = {}
        self.baseline_path = None
        self.filtered = {}
        self.pose_history = defaultdict(lambda: deque(maxlen=POSE_HISTORY_SIZE))
        self.baseline_samples = defaultdict(list)
        self.collecting_baseline = False
        self.baseline_collection_count = 0
        self.latest_raw_frame = None
        self.latest_annotated_frame = None
        self.latest_detected = {}
        self.frame_count = 0
        self.fps = 0.0
        self._fps_started = time.monotonic()
        self.record_csv = record_csv
        self.csv_path = None

        RESULT_DIR.mkdir(parents=True, exist_ok=True)
        if baseline_path:
            self.load_baseline(baseline_path)

        self.info_sub = self.create_subscription(
            CameraInfo, info_topic, self.info_callback, 1)
        self.image_sub = self.create_subscription(
            Image, image_topic, self.image_callback, 1)

        target = "all" if marker_id is None else str(marker_id)
        self.get_logger().info(
            f"ArUco monitor started: dict={dict_name}, marker={marker_length}m, "
            f"target_id={target}")
        self.get_logger().info("Keys: C=baseline P=snapshot S=result R=reset Q=quit")

    def info_callback(self, msg: CameraInfo):
        if self.camera_matrix is not None:
            return
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)
        self.frame_shape = (msg.height, msg.width)
        self.camera_frame = msg.header.frame_id
        self.get_logger().info(
            f"Camera intrinsics: {msg.width}x{msg.height}, "
            f"fx={msg.k[0]:.1f}, fy={msg.k[4]:.1f}, frame={self.camera_frame}")

    def _marker_object_points(self):
        half = self.marker_length / 2.0
        return np.array([
            [-half, half, 0.0], [half, half, 0.0],
            [half, -half, 0.0], [-half, -half, 0.0],
        ], dtype=np.float32)

    def _reprojection_error(self, corners, rvec, tvec):
        projected, _ = cv2.projectPoints(
            self._marker_object_points(), rvec, tvec,
            self.camera_matrix, self.dist_coeffs)
        observed = np.asarray(corners, dtype=np.float64).reshape(4, 2)
        projected = projected.reshape(4, 2)
        return float(np.sqrt(np.mean(np.sum((observed - projected) ** 2, axis=1))))

    def _filter_pose(self, marker_id, tvec, rvec):
        previous = self.filtered.get(marker_id)
        if previous is None:
            filtered_t = tvec.copy()
            filtered_r = rvec.copy()
        else:
            alpha = self.filter_alpha
            filtered_t = previous["tvec"] + alpha * (tvec - previous["tvec"])
            previous_rotation, _ = cv2.Rodrigues(previous["rvec"])
            current_rotation, _ = cv2.Rodrigues(rvec)
            relative = current_rotation @ previous_rotation.T
            relative_rvec, _ = cv2.Rodrigues(relative)
            step_rotation, _ = cv2.Rodrigues(relative_rvec * alpha)
            filtered_rotation = step_rotation @ previous_rotation
            filtered_r, _ = cv2.Rodrigues(filtered_rotation)
            filtered_r = filtered_r.reshape(3)
        self.filtered[marker_id] = {"tvec": filtered_t, "rvec": filtered_r}
        return filtered_t, filtered_r

    def _pose_stability_mm(self, marker_id, tvec):
        history = self.pose_history[marker_id]
        history.append(tvec.copy())
        if len(history) < 5:
            return None
        samples = np.asarray(history)
        return float(np.max(np.std(samples, axis=0)) * 1000.0)

    def _estimate_markers(self, frame):
        corners, ids, _ = self.detector.detectMarkers(frame)
        detected = {}
        if ids is None or len(ids) == 0:
            return detected, corners, ids

        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
            corners, self.marker_length, self.camera_matrix, self.dist_coeffs)
        for index, marker_value in enumerate(ids.flatten()):
            marker_id = int(marker_value)
            if self.marker_id is not None and marker_id != self.marker_id:
                continue
            raw_rvec = rvecs[index].reshape(3)
            raw_tvec = tvecs[index].reshape(3)
            tvec, rvec = self._filter_pose(marker_id, raw_tvec, raw_rvec)
            reprojection_error = self._reprojection_error(
                corners[index], raw_rvec, raw_tvec)
            corner_points = np.asarray(corners[index]).reshape(4, 2)
            side_lengths = np.linalg.norm(
                corner_points - np.roll(corner_points, -1, axis=0), axis=1)
            stability_mm = self._pose_stability_mm(marker_id, tvec)
            quality_ok = reprojection_error <= self.max_reprojection_error
            detected[marker_id] = {
                "tvec": tvec,
                "rvec": rvec,
                "raw_tvec": raw_tvec,
                "raw_rvec": raw_rvec,
                "reprojection_error_px": reprojection_error,
                "marker_size_px": float(np.mean(side_lengths)),
                "stability_mm": stability_mm,
                "quality_ok": quality_ok,
            }
        return detected, corners, ids

    def image_callback(self, msg: Image):
        if self.camera_matrix is None:
            return
        raw_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        annotated = raw_frame.copy()
        detected, corners, ids = self._estimate_markers(raw_frame)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
        for marker_id, data in detected.items():
            cv2.drawFrameAxes(
                annotated, self.camera_matrix, self.dist_coeffs,
                data["rvec"], data["tvec"], self.marker_length * 0.75)

        self._update_fps()
        if self.collecting_baseline:
            self._collect_baseline_frame(detected)
        self._draw_overlay(annotated, self._build_overlay(detected))

        self.latest_raw_frame = raw_frame.copy()
        self.latest_annotated_frame = annotated.copy()
        self.latest_detected = detected
        if self.record_csv:
            self._append_csv(detected, msg.header.stamp.sec, msg.header.stamp.nanosec)

        cv2.imshow(WINDOW_NAME, annotated)
        self._handle_key(cv2.waitKey(1) & 0xFF)

    def _update_fps(self):
        self.frame_count += 1
        elapsed = time.monotonic() - self._fps_started
        if elapsed >= 1.0:
            self.fps = self.frame_count / elapsed
            self.frame_count = 0
            self._fps_started = time.monotonic()

    def _build_overlay(self, detected):
        target = "ALL" if self.marker_id is None else str(self.marker_id)
        baseline_text = f"{len(self.baseline)} marker(s)" if self.baseline else "NONE"
        lines = [
            (f"FPS {self.fps:.1f} | Target {target} | Baseline {baseline_text}", "title")
        ]
        if self.collecting_baseline:
            lines.append((
                f"COLLECTING BASELINE {self.baseline_collection_count}/{self.baseline_frames}",
                "warning"))
        if not detected:
            lines.append(("No target marker detected", "bad"))

        for marker_id, data in sorted(detected.items()):
            tvec = data["tvec"]
            stability = data["stability_mm"]
            stability_text = "warming" if stability is None else f"{stability:.2f}mm"
            status = "OK" if data["quality_ok"] else "LOW QUALITY"
            lines.append((
                f"ID {marker_id} {status} | XYZ {tvec[0]:+.4f} {tvec[1]:+.4f} {tvec[2]:+.4f} m",
                "good" if data["quality_ok"] else "bad"))
            lines.append((
                f"  reproj {data['reprojection_error_px']:.2f}px | "
                f"size {data['marker_size_px']:.0f}px | stability {stability_text}", "normal"))
            if marker_id in self.baseline:
                baseline = self.baseline[marker_id]
                dt = tvec - baseline["tvec"]
                r_delta, _, angle_deg = rotation_delta(data["rvec"], baseline["rvec"])
                rpy_deg = rotation_matrix_to_rpy_deg(r_delta)
                lines.append((
                    f"  dXYZ {dt[0]*1000:+.1f} {dt[1]*1000:+.1f} {dt[2]*1000:+.1f} mm | "
                    f"angle {angle_deg:.2f}deg", "offset"))
                lines.append((
                    f"  dRPY {rpy_deg[0]:+.2f} {rpy_deg[1]:+.2f} {rpy_deg[2]:+.2f} deg",
                    "offset"))
        lines.append(("[C] baseline [P] snapshot [S] result [R] reset [Q] quit", "help"))
        return lines

    def _draw_overlay(self, frame, lines):
        height, width = frame.shape[:2]
        panel_width = min(720, width - 20)
        panel_height = min(18 + len(lines) * 23, height - 20)
        region = frame[10:10 + panel_height, 10:10 + panel_width]
        black = np.zeros_like(region)
        frame[10:10 + panel_height, 10:10 + panel_width] = cv2.addWeighted(
            region, 0.30, black, 0.70, 0)
        colors = {
            "title": (0, 255, 255), "good": (0, 255, 0),
            "bad": (0, 80, 255), "warning": (0, 165, 255),
            "offset": (255, 255, 0), "help": (200, 200, 200),
            "normal": (235, 235, 235),
        }
        for index, (line, style) in enumerate(lines):
            y = 31 + index * 23
            if y >= height - 5:
                break
            cv2.putText(frame, line, (18, y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.53, colors.get(style, (255, 255, 255)), 1, cv2.LINE_AA)

    def _handle_key(self, key):
        if key in (ord("c"), ord("C")):
            self._start_baseline_collection()
        elif key in (ord("p"), ord("P")):
            self._save_snapshot_bundle()
        elif key in (ord("s"), ord("S")):
            self._save_current_result(include_images=False)
        elif key in (ord("r"), ord("R")):
            self.baseline.clear()
            self.baseline_samples.clear()
            self.collecting_baseline = False
            self.baseline_path = None
            self.get_logger().info("Baseline reset")
        elif key in (ord("q"), ord("Q")):
            self.get_logger().info("Quit requested")
            rclpy.shutdown()

    def _start_baseline_collection(self):
        self.baseline_samples.clear()
        self.baseline_collection_count = 0
        self.collecting_baseline = True
        self.get_logger().info(
            f"Collecting {self.baseline_frames} valid frames for baseline; keep camera and marker still")

    def _collect_baseline_frame(self, detected):
        valid = {
            marker_id: data for marker_id, data in detected.items()
            if data["quality_ok"]
        }
        if not valid:
            return
        for marker_id, data in valid.items():
            self.baseline_samples[marker_id].append({
                "tvec": data["raw_tvec"].copy(),
                "rvec": data["raw_rvec"].copy(),
            })
        self.baseline_collection_count += 1
        if self.baseline_collection_count >= self.baseline_frames:
            self._finish_baseline_collection()

    def _finish_baseline_collection(self):
        new_baseline = {}
        minimum_samples = max(5, int(self.baseline_frames * 0.7))
        for marker_id, samples in self.baseline_samples.items():
            if len(samples) < minimum_samples:
                self.get_logger().warn(
                    f"ID {marker_id}: only {len(samples)} valid samples, baseline skipped")
                continue
            translations = np.asarray([sample["tvec"] for sample in samples])
            median = np.median(translations, axis=0)
            distances = np.linalg.norm(translations - median, axis=1)
            median_distance = np.median(distances)
            mad = np.median(np.abs(distances - median_distance))
            threshold = max(0.001, median_distance + 3.0 * max(mad, 1e-6))
            inliers = distances <= threshold
            inlier_samples = [sample for sample, keep in zip(samples, inliers) if keep]
            inlier_translations = translations[inliers]
            new_baseline[marker_id] = {
                "tvec": np.mean(inlier_translations, axis=0),
                "rvec": average_rotations([sample["rvec"] for sample in inlier_samples]),
                "sample_count": len(inlier_samples),
                "translation_std_m": np.std(inlier_translations, axis=0),
            }
        self.collecting_baseline = False
        if not new_baseline:
            self.get_logger().error("Baseline collection failed: no marker had enough valid samples")
            return
        self.baseline = new_baseline
        path = self._write_baseline_file()
        self.get_logger().info(
            f"Baseline ready: IDs {sorted(self.baseline)}, saved to {path}")

    def _baseline_document(self):
        document = {
            "schema_version": 2,
            "created": datetime.now().isoformat(timespec="milliseconds"),
            "pose_convention": "T_camera_marker",
            "camera_frame": self.camera_frame,
            "dictionary": self.dict_name,
            "marker_length_m": self.marker_length,
            "camera_matrix": self.camera_matrix.tolist() if self.camera_matrix is not None else None,
            "distortion_coefficients": self.dist_coeffs.tolist() if self.dist_coeffs is not None else None,
            "markers": {},
        }
        for marker_id, data in sorted(self.baseline.items()):
            rotation, _ = cv2.Rodrigues(data["rvec"])
            document["markers"][str(marker_id)] = {
                "translation_m": np.asarray(data["tvec"]).tolist(),
                "rotation_vector_rad": np.asarray(data["rvec"]).tolist(),
                "quaternion_xyzw": rotation_matrix_to_quaternion(rotation).tolist(),
                "sample_count": int(data.get("sample_count", 1)),
                "translation_std_m": np.asarray(
                    data.get("translation_std_m", [0.0, 0.0, 0.0])).tolist(),
            }
        return document

    def _write_baseline_file(self):
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        path = RESULT_DIR / f"aruco_baseline_{timestamp}.yaml"
        with open(path, "w", encoding="utf-8") as stream:
            yaml.safe_dump(self._baseline_document(), stream, sort_keys=False,
                           allow_unicode=True)
        self.baseline_path = path
        return path

    def _result_document(self):
        document = {
            "schema_version": 2,
            "created": datetime.now().isoformat(timespec="milliseconds"),
            "pose_convention": "T_camera_marker",
            "camera_frame": self.camera_frame,
            "image_topic": self.image_topic,
            "dictionary": self.dict_name,
            "marker_length_m": self.marker_length,
            "baseline_file": str(self.baseline_path) if self.baseline_path else None,
            "markers": {},
        }
        for marker_id, data in sorted(self.latest_detected.items()):
            rotation, _ = cv2.Rodrigues(data["rvec"])
            item = {
                "translation_m": data["tvec"].tolist(),
                "rotation_vector_rad": data["rvec"].tolist(),
                "quaternion_xyzw": rotation_matrix_to_quaternion(rotation).tolist(),
                "rpy_deg": rotation_matrix_to_rpy_deg(rotation).tolist(),
                "reprojection_error_px": data["reprojection_error_px"],
                "marker_size_px": data["marker_size_px"],
                "stability_mm": data["stability_mm"],
                "quality_ok": data["quality_ok"],
            }
            if marker_id in self.baseline:
                baseline = self.baseline[marker_id]
                delta_rotation, delta_rvec, delta_angle = rotation_delta(
                    data["rvec"], baseline["rvec"])
                item["offset"] = {
                    "translation_m": (data["tvec"] - baseline["tvec"]).tolist(),
                    "rotation_vector_rad": delta_rvec.tolist(),
                    "quaternion_xyzw": rotation_matrix_to_quaternion(delta_rotation).tolist(),
                    "rpy_deg": rotation_matrix_to_rpy_deg(delta_rotation).tolist(),
                    "rotation_angle_deg": delta_angle,
                }
            document["markers"][str(marker_id)] = item
        return document

    def _new_result_directory(self):
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        directory = RESULT_DIR / timestamp
        directory.mkdir(parents=True, exist_ok=False)
        return directory

    def _save_current_result(self, include_images):
        if not self.latest_detected:
            self.get_logger().warn("No marker result to save")
            return None
        directory = self._new_result_directory()
        document = self._result_document()
        with open(directory / "result.yaml", "w", encoding="utf-8") as stream:
            yaml.safe_dump(document, stream, sort_keys=False, allow_unicode=True)
        with open(directory / "result.json", "w", encoding="utf-8") as stream:
            json.dump(document, stream, ensure_ascii=False, indent=2)
        if include_images:
            cv2.imwrite(str(directory / "raw.png"), self.latest_raw_frame)
            cv2.imwrite(str(directory / "annotated.png"), self.latest_annotated_frame)
        self.get_logger().info(f"Result saved: {directory}")
        return directory

    def _save_snapshot_bundle(self):
        self._save_current_result(include_images=True)

    def _append_csv(self, detected, stamp_sec, stamp_nanosec):
        if not detected:
            return
        if self.csv_path is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.csv_path = RESULT_DIR / f"aruco_log_{timestamp}.csv"
            with open(self.csv_path, "w", newline="", encoding="utf-8") as stream:
                csv.writer(stream).writerow([
                    "ros_time_s", "marker_id", "x_m", "y_m", "z_m",
                    "rx_rad", "ry_rad", "rz_rad", "reprojection_error_px",
                    "stability_mm", "quality_ok", "dx_m", "dy_m", "dz_m",
                    "rotation_angle_deg",
                ])
            self.get_logger().info(f"CSV recording: {self.csv_path}")
        ros_time = stamp_sec + stamp_nanosec * 1e-9
        with open(self.csv_path, "a", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            for marker_id, data in sorted(detected.items()):
                dt = ["", "", ""]
                angle = ""
                if marker_id in self.baseline:
                    dt = data["tvec"] - self.baseline[marker_id]["tvec"]
                    _, _, angle = rotation_delta(
                        data["rvec"], self.baseline[marker_id]["rvec"])
                writer.writerow([
                    f"{ros_time:.9f}", marker_id, *data["tvec"], *data["rvec"],
                    data["reprojection_error_px"], data["stability_mm"],
                    data["quality_ok"], *dt, angle,
                ])

    def load_baseline(self, filepath):
        path = Path(filepath)
        if not path.exists():
            self.get_logger().error(f"Baseline does not exist: {filepath}")
            return
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream) or {}
        loaded = {}
        for marker_text, data in document.get("markers", {}).items():
            # 兼容旧版 tvec/rvec 和新版字段。
            translation = data.get("translation_m", data.get("tvec"))
            rotation_vector = data.get("rotation_vector_rad", data.get("rvec"))
            if translation is None or rotation_vector is None:
                continue
            loaded[int(marker_text)] = {
                "tvec": np.asarray(translation, dtype=np.float64),
                "rvec": np.asarray(rotation_vector, dtype=np.float64),
                "sample_count": int(data.get("sample_count", 1)),
                "translation_std_m": np.asarray(
                    data.get("translation_std_m", [0.0, 0.0, 0.0]), dtype=np.float64),
            }
        self.baseline = loaded
        self.baseline_path = path
        self.marker_length = float(document.get("marker_length_m", self.marker_length))
        self.get_logger().info(f"Loaded baseline: {path} ({len(loaded)} marker(s))")


def main():
    parser = argparse.ArgumentParser(description="ArUco pose visualization and offset monitor")
    parser.add_argument("--dict", default="DICT_5X5_100", choices=ARUCO_DICT_MAP.keys())
    parser.add_argument("--marker-length", type=float, default=0.05,
                        help="physical marker side length in metres")
    parser.add_argument("--marker-id", type=int, default=None,
                        help="only evaluate this marker ID")
    parser.add_argument("--image-topic", default="/camera/color/image_raw")
    parser.add_argument("--info-topic", default="/camera/color/camera_info")
    parser.add_argument("--load", default=None, help="baseline YAML to load")
    parser.add_argument("--baseline-frames", type=int, default=30)
    parser.add_argument("--filter-alpha", type=float, default=0.25,
                        help="EMA factor in range (0,1], larger follows faster")
    parser.add_argument("--max-reprojection-error", type=float, default=2.5,
                        help="maximum valid corner reprojection RMSE in pixels")
    parser.add_argument("--record-csv", action="store_true",
                        help="continuously append detected poses to CSV")
    args = parser.parse_args()

    rclpy.init()
    try:
        node = ArucoOffsetMonitor(
            dict_name=args.dict,
            marker_length=args.marker_length,
            image_topic=args.image_topic,
            info_topic=args.info_topic,
            baseline_path=args.load,
            marker_id=args.marker_id,
            baseline_frames=args.baseline_frames,
            filter_alpha=args.filter_alpha,
            max_reprojection_error=args.max_reprojection_error,
            record_csv=args.record_csv,
        )
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nExit")
    finally:
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
