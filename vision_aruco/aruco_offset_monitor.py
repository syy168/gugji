#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ArUco 标记基准与偏移检测程序

功能:
  1. 通过相机实时检测场景中的 ArUco 标记
  2. 按 C 键保存当前帧所有标记位姿为基准 (baseline)，保存到 YAML 文件
  3. 实时计算并显示每个标记相对于基准的偏移量（平移 + 旋转）
  4. 可通过 --load 参数加载已有基准文件，继续监控偏移

用法:
  python3 aruco_offset_monitor.py
  python3 aruco_offset_monitor.py --load data/baseline_20260718.yaml
  python3 aruco_offset_monitor.py --marker-id 11 --dict DICT_5X5_100

依赖:
  - ROS2 Humble, rclpy
  - sensor_msgs, cv_bridge
  - OpenCV (cv2), numpy, pyyaml
"""

import argparse
import sys
from pathlib import Path
from datetime import datetime

import cv2
import cv_bridge
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


ARUCO_DICT_MAP = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
    "DICT_4X4_1000": cv2.aruco.DICT_4X4_1000,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
    "DICT_5X5_250": cv2.aruco.DICT_5X5_250,
    "DICT_5X5_1000": cv2.aruco.DICT_5X5_1000,
    "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
    "DICT_6X6_100": cv2.aruco.DICT_6X6_100,
    "DICT_6X6_250": cv2.aruco.DICT_6X6_250,
    "DICT_6X6_1000": cv2.aruco.DICT_6X6_1000,
    "DICT_7X7_50": cv2.aruco.DICT_7X7_50,
    "DICT_7X7_100": cv2.aruco.DICT_7X7_100,
    "DICT_7X7_250": cv2.aruco.DICT_7X7_250,
    "DICT_7X7_1000": cv2.aruco.DICT_7X7_1000,
}


class ArucoOffsetMonitor(Node):
    """ArUco 基准+偏移检测节点"""

    def __init__(self, dict_name="DICT_5X5_100", marker_length=0.05,
                 image_topic="/camera/color/image_raw",
                 info_topic="/camera/color/camera_info",
                 baseline_path=None):
        super().__init__("aruco_offset_monitor")

        self.marker_length = marker_length
        self.bridge = cv_bridge.CvBridge()

        # ArUco 检测器
        aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_MAP[dict_name])
        aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

        # 相机参数（从 CameraInfo 获取）
        self.camera_matrix = None
        self.dist_coeffs = None
        self.frame_shape = None

        # 基准数据: {marker_id: {"tvec": [x,y,z], "rvec": [rx,ry,rz]}}
        self.baseline = {}
        self.baseline_path = None

        # 如果提供了基准文件路径，直接加载
        if baseline_path:
            self.load_baseline(baseline_path)

        # 订阅相机
        self.info_sub = self.create_subscription(
            CameraInfo, info_topic, self.info_callback, 1
        )
        self.image_sub = self.create_subscription(
            Image, image_topic, self.image_callback, 1
        )

        self.get_logger().info(
            f"ArUco 偏移检测已启动 (dict={dict_name}, marker_size={marker_length}m)"
        )
        self.get_logger().info(f"  图像话题: {image_topic}")
        if self.baseline:
            self.get_logger().info(f"  已加载基准: {len(self.baseline)} 个标记")
        else:
            self.get_logger().info("  按 C 键保存当前位姿为基准，按 R 键重置基准")

    def info_callback(self, msg: CameraInfo):
        """获取相机内参"""
        if self.camera_matrix is not None:
            return
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)
        self.frame_shape = (msg.height, msg.width)
        self.get_logger().info(
            f"已获取相机内参: {msg.width}x{msg.height}, "
            f"fx={msg.k[0]:.1f}, fy={msg.k[4]:.1f}"
        )

    def image_callback(self, msg: Image):
        """处理每帧图像"""
        if self.camera_matrix is None:
            return

        # ROS Image -> OpenCV
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        # 检测 ArUco 标记
        corners, ids, _ = self.detector.detectMarkers(frame)

        # 如果检测到标记，估计位姿并计算偏移
        detected = {}
        if ids is not None and len(ids) > 0:
            # 用 flatten() 将 (N,1,2) -> (N,2) 等
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners, self.marker_length, self.camera_matrix, self.dist_coeffs
            )

            for i, marker_id in enumerate(ids.flatten()):
                mid = int(marker_id)
                rvec = rvecs[i].flatten()  # (3,)
                tvec = tvecs[i].flatten()  # (3,)
                detected[mid] = {"tvec": tvec, "rvec": rvec}

                # 绘制坐标轴
                cv2.drawFrameAxes(
                    frame, self.camera_matrix, self.dist_coeffs,
                    rvec, tvec, self.marker_length * 1.5
                )

        # 绘制标记边框和 ID
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

        # 在图像上叠加信息
        overlay = self._build_overlay(detected)
        self._draw_overlay(frame, overlay)

        # 显示
        cv2.imshow("ArUco Offset Monitor", frame)
        key = cv2.waitKey(1) & 0xFF

        # 键盘处理
        if key == ord("c") or key == ord("C"):
            if detected:
                self._save_as_baseline(detected)
            else:
                self.get_logger().warn("未检测到任何标记，无法保存基准")

        elif key == ord("r") or key == ord("R"):
            self.baseline.clear()
            self.baseline_path = None
            self.get_logger().info("基准已重置")

        elif key == ord("s") or key == ord("S"):
            if self.baseline:
                self._write_baseline_file()
            else:
                self.get_logger().warn("没有基准数据可保存")

    def _build_overlay(self, detected):
        """构建叠加显示的文本"""
        lines = []

        # 标题行
        baseline_status = f"已加载 ({len(self.baseline)} 个标记)" if self.baseline else "未设置"
        lines.append(f"Baseline: {baseline_status}")
        lines.append("")

        # 列出所有检测到的标记
        if detected:
            lines.append(f"检测到 {len(detected)} 个标记:")
            for mid, data in sorted(detected.items()):
                t = data["tvec"]
                lines.append(f"  ID {mid}:  X={t[0]:.3f}  Y={t[1]:.3f}  Z={t[2]:.3f}")

                # 如果在基准中，计算偏移
                if mid in self.baseline:
                    b = self.baseline[mid]
                    # 平移偏移 (米)
                    dt = t - b["tvec"]
                    dist = np.linalg.norm(dt)
                    # 旋转偏移 (度)
                    dr = np.rad2deg(rvec_diff_deg(data["rvec"], b["rvec"]))
                    max_dr = np.max(np.abs(dr))

                    lines.append(f"      偏移: ΔX={dt[0]:+.3f}  ΔY={dt[1]:+.3f}  ΔZ={dt[2]:+.3f}")
                    lines.append(f"      距离: {dist:.3f} m  | 转角: {max_dr:.1f} deg")
                else:
                    lines.append(f"      (无基准)")
        else:
            lines.append("未检测到标记")

        lines.append("")
        lines.append("[C] 保存基准  [R] 重置  [S] 保存文件  [Q] 退出")

        return lines

    def _draw_overlay(self, frame, lines):
        """在图像左上角叠加文本"""
        h, w = frame.shape[:2]
        # 半透明背景
        overlay_bg = np.zeros((min(len(lines) * 22 + 20, h), min(520, w), 3), dtype=np.uint8)
        overlay_bg[:] = (0, 0, 0)
        frame[10:10 + overlay_bg.shape[0], 10:10 + overlay_bg.shape[1]] = \
            cv2.addWeighted(
                frame[10:10 + overlay_bg.shape[0], 10:10 + overlay_bg.shape[1]],
                0.3, overlay_bg, 0.7, 0
            )

        for i, line in enumerate(lines):
            y = 30 + i * 20
            color = (0, 255, 0) if "偏移" in line or "距离" in line else \
                    (0, 255, 255) if "Baseline" in line else \
                    (255, 255, 255) if "检测到" in line or "标记" in line else \
                    (180, 180, 180)
            cv2.putText(frame, line, (18, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    def _save_as_baseline(self, detected):
        """将当前检测结果保存为基准"""
        self.baseline = {}
        for mid, data in detected.items():
            self.baseline[mid] = {
                "tvec": data["tvec"].copy(),
                "rvec": data["rvec"].copy(),
            }
        self.get_logger().info(
            f"基准已保存: {len(self.baseline)} 个标记 "
            f"({', '.join(str(k) for k in sorted(self.baseline.keys()))})"
        )
        # 自动保存到文件
        self._write_baseline_file()

    def _write_baseline_file(self):
        """将基准数据写入 YAML 文件"""
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        data_dir = Path(__file__).resolve().parent.parent / "data"
        data_dir.mkdir(parents=True, exist_ok=True)
        filepath = data_dir / f"aruco_baseline_{ts}.yaml"

        yaml_data = {
            "created": ts,
            "marker_length_m": self.marker_length,
            "camera_matrix": self.camera_matrix.tolist() if self.camera_matrix is not None else None,
            "markers": {},
        }
        for mid, data in sorted(self.baseline.items()):
            yaml_data["markers"][str(mid)] = {
                "tvec": [round(float(v), 4) for v in data["tvec"]],
                "rvec": [round(float(v), 4) for v in data["rvec"]],
            }

        with open(filepath, "w", encoding="utf-8") as f:
            yaml.dump(yaml_data, f, default_flow_style=None, indent=2, allow_unicode=True)

        self.baseline_path = filepath
        self.get_logger().info(f"基准文件已保存: {filepath}")

    def load_baseline(self, filepath):
        """从 YAML 文件加载基准数据"""
        path = Path(filepath)
        if not path.exists():
            self.get_logger().error(f"基准文件不存在: {filepath}")
            return

        with open(path, "r", encoding="utf-8") as f:
            yaml_data = yaml.safe_load(f)

        self.baseline = {}
        for mid_str, data in yaml_data.get("markers", {}).items():
            mid = int(mid_str)
            self.baseline[mid] = {
                "tvec": np.array(data["tvec"], dtype=np.float64),
                "rvec": np.array(data["rvec"], dtype=np.float64),
            }

        self.baseline_path = path
        self.marker_length = yaml_data.get("marker_length_m", self.marker_length)
        self.get_logger().info(
            f"已加载基准文件: {path} ({len(self.baseline)} 个标记)"
        )


def rvec_diff_deg(rvec_a, rvec_b):
    """计算两个旋转向量的差值，返回角度向量 (弧度)"""
    # 简单差值（对于小幅旋转有效）
    return rvec_a - rvec_b


def main():
    parser = argparse.ArgumentParser(description="ArUco 标记基准与偏移检测")
    parser.add_argument("--dict", type=str, default="DICT_5X5_100",
                        choices=list(ARUCO_DICT_MAP.keys()),
                        help="ArUco 字典类型")
    parser.add_argument("--marker-length", type=float, default=0.05,
                        help="标记边长 (米), 默认 0.05")
    parser.add_argument("--image-topic", type=str,
                        default="/camera/color/image_raw",
                        help="图像话题")
    parser.add_argument("--info-topic", type=str,
                        default="/camera/color/camera_info",
                        help="相机信息话题")
    parser.add_argument("--load", type=str, default=None,
                        help="加载已有的基准 YAML 文件")
    args = parser.parse_args()

    rclpy.init()

    try:
        node = ArucoOffsetMonitor(
            dict_name=args.dict,
            marker_length=args.marker_length,
            image_topic=args.image_topic,
            info_topic=args.info_topic,
            baseline_path=args.load,
        )
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n退出程序")
    finally:
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
