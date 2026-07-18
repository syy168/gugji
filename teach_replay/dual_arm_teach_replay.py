#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
双臂关节轨迹录制与回放程序

功能:
  1. 录制模式: 同时录制双臂(左/右)关节角度，保存为文件
  2. 回放模式: 加载已录制的轨迹文件，分步确认后回放

使用方式:
  # 录制
  python3 dual_arm_teach_replay.py record

  # 回放
  python3 dual_arm_teach_replay.py replay

依赖:
  - ROS2 Humble
  - rclpy, sensor_msgs
  - rm_ros_interfaces (Movej)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rm_ros_interfaces.msg import Movej
import math
import time
import os
import json
import csv
import select
import sys
import threading
from datetime import datetime
from pathlib import Path


# ============================================================
DEFAULT_LEFT_NS = "left_arm_controller"
DEFAULT_RIGHT_NS = "right_arm_controller"
RECORD_DIR = Path(__file__).resolve().parent.parent / "data"

# 关节数
DOF = 6
# 录制频率 (Hz)
RECORD_HZ = 50
RECORD_INTERVAL = 1.0 / RECORD_HZ
# 回放时每个点位的等待时间 (秒)
REPLAY_POINT_INTERVAL = 0.05
# 移动到起点的步数
MOVE_TO_START_SEGMENTS = 100


# ============================================================
# 工具函数
# ============================================================
def rad_to_deg(rad_list):
    return [math.degrees(r) for r in rad_list]


def deg_to_rad(deg_list):
    return [math.radians(d) for d in deg_list]


def format_joints(deg_list):
    return "  ".join(f"J{i+1}:{deg_list[i]:8.2f}" for i in range(min(len(deg_list), DOF)))


# ============================================================
# 录制节点
# ============================================================
class DualArmRecorder(Node):
    def __init__(self, left_ns=DEFAULT_LEFT_NS, right_ns=DEFAULT_RIGHT_NS):
        super().__init__("dual_arm_recorder")
        self.left_ns = left_ns
        self.right_ns = right_ns

        # 当前关节状态 (弧度)
        self.left_joints = []
        self.right_joints = []
        self.has_left = False
        self.has_right = False

        # 录制数据缓存
        self.recording = False
        self.rec_start_time = 0.0
        self.recorded_data = []  # [(timestamp_ns, left_deg[6], right_deg[6]), ...]

        # 订阅关节状态
        self.create_subscription(JointState, f"/{left_ns}/joint_states",
                                 lambda msg: self._joint_cb(msg, "left"), 10)
        self.create_subscription(JointState, f"/{right_ns}/joint_states",
                                 lambda msg: self._joint_cb(msg, "right"), 10)

        # 录制定时器
        self.create_timer(RECORD_INTERVAL, self._record_tick)

        # 确保数据目录存在
        RECORD_DIR.mkdir(parents=True, exist_ok=True)

    def _joint_cb(self, msg, side):
        if len(msg.position) >= DOF:
            if side == "left":
                self.left_joints = list(msg.position[:DOF])
                self.has_left = True
            else:
                self.right_joints = list(msg.position[:DOF])
                self.has_right = True

    def _record_tick(self):
        if not self.recording:
            return
        if not self.has_left or not self.has_right:
            return
        t = self.get_clock().now().nanoseconds
        self.recorded_data.append((
            t,
            rad_to_deg(self.left_joints),
            rad_to_deg(self.right_joints),
        ))

    def start_recording(self):
        if self.recording:
            self.get_logger().warn("已在录制中")
            return
        self.recorded_data.clear()
        self.recording = True
        self.rec_start_time = self.get_clock().now().nanoseconds
        self.get_logger().info("=== 开始录制 ===")

    def stop_recording(self):
        if not self.recording:
            self.get_logger().warn("未在录制")
            return
        self.recording = False
        duration_ns = self.get_clock().now().nanoseconds - self.rec_start_time
        count = len(self.recorded_data)
        self.get_logger().info(f"=== 停止录制: {count} 帧, {duration_ns/1e9:.2f} 秒 ===")

    def save_to_file(self, filepath=None):
        if not self.recorded_data:
            self.get_logger().warn("没有数据可保存")
            return None
        if filepath is None:
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            filepath = RECORD_DIR / f"dual_arm_trajectory_{ts}.jsonl"
        else:
            filepath = Path(filepath)

        t0 = self.recorded_data[0][0]
        with open(filepath, "w", encoding="utf-8") as f:
            for t_ns, ldeg, rdeg in self.recorded_data:
                rel_s = (t_ns - t0) / 1e9
                record = {
                    "t": round(rel_s, 3),
                    "left": [round(d, 4) for d in ldeg],
                    "right": [round(d, 4) for d in rdeg],
                }
                f.write(json.dumps(record) + "\n")

        self.get_logger().info(f"已保存 {len(self.recorded_data)} 帧到 {filepath}")
        return str(filepath)

    def get_status_text(self):
        lines = []
        lines.append(f"状态: {'● 录制中' if self.recording else '○ 待机'}")
        lines.append(f"左臂: {'已连接' if self.has_left else '等待...'}")
        lines.append(f"右臂: {'已连接' if self.has_right else '等待...'}")
        lines.append(f"已录帧数: {len(self.recorded_data)}")
        if self.has_left:
            lines.append(f"左关节: {format_joints(rad_to_deg(self.left_joints))}")
        if self.has_right:
            lines.append(f"右关节: {format_joints(rad_to_deg(self.right_joints))}")
        return "\n".join(lines)


# ============================================================
# 回放节点
# ============================================================
class DualArmPlayer(Node):
    def __init__(self, filepath, left_ns=DEFAULT_LEFT_NS, right_ns=DEFAULT_RIGHT_NS):
        super().__init__("dual_arm_player")
        self.left_ns = left_ns
        self.right_ns = right_ns

        # 加载轨迹
        self.filepath = Path(filepath)
        self.trajectory = self._load_trajectory()
        if not self.trajectory:
            raise RuntimeError(f"无法加载轨迹: {filepath}")

        # 当前关节状态
        self.current_joints = {}  # { "l_joint1": rad, ... }
        self._got_initial = False

        # 发布 MoveJ 指令 (双臂)
        self.left_pub = self.create_publisher(Movej, f"{left_ns}/rm_driver/movej_cmd", 10)
        self.right_pub = self.create_publisher(Movej, f"{right_ns}/rm_driver/movej_cmd", 10)

        # 订阅关节状态 (全局 /joint_states, 用名称前缀区分)
        self.create_subscription(JointState, "/joint_states", self._joint_cb, 10)

        # 定时器用于等待初始化
        self._init_timer = self.create_timer(0.1, self._wait_init)

    def _joint_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.current_joints[name] = pos

    def _load_trajectory(self):
        data = []
        with open(self.filepath, "r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                obj = json.loads(line)
                if "left" in obj and "right" in obj:
                    data.append({
                        "t": obj.get("t", 0),
                        "left_deg": obj["left"],
                        "right_deg": obj["right"],
                    })
                elif "point" in obj:  # 兼容旧的单臂格式
                    data.append({
                        "t": obj.get("t", 0),
                        "left_deg": None,
                        "right_deg": obj["point"],
                    })
        self.get_logger().info(f"已加载 {len(data)} 帧轨迹")
        return data

    def _wait_init(self):
        # 检查是否收到了左右臂各 6 个关节
        left_count = sum(1 for k in self.current_joints if k.startswith("l_joint"))
        right_count = sum(1 for k in self.current_joints if k.startswith("r_joint"))
        if left_count >= DOF and right_count >= DOF:
            self._got_initial = True
            self.get_logger().info("已获取双臂初始状态")
            self._init_timer.cancel()

    def wait_ready(self, timeout=10.0):
        start = time.time()
        while rclpy.ok() and not self._got_initial:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - start > timeout:
                raise RuntimeError("等待关节状态超时，请确认机械臂驱动已启动")

    def _get_current_joint_array(self, prefix):
        joints = []
        for i in range(1, DOF + 1):
            key = f"{prefix}{i}"
            if key in self.current_joints:
                joints.append(self.current_joints[key])
            else:
                joints.append(0.0)
        return joints

    def _send_movej(self, publisher, joints_rad, speed=20):
        msg = Movej()
        msg.joint = joints_rad + [0.0] * (7 - len(joints_rad))  # 补齐 7 维
        msg.speed = speed
        msg.block = False
        publisher.publish(msg)

    def move_to_start(self, left_target_deg, right_target_deg, speed=20):
        """平滑移动到轨迹起点"""
        left_current = self._get_current_joint_array("l_joint")
        right_current = self._get_current_joint_array("r_joint")
        left_target_rad = deg_to_rad(left_target_deg)
        right_target_rad = deg_to_rad(right_target_deg)

        self.get_logger().info("正在移动到轨迹起点...")
        for step in range(1, MOVE_TO_START_SEGMENTS + 1):
            ratio = step / MOVE_TO_START_SEGMENTS
            l_interp = [lc + (lt - lc) * ratio for lc, lt in zip(left_current, left_target_rad)]
            r_interp = [rc + (rt - rc) * ratio for rc, rt in zip(right_current, right_target_rad)]
            rclpy.spin_once(self, timeout_sec=0.01)
            self._send_movej(self.left_pub, l_interp, speed=speed)
            self._send_movej(self.right_pub, r_interp, speed=speed)
            time.sleep(0.02)  # 约 50Hz 插值
        time.sleep(0.5)
        self.get_logger().info("已到达轨迹起点")

    def playback(self, speed_scale=1.0, segment_confirm=True, confirm_fn=None):
        """执行轨迹回放

        参数:
            speed_scale: 速度倍率 (1.0 = 录制速度)
            segment_confirm: 是否分段确认
            confirm_fn: 可选确认回调 (seg_idx, total_segs) -> bool
        """
        total = len(self.trajectory)
        if total == 0:
            self.get_logger().warn("轨迹为空")
            return

        if segment_confirm:
            # 分成 5 段
            num_segs = min(5, total)
            seg_size = total // num_segs
            seg_endpoints = []
            for i in range(1, num_segs + 1):
                idx = min(i * seg_size - 1, total - 1) if i < num_segs else total - 1
                seg_endpoints.append(idx)

            for seg_idx, end_idx in enumerate(seg_endpoints):
                start_idx = seg_endpoints[seg_idx - 1] + 1 if seg_idx > 0 else 0
                pts_in_seg = end_idx - start_idx + 1

                # 显示该段终点信息
                pt = self.trajectory[end_idx]
                print(f"\n{'='*60}")
                print(f"  第 {seg_idx+1}/{num_segs} 段 (帧 {start_idx}-{end_idx}, 共 {pts_in_seg} 点)")
                print(f"  {'='*60}")
                if pt["left_deg"]:
                    print(f"  左臂: {format_joints(pt['left_deg'])}")
                print(f"  右臂: {format_joints(pt['right_deg'])}")

                if confirm_fn and not confirm_fn(seg_idx, num_segs):
                    self.get_logger().info("用户取消")
                    return

                # 执行该段
                for i in range(start_idx, end_idx + 1):
                    if not rclpy.ok():
                        return
                    pt = self.trajectory[i]
                    if pt["left_deg"]:
                        self._send_movej(self.left_pub, deg_to_rad(pt["left_deg"]), speed=20)
                    self._send_movej(self.right_pub, deg_to_rad(pt["right_deg"]), speed=20)
                    time.sleep(REPLAY_POINT_INTERVAL / speed_scale)

                print(f"  ✓ 第 {seg_idx+1} 段完成\n")
        else:
            # 连续回放
            self.get_logger().info(f"开始连续回放 {total} 帧...")
            for i, pt in enumerate(self.trajectory):
                if not rclpy.ok():
                    return
                if i % 100 == 0:
                    print(f"  进度: {i}/{total}", end="\r")
                if pt["left_deg"]:
                    self._send_movej(self.left_pub, deg_to_rad(pt["left_deg"]), speed=20)
                self._send_movej(self.right_pub, deg_to_rad(pt["right_deg"]), speed=20)
                time.sleep(REPLAY_POINT_INTERVAL / speed_scale)
            print(f"\n回放完成 ({total} 帧)")


# ============================================================
# 交互式键盘输入 (跨平台)
# ============================================================
class KeyboardReader:
    def __init__(self):
        self._lock = threading.Lock()
        self._buf = ""

    def start(self):
        t = threading.Thread(target=self._run, daemon=True)
        t.start()

    def _run(self):
        while True:
            ch = self._getch()
            with self._lock:
                self._buf += ch

    def _getch(self):
        try:
            if sys.platform == "win32":
                import msvcrt
                return msvcrt.getch().decode("utf-8", errors="ignore")
            else:
                import tty
                import termios
                fd = sys.stdin.fileno()
                old = termios.tcgetattr(fd)
                try:
                    tty.setraw(fd)
                    return sys.stdin.read(1)
                finally:
                    termios.tcsetattr(fd, termios.TCSADRAIN, old)
        except Exception:
            return ""

    def read(self):
        with self._lock:
            ch = self._buf
            self._buf = ""
        return ch


# ============================================================
# 主程序
# ============================================================
def print_help():
    print("""
  按键说明:
    R         — 开始/停止录制
    S         — 保存录制的轨迹
    Q         — 退出
    Space     — 标记关键点 (目前仅记录, 后续可用于分段)
""")


def list_saved_files():
    """列出 data/ 目录下所有保存的轨迹文件"""
    files = sorted(RECORD_DIR.glob("dual_arm_trajectory_*.jsonl"))
    if not files:
        print("  (暂无保存的轨迹文件)")
        return []
    print("  可用的轨迹文件:")
    for i, f in enumerate(files):
        size = f.stat().st_size
        print(f"  [{i}] {f.name}  ({size/1024:.1f} KB)")
    return files


def mode_record():
    """录制模式"""
    rclpy.init()
    node = DualArmRecorder()
    reader = KeyboardReader()
    reader.start()

    print("\n" + "=" * 60)
    print("  双臂轨迹录制程序")
    print("=" * 60)
    print_help()

    # 等待连接
    print("等待机械臂连接...")
    start_wait = time.time()
    while time.time() - start_wait < 10:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.has_left and node.has_right:
            print("双臂已连接!")
            break

    # 显示循环
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)

            # 处理按键
            key = reader.read()
            for ch in key:
                if ch == "r" or ch == "R":
                    if node.recording:
                        node.stop_recording()
                    else:
                        node.start_recording()
                elif ch == "s" or ch == "S":
                    node.stop_recording()
                    path = node.save_to_file()
                    if path:
                        print(f"  文件: {path}")
                elif ch == "q" or ch == "Q":
                    if node.recording:
                        node.stop_recording()
                        node.save_to_file()
                    raise KeyboardInterrupt
                elif ch == " ":
                    print("  [标记] 关键点已记录 (帧 {})".format(len(node.recorded_data)))

            # 显示状态（隔一段时间刷新）
            print("\033[2J\033[H")  # 清屏
            print("=" * 60)
            print("  双臂轨迹录制程序")
            print("=" * 60)
            print(node.get_status_text())
            print()
            print("  R: 录制/停止  S: 保存  Q: 退出  Space: 标记")
            time.sleep(0.2)

    except KeyboardInterrupt:
        print("\n\n退出录制程序")
        if node.recording:
            node.stop_recording()
            node.save_to_file()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def mode_replay():
    """回放模式"""
    # 列出可用文件
    print("\n" + "=" * 60)
    print("  双臂轨迹回放程序")
    print("=" * 60)
    files = list_saved_files()
    if not files:
        return

    while True:
        choice = input("\n选择要回放的文件编号 (或 q 退出): ").strip()
        if choice.lower() == "q":
            return
        if not choice.isdigit():
            continue
        idx = int(choice)
        if 0 <= idx < len(files):
            break
        print("编号无效")

    filepath = str(files[idx])

    rclpy.init()
    try:
        node = DualArmPlayer(filepath)
        print(f"加载轨迹: {files[idx].name}")
        print("等待关节状态...")
        node.wait_ready()

        total_frames = len(node.trajectory)
        first = node.trajectory[0]

        print(f"\n轨迹信息:")
        print(f"  帧数: {total_frames}")
        print(f"  时长: {node.trajectory[-1]['t'] - node.trajectory[0]['t']:.2f} 秒")
        print(f"  起点左臂: {format_joints(first['left_deg']) if first['left_deg'] else 'N/A'}")
        print(f"  起点右臂: {format_joints(first['right_deg'])}")

        # 第一步: 移动到起点
        if first["left_deg"]:
            inp = input("\n移动到轨迹起点? (s=确认, 其他=取消): ").strip().lower()
        else:
            inp = "s"  # 只有右臂轨迹时自动移动
            print("\n自动移动到轨迹起点...")

        if inp == "s":
            node.move_to_start(
                first["left_deg"] if first["left_deg"] else node._get_current_joint_array("l_joint"),
                first["right_deg"],
                speed=20,
            )

            # 第二步: 分段回放
            print(f"\n即将回放 {total_frames} 帧 (分 5 段)")

            def confirm(seg_idx, total_segs):
                inp = input(f"  执行第 {seg_idx+1}/{total_segs} 段? (s=确认, 其他=取消): ").strip().lower()
                return inp == "s"

            node.playback(speed_scale=1.0, segment_confirm=True, confirm_fn=confirm)

    except KeyboardInterrupt:
        print("\n\n回放中断")
    except Exception as e:
        print(f"\n错误: {e}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def main():
    if len(sys.argv) < 2:
        print("用法:")
        print("  python3 dual_arm_teach_replay.py record    # 录制轨迹")
        print("  python3 dual_arm_teach_replay.py replay    # 回放轨迹")
        return

    mode = sys.argv[1].lower()
    if mode in ("record", "rec"):
        mode_record()
    elif mode in ("replay", "play"):
        mode_replay()
    else:
        print(f"未知模式: {mode}")
        print("可用模式: record, replay")


if __name__ == "__main__":
    main()
