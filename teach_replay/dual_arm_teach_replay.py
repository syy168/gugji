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
  - control_msgs, trajectory_msgs (FollowJointTrajectory)
"""

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rm_ros_interfaces.msg import Gripperpick, Gripperset, Movej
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
import logging
import termios
import fcntl

from trajectory_smoothing import smooth_dual_arm_trajectory


# ============================================================
DEFAULT_LEFT_NS = "left_arm_controller"
DEFAULT_RIGHT_NS = "right_arm_controller"
RECORD_DIR = Path(__file__).resolve().parent.parent / "data"

# 关节数
DOF = 6

# 录制频率 (Hz)
RECORD_HZ = 50
RECORD_INTERVAL = 1.0 / RECORD_HZ

# 每段录制结束后自动裁剪首尾静止区。
# 使用约 100ms 窗口估算双臂最大关节速度，并在有效动作两端保留 100ms 缓冲。
TRIM_WINDOW_FRAMES = 5
TRIM_PADDING_FRAMES = 5
TRIM_MOTION_THRESHOLD_DEG_S = 0.8
TRIM_MIN_FRAMES = 10

# 回到轨迹起点后的到位判定
START_TOLERANCE_DEG = 1.0
START_STABLE_SAMPLES = 5
START_MOVE_TIMEOUT = 60.0

# 回放交给官方 dual_rm_control：三次样条细分后以 20ms 周期稳定透传。
CONTROLLER_PERIOD_S = 0.020
CONTROLLER_SERVER_TIMEOUT_S = 10.0
CONTROLLER_RESULT_MARGIN_S = 30.0
MAX_RECORDED_STEP_DEG = 8.0
MAX_SEGMENT_START_ERROR_DEG = 2.0
DEFAULT_PLAYBACK_SPEED_SCALE = 0.5
SMOOTHING_ENABLED = True
SMOOTHING_LOCKED_EDGE_FRAMES = 5
SMOOTHING_MAX_CORRECTION_DEG = 0.3


# ============================================================
# 工具函数
# ============================================================
def rad_to_deg(rad_list):
    return [math.degrees(r) for r in rad_list]


def deg_to_rad(deg_list):
    return [math.radians(d) for d in deg_list]


def format_joints(deg_list):
    return " ".join(f"J{i+1}:{deg_list[i]:7.2f}" for i in range(min(len(deg_list), DOF)))


def format_joints_rows(deg_list):
    """返回两行紧凑的关节显示，每行3个关节"""
    parts = [f"J{i+1}:{deg_list[i]:7.2f}" for i in range(min(len(deg_list), DOF))]
    return " ".join(parts[:3]), " ".join(parts[3:])


# ============================================================
# 终端工具
# ============================================================
def setup_clean_console():
    """将 ROS 日志重定向到 stderr，避免与 print 输出混叠"""
    import rclpy.logging
    # 强制日志输出到 stderr
    os.environ["RCUTILS_CONSOLE_OUTPUT_TARGET"] = "stderr"
    os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{severity}] [{name}]: {message}"
    try:
        rclpy.logging.reset_logger_config()
    except Exception:
        pass
    # 抑制 Python logging 避免干扰
    logging.basicConfig(stream=sys.stderr, level=logging.WARNING)


def clear_console_line():
    """清除当前行 (终端转义)"""
    print(end="\r\033[K", flush=True)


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
        self.rec_start_time = 0
        self.recorded_data = []  # [(timestamp_ns, left_deg[6], right_deg[6]), ...]
        self.gripper_results = {}

        # 订阅关节状态
        self.create_subscription(JointState, f"/{left_ns}/joint_states",
                                 lambda msg: self._joint_cb(msg, "left"), 10)
        self.create_subscription(JointState, f"/{right_ns}/joint_states",
                                 lambda msg: self._joint_cb(msg, "right"), 10)

        # 左右夹爪各自的命令与完成反馈，用于独立执行并记录动作。
        self.gripper_publishers = {}
        for arm, namespace in (("left", left_ns), ("right", right_ns)):
            prefix = f"/{namespace}/rm_driver"
            self.gripper_publishers[(arm, "pick")] = self.create_publisher(
                Gripperpick, f"{prefix}/set_gripper_pick_cmd", 10)
            self.gripper_publishers[(arm, "position")] = self.create_publisher(
                Gripperset, f"{prefix}/set_gripper_position_cmd", 10)
            self.create_subscription(
                Bool, f"{prefix}/set_gripper_pick_result",
                lambda msg, a=arm: self._gripper_cb(a, "pick", msg), 10)
            self.create_subscription(
                Bool, f"{prefix}/set_gripper_position_result",
                lambda msg, a=arm: self._gripper_cb(a, "position", msg), 10)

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

    def _gripper_cb(self, arm, command, msg):
        self.gripper_results[(arm, command)] = bool(msg.data)

    def operate_gripper(self, arm, command, speed=200, force=200,
                        position=1000, timeout_s=3,
                        result_timeout_s=6.0):
        """控制指定夹爪，并等待该侧官方 result。"""
        if self.recording:
            raise RuntimeError("请先结束当前轨迹段，再操作夹爪")
        if arm not in ("left", "right"):
            raise ValueError(f"不支持的机械臂: {arm}")
        if command not in ("pick", "position"):
            raise ValueError(f"不支持的夹爪命令: {command}")
        if not 1 <= int(speed) <= 1000:
            raise ValueError("夹爪 speed 必须在 1~1000 范围内")
        if command == "pick" and not 50 <= int(force) <= 1000:
            raise ValueError("夹爪 force 必须在 50~1000 范围内")
        if not 1 <= int(timeout_s) <= 65535:
            raise ValueError("夹爪 timeout_s 必须在 1~65535 秒范围内")
        self.gripper_results[(arm, command)] = None
        if command == "pick":
            msg = Gripperpick()
            msg.speed = int(speed)
            msg.force = int(force)
        else:
            msg = Gripperset()
            msg.position = int(position)
        msg.block = True
        msg.timeout = int(timeout_s)
        self.gripper_publishers[(arm, command)].publish(msg)

        deadline = time.monotonic() + result_timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            result = self.gripper_results[(arm, command)]
            if result is False:
                raise RuntimeError(f"{arm} 夹爪执行失败")
            if result is True:
                return
        raise RuntimeError(f"等待 {arm} 夹爪执行结果超时")

    def _record_tick(self):
        if not self.recording:
            return
        if not self.has_left or not self.has_right:
            return
        # 轨迹相对时间必须单调，不能使用可能因 NTP 或 /clock 回退的 ROS 时间。
        t = time.monotonic_ns()
        if self.recorded_data and t <= self.recorded_data[-1][0]:
            return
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
        self.rec_start_time = time.monotonic_ns()
        self.get_logger().info("=== 开始录制 ===")

    def stop_recording(self):
        if not self.recording:
            self.get_logger().warn("未在录制")
            return
        self.recording = False
        duration_ns = time.monotonic_ns() - self.rec_start_time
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
        previous_saved_rel_s = -1.0
        saved_count = 0
        with open(filepath, "w", encoding="utf-8") as f:
            for t_ns, ldeg, rdeg in self.recorded_data:
                rel_s = (t_ns - t0) / 1e9
                saved_rel_s = round(rel_s, 6)
                if saved_rel_s <= previous_saved_rel_s:
                    raise RuntimeError("录制时间戳非严格递增，拒绝保存轨迹")
                previous_saved_rel_s = saved_rel_s
                record = {
                    "t": saved_rel_s,
                    "left": [round(d, 4) for d in ldeg],
                    "right": [round(d, 4) for d in rdeg],
                }
                f.write(json.dumps(record) + "\n")
                saved_count += 1

        self.get_logger().info(f"已保存 {saved_count} 帧到 {filepath}")
        return filepath

    def trim_stationary_ends(self):
        """裁掉轨迹首尾接近静止的采样，返回裁剪统计。

        活动判据取一个短窗口内左右臂所有关节的最大角速度。中间的停顿
        不会被删除，只处理第一段有效运动之前和最后一段有效运动之后。
        """
        data = self.recorded_data
        original_count = len(data)
        window = TRIM_WINDOW_FRAMES
        if original_count < max(TRIM_MIN_FRAMES, window + 1):
            raise RuntimeError(f"轨迹段过短（{original_count} 帧），无法可靠裁剪")

        active_intervals = []
        for index in range(window, original_count):
            t0, left0, right0 = data[index - window]
            t1, left1, right1 = data[index]
            dt = (t1 - t0) / 1e9
            if dt <= 0:
                continue
            max_delta = max(
                max(abs(a - b) for a, b in zip(left1, left0)),
                max(abs(a - b) for a, b in zip(right1, right0)),
            )
            if max_delta / dt >= TRIM_MOTION_THRESHOLD_DEG_S:
                active_intervals.append((index - window, index))

        if not active_intervals:
            raise RuntimeError(
                f"未检测到有效运动（阈值 {TRIM_MOTION_THRESHOLD_DEG_S:.1f}°/s），"
                "该轨迹段未保存")

        start = max(0, active_intervals[0][0] - TRIM_PADDING_FRAMES)
        end = min(original_count, active_intervals[-1][1] + TRIM_PADDING_FRAMES + 1)
        trimmed = data[start:end]
        if len(trimmed) < TRIM_MIN_FRAMES:
            raise RuntimeError(f"裁剪后仅剩 {len(trimmed)} 帧，该轨迹段未保存")

        self.recorded_data = trimmed
        return {
            "original_frames": original_count,
            "kept_frames": len(trimmed),
            "removed_start_frames": start,
            "removed_end_frames": original_count - end,
            "motion_threshold_deg_s": TRIM_MOTION_THRESHOLD_DEG_S,
            "padding_frames": TRIM_PADDING_FRAMES,
        }

    def get_status_text(self):
        lines = []
        l_status = '✓' if self.has_left else '...'
        r_status = '✓' if self.has_right else '...'
        rec = '●录制' if self.recording else '○待机'
        lines.append(f"[{rec}] 左[{l_status}] 右[{r_status}] 帧:{len(self.recorded_data)}")
        return "\n".join(lines)


class TaskRecordingSession:
    """把多段轨迹和夹爪动作整理成可执行的任务状态机。"""

    def __init__(self, recorder):
        self.recorder = recorder
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        self.task_name = f"recorded_task_{timestamp}"
        self.directory = RECORD_DIR / self.task_name
        self.directory.mkdir(parents=True, exist_ok=False)
        self.steps = []
        self.trajectory_count = 0
        self.task_path = self.directory / "task.json"

    def stop_and_store_segment(self):
        if not self.recorder.recording:
            return None
        self.recorder.stop_recording()
        if not self.recorder.recorded_data:
            raise RuntimeError("当前轨迹段没有有效双臂数据")
        trim_info = self.recorder.trim_stationary_ends()
        self.trajectory_count += 1
        filename = f"trajectory_{self.trajectory_count:03d}.jsonl"
        path = self.recorder.save_to_file(self.directory / filename)
        self.steps.append({
            "type": "trajectory",
            "file": filename,
            "move_to_start": self.trajectory_count == 1,
            "speed_scale": DEFAULT_PLAYBACK_SPEED_SCALE,
            "wait_until_reached": True,
            "recording_trim": trim_info,
        })
        return path, trim_info

    def record_gripper(self, arm, command):
        if command == "pick":
            self.recorder.operate_gripper(
                arm, "pick", speed=200, force=200,
                timeout_s=3, result_timeout_s=6.0)
            self.steps.append({
                "type": "gripper", "arms": [arm],
                "command": "pick", "speed": 200, "force": 200,
                "block": True, "timeout_s": 3,
                "wait_for_result": True,
            })
        elif command == "position":
            self.recorder.operate_gripper(
                arm, "position", position=1000,
                timeout_s=3, result_timeout_s=6.0)
            self.steps.append({
                "type": "gripper", "arms": [arm],
                "command": "position", "position": 1000,
                "block": True, "timeout_s": 3,
                "wait_for_result": True,
            })
        else:
            raise ValueError(command)

    def write_task(self):
        if self.recorder.recording:
            self.stop_and_store_segment()
        if not self.steps:
            return None

        states = {}
        state_names = []
        for index, step in enumerate(self.steps, start=1):
            name = f"step_{index:03d}_{step['type']}"
            state_names.append(name)
            states[name] = dict(step)
        for index, name in enumerate(state_names):
            states[name]["next"] = (
                state_names[index + 1] if index + 1 < len(state_names) else "finished")
        states["finished"] = {"type": "end", "result": "success"}
        states["abort"] = {"type": "end", "result": "failure", "stop_arms": True}

        task = {
            "schema_version": 1,
            "task_name": self.task_name,
            "created": datetime.now().isoformat(timespec="milliseconds"),
            "entry_state": state_names[0],
            "defaults": {
                "joint_tolerance_deg": 1.0,
                "stable_samples": 5,
                "trajectory_timeout_s": 60.0,
                "gripper_timeout_s": 6.0,
                "join_tolerance_deg": 2.0,
                "max_state_transitions": 100,
                "on_failure": "abort",
            },
            "states": states,
        }
        with open(self.task_path, "w", encoding="utf-8") as stream:
            json.dump(task, stream, ensure_ascii=False, indent=2)
        return self.task_path


# ============================================================
# 回放节点
# ============================================================
class DualArmPlayer(Node):
    def __init__(self, filepath, left_ns=DEFAULT_LEFT_NS, right_ns=DEFAULT_RIGHT_NS):
        super().__init__("dual_arm_player")
        self.left_ns = left_ns
        self.right_ns = right_ns

        # 加载轨迹
        self.filepath = None
        self.source_trajectory = []
        self.trajectory = []
        self.load_trajectory(filepath)

        # 当前关节状态
        self.current_joints = {}  # { "l_joint1": rad, ... }
        self._got_initial = False

        # 点到点 MoveJ 仅用于回到轨迹起点。
        self.left_movej_pub = self.create_publisher(
            Movej, f"/{left_ns}/rm_driver/movej_cmd", 10)
        self.right_movej_pub = self.create_publisher(
            Movej, f"/{right_ns}/rm_driver/movej_cmd", 10)

        # 连续轨迹交给官方 dual_rm_control。控制器负责三次样条细分和
        # 20ms 稳定透传，避免 Python 用户态逐点发送造成通讯周期抖动。
        self.left_trajectory_client = ActionClient(
            self, FollowJointTrajectory,
            f"/{left_ns}/follow_joint_trajectory")
        self.right_trajectory_client = ActionClient(
            self, FollowJointTrajectory,
            f"/{right_ns}/follow_joint_trajectory")
        self.active_trajectory_goals = []

        # 订阅关节状态 (双臂各自的命名空间话题)
        self.create_subscription(JointState, f"/{left_ns}/joint_states",
                                 lambda msg: self._joint_cb(msg), 10)
        self.create_subscription(JointState, f"/{right_ns}/joint_states",
                                 lambda msg: self._joint_cb(msg), 10)

        # 定时器用于等待初始化
        self._init_timer = self.create_timer(0.1, self._wait_init)

    def _joint_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.current_joints[name] = pos

    def load_trajectory(self, filepath):
        """切换当前轨迹，供单文件回放和任务状态机共同使用。"""
        self.filepath = Path(filepath).expanduser().resolve()
        self.source_trajectory = self._load_trajectory()
        if not self.source_trajectory:
            raise RuntimeError(f"无法加载轨迹: {self.filepath}")
        self.trajectory = self.prepare_trajectory_for_playback(self.source_trajectory)
        return self.trajectory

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

    def prepare_trajectory_for_playback(self, source_trajectory):
        """生成本次实际执行的轨迹。

        当前保持示教关节角不变。后续视觉适配应在这里接入：先根据
        ArUco/TF 得到目标偏移，再修正关键帧末端位姿、执行 IK 和插值，
        最终仍输出与 source_trajectory 相同结构的关节轨迹。这样底层官方
        CANFD 发送逻辑无需感知视觉和运动学细节。
        """
        unchanged = [
            {
                "t": point["t"],
                "left_deg": (list(point["left_deg"])
                             if point["left_deg"] is not None else None),
                "right_deg": list(point["right_deg"]),
            }
            for point in source_trajectory
        ]
        if not SMOOTHING_ENABLED:
            return unchanged
        smoothed, reports = smooth_dual_arm_trajectory(
            unchanged,
            locked_edge_frames=SMOOTHING_LOCKED_EDGE_FRAMES,
            max_correction_deg=SMOOTHING_MAX_CORRECTION_DEG)
        for arm_key, report in reports.items():
            arm_name = "左臂" if arm_key == "left_deg" else "右臂"
            self.get_logger().info(
                f"{arm_name} SG平滑: 修改 {report['changed_frames']}/"
                f"{report['frames']} 帧，最大修正 "
                f"{report['max_correction_deg']:.4f}°，平均修正 "
                f"{report['mean_correction_deg']:.4f}°")
        return smoothed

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
        msg.trajectory_connect = 0
        msg.dof = DOF
        publisher.publish(msg)

    @staticmethod
    def _max_joint_error_deg(actual_rad, target_rad):
        return max(
            abs(math.degrees(actual - target))
            for actual, target in zip(actual_rad, target_rad)
        )

    def wait_for_joint_targets(self, left_target_deg, right_target_deg,
                               timeout=START_MOVE_TIMEOUT,
                               tolerance_deg=START_TOLERANCE_DEG,
                               stable_samples=START_STABLE_SAMPLES,
                               description="目标点"):
        """根据 joint_states 等待双臂到位，可供起点、终点和状态机复用。"""
        left_target_rad = deg_to_rad(left_target_deg) if left_target_deg else None
        right_target_rad = deg_to_rad(right_target_deg) if right_target_deg else None
        deadline = time.monotonic() + timeout
        stable_count = 0
        last_report = 0.0

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

            errors = []
            if left_target_rad is not None:
                errors.append(self._max_joint_error_deg(
                    self._get_current_joint_array("l_joint"), left_target_rad))
            if right_target_rad is not None:
                errors.append(self._max_joint_error_deg(
                    self._get_current_joint_array("r_joint"), right_target_rad))

            max_error = max(errors, default=0.0)
            if max_error <= tolerance_deg:
                stable_count += 1
                if stable_count >= stable_samples:
                    return max_error
            else:
                stable_count = 0

            now = time.monotonic()
            if now - last_report >= 1.0:
                self.get_logger().info(
                    f"等待到达{description}，最大关节误差 {max_error:.2f}°")
                last_report = now

            if now >= deadline:
                raise RuntimeError(
                    f"等待{description}超时（{timeout:.0f}s），"
                    f"最大关节误差 {max_error:.2f}°")

        raise RuntimeError(f"ROS2 已停止，无法确认机械臂到达{description}")

    def move_to_start(self, left_target_deg, right_target_deg, speed=20):
        """各发送一次官方 MoveJ，并根据关节反馈等待双臂真正到位。"""
        left_target_rad = deg_to_rad(left_target_deg) if left_target_deg else None
        right_target_rad = deg_to_rad(right_target_deg) if right_target_deg else None

        self.get_logger().info("正在通过 MoveJ 移动到轨迹起点...")
        if left_target_rad is not None:
            self._send_movej(self.left_movej_pub, left_target_rad, speed=speed)
        if right_target_rad is not None:
            self._send_movej(self.right_movej_pub, right_target_rad, speed=speed)

        self.wait_for_joint_targets(
            left_target_deg, right_target_deg, timeout=START_MOVE_TIMEOUT,
            tolerance_deg=START_TOLERANCE_DEG,
            stable_samples=START_STABLE_SAMPLES,
            description="轨迹起点")
        self.get_logger().info(
            f"双臂已到达轨迹起点，并连续 {START_STABLE_SAMPLES} 帧保持在 "
            f"{START_TOLERANCE_DEG:.1f}° 误差内")

    def _play_range(self, start_idx, end_idx, speed_scale):
        """通过官方 FollowJointTrajectory 控制器平滑回放一段轨迹。"""
        if speed_scale <= 0:
            raise ValueError("speed_scale 必须大于 0")
        if not 0 <= start_idx <= end_idx < len(self.trajectory):
            raise ValueError("回放帧范围无效")

        segment = self.trajectory[start_idx:end_idx + 1]
        self._validate_playback_segment(segment)
        left_goal = self._build_controller_goal(segment, "left_deg", "l_joint", speed_scale)
        right_goal = self._build_controller_goal(segment, "right_deg", "r_joint", speed_scale)
        commands = []
        if left_goal is not None:
            commands.append(("左臂", self.left_trajectory_client, left_goal))
        if right_goal is not None:
            commands.append(("右臂", self.right_trajectory_client, right_goal))
        if not commands:
            raise RuntimeError("轨迹段不包含任何机械臂关节点")

        for arm, client, _ in commands:
            if not client.wait_for_server(timeout_sec=CONTROLLER_SERVER_TIMEOUT_S):
                raise RuntimeError(
                    f"{arm} FollowJointTrajectory 控制器未上线；请启动 dual_rm_control")

        send_futures = [client.send_goal_async(goal) for _, client, goal in commands]
        goal_handles = [
            self._wait_action_future(future, CONTROLLER_SERVER_TIMEOUT_S,
                                     f"等待{commands[i][0]}轨迹接受")
            for i, future in enumerate(send_futures)
        ]
        rejected = [commands[i][0] for i, handle in enumerate(goal_handles)
                    if not handle.accepted]
        if rejected:
            for handle in goal_handles:
                if handle.accepted:
                    handle.cancel_goal_async()
            raise RuntimeError(f"轨迹控制器拒绝任务: {rejected}")

        duration = self._segment_duration(segment, speed_scale)
        self.active_trajectory_goals = list(goal_handles)
        result_futures = [handle.get_result_async() for handle in goal_handles]
        results = []
        try:
            for i, future in enumerate(result_futures):
                results.append(self._wait_action_future(
                    future, duration + CONTROLLER_RESULT_MARGIN_S,
                    f"等待{commands[i][0]}轨迹完成"))
        except BaseException:
            self.cancel_active_trajectories()
            raise
        finally:
            self.active_trajectory_goals = []

        failures = [commands[i][0] for i, result in enumerate(results)
                    if result.status != GoalStatus.STATUS_SUCCEEDED]
        if failures:
            raise RuntimeError(f"轨迹控制异常结束: {failures}")
        return True

    def cancel_active_trajectories(self):
        """请求左右轨迹控制器取消当前目标，用于异常和人工中断。"""
        handles = self.active_trajectory_goals
        self.active_trajectory_goals = []
        for handle in handles:
            try:
                handle.cancel_goal_async()
            except Exception as error:
                self.get_logger().error(f"取消轨迹失败: {error}")

    def _wait_action_future(self, future, timeout_s, description):
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
        if not future.done():
            raise RuntimeError(f"{description}超时 ({timeout_s:.1f}s)")
        error = future.exception()
        if error is not None:
            raise RuntimeError(f"{description}异常: {error}")
        return future.result()

    @staticmethod
    def _duration_msg(seconds):
        seconds = max(0.0, float(seconds))
        whole = int(seconds)
        nanosec = int(round((seconds - whole) * 1_000_000_000))
        if nanosec >= 1_000_000_000:
            whole += 1
            nanosec -= 1_000_000_000
        from builtin_interfaces.msg import Duration
        return Duration(sec=whole, nanosec=nanosec)

    def _segment_duration(self, segment, speed_scale):
        recorded = max(0.0, float(segment[-1]["t"]) - float(segment[0]["t"]))
        return max(CONTROLLER_PERIOD_S, recorded / speed_scale + CONTROLLER_PERIOD_S)

    def _validate_playback_segment(self, segment):
        previous_t = None
        for index, point in enumerate(segment):
            current_t = float(point["t"])
            if not math.isfinite(current_t):
                raise ValueError(f"轨迹时间戳非有限值: 第 {index} 帧")
            if previous_t is not None and current_t <= previous_t:
                raise ValueError(f"轨迹时间戳未严格递增: 第 {index} 帧")
            previous_t = current_t
            for key in ("left_deg", "right_deg"):
                joints = point.get(key)
                if joints is None:
                    continue
                if len(joints) != DOF or not all(math.isfinite(float(v)) for v in joints):
                    raise ValueError(f"{key} 第 {index} 帧关节数据无效")

        for key in ("left_deg", "right_deg"):
            points = [point[key] for point in segment if point.get(key) is not None]
            for index, (before, after) in enumerate(zip(points, points[1:]), 1):
                jump = max(abs(float(b) - float(a)) for a, b in zip(before, after))
                if jump > MAX_RECORDED_STEP_DEG:
                    raise RuntimeError(
                        f"{key} 相邻记录帧 {index-1}->{index} 跳变 {jump:.2f}°，"
                        f"超过安全阈值 {MAX_RECORDED_STEP_DEG:.1f}°，拒绝回放")

    def _build_controller_goal(self, segment, key, joint_prefix, speed_scale):
        targets = [point for point in segment if point.get(key) is not None]
        if not targets:
            return None
        current = self._get_current_joint_array(joint_prefix)
        first_target = deg_to_rad(targets[0][key])
        start_error = self._max_joint_error_deg(current, first_target)
        if start_error > MAX_SEGMENT_START_ERROR_DEG:
            raise RuntimeError(
                f"{joint_prefix} 控制器起点误差 {start_error:.2f}°，超过 "
                f"{MAX_SEGMENT_START_ERROR_DEG:.1f}°；拒绝发送可能产生阶跃的轨迹")

        trajectory = JointTrajectory()
        trajectory.joint_names = [f"{joint_prefix}{i}" for i in range(1, DOF + 1)]

        # 当前反馈作为 t=0 边界，避免控制器接收轨迹时首条指令突然跳到记录点。
        boundary = JointTrajectoryPoint()
        boundary.positions = list(current)
        boundary.velocities = [0.0] * DOF
        boundary.accelerations = [0.0] * DOF
        boundary.time_from_start = self._duration_msg(0.0)
        trajectory.points.append(boundary)

        source_t0 = float(targets[0]["t"])
        last_time = 0.0
        for source in targets:
            target_time = ((float(source["t"]) - source_t0) / speed_scale
                           + CONTROLLER_PERIOD_S)
            target_time = max(target_time, last_time + CONTROLLER_PERIOD_S)
            point = JointTrajectoryPoint()
            point.positions = deg_to_rad(source[key])
            # dual_rm_control 会读取这两个数组；明确补齐，边界速度设为零。
            point.velocities = [0.0] * DOF
            point.accelerations = [0.0] * DOF
            point.time_from_start = self._duration_msg(target_time)
            trajectory.points.append(point)
            last_time = target_time

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        return goal

    def playback(self, speed_scale=DEFAULT_PLAYBACK_SPEED_SCALE,
                 segment_confirm=False, confirm_fn=None):
        """执行轨迹回放

        参数:
            speed_scale: 速度倍率 (1.0 = 录制速度，默认 0.5 = 半速)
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

                # 使用官方角度透传接口，并按本段记录时间戳执行。
                if not self._play_range(start_idx, end_idx, speed_scale):
                    return

                print(f"  ✓ 第 {seg_idx+1} 段完成\n")
        else:
            # 连续回放
            self.get_logger().info(f"开始连续回放 {total} 帧...")
            if not self._play_range(0, total - 1, speed_scale):
                return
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
    R         — 开始/结束一段轨迹
    1         — 闭合左夹爪，并记录状态
    2         — 打开左夹爪，并记录状态
    3         — 闭合右夹爪，并记录状态
    4         — 打开右夹爪，并记录状态
    S         — 保存当前任务状态机 JSON
    Q         — 保存任务并退出
    Space     — 标记关键点 (目前仅记录, 后续可用于分段)
""")


def list_replay_entries():
    """同时发现新版任务目录和旧版单轨迹文件。"""
    entries = []

    # 新版 record 会在独立目录生成 task.json；也兼容用户复制或改名的任务目录。
    for task_path in sorted(RECORD_DIR.glob("*/task.json")):
        try:
            with open(task_path, "r", encoding="utf-8") as stream:
                task = json.load(stream)
            if task.get("schema_version") != 1 or not isinstance(task.get("states"), dict):
                continue
            trajectory_count = sum(
                1 for state in task["states"].values()
                if state.get("type") == "trajectory")
            gripper_count = sum(
                1 for state in task["states"].values()
                if state.get("type") == "gripper")
            entries.append({
                "type": "task",
                "path": task_path,
                "name": str(task.get("task_name", task_path.parent.name)),
                "summary": f"{trajectory_count}段轨迹, {gripper_count}个夹爪动作",
            })
        except (OSError, ValueError, json.JSONDecodeError) as error:
            print(f"  [跳过] 无法读取任务 {task_path}: {error}")

    # 兼容改造前保存在 data/ 根目录的单个轨迹。
    for trajectory_path in sorted(RECORD_DIR.glob("dual_arm_trajectory_*.jsonl")):
        entries.append({
            "type": "trajectory",
            "path": trajectory_path,
            "name": trajectory_path.name,
            "summary": f"{trajectory_path.stat().st_size / 1024:.1f} KB",
        })

    if not entries:
        print("  (暂无可用任务或轨迹文件)")
        return []
    print("  可用的录制结果:")
    for index, entry in enumerate(entries):
        label = "任务" if entry["type"] == "task" else "单轨迹"
        print(f"  [{index}] [{label}] {entry['name']}  ({entry['summary']})")
    return entries


def list_saved_files():
    """保留旧接口，只返回 data/ 根目录下的单轨迹文件。"""
    return sorted(RECORD_DIR.glob("dual_arm_trajectory_*.jsonl"))


def mode_record():
    """录制模式"""
    rclpy.init()
    setup_clean_console()
    node = DualArmRecorder()
    session = TaskRecordingSession(node)
    reader = KeyboardReader()
    reader.start()

    print("\n" + "=" * 60)
    print("  双臂轨迹录制程序")
    print("=" * 60)
    print_help()

    # 等待连接
    print("等待机械臂连接...", end="", flush=True)
    start_wait = time.time()
    while time.time() - start_wait < 10:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.has_left and node.has_right:
            clear_console_line()
            print("双臂已连接!")
            break

    # 录制状态提示行
    status_hint = ""
    last_recording = False

    # 显示循环
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)

            # 处理按键
            key = reader.read()
            for ch in key:
                if ch == "r" or ch == "R":
                    try:
                        if node.recording:
                            path, trim_info = session.stop_and_store_segment()
                            clear_console_line()
                            print(
                                f"  已保存轨迹段: {path.name} | "
                                f"{trim_info['original_frames']}→{trim_info['kept_frames']} 帧 "
                                f"(首-{trim_info['removed_start_frames']}, "
                                f"尾-{trim_info['removed_end_frames']})")
                        else:
                            node.start_recording()
                    except Exception as error:
                        clear_console_line()
                        print(f"  轨迹段操作失败: {error}")
                elif ch == "s" or ch == "S":
                    try:
                        path = session.write_task()
                        clear_console_line()
                        if path:
                            print(f"  已保存任务: {path}")
                        else:
                            print("  当前任务没有可保存的状态")
                    except Exception as error:
                        clear_console_line()
                        print(f"  保存任务失败: {error}")
                elif ch in ("1", "2", "3", "4"):
                    clear_console_line()
                    if node.recording:
                        print("  请先按 R 结束当前轨迹段，再操作夹爪")
                    else:
                        arm = "left" if ch in ("1", "2") else "right"
                        command = "pick" if ch in ("1", "3") else "position"
                        action = "闭合" if command == "pick" else "打开"
                        try:
                            print(f"  正在{action}{'左' if arm == 'left' else '右'}夹爪...",
                                  end="", flush=True)
                            session.record_gripper(arm, command)
                            clear_console_line()
                            print(f"  {'左' if arm == 'left' else '右'}夹爪已{action}并写入任务")
                        except Exception as error:
                            clear_console_line()
                            print(f"  {action}夹爪失败，未写入任务: {error}")
                elif ch == "q" or ch == "Q":
                    raise KeyboardInterrupt
                elif ch == " ":
                    if node.recording:
                        clear_console_line()
                        print(f"  [标记] 关键点 (帧 {len(node.recorded_data)})")

            # --- 状态行刷新 ---
            if node.recording:
                elapsed = (time.monotonic_ns() - node.rec_start_time) / 1e9
                fps = len(node.recorded_data) / elapsed if elapsed > 0 else 0
                hint = f"  [录制中]  {len(node.recorded_data)} 帧 | {elapsed:.1f}s | {fps:.1f} Hz"
                # 用 \r 覆盖整行
                print(f"\r{hint}\033[K", end="", flush=True)
                status_hint = hint
                last_recording = True
            elif last_recording:
                # 刚停止录制 — 清除状态行
                clear_console_line()
                last_recording = False
                status_hint = ""
            elif not status_hint:
                # 空闲提示一行
                hint = "  [R]轨迹  [1/2]左闭/开  [3/4]右闭/开  [S]保存  [Q]退出"
                print(f"\r{hint}\033[K", end="", flush=True)
                status_hint = hint

            # 短 spin 取代 sleep，让定时器回调能及时触发
            rclpy.spin_once(node, timeout_sec=0.01)

    except KeyboardInterrupt:
        print("")
        print("退出录制程序")
        try:
            path = session.write_task()
            if path:
                print(f"任务已保存: {path}")
        except Exception as error:
            print(f"保存任务失败: {error}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def replay_recorded_task(task_path):
    """从 replay 菜单执行新版录制目录中的 task.json。"""
    # task_state_machine 复用本文件中的 DualArmPlayer。脚本直接运行时先注册
    # 当前模块别名，避免 Python 以另一个模块名再次加载本文件。
    sys.modules.setdefault("dual_arm_teach_replay", sys.modules[__name__])
    from task_state_machine import TaskStateMachine, load_task

    task, resolved_path = load_task(task_path)
    answer = input(
        f"\n即将执行任务 {task.get('task_name', resolved_path.parent.name)}，"
        "输入 RUN 确认: ").strip()
    if answer != "RUN":
        print("已取消")
        return

    rclpy.init()
    node = None
    result = "failure"
    try:
        node = TaskStateMachine(task, resolved_path)
        print("等待双臂关节状态...")
        node.wait_ready(timeout=10.0)
        result = node.run_task()
        print(f"任务结束: {result}")
    except KeyboardInterrupt:
        print("\n任务被用户中断")
        if node is not None:
            node.stop_arms()
    except Exception as error:
        print(f"任务异常: {error}")
        if node is not None:
            node.stop_arms()
    finally:
        if node is not None:
            print(f"执行日志: {node.save_history(result)}")
        if rclpy.ok():
            rclpy.shutdown()


def mode_replay():
    """回放新版任务目录或兼容旧版单轨迹文件。"""
    print("\n" + "=" * 60)
    print("  双臂任务 / 轨迹回放程序")
    print("=" * 60)
    entries = list_replay_entries()
    if not entries:
        return

    while True:
        choice = input("\n选择要回放的文件编号 (或 q 退出): ").strip()
        if choice.lower() == "q":
            return
        if not choice.isdigit():
            continue
        idx = int(choice)
        if 0 <= idx < len(entries):
            break
        print("编号无效")

    entry = entries[idx]
    if entry["type"] == "task":
        replay_recorded_task(entry["path"])
        return

    filepath = str(entry["path"])

    rclpy.init()
    try:
        node = DualArmPlayer(filepath)
        print(f"加载轨迹: {entry['path'].name}")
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
                first["left_deg"],
                first["right_deg"],
                speed=20,
            )

            # 第二步：整条轨迹作为一个 Action 连续执行，避免人为分段造成停顿。
            inp = input(
                f"\n连续执行整条轨迹 ({total_frames} 帧)? "
                "(s=确认, 其他=取消): ").strip().lower()
            if inp == "s":
                node.playback(
                    speed_scale=DEFAULT_PLAYBACK_SPEED_SCALE,
                    segment_confirm=False)

    except KeyboardInterrupt:
        print("\n\n回放中断")
        if 'node' in locals():
            node.cancel_active_trajectories()
    except Exception as e:
        print(f"\n错误: {e}")
        if 'node' in locals():
            node.cancel_active_trajectories()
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
