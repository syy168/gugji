#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""JSON 驱动的双臂轨迹与夹爪任务状态机。"""

import argparse
import json
import time
from datetime import datetime
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rm_ros_interfaces.msg import Gripperpick, Gripperset
from std_msgs.msg import Bool, Empty

try:
    from woosh_robot_msgs.action import ExecTask
    from woosh_task_msgs.msg import Direction, Type
    WOOSH_IMPORT_ERROR = None
except ImportError as error:
    ExecTask = Direction = Type = None
    WOOSH_IMPORT_ERROR = error

from dual_arm_teach_replay import DEFAULT_PLAYBACK_SPEED_SCALE, DualArmPlayer


ARM_NAMES = ("left", "right")
STATE_TYPES = ("trajectory", "gripper", "navigation", "wait", "end")


def load_task(path):
    task_path = Path(path).expanduser().resolve()
    with open(task_path, "r", encoding="utf-8") as stream:
        task = json.load(stream)
    if task.get("schema_version") != 1:
        raise ValueError("仅支持 schema_version=1")
    states = task.get("states")
    entry = task.get("entry_state")
    if not isinstance(states, dict) or not states:
        raise ValueError("states 必须是非空对象")
    if entry not in states:
        raise ValueError(f"entry_state {entry!r} 不存在")
    for name, state in states.items():
        state_type = state.get("type")
        if state_type not in STATE_TYPES:
            raise ValueError(f"状态 {name} 的 type 无效: {state_type}")
        for transition in ("next", "on_failure"):
            target = state.get(transition)
            if target is not None and target not in states:
                raise ValueError(f"状态 {name}.{transition} 指向不存在的状态 {target}")
        if state_type == "trajectory" and not state.get("file"):
            raise ValueError(f"轨迹状态 {name} 缺少 file")
        if state_type == "gripper":
            arms = state.get("arms", [])
            if len(arms) != 1 or arms[0] not in ARM_NAMES:
                raise ValueError(
                    f"夹爪状态 {name}.arms 必须且只能指定一个机械臂: left 或 right")
            if state.get("command") not in ("pick", "pick_on", "position"):
                raise ValueError(f"夹爪状态 {name}.command 无效")
        if state_type == "navigation":
            mark_no = state.get("mark_no")
            if not isinstance(mark_no, int) or isinstance(mark_no, bool) or mark_no < 0:
                raise ValueError(f"导航状态 {name}.mark_no 必须是非负整数")
            if float(state.get("timeout_s", 180.0)) <= 0:
                raise ValueError(f"导航状态 {name}.timeout_s 必须大于 0")
    return task, task_path


def first_trajectory_path(task, task_path):
    current = task["entry_state"]
    visited = set()
    while current not in visited:
        visited.add(current)
        state = task["states"][current]
        if state["type"] == "trajectory":
            path = Path(state["file"])
            return path if path.is_absolute() else task_path.parent / path
        current = state.get("next")
        if current is None:
            break
    raise ValueError("从 entry_state 无法找到轨迹状态")


class TaskStateMachine(DualArmPlayer):
    def __init__(self, task, task_path):
        super().__init__(first_trajectory_path(task, task_path))
        self.task = task
        self.task_path = task_path
        self.defaults = task.get("defaults", {})
        self.gripper_results = {}
        self.history = []
        self.navigation_client = None
        if ExecTask is not None:
            self.navigation_client = ActionClient(
                self, ExecTask, "/woosh_robot/robot/ExecTask")
        self.active_navigation_goal = None

        self.gripper_publishers = {}
        self.stop_publishers = {}
        namespaces = {"left": self.left_ns, "right": self.right_ns}
        for arm, namespace in namespaces.items():
            prefix = f"/{namespace}/rm_driver"
            self.gripper_publishers[(arm, "pick")] = self.create_publisher(
                Gripperpick, f"{prefix}/set_gripper_pick_cmd", 10)
            self.gripper_publishers[(arm, "pick_on")] = self.create_publisher(
                Gripperpick, f"{prefix}/set_gripper_pick_on_cmd", 10)
            self.gripper_publishers[(arm, "position")] = self.create_publisher(
                Gripperset, f"{prefix}/set_gripper_position_cmd", 10)
            self.stop_publishers[arm] = self.create_publisher(
                Empty, f"{prefix}/move_stop_cmd", 10)
            self.create_subscription(
                Bool, f"{prefix}/set_gripper_pick_result",
                lambda msg, a=arm: self._gripper_result(a, "pick", msg), 10)
            self.create_subscription(
                Bool, f"{prefix}/set_gripper_pick_on_result",
                lambda msg, a=arm: self._gripper_result(a, "pick_on", msg), 10)
            self.create_subscription(
                Bool, f"{prefix}/set_gripper_position_result",
                lambda msg, a=arm: self._gripper_result(a, "position", msg), 10)

    def _gripper_result(self, arm, command, msg):
        self.gripper_results[(arm, command)] = bool(msg.data)

    def _resolve_trajectory(self, filename):
        path = Path(filename).expanduser()
        return path.resolve() if path.is_absolute() else (self.task_path.parent / path).resolve()

    def _setting(self, state, name, fallback):
        return state.get(name, self.defaults.get(name, fallback))

    def _current_start_error(self, point):
        errors = []
        if point["left_deg"]:
            errors.append(self._max_joint_error_deg(
                self._get_current_joint_array("l_joint"),
                [value * 3.141592653589793 / 180.0 for value in point["left_deg"]]))
        if point["right_deg"]:
            errors.append(self._max_joint_error_deg(
                self._get_current_joint_array("r_joint"),
                [value * 3.141592653589793 / 180.0 for value in point["right_deg"]]))
        return max(errors, default=0.0)

    def execute_trajectory(self, state_name, state):
        path = self._resolve_trajectory(state["file"])
        self.load_trajectory(path)
        first = self.trajectory[0]
        last = self.trajectory[-1]
        move_to_start = bool(state.get("move_to_start", False))
        join_tolerance = float(self._setting(state, "join_tolerance_deg", 2.0))
        timeout = float(self._setting(state, "trajectory_timeout_s", 60.0))
        tolerance = float(self._setting(state, "joint_tolerance_deg", 1.0))
        stable_samples = int(self._setting(state, "stable_samples", 5))
        speed_scale = float(self._setting(
            state, "speed_scale", DEFAULT_PLAYBACK_SPEED_SCALE))

        self.get_logger().info(f"[{state_name}] 加载轨迹 {path.name} ({len(self.trajectory)} 帧)")
        if move_to_start:
            self.move_to_start(first["left_deg"], first["right_deg"],
                               speed=int(state.get("move_to_start_speed", 20)))
        else:
            start_error = self._current_start_error(first)
            if start_error > join_tolerance:
                raise RuntimeError(
                    f"轨迹衔接误差 {start_error:.2f}° 超过 {join_tolerance:.2f}°，拒绝跳转")

        if not self._play_range(0, len(self.trajectory) - 1, speed_scale):
            raise RuntimeError("轨迹发送被中断")
        if bool(state.get("wait_until_reached", True)):
            self.wait_for_joint_targets(
                last["left_deg"], last["right_deg"], timeout=timeout,
                tolerance_deg=tolerance, stable_samples=stable_samples,
                description=f"轨迹 {path.name} 终点")

    def execute_gripper(self, state_name, state):
        command = state["command"]
        arms = list(dict.fromkeys(state["arms"]))
        wait_result = bool(state.get("wait_for_result", True))
        result_timeout = float(self._setting(state, "gripper_timeout_s", 5.0))
        if "timeout_s" in state:
            message_timeout_s = int(state["timeout_s"])
        elif "timeout_ms" in state:
            # 兼容旧任务：旧代码把该配置误标为毫秒，转换成官方接口的秒。
            legacy_timeout_ms = int(state["timeout_ms"])
            message_timeout_s = max(1, (legacy_timeout_ms + 999) // 1000)
            self.get_logger().warn(
                f"[{state_name}] timeout_ms 已弃用，请改为 timeout_s；"
                f"本次按 {message_timeout_s}s 执行")
        else:
            message_timeout_s = 3
        if not 1 <= message_timeout_s <= 65535:
            raise ValueError("timeout_s 必须在 1~65535 秒范围内")
        if result_timeout <= 0:
            raise ValueError("gripper_timeout_s 必须大于 0")

        if command in ("pick", "pick_on"):
            speed = int(state.get("speed", 200))
            force = int(state.get("force", 200))
            if not 1 <= speed <= 1000 or not 50 <= force <= 1000:
                raise ValueError(
                    "夹爪 speed 必须在 1~1000、force 必须在 50~1000 范围内")
        else:
            position = int(state["position"])
            if not 1 <= position <= 1000:
                raise ValueError("夹爪 position 必须在 1~1000 范围内")

        for arm in arms:
            self.gripper_results[(arm, command)] = None
            if command in ("pick", "pick_on"):
                msg = Gripperpick()
                msg.speed = speed
                msg.force = force
            else:
                msg = Gripperset()
                msg.position = position
            msg.block = bool(state.get("block", True))
            msg.timeout = message_timeout_s
            self.gripper_publishers[(arm, command)].publish(msg)
        self.get_logger().info(f"[{state_name}] 已发送 {command} 到 {arms}")

        if not wait_result:
            return
        deadline = time.monotonic() + result_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            values = [self.gripper_results[(arm, command)] for arm in arms]
            if any(value is False for value in values):
                failed = [arm for arm, value in zip(arms, values) if value is False]
                raise RuntimeError(f"夹爪 {failed} 返回失败")
            if all(value is True for value in values):
                self.get_logger().info(f"[{state_name}] 所有夹爪动作完成")
                return
        pending = [arm for arm in arms if self.gripper_results[(arm, command)] is None]
        raise RuntimeError(f"等待夹爪结果超时，未完成: {pending}")

    def execute_wait(self, state_name, state):
        duration = float(state.get("duration_s", 0.0))
        if duration < 0:
            raise ValueError("duration_s 不能为负数")
        self.get_logger().info(f"[{state_name}] 等待 {duration:.2f}s")
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(0.05, deadline - time.monotonic()))

    def _wait_future(self, future, timeout_s, description):
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            raise TimeoutError(f"{description}超时 ({timeout_s:.1f}s)")
        error = future.exception()
        if error is not None:
            raise RuntimeError(f"{description}异常: {error}")
        return future.result()

    def cancel_navigation(self):
        goal = self.active_navigation_goal
        if goal is None:
            return
        try:
            future = goal.cancel_goal_async()
            self._wait_future(future, 3.0, "取消导航")
            self.get_logger().warn("已请求取消当前底盘导航任务")
        except Exception as error:
            self.get_logger().error(f"取消底盘导航失败: {error}")
        finally:
            self.active_navigation_goal = None

    def execute_navigation(self, state_name, state):
        if self.navigation_client is None:
            raise RuntimeError(
                "任务包含 navigation 状态，但未安装 Woosh ROS2 消息包: "
                f"{WOOSH_IMPORT_ERROR}")
        server_timeout = float(state.get("server_timeout_s", 10.0))
        timeout = float(state.get("timeout_s", 180.0))
        if not self.navigation_client.wait_for_server(timeout_sec=server_timeout):
            raise TimeoutError(
                f"Woosh ExecTask Action 服务未在 {server_timeout:.1f}s 内上线")

        goal = ExecTask.Goal()
        # 旧 Woosh 实现使用秒级 Unix 时间，兼容可能为 int32 的 task_id 字段。
        goal.arg.task_id = int(time.time())
        goal.arg.mark_no = int(state["mark_no"])
        goal.arg.type = Type()
        goal.arg.type.value = int(state.get("task_type", 1))
        goal.arg.direction = Direction()
        goal.arg.direction.value = int(state.get("direction", 0))
        goal.arg.has_field = int(state.get("has_field", 255))
        goal.arg.task_type_no = int(state.get("task_type_no", 0))

        self.get_logger().info(
            f"[{state_name}] 请求导航到预设点 mark_no={goal.arg.mark_no}")
        send_future = self.navigation_client.send_goal_async(goal)
        goal_handle = self._wait_future(send_future, server_timeout, "等待导航任务接受")
        if not goal_handle.accepted:
            raise RuntimeError("Woosh 拒绝导航任务")

        self.active_navigation_goal = goal_handle
        try:
            result_future = goal_handle.get_result_async()
            wrapped_result = self._wait_future(result_future, timeout, "等待导航完成")
            if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(
                    f"导航未成功，Action status={wrapped_result.status}")
            self.get_logger().info(
                f"[{state_name}] 已到达预设点 mark_no={goal.arg.mark_no}")
        except TimeoutError:
            self.cancel_navigation()
            raise
        finally:
            self.active_navigation_goal = None

        settle = float(state.get("settle_time_s", 0.0))
        if settle < 0:
            raise ValueError("settle_time_s 不能为负数")
        if settle > 0:
            self.execute_wait(state_name, {"duration_s": settle})

    def stop_arms(self):
        for publisher in self.stop_publishers.values():
            publisher.publish(Empty())
        self.get_logger().error("已向左右臂发送 move_stop_cmd")

    def abort_motion(self):
        self.cancel_navigation()
        self.stop_arms()

    def run_task(self):
        current = self.task["entry_state"]
        max_transitions = int(self.defaults.get("max_state_transitions", 100))
        transitions = 0
        final_result = "failure"

        while rclpy.ok() and current is not None:
            transitions += 1
            if transitions > max_transitions:
                raise RuntimeError("状态跳转次数超限，可能存在无限循环")
            state = self.task["states"][current]
            started = datetime.now().isoformat(timespec="milliseconds")
            record = {"state": current, "type": state["type"], "started": started}
            self.get_logger().info(f"进入状态 [{current}] type={state['type']}")
            try:
                if state["type"] == "trajectory":
                    self.execute_trajectory(current, state)
                elif state["type"] == "gripper":
                    self.execute_gripper(current, state)
                elif state["type"] == "navigation":
                    self.execute_navigation(current, state)
                elif state["type"] == "wait":
                    self.execute_wait(current, state)
                elif state["type"] == "end":
                    final_result = str(state.get("result", "success"))
                    if bool(state.get("stop_arms", False)):
                        self.abort_motion()
                    record["status"] = "completed"
                    record["finished"] = datetime.now().isoformat(timespec="milliseconds")
                    self.history.append(record)
                    break
                record["status"] = "completed"
                current = state.get("next")
            except Exception as error:
                record["status"] = "failed"
                record["error"] = str(error)
                self.get_logger().error(f"状态 [{current}] 失败: {error}")
                failure_state = state.get("on_failure", self.defaults.get("on_failure"))
                if failure_state is None:
                    self.abort_motion()
                    raise
                current = failure_state
            finally:
                if "finished" not in record:
                    record["finished"] = datetime.now().isoformat(timespec="milliseconds")
                    self.history.append(record)
        return final_result

    def save_history(self, result):
        output_dir = self.task_path.parent / "task_logs"
        output_dir.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output = output_dir / f"{self.task.get('task_name', 'task')}_{timestamp}.json"
        with open(output, "w", encoding="utf-8") as stream:
            json.dump({"task": str(self.task_path), "result": result,
                       "history": self.history}, stream, ensure_ascii=False, indent=2)
        return output


def main():
    parser = argparse.ArgumentParser(description="双臂轨迹与夹爪 JSON 任务状态机")
    parser.add_argument("task", help="任务 JSON 文件")
    parser.add_argument("--yes", action="store_true", help="跳过启动前人工确认")
    args = parser.parse_args()
    task, task_path = load_task(args.task)
    if not args.yes:
        answer = input(f"即将执行真机任务 {task.get('task_name', task_path.name)}，输入 RUN 确认: ")
        if answer.strip() != "RUN":
            print("已取消")
            return

    rclpy.init()
    node = None
    result = "failure"
    try:
        node = TaskStateMachine(task, task_path)
        node.wait_ready(timeout=10.0)
        result = node.run_task()
        print(f"任务结束: {result}")
    except KeyboardInterrupt:
        print("\n任务被用户中断")
        if node is not None:
            node.abort_motion()
    except Exception as error:
        print(f"任务异常: {error}")
        if node is not None:
            node.abort_motion()
    finally:
        if node is not None:
            print(f"日志: {node.save_history(result)}")
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
