# 双臂轨迹录制与回放

一个 ROS2 Python 程序，用于 RealMan 机械臂的双臂关节轨迹录制和回放，无视觉依赖。

## 文件

- `dual_arm_teach_replay.py` — 主程序（录制 + 回放）

## 用法

```bash
# 录制轨迹
python3 dual_arm_teach_replay.py record

# 回放轨迹
python3 dual_arm_teach_replay.py replay
```

## 录制模式

| 按键 | 功能 |
|------|------|
| R | 开始/结束一段轨迹，结束后自动保存 JSONL |
| 1 | 闭合左夹爪，成功后写入状态机 |
| 2 | 打开左夹爪，成功后写入状态机 |
| 3 | 闭合右夹爪，成功后写入状态机 |
| 4 | 打开右夹爪，成功后写入状态机 |
| S | 保存当前任务状态机 JSON |
| Space | 标记关键点 |
| Q | 保存任务并退出 |

一次启动对应一个任务录制会话，输出结构：

```text
data/recorded_task_YYYYMMDD_HHMMSS/
├── trajectory_001.jsonl
├── trajectory_002.jsonl
├── trajectory_003.jsonl
└── task.json
```

例如依次操作 `R→R、R→R、1、3、R→R、2、4、S`，会记录三段轨迹，并依次记录左闭合、右闭合、左打开和右打开。每个动作只控制指定夹爪，并在该侧 result 成功后写入任务。

录制终端只显示帧数、时长和采样频率，不显示实时关节角。

每段按 `R` 结束后会自动裁剪首尾接近静止的采样：使用约 100ms 窗口计算左右臂所有关节的最大角速度，默认活动阈值为 `0.8°/s`，并在有效动作两端各保留约 100ms 缓冲。轨迹中间的停顿不会被删除。裁剪统计会写入任务状态中的 `recording_trim`。

如果整段没有达到运动阈值，或裁剪后少于 10 帧，程序会拒绝保存该段。相关参数位于 `dual_arm_teach_replay.py` 顶部：

```python
TRIM_WINDOW_FRAMES = 5
TRIM_PADDING_FRAMES = 5
TRIM_MOTION_THRESHOLD_DEG_S = 0.8
TRIM_MIN_FRAMES = 10
```

## 回放模式

运行 `python3 dual_arm_teach_replay.py replay` 后会同时扫描：

- `data/*/task.json`：新版录制生成的任务目录；
- `data/dual_arm_trajectory_*.jsonl`：改造前的旧版单轨迹文件。

菜单示例：

```text
[0] [任务] recorded_task_20260718_153000_123  (3段轨迹, 4个夹爪动作)
[1] [单轨迹] dual_arm_trajectory_20260717_120000.jsonl  (125.3 KB)
```

选择“任务”后要求输入 `RUN`，随后按 `task.json` 执行全部轨迹和独立夹爪状态；选择“单轨迹”时先通过 MoveJ 回起点并确认到位，再经一次人工确认，把整条带时间戳的轨迹作为一个目标提交给官方 `dual_rm_control` 的 `FollowJointTrajectory` Action。控制器执行三次样条细分，再以稳定的 20ms 周期向 `movej_canfd_cmd` 透传。程序不再人为分成 5 段，避免段间减速、停顿和重新起步。

回放默认使用 `speed_scale: 0.5`，即用示教记录的两倍时间执行轨迹。任务状态可以单独覆盖该值；`1.0` 表示示教原速。新录制生成的任务文件也默认写入 `0.5`。

回放加载轨迹后默认执行保守的7点二阶 Savitzky–Golay 平滑。平滑只修改内存中的执行副本，不覆盖原始 JSONL；前后各5帧保持原值，每个关节每帧的修正量限制在 `±0.3°`。终端会显示左右臂修改帧数、最大修正量和平均修正量。参数位于 `dual_arm_teach_replay.py`：

```python
SMOOTHING_ENABLED = True
SMOOTHING_LOCKED_EDGE_FRAMES = 5
SMOOTHING_MAX_CORRECTION_DEG = 0.3
```

滤波可削弱示教采样噪声，但会轻微改变中间关节位置，不能保证双臂末端相对位姿完全不变。共同夹持负载前应先做空载、小速度验证。

`prepare_trajectory_for_playback()` 是后续视觉偏移适配的接入点。视觉、TF、IK 和插值模块最终仍需生成相同格式的双臂关节轨迹，底层透传接口保持不变。

## JSON 任务状态机

`task_state_machine.py` 将底盘导航、多条轨迹、夹爪动作和等待组合为可配置任务：

```text
导航到工作点 → 轨迹1 → 轨迹2 → 左夹爪闭合 → 右夹爪闭合
→ 等待稳定 → 轨迹3 → 左夹爪打开 → 右夹爪打开
```

```bash
cp teach_replay/task.example.json teach_replay/task.local.json
python3 teach_replay/task_state_machine.py teach_replay/task.local.json
```

也可以不直接调用状态机，通过统一 replay 菜单选择任务：

```bash
python3 teach_replay/dual_arm_teach_replay.py replay
```

程序要求输入 `RUN` 后才会开始。轨迹路径相对于任务 JSON 解析。通常只有第一条轨迹设置 `move_to_start: true`；后续轨迹会检查当前位置与轨迹起点的衔接误差。每条轨迹结束后等待双臂到位；每个夹爪状态必须且只能指定左侧或右侧，等待该侧官方 result。失败默认进入 `abort`：取消尚在执行的导航并向双臂发送 `move_stop_cmd`。

支持的状态类型：

| type | 作用 |
|------|------|
| `trajectory` | 加载 JSONL、检查衔接、提交官方轨迹 Action 并等待终点 |
| `gripper` | 执行 `pick`、`pick_on` 或 `position` 并等待结果 |
| `navigation` | 通过 Woosh `ExecTask` 导航到后台预设点 `mark_no`，等待成功或超时取消 |
| `wait` | 保持 ROS 回调处理的定时等待 |
| `end` | 结束任务，可配置停止双臂 |

任务日志保存在任务 JSON 同目录的 `task_logs/`。

> 示例的 `position: 1000` 是否对应完全打开必须在现场低风险验证。驱动返回成功不等于已经确认抓住物体。

夹爪消息的 `timeout_s` 按睿尔曼接口定义使用秒为单位，默认3秒；旧任务中的 `timeout_ms: 3000` 会兼容转换为3秒并输出弃用警告。力控夹取的 `force` 按官方文档限制为 `50~1000`。

## 依赖

- ROS2 Humble
- `rm_ros_interfaces`（Movej、Jointpos、Gripperpick、Gripperset 消息）
- `control_msgs`、`trajectory_msgs`、`action_msgs`
- 真机回放前必须启动 `dual_rm_control`，提供左右臂 `follow_joint_trajectory` Action
- 导航状态额外依赖 `woosh_robot_msgs`、`woosh_task_msgs` 和 `action_msgs`
- rclpy, sensor_msgs

### 位置阶跃保护

为降低控制器 `0x4000` 位置指令阶跃告警，回放前和每段发送时会执行：

- MoveJ 到起点后，根据关节反馈连续确认到位；
- 把发送瞬间的实际关节反馈作为轨迹 `t=0` 边界点；
- 检查轨迹时间戳严格递增、关节数和数值有效；
- 相邻记录帧任一关节变化超过 `8°` 时拒绝回放；
- 当前反馈与本段首帧误差超过 `2°` 时拒绝发送；
- 平滑只允许每个关节相对原记录点修改 `±0.3°`，首尾5帧不修改；
- 左右臂 Action 均成功接受后才等待执行结果，超时或异常会取消轨迹。

上述保护可以阻止明显的软件指令阶跃，但不能修复驱动器报告的 FOC 状态错误。若空载、低速、平滑轨迹仍出现 FOC 错误，应停止回放并检查机械臂使能、关节故障码、供电、负载和驱动器状态。

## 数据格式

每行一个 JSON 对象：

```json
{"t": 0.000, "left": [0.0, -45.0, 45.0, ...], "right": [0.0, -45.0, 45.0, ...]}
```

- `t`: 单调时钟产生的相对时间（秒，保存到微秒精度），不受系统校时或 ROS `/clock` 回退影响
- `left`: 左臂 6 个关节角度（度）
- `right`: 右臂 6 个关节角度（度）
