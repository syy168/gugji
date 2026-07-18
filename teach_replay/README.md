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
| R | 开始/停止录制 |
| S | 保存轨迹到 data/ 目录 |
| Space | 标记关键点 |
| Q | 退出（自动保存） |

录制结果保存为 JSONL 格式：`data/dual_arm_trajectory_YYYYMMDD_HHMMSS.jsonl`

## 回放模式

1. 选择要回放的轨迹文件
2. 确认后自动平滑移动到轨迹起点
3. 逐段确认回放（分 5 段）

## 依赖

- ROS2 Humble
- `rm_ros_interfaces`（Movej 消息）
- rclpy, sensor_msgs

## 数据格式

每行一个 JSON 对象：

```json
{"t": 0.000, "left": [0.0, -45.0, 45.0, ...], "right": [0.0, -45.0, 45.0, ...]}
```

- `t`: 相对时间（秒）
- `left`: 左臂 6 个关节角度（度）
- `right`: 右臂 6 个关节角度（度）
