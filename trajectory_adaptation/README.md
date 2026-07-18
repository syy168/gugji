# 第三阶段：ArUco 坐标变换与轨迹适配

## 当前实现边界

本阶段目前包含两部分：

1. **离线坐标变换和关键帧末端目标生成**，用于在接入 IK 和真机之前验证坐标方向与补偿结果；
2. `teach_replay/task_state_machine.py` 提供任务编排，并已支持底盘导航、轨迹、独立夹爪、等待和结束状态。

程序会读取：

1. 示教时保存的 ArUco 基准位姿；
2. 回放前保存的当前 ArUco 检测结果；
3. 相机在左右机械臂基座中的外参；
4. 示教轨迹中的抓取/放置关键帧末端位姿。

程序输出带完整中间矩阵的 YAML 审查报告。当前不会调用 IK、修改 JSONL 关节轨迹或发布机械臂命令。

> 输出文件明确标记为 `review_only_not_executable`，禁止直接用于真机运动。

## 状态机与底盘导航

第三阶段复用现有 JSON 状态机组织“到站—视觉定位—轨迹执行”流程。当前已接入的是 Woosh 预设点导航：向 `/woosh_robot/robot/ExecTask` 发送 `mark_no`，等待 Action 成功后才进入下一状态。它不直接发送 Nav2 坐标。

```json
{
  "navigate_to_workstation": {
    "type": "navigation",
    "mark_no": 1,
    "task_type": 1,
    "direction": 0,
    "timeout_s": 180.0,
    "settle_time_s": 1.0,
    "next": "trajectory_1",
    "on_failure": "abort"
  }
}
```

导航状态支持服务等待超时、执行超时取消、Action 状态检查和失败跳转。`abort` 会取消仍在执行的底盘任务并停止左右机械臂。`mark_no` 必须来自 Woosh 当前场景地图中已经配置的预设点，示例中的 `1` 只是占位。

当前还没有实现自动调用 ArUco 检测的独立状态，因此现阶段可执行链路是“导航到站 → 到站稳定等待 → 原始轨迹状态机”；视觉坐标补偿仍是离线审查结果，尚不能驱动真机轨迹。

## 坐标变换约定

统一采用：

```text
T_A_B：B 坐标系在 A 坐标系中的位姿
p_A = T_A_B · p_B
```

符号：

| 符号 | 含义 |
|------|------|
| `B` | 当前机械臂基座坐标系 |
| `C` | 相机光学坐标系 |
| `M` | ArUco 标记坐标系 |
| `E` | 机械臂末端/工具坐标系 |
| `ref` | 示教并建立基准的时刻 |
| `cur` | 正式回放前的当前时刻 |

ArUco 程序输出的是 `T_C_M`，即标记在相机坐标系中的位姿。

### 标记从相机系转换到机械臂基座系

```text
T_B_M_ref = T_B_C_ref · T_C_M_ref
T_B_M_cur = T_B_C_cur · T_C_M_cur
```

标记在机械臂基座中的刚体位移为：

```text
ΔT_B = T_B_M_cur · inverse(T_B_M_ref)
```

如果示教末端应当保持与标记相同的相对关系，则：

```text
T_M_E = inverse(T_B_M_ref) · T_B_E_ref
T_B_E_cur = T_B_M_cur · T_M_E
          = ΔT_B · T_B_E_ref
```

这也是代码中 `rigid_6d` 模式采用左乘 `ΔT_B` 的原因。矩阵乘法顺序不能交换。

### 固定相机和臂载相机

固定头部相机在机器人基座不动时，可以使用同一个外参：

```yaml
base_to_camera: {...}
```

臂载相机的位置会随机械臂变化，不能重复使用一个 `T_B_C`。必须分别记录基准时刻和当前检测时刻的相机位姿：

```yaml
reference_base_to_camera: {...}
current_base_to_camera: {...}
```

对于眼在手上的相机，这两个矩阵通常由以下链路实时计算：

```text
T_B_C = T_B_F · T_F_C
```

其中 `T_B_F` 来自机械臂 FK/TF，`T_F_C` 来自手眼标定。

## 适配模式

### `translation_only`

只把标记在基座坐标系中的平移量加到末端位置，保持示教末端姿态不变。适合第一轮小范围测试，但不适用于目标明显旋转的情况。

### `rigid_6d`

使用完整 `ΔT_B` 左乘示教末端位姿，同时补偿标记的平移和旋转。只有完成手眼标定、姿态方向验证和双臂约束验证后才能使用。

## 文件准备

ArUco 基准文件由视觉程序按 `C` 生成，例如：

```text
results/aruco_baseline_YYYYMMDD_HHMMSS_mmm.yaml
```

当前结果由视觉程序按 `S` 或 `P` 生成：

```text
results/YYYYMMDD_HHMMSS_mmm/result.yaml
```

复制并填写坐标外参模板：

```bash
cp trajectory_adaptation/examples/coordinate_frames.example.yaml \
   trajectory_adaptation/coordinate_frames.local.yaml
```

模板中的单位矩阵只是格式占位，不是真机标定结果。

复制并填写关键帧模板：

```bash
cp trajectory_adaptation/examples/task_keyframes.example.yaml \
   trajectory_adaptation/task_keyframes.local.yaml
```

## 运行

```bash
cd ~/Documents/gugji/guji_rewrite
python3 trajectory_adaptation/coordinate_transform_adapter.py \
  --baseline results/aruco_baseline_YYYYMMDD_HHMMSS_mmm.yaml \
  --current results/YYYYMMDD_HHMMSS_mmm/result.yaml \
  --frames trajectory_adaptation/coordinate_frames.local.yaml \
  --task trajectory_adaptation/task_keyframes.local.yaml \
  --output results/trajectory_adaptation_review.yaml
```

默认拒绝 `quality_ok=false` 的当前检测结果。`--allow-low-quality` 只允许用于离线调试，不允许用于真机。

## 输出检查

输出为每个关键帧保存：

- `reference_base_to_marker`
- `current_base_to_marker`
- `delta_in_base`
- `taught_base_to_tool`
- `adapted_base_to_tool`
- 平移距离和旋转角
- `ik_status: not_computed`

至少应人工检查：

1. 标记沿相机画面右侧移动时，在机械臂基座中的位移方向是否正确；
2. `ΔT_B` 的数量级是否与尺量结果一致；
3. 左右臂计算出的同一标记物理位移是否一致；
4. 输入当前位姿等于基准位姿时，输出末端位姿是否保持不变；
5. 仅产生已允许的小范围补偿，超限时程序是否拒绝生成报告。

程序还会拒绝组合以下不一致的输入：相机坐标系、ArUco 字典、Marker 实际尺寸和非 `T_camera_marker` 位姿语义。旧版视觉文件没有 `camera_frame` 时会在报告中产生警告。

无需 ROS2 的数学单元测试：

```bash
cd trajectory_adaptation
python3 -m unittest -v test_coordinate_transform_adapter.py
```

测试覆盖变换求逆、零偏移、旋转相机下的平移方向、仅平移模式、完整 6D 左乘关系和端到端报告生成。

## 第三阶段仍待完成

### 标定与坐标系统

- [ ] 完成头部相机到机器人公共基座的外参标定；
- [ ] 如使用臂载相机，分别完成左右相机的眼在手上标定；
- [ ] 确认左右臂基座、机器人公共基座和底盘坐标系的静态 TF；
- [ ] 确认 RealSense optical frame 与机械臂坐标轴方向；
- [ ] 建立标定质量报告、版本和失效检查机制；
- [ ] 将视觉结果与 TF/FK 按 ROS 时间戳对齐。

### 轨迹语义

- [ ] 在录制文件中真正保存关键帧，而不是只在终端显示提示；
- [ ] 记录关键帧对应的末端 FK 位姿、工具坐标系和 Marker ID；
- [ ] 记录夹爪开合、等待和搬运阶段等离散事件；
- [ ] 明确哪些轨迹段随抓取点变化、哪些段随放置点变化；
- [ ] 用关键帧和插值替代“整条关节轨迹统一偏移”的错误做法。

### IK 与轨迹生成

- [ ] 选定并验证 MoveIt2 或厂商 IK 接口；
- [ ] 为每个修正关键帧选择与示教姿态相近的 IK 解，避免关节跳变；
- [ ] 对 IK 失败、奇异位形和多解跳变进行处理；
- [ ] 在关键帧之间生成满足速度、加速度和加加速度限制的轨迹；
- [ ] 把适配后的末端轨迹转换成带时间戳的双臂关节轨迹；
- [ ] 接入 `DualArmPlayer.prepare_trajectory_for_playback()`。

### 双臂与安全

- [ ] 定义双臂共同搬运时的末端相对位姿约束；
- [ ] 做自碰撞、环境碰撞、关节限位和工作空间检查；
- [ ] 检查双臂关节速度、加速度与轨迹同步误差；
- [ ] 任一臂跟踪失败时联动停止双臂；
- [ ] 增加视觉偏移、IK 结果和轨迹变化量的多级阈值；
- [ ] 先完成仿真、空载、单臂、小偏移测试，再进行双臂负载测试；
- [ ] 建立操作员确认、急停和故障恢复流程。

### 软件验证

- [x] 为核心坐标变换函数增加不依赖 ROS2 的自动化单元测试；
- [ ] 用人工构造的纯 X/Y/Z 平移和单轴旋转验证矩阵方向；
- [ ] 使用真实标定文件和 ArUco 结果做离线回归测试；
- [ ] 增加 ROS2 TF 在线版本和可视化调试 Marker；
- [ ] 记录每次执行使用的基准、当前视觉结果、标定版本和输出轨迹。

### 状态机与导航集成

- [x] JSON 状态机支持轨迹、独立夹爪、等待和结束状态；
- [x] 增加 Woosh `ExecTask` 预设点导航状态及超时取消；
- [ ] 现场确认 `Type`、`Direction`、`has_field` 和 `task_type_no` 的实际枚举语义；
- [ ] 从 `SceneDataEasy` 按地图/点位名称解析并校验 `mark_no`；
- [ ] 增加视觉检测/基准选择状态，并把质量检查结果作为状态跳转条件；
- [ ] 增加底盘定位质量、到站位姿误差和稳定时间判据；
- [ ] 定义导航失败后的重试、回退点和人工恢复策略；
- [ ] 将通过 IK 和安全检查后的适配轨迹接入轨迹状态。

在以上项目完成前，第三阶段状态仍是“坐标变换原型完成，真机闭环未完成”。
