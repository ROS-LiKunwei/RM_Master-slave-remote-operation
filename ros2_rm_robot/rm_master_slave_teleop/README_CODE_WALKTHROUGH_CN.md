# RM65-6F 主从遥操作完整代码走读

本文按“**代码位置 → 输入输出 → 控制流 → 当前配置行为**”走读
`rm_master_slave_teleop`。阅读目标是回答以下问题：

1. RViz 中的黄色圆环怎样变成六关节目标？
2. 为什么节点启动后默认不会驱动真机？
3. `dry_run`、`FollowJointTrajectory`、CANFD 三种模式分别走哪条代码路径？
4. 速度、加速度、关节限位、自碰撞和错误状态在哪里检查？
5. 哪些安全能力已经实现，哪些仍依赖现场和人工检查？
6. 一帧六维力如何改变下一拍的 CANFD 目标？见[任意方向接触限力走读](#84-任意方向接触限力走读)。

本文只解释当前代码，不把尚未实现的能力算作已有保护。实际启动和真机操作请同时阅读
[CANFD 透传操作文档](README_CANFD_CN.md)。

## 1. 先建立整体心智模型

主臂和从臂使用同一套 RM65 六关节模型。常规主从输入和输出都是六关节位置。CANFD 开启任意方向限力时，桥在内部将局部关节目标映射到 TCP，沿实测反力修正后再用局部逆运动学返回关节空间。

```text
主臂目标 q_master[6]  →  安全桥接器  →  从臂目标 q_slave[6]
```

完整运行链路为：

```mermaid
flowchart LR
    A["真实 RM65 UDP 反馈"] -->|"/joint_states 约 200 Hz"| B["RVizJointMaster"]
    A -->|"关节位置"| C["TeleopBridge"]
    D["关节使能/错误/六维力"] --> C
    A -->|"原始六维力"| W["rm_contact_force 补偿与滤波"]
    W -->|"滤波六维力和标定状态"| C
    B -->|"/rm_teleop/master/target 50 Hz"| C
    C --> E{"output_mode"}
    E -->|"dry_run"| F["/rm_teleop/debug_trajectory"]
    E -->|"trajectory_action"| G["FollowJointTrajectory"]
    G --> H["rm_control"]
    H --> I["/rm_driver/movej_canfd_cmd"]
    E -->|"canfd_stream"| I
    I --> J["rm_driver"]
    J --> K["真实 RM65"]
```

两条真机路径不能混用：

- `trajectory_action`：必须启动 `rm_control`，桥接器把完整轨迹交给 Action server；
- `canfd_stream`：桥接器直接发布 `movej_canfd_cmd`，不能再让 `rm_control` 同时发布该话题。

## 2. 文件地图与推荐阅读顺序

| 顺序 | 文件 | 作用 |
| --- | --- | --- |
| 1 | [`launch/rm65_master_slave.launch.py`](launch/rm65_master_slave.launch.py) | 组装模型、参数和三个运行节点 |
| 2 | [`config/rm65_teleop.yaml`](config/rm65_teleop.yaml) | 当前 RM65 限位、频率、超时和安全阈值 |
| 3 | [`src/rm_rviz_joint_master.cpp`](src/rm_rviz_joint_master.cpp) | 真实反馈同步、黄色圆环、主臂目标心跳 |
| 4 | [`src/rm_teleop_bridge.cpp`](src/rm_teleop_bridge.cpp) | 双重互锁、安全状态机和三种输出后端 |
| 5 | [`include/rm_master_slave_teleop/teleop_core.hpp`](include/rm_master_slave_teleop/teleop_core.hpp) | 六关节数据类型和纯算法接口 |
| 6 | [`src/teleop_core.cpp`](src/teleop_core.cpp) | 消息解码、轨迹生成和旧版单步限速工具 |
| 7 | [`test/test_teleop_core.cpp`](test/test_teleop_core.cpp) | 纯算法单元测试 |
| 8 | [`rviz/rm65_master_slave.rviz`](rviz/rm65_master_slave.rviz) | 真实模型、主臂模型和交互标记显示配置 |
| 9 | [`src/contact_force_limit.cpp`](src/contact_force_limit.cpp) | 实测反力方向上的 TCP 位移约束与局部逆解 |
| 10 | [`rm_contact_force_control/node.py`](../../rm_contact_force_control/rm_contact_force_control/node.py) | 六维力输入、重力补偿、零偏、滤波和逐帧输出 |

`CMakeLists.txt` 生成遥操作节点、笛卡尔验证轨迹工具和算法库：

```text
teleop_core              纯算法静态/共享库接口
rm_rviz_joint_master     RViz 虚拟主臂节点
rm_teleop_bridge         安全桥接和真机输出节点
plan_cartesian_validation 笛卡尔验证轨迹离线工具
```

所有 C++ 目标使用 C++17，并开启 `-Wall -Wextra -Wpedantic`。

## 3. Launch：模型和节点怎样被组装

### 3.1 模型来源

入口是 [`generate_launch_description()`](launch/rm65_master_slave.launch.py#L33)。它读取：

- `rm_description/urdf/rm_65.urdf.xacro`；
- `rm_65_config/config/rm_65_description.srdf`；
- 本包的 `config/rm65_teleop.yaml`；
- 本包的 `rviz/rm65_master_slave.rviz`。

Xacro 命令显式传入：

```text
link6_type:=Link6_6fb
```

因此 RViz 主臂、桥接器碰撞模型都使用 RM65-6FB 末端模型。URDF 提供关节、连杆和限位，
SRDF 提供 `rm_group` 和允许碰撞矩阵。

### 3.2 启动的三个核心节点

Launch 创建：

1. `/rm_teleop/master/robot_state_publisher`
   - 参数 `frame_prefix=master/`；
   - 订阅 `/rm_teleop/master/joint_states`；
   - 发布 `master/base_link → master/Link1 ... master/Link6`。
2. `/rm_teleop_bridge`
   - 读取 YAML 和 URDF/SRDF；
   - 接收真实反馈与主臂目标；
   - 根据 `output_mode` 选择输出后端。
3. `/rm_rviz_joint_master`
   - 接收真实 `/joint_states`；
   - 生成虚拟主臂关节状态和六个交互圆环。

当 `start_rviz:=true` 时，还会启动 `rviz2`。

### 3.3 三个 launch 参数

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `output_mode` | `dry_run` | `dry_run`、`trajectory_action` 或 `canfd_stream` |
| `allow_hardware_output` | `false` | 第一层真机许可，不等于已经解锁 |
| `start_rviz` | `true` | 是否启动 RViz |

Launch 默认值与 YAML 默认值都采用 `dry_run + false`。Launch 传入的值覆盖 YAML，因此普通启动：

```bash
ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py
```

不能通过服务解锁真机。

## 4. 关键消息的数据形状

### 4.1 真实反馈与主臂目标：`sensor_msgs/msg/JointState`

逻辑上使用固定六关节数组：

```text
name     = [joint1, joint2, joint3, joint4, joint5, joint6]
position = [q1, q2, q3, q4, q5, q6]              # rad
velocity = [dq1, dq2, dq3, dq4, dq5, dq6]        # 可选
```

真实 RM 驱动当前主要在 `/joint_states.position` 中提供位置，`velocity` 可以为空。
代码按关节名重排，不依赖消息中的原始顺序。

主臂节点在 `/rm_teleop/master/target` 中同时填入 `position[6]` 和 `velocity[6]`。
但当前桥接器调用 `decode_joint_state(..., position)`，**只读取位置，不使用主臂 velocity 字段**。

### 4.2 CANFD 输出：`rm_ros_interfaces/msg/Jointpos`

[`update_canfd()`](src/rm_teleop_bridge.cpp#L896) 填入：

```text
joint  = next[6]       # 本周期限速后的六关节位置
follow = canfd_follow  # 当前 YAML 设为 true（高跟随）
expand = 0.0
dof    = 6
```

该消息发布到 `/rm_driver/movej_canfd_cmd`。

### 4.3 安全反馈

桥接器还订阅：

| 话题 | 用途 |
| --- | --- |
| `/rm_driver/udp_joint_en_flag` | 六关节是否全部使能 |
| `/rm_driver/udp_joint_error_code` | 六关节错误码是否全部为 0 |
| `/rm_driver/udp_rm_err` | 控制器错误是否为空/为 0 |
| `/rm_driver/udp_six_force` | 原始三轴力与力矩，用于可选超限保护，也供力控节点处理 |
| `/rm_contact_force/filtered_wrench` | 补偿后的 `WrenchStamped`，开启 CANFD 任意方向限力后由桥订阅 |
| `/rm_contact_force/status` | 负载标定可用性与反馈异常状态 |

## 5. RViz 主臂节点逐段走读

代码位于 [`src/rm_rviz_joint_master.cpp`](src/rm_rviz_joint_master.cpp)。

### 5.1 构造函数：先建模型，不创建圆环

[`RvizJointMaster()`](src/rm_rviz_joint_master.cpp#L48) 完成：

1. 读取话题、频率和六关节名称；
2. 解析 URDF/SRDF，要求 `rm_group` 恰好包含 6 个变量；
3. 查找六个 `RevoluteJointModel`，读取 URDF 上下限；
4. 创建 Interactive Marker server；
5. 创建主臂目标和主臂显示状态 publisher；
6. 订阅真实 `/joint_states`；
7. 创建 `/rm_teleop/set_master_enabled` 服务；
8. 创建 50 Hz 目标心跳 timer 和 10 Hz 显示 timer。

构造完成后 `enabled_=false`。因此节点在线不代表圆环存在，也不会发布目标心跳。

### 5.2 真实反馈同步

[`on_feedback()`](src/rm_rviz_joint_master.cpp#L192) 检查：

- `name.size() == position.size()`；
- 六个目标关节名都出现；
- 没有重复关节；
- 六个位置都是有限数。

第一次收到合法反馈且主臂未启用时：

```text
slave_position  ← 真实反馈
master_position ← slave_position
```

这保证虚拟主臂初始姿态与真机一致。

### 5.3 启用服务为什么不会直接运动

调用：

```bash
ros2 service call /rm_teleop/set_master_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

[`set_enabled()`](src/rm_rviz_joint_master.cpp#L386) 先检查：

1. 真实反馈在 `0.20 s` 内是新鲜的；
2. `/rm_teleop/master/target` 确实存在桥接器订阅者。

通过后再次执行：

```text
master_position = slave_position
master_velocity = 0
enabled = true
```

然后才创建黄色圆环。这个服务只启用“主臂目标源”，不修改桥接器的
`hardware_enabled`，所以它本身不能解除真机锁。

传入 `false` 时会：

- 停止目标心跳；
- 清除所有圆环；
- 把虚拟主臂重新同步到最新真实姿态。

### 5.4 六个黄色圆环怎样生成

[`create_markers()`](src/rm_rviz_joint_master.cpp#L279) 对每个关节执行：

1. 用当前 `master_position[6]` 做正运动学；
2. 取该关节子连杆在基座坐标系中的变换；
3. 把关节局部旋转轴变换到基座坐标系；
4. 创建一个黄色中心球和一个 48 段 `LINE_STRIP` 圆环；
5. 将交互模式设为 `ROTATE_AXIS`；
6. 把 marker 名称映射到关节索引 0～5。

前三个关节圆环尺度为 `0.18`，后三个为 `0.12`，方便在 RViz 中选取。

### 5.5 拖动圆环怎样得到关节增量

[`on_marker_feedback()`](src/rm_rviz_joint_master.cpp#L429) 分三类事件：

- `MOUSE_DOWN`：记录起始四元数、起始关节角和时间；
- `POSE_UPDATE`：计算相邻两帧四元数差；
- `MOUSE_UP`：速度清零并按新姿态重建全部圆环。

相邻姿态差：

```text
delta = orientation_now × conjugate(orientation_last)
```

再转成轴角，根据旋转轴与该关节轴的点积确定正负号，累计为关节角增量：

```text
q_new = clamp(q_at_mouse_down + accumulated_delta,
              urdf_lower, urdf_upper)
```

候选姿态会先经过 MoveIt 自碰撞检查。如果碰撞，则恢复上一个姿态并重建 marker。

代码还计算并截断 `master_velocity[index]` 到 `±0.40 rad/s`，但这个 velocity 只是写进
主臂 `JointState`。它**不会限制圆环单次位置跳变**，桥接器也不读取它。真正作用于真机输出的
CANFD 的速度、加速度和 jerk 约束由 `rm_ruckig_otg` 处理。Action 的速度和加速度约束来自三次轨迹生成器。

### 5.6 50 Hz 目标心跳

[`publish_target_heartbeat()`](src/rm_rviz_joint_master.cpp#L526) 仅在 `enabled=true` 时运行：

- 若真实反馈超过 `0.20 s` 未更新，立即禁用主臂并清除圆环；
- 否则以 50 Hz 发布六关节目标。

即使用户没有继续拖动，心跳仍持续刷新时间戳。这使桥接器的 `target_timeout=0.20 s`
能够检测主臂节点掉线或被禁用。

## 6. 桥接器构造与接口

代码位于 [`src/rm_teleop_bridge.cpp`](src/rm_teleop_bridge.cpp)。

### 6.1 构造阶段

[`TeleopBridge()`](src/rm_teleop_bridge.cpp#L60) 依次完成：

1. 读取并验证 6 个关节名和四组限位数组；
2. 检查 `output_mode` 只能是三种合法值；
3. 读取频率、超时、误差阈值和力保护参数；
4. 解析 URDF/SRDF，创建 MoveIt 自碰撞场景；
5. 创建调试、状态、CANFD、停止 publisher 和 Action client；
6. 订阅真实反馈、主臂目标、使能、错误和六维力；
7. 创建 `/rm_teleop/set_hardware_enabled` 服务；
8. 按 `control_rate` 创建主循环 timer（当前 YAML 为 200 Hz）；
9. 发布 `hardware_enabled=false` 和 locked 状态。

CANFD publisher 和 Action client 在构造时都会创建，但“接口存在”不等于“正在发送”。
真正输出由 `output_mode` 和 `hardware_enabled` 控制。

### 6.2 反馈回调

[`on_feedback()`](src/rm_teleop_bridge.cpp#L317) 调用共享函数 `decode_joint_state()`，按名称得到：

```text
measured_position[6]
```

CANFD 跟踪检查比较实测关节位置和上一拍 Ruckig 参考位置。每次解除 CANFD 硬件锁时，
Ruckig 以最新实测位置初始化，初始参考速度和加速度为零。

### 6.3 主臂目标回调

[`on_target()`](src/rm_teleop_bridge.cpp#L330) 依次检查：

1. 六关节消息完整、无重复、数值有限；
2. 目标位于软件限位内，并额外保留 `0.03 rad` 边界；
3. 目标本身不发生 SRDF 自碰撞。

合法目标保存到 `target_position[6]`，同时刷新 `last_target_time`。只有位置实际变化超过
`1e-8 rad` 时，`target_sequence` 才递增；但没有变化的 50 Hz 心跳仍会刷新目标新鲜度。

若硬件已经解锁且收到自碰撞目标，会直接触发安全跳闸。

### 6.4 使能、错误和六维力回调

- 任一 `joint_error != 0`：活动状态下跳闸；
- `udp_rm_err` 报告非零错误：活动状态下跳闸；
- 任一关节未使能：活动状态下跳闸；
- 开启力保护后，计算三维力和三维力矩的欧氏模长，超过阈值则跳闸。

关节使能、错误反馈和 `on_force()` 的原始六维力超限检查按消息到达时处理，独立超时检查覆盖 `/joint_states` 和主臂目标。启用任意方向限力时，桥还要求滤波六维力和负载标定状态都在 `100 ms` 内。

## 7. 双重互锁和安全状态机

### 7.1 两层锁不是同一个变量

```text
allow_hardware_output   启动参数，只读的第一层许可
hardware_enabled        运行时状态，服务控制的第二层锁
```

真机输出需要同时满足：

```text
output_mode != dry_run
AND allow_hardware_output == true
AND hardware_enabled == true
AND safety_ready() == true
```

节点每次启动都把 `hardware_enabled` 初始化为 `false`。

### 7.2 `safety_ready()` 检查什么

[`safety_ready()`](src/rm_teleop_bridge.cpp#L584) 按顺序检查：

1. 最近一次接受的关节反馈未超过 `feedback_timeout`（默认 `0.10 s`）；
2. 最近一次接受的主臂目标未超过 `target_timeout`（默认 `0.20 s`）；
3. 当 `require_enable_feedback=true` 时，已收到关节使能反馈且六个关节均已使能；
4. 当 `require_error_feedback=true` 时，已收到两类错误反馈且最近一次均无故障；
5. 真实测量位置仍在配置关节限位内。
6. CANFD 任意方向限力启用时，有近期有效的滤波六维力和负载标定状态，且合力、合力矩低于任务停止门限。

### 7.3 解锁服务

[`set_hardware_enabled(true)`](src/rm_teleop_bridge.cpp#L629) 在上述检查之外还验证：

- `dry_run` 永远拒绝解锁；
- `allow_hardware_output=false` 时拒绝；
- Action 模式要求 Action server 已存在；
- CANFD 模式要求命令话题只有一个发布者和一个匹配订阅者，且实测位置在软件限位内。

首次解除 CANFD 硬件锁时，在从臂静止的前提下初始化参考状态：

```text
otg.position = measured_position
otg.velocity = 0
otg.acceleration = 0
hardware_enabled = true
```

这使 CANFD 输出从解锁瞬间的真实反馈位置开始爬升，而不是从旧参考或零位开始。

桥接器检查 ROS 图中的端点数量。用以下命令确认端点身份：

```bash
ros2 topic info /rm_driver/movej_canfd_cmd --verbose
```

CANFD 模式必须恰好只有 `/rm_teleop_bridge` 一个发布者和 `/rm_driver` 一个订阅者。

### 7.4 主循环

[`update()`](src/rm_teleop_bridge.cpp#L704) 按配置周期执行（当前名义周期为 5 ms）：

```text
dry_run?
  ├─ 是：update_dry_run()，永远不看 hardware_enabled
  └─ 否：hardware_enabled?
          ├─ 否：直接 return
          └─ 是：safety_ready() → 选择 Action 或 CANFD
```

### 7.5 跳闸和停止

[`trip()`](src/rm_teleop_bridge.cpp#L1052) 在活动状态下：

1. `hardware_enabled=false`；
2. 若存在 Action goal，则异步取消；
3. 清除 Action 活动/等待状态；
4. 向 `/rm_driver/move_stop_cmd` 发布一次空消息；
5. 发布 `SAFETY TRIP: 原因`。

主动调用 `set_hardware_enabled(false)` 也走同一停止逻辑；只有此前确实处于活动状态时才请求
硬件停止。软件停止不是物理急停的替代品。

## 8. 三种输出模式

### 8.1 `dry_run`

入口是 [`update_dry_run()`](src/rm_teleop_bridge.cpp#L738)。条件为：

- 真实反馈新鲜；
- 至少收到一个主臂目标；
- 目标序号相对上次调试输出有变化。

代码从当前真实位置到最新目标生成完整平滑轨迹，逐点做自碰撞检查，然后只发布：

```text
/rm_teleop/debug_trajectory
```

它不调用 Action，也不发布 CANFD。即使调用硬件使能服务，`dry_run` 也会明确拒绝。

### 8.2 `trajectory_action`

入口是 [`update_action()`](src/rm_teleop_bridge.cpp#L764)。它采用串行目标策略：

1. 有 Action 正在执行时不发送新 goal；
2. Action 返回成功后，继续等待真实反馈进入 `0.03 rad` 容差；
3. 超过 `3.0 s` 仍未到位则跳闸；
4. 到位后，如果存在更新的主臂目标，再生成下一条完整轨迹；
5. 整条轨迹逐点通过自碰撞检查后才发送。

因此持续拖动 RViz 时，桥接器不会高频抢占 Action；当前目标执行完成并到位后，才追踪最新目标。

数据路径为：

```text
rm_teleop_bridge
  → /rm_group_controller/follow_joint_trajectory
  → rm_control
  → /rm_driver/movej_canfd_cmd
  → rm_driver
```

### 8.3 `canfd_stream`

入口是 [`update_canfd()`](src/rm_teleop_bridge.cpp#L896)，当前名义周期为 5 ms：

1. 检查 CANFD 端点数量，比较真实位置和 Ruckig 的上一参考位置；
2. 最大关节误差超过 `0.20 rad` 时跳闸；
3. 选取最新主臂目标或 ABG 预测目标。启用任意方向限力时，先修正候选目标；
4. 用 Ruckig 求解变化后的关节目标，预检轨迹并检查本周期参考点；
5. 检查限力后的参考是否仍在加压，复查数据新鲜度与 CANFD 端点；
6. 发布调试关节指令和 `rm_ros_interfaces/msg/Jointpos`。

这里的跟踪误差不是：

```text
abs(measured_position - RViz 最终目标)
```

而是：

```text
abs(measured_position - 当前周期内部限速参考)
```

所以允许 RViz 最终目标离当前姿态较远，但从臂必须跟得上逐周期缓慢推进的参考。

### 8.4 任意方向接触限力走读

```mermaid
flowchart TD
    Raw["原始六维力"] --> W["read_wrench：重力补偿、扣偏、滤波"]
    W --> F["on_contact_wrench：基座系反力和合力"]
    S["力控节点标定状态"] --> Check["safety_ready：测力与标定就绪"]
    F --> Check
    F --> Shape["limit_contact_goal：TCP 投影与局部逆解"]
    Q["主臂目标或 ABG 候选"] --> Shape
    Check -->|"通过"| Shape
    Check -->|"失效或超限"| Stop["trip：撤销使能并请求停止"]
    Shape --> R["OnlineTrajectory::step：本周期参考"]
    R --> Gate["复查加压方向和发送条件"]
    Gate -->|"通过"| Out["publish_canfd_command"]
    Gate -->|"失败"| Stop
```

**1. `read_wrench()` 处理测力帧。** 原始输入是六个分量 `[Fx, Fy, Fz, Mx, My, Mz]`。力控节点用 TF 将标定文件中的基座重力向量转到传感器系，计算负载重力 `m·g` 和重力矩 `c×(m·g)`。控制器扣零偏并进行 `15 Hz` 低通滤波。RM65 这条路径使用 `sensor_frame=control_frame=Link6`，每帧有效结果以 `WrenchStamped` 发布。无消息头的 `Sixforce` 输入使用本机接收时刻。 [测力回调](../../rm_contact_force_control/rm_contact_force_control/node.py#L194) · [扣偏与滤波](../../rm_contact_force_control/rm_contact_force_control/core.py#L68)

**2. 两个回调更新测力和标定状态。** [`initialize_contact_force_limit()`](src/rm_teleop_bridge.cpp#L423) 在 CANFD 限力启用后订阅 `/rm_contact_force/filtered_wrench` 和 `/rm_contact_force/status`。

- [`on_contact_status()`](src/rm_teleop_bridge.cpp#L461) 检查诊断项来自 `Link6` 的正常力控节点，已报告 `payload_identified=True`，且当前未采集标定姿态。
- [`on_contact_wrench()`](src/rm_teleop_bridge.cpp#L487) 检查 `frame_id`、有限值、同一时钟上的时间戳和关节反馈。重复或倒序测力帧无法推进已接受时间戳。用最近有效的从臂关节实测位置做正运动学，将三轴反力旋转到 `base_link`，保存 `contact_force_base_` 和力矩模长。
- 同一回调使用 `‖contact_force_base_‖` 计时。按当前 YAML，合力连续达到 `5 N` 满 `100 ms` 报告接触，`1 N` 或以下持续 `40 ms` 报告释放。`contact_confirmed_` 用于记录状态，限力和停止判断直接使用最新有效受力值。

测力回调更新缓存，运动定时器按自身周期使用最新缓存。输入和控制周期没有逐帧配对。标定或测力状态超过 `100 ms`、反馈失效、合力或合力矩达到停止门限时，`safety_ready()` 会阻止解锁或让运行中的桥进入 `trip()`。

**3. `limit_contact_goal()` 改这一拍的 TCP 目标。** [`update_canfd()`](src/rm_teleop_bridge.cpp#L896) 取 `q_ref[6]`（上一拍 Ruckig 参考）和 `q_goal[6]`（主臂目标或 ABG 候选）。检测反力方向使用实测关节位置，计算局部目标位移则以 `q_ref` 为起点，两个位置数组来自不同来源。

1. 合力首次达到预警值前，直接将 `q_goal` 交给 Ruckig。进入预警区后，沿关节目标方向按比例缩短，限制局部候选的最大单轴差为 `0.015 rad`。合力短暂低于预警值时仍沿用最近的限力方向和预警处的限幅，直到满足释放条件。
2. [`contact_tcp_pose()`](src/contact_force_limit.cpp#L26) 先求 `Link6` 位姿，再应用 `canfd_contact_tcp_offset_m`。由局部目标和参考 TCP 的位置求出位移 `d[3]`，把反力归一化为卸载方向 `u[3]`。
3. [`limit_contact_displacement()`](src/contact_force_limit.cpp#L13) 算标量 `a = d·u`。`a < 0` 表示加压，`a > 0` 表示卸载。加压分量先按 `2 mm/s × 周期` 限幅，再乘随合力增大而减小到零的系数 `clamp((limit_n − force_n)/(limit_n − warning_n), 0, 1)`。最后以 `d + (a_new − a)·u` 替换原位移，保留垂直于 `u` 的分量。
4. 保留局部目标姿态。以当前关节候选为初值，阻尼最小二乘用 TCP 的 `6×6` 雅可比迭代消除位置和旋转误差，返回修正后的关节目标，或返回 `nullopt` 交给桥处理。位移公式中的步长是候选值，实际指令还经过 Ruckig。 [局部逆解](src/contact_force_limit.cpp#L43)

以下是限力函数的离线算例。假定 `u = +Y`，局部目标位移是 `[+0.4, −0.3, 0] mm`，预警值 `10 N`、调节上限 `14 N`，控制周期 `5 ms`。这些力值用于演示算法。

| 合力 | 修改后的 Y 位移 | X 位移 |
| ---: | ---: | ---: |
| `12 N` | `−0.005 mm`，保留少量加压 | `+0.4 mm` |
| `14 N` | 桥切换到固定卸载目标，沿 `+Y` 退让 `1 mm` | 目标保持触发时的 X |

**4. 触发退让后连续执行同一个目标。** `prepare_contact_retreat()` 沿锁定反力方向求出相距 `1 mm` 的关节目标，保留触发时的 TCP 姿态。Ruckig 保留上一拍的速度和加速度。桥检查换向前的时间和压入位移，换向后检查参考是否重新压入。到达目标后等待释放确认及主臂撤出压入侧。复查通过后才发布下一拍 CANFD 参考。 [桥接器](src/rm_teleop_bridge.cpp) · [Ruckig 单步](../../rm_ruckig_otg/src/online_trajectory.cpp#L138)

**当前 YAML 行为。** `canfd_contact_force_limit_enabled=true`，在 `canfd_stream` 模式启用，控制点取 `Link6` 原点。使用工具尖端时可配置实测偏移，见 [CANFD 配置说明](README_CANFD_CN.md#14-任意方向接触限力)。上述流程读取测力节点的滤波六维力和标定状态，接触确认与限力均由桥处理。实机峰值和停止响应需按实际工具和接触工况验证。

## 9. `teleop_core` 数学与数据处理

纯算法接口位于 [`teleop_core.hpp`](include/rm_master_slave_teleop/teleop_core.hpp)，实现位于
[`teleop_core.cpp`](src/teleop_core.cpp)。它不创建 ROS 节点，便于单元测试。

### 9.1 数据类型

```cpp
constexpr std::size_t kJointCount = 6;
using JointVector = std::array<double, 6>;
using JointNames  = std::array<std::string, 6>;
```

`Limits` 保存上下限、最大速度和最大加速度；`StreamState` 保存 CANFD 内部参考位置、参考速度
以及是否初始化。

### 9.2 `decode_joint_state()`

它不是简单复制数组，而是：

1. 遍历输入关节名；
2. 查找每个名字在期望六关节中的索引；
3. 按期望顺序写入固定数组；
4. 拒绝重复关节、缺失关节和非有限位置；
5. 忽略与本机械臂无关的额外关节。

因此上游消息关节顺序变化不会改变控制映射。

### 9.3 `finite_and_within_limits()`

每个关节必须满足：

```text
lower[i] + margin <= q[i] <= upper[i] - margin
```

主臂目标使用 `margin=0.03 rad`，真实测量位置的基本检查使用默认 `margin=0`。

RViz 圆环自身按 URDF 原始上下限截断，没有 0.03 rad margin；因此拖到非常靠近硬限位时，
主臂节点可能接受，但桥接器会拒绝。若当时真机已解锁，自碰撞目标会触发跳闸，而普通越界目标
在 `on_target()` 中被拒绝但不会更新目标。

### 9.4 FollowJointTrajectory 的三次平滑轨迹

[`make_smooth_trajectory()`](src/teleop_core.cpp#L97) 使用三次 smoothstep：

```text
s(u)   = 3u² - 2u³
s'(u)  = (6u - 6u²) / T
s''(u) = (6 - 12u) / T²
u      = t / T
q(t)   = q_start + s(u) × (q_goal - q_start)
```

该曲线起点和终点速度为 0。总时长 `T` 至少满足每个关节：

```text
T >= 1.5 × abs(delta_q) / max_velocity
T >= sqrt(6 × abs(delta_q) / max_acceleration)
T >= minimum_trajectory_duration
```

当前采样周期 `0.02 s`，最短轨迹时长 `0.50 s`。

### 9.5 CANFD 的 Ruckig 在线轨迹

独立包 `rm_ruckig_otg` 接收六轴位置目标。每次目标改变时，以上一输出的位置、速度和
加速度为起始状态，以新目标位置及零终点速度、加速度为终止状态。Ruckig 按速度、加速度
和 jerk 上限求解候选轨迹。通过软件限位和离散自碰撞预检后，控制循环对该轨迹逐周期采样。
重复收到相同目标会刷新心跳，采样仍沿当前轨迹推进。

[`stream_step()`](src/teleop_core.cpp#L135) 保留为旧版算法工具和回归测试对象，
当前 CANFD 发布路径使用 `rm_ruckig_otg::OnlineTrajectory`。

## 10. 碰撞检查到底检查了什么

主臂节点和桥接器都用同一套 URDF/SRDF 创建 MoveIt `PlanningScene`，调用：

```cpp
planning_scene->checkSelfCollision(...)
```

它检查机械臂各连杆之间的**自碰撞**，并遵守 SRDF 的允许碰撞矩阵。

它没有加载：

- 桌面；
- 墙体；
- 人员；
- 飞行平台或其他机器人；
- 电缆、夹具和未写入 URDF 的末端工具；
- 实时感知障碍物。

Action 模式检查轨迹的每个离散采样点；CANFD 模式预检候选轨迹，并检查每个实际输出参考点。当前没有连续碰撞
检测，因此不能把“采样点无自碰撞”等同于“真实环境绝对安全”。

## 11. 当前配置代入后的具体行为

[`config/rm65_teleop.yaml`](config/rm65_teleop.yaml) 的默认行为为：

| 项目 | 当前值 | 代码效果 |
| --- | ---: | --- |
| 控制频率 | 200 Hz | 主桥接 timer 名义周期 5 ms |
| 真实反馈超时 | 0.10 s | 约丢失 20 帧 200 Hz 反馈后跳闸 |
| 主臂目标超时 | 0.20 s | 主臂心跳中断后跳闸 |
| 软件限位余量 | 0.03 rad | 目标不能贴近 URDF 上下限 |
| 最大跟踪误差 | 0.20 rad | 真实位置落后 CANFD 内部参考过多时跳闸 |
| Action 到位容差 | 0.03 rad | Action 成功后仍需反馈到位 |
| Action 到位等待 | 3.0 s | 超时跳闸 |
| 轨迹采样周期 | 0.02 s | 50 Hz 轨迹点 |
| 最短轨迹时长 | 0.50 s | 很小动作也至少半秒 |
| 速度滤波系数 | 0.20 | 位置差分速度的一阶低通 |
| `canfd_follow` | true | 写入 `Jointpos.follow=true` |
| 关节使能检查 | true | 必须收到并保持全使能状态 |
| 错误状态检查 | true | 必须收到关节和控制器无错误状态 |
| 原始六维力保护 `enable_force_guard` | false | 默认关闭 `on_force()` 的原始合力与合力矩跳闸 |
| CANFD 任意方向限力 `canfd_contact_force_limit_enabled` | true | 在 `canfd_stream` 模式启用，以 `Link6` 原点做位移投影 |

六轴软件参考上限一致，速度 `0.60 rad/s`，加速度 `2.0 rad/s²`，
CANFD 的 Ruckig jerk 上限 `15.0 rad/s³`。

## 12. 从启动到停止的完整控制流

### 12.1 启动

```text
节点构造
→ 读取参数与模型
→ hardware_enabled=false
→ 主臂 enabled=false
→ 等待真实反馈
→ 虚拟主臂同步真实姿态
```

此阶段没有黄色圆环，也没有主臂目标心跳，更不会发送真机命令。

### 12.2 启用主臂

```text
set_master_enabled(true)
→ 检查真实反馈新鲜
→ 检查 bridge 订阅者存在
→ 再次同步真机姿态
→ 创建六个黄色圆环
→ 50 Hz 发布主臂目标
```

只启用主臂仍不会绕过硬件锁。

### 12.3 解锁真机

```text
set_hardware_enabled(true)
→ 检查 output_mode
→ 检查启动许可
→ safety_ready()
→ 检查后端存在
→ 内部流状态重置为真实位置
→ hardware_enabled=true
```

### 12.4 运行

- Action：生成完整轨迹 → 全轨迹自碰撞检查 → 串行发送 → 等待反馈到位；
- CANFD：跟踪检查 → 选择主臂或 ABG 目标 → 可选接触限力 → Ruckig 单步 → 复核并发布一个位置点。

### 12.5 停止

推荐顺序：

```text
set_hardware_enabled(false)
→ 必要时 move_stop
→ set_master_enabled(false)
→ 清除圆环和目标心跳
```

紧急情况直接使用物理急停，不等待 ROS 服务。

## 13. 单元测试覆盖范围

[`test/test_teleop_core.cpp`](test/test_teleop_core.cpp) 包含 5 项测试：

1. 按关节名重排乱序 `JointState`；
2. 拒绝缺失或重复关节；
3. 平滑轨迹首尾正确、时间递增、速度和加速度不超限；
4. 旧版单步限速器的第一步满足速度和加速度限制；
5. 拒绝越界轨迹目标。

[`test/test_contact_force_limit.cpp`](test/test_contact_force_limit.cpp) 检查轴向、侧向、斜向的位移投影和操作者主动退让。隔离 ROS 测试另验证了侧向退让、超限停止与测力超时停止。

`rm_ruckig_otg` 还单独测试了运动中变向、速度/加速度/jerk 上限、到位和预检拒绝。
这些是纯算法测试，不覆盖：

- RViz 鼠标交互回调；
- ROS QoS 和断线行为；
- Action server 的真实执行语义；
- 真实控制器对 `Jointpos.follow` 的行为；
- 真机运动方向、机械精度和急停响应；
- 环境碰撞与六维力阈值标定。

## 14. 代码审阅时应记住的限制

1. 主从接口始终传六关节位置。任意方向限力在桥内部对局部 TCP 目标做笛卡尔映射。
2. 主臂 `velocity` 字段不参与桥接控制，真实反馈估计速度目前也未用于安全判据。
3. `master_velocity_limit` 只限制上报的速度字段，不限制鼠标导致的位置变化。
4. Action 和 CANFD 分别由三次轨迹生成器和 Ruckig 约束运动。
5. CANFD 桥在使能和运行时检查端点数量，端点身份仍通过 ROS 图确认。
6. 关节使能、错误反馈与原始六维力超限回调按到达的消息更新。任意方向限力检查滤波力及诊断消息的时效。
7. 原始力超限保护与任意方向限力分别配置，默认均关闭。
8. 碰撞检查只包含 URDF/SRDF 自碰撞，不包含环境。
9. `move_stop_cmd` 是软件停止请求，物理急停才是最终保护。
10. `rclcpp::spin(node)` 使用单线程 executor，当前回调串行执行；若以后改为多线程 executor，
    `collision_state_` 和多个状态变量需要增加同步保护。

## 15. 建议的下一步测试与改进

按优先级建议：

1. 保持硬件锁关闭，增加 ROS 集成测试，验证超时、错误和服务状态转移；
2. 为使能、错误和原始六维力超限回调增加独立时间戳与超时检查；
3. 增加 CANFD 端点数变化和反馈超时的持续集成测试；
4. 将主臂鼠标输入也做位置变化率限制，避免目标瞬时跳远；
5. 增加桌面、基座、工具和周边设备的 PlanningScene 环境模型；
6. 对六维力传感器做零偏和噪声测试后，再决定是否默认开启力保护；
7. 增加录包回放测试，验证 200 Hz 反馈下的跟踪误差和跳闸行为；
8. 最后才进行单关节、小幅度、物理急停就绪的真机运动验收。

## 16. 一句话总结

这套代码把“RViz 六关节目标”与“真实 RM65 输出”隔在一个默认锁止的安全桥接器两侧：

```text
主臂负责生成目标，teleop_core 负责轨迹/限速，bridge 负责状态机和安全门，
rm_control 或 rm_driver 负责最终下发。
```

理解代码时最重要的不是某一个 topic，而是同时看清三类状态：

```text
主臂是否 enabled
启动许可 allow_hardware_output 是否为 true
运行时 hardware_enabled 是否为 true
```

只有三者和全部安全条件同时满足，真机路径才会产生运动输出。
