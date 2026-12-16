# RM65-6F 主从遥操作完整代码走读

本文按“**代码位置 → 输入输出 → 控制流 → 当前配置行为**”走读
`rm_master_slave_teleop`。阅读目标是回答以下问题：

1. RViz 中的黄色圆环怎样变成六关节目标？
2. 为什么节点启动后默认不会驱动真机？
3. `dry_run`、`FollowJointTrajectory`、CANFD 三种模式分别走哪条代码路径？
4. 速度、加速度、关节限位、自碰撞和错误状态在哪里检查？
5. 哪些安全能力已经实现，哪些仍依赖现场和人工检查？

本文只解释当前代码，不把尚未实现的能力算作已有保护。实际启动和真机操作请同时阅读
[CANFD 透传操作文档](README_CANFD_CN.md)。

## 1. 先建立整体心智模型

这个包不是笛卡尔主从，也不求逆解。主臂和从臂使用同一套 RM65 六关节模型，核心关系是：

```text
主臂目标 q_master[6]  →  安全桥接器  →  从臂目标 q_slave[6]
```

完整运行链路为：

```mermaid
flowchart LR
    A["真实 RM65 UDP 反馈"] -->|"/joint_states 约 200 Hz"| B["RVizJointMaster"]
    A -->|"关节位置"| C["TeleopBridge"]
    D["关节使能/错误/六维力"] --> C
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
| 6 | [`src/teleop_core.cpp`](src/teleop_core.cpp) | 消息解码、轨迹生成和 CANFD 单步限速 |
| 7 | [`test/test_teleop_core.cpp`](test/test_teleop_core.cpp) | 纯算法单元测试 |
| 8 | [`rviz/rm65_master_slave.rviz`](rviz/rm65_master_slave.rviz) | 真实模型、主臂模型和交互标记显示配置 |

`CMakeLists.txt` 生成两个可执行程序和一个算法库：

```text
teleop_core              纯算法静态/共享库接口
rm_rviz_joint_master     RViz 虚拟主臂节点
rm_teleop_bridge         安全桥接和真机输出节点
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

[`update_canfd()`](src/rm_teleop_bridge.cpp#L618) 填入：

```text
joint  = next[6]       # 本周期限速后的六关节位置
follow = canfd_follow  # 当前默认 false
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
| `/rm_driver/udp_six_force` | 可选六维力保护 |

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
速度和加速度约束位于 `teleop_core::stream_step()` 或轨迹生成器中。

### 5.6 50 Hz 目标心跳

[`publish_target_heartbeat()`](src/rm_rviz_joint_master.cpp#L526) 仅在 `enabled=true` 时运行：

- 若真实反馈超过 `0.20 s` 未更新，立即禁用主臂并清除圆环；
- 否则以 50 Hz 发布六关节目标。

即使用户没有继续拖动，心跳仍持续刷新时间戳。这使桥接器的 `target_timeout=0.20 s`
能够检测主臂节点掉线或被禁用。

## 6. 桥接器构造与接口

代码位于 [`src/rm_teleop_bridge.cpp`](src/rm_teleop_bridge.cpp)。

### 6.1 构造阶段

[`TeleopBridge()`](src/rm_teleop_bridge.cpp#L55) 依次完成：

1. 读取并验证 6 个关节名和四组限位数组；
2. 检查 `output_mode` 只能是三种合法值；
3. 读取频率、超时、误差阈值和力保护参数；
4. 解析 URDF/SRDF，创建 MoveIt 自碰撞场景；
5. 创建调试、状态、CANFD、停止 publisher 和 Action client；
6. 订阅真实反馈、主臂目标、使能、错误和六维力；
7. 创建 `/rm_teleop/set_hardware_enabled` 服务；
8. 创建 50 Hz 主循环 timer；
9. 发布 `hardware_enabled=false` 和 locked 状态。

CANFD publisher 和 Action client 在构造时都会创建，但“接口存在”不等于“正在发送”。
真正输出由 `output_mode` 和 `hardware_enabled` 控制。

### 6.2 反馈回调

[`on_feedback()`](src/rm_teleop_bridge.cpp#L278) 调用共享函数 `decode_joint_state()`，按名称得到：

```text
measured_position[6]
```

因为真实 `/joint_states.velocity` 当前可能为空，代码用相邻位置差估计速度：

```text
raw_velocity = (q_now - q_last) / dt
filtered = alpha × raw + (1 - alpha) × previous_filtered
alpha = 0.20
```

当前 `measured_velocity_` 只被更新和保存，**没有参与跟踪误差、使能条件或输出计算**。
CANFD 跟踪检查比较的是“测量位置”和“内部流状态位置”。

第一次反馈还会把 `stream_state.position` 初始化为真实位置，避免默认从全零状态起步。

### 6.3 主臂目标回调

[`on_target()`](src/rm_teleop_bridge.cpp#L308) 依次检查：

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

当前代码只记录“是否收到过”使能和错误反馈，以及最新布尔结果；它没有为这三类消息单独维护
超时时间。也就是说，`/joint_states` 和主臂目标有明确新鲜度检查，但使能/错误状态没有独立的
stale timeout。六维力保护默认关闭，开启后也没有单独的力消息新鲜度检查。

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

[`safety_ready()`](src/rm_teleop_bridge.cpp#L405) 按顺序检查：

1. 最近一次接受的关节反馈未超过 `feedback_timeout`（默认 `0.10 s`）；
2. 最近一次接受的主臂目标未超过 `target_timeout`（默认 `0.20 s`）；
3. 当 `require_enable_feedback=true` 时，已收到关节使能反馈且六个关节均已使能；
4. 当 `require_error_feedback=true` 时，已收到两类错误反馈且最近一次均无故障；
5. 真实测量位置仍在配置关节限位内。

### 7.3 解锁服务

[`set_hardware_enabled(true)`](src/rm_teleop_bridge.cpp#L438) 在上述检查之外还验证：

- `dry_run` 永远拒绝解锁；
- `allow_hardware_output=false` 时拒绝；
- Action 模式要求 Action server 已存在；
- CANFD 模式要求 `movej_canfd_cmd` 至少有一个订阅者。

通过后，无论之前内部流状态在哪里，都会执行：

```text
stream_state.position = measured_position
stream_state.velocity = 0
hardware_enabled = true
```

这使 CANFD 输出从解锁瞬间的真实反馈位置开始爬升，而不是从旧参考或零位开始。

需要注意：代码只检查 CANFD “存在订阅者”，**不会自动检查该话题是否还有其他发布者**。
因此独占发布者仍必须人工确认：

```bash
ros2 topic info /rm_driver/movej_canfd_cmd --verbose
```

CANFD 模式必须恰好只有 `/rm_teleop_bridge` 一个发布者和 `/rm_driver` 一个订阅者。

### 7.4 主循环

[`update()`](src/rm_teleop_bridge.cpp#L498) 每 20 ms 执行一次：

```text
dry_run?
  ├─ 是：update_dry_run()，永远不看 hardware_enabled
  └─ 否：hardware_enabled?
          ├─ 否：直接 return
          └─ 是：safety_ready() → 选择 Action 或 CANFD
```

### 7.5 跳闸和停止

[`trip()`](src/rm_teleop_bridge.cpp#L657) 在活动状态下：

1. `hardware_enabled=false`；
2. 若存在 Action goal，则异步取消；
3. 清除 Action 活动/等待状态；
4. 向 `/rm_driver/move_stop_cmd` 发布一次空消息；
5. 发布 `SAFETY TRIP: 原因`。

主动调用 `set_hardware_enabled(false)` 也走同一停止逻辑；只有此前确实处于活动状态时才请求
硬件停止。软件停止不是物理急停的替代品。

## 8. 三种输出模式

### 8.1 `dry_run`

入口是 [`update_dry_run()`](src/rm_teleop_bridge.cpp#L532)。条件为：

- 真实反馈新鲜；
- 至少收到一个主臂目标；
- 目标序号相对上次调试输出有变化。

代码从当前真实位置到最新目标生成完整平滑轨迹，逐点做自碰撞检查，然后只发布：

```text
/rm_teleop/debug_trajectory
```

它不调用 Action，也不发布 CANFD。即使调用硬件使能服务，`dry_run` 也会明确拒绝。

### 8.2 `trajectory_action`

入口是 [`update_action()`](src/rm_teleop_bridge.cpp#L558)。它采用串行目标策略：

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

入口是 [`update_canfd()`](src/rm_teleop_bridge.cpp#L618)，每 20 ms 执行：

1. 比较真实位置和内部 `stream_state.position`；
2. 最大关节误差超过 `0.20 rad` 时跳闸；
3. 调用 `stream_step()` 生成下一周期位置；
4. 再检查软件限位和该单点自碰撞；
5. 发布调试关节指令；
6. 发布 `rm_ros_interfaces/msg/Jointpos`。

这里的跟踪误差不是：

```text
abs(measured_position - RViz 最终目标)
```

而是：

```text
abs(measured_position - 当前周期内部限速参考)
```

所以允许 RViz 最终目标离当前姿态较远，但从臂必须跟得上逐周期缓慢推进的参考。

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

### 9.5 CANFD 的单周期限速器

[`stream_step()`](src/teleop_core.cpp#L135) 对每个关节计算：

```text
error = target - state.position

desired_velocity = clamp(error / dt,
                         -max_velocity,
                         +max_velocity)

velocity_delta = clamp(desired_velocity - state.velocity,
                       -max_acceleration × dt,
                       +max_acceleration × dt)

state.velocity += velocity_delta
next_position = state.position + state.velocity × dt
```

如果一步会越过目标，则直接落在目标并把该关节内部速度清零。最后位置还会按上下限截断。

以关节 1 默认参数和 `dt=0.02 s` 为例，从静止开始的第一周期：

```text
velocity_delta = 0.40 × 0.02 = 0.008 rad/s
position_step  = 0.008 × 0.02 = 0.00016 rad
```

这正是单元测试验证的数值。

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

Action 模式检查轨迹的每个离散采样点；CANFD 模式检查每个 20 ms 限速参考点。当前没有连续碰撞
检测，因此不能把“采样点无自碰撞”等同于“真实环境绝对安全”。

## 11. 当前配置代入后的具体行为

[`config/rm65_teleop.yaml`](config/rm65_teleop.yaml) 的默认行为为：

| 项目 | 当前值 | 代码效果 |
| --- | ---: | --- |
| 控制频率 | 50 Hz | 主桥接 timer 周期 20 ms |
| 真实反馈超时 | 0.10 s | 约丢失 20 帧 200 Hz 反馈后跳闸 |
| 主臂目标超时 | 0.20 s | 主臂心跳中断后跳闸 |
| 软件限位余量 | 0.03 rad | 目标不能贴近 URDF 上下限 |
| 最大跟踪误差 | 0.20 rad | 真实位置落后 CANFD 内部参考过多时跳闸 |
| Action 到位容差 | 0.03 rad | Action 成功后仍需反馈到位 |
| Action 到位等待 | 3.0 s | 超时跳闸 |
| 轨迹采样周期 | 0.02 s | 50 Hz 轨迹点 |
| 最短轨迹时长 | 0.50 s | 很小动作也至少半秒 |
| 速度滤波系数 | 0.20 | 位置差分速度的一阶低通 |
| `canfd_follow` | false | 写入 `Jointpos.follow=false` |
| 关节使能检查 | true | 必须收到并保持全使能状态 |
| 错误状态检查 | true | 必须收到关节和控制器无错误状态 |
| 六维力保护 | false | 当前不会因六维力阈值跳闸 |

速度限制：

```text
joint1..3 = 0.20 rad/s
joint4..5 = 0.25 rad/s
joint6    = 0.30 rad/s
```

加速度限制：

```text
joint1..3 = 0.40 rad/s²
joint4..5 = 0.50 rad/s²
joint6    = 0.60 rad/s²
```

这些是软件遥操作保守值，不是机械臂硬件最大能力。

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
- CANFD：每 20 ms 做跟踪检查 → 单步限速 → 限位/自碰撞 → 发布一个位置点。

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
4. CANFD 第一步满足速度和加速度限制；
5. 拒绝越界轨迹目标。

这些是纯算法测试，不覆盖：

- RViz 鼠标交互回调；
- ROS QoS 和断线行为；
- Action server 的真实执行语义；
- 真实控制器对 `Jointpos.follow` 的行为；
- 真机运动方向、机械精度和急停响应；
- 环境碰撞与六维力阈值标定。

## 14. 代码审阅时应记住的限制

1. 当前是同构六关节位置主从，不是末端位姿主从，也没有比例缩放或坐标映射。
2. 主臂 `velocity` 字段不参与桥接控制，真实反馈估计速度目前也未用于安全判据。
3. `master_velocity_limit` 只限制上报的速度字段，不限制鼠标导致的位置变化。
4. 真正的输出限速在轨迹生成器和 CANFD `stream_step()` 中。
5. CANFD 独占发布者依赖人工检查，代码没有拒绝第二个 publisher。
6. 关节使能、错误和六维力状态没有单独的新鲜度超时。
7. 六维力保护默认关闭，启用前需要确认零偏、噪声、坐标系和合理阈值。
8. 碰撞检查只包含 URDF/SRDF 自碰撞，不包含环境。
9. `move_stop_cmd` 是软件停止请求，物理急停才是最终保护。
10. `rclcpp::spin(node)` 使用单线程 executor，当前回调串行执行；若以后改为多线程 executor，
    `collision_state_` 和多个状态变量需要增加同步保护。

## 15. 建议的下一步测试与改进

按优先级建议：

1. 保持硬件锁关闭，增加 ROS 集成测试，验证超时、错误和服务状态转移；
2. 为使能、错误和六维力消息增加独立时间戳与 stale timeout；
3. 在代码中检测 CANFD publisher 数量，拒绝非独占拓扑；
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
