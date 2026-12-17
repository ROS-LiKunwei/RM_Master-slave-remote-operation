# RM65 CANFD 遥操作中的 Ruckig OTG

`rm_ruckig_otg` 是一个 ROS 2 Humble / C++17 功能包，提供六轴关节空间在线轨迹生成库。选择 `output_mode:=canfd_stream` 时，`rm_teleop_bridge` 在进程内调用这个库。桥接器继续管理 ROS 话题、MoveIt 自碰撞检查、硬件互锁和停止请求。

阅读顺序建议从 `update_canfd()` 进入 `step()`，再追到 `accept_goal()`。先看调用链，就能分清哪些状态来自真实机械臂，哪些由 Ruckig 生成。

| 代码入口 | 看什么 |
| --- | --- |
| [publish_target_heartbeat()](../ros2_rm_robot/rm_master_slave_teleop/src/rm_rviz_joint_master.cpp#L526) | RViz 主臂如何发布目标心跳 |
| [on_feedback()](../ros2_rm_robot/rm_master_slave_teleop/src/rm_teleop_bridge.cpp#L311) 和 [on_target()](../ros2_rm_robot/rm_master_slave_teleop/src/rm_teleop_bridge.cpp#L335) | 从臂反馈与主臂目标怎样进入桥接器 |
| [set_hardware_enabled()](../ros2_rm_robot/rm_master_slave_teleop/src/rm_teleop_bridge.cpp#L473) | 解锁检查与初始状态 |
| [update_canfd()](../ros2_rm_robot/rm_master_slave_teleop/src/rm_teleop_bridge.cpp#L680) | 每周期何时求解、检查、发点或跳闸 |
| [OnlineTrajectory 接口](include/rm_ruckig_otg/online_trajectory.hpp) | 六轴输入、参考状态和碰撞回调接口 |
| [step()](src/online_trajectory.cpp#L138) 和 [accept_goal()](src/online_trajectory.cpp#L71) | 目标切换、轨迹预检、逐周期取样 |

## 1. 从拖动圆环到控制器收到位置点

```mermaid
flowchart TD
    RV["RViz 主臂拖动圆环"] --> GT["目标心跳 JointState<br/>/rm_teleop/master/target"]
    GT --> TG["on_target：接受最新六轴位置"]
    FB["从臂实测 JointState<br/>/joint_states"] --> UP["桥接器 CANFD 定时器<br/>名义周期 5 ms"]
    TG --> UP
    EN["运行时硬件使能"] --> UP
    UP --> OTG["OTG：目标变化时重规划<br/>每周期在已验轨迹上取一个点"]
    UP -- "状态或跟踪误差异常" --> STOP["撤销使能并发停止请求"]
    OTG -- "求解或安全检查失败" --> STOP
    OTG -- "通过检查" --> OUT["Jointpos 位置参考<br/>/rm_driver/movej_canfd_cmd"]
    OUT --> DR["rm_driver：弧度转度<br/>调用厂商 rm_movej_canfd()"]
```

三组数组每组都是 `double[6]` 的逻辑形状，代码用 `std::array<double, 6>` 保存。索引顺序为配置中的 `joint1 … joint6`，CANFD 初始化时还会检查该顺序与 MoveIt `rm_group` 一致。

| 数据 | 来自哪里 | 用在哪里 |
| --- | --- | --- |
| 实测位置 `measured_position_[6]` | 驱动 `/joint_states`，按关节名重排 | 解锁时初始化参考，运行时检查反馈超时、限位和跟踪误差 |
| 目标位置 `target_position_[6]` | RViz 主臂 `/rm_teleop/master/target` | Ruckig 的终点位置 |
| 参考状态 `state_ = {q[6], v[6], a[6]}` | 上一个通过 OTG 检查的采样点 | 下一次重规划的初始条件。位置也用于跟踪误差检查和 CANFD 输出 |

主臂消息包含位置和估算速度。桥接器只读取目标位置，令目标速度、加速度为零。反馈回调另外估算并保存从臂速度，本实现也没有把该估算速度送进 Ruckig。每次成功接收相同目标仍刷新心跳。回调的超时计时使用本机节点接收并接受消息的时间，未读取 `header.stamp` 作为判据。

桥接器发出的 `Jointpos` 包含六个位置、`follow`、`expand` 和 `dof`。速度和加速度保留在桥接进程内，`/rm_teleop/debug_joint_command` 另行提供参考位置与速度。驱动侧把六轴位置从弧度转换成度，再调用厂商 CANFD 接口。 [驱动回调](../ros2_rm_robot/rm_driver/src/rm_driver.cpp#L508)

## 2. Ruckig 在求什么

OTG 是 Online Trajectory Generation，即在线轨迹生成。每轴的运动学状态是 `(q, v, a)`，jerk 是加速度对时间的导数。Ruckig 根据起点状态、终点状态以及每轴的速度、加速度、jerk 上限，求运动学时间最优的状态到状态轨迹。这里的最优针对所给运动学约束，解算器不接收障碍物、力矩或电机模型。 [Ruckig 原始论文](https://www.roboticsproceedings.org/rss17/p015.pdf)

在一个 jerk 恒定的小段内，从段首状态积分可得：

```math
\begin{aligned}
a(t)&=a_0+jt \\
v(t)&=v_0+a_0t+\tfrac12 jt^2 \\
q(t)&=q_0+v_0t+\tfrac12 a_0t^2+\tfrac16 jt^3
\end{aligned}
```

把这些段按时间接起来，就能在速度和加速度上限内平滑起步、制动并到达终点。jerk 可以在段之间切换，位置、速度和加速度由段间状态衔接。相比旧版 `stream_step()` 每周期直接对速度变化量限幅，Ruckig 还约束加速度变化，并提前计算制动所需的运动过程。

求解器内部可按三步理解：

1. 每轴考虑是否需要制动前段，再求可行的极值轮廓和独立最短时间。底层会按哪些速度或加速度边界被触及，计算对应分段持续时间。
2. 多轴协调时，结合各轴的最短时间和不可行的时长区间选择公共时长。需要同步的轴再求给定时长的轮廓。 [论文的算法章节](https://www.roboticsproceedings.org/rss17/p015.pdf)
3. 本机安装的是 Ruckig `0.9.2`。当前使用 `Synchronization::Time`，每次重规划给各运动轴分配相同的终止时刻，使它们同时达到目标位置和零终点速度、加速度。已经处于目标且静止的轴可以原地保持。同步的是参考轨迹，实测关节何时到位还取决于驱动跟踪和负载。

上述底层求解由系统的 `libruckig.so` 完成。本机可从 `/opt/ros/humble/include/ruckig/ruckig.hpp` 的 `calculate()` 追到 `calculator_target.hpp`，再看 `position.hpp` 里的 `PositionStep1` 和 `PositionStep2` 入口。项目层 `accept_goal()` 负责组装输入与验收求解结果。 [Ruckig 的计算与采样接口](https://docs.ruckig.com/example_02.html)

举关节 1 的一个计算例子。假设从静止开始，首段 jerk 取正上限 `15.0 rad/s³` 并覆盖首个 `0.02 s`，则第一点相对起始姿态的变化约为 `2.0×10⁻⁵ rad`，此时参考速度约为 `0.003 rad/s`，加速度为 `0.30 rad/s²`。这是恒定 jerk 段的示例，具体轨迹的段长和首点由求解器决定。

## 3. 实现走读

### 3.1 启动、主臂使能与硬件解锁

1. Launch 将 YAML、URDF 和 SRDF 交给节点。CANFD 分支创建 MoveIt 碰撞模型和 `OnlineTrajectory`，将软件余量从两端关节限位向内扣除。节点启动时 `hardware_enabled_=false`。
2. `/rm_teleop/set_master_enabled` 负责启用虚拟主臂。主臂从真实反馈同步姿态，随后周期性发目标。启动参数 `allow_hardware_output=true` 提供硬件解锁许可。
3. `/rm_teleop/set_hardware_enabled` 收到使能请求后，检查模式、启动许可、反馈和目标接收超时、配置要求的控制器状态以及 CANFD 端点。实测位置须在 CANFD 软件限位内。首次解锁时 `reset(measured_position_)` 以该位置和零参考速度、加速度初始化，前提是从臂静止。已使能时重复使能不会重置正在输出的参考状态。

### 3.2 每个定时周期

1. `update()` 先检查运行时使能和 `safety_ready()`。进入 `update_canfd()` 后检查一个发布者和一个匹配订阅者，并计算 `max_i |q_measured[i] - q_ref_previous[i]|`。默认超过 `0.20 rad` 触发跳闸。这里比较上一参考与当前反馈，距离最终主臂目标多远不直接决定跳闸。
2. `step()` 比较最新目标与当前轨迹的缓存目标。第一次调用或任一轴变化超过 `1e-8 rad` 时，进入 `accept_goal()`。收到与缓存目标相同的心跳时，继续采样现有轨迹。
3. `accept_goal()` 把最近一次参考的 `q/v/a` 填入当前状态，用新目标位置和零终点 `v/a` 填入目标状态，然后调用 `solver_.calculate(input, candidate)`。新候选先检查整条轨迹的关节位置极值，再检查离散采样点的 MoveIt 自碰撞。只在这些检查通过后，才缓存候选轨迹并把局部采样时间归零。
4. 每次按 `t_next = min(t + cycle_s, T)` 取样，用 `trajectory_.at_time()` 从同一条已验轨迹得到下一组 `q/v/a`。库复查参考速度、加速度、位置及碰撞回调。jerk 约束来自求解器输入。检查通过后更新参考状态。目标一直相同时，轨迹到终点后持续输出静止的终点参考。
5. 候选预检可能占用控制周期，桥接器在发点前再检查反馈和目标是否超时，以及 CANFD 端点是否还符合要求。通过后先发布调试参考，再发 CANFD 位置点。

原工程使用 `calculate()` 预览、`update()` 取下一个状态。RM65 版直接对已验候选调用 `at_time()`，以最后一次接受的参考 `q/v/a` 衔接新轨迹。退出动作由 RM65 桥接器的跳闸和驱动停止请求负责。

### 3.3 运动中反向会发生什么

例如关节 1 正向跟踪 `+0.08 rad`，此时主臂改到 `-0.06 rad`。新的求解起点仍带有上一参考的正向速度，其加速度也沿用上一参考。求解器可能先让关节沿原方向再走少许，同时逐步制动，再反向追踪新目标。只检查新目标端点无法发现制动阶段的越界，因此预检必须检查整条轨迹的位置极值和离散姿态。

### 3.4 预检采样与跳闸

设候选时长为 `T`，所有关节中的最大速度上限为 `v_max`，期望相邻采样最大关节位移为 `delta_q`。实现取 `N = max(1, ceil(T × v_max / delta_q))` 个间隔，检查从 `0` 到 `T` 共 `N+1` 个点。用速度上界换算采样间隔，在参考速度受限的前提下，使相邻采样间的轴向位移不超过设定值。超过 1024 个间隔时拒绝候选，控制循环不会为任意长的候选执行无限量碰撞查询。

| 事件 | 当前处理 |
| --- | --- |
| 主臂消息格式错误、关节缺失/重复、非有限位置或越软限 | 拒收该帧，保留上次合法目标。连续没有合法更新时触发目标超时 |
| 收到自碰撞目标 | 拒收。硬件已使能时触发跳闸 |
| 求解失败、极值越软限、采样预算超出或碰撞检查失败 | `step()` 返回失败和原因，桥接器跳闸 |
| 反馈或目标超时、跟踪误差超限、CANFD 端点数异常 | 撤销运行时使能，停止发布 CANFD 点并发送一次驱动停止请求 |

跳闸时 `cancel_and_stop()` 调用 `clear()` 使缓存轨迹失效。再次使能时从最新实测位置重新初始化。MoveIt 在这里做 URDF/SRDF 自碰撞检查，覆盖范围是被检测的采样姿态。环境障碍物和连续碰撞都不在该检查范围内。控制定时器以墙钟触发，轨迹取样按配置周期推进，实际发送间隔还取决于回调执行和系统调度。

## 4. 当前配置与观测

### 4.1 可选的主臂 ABG 预测

CANFD 支持用 `canfd_abg_enabled:=true` 显式启用预测，默认关闭，便于首次调试对照。滤波器只接收已通过桥接器检查的主臂位置，使用相邻合法消息的本机接收间隔。先按常加速度模型预测当前状态，再用位置残差 `e = q_raw - q_pred` 分别以 `αe`、`βe/Δt`、`2γe/Δt²` 校正位置、速度和加速度。它不使用主臂消息中的速度字段，也不改变从臂反馈状态。

前视位置以原始位置为基准，使用 `v_est × h + 0.5 × a_est × h²` 沿最近观测方向前移，默认前视 `0.04 s`、每轴最多 `0.015 rad`。静止目标、反向首帧、反馈无效或预测时间超过 `0.06 s` 时使用原始目标。预测候选接受与普通候选相同的软限位及自碰撞预检，预测被拒绝时重新尝试原始目标；原始候选也被拒绝才走跳闸。两种候选都保持六轴时间同步及零终点速度、加速度。

### 4.2 参数和观测

默认值来自 [rm65_teleop.yaml](../ros2_rm_robot/rm_master_slave_teleop/config/rm65_teleop.yaml)。在 CANFD 分支，周期由 `control_rate` 决定。`trajectory_sample_period` 属于已有的完整轨迹生成器。

| 参数 | 默认值与含义 |
| --- | --- |
| `control_rate` | `200 Hz`，名义周期 `0.005 s` |
| `max_velocity` | 六轴均为 `0.60 rad/s` |
| `max_acceleration` | 六轴均为 `2.0 rad/s²` |
| `canfd_max_jerk` | 六轴均为 `15.0 rad/s³` |
| `joint_limit_margin` | `0.03 rad`，关节位置限位的内缩余量 |
| `canfd_collision_joint_step_rad` | `0.03 rad`，用于估算预检采样间隔 |
| `canfd_abg_enabled` | `false`，使用 launch 参数显式启用 |
| `canfd_abg_horizon_s` / `canfd_abg_max_age_s` | `0.04 s` 前视 / `0.06 s` 预测有效期 |
| `canfd_abg_max_offset_rad` | `0.015 rad`，每轴最大预测偏移 |
| `feedback_timeout` / `target_timeout` | `0.10 s` / `0.20 s` |
| `max_tracking_error` | `0.20 rad`，任一轴上一参考与实测位置的最大允许偏差 |

在已启动的 CANFD 会话中，可用以下只读命令分别看端点、输出参考频率和状态。观察频率用调试话题，因为直接订阅 CANFD 指令话题会增加匹配订阅者。

```bash
ros2 topic info /rm_driver/movej_canfd_cmd --verbose
ros2 topic hz /rm_teleop/debug_joint_command
ros2 topic echo /rm_teleop/status --qos-durability transient_local
```

## 5. 离线复现与验证边界

安装 ROS Humble 的 `ruckig` 依赖（Ubuntu 包名 `ros-humble-ruckig`）后，在工作空间根目录构建和测试：

```bash
source /opt/ros/humble/setup.bash
cd /home/likunwei/rm_ws
colcon build --packages-select rm_ruckig_otg rm_master_slave_teleop
colcon test --packages-select rm_ruckig_otg rm_master_slave_teleop
colcon test-result --verbose
```

[OTG 单元测试](test/test_online_trajectory.cpp) 可作为代码入口。它们覆盖不同位移的六轴同时到位、运动中换向、参考速度与加速度上限、相邻采样的加速度差、终点收敛、预检拒绝、停止后的重新初始化和采样预算。相邻采样的加速度差能检查参考状态序列的 jerk 约束，测试没有直接测量实机执行间隔或驱动内部加速度。

此前用隔离 ROS 域和模拟驱动走通了 CANFD 指令、目标超时停止、重新使能及第二发布者跳闸。真实机械臂的跟随误差、实际发送抖动、制动响应和环境安全仍需现场验证。现场步骤见 [CANFD 操作文档](../ros2_rm_robot/rm_master_slave_teleop/README_CANFD_CN.md)。
