# RM65-6F CANFD 透传主从遥操作方案

本文说明如何使用 `rm_master_slave_teleop`，把 RViz 中的 RM65-6FB 虚拟机械臂作为主臂，
把通过以太网连接的真实 RM65-6F/6FI 作为从臂，并通过
`/rm_driver/movej_canfd_cmd` 进行关节位置流式控制。

> **安全警告**
>
> `canfd_stream` 是真实机械臂控制模式。解除运行时硬件锁后，拖动 RViz 黄色圆环会让真机运动。
> 首次测试必须清空工作区、降低运动幅度、让操作员握住物理急停，并确保机械臂不会碰到人员、
> 桌面、线缆或其他设备。软件停止不能替代物理急停。

## 1. 方案边界

这里的“透传”不是未经检查地转发原始指令。实际链路为：

```text
真实 RM65 关节反馈 (/joint_states, 约 200 Hz)
                  │
                  ├──────────────┐
                  ▼              ▼
        RViz 虚拟主臂       rm_teleop_bridge
        启用时同步真机       安全状态与跟踪误差检查
                  │              ▲
                  │ 50 Hz        │
                  ▼              │
 /rm_teleop/master/target ───────┘
                  │
                  ▼
      速度/加速度/关节限位/自碰撞限制
                  │ 200 Hz Jointpos
                  ▼
    /rm_driver/movej_canfd_cmd
                  │
                  ▼
              rm_driver
                  │ TCP/IP
                  ▼
             真实 RM65-6F
```

当前实现是**六关节角映射**，不使用主从基座之间的 TF 做控制计算。因此
`master/base_link` 与 `base_link` 之间的静态变换只影响 RViz 中两个模型的相对显示，
不影响 CANFD 关节控制。若以后改为笛卡尔位姿遥操作，则必须标定并使用正确的基座变换。

## 2. 节点与接口

| 组件 | 作用 |
| --- | --- |
| `/rm_driver` | 与真实控制器通信，接收 CANFD 关节位置指令 |
| `/udp_publish_node` | 发布关节、使能、错误、力传感器等 UDP 状态 |
| `/robot_state_publisher` | 使用真实 `/joint_states` 发布真实机械臂 TF |
| `/rm_rviz_joint_master` | 在 RViz 创建六个黄色关节圆环，并发布主臂目标 |
| `/rm_teleop_bridge` | 调用 Ruckig 在线规划，通过安全检查后以配置的 200 Hz 发布 CANFD 参考 |

关键接口：

| 接口 | 类型 | 说明 |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | 真实关节位置反馈 |
| `/rm_teleop/master/target` | `sensor_msgs/msg/JointState` | RViz 主臂目标心跳 |
| `/rm_driver/movej_canfd_cmd` | `rm_ros_interfaces/msg/Jointpos` | 发送给驱动的 CANFD 关节位置流 |
| `/rm_driver/move_stop_cmd` | `std_msgs/msg/Empty` | 软件停止请求 |
| `/rm_teleop/set_master_enabled` | `std_srvs/srv/SetBool` | 启用/关闭黄色圆环和目标心跳 |
| `/rm_teleop/set_hardware_enabled` | `std_srvs/srv/SetBool` | 运行时真机输出锁 |
| `/rm_teleop/hardware_enabled` | `std_msgs/msg/Bool` | 实际运行时硬件锁状态 |
| `/rm_teleop/status` | `std_msgs/msg/String` | 当前状态或安全跳闸原因 |
| **`/rm_teleop/debug_joint_command`** | `sensor_msgs/msg/JointState` | 已通过限速的单周期 CANFD 参考 |

## 3. 当前安全参数

配置文件为 `config/rm65_teleop.yaml`，默认值包括：

- 输出频率：`200 Hz`，名义周期 `5 ms`；
- 反馈超时：`0.10 s`；
- 主臂目标超时：`0.20 s`；
- 最大主从跟踪误差：`0.20 rad`；
- 关节软件限位额外保留：`0.03 rad`；
- 六轴最大速度均为 `0.60 rad/s`，最大加速度均为 `2.0 rad/s²`；
- CANFD 六轴 jerk 上限均为 `15.0 rad/s³`（`canfd_max_jerk`）；
- `canfd_collision_joint_step_rad`：候选轨迹自碰撞采样按任一关节每段最多移动 `0.03 rad` 估算；
- 可选的主臂 ABG 预测默认关闭，使用 `canfd_abg_enabled:=true` 启用；
- `canfd_follow: true`，该值原样写入驱动消息的 `follow` 字段，选择高跟随；
- `enable_force_guard: false`。

以下任一条件出现时，桥接器会撤销运行时硬件使能，并向
`/rm_driver/move_stop_cmd` 发布一次停止请求：

- `/joint_states` 或主臂目标超时；
- 任一关节未使能；
- 关节错误或控制器错误非零；
- CANFD 跟踪误差超过 `0.20 rad`；
- Ruckig 求解失败，候选轨迹超出软件关节限位、预检失败或输出点不安全；
- CANFD 话题不再有唯一发布者和唯一匹配订阅者；
- 目标触发 SRDF 自碰撞；
- 启用力保护后，六维力/力矩超过阈值。

格式错误或越软限的主臂目标消息会被丢弃，不刷新目标超时计时。
新目标从上一个已接受参考的位置、速度和加速度重新规划。参考轨迹先检查关节位置极值和
离散自碰撞，再按控制周期发一个位置点。对控制器的 CANFD 消息仍为位置指令。

### 当前保护不覆盖的内容

- SRDF 只检查机械臂**自碰撞**，不检查桌面、墙体、人员、线缆和其他环境障碍物；
- 六维力保护默认关闭，带六维力传感器并不等于自动启用了碰撞保护；
- 软件 `move_stop_cmd` 不能替代控制柜急停或物理急停；
- 本方案没有对真实环境做标定，也不保证末端工具与周边设备之间的安全距离。

## 4. 构建

工作空间内应包含独立功能包 `rm_ruckig_otg`，系统需要 `ros-humble-ruckig`。
不要在 Conda `base` 环境中构建或运行 ROS 2：

```bash
cd /home/likunwei/rm_ws
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.bash

colcon build \
  --packages-select rm_ros_interfaces rm_ruckig_otg rm_master_slave_teleop \
  --symlink-install

source /home/likunwei/rm_ws/install/setup.bash
```

可执行不接触真机的单元测试：

```bash
colcon test --packages-select rm_ruckig_otg rm_master_slave_teleop
colcon test-result --verbose
```

## 5. 启动顺序

CANFD 模式必须让桥接器独占 `/rm_driver/movej_canfd_cmd`。不要启动完整的
`rm_bringup`，因为它会同时启动 `rm_control`，形成第二个控制发布者。

### 终端 1：只启动真实机械臂驱动

```bash
cd /home/likunwei/rm_ws
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rm_driver rm_65_driver.launch.py
```

正常日志应包含：

```text
product_version = RM65-6FI
controller version : 3
UDP_Configuration is cycle:5ms,port:8089,...,ip:192.168.1.99
```

其中 `udp_ip` 必须是电脑有线网卡地址；控制器会把实时 UDP 状态主动发送到该地址。

### 终端 2：发布真实机械臂模型与 TF

```bash
cd /home/likunwei/rm_ws
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rm_description rm_65_6fb_display.launch.py \
  use_rviz:=false \
  use_joint_state_publisher_gui:=false
```

`base_link has an inertia` 是 KDL 根链接惯量限制警告，不影响关节反馈、TF 或 CANFD 控制。

### 可选终端：连接两棵 TF 树以便 RViz 并排显示

```bash
source /opt/ros/humble/setup.bash
source /home/likunwei/rm_ws/install/setup.bash

ros2 run tf2_ros static_transform_publisher \
  --x 1.0 --y 0.0 --z 0.0 \
  --roll 0.0 --pitch 0.0 --yaw 0.0 \
  --frame-id master/base_link \
  --child-frame-id base_link
```

该变换只把两个模型在 RViz 中错开 1 m，不参与当前关节控制。

### 终端 3：启动 CANFD 遥操作，但保持运行时锁止

```bash
cd /home/likunwei/rm_ws
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py \
  output_mode:=canfd_stream \
  allow_hardware_output:=true
```

启动后应看到：

```text
Teleop bridge starts fail-closed: mode=canfd_stream allow_hardware_output=true.
No motion command sent.
```

`allow_hardware_output:=true` 只是第一道启动许可。节点启动时
`/rm_teleop/hardware_enabled` 仍为 `false`，不会发送运动指令。

## 6. 解除锁止前的只读验收

在新的监控终端执行：

```bash
cd /home/likunwei/rm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 topic hz /joint_states
```

按 `Ctrl-C` 结束频率统计后，继续执行：

```bash
ros2 topic echo /rm_driver/udp_joint_en_flag --once
ros2 topic echo /rm_driver/udp_joint_error_code --once
ros2 topic echo /rm_driver/udp_rm_err --once

ros2 param get /rm_teleop_bridge output_mode
ros2 param get /rm_teleop_bridge allow_hardware_output
ros2 topic echo /rm_teleop/hardware_enabled --once
ros2 topic echo /rm_teleop/status --once

ros2 node list | grep rm_control
ros2 topic info /rm_driver/movej_canfd_cmd --verbose
```

必须同时满足：

- `/joint_states` 稳定在约 `200 Hz`；
- 六个 `joint_en_flag` 全为 `true`；
- 六个 `joint_error` 全为 `0`；
- `udp_rm_err` 为 `err_len: 0`；
- `output_mode` 为 `canfd_stream`；
- `allow_hardware_output` 为 `true`；
- `/rm_teleop/hardware_enabled` 为 `false`；
- `/rm_teleop/status` 为 `ready; output_mode=canfd_stream; hardware output locked`；
- `grep rm_control` 没有输出；
- CANFD 话题恰好只有一个发布者 `/rm_teleop_bridge` 和一个订阅者 `/rm_driver`。

只要任一条件不满足，就不要解除硬件锁。

## 7. 分阶段测试

### 7.1 先测试 RViz 主臂，保持真机锁止

启用主臂：

```bash
ros2 service call \
  /rm_teleop/set_master_enabled \
  std_srvs/srv/SetBool \
  "{data: true}"
```

程序会先把虚拟主臂同步到最新真实关节位置，再显示六个黄色圆环，并以 50 Hz 发布目标心跳。
确保 RViz 左上角选择了 `Interact`。此时可以确认圆环交互，但因为运行时硬件锁仍为
`false`，真实机械臂不会运动。

完成后关闭主臂：

```bash
ros2 service call \
  /rm_teleop/set_master_enabled \
  std_srvs/srv/SetBool \
  "{data: false}"
```

### 7.2 首次真机 CANFD 测试

执行这一节前必须确认：

1. 机械臂工作空间无人、无障碍物，末端工具和线缆有足够余量；
2. 物理急停可立即触达，现场有一名操作员专门负责急停；
3. CANFD 话题仍只有一个发布者；
4. 确认从臂静止且位于软件限位内。主从模型同步，黄色圆环尚未被拖离真实姿态；
5. `/rm_teleop/status` 没有错误或 `SAFETY TRIP`。

先启用主臂并再次确认模型没有跳变：

```bash
ros2 service call \
  /rm_teleop/set_master_enabled \
  std_srvs/srv/SetBool \
  "{data: true}"
```

然后由现场操作员解除运行时硬件锁：

```bash
ros2 service call \
  /rm_teleop/set_hardware_enabled \
  std_srvs/srv/SetBool \
  "{data: true}"
```

成功响应应为：

```text
hardware output enabled; live target tracking is now active
```

分别在两个监控终端观察状态与指令频率：

```bash
ros2 topic echo /rm_teleop/status
ros2 topic hz /rm_teleop/debug_joint_command
```

只对单个关节做极小幅、低速拖动，先验证方向和跟随关系；不要第一次就同时拖动多个关节，
也不要靠近软件限位或环境障碍物。CANFD 指令的名义频率为 `200 Hz`。

### 7.3 实机测试录制与跟踪对比

先在另一个终端录制，再按前面的顺序开始测试。记录器只订阅主臂目标、从臂实际反馈、
OTG 调试参考和硬件使能状态。录制终端使用与实机节点相同的 ROS 域。

```bash
source /opt/ros/humble/setup.bash
source /home/likunwei/rm_ws/install/setup.bash
ros2 run rm_master_slave_teleop record_tracking.py
```

默认在 `~/rm_ws_tracking_logs/` 下为每次测试创建新目录。启动时会打印
`tracking.csv` 的绝对路径。可用 `--ros-args -p output_root:=/绝对路径` 指定保存根目录，
也可通过 `target_topic`、`feedback_topic`、`reference_topic` 改订阅话题。

实机测试结束后，按第 8 节先停止运动并锁回输出，再在记录终端按 `Ctrl+C`。
复制记录终端打印的会话目录，执行：

```bash
ros2 run rm_master_slave_teleop plot_tracking.py /绝对路径/会话目录 --enabled-only
```

会生成 `tracking_comparison.png` 和 `tracking_metrics.csv`：

- 每轴左栏画主臂目标、从臂实际位置和有数据时的 OTG 参考，灰色区间是桥接器报告已使能的时段。
- 右栏画实测位置减去目标或参考的误差。默认用记录器统一接收时间对齐，只在相邻目标样本间隔
  不超过 `0.10 s` 时插值，跳过断流和重叠范围之外的数据。原始 CSV 也保留消息时间戳备查。
- 统计表逐关节给出有效样本数、MAE、RMSE 和最大绝对误差，单位均为 rad。
  `--enabled-only` 只显示和统计硬件使能期间的数据，横轴从首次使能开始计时。
  若多次使能，中间的禁用时段保留时间间隔但不画数据。离线回放未录到使能时可去掉该选项。

对比实际位置与主臂目标可以看整条链路的跟随情况。对比实际位置与 OTG 参考可以单独看
从臂跟踪参考的表现。记录时间是 ROS 消息到达记录进程的时间，误差图不等同于硬件级同步延迟测量。

## 8. 正常停止顺序

停止时先锁真机输出，再关闭主臂：

```bash
ros2 service call \
  /rm_teleop/set_hardware_enabled \
  std_srvs/srv/SetBool \
  "{data: false}"

ros2 service call \
  /rm_teleop/set_master_enabled \
  std_srvs/srv/SetBool \
  "{data: false}"
```

第一条命令会撤销硬件使能，并在此前确实处于活动状态时请求一次软件停止。确认：

```bash
ros2 topic echo /rm_teleop/hardware_enabled --once
ros2 topic echo /rm_teleop/status --once
```

应得到 `data: false` 和 `hardware output disabled by service`。随后依次用 `Ctrl-C` 停止：

1. `rm_master_slave_teleop`；
2. 可选静态 TF；
3. `rm_description`；
4. 最后停止 `rm_driver`。

紧急情况不要等待 ROS 服务响应，直接使用物理急停。

## 9. 常见问题

### RViz 中 `Real RM65 feedback` 为红色

真实模型使用 `base_link`，虚拟主臂使用 `master/base_link`。两棵 TF 树未连接时，
真实模型无法转换到 RViz 固定坐标系。运行第 5 节的可选静态变换即可。
这不影响当前关节空间控制。

### RViz 没有黄色圆环

主臂默认禁用。调用 `/rm_teleop/set_master_enabled` 并传入 `true` 后才创建六个圆环。

### 硬件使能服务返回 `master target is missing or stale`

先启用 RViz 主臂，确认其持续发布 `/rm_teleop/master/target`，再解除硬件锁。

### CANFD 话题出现两个发布者

常见原因是同时运行了完整 `rm_bringup`，其中 `/rm_control` 也会发布
`/rm_driver/movej_canfd_cmd`。立即保持硬件锁止并关闭完整 bringup；CANFD 模式只保留
`/rm_teleop_bridge` 一个发布者。

### 状态出现 `SAFETY TRIP`

桥接器已经撤销运行时使能并请求软件停止。不要立即重新使能。先读取完整状态、控制器错误、
关节错误、使能状态和反馈频率，排除原因后再从只读验收重新开始。

### `/joint_states` 有位置但没有 velocity

当前驱动的标准 `/joint_states` 主要提供关节位置。桥接器根据连续位置反馈估计并滤波速度，
用于内部监控；这不是驱动原生速度测量值。

## 10. 结论

RM65-6F CANFD 主从方案的关键约束是：

```text
驱动独占 + 约 200 Hz 新鲜反馈 + 200 Hz 高跟随参考
+ 启动许可 + 运行时服务锁 + 主臂心跳
+ 关节使能/错误/限位/自碰撞/跟踪误差检查
```

只有只读验收全部通过，并由现场操作员明确解除运行时硬件锁后，真机才进入跟随状态。

## 11. 六轴 Ruckig OTG 对比试验

验证程序在 50 Hz 上重复发送每个六轴目标。对当前 CANFD 基线，Ruckig 仍以 200 Hz 生成参考。设现场确认过的静止姿态为 `q0`，偏移量为 `d = [0.06, -0.05, 0.07, -0.08, 0.05, -0.06]` rad。触发后依次保持 `q0 + d`、`q0 - d`、`q0`，每段 2.5 s。最大一次单轴目标位移为 **0.16 rad**，六轴在同一条消息里切换目标，由 OTG 生成平滑参考。程序只运行一遍，最后维持中心目标，直到操作员撤使能。

以下终端均先执行环境设置。源码变更后从工作空间根目录执行一次 `colcon build --packages-select rm_master_slave_teleop`，然后重新加载环境。

```bash
cd /home/likunwei/rm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

1. 按本指南启动驱动专用 launch，保持硬件锁定，确认路径及工作区无干涉。读取 `ros2 topic echo /joint_states --once`，按 **joint1 到 joint6** 的顺序保存经过现场确认的静止中心姿态。两轮对照使用同一个中心、同一负载。中心偏差超过 0.01 rad 时，程序拒绝发起验证。
2. 在新终端启动桥。停掉其他主臂目标发布器，保持 CANFD 命令端点一发一收。

   ```bash
   ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py \
     output_mode:=canfd_stream allow_hardware_output:=true \
     start_master:=false start_rviz:=false canfd_abg_enabled:=false
   ```

3. 在独立终端启动记录器和轨迹发生器。将 `CENTER_RAD` 设为第 1 步得到的 YAML 数组，保留小数格式。记录器会打印本轮 `tracking.csv` 的实际路径。

   ```bash
   ros2 run rm_master_slave_teleop record_tracking.py --ros-args \
     -p record_reference_state:=true -p output_root:="$HOME/rm_ws_tracking_logs/validation_abg_off"
   ```

   ```bash
   ros2 run rm_master_slave_teleop run_validation_trajectory.py --ros-args \
     -p center_rad:="$CENTER_RAD"
   ```

4. 在端点、反馈及现场检查通过后，由现场操作员解锁。确认返回 `success=True`，再单独触发一次轨迹。看到发生器打印 `Final hold complete` 后撤使能，确认撤使能成功再停止记录器。

   ```bash
   ros2 topic info /rm_driver/movej_canfd_cmd --verbose
   ros2 topic info /rm_teleop/master/target --verbose
   ros2 service call /rm_teleop/set_hardware_enabled std_srvs/srv/SetBool '{data: true}'
   ros2 service call /rm_teleop/start_validation_trajectory std_srvs/srv/Trigger '{}'
   # 等待最终保持段结束
   ros2 service call /rm_teleop/set_hardware_enabled std_srvs/srv/SetBool '{data: false}'
   ```

5. 对本次会话生成报告。若改变 `control_rate`，同步用 `--otg-cycle` 指定对应的名义周期，跨组保持相同的反馈估算窗口。

   ```bash
   ros2 run rm_master_slave_teleop plot_tracking.py "$TRACKING_CSV" --validation
   ```

报告包括以下文件。

| 文件 | 内容 |
|---|---|
| `tracking_comparison.png` | 主臂目标、OTG 参考、从臂反馈及位置误差 |
| `validation_kinematics.png` | 三段有效动作中各轴的 q、速度、加速度、jerk 曲线 |
| `validation_kinematics.csv` | 参考与从臂估计速度、加速度、jerk 的逐点数据 |
| `validation_metrics.csv` | 每段每轴的两类跟踪误差、运动学峰值、到达时间 |
| `validation_sync.csv` | 每段六轴到达时间差，某轴未持续进入位置容差时留空 |

参考位置、速度和加速度由 Ruckig 直接导出。参考 jerk 用相邻参考加速度除以名义周期，代表该周期的平均 jerk，丢帧处留空。从臂速度、加速度和 jerk 从位置反馈做约 110 ms 的局部三次拟合，峰值会受采样噪声和滤波窗口影响。同步表用参考 0.001 rad、实测 0.01 rad 的到达容差，并要求进入容差后至少保持 150 ms。

先以相同中心和 `0.60 / 2.0 / 15` 配置分别跑 ABG 关和开，每组独立保存三轮。要对照限幅，可复制原 YAML，只改一项限幅数组，在桥启动时传 `bridge_config:=/绝对路径/候选.yaml`。如果某项参考峰值没有接近当前上限，这条小幅轨迹对该上限的辨识力有限。优先用 `actual_reference_rmse_rad` 判断从臂跟踪，用 `actual_target_rmse_rad` 和到达时间判断限幅对整段响应的影响。

## 12. CANFD 时序记录

从工作空间根目录重新构建三个包，然后重新加载环境。下一轮用新构建启动桥接器和驱动。验证轨迹的输入和使能流程见第 11 节。

```bash
cd /home/likunwei/rm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select rm_ros_interfaces rm_driver rm_master_slave_teleop
source install/setup.bash
```

启动本轮记录时附加 `record_canfd_timing:=true`。记录器订阅独立的诊断话题，桥接器和驱动在检测到诊断订阅时才发送时序样本。

```bash
ros2 run rm_master_slave_teleop record_tracking.py --ros-args \
  -p record_reference_state:=true \
  -p record_canfd_timing:=true \
  -p output_root:="$HOME/rm_ws_tracking_logs/validation_timing"
```

撤使能并停止记录器后，将 `TRACKING_CSV` 设为记录器打印的本轮 `tracking.csv` 路径，再运行报告。

```bash
ros2 run rm_master_slave_teleop report_canfd_timing.py "$TRACKING_CSV"
```

| 文件 | 内容 |
|---|---|
| `canfd_publish_timing.csv` | 桥接器调用 ROS 发布的起止时间，记录主机单调时钟和系统时钟 |
| `canfd_sdk_timing.csv` | DDS 时间戳、驱动回调入口、SDK 调用起止、返回码、高跟随标志、`trajectory_mode` 和 `radio` |
| `udp_joint_timing.csv` | SDK 的 UDP 回调到达时间、诊断发布时刻、解析状态，以及同一帧的关节位置与 SDK 原始速度 |
| `canfd_command_latency.csv` | 逐条命令的桥接器到驱动回调、驱动准备和 SDK 调用耗时 |
| `canfd_timing_summary.csv` | 每类耗时或间隔的 P50、P95、P99、最大值以及超过 10 ms 的间隔数 |
| `canfd_timing_coverage.csv` | 配对覆盖率、序号缺口和 SDK、UDP 返回错误统计 |

桥端和驱动部署在同一主机时，单调时钟可以直接用于跨进程耗时。报告仅在 DDS 源时间戳唯一落入对应 ROS 发布调用的系统时钟区间时才配对，缺少时间戳或配对不明确时保留空值。SDK 调用返回时间表示主机 API 返回。UDP 记录时间表示 SDK 将解析结果交给本机回调的时刻。控制器内部采样时间和命令生效时刻没有出现在这些记录中。

UDP 诊断统计有 CANFD 指令时只覆盖从第一条驱动回调到最后一次 SDK 返回的时间段。原始 UDP CSV 保留整轮回调。速度列保留 SDK 原始值，`joint_speed_requested` 标记驱动是否已请求速度上报，`sdk_parse_result` 为非零的行不能用于运动学分析。诊断使用有界缓冲与尽力交付 QoS，缺帧可从时序覆盖率和序号缺口检查。

### 核对控制器速度字段

`record_canfd_timing:=true` 同时记录 `udp_joint_speed_topic.csv`，保留驱动速度话题的原始值和主机接收时间。UDP 回调 CSV 也保留 SDK 返回的原始值，`sdk_parse_result=-3` 的行只用于诊断。两种记录都不能单靠数值存在就判断速度有效。

下面的被动抓包只筛选该从臂发往 8089 端口的 UDP 报文。示例使用当前 RM65 配置中的 `192.168.1.18`。在从臂硬件锁定时可以先验证是否有速度字段，跟踪对照时则让抓包与轨迹记录覆盖同一轮。使用 `Ctrl-C` 停止抓包。

```bash
ARM_IP=192.168.1.18
IFACE="$(ip route get "$ARM_IP" | awk '{for(i=1;i<NF;i++) if($i=="dev"){print $(i+1);exit}}')"
PCAP="$HOME/rm_ws_tracking_logs/rm65_udp_$(date +%Y%m%d_%H%M%S).pcap"
sudo tcpdump -i "$IFACE" -s 0 -U -Z "$(id -un)" -w "$PCAP" \
  "src host $ARM_IP and udp dst port 8089"
```

停止后指定同一轮记录目录。只检查锁定状态的抓包时，省略 `--session` 即可。

```bash
ros2 run rm_master_slave_teleop report_udp_speed.py "$PCAP" \
  --arm-ip "$ARM_IP" --session "$SESSION_DIR"
```

报告会列出报文总数、缺字段或格式错误的数量，并把具有完整关节位置和速度数组的报文保存为 `udp_wire_joint_speed.csv`。它保留 JSON 计数值、按协议单位换算的 rad/s 及主机抓包时刻。若目录中有参考速度记录，生成 `udp_wire_speed_comparison.png`。若有 ROS 原始速度记录，终端同时列出几种单位下的对照残差，便于核查 SDK 的换算。抓包时间和 ROS 接收时间都来自本机，无法替代控制器内部采样时刻。

对本工作空间这台三代 RM65-6FI，六轴换向段的 UDP 速度积分与同一报文的位置变化相符的尺度约为每计数 `0.02 RPM`。分析这台设备时传入 `--wire-speed-count-unit 0.02-rpm`，脚本会生成带 `_002rpm` 后缀的文件。ROS 话题与抓包计数的数值比例用于核查 SDK 处理，物理单位仍以同一帧位置与速度的运动一致性核对。

## 13. 基座 X 方向 10 cm 往返

直线路径以 `base_link` 表达，末端取六维力版模型的 `Link6` 原点。保持起始姿态，先沿基座 −X 平移 0.10 m，保持 0.5 s，再沿 +X 平移 0.10 m 回起点。两段各用 4 s，采用端点速度、加速度和 jerk 均为零的七次最小 snap 时间曲线。

规划器是离线程序。它用上一点作逆解初值，对整条参考每 5 ms 检查逆解收敛、软限和 MoveIt 自碰撞，再检查关节运动学限幅，全部通过后才输出 50 Hz 的目标 CSV。模型检查范围以 URDF/SRDF 为准。试验前现场还要确认末端工具、安装物和整段扫掠空间。

```bash
cd /home/likunwei/rm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

PLAN_DIR="$(mktemp -d "$HOME/rm_ws_tracking_logs/cartesian_x10cm_XXXXXX")"
DESCRIPTION="$(ros2 pkg prefix --share rm_description)"
MOVEIT="$(ros2 pkg prefix --share rm_65_config)"
xacro "$DESCRIPTION/urdf/rm_65.urdf.xacro" link6_type:=Link6_6fb > "$PLAN_DIR/rm65.urdf"

# q1 … q6 取已确认静止时的 /joint_states，按 joint1 到 joint6 的顺序填写。
ros2 run rm_master_slave_teleop plan_cartesian_validation \
  "$PLAN_DIR/rm65.urdf" "$MOVEIT/config/rm_65_description.srdf" \
  "$q1" "$q2" "$q3" "$q4" "$q5" "$q6" > "$PLAN_DIR/target.csv"
```

保留第 11 节的驱动、桥接器、记录器和使能流程，用以下命令取代阶跃轨迹发生器。首轮直线试验建议显式关闭 ABG，并在使能前核实参数。发生器只在实测关节位置贴近 CSV 起点时发布待命目标，单独触发后才推进轨迹。

```bash
ros2 run rm_master_slave_teleop run_validation_trajectory.py --ros-args \
  -p trajectory_csv:="$PLAN_DIR/target.csv"
```

CSV 的直线是目标末端路径。CANFD 桥仍用连续的 Ruckig 关节参考，因此从臂实际的笛卡尔路径需用反馈做正运动学评估。画图用 `plot_tracking.py --enabled-only`，阶跃专用的 `--validation` 依赖三次阶跃目标变化。
## 14. 任意方向接触限力

CANFD 桥用补偿后的三轴力限制压入方向的运动。合力首次达到预警值时开始限制局部 TCP 候选的压入分量，短暂回落至预警值以下也继续限力。预警阶段保留操作者的局部退让、切向运动与姿态变化。

合力达到调节上限时，桥锁定当时的反力方向与上一拍参考姿态，沿反力方向生成相距 1 mm 的固定目标。Ruckig 从当前参考的关节位置、速度和加速度求解到该目标的轨迹。到达后保持，直到合力低于或等于释放门限满 40 ms 且主臂目标位于卸载侧。制动预算为正时，桥检查换向前的时间，以及参考和反馈相对各自退让起点的压入位移。参考换向后若重新压入超出容差，桥请求停止。制动预算默认均为零，保留严格的压入检查。

启动时继续用已验证的负载标定配置 `rm_contact_force`，并令滤波力和力矩以 `Link6` 表达。桥订阅 `/rm_contact_force/filtered_wrench` 与 `/rm_contact_force/status`，使用实测从臂姿态将反力方向转到 `base_link`。力控状态须有效并报告 `payload_identified=True`，标定状态和测力的时间戳须在 `100 ms` 内。反馈失效、逆运动学失败或停止门限触发时，桥撤销硬件使能。ABG 回退后的目标也会经过相同的限力处理。

| `bridge_config` 中的参数 | 用途 |
|---|---|
| `canfd_contact_force_limit_enabled` | 当前 YAML 为 `true`，在 `canfd_stream` 模式启用任意方向限力。 |
| `canfd_contact_enter_n` / `canfd_contact_exit_n` | 当前 YAML 为 `5 N / 1 N`。合力连续达到进入门限 `100 ms` 确认接触，连续低于或等于退出门限 `40 ms` 确认释放。接触计时用于状态观测，预警与停止判定逐帧生效。 |
| `canfd_contact_warning_n` | 当前为 `8 N`，从此合力开始减小加压速度。 |
| `canfd_contact_limit_n` | 当前为 `15 N`，达到时触发主动退让。 |
| `canfd_contact_braking_distance_m` / `canfd_contact_braking_time_s` | 制动期间的压入位移和换向时间预算，单位分别为 m 和 s。两项默认均为 `0.0`，使用非零预算时两项均须设置。 |
| `canfd_contact_stop_n` / `canfd_contact_stop_torque_nm` | 当前为 `30 N / 7 N·m`。合力或合力矩任一达到对应门限即请求停止。 |
| `canfd_contact_tcp_offset_m` | 控制点相对 `Link6` 原点的三维偏移，用 `Link6` 坐标表示，单位 m。当前为 `[0.0, 0.0, 0.0]`，限力计算使用 `Link6` 原点。 |

本轮 min-snap 返程试验以 `Link6` 原点为控制点，与轨迹的末端参考点一致。需要控制工具尖端时，可在任务 YAML 中填入该尖端相对 `Link6` 的实测偏移，并通过 `bridge_config:=...` 加载。`200 N` 和 `7 N·m` 是传感器额定量程。任务限值应覆盖代表性的轴向、侧向和斜向接触，并验证停止前峰值及卸载响应。多点接触或缠绕时，六维传感器反映的是合力和合力矩，实际受力点仍与工具及工况有关。

录包结束后，可在同一时间轴绘制原始与滤波后的力、力矩，以及硬件使能、接触确认和停止请求。`--limits` 按本轮配置依次传入接触确认、预警、调节上限、停止力和停止力矩，图保存到录包目录的上一级。

```bash
ros2 run rm_master_slave_teleop plot_contact_force_bag.py "$RUN_DIR/contact_bag" \
  --limits 5 8 15 30 7
```
