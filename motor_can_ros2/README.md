# 主臂 CAN 电机控制

## 嵌入式驱动接入

驱动包含 `gravity_compensation.hpp` 并持有一个 `GravityCompensationController gravity_{*this}`。配置完成后，用驱动的同一把互斥锁保护下列调用。控制器内部持有实测角、时间戳、模型和力矩缓存，沿用驱动线程和控制频率。

| 调用位置 | 接口和约定 |
|---|---|
| 打开 CAN 前 | `configure(joint_names, supports_feedforward_torque, motor_torque_limits)` 读取 ROS 参数。最后一个参数按关节顺序给出协议可编码的对称力矩范围上限，单位 N·m |
| 每轴收到反馈 | `on_feedback(i, q_ros, fault, running)` 传入数组索引、ROS 方向实测角（rad）和故障标志 |
| 遥操作按键变化 | `set_teleoperation(enabled)` 返回空值时维持当前模式。否则按 `restore_gains` 恢复或清零位置增益，按 `hold_measured_pose` 选择退出时是否锁定当前实测姿态 |
| 每个发送周期 | 调用一次 `update()`，然后逐轴将 `motor_torque(i, joint_directions[i])` 写入原有前馈字段，单位 N·m。返回值已换算到电机方向 |
| 发送失败 | `on_send_failure()` 锁存故障并清除力矩缓存 |

位置命令回调可用 `teleoperation_enabled()` 和 `has_usable_feedback()` 检查模式和反馈。启用补偿时禁止电机重新置零，可通过 `configured()` 判断。独立算法调用只需使用 `GravityCompensation::compute()`，其输出采用 ROS 关节方向。

## 遥操作重力补偿

在 `/teleop/master_enable` 为 true 的手动遥操作阶段，位置刚度和目标速度设为零，`teleop_kd_values` 为各轴选择电机内环速度阻尼。启用重力补偿后，CAN 控制循环使用六轴实测角度计算 Pinocchio 的重力力矩，并通过原有操作控制帧下发前馈力矩。现场配置的控制频率为 200 Hz。对齐阶段仍使用原有位置指令和 `kp_values`、`kd_values`。

拖动阻尼独立于重力补偿开关。按 `joint_names` 的顺序配置 `teleop_kd_values`，省略时各轴为零。RS00 运控帧的 Kd 编码范围为 0 到 5，实际取值由现场拖动验证决定。重力补偿故障会撤销前馈。按钮仍按住时，配置的电机内环阻尼继续生效。前馈力矩上限只约束重力补偿，电机产生的阻尼力矩也需计入总力矩预算。

默认配置关闭重力补偿。复制 `config/motor_config.yaml` 建立现场配置，启用前确认以下数据：

| 参数 | 填写方法 |
|---|---|
| `gravity_urdf` | 地面主臂动力学 URDF 的绝对路径，例如已核对的 `rm_ground_master_description/urdf/ground_master.urdf`。模型必须包含各活动关节对应的质量和质心 |
| `gravity_in_base_m_s2` | URDF 根坐标系中的重力向量。默认 `[0.0, 0.0, -9.80665]` 适用于根坐标系 Z 轴竖直朝上 |
| `gravity_model_joint_directions` | 按 `joint_names` 的顺序填写 ROS 关节反馈到模型的方向，每轴为 `1` 或 `-1` |
| `gravity_model_joint_offsets_rad` | 同顺序填写零位偏移，满足 `q_urdf = direction * q_ros + offset` |
| `gravity_torque_limits_nm` | 同顺序填写经过现场确认的每轴前馈力矩上限，单位 N·m |
| `gravity_scale` | 整体力矩缩放，范围 (0, 1] |
| `gravity_joint_scales` | 按 `joint_names` 排列，每轴取值 (0, 1]。与整体比例相乘后限幅，仅影响重力前馈。省略时各轴为 1。模板 J2、J3 的 0.8 为待验证试验值 |
| `gravity_ramp_s` | `0.0` 表示进入遥操作的首个控制周期即施加全量补偿，仍受比例和各轴力矩上限约束。正数表示从零渐入的秒数 |
| `gravity_feedback_timeout_ms` | 任一轴 CAN 反馈超时后撤销补偿的门限 |

可在至少两组已知的模型姿态采集主臂反馈，核对每轴方向和偏移。主从遥操作的映射偏移和这里的模型偏移分别对应不同的坐标约定。程序通过 `joint_directions` 把 ROS 关节力矩转换到电机方向。固件编码范围是配置校验的硬边界，现场限幅应按主臂和执行器实测能力确定。

反馈超时、CAN 电机故障或发送失败时，程序将补偿力矩清零，并要求松开按钮、排除故障后人工复位。清零后主臂可能下垂。首次真机验证应托住主臂并逐轴核对力矩方向。关闭遥操作时，如果反馈有效，位置控制以退出时的实测角度为目标。启用重力补偿的节点拒绝零位重设，因为重设后需要重新标定模型偏移。

完成现场校准后，将现场配置的 `gravity_compensation_enabled` 设置为 true。启动节点会执行原有的电机使能流程。

```bash
ros2 launch motor_can_ros2 motor_can.launch.py motor_config:=/绝对路径/motor_site.yaml
```

可在不连接 CAN 的情况下运行测试：

```bash
export GROUND_MASTER_TEST_URDF=/绝对路径/ground_master.urdf
colcon test --packages-select motor_can_ros2
colcon test-result --verbose
```

## RS00 温度与故障诊断

驱动按 `joint_names` 的顺序以 10 Hz 发布以下话题，重力补偿关闭时也可用。

- `/master/motor_temperature`（std_msgs/msg/Float64MultiArray）按轴给出摄氏温度。类型 2 反馈缺失或超过 100 ms 时对应元素为 NaN。
- `/master/motor_fault`（diagnostic_msgs/msg/DiagnosticArray）每轴一项，包含关节名、电机型号及 ID、温度和模式。类型 2 的模式 0、1、2 分别表示复位、标定、运行。其他型号暂未解析，显示 STALE。

`feedback_flags` 是最近一帧类型 2 的六位故障标志。`flags_seen` 是本发布周期内所有类型 2 故障标志的按位或。`fault_word`、`warning_word` 分别对本周期类型 21 的两个小端 32 位字按位或，未收到详细帧时显示 unavailable。未知位保留十六进制值。诊断等级按反馈过期、故障、预警、正常的优先顺序给出。诊断恢复 OK 不会自动清除锁存。

```bash
ros2 topic echo --once /master/motor_temperature
ros2 topic echo --once /master/motor_fault
```

## RS00 持续过载监控

每个电机使用类型 2 实测反馈独立统计，监控覆盖位置保持和拖动。以下参数在启动时读取，默认值供现场验证。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| overload_temperature_levels_c | [65.0, 75.0, 85.0] | 温度达到各阈值时预警等级为 1、2、3 |
| overload_window_s | 10.0 | 力矩有效值及温升速率的滑动窗口，单位秒 |
| overload_torque_nm | 4.0 | 力矩有效值与持续低速监测共用阈值，单位 N·m |
| overload_low_speed_rad_s | 0.1 | 低速条件的速度绝对值上限 |
| overload_hold_s | 5.0 | 低速且力矩绝对值达到阈值的连续时长，单位秒 |

使用 `ros2 topic echo /master/motor_fault` 观察各轴诊断，录包时加入该话题和 `/master/motor_temperature`。新增字段如下。

- `torque_rms_nm` 按反馈时间间隔积分计算，`temperature_rate_c_per_s` 为窗口内平均温升速率。窗口未满时二者显示 NaN。反馈间隔大于 100 ms 后重新计时。
- `low_speed_high_torque_s` 为连续低速大力矩时长，任一条件解除即归零。
- `temperature_level`、`rms_warning`、`hold_warning` 保留每个发布周期内的最高温度等级和触发过的两种力矩预警。

软件预警使用 WARN，硬件故障和反馈缺失优先显示 ERROR 或 STALE。预警组合变化且仍有预警时打印日志。温升速率仅展示。所有预警仅用于提示，不改变力矩或使能状态。

## 地面故障锁存与天空端联锁

- 关闭重力补偿时仍检查六轴反馈。上电未收齐全部正常运行反馈时不发布跟踪输入。RS00 类型 2 故障位、类型 21 非零故障字、有效反馈建立后退出 Run、反馈或控制循环超过 `gravity_feedback_timeout_ms`、发送失败及补偿计算失败会锁存。预警字、温度和持续负载预警单独出现时只记录。
- 原始 `/master/joint_states` 仍在收到整组反馈时发布。健康时才发布 `/master/validated_joint_states`。另以 50 Hz 发布 `/master/fault_latched`。请配套更新天空端，旧适配器仍会使用原始数据。
- 锁存后清除前馈，撤销位置增益，拒绝位置命令。拖动模式下按住按钮时仍保留原有速度阻尼。机械臂可能下垂，请使用独立支撑。CAN 通信失败时无法确认电机已执行命令。
- 排除故障，支撑住主臂并松开按钮，确认从臂输出锁定。连续健康至少 500 ms 后执行 `ros2 service call /master/reset_fault std_srvs/srv/Trigger '{}'`。复位只清本进程锁存，不恢复增益、前馈或上次目标。不要用重启或切换按钮代替排查。
- 天空端核对主臂心跳和关节数据后，另行调用 `/rm_teleop/reset_master_fault`，重新对齐并单独使能。地面服务无法独立验证从臂物理状态。
