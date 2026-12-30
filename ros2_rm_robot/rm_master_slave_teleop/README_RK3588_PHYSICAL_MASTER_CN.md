# RK3588 六轴实机主从遥操作

这套入口使用 C++ 主臂适配器、带工具力反馈、从臂桥和录包报告工具。部署目录为 `/home/cat/rm_ws`。驱动、工具补偿和桥沿用现有 RML63-6FB 配置。运行中的接触阶段、导纳回撤和原有保护由从臂桥处理。

## 主臂故障联锁

两端需配套更新。旧地面驱动缺少下面的两个输入时，天空端拒绝对齐。此机制适用于六轴实机入口，桥必须设置 `require_physical_master_ready:=true`。

- `/master/joint_states` 继续记录原始反馈。适配器只订阅 `/master/validated_joint_states`，避免把电机已报告故障时的下落角度映射成从臂目标。
- `/master/fault_latched` 为 50 Hz 布尔心跳。收到 true 就锁存。对齐或跟随期间，任一输入超过 100 ms 没有到达或发布者数量异常，也会锁存。按天空端单调接收时间检查，未测量自组网单程延迟。
- 锁存会中断对齐、清除跟踪锚点并撤销 ready。桥已使能时按原有 trip 流程撤销输出并请求停止。联锁不能保证机械制动、防坠或在固定时间内停稳。
- 两端锁存均在进程内。重启后仍需重新对齐和手动使能，不能把重启当作故障排除。

### 人工复位

先支撑主臂并松开按钮，确认两端静止、从臂输出为 false。排除过载、过温、反馈或供电异常。保留录包，查看 `/master/motor_fault` 与两端锁存状态。预警单独出现不会触发锁存。

仅在地面锁存为 true 时，地面反馈和控制发送连续正常至少 0.5 秒后执行以下命令。服务不清除电机内部故障。

```bash
ros2 service call /master/reset_fault std_srvs/srv/Trigger '{}'
```

地面锁存为 false 且两路输入连续正常至少 0.5 秒后，若天空端仍锁存，在天空端执行以下命令。仅通信超时通常只需要这一步。

```bash
ros2 service call /rm_teleop/reset_master_fault std_srvs/srv/Trigger '{}'
```

检查返回 success 和两端锁存。复位不发送对齐或使能指令。重新完成只读检查、对齐，再人工使能。

## 准备主臂参数和模型

在板卡上生成现场参数文件。实际参数由地面端控制器的六轴反馈、位置控制器顺序和机械行程确定。

```bash
cd /home/cat/rm_ws
source install/setup.bash
TELEOP_SHARE="$(ros2 pkg prefix --share rm_master_slave_teleop)"
MASTER_MODEL_SHARE="$(ros2 pkg prefix --share rm_ground_master_description)"
MASTER_CONFIG="$PWD/.deployment/rml63_physical_master_site.yaml"
test -e "$MASTER_CONFIG" || cp "$TELEOP_SHARE/config/rml63_iii_physical_master.yaml" "$MASTER_CONFIG"
printf 'master_urdf: %s\nmaster_srdf: %s\n' \
  "$MASTER_MODEL_SHARE/urdf/ground_master.urdf" "$MASTER_MODEL_SHARE/config/ground_master.srdf"
nano "$MASTER_CONFIG"
```

填写 `master_urdf`、`master_srdf` 和规划组。使用地面主臂实际装配的碰撞几何，确保板卡能解析 URDF 的 mesh 路径。对照地面端确认 `master_joint_names`、`master_command_joint_order`、每轴方向和比例、零位偏移以及安全行程。`master_joint_gains`、`master_joint_offsets_rad`、`master_lower_limits_rad` 和 `master_upper_limits_rad` 均按从臂 J1 到 J6 的对应顺序填写。位置命令数组独立按 `master_command_joint_order` 排列。

模型、网格或关键参数缺失时，主臂节点拒绝启动。主臂自碰撞检查覆盖实际反馈、同步前检查和同步过程中的采样路径。从臂检查沿用 RML63 模型和 SRDF。工作台、机架和未录入模型的工具需要另行建模才能纳入碰撞判断。

`master_model_joint_offsets_rad` 用于将主臂 ROS 角度换算为 URDF 角度。六轴正方向一致时，模型角度等于 ROS 角度加这个零偏。它只作用于主臂碰撞检查和 URDF 限位。`master_joint_offsets_rad` 仍用于主从对齐。`master_lower_limits_rad` 和 `master_upper_limits_rad` 使用电机驱动所用的 ROS 角度。

新版倒装主臂的六轴主从映射增益均为 1，映射零偏均为 0。对齐时主臂目标等于从臂当前 ROS 角度。J6 模型校准沿用地面端的 +1.57 rad，按当前 URDF 上限 3.1416 rad，J6 的 ROS 角度大于 1.5716 rad 会被模型限位拒绝。已有现场文件需同步更新，launch 默认读取 `~/rm_ws/.deployment/rml63_physical_master_site.yaml`。

## 单一 launch 启动

```bash
cd /home/cat/rm_ws
source install/setup.bash
ros2 launch rm_master_slave_teleop rml63_rk3588_physical_teleop.launch.py
```

总启动文件默认使用 50/8 N 导纳配置、现场主臂 YAML 和已验证的工具负载。若已有一份从臂驱动，追加 `start_driver:=false`。启动只等待从臂关节反馈、原始测力、TF 和硬件锁定。通过后才启动力补偿和实机主臂节点。随后直接执行下文终端 E 的只读检查、手动录包、对齐和使能。仅对齐时追加 `sync_only:=true allow_hardware_output:=false`。

下面的 A 至 D 用于单独启动和排查各节点。

## 终端 A · 从臂驱动

```bash
cd /home/cat/rm_ws
source install/setup.bash
TELEOP_SHARE="$(ros2 pkg prefix --share rm_master_slave_teleop)"

ros2 launch rm_driver rm_driver.launch.py \
  arm_type:=63_iii-6fb \
  driver_config:="$TELEOP_SHARE/config/rml63_iii_driver_rk3588.yaml"
```

确认识别 RML63III-6FB，UDP 配置为 `192.168.0.200:8089`、5 ms、坐标模式 2。

## 终端 C · 从臂桥和 TF

先启动 C，让从臂的 TF 就绪，再执行 B。此时桥启动后仍锁定硬件输出。

```bash
cd /home/cat/rm_ws
source install/setup.bash
TELEOP_SHARE="$(ros2 pkg prefix --share rm_master_slave_teleop)"
BRIDGE_CONFIG="$TELEOP_SHARE/config/rml63_iii_admittance_15_8.yaml"

test -r "$BRIDGE_CONFIG" && ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py \
  robot_model:=rml63_iii_6fb \
  output_mode:=canfd_stream \
  bridge_config:="$BRIDGE_CONFIG" \
  start_master:=false \
  start_rviz:=false \
  start_feedback_model:=true \
  require_physical_master_ready:=true \
  canfd_abg_enabled:=false \
  allow_hardware_output:=true
```

使用新阈值时，将 `BRIDGE_CONFIG` 改为 `$TELEOP_SHARE/config/rml63_iii_admittance_50_8.yaml`。该配置的接触确认、释放、受限推进、导纳后撤和停止阈值依次为 10 N、3 N、20 N、50 N 和 200 N / 7 N·m。导纳退出阈值和期望力均为 8 N。

从检查终端确认 `timeout 4s ros2 run tf2_ros tf2_echo base_link link6` 连续更新。

## 终端 B · 已辨识工具测力

```bash
cd /home/cat/rm_ws
source install/setup.bash

ros2 run rm_master_slave_teleop rm_tool_wrench --ros-args \
  -p payload_file:=/home/cat/rm_ws/.deployment/rml63_tool_payload.json \
  -p 'sensor_xyz_m:=[0.0, 0.0, 0.0]'
```

使用本轮通过验证的工具负载。力分量沿 `link6` 轴发布。零平移时力矩参考点仍是传感器测量原点。退出旧的 Python 力反馈节点后，再启动本入口。

## 终端 D · 六轴主臂节点

停止地面控制器自测，核对位置命令话题的发布者和订阅者。控制器应接收完整六轴数组。若地面端停用自测后仍保留发布端点，可在现场 YAML 设置 `allow_motor_can_self_test_publisher: true`。此时只额外允许 `/motor_can_node` 的一个发布端点，且唯一订阅者必须是同一个节点。对齐期间地面端自测保持停用。

```bash
cd /home/cat/rm_ws
source install/setup.bash

ros2 run rm_master_slave_teleop rm_physical_master --ros-args \
  --params-file /home/cat/rm_ws/.deployment/rml63_physical_master_site.yaml \
  -p sync_only:=false
```

## 终端 E · 只读验收

```bash
cd /home/cat/rm_ws
source install/setup.bash

ros2 topic info -v /rm_driver/movej_canfd_cmd
ros2 topic info -v /master_position_controller/commands
timeout 5s ros2 topic echo --once /master/validated_joint_states sensor_msgs/msg/JointState
timeout 5s ros2 topic echo --once /master/fault_latched std_msgs/msg/Bool
timeout 5s ros2 topic echo --once --qos-durability transient_local /rm_teleop/physical_master/fault_latched std_msgs/msg/Bool
timeout 5s ros2 topic echo --once /rm_driver/udp_arm_coordinate std_msgs/msg/UInt16
timeout 5s ros2 topic echo --once /rm_driver/udp_rm_err rm_ros_interfaces/msg/Rmerr
timeout 5s ros2 topic echo --once /rm_contact_force/status diagnostic_msgs/msg/DiagnosticArray
timeout 5s ros2 topic echo --once --qos-durability transient_local --qos-depth 1 \
  /rm_teleop/hardware_enabled std_msgs/msg/Bool
for p in require_physical_master_ready canfd_contact_admittance_enabled \
         canfd_contact_limit_n canfd_contact_admittance_release_n \
         canfd_contact_braking_distance_m
do
  ros2 param get /rm_teleop_bridge "$p"
done
```

确认两端 fault_latched 均为 false、从臂硬件输出 `false`、六轴反馈完整、CANFD 命令只有桥发布且只有从臂驱动订阅、坐标模式为 2、错误码为空或全零、力反馈为 `link6` 且无接触时诊断为 `free`、`compensation_validated=True`。两个布尔参数应为 `True`。总启动文件的默认配置下，三个数值依次为 `50.0 / 8.0 / 0.05`。终端 B 的独立启动示例如果使用 15/8 N 配置，第一个数值为 `15.0`。

## 录包终端

录制主臂位置指令时，在现场 YAML 设置 `allow_master_command_recorder: true`，并使用默认名称 `/rosbag2_recorder` 启动唯一一份录包。同一话题上仍需保留 `/motor_can_node` 控制订阅。从臂 CANFD 指令话题不加入录包，跟踪分析使用主臂目标、Ruckig 参考及实测关节角。

```bash
cd /home/cat/rm_ws
source install/setup.bash
mkdir -p recordings
RUN="$(mktemp -d "$PWD/recordings/rk3588_6axis_$(date +%Y%m%d_%H%M%S)_XXXXXX")"

cat > "$RUN/qos.yaml" <<'YAML'
/rm_teleop/hardware_enabled:
  history: keep_last
  depth: 1
  reliability: reliable
  durability: transient_local
/rm_teleop/physical_master/fault_latched:
  history: keep_last
  depth: 1
  reliability: reliable
  durability: transient_local
/rm_teleop/physical_master/ready:
  history: keep_last
  depth: 1
  reliability: reliable
  durability: transient_local
YAML

printf '录包目录 %s\n' "$RUN/bag"
ros2 bag record -s sqlite3 -o "$RUN/bag" --qos-profile-overrides-path "$RUN/qos.yaml" \
  /master/joint_states /master/validated_joint_states /master_position_controller/commands \
  /master/fault_latched /master/motor_fault /master/motor_temperature /teleop/master_enable \
  /rm_teleop/physical_master/fault_latched \
  /rm_teleop/master/target /rm_teleop/canfd_reference_state /joint_states \
  /rm_teleop/physical_master/status /rm_teleop/physical_master/ready \
  /rm_teleop/status /rm_teleop/hardware_enabled \
  /rm_contact_force/filtered_wrench /rm_contact_force/status /rm_driver/udp_six_force \
  /rm_driver/udp_rm_err /rm_driver/move_stop_cmd /tf /tf_static /rosout
```

## 终端 E · 对齐、跟随与停止

下面的同步服务会转动地面端主臂。现场确认机臂固定、动力桨禁用、两侧运动空间清空、急停可用后，等录包终端显示 `Recording...`。

```bash
ros2 service call /rm_teleop/set_physical_master_enabled \
  std_srvs/srv/SetBool '{data: true}'

timeout 5s ros2 topic echo --once --qos-durability transient_local --qos-depth 1 \
  /rm_teleop/physical_master/status std_msgs/msg/String
```

等待主臂节点打印 `Master synchronized; publishing slave targets`。按地面端已验证流程进入可回驱状态。在从臂锁定时检查六轴映射，最后回到对齐位，确认目标与实测一致，再使能从臂。

只做对齐测试时，在 D 改用 `-p sync_only:=true`，并在 C 使用 `allow_hardware_output:=false`。对齐完成后状态显示 `Master synchronized (alignment only); slave remains locked`，该次测试到此结束。对齐距离由主臂 URDF 限位、现场行程和自碰撞检查约束。

对齐轨迹以 200 Hz 下发。六轴最小 snap 轨迹共用时长，同时满足各关节的峰值速度、加速度和 jerk 限制。在现场 YAML 中可配置 `master_sync_speed_rad_s`（默认 0.30）、`master_sync_acceleration_rad_s2`（默认 2.0）、`master_sync_jerk_rad_s3`（默认 8.0）。参数在节点启动时读取。

轨迹结束后，主臂六个关节的实测角与各自对齐目标的绝对误差都要连续 100 ms 不超过 0.10 rad（约 5.73°）。超过 3 s 仍未满足条件则对齐超时。对齐期间，从臂任一关节相对起始角的变化超过 0.01 rad（约 0.57°）就中断对齐。跟随模式以对齐完成时两臂的实测角为起点，按主臂后续角度增量生成从臂目标。

```bash
timeout 5s ros2 topic echo --once /rm_teleop/master/target sensor_msgs/msg/JointState
timeout 5s ros2 topic echo --once /joint_states sensor_msgs/msg/JointState

ros2 service call /rm_teleop/set_hardware_enabled \
  std_srvs/srv/SetBool '{data: true}'

timeout 5s ros2 topic echo --once --qos-durability transient_local --qos-depth 1 \
  /rm_teleop/hardware_enabled std_msgs/msg/Bool
```

先在自由空间逐轴小幅验证，随后按现场台架计划验证接触。使用 50/8 N 配置时，按 10 N 接触确认、3 N 接触释放、20 N 受限推进、50 N 导纳回撤和 8 N 导纳退出核对录包。使用 15/8 N 配置时按其 YAML 核对。出现 `SAFETY TRIP` 时先保留录包，查明原因后重新对齐。

结束时先锁从臂，再关主臂映射：

```bash
ros2 service call /rm_teleop/set_hardware_enabled \
  std_srvs/srv/SetBool '{data: false}'
ros2 service call /rm_teleop/set_physical_master_enabled \
  std_srvs/srv/SetBool '{data: false}'
```

然后在录包终端按 Ctrl+C，并在同一个终端生成图：

```bash
ros2 bag info "$RUN/bag"
ros2 run rm_master_slave_teleop rm_teleop_bag_report \
  "$RUN/bag" "$RUN/report" --enabled-only
ls -lh "$RUN/report"
```

报告目录包括六轴跟踪图 `tracking_comparison.svg`、力和事件图 `contact_force_timeline.svg` 及 CSV。
