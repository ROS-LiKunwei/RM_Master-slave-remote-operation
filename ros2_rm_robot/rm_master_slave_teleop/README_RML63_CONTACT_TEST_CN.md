# RML63 III-6FB 接触判断和力补偿验收

本流程用于固定在地面台架的 RML63 III-6FB。确认机械臂固定、运动区清空、旋翼动力禁用、现场人员可以立即按物理急停。用固定、可变形的试件验证接触和卸载方向。停止门限和传感器断流用离线注入验证，台架试验不靠撞硬件或拔反馈线触发保护。

本流程使用控制器在零偏移、零负载的 `Arm_Tip` 下计算的外力。台架驱动配置保留 `udp_force_coordinate=2`，由 `/rm_driver/udp_six_zero_force` 提供 `link6` 外力。力控节点从多个静止、无接触姿态估计固定六维零偏，再用两个独立姿态验证余量。空载模式不拟合质量、重心或重力向量。

## 终端环境和构建

每个新终端都先执行这一段。构建仅在未启动需要更新的节点时执行一次，保留已有驱动配置和标定文件。

```bash
export PATH="/usr/bin:$PATH"
source /opt/ros/humble/setup.bash
source /home/likunwei/rm_ws/install/local_setup.bash
cd /home/likunwei/rm_ws
```

```bash
colcon build --symlink-install \
  --packages-select rm_driver rm_63_config rm_description rm_contact_force_control rm_master_slave_teleop \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source /home/likunwei/rm_ws/install/local_setup.bash
ros2 interface show rm_ros_interfaces/msg/Sixforce
```

## 终端 1｜驱动

并行运行的驱动只保留一个实例。启动后看驱动日志中的 `force sensor type: 3` 和 UDP 周期 `5ms`。本命令将控制器反馈配置为本机机械臂网口 `192.168.0.99:8089`。

```bash
TELEOP_SHARE="$(ros2 pkg prefix --share rm_master_slave_teleop)"
ros2 launch rm_driver rm_driver.launch.py \
  arm_type:=63_iii-6fb \
  driver_config:="$TELEOP_SHARE/config/rml63_iii_driver.yaml"
```

## 终端 2｜带接触限力的遥操作桥

使用机型默认参数。之前空载测试用的 `rml63_iii_no_contact.yaml` 会把接触限力关闭，本次直接使用机型默认配置。桥启动后保持运行时锁止。RViz 可以打开，供后续虚拟主臂小幅操作。

```bash
ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py \
  robot_model:=rml63_iii_6fb output_mode:=canfd_stream \
  start_master:=true start_rviz:=true canfd_abg_enabled:=false \
  allow_hardware_output:=true
```

## 终端 3｜力反馈和坐标系检查

```bash
timeout 6s ros2 topic hz /rm_driver/udp_six_force --window 100
timeout 5s ros2 topic echo --once /rm_driver/udp_six_force
timeout 5s ros2 topic echo --once /rm_driver/udp_six_zero_force
timeout 5s ros2 run tf2_ros tf2_echo base_link link6
ros2 param get /rm_teleop_bridge canfd_contact_force_limit_enabled
timeout 5s ros2 topic echo /rm_teleop/hardware_enabled std_msgs/msg/Bool \
  --once --qos-durability transient_local --qos-reliability reliable
```

外力应持续更新，`/rm_driver/udp_arm_coordinate` 应为 `2`，桥接参数应为 `True`，硬件输出状态应为 `false`。

## 终端 4｜启动力补偿节点

启动时只读核对控制器的工具偏移和负载，运行时检查工具名称和 UDP 坐标编号。节点对控制器外力扣除经验证的空载零偏并滤波，输出 `link6` 六维力。首次测试使用独立基线文件，重启可复用同一路外力的基线。更换工具或台架安装姿态后，创建新标定目录。

```bash
mkdir -p "$HOME/rm_ws_tracking_logs"
CAL_RUN="$(mktemp -d "$HOME/rm_ws_tracking_logs/rml63_cal_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
printf '标定目录  %s\n' "$CAL_RUN"
ros2 launch rm_contact_force_control rml63_link6_contact.launch.py \
  baseline_file:="$CAL_RUN/link6_external_baseline.json"
```

## 终端 3｜多姿态空载验证

桥保持锁止。现场操作员用已验收的示教方式移动到静止、无接触的姿态，围绕至少两个不同方向倾斜。每次采样完成再换姿态。

```bash
status_force() {
  timeout 5s ros2 topic echo /rm_contact_force/status --once
}

ros2 service call /rm_contact_force/payload_reset std_srvs/srv/Trigger '{}'
ros2 service call /rm_contact_force/payload_capture std_srvs/srv/Trigger '{}'
status_force
```

第二条命令和状态检查在至少 **6 个**不同训练姿态各执行一次。选取能覆盖接触测试中预计使用的末端方向的姿态，并覆盖两个以上不同转轴。只在看到 `training pose accepted` 后继续。完成训练后执行固定零偏拟合：

```bash
ros2 service call /rm_contact_force/payload_fit std_srvs/srv/Trigger '{}'
status_force
```

再取 **2 个**独立、静止、无接触的验证姿态，各运行一次 `payload_validate`，等 `validation pose accepted`。

```bash
ros2 service call /rm_contact_force/payload_validate std_srvs/srv/Trigger '{}'
status_force
```

两次验证都通过后再应用。默认每个训练和验证姿态的残差限值为 `2.0 N` 和 `0.20 N·m`。如果空载残差仍随姿态变化而超限，检查传感器轴向、静止条件和试件接触状态。确认这些条件无误后，回到有载补偿流程验证是否需要拟合姿态相关的重力项。应用后再次检查测试范围内的无接触残差和输出坐标系。再次 `tare`、重置或开始采样会撤销已应用的空载基线就绪状态。

```bash
ros2 service call /rm_contact_force/payload_apply std_srvs/srv/Trigger '{}'
status_force
timeout 5s ros2 topic echo /rm_contact_force/filtered_wrench --once
```

放行观察项为 `unloaded_baseline_validated=True`、`compensation_validated=True`、诊断 `level=0`、补偿输出 `frame_id: link6`，且已实际收到新鲜力反馈。空载模式下 `payload_identified=False` 是预期状态。空载基线只经静态姿态验证，机器人加速或基座运动导致的惯性力需要独立验证。

## 终端 5｜录包

开始前保持硬件锁止。录制诊断话题以保留唯一的真实 CANFD 指令订阅者。

```bash
ROOT="$HOME/rm_ws_tracking_logs"
mkdir -p "$ROOT"
RUN="$(mktemp -d "$ROOT/rml63_contact_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
printf '本轮录包目录  %s\n' "$RUN"
cat > "$RUN/qos.yaml" <<'YAML'
/rm_teleop/hardware_enabled:
  history: keep_last
  depth: 10
  reliability: reliable
  durability: transient_local
YAML

ros2 interface show rm_ros_interfaces/msg/Sixforce >/dev/null &&
ros2 bag record -s sqlite3 -o "$RUN/bag" \
  --qos-profile-overrides-path "$RUN/qos.yaml" \
  /joint_states /tf /tf_static /rm_teleop/master/target \
  /rm_driver/udp_six_force /rm_driver/udp_six_zero_force /rm_driver/udp_arm_coordinate \
  /rm_contact_force/filtered_wrench /rm_contact_force/status \
  /rm_teleop/hardware_enabled /rm_teleop/status /rm_teleop/canfd_reference_state \
  /rm_driver/udp_joint_en_flag /rm_driver/udp_joint_error_code /rm_driver/udp_rm_err \
  /rm_driver/move_stop_cmd /rosout
```

## 终端 3｜接触判断与补偿测试

```bash
ros2 topic info /rm_driver/movej_canfd_cmd -v
timeout 5s ros2 topic echo --once /rm_driver/udp_joint_en_flag
timeout 5s ros2 topic echo --once /rm_driver/udp_joint_error_code
timeout 5s ros2 topic echo --once /rm_driver/udp_rm_err
status_force
ros2 service call /rm_teleop/set_master_enabled std_srvs/srv/SetBool '{data: true}'
```

核对 CANFD 一发一收、关节使能和错误反馈，以及虚拟主臂与真机姿态吻合。确认无接触基线已通过后，再由现场操作员分开执行解锁。

```bash
ros2 service call /rm_teleop/set_hardware_enabled std_srvs/srv/SetBool '{data: true}'
```

从无接触开始，以小幅、低速向固定的合适试件靠近。先验收接触和释放，再分场景考察轴向、侧向及斜向的切向保留、限压和卸载。观察到不预期运动时立即使用物理急停。当前参数是 **5 N 持续 100 ms 确认接触，≤1 N 持续 40 ms 确认释放，8 N 起限压，15 N 触发 1 mm 退让**。主动退让后，持续满足释放条件并且主臂目标退到卸载侧才恢复跟随。30 N 或 7 N·m 停止门限仅做离线注入验收。

```bash
ros2 service call /rm_teleop/set_hardware_enabled std_srvs/srv/SetBool '{data: false}'
ros2 service call /rm_teleop/set_master_enabled std_srvs/srv/SetBool '{data: false}'
timeout 5s ros2 topic echo /rm_teleop/hardware_enabled std_msgs/msg/Bool \
  --once --qos-durability transient_local --qos-reliability reliable
```

## 终端 5｜出图

确认真机锁止后按 `Ctrl+C` 停止录包，再执行：

```bash
SCRIPTS="$HOME/rm_ws/src/ros2_rm_robot/rm_master_slave_teleop/scripts"
ros2 bag info "$RUN/bag"
/usr/bin/python3 -B "$SCRIPTS/plot_contact_force_bag.py" "$RUN/bag" --limits 5 8 15 30 7
printf '结果图  %s\n' "$RUN/contact_force_timeline.png"
```

图上同时核对原始与补偿后力、力矩、硬件使能、接触确认与释放、停止和退让事件。实际退让的方向和 1 mm 位移还需由 `/joint_states` 和同一份 RML63 III-6FB URDF 做正运动学复核。
