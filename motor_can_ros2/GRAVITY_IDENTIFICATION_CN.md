# 主臂重力比例离线辨识

目标是估算当前装配下各关节的 gravity_joint_scales。模型、零位、方向和全局比例固定。电机反馈含摩擦、负载及电流换算误差，不能从中独立求出各连杆质量和质心。工具不会写入控制参数。

## 被动采集

在本机把脚本复制到地面端，独立于已编译的控制程序。

```bash
cd ~/ws_master_arm/src/motor_can_ros2
scp scripts/record_gravity.sh cat@192.168.1.243:/home/cat/teleop_master_ws/
```

仅在地面台架单独采集，从臂保持锁定。确认独立防坠可用，支撑在测量时不得承载。保持装配不变，使用已有且验证过的位置保持流程。避免关节限位、抵靠、人工持续施力、长时间大力矩保持及过热。若位置保持无法独立稳定，终止采样。脚本只监听 CAN 和保存配置，不启动驱动或改变控制模式。

地面端已有驱动运行时执行下列命令，结束按 Ctrl+C。训练和验证分别录制，第二次将 train 换为 validation。

```bash
cd /home/cat/teleop_master_ws
source setup_teleop_master.bash
bash record_gravity.sh train
```

建议训练 12–16 种构型，独立验证 4–6 种。J2、J3 分别变化并组合，使理论重力矩覆盖正负方向。尽量从相反方向到达同一姿态，减小静摩擦偏差。每个构型稳定后记录约 3 秒。仅使用无外力的记录，脚本无法自动判断是否有人托住。先检查运行参数和 CAN 丢帧记录。

## 本机分析

仅将同一装配、同一标定的两批数据放入此次新建目录。以下示例假定板上只有本轮 gravity_train 和 gravity_validation 目录。

```bash
cd ~/ws_master_arm/src/motor_can_ros2
source /opt/ros/humble/setup.bash
RUN="$(mktemp -d "$HOME/ws_master_arm/gravity_fit_XXXXXX")"
rsync -a 'cat@192.168.1.243:/home/cat/teleop_master_ws/recordings/gravity_train_*' 'cat@192.168.1.243:/home/cat/teleop_master_ws/recordings/gravity_validation_*' "$RUN/"
TRAIN=("$RUN"/gravity_train_*)
/usr/bin/python3 scripts/identify_gravity.py "${TRAIN[@]}" \
  --validation "$RUN"/gravity_validation_* \
  --urdf ../rm_ground_master_description/urdf/ground_master.urdf \
  --config "${TRAIN[0]}/motor_config.yaml" --out "$RUN/report"
```

按 1 秒窗口检查 6 路 RS00 指令与反馈，要求 Kp 非零、目标稳定、无前馈、转速和位置变化小、温度低于 65°C。故障后截断。windows.csv 中时间相对于 CAN 日志首帧。按最大轴差小于 0.05 rad 聚类，每个构型等权。至少 8 个训练构型和 3 个独立验证构型，且每轴训练力矩须覆盖 ±0.2 N·m。采用带截距的稳健线性回归，验证时只应用比例，检查留一稳定性及误差改善。筛选阈值为工程初值。只有 offline_candidate 才提供候选比例，仍需独立实机验证。J1 绕竖直轴时没有足够重力激励，J6 可能同样不足。

## 地面 RK3588 本地辨识

在同一个 Bash 终端运行，两个采集命令分开执行，完成一组后用 Ctrl+C 结束该次采集。只在已确认位置保持和运动区域安全时采集。脚本本身不控制电机。

```bash
cd /home/cat/teleop_master_ws
source setup_teleop_master.bash
S="$PWD/src/motor_can_ros2/scripts"
mkdir -p recordings
export GRAVITY_RECORD_ROOT="$(mktemp -d "$PWD/recordings/fit_XXXXXX")"
echo "$GRAVITY_RECORD_ROOT"
bash "$S/record_gravity.sh" train
```

```bash
bash "$S/record_gravity.sh" validation
```

```bash
R="$GRAVITY_RECORD_ROOT"
T=("$R"/gravity_train_*)
bash "$S/fit_gravity.sh" "${T[@]}" --validation "$R"/gravity_validation_* \
  --urdf "${T[0]}/ground_master.urdf" --config "${T[0]}/motor_config.yaml" --out "$R/report"
```

独立入口只为分析进程补充板卡 .deps 的 Pinocchio Python 路径。每轮新建目录，禁止将不同轮次的采集混用。检查 result.json 和 windows.csv，任何候选值均不自动回写。

## 联合辨识基座重力方向与六轴比例

使用 test/gravity_poses.csv 的 ROS 目标角（rad），不叠加 J6 的模型零偏。T1～T16 和 V1～V5 分别保存在训练与验证目录。每组从零位出发、按编号顺序、完成后回零。仅作规划参考，模型筛查没有覆盖台架、线缆、实际跟踪误差或障碍物。脚本不会发送位置指令。两组数据分开录制，保持相同安装方式、相同工具，静态保持时不接触外物。

在前述地面 RK3588 本地辨识命令中增加 --estimate-tilt，输出到新目录。

```bash
R="${GRAVITY_RECORD_ROOT:?请设置本轮采集目录}"
T=("$R"/gravity_train_*)
bash "$S/fit_gravity.sh" "${T[@]}" --validation "$R"/gravity_validation_* \
  --estimate-tilt --urdf "${T[0]}/ground_master.urdf" \
  --config "${T[0]}/motor_config.yaml" --out "$R/tilt_report"
```

基座方向至少需要 12 个训练和 4 个独立验证构型，J1 跨度分别至少 1.0 和 0.5 rad。由 J2/J3 强信号联合估计两维倾斜分量、各自增益和常值偏差，重力模长固定 9.80665。仅适用于接近 -Z、倾斜不超过 10 度的固定基座。无法分辨绕重力方向的偏航，零偏、摩擦与模型误差也可能影响估计。逐一移除训练姿态后方向变化超过 0.75 度，或独立验证改善不足 5% 和 0.01 Nm 中的较大者，保留原方向。六轴再逐个检查激励与比例。windows.csv 始终使用原方向。

请先检查 gravity_direction.status。仅当它与 combined_validation.status 均为 offline_candidate 时，才考虑整套候选。组合验证比较原始参数和完整候选配置，任一轴 RMSE 上升超过 0.02 Nm 或整体未改善则拒绝。单轴 old_rmse_Nm 对应所选重力方向下的旧系数。没有独立激励的轴保留当前比例。各阈值为离线筛查初值，未提供物理安全保证。
