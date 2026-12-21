# RM 六维力反馈与负载辨识

本包为主从遥操作提供补偿后的六维力。接触确认、实际反力方向估计和运动限力由 [CANFD 桥](../ros2_rm_robot/rm_master_slave_teleop/README_CANFD_CN.md#14-任意方向接触限力)统一处理。

## 一帧六维力的处理

1. [read_wrench()](rm_contact_force_control/node.py#L194) 从 `Sixforce` 或 `WrenchStamped` 接收 `[Fx, Fy, Fz, Mx, My, Mz]`。`Sixforce` 使用本机接收时间和最新有效 TF，带时间戳的输入按采样时刻查 TF。
2. 对有负载模型的输入，用当前姿态把重力旋转到传感器系，扣除负载重力 `m·g` 和绕传感器原点的重力矩 `c×(m·g)`。静态辨识期间，另行记录补偿前的六维力和姿态。
3. [WrenchProcessor.step()](rm_contact_force_control/core.py#L68) 检查原始单轴上限，扣除传感器零偏，将测量值旋转到控制系，再检查合力和合力矩并做 `15 Hz` 低通滤波。默认单轴与合量门限数值均为 `200 N` 和 `7 N·m`，任务停止门限另在 CANFD 桥配置。
4. 计算完成后逐帧发布 `/rm_contact_force/filtered_wrench`，表达坐标系和力矩参考点均由 `control_frame` 决定。CANFD 限力配置使用 `Link6`。状态话题 `/rm_contact_force/status` 按 `100 Hz` 发布。

## 只读台架检查

已有标定的 RM65 按[固定基座、安装倾角未知](#固定基座安装倾角未知)的启动命令加载实际标定文件。状态中的 `free` 表示测力处理器已完成校准，CANFD 桥独立记录接触确认与释放状态。

```bash
ros2 topic echo /rm_contact_force/status --once \
  | grep -E -A 1 'key: (phase|fault|payload_identified|filtered_force_norm_n)$'
ros2 topic hz /rm_driver/udp_six_force
ros2 topic hz /rm_contact_force/filtered_wrench
```

有原始反馈但没有滤波输出时，先查看 `phase` 与 `fault`。手工置零用于在静止、无接触的状态下重新估算零偏。使用已保存的负载标定时，节点会自动加载文件中的零偏。

```bash
ros2 service call /rm_contact_force/tare std_srvs/srv/Trigger '{}'
```

## 多姿态静态负载辨识

固定基座、使用当前工具和负载。每个采样姿态均应保持静止、与外物无接触。配置好传感器坐标系和重力参考系之间的 TF，重力参考系的负 Z 方向应与重力一致。若基座水平，可在台架使用 `base_link`。只有确认传感器坐标系的原点和三轴都与 `Link6` 一致时，才把 `sensor_frame` 配成 `Link6`。否则发布正确的传感器外参 TF。变姿态时应持续发布 TF；只有绕重力方向转动无法提供新的辨识信息。

当前算法联合拟合工具质量 `m`、重心 `c` 和传感器六维零偏 `b`。每个静止姿态把已知重力变换到传感器系，拟合 `F = m g + b_f` 和 `M = (m c) × g + b_m`。每个姿态先求平均，拒绝采样过程中明显的旋转、平移或力波动；方向太相似或只在一个平面变化时拒绝拟合。

固定基座示例。这里假设驱动已启动、已发布真实关节反馈，且 `Link6` 的原点与三轴已确认与传感器一致：

```bash
cd /home/likunwei/rm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rm_description rm_65_6fb_display.launch.py \
  use_rviz:=false use_joint_state_publisher_gui:=false
```

在另一个已加载环境的终端启动节点。这里以当前用户目录下的 JSON 保存标定，第一次运行可以没有该文件。更换负载、传感器、坐标系、数据源或单位后应重新辨识。若有旧文件且负载已经改变，指定新文件名。

```bash
ros2 run rm_contact_force_control contact_force_node --ros-args \
  --params-file "$(ros2 pkg prefix --share rm_contact_force_control)/config/contact_force.yaml" \
  -p sensor_frame:=Link6 -p control_frame:=Link6 -p gravity_frame:=base_link \
  -p payload_file:="$HOME/rm65_payload.json"
```

在已加载环境的第三个终端执行。辨识服务只采样，改变姿态由操作员通过现有运动流程完成。仅在姿态停稳后触发采样。

1. 调用 `payload_reset` 开始新一轮采样。每摆好一个静止姿态调用一次 `payload_capture`，等 `status` 中出现 `training pose accepted` 后再换姿态。至少六个重力方向明显不同的姿态，尽量绕两个不同方向倾斜，避免只绕竖直轴转动。
2. 调用 `payload_fit`，检查估计质量、重心与零偏。若方向不足、训练残差太大或质量非正，检查姿态覆盖、传感器方向、单位以及是否存在接触。
3. 另取两个远离训练姿态的静止姿态，每个调用一次 `payload_validate`，等状态确认通过再换下一个。训练和验证的逐姿态残差上限默认为 `2.0 N` 和 `0.20 N·m`，可根据传感器和任务调整配置。
4. 两次验证通过后调用 `payload_apply`。拟合参数立即用于重力和零偏补偿。提供 `payload_file` 时会原子写入 JSON，并保存训练与验证样本，重启可自动加载。应用后无需再置零。在工作范围内多试几个无接触姿态，看 `filtered_wrench` 残差。

```bash
ros2 service call /rm_contact_force/payload_reset std_srvs/srv/Trigger '{}'
ros2 service call /rm_contact_force/payload_capture std_srvs/srv/Trigger '{}'
ros2 topic echo /rm_contact_force/status --once

ros2 service call /rm_contact_force/payload_fit std_srvs/srv/Trigger '{}'
ros2 service call /rm_contact_force/payload_validate std_srvs/srv/Trigger '{}'
ros2 service call /rm_contact_force/payload_apply std_srvs/srv/Trigger '{}'
ros2 topic echo /rm_contact_force/filtered_wrench --once
```

`payload_capture` 和 `payload_validate` 的服务返回仅表示开始采样，采样是否通过以状态为准。此处辨识的是静态重力与零偏，对大幅加减速、基座加速度和工具振动还需要单独建模。

### 固定基座，安装倾角未知

启动时加上 `estimate_base_gravity:=true`，把 `gravity_frame` 设为固定基座坐标系。该模式以基座坐标表达辨识出的重力向量，允许基座倾斜。TF 需要提供从基座到实际六维力传感器坐标系的变换。

```bash
ros2 run rm_contact_force_control contact_force_node --ros-args \
  --params-file "$(ros2 pkg prefix --share rm_contact_force_control)/config/contact_force.yaml" \
  -p estimate_base_gravity:=true -p gravity_frame:=base_link \
  -p sensor_frame:=Link6 -p control_frame:=Link6 \
  -p payload_file:="$HOME/rm65_payload_fixed_base.json"
```

示例假设已核实传感器的原点与三轴和 `Link6` 一致。按上面的服务顺序采集训练姿态和独立验证姿态。各姿态需静止、无接触，围绕至少两个不同方向转动传感器，让求解器区分基座重力与传感器零偏。

拟合先用三轴力和 TF 求解基座系中的负载重力向量及力零偏。以重力向量模长除以重力加速度得到质量，再由力矩拟合重心与力矩零偏。诊断字段 `payload_gravity_in_reference_m_s2` 给出估计重力在 `gravity_frame` 中的三个分量，`payload_base_tilt_deg` 为该向量与基座负 Z 方向的夹角。应用前用对应的 `payload_fit_*` 字段查看拟合结果。

两个独立姿态验证通过后应用标定。文件同时保存重力向量和负载参数，实时补偿用 TF 将该重力向量旋转到传感器坐标系。基座安装方向变化后须重新辨识。已知重力参考系的原模式仍用 `estimate_base_gravity:=false` 和原标定文件。
