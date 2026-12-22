# RML63-6FB 接触导纳

从 FA 的 `ft_control` 提取 M-D-K 更新与状态限幅，适配 RML63 CANFD 位置透传。导纳使用补偿后的 `link6` 合力，桥将其旋转到 `base_link`，每次超阈值锁定实测反力方向。C++ 内核与 ROS、MuJoCo 解耦，真机桥按 200 Hz 更新，和当前六维力 UDP 周期一致。

- 合力超过 15 N 时，积分虚拟质量、阻尼和刚度方程生成退让，约束速度与加速度。
- 降到 15 N 以下时，同一个 Ruckig 实例从已有的位置、速度、加速度恢复主臂跟踪。8–15 N 的原有压入限制仍生效，回到超阈值状态时可再次退让。
- 可用 `canfd_contact_admittance_release_n: 8.0` 配置迟滞，期望力 `canfd_contact_admittance_desired_force_n` 默认取退出阈值。仍由 15 N 触发退让，已触发时 8–15 N 仍会继续卸载。低于 8 N 即交回 Ruckig，恢复跟踪当前主臂目标。未设置这些参数时沿用原来的退出条件。
- 一次接触按实测反力锁定行程方向。参考与实测都检查 20 cm 退让、1 cm 压入边界，并在硬边界前留出制动余量。保留超力、超力矩、断流、关节限位、自碰撞和跟踪误差停机。

## MuJoCo 验收

先加载 ROS Humble 和工作区依赖，再在独立目录构建。把 `MUJOCO_ROOT` 设为 MuJoCo C 库所在目录，也可使用包含 C 头文件和共享库的 pip 安装目录。

```bash
source /opt/ros/humble/setup.bash
source /home/likunwei/rm_ws/install/setup.bash
cd /home/likunwei/rm_ws
SIM_RUN="$(mktemp -d "$HOME/rm_ws_tracking_logs/rml63_mujoco_admittance.XXXXXX")"
MUJOCO_ROOT="$HOME/.local/lib/python3.10/site-packages/mujoco"

colcon --log-base "$SIM_RUN/log" build --packages-select rm_contact_admittance rm_master_slave_teleop \
  --allow-overriding rm_contact_admittance rm_master_slave_teleop \
  --build-base "$SIM_RUN/build" --install-base "$SIM_RUN/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DMUJOCO_ROOT:PATH="$MUJOCO_ROOT"

src/rm_contact_admittance/scripts/run_mujoco_validation.sh "$SIM_RUN/install" "$SIM_RUN/results"
```

测试在仅本机可见的 196–198 沙盒域分别运行。C++ 测试端加载 RML63 6FB 的关节和惯性模型，MuJoCo 以 1 kHz 计算动力学，以 200 Hz 向生产桥反馈。持力和压入用受控外力，回退与跟踪切换用由实测仿真末端位移决定外力的柔顺试件模型。桥的 MoveIt 自碰撞检查继续使用完整 URDF。结果记录参考与实测位移、外力、停止事件和参考关节 jerk。

在桌面终端运行下面的命令可打开 MuJoCo 窗口。图形窗口使用 RML63III-6FB 的原厂网格，橙色箭头显示法兰受力。左键旋转，右键平移，滚轮缩放。测试完成后窗口保留最后一帧，按 Esc 或关闭窗口退出。

~~~bash
src/rm_contact_admittance/scripts/run_mujoco_validation.sh "$SIM_RUN/install" "$SIM_RUN/viewer" --gui wall
~~~

将 wall 换为 retreat 或 approach 可观察另外两个用例。wall_15_8 使用 15 N 触发、8 N 期望和退出阈值，并在主臂目标保持固定时让试件撤出，验证仅凭降力即可恢复跟踪。图形构建依赖 GLFW 开发包。

## 实机软件接入

实机包不需要 MuJoCo。默认启动继续沿用原接触控制。连接机械臂专用网口、启动驱动和 `rml63_link6_contact.launch.py` 并加载已验证空载基线后，使用以下命令加载导纳配置并做锁止检查。

```bash
source /opt/ros/humble/setup.bash
source /home/likunwei/rm_ws/install/setup.bash
TELEOP_SHARE="$(ros2 pkg prefix --share rm_master_slave_teleop)"
ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py \
  robot_model:=rml63_iii_6fb output_mode:=canfd_stream \
  bridge_config:="$TELEOP_SHARE/config/rml63_iii_admittance.yaml" \
  start_master:=true start_rviz:=true canfd_abg_enabled:=false \
  allow_hardware_output:=false
```

仿真结论以所用姿态、受力方向和模拟伺服为准。真机动作验收需重新核对工作区、力反馈和急停。
