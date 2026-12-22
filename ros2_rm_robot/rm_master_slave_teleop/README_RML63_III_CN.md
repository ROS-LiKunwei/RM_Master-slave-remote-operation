# RML63 III 台架遥操作

这台控制器通过 SDK 回读的型号为 `arm_model=4`、`force_type=3`、`robot_controller_version=3`，对应 RML63 III、一体化六维力传感器和第三代控制器。默认工具 `Arm_Tip` 和工作坐标系 `World` 的偏移均为零。当前台架使用厂商 `base_link_III` 与 `Link6_6fb` 组合，ROS 末端连杆名为小写 `link6`。以回读关节角计算的末端位置与控制器相差约 0.003 mm。

## 驱动和 RViz

在工作区构建 `rm_63_config`、`rm_description` 和 `rm_master_slave_teleop`，并加载安装环境。

```bash
cd /home/likunwei/rm_ws
export PATH="/usr/bin:$PATH"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select rm_63_config rm_description rm_master_slave_teleop
source install/setup.bash
```

台架驱动配置位于遥操作包中。预设控制器地址为 `192.168.0.18:8080`，UDP 反馈目标为本机机械臂网口 `192.168.0.99:8089`，驱动参数 `udp_cycle=5` 表示 5 ms。驱动启动会把 UDP 配置写入控制器。维护只读时，只使用控制器查询接口。

```bash
driver_cfg="$(ros2 pkg prefix --share rm_master_slave_teleop)/config/rml63_iii_driver.yaml"
ros2 launch rm_driver rm_driver.launch.py arm_type:=63_iii-6fb driver_config:="$driver_cfg"
```

另开终端并加载环境，启动虚拟主臂、真实反馈模型和 RViz。默认只生成预览轨迹，两个模型在界面中并排显示。

```bash
ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py robot_model:=rml63_iii_6fb
```

确认六轴位置、关节使能、错误码和控制话题占用后，可单独打开虚拟主臂的圆环交互。

```bash
ros2 service call /rm_teleop/set_master_enabled std_srvs/srv/SetBool '{data: true}'
```

CANFD 台架启动沿用原来的两层使能。把 `output_mode` 设成 `canfd_stream` 可验收带限力的 ROS 图，`allow_hardware_output` 默认关闭。当前型号的 J3 上下限不对称，配置采用厂商 URDF 的上下限并保留 0.03 rad 软限余量。桥、主臂和末端直线验证使用同一份机型几何。

## 离线轨迹与接触测试

六维力反馈、负载辨识和接触限力台架测试的完整命令见 [RML63 III-6FB 接触判断和力补偿验收](README_RML63_CONTACT_TEST_CN.md)。

使用台架的实测关节角规划基座负 X 方向 10 cm 往返。将下列六个参数替换为最新静止反馈，以 rad 表示。

```bash
xacro "$(ros2 pkg prefix --share rm_description)/urdf/rml_63.urdf.xacro" \
  base_type:=base_link_III link6_type:=Link6_6fb > /tmp/rml63_iii_6fb.urdf
srdf="$(ros2 pkg prefix --share rm_63_config)/config/rml_63_description.srdf"
ros2 run rm_master_slave_teleop plan_cartesian_validation \
  /tmp/rml63_iii_6fb.urdf "$srdf" \
  0.122068 0.242653 -2.722836 1.690298 -0.130708 1.272467 > /tmp/rml63_cartesian.csv
```

力控节点继续从 `/rm_driver/udp_six_force` 读取原始六维力，输出给桥的 `control_frame` 必须为 `link6`。真实传感器的轴向和原点须由现场确认，再设置 `sensor_frame` 或提供到 `link6` 的实测 TF。负载辨识请使用该台架当前工具的独立文件，按 [力控标定流程](../../rm_contact_force_control/README.md) 完成训练和独立姿态验证。

接触确认沿用 5 N 连续 100 ms，释放为不高于 1 N 连续 40 ms。8 N 起逐步限制压入，15 N 触发 1 mm 退让，达到 30 N 或 7 N·m 停止。台架实测姿态附近，保持末端姿态竖直退让 1 mm 需要约 0.033 rad 的单轴最大位移。RML63 的退让逆解预算为 0.04 rad，仍逐点检查关节软限、自碰撞以及退让过程中是否重新压入。真机复测需录制轴向、侧向及斜向接触，核对判定时间、压入位移、退让方向、峰值、释放后跟随恢复和断流锁止。飞行基座的姿态和惯性补偿需要独立验证。
