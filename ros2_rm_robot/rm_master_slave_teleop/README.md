# RM65-6F 主从遥操作

这是一个面向 ROS 2 Humble 和睿尔曼 RM65-6F/6FI 的关节空间主从遥操作包。
它使用 RViz 中的 RM65-6FB 虚拟模型作为主臂，以真实机械臂作为从臂，支持以下两种输出后端：

- `trajectory_action`：通过 `FollowJointTrajectory` 串行发送完整轨迹；
- `canfd_stream`：用 `rm_ruckig_otg` 在线生成受速度、加速度和 jerk 约束的参考，以配置的 200 Hz 向 `/rm_driver/movej_canfd_cmd` 发送关节位置点。

## 主要功能

- RViz 六关节黄色交互圆环；
- 启用主臂时自动同步真实关节反馈；
- 启动许可和运行时服务两级硬件互锁；
- 关节限位、速度、加速度和主从跟踪误差约束；
- 关节使能、控制器错误、反馈新鲜度和 SRDF 自碰撞检查；
- 安全跳闸后撤销硬件输出并请求停止；
- 默认 `dry_run`，不允许输出真实运动命令。

## 文档

- [功能包接口与安全边界](README_CN.md)
- [完整代码走读](README_CODE_WALKTHROUGH_CN.md)
- [RM65-6F CANFD 透传主从遥操作完整方案](README_CANFD_CN.md)
- [RML63 III 台架适配与验收](README_RML63_III_CN.md)

## 构建

本包依赖睿尔曼 `ros2_rm_robot` 中的 `rm_description`、`rm_65_config` 和
`rm_ros_interfaces`，以及同一工作空间中独立的 `rm_ruckig_otg` 功能包。构建需要 ROS Humble 的
`ruckig`（Ubuntu 包 `ros-humble-ruckig`）。两个本地功能包都应位于工作空间的 `src` 下：

```bash
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.bash
cd /path/to/your/ros2_ws

colcon build \
  --packages-select rm_ros_interfaces rm_ruckig_otg rm_master_slave_teleop \
  --symlink-install
```

## 默认安全启动

```bash
source /opt/ros/humble/setup.bash
source /path/to/your/ros2_ws/install/setup.bash

ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py
```

默认配置为：

```text
output_mode=dry_run
allow_hardware_output=false
```

该模式不能解除硬件输出锁。真实 CANFD 测试前必须阅读
[CANFD 操作文档](README_CANFD_CN.md)，完成独占发布者、反馈频率、关节使能和错误状态检查。

## 测试

```bash
colcon test --packages-select rm_ruckig_otg rm_master_slave_teleop
colcon test-result --verbose
```

## 安全说明

软件自碰撞检查不包含桌面、墙体、人员和线缆等环境障碍物；六维力保护默认关闭。
任何真机测试都必须保证工作空间无人、物理急停可立即触达，并由现场操作员负责最终安全。
