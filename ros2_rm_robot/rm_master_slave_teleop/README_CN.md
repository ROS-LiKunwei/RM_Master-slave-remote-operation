# RM65 RViz 主从遥操作

本包把 RViz 中的 RM65-6FB 副本作为关节空间主臂，把真实 RM65 作为从臂。所有节点
默认关闭，`dry_run` 模式不允许使能任何硬件输出。

## 接口

- `/rm_teleop/set_master_enabled`：显示或隐藏六个 RViz 关节圆环；使能时先同步真实反馈。
- `/rm_teleop/master/target`：RViz 主臂以 50 Hz 发布的六关节目标心跳。
- `/rm_teleop/debug_trajectory`：离线生成的完整轨迹，不连接机械臂。
- `/rm_teleop/debug_joint_command`：CANFD 模式的限速单周期参考。
- `/rm_teleop/set_hardware_enabled`：第二硬件互锁；只有非 dry-run 且启动参数允许时才成功。
- `/rm_teleop/status`、`/rm_teleop/hardware_enabled`：锁止原因及实际使能状态。

## 安全边界

硬件输出需要同时满足：

1. 启动时 `output_mode` 不是 `dry_run`；
2. 启动时显式设置 `allow_hardware_output:=true`；
3. 反馈、关节使能、关节错误和控制器错误状态有效；
4. 用户随后显式调用 `/rm_teleop/set_hardware_enabled`；
5. 目标和反馈持续新鲜，目标通过关节限位和 RM65 SRDF 自碰撞检查。

任何反馈超时、目标超时、错误、未使能、跟踪误差或自碰撞都会撤销使能、取消 Action，
并向 `/rm_driver/move_stop_cmd` 发布一次停止请求。物理急停仍是最终保护。

`trajectory_action` 串行发送完整的多点 FollowJointTrajectory，上一目标完成并通过反馈到位
检查之前不会发送下一目标。`canfd_stream` 使用 Ruckig 为六轴在线规划受速度、加速度和 jerk
约束的参考，并以配置的 200 Hz 发布通过软限位和自碰撞检查的位置点。
两种模式不能同时运行，CANFD 模式运行时不得有其他节点向同一驱动话题发布运动点。
