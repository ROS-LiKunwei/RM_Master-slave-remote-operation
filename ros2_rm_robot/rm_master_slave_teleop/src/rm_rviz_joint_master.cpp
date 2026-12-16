// RViz 虚拟主臂节点：
//   1. 订阅真实 RM65 的关节反馈；
//   2. 在 RViz 中为 6 个旋转关节创建黄色交互圆环；
//   3. 把用户拖动圆环得到的虚拟关节角发布给 rm_teleop_bridge。
//
// 本节点只产生“主臂目标”，从不直接发布机械臂驱动命令。真实硬件能否运动仍由
// rm_teleop_bridge 的 output_mode、allow_hardware_output、运行时硬件使能及安全检查决定。

// C++ 标准库：算法、定长数组、时间、数学函数、智能指针和容器。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

// Eigen 用四元数、旋转轴和三维向量计算 RViz 圆环拖动产生的角度增量。
#include <Eigen/Geometry>

// ROS 2 消息、服务、交互标记以及 MoveIt/URDF/SRDF 模型接口。
#include "geometry_msgs/msg/point.hpp"
#include "interactive_markers/interactive_marker_server.hpp"
#include "moveit/collision_detection/collision_common.h"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit/robot_model/revolute_joint_model.h"
#include "moveit/robot_model/robot_model.h"
#include "moveit/robot_state/robot_state.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "srdfdom/model.h"
#include "std_srvs/srv/set_bool.hpp"
#include "urdf_parser/urdf_parser.h"
#include "visualization_msgs/msg/interactive_marker.hpp"
#include "visualization_msgs/msg/interactive_marker_control.hpp"
#include "visualization_msgs/msg/interactive_marker_feedback.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace rm_master_slave_teleop
{

// final 表示禁止从该节点类继续派生；节点生命周期由 rclcpp::spin() 管理。
class RvizJointMaster final : public rclcpp::Node
{
public:
  // 构造函数负责读取参数、建立机器人模型、创建 ROS 通信实体和定时器。
  RvizJointMaster()
  // 初始化基类 rclcpp::Node，并把默认节点名设为 rm_rviz_joint_master。
  : Node("rm_rviz_joint_master")
  {
    // declare_parameter<T>(名称, 默认值) 声明并读取 ROS 参数。
    // launch 中加载的 rm65_teleop.yaml 可以覆盖这里的默认值。
    marker_frame_ = declare_parameter<std::string>("marker_frame", "master/base_link");
    // 真实从臂反馈输入，一般来自 RM 驱动的 /joint_states。
    feedback_topic_ = declare_parameter<std::string>("feedback_topic", "/joint_states");
    // 虚拟主臂关节状态：供 robot_state_publisher 发布 master/* TF。
    master_state_topic_ = declare_parameter<std::string>(
      "master_state_topic", "/rm_teleop/master/joint_states");
    // 虚拟主臂目标：由 rm_teleop_bridge 订阅和执行安全检查。
    target_topic_ = declare_parameter<std::string>(
      "target_topic", "/rm_teleop/master/target");
    // InteractiveMarkerServer 使用的命名空间，避免与其他交互标记重名。
    marker_namespace_ = declare_parameter<std::string>(
      "marker_namespace", "/rm_teleop/rviz_joint_master");
    // 目标心跳频率、反馈最大允许年龄和上报速度字段的限幅。
    command_rate_hz_ = declare_parameter<double>("command_rate", 50.0);
    feedback_timeout_s_ = declare_parameter<double>("feedback_timeout", 0.20);
    master_velocity_limit_ = declare_parameter<double>("master_velocity_limit", 0.40);

    // 关节名必须正好是 6 个；后续所有 Vector 都按相同顺序保存关节数据。
    const auto names = declare_parameter<std::vector<std::string>>(
      "joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
    // 在创建定时器或做除法之前拒绝非法参数，使节点以明确错误结束。
    if (names.size() != kJointCount || command_rate_hz_ <= 0.0 || feedback_timeout_s_ <= 0.0 ||
      master_velocity_limit_ <= 0.0)
    {
      throw std::runtime_error("invalid RViz master parameters");
    }
    std::copy(names.begin(), names.end(), joint_names_.begin());

    // URDF 描述关节、连杆和位置限位；SRDF 描述 rm_group 和允许碰撞矩阵。
    // 两者由 launch 文件以字符串参数传入，而不是在本节点内写死文件路径。
    const auto description = declare_parameter<std::string>("robot_description", "");
    const auto semantic = declare_parameter<std::string>("robot_description_semantic", "");
    const auto urdf_model = urdf::parseURDF(description);
    auto srdf_model = std::make_shared<srdf::Model>();
    // 任一模型缺失或 SRDF 无法基于该 URDF 初始化时，不能可靠做限位/碰撞检查。
    if (!urdf_model || semantic.empty() || !srdf_model->initString(*urdf_model, semantic)) {
      throw std::runtime_error("RViz master requires valid RM65 robot_description and SRDF");
    }
    // RobotModel 提供运动学拓扑；PlanningScene 在这里用于检查机器人自身碰撞。
    robot_model_ = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
    planning_scene_ = std::make_shared<planning_scene::PlanningScene>(robot_model_);
    joint_model_group_ = robot_model_->getJointModelGroup("rm_group");
    // 当前交互逻辑固定对应 RM65 六轴，因此 SRDF 组的变量数也必须为 6。
    if (!joint_model_group_ || joint_model_group_->getVariableCount() != kJointCount) {
      throw std::runtime_error("SRDF group rm_group must contain six joints");
    }

    // 缓存每个关节的 MoveIt 模型、URDF 上下限以及“标记名 -> 关节下标”映射。
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto * joint = dynamic_cast<const moveit::core::RevoluteJointModel *>(
        robot_model_->getJointModel(joint_names_[i]));
      if (!joint || !joint->getChildLinkModel()) {
        throw std::runtime_error("all configured master joints must be revolute");
      }
      revolute_joints_[i] = joint;
      const auto & bounds = joint->getVariableBounds(joint_names_[i]);
      // 如果 URDF 没有限定位置，则使用 ±2π 作为交互界面的保守后备范围。
      lower_limits_[i] = bounds.position_bounded_ ? bounds.min_position_ : -2.0 * M_PI;
      upper_limits_[i] = bounds.position_bounded_ ? bounds.max_position_ : 2.0 * M_PI;
      marker_name_to_index_[marker_name(i)] = i;
    }

    // 交互标记服务器负责向 RViz 发布 marker，并把鼠标事件回调给本节点。
    // ROS 2 版本构造函数需要显式传入节点的各个接口。
    marker_server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
      marker_namespace_, get_node_base_interface(), get_node_clock_interface(),
      get_node_logging_interface(), get_node_topics_interface(), get_node_services_interface());

    // 目标只保留最新一帧，因此深度为 1；虚拟主臂显示状态允许短队列深度 10。
    target_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      target_topic_, rclcpp::QoS(1).reliable());
    master_state_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      master_state_topic_, rclcpp::QoS(10).reliable());

    // std::bind 将成员函数和 this 绑定为订阅回调；_1 代表收到的消息参数。
    feedback_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      feedback_topic_, rclcpp::QoS(20).reliable(),
      std::bind(&RvizJointMaster::on_feedback, this, std::placeholders::_1));

    // SetBool(true/false) 显式启用/禁用 RViz 主臂，默认保持禁用。
    enable_service_ = create_service<std_srvs::srv::SetBool>(
      "/rm_teleop/set_master_enabled",
      std::bind(&RvizJointMaster::set_enabled, this, std::placeholders::_1,
      std::placeholders::_2));

    // 以 command_rate_hz_ 周期发布目标心跳。桥接器会把目标超时视为安全故障，
    // 因而不能只在鼠标变化时发布一次。
    command_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / command_rate_hz_),
      std::bind(&RvizJointMaster::publish_target_heartbeat, this));

    // 10 Hz 重发虚拟主臂关节状态，让 robot_state_publisher/RViz 持续更新显示。
    // lambda 的 [this] 捕获使其能够访问当前对象的成员。
    display_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
        if (master_initialized_) {
          publish_master_state();
        }
      });
    RCLCPP_WARN(
      get_logger(),
      "RViz RM65 joint master is ready but disabled. It never publishes robot driver commands.");
  }

private:
  // RM65 固定为 6 个关节；Vector 是所有关节量共用的定长数组类型。
  static constexpr std::size_t kJointCount = 6;
  using Vector = std::array<double, kJointCount>;

  // 一次鼠标拖动期间的参考量。RViz 回传的是 marker 姿态，需要把相邻姿态的
  // 四元数差转换成绕当前关节轴的有符号角度，再累计到 joint_angle 上。
  struct DragReference
  {
    // 上一次 POSE_UPDATE 的姿态。
    Eigen::Quaterniond last_orientation{Eigen::Quaterniond::Identity()};
    // 当前关节旋转轴，已转换到 marker_frame_/基坐标系中。
    Eigen::Vector3d axis_in_base{Eigen::Vector3d::UnitZ()};
    // MOUSE_DOWN 时的关节角。
    double joint_angle{0.0};
    // 本次拖动从按下开始累计的角度变化。
    double accumulated_delta{0.0};
    // 程序主动 reset marker 后会收到一次回传；该标志防止把它误当成人为拖动。
    bool ignore_next_pose_update{false};
  };

  // 为每个关节生成稳定且唯一的交互标记名，例如 rm_master_joint_1。
  static std::string marker_name(std::size_t index)
  {
    return "rm_master_joint_" + std::to_string(index + 1);
  }

  // 反馈只有在“至少收到过一次”且时间差未超过阈值时才有效。
  // 使用节点时钟 now()，可以兼容正常系统时钟和 use_sim_time。
  bool feedback_fresh() const
  {
    return have_feedback_ && (now() - last_feedback_time_).seconds() <= feedback_timeout_s_;
  }

  // 真实机械臂 JointState 回调：按配置的 joint_names_ 重排输入并进行完整性检查。
  void on_feedback(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    // name 与 position 必须一一对应；velocity 在这里不是必需字段。
    if (message->name.size() != message->position.size()) {
      return;
    }
    Vector position{};
    std::array<bool, kJointCount> seen{};
    // 输入消息的关节顺序不可信，因此逐个按名称查找目标数组下标。
    for (std::size_t source = 0; source < message->name.size(); ++source) {
      const auto found = std::find(joint_names_.begin(), joint_names_.end(), message->name[source]);
      // 忽略无关关节和 NaN/Inf；需要的六轴会在循环后统一检查是否齐全。
      if (found == joint_names_.end() || !std::isfinite(message->position[source])) {
        continue;
      }
      const auto index = static_cast<std::size_t>(std::distance(joint_names_.begin(), found));
      // 同一目标关节出现两次属于歧义消息，整帧拒绝。
      if (seen[index]) {
        return;
      }
      seen[index] = true;
      position[index] = message->position[source];
    }
    // 只有六个关节全部存在时才接受该反馈，避免部分数组覆盖旧状态。
    if (!std::all_of(seen.begin(), seen.end(), [](bool value) {return value;})) {
      return;
    }
    slave_position_ = position;
    have_feedback_ = true;
    last_feedback_time_ = now();
    // 尚未使能且从未初始化时，用真实从臂姿态初始化虚拟主臂，避免界面从全零跳变。
    // 初始化后不会在每帧反馈上强制覆盖用户的虚拟主臂目标。
    if (!enabled_ && !master_initialized_) {
      master_position_ = slave_position_;
      master_initialized_ = true;
      publish_master_state();
    }
  }

  // 根据当前 master_position_ 构造一份完整 MoveIt RobotState。
  moveit::core::RobotState master_state() const
  {
    moveit::core::RobotState state(robot_model_);
    // 先给模型中所有变量设置默认值，再覆盖本节点管理的六个关节。
    state.setToDefaultValues();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      state.setVariablePosition(joint_names_[i], master_position_[i]);
    }
    // 更新所有连杆的正向运动学变换，供 marker 位置和碰撞检查使用。
    state.update();
    return state;
  }

  // 只检查 SRDF/URDF 模型定义的机器人自碰撞，不包含环境障碍物碰撞。
  bool collision_free() const
  {
    auto state = master_state();
    collision_detection::CollisionRequest request;
    collision_detection::CollisionResult result;
    planning_scene_->checkSelfCollision(request, result, state);
    return !result.collision;
  }

  // 发布虚拟主臂的六轴状态，主要供 master robot_state_publisher 计算 TF。
  void publish_master_state()
  {
    sensor_msgs::msg::JointState message;
    message.header.stamp = now();
    message.name.assign(joint_names_.begin(), joint_names_.end());
    message.position.assign(master_position_.begin(), master_position_.end());
    // 该话题用于显示；这里不估算显示速度，固定填 0。
    message.velocity.assign(kJointCount, 0.0);
    master_state_publisher_->publish(message);
  }

  // 将 Eigen 四元数转换成 ROS geometry_msgs 四元数。
  static geometry_msgs::msg::Quaternion quaternion_message(const Eigen::Quaterniond & value)
  {
    geometry_msgs::msg::Quaternion result;
    result.w = value.w();
    result.x = value.x();
    result.y = value.y();
    result.z = value.z();
    return result;
  }

  // 按当前虚拟主臂姿态重新创建六个交互圆环。
  void create_markers()
  {
    // 先删除旧 marker，避免姿态改变后保留过期位置。
    marker_server_->clear();
    const auto state = master_state();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      // child link 的全局变换给出关节圆环中心位置。
      const auto transform = state.getGlobalLinkTransform(revolute_joints_[i]->getChildLinkModel());
      // URDF 中的关节轴位于关节局部坐标系；乘当前旋转矩阵后得到基坐标系方向。
      const auto axis = (transform.linear() * revolute_joints_[i]->getAxis()).normalized();
      // InteractiveMarker 的 ROTATE_AXIS 默认绕控件局部 X 轴旋转，因此构造一个
      // “X 轴 -> 真实关节轴”的四元数来对齐 RViz 的旋转控件。
      const auto axis_orientation = Eigen::Quaterniond::FromTwoVectors(
        Eigen::Vector3d::UnitX(), axis);

      // InteractiveMarker 是一个容器：包含位姿、尺寸以及一个或多个 Control。
      visualization_msgs::msg::InteractiveMarker marker;
      marker.header.frame_id = marker_frame_;
      marker.header.stamp = now();
      marker.name = marker_name(i);
      marker.description = joint_names_[i];
      // 前三轴空间较大，用稍大的交互尺寸；腕部三轴使用较小尺寸。
      marker.scale = i < 3 ? 0.18 : 0.12;
      marker.pose.position.x = transform.translation().x();
      marker.pose.position.y = transform.translation().y();
      marker.pose.position.z = transform.translation().z();
      marker.pose.orientation.w = 1.0;

      // 第一个 control 是始终可见的橙色中心球，仅作关节位置提示。
      visualization_msgs::msg::InteractiveMarkerControl center_control;
      center_control.always_visible = true;
      visualization_msgs::msg::Marker center;
      center.type = visualization_msgs::msg::Marker::SPHERE;
      center.scale.x = center.scale.y = center.scale.z = 0.025;
      center.color.r = 0.95F;
      center.color.g = 0.65F;
      center.color.b = 0.10F;
      center.color.a = 0.90F;
      center_control.markers.push_back(center);
      marker.controls.push_back(center_control);

      // 第二个 control 负责鼠标旋转交互；其局部 X 轴已经对齐到真实关节轴。
      visualization_msgs::msg::InteractiveMarkerControl rotate_control;
      rotate_control.name = "rotate_joint_" + std::to_string(i + 1);
      rotate_control.orientation = quaternion_message(axis_orientation);
      rotate_control.interaction_mode =
        visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
      rotate_control.always_visible = true;

      // LINE_STRIP 绘制可见的黄色圆环。由于旋转轴为局部 X，圆位于局部 YZ 平面。
      visualization_msgs::msg::Marker ring;
      ring.type = visualization_msgs::msg::Marker::LINE_STRIP;
      ring.pose.orientation = quaternion_message(axis_orientation);
      ring.scale.x = i < 3 ? 0.010 : 0.007;
      ring.color.r = 1.0F;
      ring.color.g = 0.72F;
      ring.color.b = 0.05F;
      ring.color.a = 1.0F;
      const double radius = marker.scale * 0.48;
      // 0..48 共 49 个点，最后一点与第一点重合，从而闭合圆环。
      for (std::size_t segment = 0; segment <= 48; ++segment) {
        const double angle = 2.0 * M_PI * static_cast<double>(segment) / 48.0;
        geometry_msgs::msg::Point point;
        point.y = radius * std::cos(angle);
        point.z = radius * std::sin(angle);
        ring.points.push_back(point);
      }
      rotate_control.markers.push_back(ring);
      marker.controls.push_back(rotate_control);

      // 注册 marker 及其反馈回调。lambda 捕获 this，并把智能指针中的消息解引用。
      marker_server_->insert(
        marker,
        [this](interactive_markers::InteractiveMarkerServer::FeedbackConstSharedPtr feedback) {
          on_marker_feedback(*feedback);
        });
      // 新 marker 的拖动参考从当前关节角和当前基坐标系关节轴开始。
      drag_references_[i] = {
        Eigen::Quaterniond::Identity(), axis, master_position_[i], 0.0, false};
    }
    // InteractiveMarkerServer 会批量缓存修改；必须 applyChanges() 才发送给 RViz。
    marker_server_->applyChanges();
  }

  // 把单个 marker 放回当前合法关节姿态。常用于触及关节限位后的界面回弹。
  void reset_marker(std::size_t index)
  {
    const auto state = master_state();
    const auto transform = state.getGlobalLinkTransform(revolute_joints_[index]->getChildLinkModel());
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.translation().x();
    pose.position.y = transform.translation().y();
    pose.position.z = transform.translation().z();
    pose.orientation.w = 1.0;
    marker_server_->setPose(marker_name(index), pose);
    marker_server_->applyChanges();

    // 同步重置拖动积分器，并忽略 RViz 因 setPose 产生的下一次姿态更新。
    auto & reference = drag_references_[index];
    reference.last_orientation = Eigen::Quaterniond::Identity();
    reference.joint_angle = master_position_[index];
    reference.accumulated_delta = 0.0;
    reference.ignore_next_pose_update = true;
  }

  // /rm_teleop/set_master_enabled 服务回调。
  // 注意：它只控制“虚拟主臂目标心跳”，不等同于桥接器的硬件输出使能。
  void set_enabled(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
  {
    // false：立即停止目标心跳、清空速度和交互标记，并尽量把显示同步回真实姿态。
    if (!request->data) {
      enabled_ = false;
      master_velocity_.fill(0.0);
      marker_server_->clear();
      marker_server_->applyChanges();
      if (have_feedback_) {
        master_position_ = slave_position_;
        master_initialized_ = true;
        publish_master_state();
      }
      response->success = true;
      response->message = "RViz master disabled; no more target heartbeats";
      return;
    }
    // true：必须先有新鲜的真实六轴反馈，保证启用瞬间从臂与虚拟主臂同姿态。
    if (!feedback_fresh()) {
      response->success = false;
      response->message = "cannot enable: real joint feedback is missing or stale";
      return;
    }
    // 没有桥接器订阅时拒绝启用，避免用户拖动一个无人消费的“假目标”。
    if (target_publisher_->get_subscription_count() == 0) {
      response->success = false;
      response->message = "cannot enable: rm_teleop_bridge target subscriber is unavailable";
      return;
    }
    // 每次启用都重新以真实从臂为起点，速度清零，然后才创建交互圆环。
    master_position_ = slave_position_;
    master_velocity_.fill(0.0);
    master_initialized_ = true;
    enabled_ = true;
    publish_master_state();
    create_markers();
    response->success = true;
    response->message = "RViz RM65 master enabled; rotate the six yellow rings";
  }

  // InteractiveMarker 反馈回调：处理按下、拖动和释放三类鼠标事件。
  void on_marker_feedback(const visualization_msgs::msg::InteractiveMarkerFeedback & feedback)
  {
    // 服务未使能时，即使收到延迟反馈也不更新目标。
    if (!enabled_) {
      return;
    }
    // 只接受本节点创建且能映射到六轴下标的 marker。
    const auto found = marker_name_to_index_.find(feedback.marker_name);
    if (found == marker_name_to_index_.end()) {
      return;
    }
    const auto index = found->second;
    Eigen::Quaterniond orientation(
      feedback.pose.orientation.w, feedback.pose.orientation.x,
      feedback.pose.orientation.y, feedback.pose.orientation.z);
    // 无效的近零四元数退化为单位旋转；正常四元数先归一化以抑制数值漂移。
    orientation = orientation.norm() < 1e-9 ?
      Eigen::Quaterniond::Identity() : orientation.normalized();
    auto & reference = drag_references_[index];

    // 按下鼠标：记录本次拖动的初始姿态和初始关节角，并清空旧速度。
    if (feedback.event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_DOWN) {
      reference.last_orientation = orientation;
      reference.joint_angle = master_position_[index];
      reference.accumulated_delta = 0.0;
      reference.ignore_next_pose_update = false;
      master_velocity_.fill(0.0);
      last_marker_time_ = now();
      return;
    }
    // 松开鼠标：停止速度，并按新的全机器人姿态重建全部 marker。
    if (feedback.event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP) {
      master_velocity_.fill(0.0);
      create_markers();
      return;
    }
    // 菜单选择等其他 InteractiveMarker 事件与关节拖动无关，直接忽略。
    if (feedback.event_type != visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE) {
      return;
    }
    // reset_marker() 主动移动 marker 后的第一次回传只用于建立新参考，不计入角度。
    if (reference.ignore_next_pose_update) {
      reference.last_orientation = orientation;
      reference.joint_angle = master_position_[index];
      reference.accumulated_delta = 0.0;
      reference.ignore_next_pose_update = false;
      last_marker_time_ = now();
      return;
    }

    // delta = 当前姿态 * 上一姿态的逆，表示两帧之间的相对旋转。
    Eigen::Quaterniond delta = orientation * reference.last_orientation.conjugate();
    delta.normalize();
    const Eigen::AngleAxisd angle_axis(delta);
    // AngleAxis 的 angle 非负；用旋转轴与目标关节轴点积的符号恢复正/负方向。
    const double increment = angle_axis.angle() *
      (angle_axis.axis().dot(reference.axis_in_base) >= 0.0 ? 1.0 : -1.0);
    reference.last_orientation = orientation;
    reference.accumulated_delta += increment;
    const auto previous = master_position_;
    const double unbounded = reference.joint_angle + reference.accumulated_delta;
    // 第一层约束：将拖动目标限制在 URDF 关节位置上下限内。
    master_position_[index] = std::clamp(unbounded, lower_limits_[index], upper_limits_[index]);
    if (master_position_[index] != unbounded) {
      // 触限时同步修正累计量，避免反向拖动时需要先“偿还”越界角度。
      reference.accumulated_delta = master_position_[index] - reference.joint_angle;
    }
    // 第二层约束：拒绝 SRDF 规则下发生自碰撞的整组虚拟关节状态。
    if (!collision_free()) {
      master_position_ = previous;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "Rejected self-colliding RM65 master target");
      create_markers();
      return;
    }
    const auto stamp = now();
    // 用相邻有效 marker 事件估算本关节速度。第一帧或异常时间间隔不估算。
    const double dt = last_marker_time_.nanoseconds() == 0 ? 0.0 :
      (stamp - last_marker_time_).seconds();
    master_velocity_.fill(0.0);
    if (dt > 1e-4 && dt < 0.25) {
      // master_velocity_limit_ 只限制 JointState.velocity 上报值；位置本身由关节限位
      // 和碰撞检查约束，真正的运动速度/加速度仍由桥接器进一步限制。
      master_velocity_[index] = std::clamp(
        (master_position_[index] - previous[index]) / dt,
        -master_velocity_limit_, master_velocity_limit_);
    }
    last_marker_time_ = stamp;
    publish_master_state();
    // 如果发生位置限幅，速度清零并把 RViz 圆环吸附回合法位置。
    if (master_position_[index] != unbounded) {
      master_velocity_[index] = 0.0;
      reset_marker(index);
    }
  }

  // command_timer_ 周期回调：启用期间持续发布目标，形成桥接器要求的目标心跳。
  void publish_target_heartbeat()
  {
    if (!enabled_) {
      return;
    }
    // 运行中真实反馈一旦超时，立即 fail closed：停止心跳并移除交互标记。
    // 桥接器随后也会因为目标/反馈超时保持或进入锁止状态。
    if (!feedback_fresh()) {
      enabled_ = false;
      marker_server_->clear();
      marker_server_->applyChanges();
      RCLCPP_ERROR(get_logger(), "Slave feedback became stale; RViz master disabled");
      return;
    }
    // 发布固定 6 轴数组：name、position、velocity 下标严格一一对应。
    sensor_msgs::msg::JointState target;
    target.header.stamp = now();
    target.name.assign(joint_names_.begin(), joint_names_.end());
    target.position.assign(master_position_.begin(), master_position_.end());
    target.velocity.assign(master_velocity_.begin(), master_velocity_.end());
    target_publisher_->publish(target);
  }

  // --------------------------- 配置参数 ---------------------------
  std::string marker_frame_;
  std::string feedback_topic_;
  std::string master_state_topic_;
  std::string target_topic_;
  std::string marker_namespace_;
  std::array<std::string, kJointCount> joint_names_{};

  // ------------------------ 模型及运行时状态 -----------------------
  // revolute_joints_ 指针由 robot_model_ 拥有；robot_model_ 生命周期覆盖整个节点。
  std::array<const moveit::core::RevoluteJointModel *, kJointCount> revolute_joints_{};
  // slave_position_：最新真实反馈；master_position_：当前虚拟主臂目标。
  Vector slave_position_{};
  Vector master_position_{};
  // 仅表示 RViz 拖动估计速度，不是直接下发给驱动的速度指令。
  Vector master_velocity_{};
  Vector lower_limits_{};
  Vector upper_limits_{};
  std::array<DragReference, kJointCount> drag_references_{};
  std::unordered_map<std::string, std::size_t> marker_name_to_index_;
  double command_rate_hz_{50.0};
  double feedback_timeout_s_{0.2};
  double master_velocity_limit_{0.4};
  bool enabled_{false};
  bool have_feedback_{false};
  bool master_initialized_{false};
  // 时间戳使用 ROS time，与节点 now() 保持同一时钟域。
  rclcpp::Time last_feedback_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_marker_time_{0, 0, RCL_ROS_TIME};

  // ----------------------- MoveIt 与 ROS 通信对象 ------------------
  moveit::core::RobotModelPtr robot_model_;
  planning_scene::PlanningScenePtr planning_scene_;
  const moveit::core::JointModelGroup * joint_model_group_{nullptr};
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> marker_server_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr target_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr master_state_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr feedback_subscription_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
  rclcpp::TimerBase::SharedPtr command_timer_;
  rclcpp::TimerBase::SharedPtr display_timer_;
};

}  // namespace rm_master_slave_teleop

// 标准 ROS 2 C++ 进程入口。
int main(int argc, char ** argv)
{
  // 解析 ROS 参数/remap 参数并初始化 rclcpp 全局状态。
  rclcpp::init(argc, argv);
  try {
    // 创建节点并进入单线程事件循环，依次处理订阅、服务和定时器回调。
    rclcpp::spin(std::make_shared<rm_master_slave_teleop::RvizJointMaster>());
  } catch (const std::exception & error) {
    // 构造阶段模型/参数校验失败或运行时抛出异常时，记录致命错误并返回非零状态。
    RCLCPP_FATAL(rclcpp::get_logger("rm_rviz_joint_master"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
