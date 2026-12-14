#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>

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

class RvizJointMaster final : public rclcpp::Node
{
public:
  RvizJointMaster()
  : Node("rm_rviz_joint_master")
  {
    marker_frame_ = declare_parameter<std::string>("marker_frame", "master/base_link");
    feedback_topic_ = declare_parameter<std::string>("feedback_topic", "/joint_states");
    master_state_topic_ = declare_parameter<std::string>(
      "master_state_topic", "/rm_teleop/master/joint_states");
    target_topic_ = declare_parameter<std::string>(
      "target_topic", "/rm_teleop/master/target");
    marker_namespace_ = declare_parameter<std::string>(
      "marker_namespace", "/rm_teleop/rviz_joint_master");
    command_rate_hz_ = declare_parameter<double>("command_rate", 50.0);
    feedback_timeout_s_ = declare_parameter<double>("feedback_timeout", 0.20);
    master_velocity_limit_ = declare_parameter<double>("master_velocity_limit", 0.40);
    const auto names = declare_parameter<std::vector<std::string>>(
      "joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
    if (names.size() != kJointCount || command_rate_hz_ <= 0.0 || feedback_timeout_s_ <= 0.0 ||
      master_velocity_limit_ <= 0.0)
    {
      throw std::runtime_error("invalid RViz master parameters");
    }
    std::copy(names.begin(), names.end(), joint_names_.begin());

    const auto description = declare_parameter<std::string>("robot_description", "");
    const auto semantic = declare_parameter<std::string>("robot_description_semantic", "");
    const auto urdf_model = urdf::parseURDF(description);
    auto srdf_model = std::make_shared<srdf::Model>();
    if (!urdf_model || semantic.empty() || !srdf_model->initString(*urdf_model, semantic)) {
      throw std::runtime_error("RViz master requires valid RM65 robot_description and SRDF");
    }
    robot_model_ = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
    planning_scene_ = std::make_shared<planning_scene::PlanningScene>(robot_model_);
    joint_model_group_ = robot_model_->getJointModelGroup("rm_group");
    if (!joint_model_group_ || joint_model_group_->getVariableCount() != kJointCount) {
      throw std::runtime_error("SRDF group rm_group must contain six joints");
    }
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto * joint = dynamic_cast<const moveit::core::RevoluteJointModel *>(
        robot_model_->getJointModel(joint_names_[i]));
      if (!joint || !joint->getChildLinkModel()) {
        throw std::runtime_error("all configured master joints must be revolute");
      }
      revolute_joints_[i] = joint;
      const auto & bounds = joint->getVariableBounds(joint_names_[i]);
      lower_limits_[i] = bounds.position_bounded_ ? bounds.min_position_ : -2.0 * M_PI;
      upper_limits_[i] = bounds.position_bounded_ ? bounds.max_position_ : 2.0 * M_PI;
      marker_name_to_index_[marker_name(i)] = i;
    }

    marker_server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
      marker_namespace_, get_node_base_interface(), get_node_clock_interface(),
      get_node_logging_interface(), get_node_topics_interface(), get_node_services_interface());
    target_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      target_topic_, rclcpp::QoS(1).reliable());
    master_state_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      master_state_topic_, rclcpp::QoS(10).reliable());
    feedback_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      feedback_topic_, rclcpp::QoS(20).reliable(),
      std::bind(&RvizJointMaster::on_feedback, this, std::placeholders::_1));
    enable_service_ = create_service<std_srvs::srv::SetBool>(
      "/rm_teleop/set_master_enabled",
      std::bind(&RvizJointMaster::set_enabled, this, std::placeholders::_1,
      std::placeholders::_2));
    command_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / command_rate_hz_),
      std::bind(&RvizJointMaster::publish_target_heartbeat, this));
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
  static constexpr std::size_t kJointCount = 6;
  using Vector = std::array<double, kJointCount>;

  struct DragReference
  {
    Eigen::Quaterniond last_orientation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d axis_in_base{Eigen::Vector3d::UnitZ()};
    double joint_angle{0.0};
    double accumulated_delta{0.0};
    bool ignore_next_pose_update{false};
  };

  static std::string marker_name(std::size_t index)
  {
    return "rm_master_joint_" + std::to_string(index + 1);
  }

  bool feedback_fresh() const
  {
    return have_feedback_ && (now() - last_feedback_time_).seconds() <= feedback_timeout_s_;
  }

  void on_feedback(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    if (message->name.size() != message->position.size()) {
      return;
    }
    Vector position{};
    std::array<bool, kJointCount> seen{};
    for (std::size_t source = 0; source < message->name.size(); ++source) {
      const auto found = std::find(joint_names_.begin(), joint_names_.end(), message->name[source]);
      if (found == joint_names_.end() || !std::isfinite(message->position[source])) {
        continue;
      }
      const auto index = static_cast<std::size_t>(std::distance(joint_names_.begin(), found));
      if (seen[index]) {
        return;
      }
      seen[index] = true;
      position[index] = message->position[source];
    }
    if (!std::all_of(seen.begin(), seen.end(), [](bool value) {return value;})) {
      return;
    }
    slave_position_ = position;
    have_feedback_ = true;
    last_feedback_time_ = now();
    if (!enabled_ && !master_initialized_) {
      master_position_ = slave_position_;
      master_initialized_ = true;
      publish_master_state();
    }
  }

  moveit::core::RobotState master_state() const
  {
    moveit::core::RobotState state(robot_model_);
    state.setToDefaultValues();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      state.setVariablePosition(joint_names_[i], master_position_[i]);
    }
    state.update();
    return state;
  }

  bool collision_free() const
  {
    auto state = master_state();
    collision_detection::CollisionRequest request;
    collision_detection::CollisionResult result;
    planning_scene_->checkSelfCollision(request, result, state);
    return !result.collision;
  }

  void publish_master_state()
  {
    sensor_msgs::msg::JointState message;
    message.header.stamp = now();
    message.name.assign(joint_names_.begin(), joint_names_.end());
    message.position.assign(master_position_.begin(), master_position_.end());
    message.velocity.assign(kJointCount, 0.0);
    master_state_publisher_->publish(message);
  }

  static geometry_msgs::msg::Quaternion quaternion_message(const Eigen::Quaterniond & value)
  {
    geometry_msgs::msg::Quaternion result;
    result.w = value.w();
    result.x = value.x();
    result.y = value.y();
    result.z = value.z();
    return result;
  }

  void create_markers()
  {
    marker_server_->clear();
    const auto state = master_state();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto transform = state.getGlobalLinkTransform(revolute_joints_[i]->getChildLinkModel());
      const auto axis = (transform.linear() * revolute_joints_[i]->getAxis()).normalized();
      const auto axis_orientation = Eigen::Quaterniond::FromTwoVectors(
        Eigen::Vector3d::UnitX(), axis);

      visualization_msgs::msg::InteractiveMarker marker;
      marker.header.frame_id = marker_frame_;
      marker.header.stamp = now();
      marker.name = marker_name(i);
      marker.description = joint_names_[i];
      marker.scale = i < 3 ? 0.18 : 0.12;
      marker.pose.position.x = transform.translation().x();
      marker.pose.position.y = transform.translation().y();
      marker.pose.position.z = transform.translation().z();
      marker.pose.orientation.w = 1.0;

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

      visualization_msgs::msg::InteractiveMarkerControl rotate_control;
      rotate_control.name = "rotate_joint_" + std::to_string(i + 1);
      rotate_control.orientation = quaternion_message(axis_orientation);
      rotate_control.interaction_mode =
        visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
      rotate_control.always_visible = true;
      visualization_msgs::msg::Marker ring;
      ring.type = visualization_msgs::msg::Marker::LINE_STRIP;
      ring.pose.orientation = quaternion_message(axis_orientation);
      ring.scale.x = i < 3 ? 0.010 : 0.007;
      ring.color.r = 1.0F;
      ring.color.g = 0.72F;
      ring.color.b = 0.05F;
      ring.color.a = 1.0F;
      const double radius = marker.scale * 0.48;
      for (std::size_t segment = 0; segment <= 48; ++segment) {
        const double angle = 2.0 * M_PI * static_cast<double>(segment) / 48.0;
        geometry_msgs::msg::Point point;
        point.y = radius * std::cos(angle);
        point.z = radius * std::sin(angle);
        ring.points.push_back(point);
      }
      rotate_control.markers.push_back(ring);
      marker.controls.push_back(rotate_control);
      marker_server_->insert(
        marker,
        [this](interactive_markers::InteractiveMarkerServer::FeedbackConstSharedPtr feedback) {
          on_marker_feedback(*feedback);
        });
      drag_references_[i] = {
        Eigen::Quaterniond::Identity(), axis, master_position_[i], 0.0, false};
    }
    marker_server_->applyChanges();
  }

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
    auto & reference = drag_references_[index];
    reference.last_orientation = Eigen::Quaterniond::Identity();
    reference.joint_angle = master_position_[index];
    reference.accumulated_delta = 0.0;
    reference.ignore_next_pose_update = true;
  }

  void set_enabled(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
  {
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
    if (!feedback_fresh()) {
      response->success = false;
      response->message = "cannot enable: real joint feedback is missing or stale";
      return;
    }
    if (target_publisher_->get_subscription_count() == 0) {
      response->success = false;
      response->message = "cannot enable: rm_teleop_bridge target subscriber is unavailable";
      return;
    }
    master_position_ = slave_position_;
    master_velocity_.fill(0.0);
    master_initialized_ = true;
    enabled_ = true;
    publish_master_state();
    create_markers();
    response->success = true;
    response->message = "RViz RM65 master enabled; rotate the six yellow rings";
  }

  void on_marker_feedback(const visualization_msgs::msg::InteractiveMarkerFeedback & feedback)
  {
    if (!enabled_) {
      return;
    }
    const auto found = marker_name_to_index_.find(feedback.marker_name);
    if (found == marker_name_to_index_.end()) {
      return;
    }
    const auto index = found->second;
    Eigen::Quaterniond orientation(
      feedback.pose.orientation.w, feedback.pose.orientation.x,
      feedback.pose.orientation.y, feedback.pose.orientation.z);
    orientation = orientation.norm() < 1e-9 ?
      Eigen::Quaterniond::Identity() : orientation.normalized();
    auto & reference = drag_references_[index];
    if (feedback.event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_DOWN) {
      reference.last_orientation = orientation;
      reference.joint_angle = master_position_[index];
      reference.accumulated_delta = 0.0;
      reference.ignore_next_pose_update = false;
      master_velocity_.fill(0.0);
      last_marker_time_ = now();
      return;
    }
    if (feedback.event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP) {
      master_velocity_.fill(0.0);
      create_markers();
      return;
    }
    if (feedback.event_type != visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE) {
      return;
    }
    if (reference.ignore_next_pose_update) {
      reference.last_orientation = orientation;
      reference.joint_angle = master_position_[index];
      reference.accumulated_delta = 0.0;
      reference.ignore_next_pose_update = false;
      last_marker_time_ = now();
      return;
    }
    Eigen::Quaterniond delta = orientation * reference.last_orientation.conjugate();
    delta.normalize();
    const Eigen::AngleAxisd angle_axis(delta);
    const double increment = angle_axis.angle() *
      (angle_axis.axis().dot(reference.axis_in_base) >= 0.0 ? 1.0 : -1.0);
    reference.last_orientation = orientation;
    reference.accumulated_delta += increment;
    const auto previous = master_position_;
    const double unbounded = reference.joint_angle + reference.accumulated_delta;
    master_position_[index] = std::clamp(unbounded, lower_limits_[index], upper_limits_[index]);
    if (master_position_[index] != unbounded) {
      reference.accumulated_delta = master_position_[index] - reference.joint_angle;
    }
    if (!collision_free()) {
      master_position_ = previous;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "Rejected self-colliding RM65 master target");
      create_markers();
      return;
    }
    const auto stamp = now();
    const double dt = last_marker_time_.nanoseconds() == 0 ? 0.0 :
      (stamp - last_marker_time_).seconds();
    master_velocity_.fill(0.0);
    if (dt > 1e-4 && dt < 0.25) {
      master_velocity_[index] = std::clamp(
        (master_position_[index] - previous[index]) / dt,
        -master_velocity_limit_, master_velocity_limit_);
    }
    last_marker_time_ = stamp;
    publish_master_state();
    if (master_position_[index] != unbounded) {
      master_velocity_[index] = 0.0;
      reset_marker(index);
    }
  }

  void publish_target_heartbeat()
  {
    if (!enabled_) {
      return;
    }
    if (!feedback_fresh()) {
      enabled_ = false;
      marker_server_->clear();
      marker_server_->applyChanges();
      RCLCPP_ERROR(get_logger(), "Slave feedback became stale; RViz master disabled");
      return;
    }
    sensor_msgs::msg::JointState target;
    target.header.stamp = now();
    target.name.assign(joint_names_.begin(), joint_names_.end());
    target.position.assign(master_position_.begin(), master_position_.end());
    target.velocity.assign(master_velocity_.begin(), master_velocity_.end());
    target_publisher_->publish(target);
  }

  std::string marker_frame_;
  std::string feedback_topic_;
  std::string master_state_topic_;
  std::string target_topic_;
  std::string marker_namespace_;
  std::array<std::string, kJointCount> joint_names_{};
  std::array<const moveit::core::RevoluteJointModel *, kJointCount> revolute_joints_{};
  Vector slave_position_{};
  Vector master_position_{};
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
  rclcpp::Time last_feedback_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_marker_time_{0, 0, RCL_ROS_TIME};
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

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rm_master_slave_teleop::RvizJointMaster>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("rm_rviz_joint_master"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
