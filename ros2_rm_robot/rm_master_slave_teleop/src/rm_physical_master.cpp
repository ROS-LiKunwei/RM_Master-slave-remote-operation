#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "moveit/planning_scene/planning_scene.h"
#include "rclcpp/rclcpp.hpp"
#include "rm_master_slave_teleop/teleop_core.hpp"
#include "srdfdom/model.h"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "urdf_parser/urdf_parser.h"

namespace rm_master_slave_teleop
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using JointState = sensor_msgs::msg::JointState;
using Trigger = std_srvs::srv::Trigger;
using SetBool = std_srvs::srv::SetBool;
using Bool = std_msgs::msg::Bool;
using Command = std_msgs::msg::Float64MultiArray;
// 主臂允许有到位静差。锁定的从臂仍按对齐开始时的实测角度检查漂移。
constexpr double kMasterAlignmentToleranceRad = 0.10;
constexpr double kSlaveHoldToleranceRad = 0.01;

std::string read_model(const std::string & path)
{
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("cannot read master model file: " + path);
  }
  std::ostringstream content;
  content << input.rdbuf();
  return content.str();
}

class PhysicalMaster : public rclcpp::Node
{
public:
  PhysicalMaster() : Node("rm_physical_master")
  {
    master_names_ = names("master_joint_names");
    const auto command_names = names("master_command_joint_order");
    for (std::size_t i = 0; i < kJointCount; ++i) {
      auto it = std::find(master_names_.begin(), master_names_.end(), command_names[i]);
      if (it == master_names_.end()) {
        throw std::runtime_error("command order must be a permutation of the master joints");
      }
      command_indices_[i] = std::distance(master_names_.begin(), it);
      slave_names_[i] = "joint" + std::to_string(i + 1);
    }
    gains_ = values("master_joint_gains");
    offsets_ = values("master_joint_offsets_rad");
    model_offsets_ = values("master_model_joint_offsets_rad", std::vector<double>(kJointCount, 0.0));
    master_limits_.lower = values("master_lower_limits_rad");
    master_limits_.upper = values("master_upper_limits_rad");
    slave_limits_.lower = values("slave_lower_limits_rad");
    slave_limits_.upper = values("slave_upper_limits_rad");
    const auto startup_only = rcl_interfaces::msg::ParameterDescriptor().set__read_only(true);
    speed_ = declare_parameter<double>("master_sync_speed_rad_s", 0.30, startup_only);
    acceleration_ = declare_parameter<double>(
      "master_sync_acceleration_rad_s2", 2.0, startup_only);
    jerk_ = declare_parameter<double>("master_sync_jerk_rad_s3", 8.0, startup_only);
    allow_motor_self_test_ = declare_parameter<bool>(
      "allow_motor_can_self_test_publisher", false);
    allow_command_recorder_ = declare_parameter<bool>(
      "allow_master_command_recorder", false,
      rcl_interfaces::msg::ParameterDescriptor().set__read_only(true));
    sync_only_ = declare_parameter<bool>(
      "sync_only", false, rcl_interfaces::msg::ParameterDescriptor().set__read_only(true));
    for (double limit : {speed_, acceleration_, jerk_}) {
      if (!std::isfinite(limit) || limit <= 0.0) {
        throw std::runtime_error("master synchronization limits must be finite and positive");
      }
    }
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (gains_[i] == 0.0 || master_limits_.lower[i] >= master_limits_.upper[i] ||
        slave_limits_.lower[i] >= slave_limits_.upper[i])
      {
        throw std::runtime_error("invalid gain or joint limits");
      }
    }
    load_collision_model();
    if (!sync_only_) {
      target_ = create_publisher<JointState>("/rm_teleop/master/target", 1);
      target_timer_ = create_wall_timer(20ms, [this] {publish_target();});
    }
    command_ = create_publisher<Command>("/master_position_controller/commands", 1);
    status_ = create_publisher<std_msgs::msg::String>(
      "/rm_teleop/physical_master/status", rclcpp::QoS(1).reliable().transient_local());
    ready_ = create_publisher<Bool>(
      "/rm_teleop/physical_master/ready", rclcpp::QoS(1).reliable().transient_local());
    interlock_pub_ = create_publisher<Bool>(
      "/rm_teleop/physical_master/fault_latched", rclcpp::QoS(1).reliable().transient_local());
    publish_interlock();
    fault_sub_ = create_subscription<Bool>(
      "/master/fault_latched", rclcpp::QoS(1).reliable(),
      [this](const Bool & msg) {
        const auto now = Clock::now();
        check_gap(now, fault_time_);
        fault_time_ = now;
        ground_fault_ = msg.data;
        if (ground_fault_) latch("ground motor controller fault");
      });
    reset_service_ = create_service<Trigger>("/rm_teleop/reset_master_fault",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        if (!latched_) {
          res->message = "no master interlock latched";
        } else if (hardware_.value_or(true) || lock_sub_->get_publisher_count() != 1 ||
                   anchor_ || alignment_) {
          res->message = "require one locked slave bridge and stopped master";
        } else if (!healthy_since_ || Clock::now() - *healthy_since_ < 500ms ||
                   !input_error().empty() || !collision_free(master_)) {
          res->message = "require 500 ms healthy master, fresh slave and collision clearance";
        } else {
          latched_ = false;
          publish_interlock();
          stop("master interlock reset; realignment required");
          res->success = true;
          res->message = "reset only; realignment and separate hardware enable required";
        }
      });
    master_sub_ = create_subscription<JointState>(
      "/master/validated_joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [this](const JointState & msg) {
        check_gap(Clock::now(), master_time_);
        master_valid_ = decode_joint_state(msg, master_names_, master_);
        master_time_ = Clock::now();
        if (!master_valid_ || !finite_and_within_limits(master_, master_limits_) ||
            ((anchor_ || alignment_) && !collision_free(master_))) {
          latch("master feedback invalid or in self collision");
        }
      });
    slave_sub_ = create_subscription<JointState>(
      "/joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [this](const JointState & msg) {
        slave_valid_ = decode_joint_state(msg, slave_names_, slave_);
        slave_time_ = Clock::now();
      });
    lock_sub_ = create_subscription<Bool>(
      "/rm_teleop/hardware_enabled", rclcpp::QoS(1).reliable().transient_local(),
      [this](const Bool & msg) {
        if (!latched_ && hardware_.value_or(false) && !msg.data) {
          stop("slave output locked; alignment required");
        }
        hardware_ = msg.data;
      });
    service_ = create_service<SetBool>(
      "/rm_teleop/set_physical_master_enabled",
      [this](const std::shared_ptr<SetBool::Request> request,
             std::shared_ptr<SetBool::Response> response) {enable(request->data, *response);});
    sync_timer_ = create_wall_timer(5ms, [this] {
      const auto now = Clock::now();
      if ((alignment_ || anchor_) && lock_sub_->get_publisher_count() != 1) {
        latch("slave bridge missing or duplicated");
      }
      if (!master_healthy(now)) {
        healthy_since_.reset();
        if (alignment_ || anchor_) latch("master heartbeat or validated feedback lost");
      } else if (!healthy_since_) {
        healthy_since_ = now;
      }
      synchronize();
    });
    publish_ready(false);
    set_status(sync_only_ ? "disabled; alignment-only mode; master self-collision guard ready" :
      "disabled; master self-collision guard ready");
  }

private:
  struct Alignment
  {
    JointVector start, goal, slave;
    Clock::time_point started;
    double duration;
    std::optional<Clock::time_point> settled;
  };
  struct Anchor
  {
    JointVector master, slave;
  };

  JointNames names(const std::string & parameter)
  {
    const auto input = declare_parameter(parameter, std::vector<std::string>{});
    if (input.size() != kJointCount) {
      throw std::runtime_error(parameter + " must have six names");
    }
    auto ordered = input;
    std::sort(ordered.begin(), ordered.end());
    if (ordered.front().empty() || std::adjacent_find(ordered.begin(), ordered.end()) != ordered.end()) {
      throw std::runtime_error(parameter + " must contain distinct nonempty names");
    }
    JointNames result;
    std::copy(input.begin(), input.end(), result.begin());
    return result;
  }

  JointVector values(const std::string & parameter, const std::vector<double> & defaults = {})
  {
    const auto input = declare_parameter(parameter, defaults);
    if (input.size() != kJointCount ||
      !std::all_of(input.begin(), input.end(), [](double value) {return std::isfinite(value);}))
    {
      throw std::runtime_error(parameter + " must have six calibrated finite values");
    }
    JointVector result;
    std::copy(input.begin(), input.end(), result.begin());
    return result;
  }

  void load_collision_model()
  {
    const auto model = urdf::parseURDF(read_model(declare_parameter<std::string>("master_urdf", "")));
    const auto semantic = read_model(declare_parameter<std::string>("master_srdf", ""));
    auto srdf = std::make_shared<srdf::Model>();
    if (!model || !srdf->initString(*model, semantic)) {
      throw std::runtime_error("cannot load master URDF/SRDF");
    }
    auto robot = std::make_shared<moveit::core::RobotModel>(model, srdf);
    const auto group = robot->getJointModelGroup(
      declare_parameter<std::string>("master_collision_group", "master_arm"));
    if (!group || group->getVariableCount() != kJointCount ||
      robot->getVariableCount() != kJointCount)
    {
      throw std::runtime_error("master model and collision group must represent the six axes");
    }
    for (const auto & name : master_names_) {
      const auto & variables = group->getVariableNames();
      if (std::find(variables.begin(), variables.end(), name) == variables.end()) {
        throw std::runtime_error("master collision group does not contain " + name);
      }
    }
    // MoveIt can load a model while dropping unreadable collision meshes.
    for (const auto & entry : model->links_) {
      const auto & link = entry.second;
      if (!link->collision_array.empty() &&
        robot->getLinkModel(entry.first)->getShapes().size() != link->collision_array.size())
      {
        throw std::runtime_error("missing collision geometry for " + entry.first);
      }
    }
    if (robot->getLinkModelsWithCollisionGeometry().size() < 2) {
      throw std::runtime_error("master model has insufficient collision geometry");
    }
    scene_ = std::make_shared<planning_scene::PlanningScene>(robot);
    state_ = std::make_unique<moveit::core::RobotState>(robot);
    state_->setToDefaultValues();
  }

  bool collision_free(const JointVector & q)
  {
    // Commands and site limits use ROS angles. Only MoveIt receives URDF angles.
    JointVector model_q;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      model_q[i] = q[i] + model_offsets_[i];
    }
    state_->setVariablePositions(
      std::vector<std::string>(master_names_.begin(), master_names_.end()),
      std::vector<double>(model_q.begin(), model_q.end()));
    state_->update();
    collision_detection::CollisionRequest request;
    collision_detection::CollisionResult result;
    scene_->checkSelfCollision(request, result, *state_);
    return state_->satisfiesBounds() && !result.collision;
  }

  bool path_free(const JointVector & start, const JointVector & goal)
  {
    const auto count = static_cast<std::size_t>(std::ceil(max_abs_error(start, goal) / 0.03));
    for (std::size_t i = 0; i <= count; ++i) {
      const double t = count ? static_cast<double>(i) / count : 0.0;
      JointVector q;
      for (std::size_t j = 0; j < kJointCount; ++j) {
        q[j] = start[j] + t * (goal[j] - start[j]);
      }
      if (!collision_free(q)) {
        return false;
      }
    }
    return true;
  }

  // 与按钮和主从使能独立。发生故障时丢弃对齐锚点，让桥走已有的停机路径。
  void publish_interlock()
  {
    Bool state;
    state.data = latched_;
    interlock_pub_->publish(state);
  }

  void latch(const std::string & reason)
  {
    healthy_since_.reset();
    if (latched_) return;
    latched_ = true;
    stop("MASTER FAULT: " + reason + "; manual reset required");
    publish_interlock();
  }

  void check_gap(Clock::time_point now, Clock::time_point last)
  {
    if (now - last <= 100ms) return;
    healthy_since_.reset();
    if (anchor_ || alignment_) latch("master stream interrupted");
  }

  bool master_healthy(Clock::time_point now) const
  {
    return !ground_fault_ && now - fault_time_ <= 100ms &&
      master_valid_ && now - master_time_ <= 100ms &&
      finite_and_within_limits(master_, master_limits_) &&
      master_sub_->get_publisher_count() == 1 && fault_sub_->get_publisher_count() == 1;
  }

  std::string input_error() const
  {
    const auto now = Clock::now();
    if (!master_healthy(now)) {
      return "master interlock: check fault heartbeat, validated feedback, limits and publisher counts";
    }
    if (!slave_valid_ || now - slave_time_ > 100ms) {
      return "slave feedback invalid or stale";
    }
    if (target_ &&
      (count_publishers(target_->get_topic_name()) != 1 || target_->get_subscription_count() == 0))
    {
      return "target topic must have one publisher and a subscriber";
    }
    return {};
  }

  bool command_ready() const
  {
    const auto topic = command_->get_topic_name();
    const auto subscribers = get_subscriptions_info_by_topic(topic);
    const auto motor_can = [](const auto & endpoint) {
        return endpoint.node_namespace() == "/" && endpoint.node_name() == "motor_can_node";
      };
    const auto recorder = [](const auto & endpoint) {
        return endpoint.node_namespace() == "/" && endpoint.node_name() == "rosbag2_recorder";
      };
    if (subscribers.empty() || subscribers.size() != command_->get_subscription_count()) {
      return false;
    }
    if (subscribers.size() == 1 && recorder(subscribers.front())) {
      return false;
    }
    if (subscribers.size() > 1 &&
      !(allow_command_recorder_ && subscribers.size() == 2 &&
      std::count_if(subscribers.begin(), subscribers.end(), motor_can) == 1 &&
      std::count_if(subscribers.begin(), subscribers.end(), recorder) == 1))
    {
      return false;
    }
    const auto publishers = get_publishers_info_by_topic(topic);
    const auto own = [this](const auto & endpoint) {
        return endpoint.node_name() == get_name() && endpoint.node_namespace() == get_namespace();
      };
    if (std::count_if(publishers.begin(), publishers.end(), own) != 1) {
      return false;
    }
    if (publishers.size() == 1) {
      return true;
    }
    return allow_motor_self_test_ && publishers.size() == 2 &&
           std::count_if(publishers.begin(), publishers.end(), motor_can) == 1 &&
           std::count_if(subscribers.begin(), subscribers.end(), motor_can) == 1;
  }

  void set_status(const std::string & text)
  {
    std_msgs::msg::String message;
    message.data = text;
    status_->publish(message);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  void stop(const std::string & reason)
  {
    anchor_.reset();
    alignment_.reset();
    publish_ready(false);
    set_status(reason);
  }

  void publish_ready(bool flag)
  {
    Bool message;
    message.data = flag;
    ready_->publish(message);
  }

  void enable(bool requested, SetBool::Response & response)
  {
    if (!requested) {
      if (!latched_) stop("physical master disabled");
      response.success = true;
      response.message = "physical master disabled";
      return;
    }
    if (latched_) {
      response.message = "master fault latched; call /rm_teleop/reset_master_fault first";
      return;
    }
    if (anchor_ || alignment_) {
      response.success = true;
      response.message = "physical master already aligned or aligning";
      return;
    }
    response.message = input_error();
    if (!response.message.empty()) {
      return;
    }
    if (hardware_.value_or(true) || lock_sub_->get_publisher_count() != 1) {
      response.message = "lock slave output before alignment";
      return;
    }
    if (!command_ready()) {
      response.message = "master command endpoints do not match the permitted topology";
      return;
    }
    if (!finite_and_within_limits(slave_, slave_limits_)) {
      response.message = "slave start outside configured limits";
      return;
    }
    JointVector goal;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      goal[i] = (slave_[i] - offsets_[i]) / gains_[i];
    }
    if (!finite_and_within_limits(goal, master_limits_) || !path_free(master_, goal)) {
      response.message = "master alignment outside bounds or in self collision";
      return;
    }
    const double travel = max_abs_error(master_, goal);
    // Exact peak derivatives of the normalized blend in synchronize().
    constexpr double peak_velocity = 2.1875;
    const double peak_acceleration = 16.8 / std::sqrt(5.0);
    constexpr double peak_jerk = 52.5;
    const double duration = std::max({
      0.005,
      peak_velocity * travel / speed_,
      std::sqrt(peak_acceleration * travel / acceleration_),
      std::cbrt(peak_jerk * travel / jerk_)});
    if (!std::isfinite(duration)) {
      response.message = "invalid alignment duration";
      return;
    }
    alignment_ = Alignment{master_, goal, slave_, Clock::now(), duration, std::nullopt};
    response.success = true;
    response.message = "master alignment started with slave locked";
    set_status(response.message);
  }

  void synchronize()
  {
    if (!alignment_) {
      return;
    }
    auto & sync = *alignment_;
    const auto now = Clock::now();
    const double elapsed = std::chrono::duration<double>(now - sync.started).count();
    auto error = input_error();
    if (!error.empty() && !master_healthy(Clock::now())) {
      latch("master feedback lost during alignment");
      return;
    }
    if (!error.empty() || !hardware_.has_value() || *hardware_ || !command_ready() ||
      max_abs_error(slave_, sync.slave) > kSlaveHoldToleranceRad || elapsed > sync.duration + 3.0)
    {
      stop(error.empty() ? "alignment interrupted or timed out" : error);
      return;
    }
    const double t = std::min(1.0, elapsed / sync.duration);
    const double blend = std::clamp(
      t*t*t*t * (35.0 + t * (-84.0 + t * (70.0 - 20.0*t))), 0.0, 1.0);
    JointVector next;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      next[i] = t >= 1.0 ? sync.goal[i] :
        std::clamp(sync.start[i] + (sync.goal[i] - sync.start[i]) * blend,
          std::min(sync.start[i], sync.goal[i]), std::max(sync.start[i], sync.goal[i]));
    }
    if (!path_free(master_, next)) {
      stop("master alignment segment failed self-collision check");
      return;
    }
    Command command;
    for (const auto index : command_indices_) {
      command.data.push_back(next[index]);
    }
    command_->publish(command);
    if (t < 1.0 || max_abs_error(master_, sync.goal) > kMasterAlignmentToleranceRad) {
      sync.settled.reset();
    } else if (!sync.settled) {
      sync.settled = now;
    } else if (now - *sync.settled >= 100ms) {
      if (!sync_only_) {
        anchor_ = Anchor{master_, slave_};
      }
      alignment_.reset();
      set_status(sync_only_ ? "Master synchronized (alignment only); slave remains locked" :
        "Master synchronized; publishing slave targets");
    }
  }

  void publish_target()
  {
    if (!anchor_) {
      return;
    }
    const auto error = input_error();
    if (!error.empty()) {
      if (!master_healthy(Clock::now())) latch(error);
      else stop(error);
      return;
    }
    JointState target;
    target.header.stamp = now();
    target.name.assign(slave_names_.begin(), slave_names_.end());
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const double goal = anchor_->slave[i] + gains_[i] * (master_[i] - anchor_->master[i]);
      target.position.push_back(std::clamp(goal, slave_limits_.lower[i], slave_limits_.upper[i]));
    }
    target_->publish(target);
    publish_ready(true);
  }

  JointNames master_names_, slave_names_;
  std::array<std::size_t, kJointCount> command_indices_{};
  JointVector gains_{}, offsets_{}, model_offsets_{}, master_{}, slave_{};
  Limits master_limits_, slave_limits_;
  bool master_valid_{false}, slave_valid_{false};
  bool allow_motor_self_test_{false};
  bool allow_command_recorder_{false};
  bool sync_only_{false};
  bool ground_fault_{true}, latched_{false};
  Clock::time_point master_time_{}, slave_time_{}, fault_time_{};
  std::optional<Clock::time_point> healthy_since_;
  rclcpp::Subscription<Bool>::SharedPtr fault_sub_;
  rclcpp::Publisher<Bool>::SharedPtr interlock_pub_;
  rclcpp::Service<Trigger>::SharedPtr reset_service_;
  double speed_, acceleration_, jerk_;
  std::optional<bool> hardware_;
  std::optional<Anchor> anchor_;
  std::optional<Alignment> alignment_;
  planning_scene::PlanningScenePtr scene_;
  std::unique_ptr<moveit::core::RobotState> state_;
  rclcpp::Publisher<JointState>::SharedPtr target_;
  rclcpp::Publisher<Command>::SharedPtr command_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Publisher<Bool>::SharedPtr ready_;
  rclcpp::Subscription<JointState>::SharedPtr master_sub_, slave_sub_;
  rclcpp::Subscription<Bool>::SharedPtr lock_sub_;
  rclcpp::Service<SetBool>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr sync_timer_, target_timer_;
};
}  // namespace rm_master_slave_teleop

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rm_master_slave_teleop::PhysicalMaster>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("rm_physical_master"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
