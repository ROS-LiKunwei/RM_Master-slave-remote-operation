#include <chrono>
#include <cmath>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_ros_interfaces/msg/sixforce.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Json = nlohmann::json;
constexpr char kSensor[] = "rml63_force_sensor";
constexpr char kLink[] = "link6";
constexpr char kBase[] = "base_link";
constexpr char kRaw[] = "/rm_driver/udp_six_force";
constexpr double kPi = 3.14159265358979323846;

template<int N>
Eigen::Matrix<double, N, 1> vector_from(const Json & value)
{
  if (!value.is_array() || value.size() != N) {
    throw std::runtime_error("invalid payload vector length");
  }
  Eigen::Matrix<double, N, 1> vector;
  for (int i = 0; i < N; ++i) {
    vector[i] = value.at(i).get<double>();
  }
  if (!vector.allFinite()) {
    throw std::runtime_error("nonfinite payload vector");
  }
  return vector;
}

class ToolWrench : public rclcpp::Node
{
public:
  ToolWrench() : Node("rm_contact_force"), buffer_(get_clock()), listener_(buffer_, this, false),
    static_tf_(this)
  {
    const auto offset = declare_parameter<std::vector<double>>("sensor_xyz_m", {0.0, 0.0, 0.0});
    if (offset.size() != 3) {
      throw std::runtime_error("sensor_xyz_m must have three elements");
    }
    offset_ = Eigen::Vector3d{offset[0], offset[1], offset[2]};
    if (!offset_.allFinite()) {
      throw std::runtime_error("invalid sensor offset");
    }
    const auto path = declare_parameter<std::string>("payload_file", "");
    std::ifstream input(path);
    if (!input) {
      throw std::runtime_error("cannot open validated tool payload: " + path);
    }
    Json payload;
    input >> payload;
    const Json source = {
      {"input_type", "sixforce"}, {"wrench_topic", kRaw}, {"sensor_frame", kSensor},
      {"gravity_frame", kBase}, {"force_scale", 1.0}, {"torque_scale", 1.0},
      {"estimate_base_gravity", true}};
    if (payload.at("version") != 2 || payload.at("source") != source ||
      payload.at("training_poses").size() < 6 || payload.at("validation_poses").size() < 2)
    {
      throw std::runtime_error("payload was not validated for this tool wrench setup");
    }
    mass_ = payload.at("mass_kg").get<double>();
    gravity_ = vector_from<3>(payload.at("gravity_in_reference_m_s2"));
    com_ = vector_from<3>(payload.at("com_sensor_m"));
    bias_ = vector_from<6>(payload.at("bias_sensor_si"));
    if (!std::isfinite(mass_) || mass_ <= 0.0 || std::abs(gravity_.norm() - 9.80665) > 0.001) {
      throw std::runtime_error("invalid mass or gravity in payload");
    }
    for (const auto & pose : payload.at("validation_poses")) {
      const Eigen::Vector3d force = mass_ * vector_from<3>(pose.at("gravity_sensor"));
      const Vec6 wrench = vector_from<6>(pose.at("wrench_si")) - bias_;
      if ((wrench.head<3>() - force).norm() > 2.0 ||
        (wrench.tail<3>() - com_.cross(force)).norm() > 0.20)
      {
        throw std::runtime_error("saved validation pose exceeds payload residual limits");
      }
    }

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now();
    transform.header.frame_id = kLink;
    transform.child_frame_id = kSensor;
    transform.transform.translation.x = offset_.x();
    transform.transform.translation.y = offset_.y();
    transform.transform.translation.z = offset_.z();
    transform.transform.rotation.z = 1.0;
    transform.transform.rotation.w = 0.0;
    static_tf_.sendTransform(transform);

    feedback_ = create_publisher<geometry_msgs::msg::WrenchStamped>(
      "/rm_contact_force/filtered_wrench", 10);
    status_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/rm_contact_force/status", 10);
    raw_ = create_subscription<rm_ros_interfaces::msg::Sixforce>(
      kRaw, rclcpp::SensorDataQoS(), [this](const rm_ros_interfaces::msg::Sixforce & msg) {
        process(msg);
      });
    startup_ = Clock::now();
    timer_ = create_wall_timer(10ms, [this] {diagnostics();});
  }

private:
  void fault(const std::string & reason)
  {
    if (fault_.empty()) {
      fault_ = reason;
      RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
    }
  }

  void process(const rm_ros_interfaces::msg::Sixforce & msg)
  {
    ++samples_;
    const auto current = Clock::now();
    if (!fault_.empty()) {
      return;
    }
    Vec6 wrench;
    wrench << msg.force_fx, msg.force_fy, msg.force_fz, msg.force_mx, msg.force_my, msg.force_mz;
    if (!wrench.allFinite() || wrench.head<3>().cwiseAbs().maxCoeff() >= 200.0 ||
      wrench.tail<3>().cwiseAbs().maxCoeff() >= 7.0)
    {
      fault("invalid or saturated raw wrench");
      return;
    }
    const auto stamp = now();
    geometry_msgs::msg::TransformStamped base_to_link;
    try {
      base_to_link = buffer_.lookupTransform(kLink, kBase, tf2::TimePointZero);
    } catch (const tf2::TransformException & error) {
      if (last_valid_ || current - startup_ >= 3s) {
        fault(error.what());
      }
      return;
    }
    const auto tf_stamp = rclcpp::Time(base_to_link.header.stamp, stamp.get_clock_type());
    if (tf_stamp.nanoseconds() != 0 && std::abs((stamp - tf_stamp).seconds()) > 0.04) {
      fault("latest TF is stale");
      return;
    }
    const auto & q = base_to_link.transform.rotation;
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-9) {
      fault("invalid TF rotation");
      return;
    }
    const Eigen::DiagonalMatrix<double, 3> sensor_to_link(-1.0, -1.0, 1.0);
    const Eigen::Vector3d gravity_force = mass_ *
      (sensor_to_link * (rotation.normalized() * gravity_));
    wrench -= bias_;
    wrench.head<3>() -= gravity_force;
    wrench.tail<3>() -= com_.cross(gravity_force);
    wrench.head<3>() = (sensor_to_link * wrench.head<3>()).eval();
    wrench.tail<3>() = (sensor_to_link * wrench.tail<3>()).eval();
    if (!wrench.allFinite() || wrench.head<3>().norm() >= 200.0 ||
      wrench.tail<3>().norm() >= 7.0)
    {
      fault("hard wrench limit");
      return;
    }
    if (!last_valid_) {
      filtered_ = wrench;
    } else {
      const double dt = std::chrono::duration<double>(current - *last_valid_).count();
      if (dt <= 0.0 || dt > 0.10) {
        fault("wrench feedback timeout or repeated sample time");
        return;
      }
      const double a = 2.0 * kPi * 15.0 * dt;
      filtered_ += a / (1.0 + a) * (wrench - filtered_);
    }
    last_valid_ = current;
    geometry_msgs::msg::WrenchStamped output;
    output.header.stamp = stamp;
    output.header.frame_id = kLink;
    const Eigen::Vector3d moment = filtered_.tail<3>() + offset_.cross(filtered_.head<3>());
    output.wrench.force.x = filtered_[0];
    output.wrench.force.y = filtered_[1];
    output.wrench.force.z = filtered_[2];
    output.wrench.torque.x = moment.x();
    output.wrench.torque.y = moment.y();
    output.wrench.torque.z = moment.z();
    feedback_->publish(output);
  }

  void diagnostics()
  {
    if (last_valid_ && Clock::now() - *last_valid_ > 100ms) {
      fault("wrench feedback timeout");
    }
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = now();
    message.header.frame_id = kLink;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "RM contact force controller";
    status.hardware_id = kSensor;
    status.level = !fault_.empty() ? status.ERROR : (last_valid_ ? status.OK : status.WARN);
    status.message = !fault_.empty() ? "fault" : (last_valid_ ? "free" : "waiting for wrench TF");
    const auto add = [&](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue entry;
        entry.key = key;
        entry.value = value;
        status.values.push_back(entry);
      };
    add("phase", status.message);
    add("fault", fault_);
    add("payload_status", "loaded validated payload from file");
    add("payload_identified", "True");
    add("compensation_validated", "True");
    add("payload_mass_kg", std::to_string(mass_));
    add("wrench_samples", std::to_string(samples_));
    if (last_valid_) {
      add("filtered_force_norm_n", std::to_string(filtered_.head<3>().norm()));
    }
    message.status.push_back(status);
    status_->publish(message);
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::StaticTransformBroadcaster static_tf_;
  Eigen::Vector3d gravity_, com_, offset_;
  Vec6 bias_, filtered_;
  double mass_;
  Clock::time_point startup_;
  std::optional<Clock::time_point> last_valid_;
  std::size_t samples_{0};
  std::string fault_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr feedback_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Sixforce>::SharedPtr raw_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ToolWrench>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("rm_contact_force"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
