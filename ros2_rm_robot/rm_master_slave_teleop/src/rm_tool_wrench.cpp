#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <fstream>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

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

constexpr auto kWrenchTimeout = 100ms;
constexpr auto kTfTolerance = 40ms;
using Milliseconds = std::chrono::duration<double, std::milli>;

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
  ToolWrench() : Node("rm_contact_force"), buffer_(get_clock()), listener_(buffer_, this, true),
    static_tf_(this)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    tf_timeout_ms_ = declare_parameter<int>("tf_timeout_ms", kTfTolerance.count(), descriptor);
    if (tf_timeout_ms_ < kTfTolerance.count() || tf_timeout_ms_ > 500) {
      throw std::runtime_error("tf_timeout_ms must be between 40 and 500");
    }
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
    // TF 由 TransformListener 自己的执行器更新。默认执行器保留诊断和参数服务，
    // 原始力回调单独调度，避免诊断发布卡住时积压在同一个回调组内。
    raw_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions options;
    options.callback_group = raw_group_;
    raw_ = create_subscription<rm_ros_interfaces::msg::Sixforce>(
      kRaw, rclcpp::SensorDataQoS(), [this](const rm_ros_interfaces::msg::Sixforce & msg) {
        receive(msg);
      }, options);
    raw_executor_.add_callback_group(raw_group_, get_node_base_interface());
    startup_ = Clock::now();
    timer_ = create_wall_timer(10ms, [this] {diagnostics();});
  }

  void start()
  {
    compute_thread_ = std::thread([this] {
        try {
          compute_loop();
        } catch (const std::exception & e) {
          fault(e.what());
        }
      });
    raw_thread_ = std::thread([this] {
        try {
          while (!stopping_ && rclcpp::ok()) {
            raw_executor_.spin_once(50ms);
          }
        } catch (const std::exception & e) {
          fault(e.what());
        }
      });
  }

  ~ToolWrench() override
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    available_.notify_all();
    if (raw_thread_.joinable()) {raw_thread_.join();}
    if (compute_thread_.joinable()) {compute_thread_.join();}
  }

private:
  struct Sample
  {
    Clock::time_point received;
    rclcpp::Time stamp;
    Vec6 wrench;
  };

  struct Status
  {
    std::string fault;
    std::size_t samples{0};
    std::optional<Clock::time_point> last_raw;
    std::size_t peak_depth{0};
    double max_gap_ms{0.0};
    double max_publish_ms{0.0};
    bool ready{false};
    double norm{0.0};
  };

  // 只在持有 mutex_ 时调用。保留首个故障，日志交给诊断线程。
  void latch_locked(const std::string & reason)
  {
    if (state_.fault.empty()) {
      state_.fault = reason;
      available_.notify_one();
    }
  }

  void fault(const std::string & reason)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latch_locked(reason);
  }

  void receive(const rm_ros_interfaces::msg::Sixforce & msg)
  {
    // Sixforce 没有时间戳。输出沿用本次接收时间，不能用出队时间刷新旧测量。
    Sample sample{Clock::now(), now(), Vec6{}};
    sample.wrench << msg.force_fx, msg.force_fy, msg.force_fz, msg.force_mx, msg.force_my,
      msg.force_mz;
    const bool invalid = !sample.wrench.allFinite() ||
      sample.wrench.head<3>().cwiseAbs().maxCoeff() >= 200.0 ||
      sample.wrench.tail<3>().cwiseAbs().maxCoeff() >= 7.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++state_.samples;
      if (stopping_) {return;}
      // 看门狗可能先于下一帧锁存故障。仍记录恢复时的真实接收间隔，
      // 但绝不把恢复后的数据重新送入补偿线程。
      if (state_.last_raw) {
        const auto gap = sample.received - *state_.last_raw;
        state_.max_gap_ms = std::max(state_.max_gap_ms, Milliseconds(gap).count());
        if (gap <= Clock::duration::zero() || gap > kWrenchTimeout) {
          latch_locked("wrench feedback timeout or repeated sample time");
        }
      }
      state_.last_raw = sample.received;
      if (!state_.fault.empty()) {return;}
      if (invalid) {
        latch_locked("invalid or saturated raw wrench");
        return;
      }
      if (count_ == queue_.size()) {
        latch_locked("wrench processing queue overflow");
        return;
      }
      queue_[(head_ + count_) % queue_.size()] = sample;
      ++count_;
      state_.peak_depth = std::max(state_.peak_depth, count_);
    }
    available_.notify_one();
  }

  void compute_loop()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
      available_.wait(lock, [this] {return stopping_ || count_ || !state_.fault.empty();});
      if (stopping_ || !state_.fault.empty() || !rclcpp::ok()) {return;}
      // 处理中的帧也计入队列，便于诊断发现单次计算或发布长时间阻塞。
      const auto sample = queue_[head_];
      lock.unlock();
      process(sample);
      lock.lock();
      head_ = (head_ + 1) % queue_.size();
      --count_;
    }
  }

  void process(const Sample & sample)
  {
    const auto current = sample.received;
    const auto stamp = sample.stamp;
    auto wrench = sample.wrench;
    if (Clock::now() - current > kWrenchTimeout) {
      fault("wrench processing timeout");
      return;
    }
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
    const auto age = std::chrono::nanoseconds((now() - tf_stamp).nanoseconds());
    const auto skew = std::chrono::nanoseconds((tf_stamp - stamp).nanoseconds());
    if (tf_stamp.nanoseconds() == 0 || skew > kTfTolerance) {
      fault("invalid or future dynamic TF stamp");
      return;
    }
    if (age > std::chrono::milliseconds(tf_timeout_ms_)) {
      fault("latest TF is stale");
      return;
    }
    // 仅在显式放宽锁存门槛时有等待区间。默认超过 40 ms 直接锁存。
    if (age > kTfTolerance) {
      std::lock_guard<std::mutex> lock(mutex_);
      state_.ready = false;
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
    if (!last_valid_ || current - *last_valid_ > kWrenchTimeout) {
      filtered_ = wrench;
    } else {
      const double dt = std::chrono::duration<double>(current - *last_valid_).count();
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
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_ || !state_.fault.empty()) {return;}
      if (Clock::now() - current > kWrenchTimeout) {
        latch_locked("wrench processing timeout");
        return;
      }
    }
    const auto begin = Clock::now();
    feedback_->publish(output);
    const auto end = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    state_.max_publish_ms = std::max(state_.max_publish_ms, Milliseconds(end - begin).count());
    if (end - current > kWrenchTimeout) {
      latch_locked("wrench processing timeout");
      return;
    }
    state_.norm = filtered_.head<3>().norm();
    state_.ready = true;
  }

  void diagnostics()
  {
    Status snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto current = Clock::now();
      if (state_.last_raw && current - *state_.last_raw > kWrenchTimeout) {
        latch_locked("wrench feedback timeout");
      } else if (count_ && current - queue_[head_].received > kWrenchTimeout) {
        latch_locked("wrench processing timeout");
      }
      snapshot = state_;
    }
    // DDS 发布、字符串格式化和日志都在锁外，避免反向阻塞接收和补偿。
    if (!snapshot.fault.empty() && !fault_logged_) {
      RCLCPP_ERROR(get_logger(), "%s", snapshot.fault.c_str());
      fault_logged_ = true;
    }
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = now();
    message.header.frame_id = kLink;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "RM contact force controller";
    status.hardware_id = kSensor;
    const bool ready = snapshot.ready && snapshot.fault.empty();
    status.level = !snapshot.fault.empty() ? status.ERROR : (ready ? status.OK : status.WARN);
    status.message = !snapshot.fault.empty() ? "fault" : (ready ? "free" : "waiting for wrench TF");
    const auto add = [&](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue entry;
        entry.key = key;
        entry.value = value;
        status.values.push_back(entry);
      };
    add("phase", status.message);
    add("fault", snapshot.fault);
    add("payload_status", "loaded validated payload from file");
    add("payload_identified", "True");
    add("compensation_validated", "True");
    add("payload_mass_kg", std::to_string(mass_));
    add("wrench_samples", std::to_string(snapshot.samples));
    add("tf_timeout_ms", std::to_string(tf_timeout_ms_));
    // 本进程生命周期的峰值，诊断发布本身的耗时在下一条消息中可见。
    add("raw_receive_gap_max_ms", std::to_string(snapshot.max_gap_ms));
    add("processing_queue_peak", std::to_string(snapshot.peak_depth));
    add("wrench_publish_max_ms", std::to_string(snapshot.max_publish_ms));
    add("diagnostic_publish_max_ms", std::to_string(max_diagnostic_ms_));
    if (ready) {
      add("filtered_force_norm_n", std::to_string(snapshot.norm));
    }
    message.status.push_back(status);
    const auto begin = Clock::now();
    status_->publish(message);
    max_diagnostic_ms_ = std::max(max_diagnostic_ms_, Milliseconds(Clock::now() - begin).count());
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::StaticTransformBroadcaster static_tf_;
  Eigen::Vector3d gravity_, com_, offset_;
  Vec6 bias_, filtered_;
  double mass_;
  Clock::time_point startup_;
  int tf_timeout_ms_;
  // 滤波器和 last_valid_ 仅由补偿线程访问。诊断线程只读取受保护的快照。
  std::optional<Clock::time_point> last_valid_;
  bool fault_logged_{false};
  double max_diagnostic_ms_{0.0};
  std::mutex mutex_;
  std::condition_variable available_;
  Status state_;
  // 200 Hz 下最多容纳 100 ms。不能覆盖尚未判定是否超力的样本。
  std::array<Sample, 20> queue_;
  std::size_t head_{0}, count_{0};
  std::atomic_bool stopping_{false};
  rclcpp::CallbackGroup::SharedPtr raw_group_;
  rclcpp::executors::SingleThreadedExecutor raw_executor_;
  std::thread raw_thread_, compute_thread_;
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
    auto node = std::make_shared<ToolWrench>();
    node->start();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("rm_contact_force"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
