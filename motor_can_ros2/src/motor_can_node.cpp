#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <mutex>
#include <stdexcept>
#include <unordered_map>

#include "gravity_compensation.hpp"
#include "motor_diagnostics.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/bool.hpp"

#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <linux/can.h>
#include <linux/can/raw.h>


using namespace std::chrono_literals;
using FeedbackClock = std::chrono::steady_clock;

struct MotorControlData { double angle, speed, torque, kp, kd; };
struct MotorParams {
  double angle_min, angle_max;
  double speed_min, speed_max;
  double torque_min, torque_max;
  double kp_min, kp_max;
  double kd_min, kd_max;
};

class MotorCANNode : public rclcpp::Node {
public:
  MotorCANNode() : Node("motor_can_node") {
    declare_parameter("can_interfaces", std::vector<std::string>{"can0","can1","can2","can3"});
    declare_parameter("motor_ids", std::vector<int64_t>{});
    declare_parameter("motor_types", std::vector<std::string>{});
    declare_parameter("motor_can_mapping", std::vector<int64_t>{});
    declare_parameter("joint_names", std::vector<std::string>{});
    declare_parameter("joint_directions", std::vector<int64_t>{});
    declare_parameter("control_type", 1);
    declare_parameter("control_frequency", int64_t(1000));
    declare_parameter("kp_values", std::vector<double>{});
    declare_parameter("kd_values", std::vector<double>{});
    declare_parameter<std::vector<double>>("pos_limits_min", std::vector<double>{});
    declare_parameter<std::vector<double>>("pos_limits_max", std::vector<double>{});

    can_interfaces_ = get_parameter("can_interfaces").as_string_array();
    motor_ids_ = get_parameter("motor_ids").as_integer_array();
    motor_types_ = get_parameter("motor_types").as_string_array();
    motor_can_mapping_ = get_parameter("motor_can_mapping").as_integer_array();
    joint_names_ = get_parameter("joint_names").as_string_array();
    joint_directions_ = get_parameter("joint_directions").as_integer_array();
    control_type_ = get_parameter("control_type").as_int();
    control_frequency_ = get_parameter("control_frequency").as_int();
    kp_values_ = get_parameter("kp_values").as_double_array();
    kd_values_ = get_parameter("kd_values").as_double_array();
    pos_limits_min_ = get_parameter("pos_limits_min").as_double_array();
    pos_limits_max_ = get_parameter("pos_limits_max").as_double_array();
    motor_count_ = motor_ids_.size();
    const auto startup_only = rcl_interfaces::msg::ParameterDescriptor().set__read_only(true);
    teleop_kd_values_ = declare_parameter(
      "teleop_kd_values", std::vector<double>(motor_count_, 0.0), startup_only);

    // 先校验重力配置。失败时在打开 CAN 或发送电机使能前退出。
    validate_motor_config();
    std::vector<double> torque_limits;
    RCLCPP_INFO(get_logger(), "Found %d motors", motor_count_);

    for (size_t idx = 0; idx < motor_ids_.size(); ++idx) {
      const auto params = get_motor_params(motor_types_[idx]);
      const auto teleop_kd = teleop_kd_values_[idx];
      if (!std::isfinite(teleop_kd) || teleop_kd < params.kd_min || teleop_kd > params.kd_max ||
        (teleop_kd != 0.0 && control_type_ != 1))
      {
        throw std::invalid_argument("invalid teleop_kd_values for " + joint_names_[idx]);
      }
      torque_limits.push_back(std::min(-params.torque_min, params.torque_max));
      int bus_idx = motor_can_mapping_[idx];
      uint8_t id = motor_ids_[idx];
      uint16_t key = (bus_idx << 8) | id;
      if (!canid_to_index_.emplace(key, idx).second) {
        throw std::invalid_argument("duplicate motor ID on the same CAN bus");
      }
    }

    gravity_.configure(joint_names_, control_type_ == 1, torque_limits);

    RCLCPP_INFO(this->get_logger(), "canid_to_index_ table:");
    for (const auto &[key, idx] : canid_to_index_) {
      RCLCPP_INFO(this->get_logger(), "  key=0x%04X → index=%d (motor_id=%ld)", key, idx, motor_ids_[idx]);
    }

    diagnostics_.configure(*this, joint_names_, motor_ids_, motor_types_);
    // 初始化控制数据结构
    control_datas_.resize(motor_count_, {0,0,0,0,0});

    js.name = joint_names_;
    js.position.resize(motor_count_);
    js.velocity.resize(motor_count_);
    js.effort.resize(motor_count_);

    // 为每个总线打开 socket
    for (const auto &iface : can_interfaces_) {
      int s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
      sockaddr_can addr{};
      addr.can_family = AF_CAN;
      addr.can_ifindex = if_nametoindex(iface.c_str());
      if (s < 0 || !addr.can_ifindex || bind(s, (sockaddr*)&addr, sizeof(addr)) != 0) {
        if (s >= 0) close(s);
        for (int fd : sockets_) close(fd);
        throw std::runtime_error("Cannot open CAN interface: " + iface);
      }
      sockets_.push_back(s);
      RCLCPP_INFO(get_logger(), "Opened CAN %s", iface.c_str());
    }

    for (int i = 0; i < motor_count_; ++i) {
      int bus_idx = motor_can_mapping_[i];
      enable_motor(motor_ids_[i], bus_idx);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));  // 延迟防止总线拥堵
    }

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/master/joint_states", 10);
    validated_pub_ = create_publisher<sensor_msgs::msg::JointState>("/master/validated_joint_states", 1);
    fault_pub_ = create_publisher<std_msgs::msg::Bool>("/master/fault_latched", 1);
    fault_timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
      std_msgs::msg::Bool state;
      {
        std::lock_guard<std::mutex> lock(can_mutex);
        state.data = gravity_.fault_latched();
      }
      fault_pub_->publish(state);
    });
    reset_service_ = create_service<std_srvs::srv::Trigger>("/master/reset_fault",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        std::lock_guard<std::mutex> lock(can_mutex);
        res->success = gravity_.reset_fault(res->message);
      });
    pos_cmd_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/master_position_controller/commands", 10, std::bind(&MotorCANNode::pos_command_cb, this, std::placeholders::_1));
    traj_pos_cmd_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/master_trajectory_position_controller/commands", 10, std::bind(&MotorCANNode::traj_pos_command_cb, this, std::placeholders::_1));
    command_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/master_position_controller/commands", 10);
    zero_service_ = this->create_service<std_srvs::srv::Trigger>(
      "/set_zero_position",
      std::bind(&MotorCANNode::handle_zero_service, this, std::placeholders::_1, std::placeholders::_2));
    master_enable_sub_ =
    this->create_subscription<std_msgs::msg::Bool>(
        "/teleop/master_enable",
        rclcpp::QoS(10),
        std::bind(
            &MotorCANNode::master_enable_cb,
            this,
            std::placeholders::_1
        )
    );
    // auto interval = std::chrono::duration<double>(1.0 / static_cast<double>(control_frequency_));
    // timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(interval), std::bind(&MotorCANNode::send_all_cmds, this));
    recv_thread_ = std::thread(&MotorCANNode::recv_loop, this);
  }

  ~MotorCANNode() {
    run_recv_ = false;
    if (recv_thread_.joinable()) recv_thread_.join();
    if (trajectory_thread_.joinable()) trajectory_thread_.join();
    for (int s : sockets_) close(s);
  }

public:
  int64_t control_frequency_;

private:
  std::vector<std::string> can_interfaces_;
  std::vector<int64_t> motor_ids_;
  std::vector<std::string> motor_types_;
  std::vector<int64_t> motor_can_mapping_;
  std::vector<std::string> joint_names_;
  std::vector<int64_t> joint_directions_;
  std::unordered_map<uint16_t, int> canid_to_index_;
  int control_type_, motor_count_;
  std::vector<int> sockets_;
  std::vector<MotorControlData> control_datas_;
  std::vector<double> kp_values_;
  std::vector<double> kd_values_;
  std::vector<double> teleop_kd_values_;
  std::vector<double> pos_limits_min_;
  std::vector<double> pos_limits_max_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_, validated_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr fault_pub_;
  rclcpp::TimerBase::SharedPtr fault_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr pos_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr traj_pos_cmd_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread recv_thread_, trajectory_thread_;
  std::atomic<bool> run_recv_{true};
  std::atomic<bool> trajectory_running_{false};
  std::mutex can_mutex;
  sensor_msgs::msg::JointState js;
  MotorDiagnostics diagnostics_;
  GravityCompensationController gravity_{*this};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr master_enable_sub_;

  void validate_motor_config() {
    const auto count = motor_ids_.size();
    if (count == 0 || can_interfaces_.empty() || can_interfaces_.size() > 256 ||
      control_frequency_ <= 0 ||
      motor_types_.size() != count || motor_can_mapping_.size() != count ||
      joint_names_.size() != count || joint_directions_.size() != count ||
      kp_values_.size() != count || kd_values_.size() != count ||
      teleop_kd_values_.size() != count ||
      pos_limits_min_.size() != count || pos_limits_max_.size() != count)
    {
      throw std::invalid_argument("motor parameter arrays must match motor_ids");
    }
    for (std::size_t i = 0; i < count; ++i) {
      if (motor_ids_[i] < 1 || motor_ids_[i] > 255 || motor_can_mapping_[i] < 0 ||
        static_cast<std::size_t>(motor_can_mapping_[i]) >= can_interfaces_.size() ||
        (joint_directions_[i] != -1 && joint_directions_[i] != 1) ||
        !std::isfinite(pos_limits_min_[i]) || !std::isfinite(pos_limits_max_[i]) ||
        pos_limits_min_[i] >= pos_limits_max_[i] ||
        !std::isfinite(kp_values_[i]) || !std::isfinite(kd_values_[i]))
      {
        throw std::invalid_argument("invalid motor ID, CAN mapping or joint configuration");
      }
    }
  }

  MotorParams get_motor_params(const std::string& motor_type) {
    double angle_min = -4 * M_PI;
    double angle_max =  4 * M_PI;

    if (motor_type == "RS00") {
      return {angle_min, angle_max, -33.0, 33.0, -14.0, 14.0, 0.0, 500.0, 0.0, 5.0};
    } else if (motor_type == "RS02") {
      return {angle_min, angle_max, -44.0, 44.0, -17.0, 17.0, 0.0, 500.0, 0.0, 5.0};
    } else if (motor_type == "RS03") {
      return {angle_min, angle_max, -20.0, 20.0, -60.0, 60.0, 0.0, 5000.0, 0.0, 100.0};
    } else if (motor_type == "RS04") {
      return {angle_min, angle_max, -15.0, 15.0, -120.0, 120.0, 0.0, 5000.0, 0.0, 100.0};
    } else if (motor_type == "RS06") {
      return {angle_min, angle_max, -50.0, 50.0, -36.0, 36.0, 0.0, 5000.0, 0.0, 100.0};
    } else {
      throw std::runtime_error("Unknown motor type: " + motor_type);
    }
  }

  static uint16_t f2u(double x, double mn, double mx) {
    if      (x<mn) x=mn;
    else if (x>mx) x=mx;
    return uint16_t((x-mn)*65535.0/(mx-mn));
  }

  uint32_t build_id(int motor_idx) {
    auto &c = control_datas_[motor_idx];
    const auto& params = get_motor_params(motor_types_[motor_idx]);
    uint16_t tq = f2u(c.torque, params.torque_min, params.torque_max);
    return ((control_type_&0x1F)<<24)|(tq<<8)|(motor_ids_[motor_idx]&0xFF);
  }

  void send_all_cmds() {
    std::lock_guard<std::mutex> lock(can_mutex);
    // 先更新或撤销重力力矩，再逐轴编码，避免正常周期使用上一周期的补偿。
    gravity_.update();
    for (int i=0; i<motor_count_; i++) {
      int bus_idx = motor_can_mapping_[i];
      struct can_frame frm{};
      // 输出电机方向的重力补偿力矩
      control_datas_[i].torque = gravity_.motor_torque(i, joint_directions_[i]);
      frm.can_id = build_id(i) | CAN_EFF_FLAG;
      frm.can_dlc = 8;
      auto &c = control_datas_[i];
      const auto& params = get_motor_params(motor_types_[i]);
      // 锁存时不再追旧对齐目标。保留速度阻尼，复位本身不恢复位置增益。
      if (gravity_.fault_latched()) c.kp = 0.0;
      uint16_t a  = f2u(c.angle, params.angle_min, params.angle_max);
      uint16_t v  = f2u(c.speed, params.speed_min, params.speed_max);
      uint16_t kp = f2u(c.kp,    params.kp_min,    params.kp_max);
      uint16_t kd = f2u(c.kd,    params.kd_min,    params.kd_max);
      uint8_t *d = frm.data;
      d[0]=a>>8; d[1]=a; d[2]=v>>8; d[3]=v; d[4]=kp>>8; d[5]=kp; d[6]=kd>>8; d[7]=kd;
      if (send(sockets_[bus_idx], &frm, sizeof(frm), MSG_DONTWAIT) != sizeof(frm)) {
        gravity_.on_send_failure();
      }
    }
  }

  void pos_command_cb(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    if (msg->data.size() != motor_count_ ||
        !std::all_of(msg->data.begin(), msg->data.end(), [](double q) {return std::isfinite(q);})) {
        RCLCPP_WARN(get_logger(), "invalid position command");
        return;
    }

    std::lock_guard<std::mutex> lock(can_mutex);

    const bool enabled = gravity_.teleoperation_enabled();
    if (!gravity_.has_usable_feedback()) {
      RCLCPP_ERROR(get_logger(), "teleop disable, no valid feedback");
      return;
    }

    for (size_t i = 0; i < motor_count_; i++) {

        double direction =
            static_cast<double>(joint_directions_[i]);

        double pos = msg->data[i];
        pos = std::clamp(pos, pos_limits_min_[i], pos_limits_max_[i]);

        control_datas_[i].angle = direction * pos;
        control_datas_[i].speed = 0.0;

        if (enabled) {
            control_datas_[i].kp = 0.0;
            control_datas_[i].kd = teleop_kd_values_[i];
        } else {
            control_datas_[i].kp = kp_values_[i];
            control_datas_[i].kd = kd_values_[i];
        }
    }
}

  void master_enable_cb(
    const std_msgs::msg::Bool::SharedPtr msg)
{
    const bool enabled = msg->data;

    std::lock_guard<std::mutex> lock(can_mutex);
    const auto mode = gravity_.set_teleoperation(enabled);
    if (!mode) {
        return;
    }

    for (size_t i = 0; i < motor_count_; ++i) {

        if (!mode->restore_gains) {
            // 拖动时用电机内环提供速度阻尼。退出时反馈过期仍撤掉增益。
            control_datas_[i].speed = 0.0;
            control_datas_[i].kp = 0.0;
            control_datas_[i].kd = enabled ? teleop_kd_values_[i] : 0.0;
        } else {
            // 退出补偿时保持实测姿态，避免回到对齐前的旧目标。
            if (mode->hold_measured_pose) {
                control_datas_[i].angle = joint_directions_[i] * js.position[i];
            }
            control_datas_[i].kp = kp_values_[i];
            control_datas_[i].kd = kd_values_[i];
        }
    }

    if (enabled) {
        RCLCPP_INFO(
            get_logger(),
            "Master teleoperation ENABLED: kp=0, speed=0, kd from teleop_kd_values"
        );
    } else {
        RCLCPP_INFO(
            get_logger(),
            "Master teleoperation DISABLED: %s",
            mode->restore_gains ? "restore default kp/kd" : "waiting for valid feedback"
        );
    }
}

  void recv_loop() {
    std::vector<bool> updated(motor_count_, false);
    std::vector<pollfd> inputs;
    for (int fd : sockets_) {
      inputs.push_back({fd, POLLIN, 0});
    }

    struct can_frame frm;
    while (run_recv_) {
      if (poll(inputs.data(), inputs.size(), 10) <= 0) continue;
      for (size_t bi = 0; bi < sockets_.size(); ++bi) {
        if (!(inputs[bi].revents & POLLIN)) continue;
        int n = recv(sockets_[bi], &frm, sizeof(frm), MSG_DONTWAIT);
        if (n == sizeof(frm) && (frm.can_id & CAN_EFF_FLAG) &&
            !(frm.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) && frm.can_dlc == 8) {
          const auto type = (frm.can_id >> 24) & 0x1F;
          if (type != 0x02 && type != 0x15) continue;
          uint8_t id = (frm.can_id >> 8) & 0xFF;
          uint16_t key = (bi << 8) | id;

          auto it = canid_to_index_.find(key);
          if (it == canid_to_index_.end()) {
            RCLCPP_WARN(this->get_logger(), "Frame not matched: key=0x%04X", key);
            continue;
          }

          int idx = it->second;
          if (motor_types_[idx] == "RS00") diagnostics_.receive(idx, frm);
          if (type == 0x15) {
            // RS00 详细帧低四字节为故障，后四字节预警不触发停机。
            if (motor_types_[idx] == "RS00" && (frm.data[0] | frm.data[1] | frm.data[2] | frm.data[3])) {
              std::lock_guard<std::mutex> lock(can_mutex);
              gravity_.on_motor_fault();
            }
            continue;
          }

          uint16_t pr = (frm.data[0] << 8) | frm.data[1];
          uint16_t vr = (frm.data[2] << 8) | frm.data[3];
          uint16_t tr = (frm.data[4] << 8) | frm.data[5];

          double direction = static_cast<double>(joint_directions_[idx]);
          const auto& params = get_motor_params(motor_types_[idx]);
          {
            std::lock_guard<std::mutex> lock(can_mutex);
            js.position[idx] = direction * (pr * (params.angle_max - params.angle_min) / 65535.0 + params.angle_min);
            const bool running = motor_types_[idx] != "RS00" || ((frm.can_id >> 22) & 3) == 2;
            gravity_.on_feedback(idx, js.position[idx], ((frm.can_id >> 16) & 0x3F) != 0, running);
          }
          js.velocity[idx] = direction * (vr * (params.speed_max - params.speed_min) / 65535.0 + params.speed_min);
          js.effort[idx]   = direction * (tr * (params.torque_max - params.torque_min) / 65535.0 + params.torque_min);
          updated[idx] = true;

          if (std::all_of(updated.begin(), updated.end(), [](bool u) { return u; })) {
            js.header.stamp = now();
            bool usable;
            {
              std::lock_guard<std::mutex> lock(can_mutex);
              usable = gravity_.has_usable_feedback();
            }
            if (usable) validated_pub_->publish(js);
            joint_pub_->publish(js);
            std::fill(updated.begin(), updated.end(), false);
          }
        }
      }
    }
  }

  void enable_motor(int motor_id, int bus_idx) {
    struct can_frame frame{};
    frame.can_id = (0x03 << 24) | (motor_id & 0xFF);
    frame.can_id |= CAN_EFF_FLAG;  // 扩展帧
    frame.can_dlc = 8;
    memset(frame.data, 0, 8);  // 有些电机允许状态数据填入，这里用全0

    if (write(sockets_[bus_idx], &frame, sizeof(frame)) != sizeof(frame)) {
        RCLCPP_ERROR(rclcpp::get_logger("motor_can_node"), "Failed to send enable frame for motor %d", motor_id);
    } else {
        RCLCPP_INFO(rclcpp::get_logger("motor_can_node"), "Sent enable frame for motor %d", motor_id);
    }
  }

  int set_zero_position(uint8_t motor_id, int bus_idx) {
    struct can_frame frm{};
    frm.can_id = ((0x06 & 0x1F) << 24) | (motor_id & 0xFF);  // 通信类型 6 + 电机ID
    frm.can_id |= CAN_EFF_FLAG;
    frm.can_dlc = 8;
    memset(frm.data, 0, 8);
    frm.data[0] = 1;  // 启动机械零位设置

    ssize_t nbytes = write(sockets_[bus_idx], &frm, sizeof(frm));
    if (nbytes != sizeof(frm)) {
      RCLCPP_WARN(this->get_logger(), "Failed to send zeroing cmd to motor %d", motor_id);
      return -1;
    }
 
    return 0;
  }

  int save_motor_config(uint8_t motor_id, int bus_idx) {
    struct can_frame frame{};
    frame.can_id = ((0x16 & 0x1F) << 24) | (motor_id & 0xFF);  // 通信类型22 + 电机ID
    frame.can_id |= CAN_EFF_FLAG;
    frame.can_dlc = 8;
    frame.data[0] = 0x01;
    frame.data[1] = 0x02;
    frame.data[2] = 0x03;
    frame.data[3] = 0x04;
    frame.data[4] = 0x05;
    frame.data[5] = 0x06;
    frame.data[6] = 0x07;
    frame.data[7] = 0x08;

    if (write(sockets_[bus_idx], &frame, sizeof(frame)) != sizeof(frame)) {
      RCLCPP_WARN(this->get_logger(), "Failed to send save command to motor %d", motor_id);
      return -1;
    } else {
      RCLCPP_INFO(this->get_logger(), "Sent save config command to motor %d", motor_id);
    }
    
    return 0;
  }

  int set_motor_parameter(uint8_t motor_id, int bus_idx, uint16_t index, float value, char mode) {
    struct can_frame frame{};
    frame.can_id = ((0x12 & 0x1F) << 24) | (motor_id & 0xFF);  // 18 + 电机ID
    frame.can_id |= CAN_EFF_FLAG;
    frame.can_dlc = 8;
    frame.data[0] = index;
    frame.data[1] = index>>8;
    frame.data[2] = 0x00;
    frame.data[3] = 0x00;

    if (mode == 'p')
    {
      memcpy(&frame.data[4], &value, 4);
    }
    else if (mode == 'j')
    {
      frame.data[4] = (uint8_t)value;
      frame.data[5] = 0x00;
      frame.data[6] = 0x00;
      frame.data[7] = 0x00;
    }

    if (write(sockets_[bus_idx], &frame, sizeof(frame)) != sizeof(frame)) {
      RCLCPP_WARN(this->get_logger(), "Failed to send set parameter command to motor %d", motor_id);
      return -1;
    } else {
      RCLCPP_INFO(this->get_logger(), "Sent set parameter command to motor %d", motor_id);
    }

    return 0;
  }

  void handle_zero_service(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    std::lock_guard<std::mutex> lock(can_mutex);
    (void)request;
    // 写入新的电机零位会改变 q_ros 的基准，因此要先停用补偿并重做零位标定。
    if (gravity_.configured()) {
      response->success = false;
      response->message = "Disable gravity compensation before resetting motor zeros and recalibrate the model offsets.";
      return;
    }
    int ret;

    bool all_sent = true;
    for (size_t i = 0; i < motor_count_; ++i) {
      int bus_idx = motor_can_mapping_[i];
      uint8_t motor_id = motor_ids_[i];

      
      ret = set_motor_parameter(motor_id, bus_idx, 0x7029, 1, 'j');
      rclcpp::sleep_for(std::chrono::milliseconds(1));
      if(ret)
      {
        all_sent = false;
        break;
      }

      ret = set_zero_position(motor_id, bus_idx);
      rclcpp::sleep_for(std::chrono::milliseconds(1));
      if(ret)
      {
        all_sent = false;
        break;
      }

      ret = save_motor_config(motor_id, bus_idx);
      rclcpp::sleep_for(std::chrono::milliseconds(1));
      if(ret)
      {
        all_sent = false;
        break;
      }
    }

    if (all_sent) {
      response->success = true;
      response->message = "Zero position command sent to all motors.";
    } else {
      response->success = false;
      response->message = "Failed to send some zero commands.";
    }
  }

  void traj_pos_command_cb(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
    if (msg->data.size() != motor_count_) {
      RCLCPP_WARN(get_logger(), "position command size mismatch");
      return;
    }

    if (trajectory_running_.exchange(true)) return;
    if (trajectory_thread_.joinable()) trajectory_thread_.join();
    trajectory_thread_ = std::thread(&MotorCANNode::traj_position_control, this, msg);
  }

  void traj_position_control(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
    const std::chrono::milliseconds cycle_time(20);
    auto next_cycle = std::chrono::steady_clock::now();
    std_msgs::msg::Float64MultiArray cmd_msg;
    cmd_msg.data.resize(motor_count_, 0.0);
    std::vector<float> target_pos;

    target_pos.resize(motor_count_, 0.0);
    for (size_t i = 0; i < motor_count_; ++i) {
      target_pos[i] = msg->data[i];
    }

    const int num_steps = 300;
    for (int count = 0; count <= num_steps && run_recv_ && rclcpp::ok(); ++count)
    {
      float phase = std::clamp<float>(float(count) / num_steps, 0, 1);

      {
        std::lock_guard<std::mutex> lock(can_mutex);
        if (!gravity_.has_usable_feedback()) break;
        for (int i = 0; i < motor_count_; i++) {
          cmd_msg.data[i] = (1 - phase) * js.position[i] + phase * target_pos[i];
        }
      }

      command_pub_->publish(cmd_msg);

      next_cycle += cycle_time;
      std::this_thread::sleep_until(next_cycle);
    }
    trajectory_running_ = false;
  }

public:
  void control_loop()
  {
    send_all_cmds();
  }
};

int set_thread_priority(int target_prio) {
  for (int prio = target_prio; prio >= 0; --prio) {
      sched_param param{.sched_priority = prio};
      int ret = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
      if (ret == 0) {
          std::cout << "sucess prio = " << prio << std::endl;
          return prio;
      }
  }
  // 最后尝试默认策略
  sched_param param{.sched_priority = 0};
  pthread_setschedparam(pthread_self(), SCHED_OTHER, &param);
  std::cout << "use default prio : 0" << std::endl;
  return 0;
}

void check_priority() {
  int policy;
  sched_param param;
  pthread_getschedparam(pthread_self(), &policy, &param);
  const char* policy_str = (policy == SCHED_FIFO) ? "SCHED_FIFO" : 
                           (policy == SCHED_OTHER) ? "SCHED_OTHER" : "UNKNOWN";
  std::cout << "实际策略: " << policy_str << ", 实际优先级: " << param.sched_priority << std::endl;
}

void bind_to_cpu(int cpu_id) {
  cpu_set_t cpuset;
  CPU_ZERO(&cpuset);
  CPU_SET(cpu_id, &cpuset);
  pthread_t thread = pthread_self();
  int ret = pthread_setaffinity_np(thread, sizeof(cpu_set_t), &cpuset);
  if (ret != 0) {
      std::cerr << "绑定CPU失败: " << strerror(errno) << std::endl;
  } else {
      std::cout << "线程绑定到CPU " << cpu_id << std::endl;
  }
}

int main(int argc, char ** argv) {
  bind_to_cpu(6);
  rclcpp::init(argc, argv);
  std::shared_ptr<MotorCANNode> node;
  try {
    node = std::make_shared<MotorCANNode>();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("motor_can_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  std::thread high_pri_thread([node](){
    set_thread_priority(90);
    check_priority();
    auto interval = std::chrono::duration<double>(1.0 / static_cast<double>(node->control_frequency_));
    const auto cycle_time = std::chrono::duration_cast<FeedbackClock::duration>(interval);
    auto next_cycle = std::chrono::steady_clock::now();
    while(rclcpp::ok()){
      node->control_loop();
      next_cycle += cycle_time;
		  std::this_thread::sleep_until(next_cycle);
    }
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
  high_pri_thread.join();
  return 0;
}

