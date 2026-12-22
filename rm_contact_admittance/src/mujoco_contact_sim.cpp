#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <tinyxml2.h>
#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rm_ros_interfaces/msg/jointenflag.hpp>
#include <rm_ros_interfaces/msg/jointerrorcode.hpp>
#include <rm_ros_interfaces/msg/jointpos.hpp>
#include <rm_ros_interfaces/msg/rmerr.hpp>
#include <rm_ros_interfaces/msg/sixforce.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace
{
using Six = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
using Vector3 = Eigen::Vector3d;
constexpr double physics_dt = 0.001;
const std::vector<std::string> joint_names{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

std::unique_ptr<mjModel, decltype(&mj_deleteModel)> load_model(
  const char * path, const char * visual_description = nullptr)
{
  tinyxml2::XMLDocument urdf;
  if (urdf.LoadFile(path) != tinyxml2::XML_SUCCESS || !urdf.RootElement()) {
    throw std::runtime_error("cannot read expanded RML63 URDF");
  }
  // Dynamics use the URDF inertials. The bridge separately checks collision meshes with MoveIt.
  for (auto * link = urdf.RootElement()->FirstChildElement("link"); link;
    link = link->NextSiblingElement("link"))
  {
    while (auto * element = link->FirstChildElement("collision")) {
      link->DeleteChild(element);
    }
    if (!visual_description) {
      while (auto * element = link->FirstChildElement("visual")) {link->DeleteChild(element);}
      continue;
    }
    for (auto * visual = link->FirstChildElement("visual"); visual;
      visual = visual->NextSiblingElement("visual"))
    {
      auto * geometry = visual->FirstChildElement("geometry");
      auto * mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
      const char * filename = mesh ? mesh->Attribute("filename") : nullptr;
      constexpr char package[] = "package://rm_description/";
      if (filename && std::string(filename).rfind(package, 0) == 0) {
        mesh->SetAttribute("filename",
          (std::string(visual_description) + "/" + (filename + sizeof(package) - 1)).c_str());
      }
    }
  }
  if (visual_description) {
    auto * extension = urdf.NewElement("mujoco");
    auto * compiler = urdf.NewElement("compiler");
    compiler->SetAttribute("discardvisual", "false");
    compiler->SetAttribute("strippath", "false");
    extension->InsertEndChild(compiler);
    urdf.RootElement()->InsertEndChild(extension);
  }
  tinyxml2::XMLPrinter printer;
  urdf.Print(&printer);
  mjVFS vfs;
  mj_defaultVFS(&vfs);
  if (mj_addBufferVFS(&vfs, "rml63.urdf", printer.CStr(), printer.CStrSize()) != 0) {
    mj_deleteVFS(&vfs);
    throw std::runtime_error("cannot stage simulation URDF");
  }
  char error[1024]{};
  auto * model = mj_loadXML("rml63.urdf", &vfs, error, sizeof(error));
  mj_deleteVFS(&vfs);
  if (!model || model->nq != 6 || model->nv != 6) {
    if (model) {mj_deleteModel(model);}
    throw std::runtime_error(std::string("MuJoCo RML63 model error: ") + error);
  }
  model->opt.timestep = physics_dt;
  return {model, mj_deleteModel};
}

class Simulator : public rclcpp::Node
{
public:
  Simulator(const char * urdf, std::string scenario, const char * csv)
  : Node("rml63_mujoco_contact_sim"), model_(load_model(urdf)),
    data_(mj_makeData(model_.get()), mj_deleteData), work_(mj_makeData(model_.get()), mj_deleteData),
    scenario_(std::move(scenario)), output_(csv)
  {
    if (!data_ || !work_ || !output_) {
      throw std::runtime_error("cannot initialize MuJoCo dynamics or test log");
    }
    flange_ = mj_name2id(model_.get(), mjOBJ_BODY, "link6");
    if (flange_ < 0) {throw std::runtime_error("RML63 flange body missing");}
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
      const auto id = mj_name2id(model_.get(), mjOBJ_JOINT, joint_names[i].c_str());
      if (id < 0 || model_->jnt_qposadr[id] != static_cast<int>(i) ||
        model_->jnt_dofadr[id] != static_cast<int>(i))
      {
        throw std::runtime_error("MuJoCo joint addresses do not match RML63 joint order");
      }
    }
    initial_ << 0.34069, 0.10308, -2.50856, -1.66157, 1.68434, -0.00058;
    command_ = initial_;
    Eigen::Map<Six>(data_->qpos) = initial_;
    mj_forward(model_.get(), data_.get());
    origin_ = position(data_.get());
    direction_ = Vector3(-0.49, 0.87, 0.036).normalized();
    approach_ = inverse_target(-0.025);
    feedback_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    target_ = create_publisher<sensor_msgs::msg::JointState>("/rm_teleop/master/target", 10);
    wrench_ = create_publisher<geometry_msgs::msg::WrenchStamped>(
      "/rm_contact_force/filtered_wrench", rclcpp::SensorDataQoS());
    raw_ = create_publisher<rm_ros_interfaces::msg::Sixforce>(
      "/rm_driver/udp_six_force", rclcpp::SensorDataQoS());
    diagnostic_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/rm_contact_force/status", rclcpp::SensorDataQoS());
    joint_enable_ = create_publisher<rm_ros_interfaces::msg::Jointenflag>("/rm_driver/udp_joint_en_flag", 10);
    joint_error_ = create_publisher<rm_ros_interfaces::msg::Jointerrorcode>("/rm_driver/udp_joint_error_code", 10);
    arm_error_ = create_publisher<rm_ros_interfaces::msg::Rmerr>("/rm_driver/udp_rm_err", 10);
    command_sub_ = create_subscription<rm_ros_interfaces::msg::Jointpos>(
      "/rm_driver/movej_canfd_cmd", 10, [this](const rm_ros_interfaces::msg::Jointpos & msg) {
        if (!stopped_ && msg.joint.size() == 6) {
          for (int i = 0; i < 6; ++i) {command_[i] = msg.joint[i];}
        }
      });
    reference_sub_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "/rm_teleop/canfd_reference_state", rclcpp::SensorDataQoS(),
      [this](const trajectory_msgs::msg::JointTrajectory & msg) {record_reference(msg);});
    stop_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/rm_driver/move_stop_cmd", 10, [this](const std_msgs::msg::Empty &) {
        stopped_ = true;
        stop_time_ = elapsed();
        command_ = Eigen::Map<const Six>(data_->qpos);
      });
    status_sub_ = create_subscription<std_msgs::msg::String>(
      "/rm_teleop/status", rclcpp::QoS(10).transient_local(),
      [this](const std_msgs::msg::String & msg) {status_ = msg.data;});
    enable_ = create_client<std_srvs::srv::SetBool>("/rm_teleop/set_hardware_enabled");
    output_ << "t_s,force_n,measured_m,command_m,stopped\n" << std::setprecision(10);
    timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] {cycle();});
  }

  bool finished() const {return finished_;}
  bool passed() const {return passed_;}
  const mjData & simulation_data() const {return *data_;}
  Vector3 force_direction() const {return direction_;}
  double displayed_force() const {return filtered_force_n_;}
  const std::string & status() const {return status_;}
  double simulation_time() const {return elapsed();}
  double travel() const {return projected(data_.get());}
  bool wall_visible() const {return (scenario_ == "wall" || scenario_ == "wall_15_8") && elapsed() < 14.0;}
  Vector3 wall_position() const {return origin_ - surface_offset(elapsed()) * direction_;}
  void close() {finish(false);}

private:
  Vector3 position(const mjData * data) const
  {
    return Eigen::Map<const Vector3>(data->xpos + 3 * flange_);
  }

  double projected(const mjData * data) const {return direction_.dot(position(data) - origin_);}

  Six inverse_target(double distance)
  {
    Six q = initial_;
    const Vector3 goal = origin_ + distance * direction_;
    const Eigen::Matrix3d orientation =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(data_->xmat + 9 * flange_);
    for (int attempt = 0; attempt < 30; ++attempt) {
      Eigen::Map<Six>(work_->qpos) = q;
      mj_forward(model_.get(), work_.get());
      const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>
        rotation(work_->xmat + 9 * flange_);
      Eigen::AngleAxisd angle(orientation * rotation.transpose());
      Six error;
      error << goal - position(work_.get()), angle.angle() * angle.axis();
      if (error.norm() < 1e-8) {return q;}
      Matrix6 jacobian;
      mj_jacBody(model_.get(), work_.get(), jacobian.data(), jacobian.data() + 18, flange_);
      q += jacobian.transpose() *
        (jacobian * jacobian.transpose() + 1e-8 * Matrix6::Identity()).ldlt().solve(error);
    }
    throw std::runtime_error("cannot generate approach target for the selected RML63 posture");
  }

  double elapsed() const {return enabled_ ? (now() - enabled_at_).seconds() : 0.0;}

  double surface_offset(double t) const
  {
    const auto pulse = [t](double start, double duration) {
        return std::clamp((t - start) / 0.35, 0.0, 1.0) *
          std::clamp((start + duration - t) / 0.35, 0.0, 1.0);
      };
    const double unload = scenario_ == "wall_15_8" ?
      0.0015 * (pulse(6.4, 1.5) + pulse(10.4, 1.5)) : 0.0;
    return 0.0003 - 0.00055 * (pulse(5.0, 1.5) + pulse(9.0, 1.5)) + unload;
  }

  double applied_force(double t) const
  {
    const auto ramp = [](double x) {return std::clamp(x, 0.0, 1.0);};
    if (!enabled_ || t < 0.5) {return 0.0;}
    if (scenario_ == "approach") {return 10.0 * ramp((t - 0.5) / 0.25);}
    if (scenario_ == "retreat") {return 20.0 * ramp((t - 0.5) / 0.25);}
    // The compliant wall reacts to the actual MuJoCo flange pose. The servo can
    // relieve the force by moving away. The wall is removed near the end.
    if (t >= 14.0) {return 0.0;}
    return 10000.0 * std::max(0.0, -projected(data_.get()) - surface_offset(t));
  }

  void record_reference(const trajectory_msgs::msg::JointTrajectory & msg)
  {
    if (msg.points.empty()) {return;}
    const auto & point = msg.points.front();
    if (point.accelerations.size() != 6) {return;}
    const double t = rclcpp::Duration(point.time_from_start).seconds();
    const Eigen::Map<const Six> acceleration(point.accelerations.data());
    if (previous_reference_time_ > 0.0 && t > previous_reference_time_) {
      jerk_peak_ = std::max(jerk_peak_,
          ((acceleration - previous_acceleration_) / (t - previous_reference_time_)).cwiseAbs().maxCoeff());
    }
    previous_acceleration_ = acceleration;
    previous_reference_time_ = t;
  }

  void publish(double force_n)
  {
    const auto stamp = now();
    sensor_msgs::msg::JointState joint;
    joint.header.stamp = stamp;
    joint.name = joint_names;
    joint.position.assign(data_->qpos, data_->qpos + 6);
    feedback_->publish(joint);
    const bool wall = scenario_ == "wall" || scenario_ == "wall_15_8";
    const bool approach = enabled_ && ((scenario_ == "approach" && elapsed() > 0.85) ||
      (wall && elapsed() > 0.5 && elapsed() < 15.0));
    // Keep the 15/8 N test target fixed during both wall withdrawal windows.
    const double max_fraction = scenario_ == "wall_15_8" ? 0.065 : 0.25;
    const double wall_fraction = std::clamp((elapsed() - 0.5) * 0.032, 0.0, max_fraction);
    Six desired = initial_;
    if (approach) {
      desired += (wall ? wall_fraction : 1.0) * (approach_ - initial_);
    }
    joint.position.assign(desired.data(), desired.data() + 6);
    target_->publish(joint);

    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>
      rotation(data_->xmat + 9 * flange_);
    const Vector3 local = rotation.transpose() * (force_n * direction_);
    geometry_msgs::msg::WrenchStamped wrench;
    wrench.header.stamp = stamp;
    wrench.header.frame_id = "link6";
    wrench.wrench.force.x = local.x();
    wrench.wrench.force.y = local.y();
    wrench.wrench.force.z = local.z();
    wrench_->publish(wrench);
    rm_ros_interfaces::msg::Sixforce raw;
    raw.force_fx = local.x();
    raw.force_fy = local.y();
    raw.force_fz = local.z();
    raw_->publish(raw);

    diagnostic_msgs::msg::DiagnosticArray status;
    status.header = wrench.header;
    auto & ok = status.status.emplace_back();
    ok.name = "RM contact force controller";
    ok.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    auto & ready = ok.values.emplace_back();
    ready.key = "compensation_validated";
    ready.value = "True";
    diagnostic_->publish(status);

    rm_ros_interfaces::msg::Jointenflag enabled;
    enabled.joint_en_flag.assign(6, true);
    joint_enable_->publish(enabled);
    rm_ros_interfaces::msg::Jointerrorcode errors;
    errors.joint_error.assign(6, 0);
    joint_error_->publish(errors);
    arm_error_->publish(rm_ros_interfaces::msg::Rmerr{});
  }

  void cycle()
  {
    const double t = elapsed();
    const double force_n = applied_force(t);
    filtered_force_n_ += (1.0 - std::exp(-2.0 * std::acos(-1.0) * 15.0 * physics_dt)) *
      (force_n - filtered_force_n_);
    mj_forward(model_.get(), data_.get());
    const Eigen::Map<const Six> q(data_->qpos), velocity(data_->qvel);
    const Six error = command_ - q;
    integral_ = (integral_ + physics_dt * error).cwiseMax(-0.001).cwiseMin(0.001);
    Matrix6 inertia;
    mj_fullM(model_.get(), inertia.data(), data_->qM);
    Eigen::Map<Six>(data_->qfrc_applied) =
      Eigen::Map<const Six>(data_->qfrc_bias) +
      inertia * (24000.0 * error - 270.0 * velocity + 300000.0 * integral_);
    const Vector3 force = force_n * direction_;
    const Vector3 point = position(data_.get());
    const Vector3 zero = Vector3::Zero();
    mj_applyFT(model_.get(), data_.get(), force.data(), zero.data(), point.data(), flange_,
      data_->qfrc_applied);
    mj_step(model_.get(), data_.get());

    if (++cycles_ % 5 == 0) {
      publish(filtered_force_n_);
      const double travel = projected(data_.get());
      peak_retreat_ = std::max(peak_retreat_, travel);
      peak_approach_ = std::max(peak_approach_, -travel);
      peak_force_ = std::max(peak_force_, force_n);
      if (enabled_) {
        Eigen::Map<Six>(work_->qpos) = command_;
        mj_kinematics(model_.get(), work_.get());
        output_ << t << ',' << force_n << ',' << travel << ',' << projected(work_.get()) << ',' <<
          stopped_ << '\n';
      }
      if (!enabled_ && !request_pending_ && cycles_ > 300 && enable_->service_is_ready()) {
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = true;
        request_pending_ = true;
        enable_->async_send_request(request, [this](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture response) {
          request_pending_ = false;
          enabled_ = response.get()->success;
          if (enabled_) {enabled_at_ = now();}
        });
      }
      const double duration_s = scenario_ == "approach" ? 27.0 : 19.0;
      if ((stopped_ && t - stop_time_ > 0.15) || (enabled_ && t > duration_s) || cycles_ > 33000) {
        finish();
      }
    }
  }

  void finish(bool evaluate = true)
  {
    if (shutdown_requested_) {return;}
    shutdown_requested_ = true;
    const bool expected_stop = scenario_ == "retreat" ? status_.find("retreat travel limit") != std::string::npos ||
      status_.find("admittance travel limit") != std::string::npos :
      status_.find("approach travel limit") != std::string::npos;
    const bool within_smoothness_limits = jerk_peak_ <= 15.1;
    passed_ = evaluate && enabled_ && within_smoothness_limits && (scenario_ == "retreat" ?
      expected_stop && peak_retreat_ >= 0.199 && peak_retreat_ <= 0.20001 :
      scenario_ == "approach" ? expected_stop && peak_approach_ >= 0.0095 && peak_approach_ <= 0.01001 :
      !stopped_ && peak_force_ > 15.0 && peak_retreat_ < 0.20);
    output_.flush();
    std::cout << std::setprecision(8) << "case=" << scenario_ << " physics_hz=1000 feedback_hz=200"
      << " measured_retreat_m=" << peak_retreat_ << " measured_approach_m=" << peak_approach_
      << " peak_force_n=" << peak_force_ << " reference_sampled_joint_jerk_peak=" << jerk_peak_
      << " passed=" << passed_ << " status=" << status_ << std::endl;
    if (!enabled_ || !enable_->service_is_ready()) {
      finished_ = true;
      timer_->cancel();
      return;
    }
    // Keep the mock driver endpoint alive until the bridge acknowledges disarming.
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = false;
    enable_->async_send_request(request, [this](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture response) {
      passed_ = passed_ && response.get()->success;
      finished_ = true;
      timer_->cancel();
    });
  }

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_;
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_, work_;
  std::string scenario_, status_;
  std::ofstream output_;
  Six initial_, command_, approach_, integral_{Six::Zero()}, previous_acceleration_{Six::Zero()};
  Vector3 origin_, direction_;
  int flange_{-1}, cycles_{0};
  bool enabled_{false}, request_pending_{false}, stopped_{false}, finished_{false}, passed_{false};
  bool shutdown_requested_{false};
  double peak_retreat_{0}, peak_approach_{0}, peak_force_{0}, stop_time_{0};
  double filtered_force_n_{0.0};
  double previous_reference_time_{0}, jerk_peak_{0};
  rclcpp::Time enabled_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr feedback_, target_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Sixforce>::SharedPtr raw_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Jointenflag>::SharedPtr joint_enable_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Jointerrorcode>::SharedPtr joint_error_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Rmerr>::SharedPtr arm_error_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointpos>::SharedPtr command_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr reference_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr enable_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class Viewer
{
public:
  Viewer(const char * urdf, const char * description, const std::string & scenario)
  : model_(load_model(urdf, description)), data_(mj_makeData(model_.get()), mj_deleteData)
  {
    if (!data_ || model_->ngeom == 0) {throw std::runtime_error("RML63-6FB visual meshes missing");}
    if (!glfwInit()) {throw std::runtime_error("cannot initialize GLFW on the current display");}
    const std::string title = "MuJoCo - RML63III-6FB - " + scenario;
    window_ = glfwCreateWindow(1100, 770, title.c_str(), nullptr, nullptr);
    if (!window_) {
      glfwTerminate();
      throw std::runtime_error("cannot open the MuJoCo window");
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(0);
    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&option_);
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&context_);
    camera_.lookat[0] = -0.15;
    camera_.lookat[2] = 0.30;
    camera_.azimuth = 125.0;
    camera_.elevation = -20.0;
    camera_.distance = 1.55;
    option_.flags[mjVIS_JOINT] = 0;
    mjv_makeScene(model_.get(), &scene_, 256);
    mjr_makeContext(model_.get(), &context_, mjFONTSCALE_150);
    flange_ = mj_name2id(model_.get(), mjOBJ_BODY, "link6");
    glfwSetWindowUserPointer(window_, this);
    glfwSetScrollCallback(window_, [](GLFWwindow * window, double, double delta) {
      auto * self = static_cast<Viewer *>(glfwGetWindowUserPointer(window));
      mjv_moveCamera(self->model_.get(), mjMOUSE_ZOOM, 0.0, -0.045 * delta,
        &self->scene_, &self->camera_);
    });
    glfwGetCursorPos(window_, &last_x_, &last_y_);
  }

  ~Viewer()
  {
    mjr_freeContext(&context_);
    mjv_freeScene(&scene_);
    glfwDestroyWindow(window_);
    glfwTerminate();
  }

  bool closed() const
  {
    return glfwWindowShouldClose(window_) || glfwGetKey(window_, GLFW_KEY_ESCAPE) == GLFW_PRESS;
  }

  void draw(const Simulator & simulator)
  {
    glfwPollEvents();
    int width{}, height{};
    glfwGetFramebufferSize(window_, &width, &height);
    if (width <= 0 || height <= 0) {return;}
    double x{}, y{};
    glfwGetCursorPos(window_, &x, &y);
    if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS ||
      glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS)
    {
      int window_width{}, window_height{};
      glfwGetWindowSize(window_, &window_width, &window_height);
      const auto action = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS ?
        mjMOUSE_MOVE_V : mjMOUSE_ROTATE_V;
      mjv_moveCamera(model_.get(), action, (x - last_x_) / std::max(1, window_height),
        (y - last_y_) / std::max(1, window_height), &scene_, &camera_);
    }
    last_x_ = x;
    last_y_ = y;
    const auto & state = simulator.simulation_data();
    mju_copy(data_->qpos, state.qpos, model_->nq);
    mj_forward(model_.get(), data_.get());
    mjv_updateScene(model_.get(), data_.get(), &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
    if (simulator.wall_visible() && scene_.ngeom < scene_.maxgeom) {
      const auto wall_rotation = Eigen::Quaterniond::FromTwoVectors(
        Vector3::UnitZ(), simulator.force_direction()).toRotationMatrix();
      const Eigen::Matrix<double, 3, 3, Eigen::RowMajor> row_major = wall_rotation;
      const Vector3 size(0.070, 0.070, 0.002);
      const Vector3 center = simulator.wall_position() - simulator.force_direction() * size.z();
      float color[4]{0.25f, 0.68f, 0.92f, 0.45f};
      mjv_initGeom(scene_.geoms + scene_.ngeom++, mjGEOM_BOX,
        size.data(), center.data(), row_major.data(), color);
    }
    if (flange_ >= 0 && simulator.displayed_force() > 0.5 && scene_.ngeom < scene_.maxgeom) {
      const Eigen::Map<const Vector3> start(data_->xpos + 3 * flange_);
      const Vector3 end = start + 0.006 * simulator.displayed_force() * simulator.force_direction();
      float color[4]{0.98f, 0.30f, 0.12f, 1.0f};
      auto * arrow = scene_.geoms + scene_.ngeom++;
      mjv_initGeom(arrow, mjGEOM_ARROW, nullptr, nullptr, nullptr, color);
      mjv_connector(arrow, mjGEOM_ARROW, 0.007, start.data(), end.data());
    }
    mjrRect rect{0, 0, width, height};
    mjr_render(rect, &scene_, &context_);
    std::ostringstream values;
    values << std::fixed << std::setprecision(2) << simulator.simulation_time() << " s\n" <<
      simulator.displayed_force() << " N\n" << simulator.travel() * 1000.0 << " mm";
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, rect, "Time\nForce\nTravel along force",
      values.str().c_str(), &context_);
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, rect,
      simulator.finished() ? "Test finished | Esc to close" : "Left: orbit | Right: pan | Wheel: zoom",
      simulator.status().c_str(), &context_);
    glfwSwapBuffers(window_);
  }

private:
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_;
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_;
  GLFWwindow * window_{nullptr};
  mjvCamera camera_{};
  mjvOption option_{};
  mjvScene scene_{};
  mjrContext context_{};
  int flange_{-1};
  double last_x_{0}, last_y_{0};
};
}  // namespace

int main(int argc, char ** argv)
{
  const std::string scenario = argc == 4 ? argv[2] : "";
  const std::string domain = scenario == "retreat" ? "196" :
    scenario == "approach" ? "197" : (scenario == "wall" || scenario == "wall_15_8") ? "198" : "";
  if (argc != 4 || !std::getenv("ROS_DOMAIN_ID") || !std::getenv("ROS_LOCALHOST_ONLY") ||
    std::string(std::getenv("ROS_LOCALHOST_ONLY")) != "1" ||
    domain.empty() || std::string(std::getenv("ROS_DOMAIN_ID")) != domain)
  {
    std::cerr << "Use an isolated simulator domain (196-198) and pass URDF, case, CSV\n";
    return 1;
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Simulator>(argv[1], argv[2], argv[3]);
  std::unique_ptr<Viewer> viewer;
  if (const char * description = std::getenv("RM_MUJOCO_VIEWER_DESCRIPTION")) {
    viewer = std::make_unique<Viewer>(argv[1], description, scenario);
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto next_frame = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !node->finished()) {
    executor.spin_once();
    if (viewer && std::chrono::steady_clock::now() >= next_frame) {
      viewer->draw(*node);
      next_frame = std::chrono::steady_clock::now() + std::chrono::milliseconds(33);
      if (viewer->closed()) {node->close();}
    }
  }
  const bool passed = node->passed();
  while (rclcpp::ok() && viewer && !viewer->closed() && !std::getenv("RM_MUJOCO_GUI_AUTO_CLOSE")) {
    viewer->draw(*node);
    glfwWaitEventsTimeout(0.033);
  }
  rclcpp::shutdown();
  return passed ? 0 : 1;
}
