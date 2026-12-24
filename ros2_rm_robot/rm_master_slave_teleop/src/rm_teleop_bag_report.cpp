#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rcl_interfaces/msg/log.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rm_master_slave_teleop/teleop_core.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using rm_master_slave_teleop::JointVector;
using rm_master_slave_teleop::JointNames;
using JointState = sensor_msgs::msg::JointState;
using JointTrajectory = trajectory_msgs::msg::JointTrajectory;
using BagMessage = rosbag2_storage::SerializedBagMessage;
constexpr char kTarget[] = "/rm_teleop/master/target";
constexpr char kActual[] = "/joint_states";
constexpr char kReference[] = "/rm_teleop/canfd_reference_state";
constexpr char kEnabled[] = "/rm_teleop/hardware_enabled";
constexpr char kWrench[] = "/rm_contact_force/filtered_wrench";
const JointNames kNames{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

template<typename Message>
Message decode(const BagMessage & bag)
{
  rclcpp::SerializedMessage bytes(*bag.serialized_data);
  rclcpp::Serialization<Message> serialization;
  Message message;
  serialization.deserialize_message(&bytes, &message);
  return message;
}

struct Point {double t; double y;};
using Series = std::vector<Point>;
struct Event {double t; std::string label;};

std::ofstream output(const std::filesystem::path & path)
{
  std::ofstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open " + path.string());
  }
  file.exceptions(std::ios::badbit | std::ios::failbit);
  return file;
}

void svg_header(std::ostream & file, int height, const std::string & title)
{
  file << "<svg xmlns='http://www.w3.org/2000/svg' width='1200' height='" << height
       << "' viewBox='0 0 1200 " << height << "'><rect width='100%' height='100%' fill='white'/>"
       << "<g font-family='sans-serif' font-size='13' fill='#263448'>"
       << "<text x='32' y='32' font-size='23'>" << title << "</text>";
}

void plot(std::ostream & file, int y, const std::string & label,
  const std::vector<std::pair<const Series *, std::string>> & curves,
  double end, const Series & thresholds = {})
{
  double low = std::numeric_limits<double>::infinity(), high = -low;
  for (const auto & curve : curves) {
    for (const auto & p : *curve.first) {
      low = std::min(low, p.y);
      high = std::max(high, p.y);
    }
  }
  for (const auto & p : thresholds) {
    low = std::min(low, p.y);
    high = std::max(high, p.y);
  }
  file << "<text x='21' y='" << y << "'>" << label << "</text>";
  if (!std::isfinite(low)) {
    file << "<text x='100' y='" << y + 32 << "'>No samples</text>";
    return;
  }
  const double padding = std::max(0.001, (high - low) * 0.06);
  low -= padding;
  high += padding;
  const auto x = [end](double t) {return 100.0 + 1060.0 * t / end;};
  const auto yy = [=](double p) {return y + 112.0 - 97.0 * (p - low) / (high - low);};
  for (int tick = 0; tick <= 4; ++tick) {
    const double level = low + (high - low) * tick / 4.0;
    file << "<line x1='100' x2='1160' y1='" << yy(level) << "' y2='" << yy(level)
         << "' stroke='#dde4eb'/><text x='93' y='" << yy(level)
         << "' text-anchor='end'>" << std::setprecision(4) << level << "</text>";
    file << "<text x='" << x(end * tick / 4.0) << "' y='" << y + 128
         << "' text-anchor='middle'>" << end * tick / 4.0 << " s</text>";
  }
  for (const auto & p : thresholds) {
    file << "<line x1='100' x2='1160' y1='" << yy(p.y) << "' y2='" << yy(p.y)
         << "' stroke='#9c7760' stroke-dasharray='4 4'/>";
  }
  for (const auto & [points, color] : curves) {
    file << "<polyline fill='none' stroke='" << color << "' stroke-width='1.25' points='";
    for (const auto & p : *points) {
      file << x(p.t) << ',' << yy(p.y) << ' ';
    }
    file << "'/>";
  }
}

class Report
{
public:
  Report(const std::filesystem::path & directory, bool enabled_only)
  : csv_(output(directory / "tracking.csv")), filtered_(enabled_only)
  {
    csv_ << "stream,t_s,joint1,joint2,joint3,joint4,joint5,joint6\n";
  }

  void read(const BagMessage & row)
  {
    if (!start_) {
      start_ = row.time_stamp;
    }
    const double t = (row.time_stamp - *start_) * 1e-9;
    end_ = std::max(end_, t);
    const auto & topic = row.topic_name;
    if (topic == kEnabled) {
      enabled_ = decode<std_msgs::msg::Bool>(row).data;
      events_.push_back({t, enabled_ ? "Hardware enabled" : "Hardware locked"});
    } else if (topic == kTarget || topic == kActual || topic == kReference) {
      if (filtered_ && !enabled_) {
        return;
      }
      JointState state;
      if (topic == kReference) {
        const auto ref = decode<JointTrajectory>(row);
        if (ref.points.size() != 1) {
          return;
        }
        state.name = ref.joint_names;
        state.position = ref.points.front().positions;
      } else {
        state = decode<JointState>(row);
      }
      JointVector q;
      if (!rm_master_slave_teleop::decode_joint_state(state, kNames, q)) {
        return;
      }
      const std::size_t stream = topic == kTarget ? 0 : (topic == kReference ? 1 : 2);
      csv_ << std::array{"target", "reference", "actual"}[stream] << ',' << std::setprecision(12) << t;
      for (std::size_t i = 0; i < q.size(); ++i) {
        positions_[stream][i].push_back({t, q[i]});
        csv_ << ',' << q[i];
      }
      csv_ << '\n';
    } else if (topic == kWrench) {
      const auto w = decode<geometry_msgs::msg::WrenchStamped>(row).wrench;
      if (std::isfinite(std::hypot(w.force.x, w.force.y, w.force.z))) {
        force_.push_back({t, std::hypot(w.force.x, w.force.y, w.force.z)});
      }
      if (std::isfinite(std::hypot(w.torque.x, w.torque.y, w.torque.z))) {
        torque_.push_back({t, std::hypot(w.torque.x, w.torque.y, w.torque.z)});
      }
    } else if (topic == "/rm_driver/move_stop_cmd") {
      events_.push_back({t, "Stop request"});
    } else if (topic == "/rm_teleop/status") {
      if (decode<std_msgs::msg::String>(row).data.find("SAFETY TRIP") != std::string::npos) {
        events_.push_back({t, "Safety trip"});
      }
    } else if (topic == "/rosout") {
      const auto text = decode<rcl_interfaces::msg::Log>(row).msg;
      for (const auto & [needle, label] : std::array{
          std::pair{"CANFD contact confirmed", "Contact confirmed"},
          std::pair{"CANFD contact released", "Contact released"},
          std::pair{"CANFD contact retreat started", "Retreat started"},
          std::pair{"CANFD contact admittance ended", "Ruckig resumed"}})
      {
        if (text.find(needle) != std::string::npos) {
          events_.push_back({t, label});
        }
      }
    }
  }

  void save(const std::filesystem::path & directory)
  {
    if (end_ <= 0.0 || positions_[0][0].empty() || positions_[2][0].empty() || force_.empty()) {
      throw std::runtime_error("recording has insufficient target, feedback, or wrench samples");
    }
    auto tracking = output(directory / "tracking_comparison.svg");
    svg_header(tracking, 905, "Master target / Ruckig reference / slave feedback");
    tracking << "<text fill='#7551aa' x='65' y='55'>Master target</text>"
             << "<text fill='#3774b3' x='225' y='55'>Ruckig reference</text>"
             << "<text fill='#c94f29' x='410' y='55'>Slave feedback</text>";
    for (std::size_t i = 0; i < 6; ++i) {
      plot(tracking, 78 + 135 * i, "J" + std::to_string(i + 1) + " [rad]",
        {{&positions_[0][i], "#7551aa"}, {&positions_[1][i], "#3774b3"},
          {&positions_[2][i], "#c94f29"}}, end_);
    }
    tracking << "</g></svg>";
    auto force = output(directory / "contact_force_timeline.svg");
    svg_header(force, 415, "Contact wrench and control events");
    plot(force, 65, "Force [N]", {{&force_, "#3774b3"}}, end_,
      {{0, 5}, {0, 8}, {0, 15}, {0, 30}});
    plot(force, 205, "Torque [Nm]", {{&torque_, "#c94f29"}}, end_, {{0, 7}});
    auto events = output(directory / "contact_events.csv");
    events << "t_s,event\n";
    force << "<text x='21' y='367'>Events</text><line x1='100' x2='1160' y1='380' y2='380' stroke='#777'/>";
    for (const auto & event : events_) {
      events << std::setprecision(12) << event.t << ',' << event.label << '\n';
      const double x = 100.0 + 1060.0 * event.t / end_;
      force << "<line x1='" << x << "' x2='" << x
            << "' y1='371' y2='389' stroke='#914a20'><title>" << event.t << " s: "
            << event.label << "</title></line>";
    }
    force << "<text x='100' y='405'>Hover over event markers for labels; see contact_events.csv.</text></g></svg>";
  }

private:
  std::ofstream csv_;
  bool filtered_, enabled_{false};
  std::optional<rcutils_time_point_value_t> start_;
  double end_{0.0};
  std::array<std::array<Series, 6>, 3> positions_;
  Series force_, torque_;
  std::vector<Event> events_;
};
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3 || argc > 4 || (argc == 4 && std::string(argv[3]) != "--enabled-only")) {
    std::cerr << "usage: rm_teleop_bag_report BAG REPORT [--enabled-only]\n";
    return 2;
  }
  try {
    const std::filesystem::path output_dir = argv[2];
    std::filesystem::create_directories(output_dir);
    rosbag2_cpp::Reader reader;
    reader.open(argv[1]);
    rosbag2_storage::StorageFilter filter;
    filter.topics = {kTarget, kActual, kReference, kEnabled, kWrench, "/rm_driver/move_stop_cmd",
      "/rm_teleop/status", "/rosout"};
    reader.set_filter(filter);
    Report report(output_dir, argc == 4);
    while (reader.has_next()) {
      report.read(*reader.read_next());
    }
    report.save(output_dir);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
