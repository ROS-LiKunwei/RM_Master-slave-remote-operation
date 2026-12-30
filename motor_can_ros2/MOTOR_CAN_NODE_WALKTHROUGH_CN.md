# 主臂 motor_can_node.cpp 源码走读

主臂进入手动遥操作后，驱动把位置刚度和速度阻尼都设为零。此时能否托住手臂，关键看第 252 行写进 `control_datas_[i].torque` 的值。仓库随附的 YAML 关闭了重力补偿，所以这条路径默认输出零前馈。启用并完成标定后，驱动才会根据实测姿态计算力矩。

本文对应本机 [motor_can_node.cpp](src/motor_can_node.cpp) 的工作区快照，基线为 `e840aed`。下文按源码顺序列出每一行，空行和连续的括号、声明按语义合并讲解。摘录左侧数字是原文件行号，便于在编辑器中跳转。源码摘要为 `f0a1575146237827e2efe88a7b76057d09f8f55f185b5f994c44e59cee929d79`（SHA-256）。

## 从哪里开始读

- 想先看程序怎么跑，先读 [main 和控制线程](#main)，再读 [构造函数](#init)。
- 想看为什么手松开会下垂，先读 [模式切换](#mode)，再沿 [反馈解码](#rx) → [重力计算](#gravity) → [命令发送](#tx) 追踪。
- 想交给嵌入式同事接入，先读 [接口与变更边界](#handoff)，再读 [CAN 数值例子](#example)。

```mermaid
flowchart TD
    A["主臂电机反馈帧"] --> B["recv_loop 解码各轴角度"]
    B --> C["js.position 和补偿模块缓存"]
    C --> D["收齐六轴后发布 /master/joint_states"]
    C --> E["发送周期内 gravity_.update()"]
    F["/teleop/master_enable"] --> G["切换模式和增益"]
    G --> E
    H["/master_position_controller/commands"] --> I["限位、方向转换、更新位置目标"]
    G --> J["控制数组"]
    I --> J
    E --> K["逐轴 motor_torque()"]
    K --> J
    J --> L["build_id 和 8 字节数据区"]
    L --> M["按电机 ID 发送 CAN 帧"]
```

**两个时间尺度。** 位置命令回调在 ROS 消息到达时更新缓存。发送线程按配置独立运行，本例每 5 ms 取一次缓存。即使主臂对齐结束后没有新位置消息，发送线程仍会计算和下发前馈。关节反馈话题则等待六轴各收到至少一帧才发布。

**三个不同的开关。** 构造函数会向主臂电机发使能帧。地面端 `/teleop/master_enable` 负责在位置控制和可拖动模式间切换。从臂侧 `/rm_teleop/set_physical_master_enabled` 由另一个节点服务，负责对齐和目标映射。读这份代码时，不能从其中一个开关推断另外两个的状态。


<a id="types"></a>

## 数据结构与单位 · [L1–41](src/motor_can_node.cpp#L1)

~~~cpp
  1  #include <algorithm>
  2  #include <atomic>
  3  #include <chrono>
  4  #include <cmath>
  5  #include <cstring>
  6  #include <memory>
  7  #include <string>
  8  #include <thread>
  9  #include <vector>
 10  #include <mutex>
 11  #include <stdexcept>
 12  #include <unordered_map>
 14  #include "gravity_compensation.hpp"
 15  #include "rclcpp/rclcpp.hpp"
 16  #include "sensor_msgs/msg/joint_state.hpp"
 17  #include "std_msgs/msg/float64_multi_array.hpp"
 18  #include "std_srvs/srv/trigger.hpp"
 19  #include "std_msgs/msg/bool.hpp"
 21  #include <net/if.h>
 22  #include <poll.h>
 23  #include <sys/ioctl.h>
 24  #include <sys/socket.h>
 25  #include <unistd.h>
 26  #include <linux/can.h>
 27  #include <linux/can/raw.h>
 30  using namespace std::chrono_literals;
 31  using FeedbackClock = std::chrono::steady_clock;
 33  struct MotorControlData { double angle, speed, torque, kp, kd; };
 34  struct MotorParams {
 35    double angle_min, angle_max;
 36    double speed_min, speed_max;
 37    double torque_min, torque_max;
 38    double kp_min, kp_max;
 39    double kd_min, kd_max;
 40  };
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 1-12 | 标准库提供限幅、原子状态、单调时钟、浮点检查、线程、容器和互斥锁。第 5 行的内存操作用于后面的参数帧。 |
| 14 | 重力补偿的公开接口。驱动通过这个头文件调用算法，Pinocchio 的模型类型留在实现文件内部。 |
| 15-19 | ROS 2 节点、关节反馈、位置数组、置零服务和布尔模式消息。位置数组没有关节名，发送方与接收方必须约定顺序。 |
| 21-27 | Linux 网络接口、轮询、SocketCAN 帧和读写接口。当前版本用 if_nametoindex 查询接口，未再调用 ioctl。 |
| 30-31 | 引入时间字面量，并把单调时钟命名为 FeedbackClock。第 642 行用它的 duration 表示发送周期。 |
| 33 | MotorControlData 是单台电机下一帧要使用的五个物理量，依次为目标角 rad、目标角速度 rad/s、前馈力矩 N·m、位置增益和速度增益。 |
| 34-40 | MotorParams 的五对上下界决定物理量与 16 位整数之间的换算。机械行程限制另见第 291 行，补偿限幅另见动力学模块。 |

<a id="init"></a>

## 构造函数与参数覆盖 · [L42–71](src/motor_can_node.cpp#L42)

~~~cpp
 42  class MotorCANNode : public rclcpp::Node {
 43  public:
 44    MotorCANNode() : Node("motor_can_node") {
 45      declare_parameter("can_interfaces", std::vector<std::string>{"can0","can1","can2","can3"});
 46      declare_parameter("motor_ids", std::vector<int64_t>{});
 47      declare_parameter("motor_types", std::vector<std::string>{});
 48      declare_parameter("motor_can_mapping", std::vector<int64_t>{});
 49      declare_parameter("joint_names", std::vector<std::string>{});
 50      declare_parameter("joint_directions", std::vector<int64_t>{});
 51      declare_parameter("control_type", 1);
 52      declare_parameter("control_frequency", int64_t(1000));
 53      declare_parameter("kp_values", std::vector<double>{});
 54      declare_parameter("kd_values", std::vector<double>{});
 55      declare_parameter<std::vector<double>>("pos_limits_min", std::vector<double>{});
 56      declare_parameter<std::vector<double>>("pos_limits_max", std::vector<double>{});
 58      can_interfaces_ = get_parameter("can_interfaces").as_string_array();
 59      motor_ids_ = get_parameter("motor_ids").as_integer_array();
 60      motor_types_ = get_parameter("motor_types").as_string_array();
 61      motor_can_mapping_ = get_parameter("motor_can_mapping").as_integer_array();
 62      joint_names_ = get_parameter("joint_names").as_string_array();
 63      joint_directions_ = get_parameter("joint_directions").as_integer_array();
 64      control_type_ = get_parameter("control_type").as_int();
 65      control_frequency_ = get_parameter("control_frequency").as_int();
 66      kp_values_ = get_parameter("kp_values").as_double_array();
 67      kd_values_ = get_parameter("kd_values").as_double_array();
 68      pos_limits_min_ = get_parameter("pos_limits_min").as_double_array();
 69      pos_limits_max_ = get_parameter("pos_limits_max").as_double_array();
 70      motor_count_ = motor_ids_.size();
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 42-44 | 继承 rclcpp::Node，节点名 motor_can_node 与 YAML 顶层键匹配。参数先声明，再读取启动文件传入的覆盖值。 |
| 45-50 | 声明 CAN 接口、设备 ID、型号、总线索引、ROS 关节名和方向。除总线列表外，各数组用同一个关节索引 i 对齐。 |
| 51-52 | 默认控制类型 1，默认频率 1000 Hz。启动文件加载的 motor_config.yaml 把频率覆盖成 200 Hz。 |
| 53-56 | 位置控制的 Kp、Kd 与角度上下限。上下限作用于 ROS 关节角，方向变换在其后。 |
| 58-63 | 将 ROS 参数转成 C++ 向量，保存为节点成员。第 61 行的 0 表示 can_interfaces 数组第 0 项。 |
| 64-69 | 缓存控制类型、频率、增益、位置限制。循环从这些成员读取，代码没有动态更新回调。 |
| 70 | 电机数量由 motor_ids 的长度决定，随附配置为六台。第 189 行检查其他数组能否按相同下标访问。 |

<a id="map"></a>

## 设备映射与重力模型初始化 · [L72–102](src/motor_can_node.cpp#L72)

~~~cpp
 72      // 先校验重力配置。失败时在打开 CAN 或发送电机使能前退出。
 73      validate_motor_config();
 74      std::vector<double> torque_limits;
 75      RCLCPP_INFO(get_logger(), "Found %d motors", motor_count_);
 77      for (size_t idx = 0; idx < motor_ids_.size(); ++idx) {
 78        const auto params = get_motor_params(motor_types_[idx]);
 79        torque_limits.push_back(std::min(-params.torque_min, params.torque_max));
 80        int bus_idx = motor_can_mapping_[idx];
 81        uint8_t id = motor_ids_[idx];
 82        uint16_t key = (bus_idx << 8) | id;
 83        if (!canid_to_index_.emplace(key, idx).second) {
 84          throw std::invalid_argument("duplicate motor ID on the same CAN bus");
 85        }
 86      }
 88      gravity_.configure(joint_names_, control_type_ == 1, torque_limits);
 90      RCLCPP_INFO(this->get_logger(), "canid_to_index_ table:");
 91      for (const auto &[key, idx] : canid_to_index_) {
 92        RCLCPP_INFO(this->get_logger(), "  key=0x%04X → index=%d (motor_id=%ld)", key, idx, motor_ids_[idx]);
 93      }
 95      // 初始化控制数据结构
 96      control_datas_.resize(motor_count_, {0,0,0,0,0});
 98      js.name = joint_names_;
 99      js.position.resize(motor_count_);
100      js.velocity.resize(motor_count_);
101      js.effort.resize(motor_count_);
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 72-75 | 校验驱动参数，准备存放各电机可编码的对称力矩上限。打印的数量来自配置，尚未探测硬件。 |
| 77-79 | 从型号获取协议范围。例如 RS00 的两端是 −14 和 +14，取两侧幅值的较小值 14 N·m。 |
| 80-82 | 将总线序号左移 8 位再拼入设备 ID。can0 上 ID 2 在本配置中得到 0x0002。 |
| 83-86 | emplace 返回的 second 表示是否插入成功。相同总线和 ID 重复出现会抛异常，避免收到反馈时无法区分关节。 |
| 88 | 交给补偿控制器关节名、是否支持力矩前馈和协议范围。启用时此处读取 URDF 并校验参数，早于打开 CAN。 |
| 90-93 | 打印反向查找表。unordered_map 的打印顺序可变化，数组索引由最初的配置顺序决定。 |
| 95-96 | 六组命令的五个字段全部初始化为零。上电初期即便 Kp 配置为 30，第一条有效位置指令到来前也不能推断已进入位置保持。 |
| 98-101 | 为关节名、位置、速度和力矩预留六个位置。向量初始零值只表示已分配，反馈是否到达由另一套时间戳判断。 |

<a id="socket"></a>

## 打开 CAN 并逐轴使能 · [L103–123](src/motor_can_node.cpp#L103)

~~~cpp
103      // 为每个总线打开 socket
104      for (const auto &iface : can_interfaces_) {
105        int s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
106        sockaddr_can addr{};
107        addr.can_family = AF_CAN;
108        addr.can_ifindex = if_nametoindex(iface.c_str());
109        if (s < 0 || !addr.can_ifindex || bind(s, (sockaddr*)&addr, sizeof(addr)) != 0) {
110          if (s >= 0) close(s);
111          for (int fd : sockets_) close(fd);
112          throw std::runtime_error("Cannot open CAN interface: " + iface);
113        }
114        sockets_.push_back(s);
115        RCLCPP_INFO(get_logger(), "Opened CAN %s", iface.c_str());
116      }
118      for (int i = 0; i < motor_count_; ++i) {
119        int bus_idx = motor_can_mapping_[i];
120        enable_motor(motor_ids_[i], bus_idx);
121        std::this_thread::sleep_for(std::chrono::milliseconds(10));  // 延迟防止总线拥堵
122      }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 103-105 | 为每个配置的总线创建独立的原始 CAN 套接字。当前配置只有 can0。 |
| 106-109 | 填写地址族，按接口名取得系统接口索引，再绑定套接字。系统索引与 YAML 的总线数组下标属于两套编号。 |
| 110-113 | 打开、查找或绑定失败就关闭本次及此前打开的描述符并抛异常。main 在第 633 行处理。 |
| 114-116 | 按配置顺序保存描述符。后面用 sockets_[bus_idx] 找到发送通道。 |
| 118-122 | 逐轴发送电机使能帧，每次间隔 10 ms。这里先于 ROS 订阅创建执行。使能函数只记录写入结果，失败后循环仍会继续。 |

<a id="ros"></a>

## ROS 接口与生命周期 · [L124–155](src/motor_can_node.cpp#L124)

~~~cpp
124      joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/master/joint_states", 10);
125      pos_cmd_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
126        "/master_position_controller/commands", 10, std::bind(&MotorCANNode::pos_command_cb, this, std::placeholders::_1));
127      traj_pos_cmd_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
128        "/master_trajectory_position_controller/commands", 10, std::bind(&MotorCANNode::traj_pos_command_cb, this, std::placeholders::_1));
129      command_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
130        "/master_position_controller/commands", 10);
131      zero_service_ = this->create_service<std_srvs::srv::Trigger>(
132        "/set_zero_position",
133        std::bind(&MotorCANNode::handle_zero_service, this, std::placeholders::_1, std::placeholders::_2));
134      master_enable_sub_ =
135      this->create_subscription<std_msgs::msg::Bool>(
136          "/teleop/master_enable",
137          rclcpp::QoS(10),
138          std::bind(
139              &MotorCANNode::master_enable_cb,
140              this,
141              std::placeholders::_1
142          )
143      );
144      // auto interval = std::chrono::duration<double>(1.0 / static_cast<double>(control_frequency_));
145      // timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(interval), std::bind(&MotorCANNode::send_all_cmds, this));
146      recv_thread_ = std::thread(&MotorCANNode::recv_loop, this);
147    }
149    ~MotorCANNode() {
150      run_recv_ = false;
151      if (recv_thread_.joinable()) recv_thread_.join();
152      if (trajectory_thread_.joinable()) trajectory_thread_.join();
153      for (int s : sockets_) close(s);
154    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 124 | 发布 /master/joint_states，消息包含 name、position、velocity、effort，各数组长度为 6。参数 10 是队列深度。 |
| 125-126 | 订阅 /master_position_controller/commands，收到每个位置数组后进入 pos_command_cb。std::bind 将当前对象与成员函数绑定，_1 留给消息。 |
| 127-128 | /master_trajectory_position_controller/commands 接收自测终点，由后台线程生成一串位置指令。 |
| 129-130 | 节点也在位置命令话题注册发布端，用于第 574 行自测。这解释了为何未运行自测时，话题图里也能看到该发布者。 |
| 131-133 | /set_zero_position 使用 Trigger 服务。发出请求会进入硬件参数写入流程，详见第 485 行。 |
| 134-143 | /teleop/master_enable 接收 Bool。true 请求可拖动模式，false 请求退出。具体能否切换由第 312 行决定。 |
| 144-147 | 定时器两行已注释。这里只启动接收线程，实际发送线程在第 638 行创建。 |
| 149-154 | 析构时先通知线程退出，等接收线程与自测线程结束，再关闭套接字。此处没有显式发送电机失能帧。 |

<a id="members"></a>

## 哪些状态由哪些线程共享 · [L156–188](src/motor_can_node.cpp#L156)

~~~cpp
156  public:
157    int64_t control_frequency_;
159  private:
160    std::vector<std::string> can_interfaces_;
161    std::vector<int64_t> motor_ids_;
162    std::vector<std::string> motor_types_;
163    std::vector<int64_t> motor_can_mapping_;
164    std::vector<std::string> joint_names_;
165    std::vector<int64_t> joint_directions_;
166    std::unordered_map<uint16_t, int> canid_to_index_;
167    int control_type_, motor_count_;
168    std::vector<int> sockets_;
169    std::vector<MotorControlData> control_datas_;
170    std::vector<double> kp_values_;
171    std::vector<double> kd_values_;
172    std::vector<double> pos_limits_min_;
173    std::vector<double> pos_limits_max_;
175    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
176    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_pub_;
177    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr pos_cmd_sub_;
178    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr traj_pos_cmd_sub_;
179    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_service_;
180    rclcpp::TimerBase::SharedPtr timer_;
181    std::thread recv_thread_, trajectory_thread_;
182    std::atomic<bool> run_recv_{true};
183    std::atomic<bool> trajectory_running_{false};
184    std::mutex can_mutex;
185    sensor_msgs::msg::JointState js;
186    GravityCompensationController gravity_{*this};
187    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr master_enable_sub_;
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 156-157 | 公开频率让 main 计算发送周期。 |
| 159-165 | 保存总线和电机配置。理解数组时始终以 joint_names[i] 为锚点。 |
| 166-169 | 反向查找表负责收帧定位，sockets_ 负责总线路由，control_datas_ 负责缓存位置、速度、前馈与增益。 |
| 170-173 | 两组位置增益和两组关节位置界限，各自长度等于电机数。 |
| 175-180 | 成员持有发布者、订阅者与服务的共享指针，使它们在构造函数结束后继续有效。timer_ 当前没有初始化。 |
| 181-183 | 接收线程常驻，自测线程按请求创建。两个原子布尔量分别控制退出和避免同时运行多个自测。 |
| 184-187 | can_mutex 串行化模式切换、位置缓存、补偿状态和发送循环。js 保存 ROS 反馈。gravity_{*this} 保存节点引用，参数初始化在第 88 行进行。 |

<a id="validate"></a>

## 启动前的参数检查 · [L189–212](src/motor_can_node.cpp#L189)

~~~cpp
189    void validate_motor_config() {
190      const auto count = motor_ids_.size();
191      if (count == 0 || can_interfaces_.empty() || can_interfaces_.size() > 256 ||
192        control_frequency_ <= 0 ||
193        motor_types_.size() != count || motor_can_mapping_.size() != count ||
194        joint_names_.size() != count || joint_directions_.size() != count ||
195        kp_values_.size() != count || kd_values_.size() != count ||
196        pos_limits_min_.size() != count || pos_limits_max_.size() != count)
197      {
198        throw std::invalid_argument("motor parameter arrays must match motor_ids");
199      }
200      for (std::size_t i = 0; i < count; ++i) {
201        if (motor_ids_[i] < 1 || motor_ids_[i] > 255 || motor_can_mapping_[i] < 0 ||
202          static_cast<std::size_t>(motor_can_mapping_[i]) >= can_interfaces_.size() ||
203          (joint_directions_[i] != -1 && joint_directions_[i] != 1) ||
204          !std::isfinite(pos_limits_min_[i]) || !std::isfinite(pos_limits_max_[i]) ||
205          pos_limits_min_[i] >= pos_limits_max_[i] ||
206          !std::isfinite(kp_values_[i]) || !std::isfinite(kd_values_[i]))
207        {
208          throw std::invalid_argument("invalid motor ID, CAN mapping or joint configuration");
209        }
210      }
211    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 189-199 | 校验电机数量、总线数量、正频率和各数组长度。最多 256 条总线对应第 82 行的 8 位总线索引。 |
| 200-203 | 检查 ID 在 1 到 255 内，总线索引有效，每轴方向只能是 +1 或 −1。 |
| 204-206 | 位置上下界必须有限且严格递增，增益必须是有限数。此处未逐项检查增益与协议范围，编码时还会限幅。 |
| 207-211 | 校验不通过时抛出异常，构造中止。型号是否识别则在第 78 行通过 get_motor_params 检查。 |

<a id="protocol"></a>

## 电机量程与 CAN 标识符 · [L213–244](src/motor_can_node.cpp#L213)

~~~cpp
213    MotorParams get_motor_params(const std::string& motor_type) {
214      double angle_min = -4 * M_PI;
215      double angle_max =  4 * M_PI;
217      if (motor_type == "RS00") {
218        return {angle_min, angle_max, -33.0, 33.0, -14.0, 14.0, 0.0, 500.0, 0.0, 5.0};
219      } else if (motor_type == "RS02") {
220        return {angle_min, angle_max, -44.0, 44.0, -17.0, 17.0, 0.0, 500.0, 0.0, 5.0};
221      } else if (motor_type == "RS03") {
222        return {angle_min, angle_max, -20.0, 20.0, -60.0, 60.0, 0.0, 5000.0, 0.0, 100.0};
223      } else if (motor_type == "RS04") {
224        return {angle_min, angle_max, -15.0, 15.0, -120.0, 120.0, 0.0, 5000.0, 0.0, 100.0};
225      } else if (motor_type == "RS06") {
226        return {angle_min, angle_max, -50.0, 50.0, -36.0, 36.0, 0.0, 5000.0, 0.0, 100.0};
227      } else {
228        throw std::runtime_error("Unknown motor type: " + motor_type);
229      }
230    }
232    static uint16_t f2u(double x, double mn, double mx) {
233      if      (x<mn) x=mn;
234      else if (x>mx) x=mx;
235      return uint16_t((x-mn)*65535.0/(mx-mn));
236    }
238    uint32_t build_id(int motor_idx) {
239      auto &c = control_datas_[motor_idx];
240      const auto& params = get_motor_params(motor_types_[motor_idx]);
241      uint16_t tq = f2u(c.torque, params.torque_min, params.torque_max);
242      return ((control_type_&0x1F)<<24)|(tq<<8)|(motor_ids_[motor_idx]&0xFF);
243    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 213-215 | 所有已列型号共享 ±4π rad 的角度编码范围。 |
| 217-218 | RS00 对应速度 ±33 rad/s、力矩 ±14 N·m、Kp 0～500、Kd 0～5。现场六轴均配置成这个型号。 |
| 219-226 | 依次列出 RS02、RS03、RS04、RS06 的编码上下界。每个 return 的十个数对应第 35～39 行的五对字段。 |
| 227-230 | 未识别的型号直接报错。 |
| 232-236 | f2u 先把 x 截到 [mn,mx]，再线性映射到 [0,65535]。转成 uint16_t 时舍去小数部分，因此对称量程下零值编码为 32767。 |
| 238-241 | 读取这一轴刚写入的力矩，按型号量程转换成 16 位 tq。这里读取的是电机方向的值。 |
| 242-243 | 低 29 位由三段组成。位 28～24 为通信类型，位 23～8 为力矩，位 7～0 为电机 ID。第 253 行另加 SocketCAN 扩展帧标记。 |

<a id="tx"></a>

## 每 5 ms 的发送路径 · [L245–268](src/motor_can_node.cpp#L245)

~~~cpp
245    void send_all_cmds() {
246      std::lock_guard<std::mutex> lock(can_mutex);
247      // 先更新或撤销重力力矩，再逐轴编码，避免正常周期使用上一周期的补偿。
248      gravity_.update();
249      for (int i=0; i<motor_count_; i++) {
250        int bus_idx = motor_can_mapping_[i];
251        struct can_frame frm{};
252        control_datas_[i].torque = gravity_.motor_torque(i, joint_directions_[i]);
253        frm.can_id = build_id(i) | CAN_EFF_FLAG;
254        frm.can_dlc = 8;
255        auto &c = control_datas_[i];
256        const auto& params = get_motor_params(motor_types_[i]);
257        uint16_t a  = f2u(c.angle, params.angle_min, params.angle_max);
258        uint16_t v  = f2u(c.speed, params.speed_min, params.speed_max);
259        uint16_t kp = f2u(c.kp,    params.kp_min,    params.kp_max);
260        uint16_t kd = f2u(c.kd,    params.kd_min,    params.kd_max);
261        uint8_t *d = frm.data;
262        d[0]=a>>8; d[1]=a; d[2]=v>>8; d[3]=v; d[4]=kp>>8; d[5]=kp; d[6]=kd>>8; d[7]=kd;
263        if (send(sockets_[bus_idx], &frm, sizeof(frm), MSG_DONTWAIT) != sizeof(frm)) {
264          gravity_.on_send_failure();
265        }
266      }
267    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 245-246 | 发送函数加锁，直到六轴帧全部处理完。接收线程在这段时间内无法改写补偿缓存。 |
| 247-248 | 每个周期先调用一次 update，基于当前整组实测角求出所有关节的前馈力矩。循环内部只取结果。 |
| 249-251 | 遍历 N 台电机，取出总线序号并把本帧初始化为零。 |
| 252 | motor_torque 将缓存中的 ROS 力矩乘以 joint_directions[i]。结果覆盖这一轴的 torque，后续 build_id 直接编码该字段。 |
| 253-254 | 生成带扩展标志的标识符，设置数据区长度 8。 |
| 255-260 | 将目标角、目标速度、Kp、Kd 分别编码为四个 16 位数。目标速度在位置回调中写为零。 |
| 261-262 | 依次将四个数按高字节在前写到数据区。前馈力矩已在标识符里，数据区没有第五对字节。 |
| 263-267 | 非阻塞发送。发送失败时通知补偿控制器。补偿活跃时会清空缓存，此前已发的帧无法撤回，失败电机能否收到后续零前馈取决于总线恢复情况。 |

<a id="pos"></a>

## 位置命令如何影响电机 · [L269–305](src/motor_can_node.cpp#L269)

~~~cpp
269    void pos_command_cb(
270      const std_msgs::msg::Float64MultiArray::SharedPtr msg)
271  {
272      if (msg->data.size() != motor_count_ ||
273          !std::all_of(msg->data.begin(), msg->data.end(), [](double q) {return std::isfinite(q);})) {
274          RCLCPP_WARN(get_logger(), "invalid position command");
275          return;
276      }
278      std::lock_guard<std::mutex> lock(can_mutex);
280      const bool enabled = gravity_.teleoperation_enabled();
281      if (!enabled && !gravity_.has_usable_feedback()) {
282          return;
283      }
285      for (size_t i = 0; i < motor_count_; i++) {
287          double direction =
288              static_cast<double>(joint_directions_[i]);
290          double pos = msg->data[i];
291          pos = std::clamp(pos, pos_limits_min_[i], pos_limits_max_[i]);
293          control_datas_[i].angle = direction * pos;
294          control_datas_[i].speed = 0.0;
296          if (enabled) {
297              control_datas_[i].kp = 0.0;
298              control_datas_[i].kd = 0.0;
299          } else {
300              control_datas_[i].kp = kp_values_[i];
301              control_datas_[i].kd = kd_values_[i];
302          }
303      }
304  }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 269-276 | ROS 传入 Float64MultiArray。元素数必须等于电机数，且每个值有限。任一项无效时整条命令被丢弃，原缓存仍在。 |
| 278-283 | 锁住共享状态并查询当前模式。配置补偿且处于位置模式时，反馈缺失、过期或有故障会阻止接收新位置目标。 |
| 285-291 | 每轴先在 ROS 关节坐标内限位。例如 J2 输入 +1.6 rad，上限为 +1.39 rad，得到 +1.39 rad。 |
| 293-294 | 乘电机方向。J2 方向为 −1，因此写入 −1.39 rad，速度目标为零。 |
| 296-302 | 手动模式将 Kp 和 Kd 清零。位置模式恢复 YAML 中的 30 和 2。即使手动期间收到位置消息，也会更新角度字段，但位置环增益为零。 |
| 303-304 | 回调退出后锁释放。下一次发送线程运行才将缓存编码成 CAN 帧。这里没有位置指令超时清除逻辑。 |

<a id="mode"></a>

## 进入与退出手动遥操作 · [L306–346](src/motor_can_node.cpp#L306)

~~~cpp
306    void master_enable_cb(
307      const std_msgs::msg::Bool::SharedPtr msg)
308  {
309      const bool enabled = msg->data;
311      std::lock_guard<std::mutex> lock(can_mutex);
312      const auto mode = gravity_.set_teleoperation(enabled);
313      if (!mode) {
314          return;
315      }
317      for (size_t i = 0; i < motor_count_; ++i) {
319          if (!mode->restore_gains) {
320              // 遥操作或退出时反馈过期，保持零刚度、零阻尼。
321              control_datas_[i].kp = 0.0;
322              control_datas_[i].kd = 0.0;
323          } else {
324              // 退出补偿时保持实测姿态，避免回到对齐前的旧目标。
325              if (mode->hold_measured_pose) {
326                  control_datas_[i].angle = joint_directions_[i] * js.position[i];
327              }
328              control_datas_[i].kp = kp_values_[i];
329              control_datas_[i].kd = kd_values_[i];
330          }
331      }
333      if (enabled) {
334          RCLCPP_INFO(
335              get_logger(),
336              "Master teleoperation ENABLED: kp=0, kd=0"
337          );
338      } else {
339          RCLCPP_INFO(
340              get_logger(),
341              "Master teleoperation DISABLED: %s",
342              mode->restore_gains ? "restore default kp/kd" : "waiting for valid feedback"
343          );
344      }
345  }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 306-311 | 从 Bool 消息读取请求，在控制锁内切换。布尔值代表操作者请求，实际结果要看下一行。 |
| 312-315 | set_teleoperation 返回 optional。重复请求或补偿开启时反馈不满足进入条件，返回空，驱动保留当前增益。 |
| 317-322 | restore_gains 为 false 时六轴都设零刚度、零阻尼。进入拖动时如此，退出补偿但反馈失效时也如此。 |
| 323-327 | hold_measured_pose 为 true 时，用该轴最新实测 ROS 角乘电机方向写回位置目标，避免切回位置环时拉向旧对齐目标。 |
| 328-331 | 位置环恢复配置增益。补偿关闭时退出沿用最近的位置命令。补偿开启且反馈过期时，恢复增益要等后续有效位置指令。 |
| 333-345 | 日志显示是否已进入遥操作，或退出时是否恢复位置增益。看到 ENABLED 仍需结合补偿开关和故障状态判断实际输出。 |

<a id="rx"></a>

## 从 CAN 反馈还原主臂姿态 · [L347–397](src/motor_can_node.cpp#L347)

~~~cpp
347    void recv_loop() {
348      std::vector<bool> updated(motor_count_, false);
349      std::vector<pollfd> inputs;
350      for (int fd : sockets_) {
351        inputs.push_back({fd, POLLIN, 0});
352      }
354      struct can_frame frm;
355      while (run_recv_) {
356        if (poll(inputs.data(), inputs.size(), 10) <= 0) continue;
357        for (size_t bi = 0; bi < sockets_.size(); ++bi) {
358          if (!(inputs[bi].revents & POLLIN)) continue;
359          int n = recv(sockets_[bi], &frm, sizeof(frm), MSG_DONTWAIT);
360          if (n == sizeof(frm) && (frm.can_id & CAN_EFF_FLAG) &&
361              !(frm.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) && ((frm.can_id >> 24) & 0x1F) == 0x02 && frm.can_dlc == 8) {
362            uint8_t id = (frm.can_id >> 8) & 0xFF;
363            uint16_t key = (bi << 8) | id;
365            auto it = canid_to_index_.find(key);
366            if (it == canid_to_index_.end()) {
367              RCLCPP_WARN(this->get_logger(), "Frame not matched: key=0x%04X", key);
368              continue;
369            }
371            int idx = it->second;
373            uint16_t pr = (frm.data[0] << 8) | frm.data[1];
374            uint16_t vr = (frm.data[2] << 8) | frm.data[3];
375            uint16_t tr = (frm.data[4] << 8) | frm.data[5];
377            double direction = static_cast<double>(joint_directions_[idx]);
378            const auto& params = get_motor_params(motor_types_[idx]);
379            {
380              std::lock_guard<std::mutex> lock(can_mutex);
381              js.position[idx] = direction * (pr * (params.angle_max - params.angle_min) / 65535.0 + params.angle_min);
382              gravity_.on_feedback(idx, js.position[idx], ((frm.can_id >> 16) & 0x3F) != 0);
383            }
384            js.velocity[idx] = direction * (vr * (params.speed_max - params.speed_min) / 65535.0 + params.speed_min);
385            js.effort[idx]   = direction * (tr * (params.torque_max - params.torque_min) / 65535.0 + params.torque_min);
386            updated[idx] = true;
388            if (std::all_of(updated.begin(), updated.end(), [](bool u) { return u; })) {
389              js.header.stamp = now();
390              joint_pub_->publish(js);
391              std::fill(updated.begin(), updated.end(), false);
392            }
393          }
394        }
395      }
396    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 347-352 | updated 标记每个关节在本轮是否收到过帧。为各套接字登记 POLLIN，表示等待可读事件。 |
| 354-356 | 接收线程循环使用 poll 等待，单次最多等待 10 ms。只要有数据就可以提前返回。这一数值与补偿的 50 ms 超时各有用途。 |
| 357-361 | 检查可读事件，非阻塞接收，筛选完整的扩展数据帧，排除远程请求帧与错误帧。通信类型须为 0x02，数据区为 8 字节。 |
| 362-363 | 反馈帧从位 15～8 取设备 ID，与总线下标组合得到查找键。发送命令的设备 ID 在低 8 位，两种帧的字段位置不同。 |
| 365-371 | 查表得到关节下标。找不到时输出警告并跳过，防止把别的设备反馈写到已知轴。 |
| 373-375 | 每两个字节合成一个 uint16_t，分别得到角度 pr、速度 vr、反馈力矩 tr。此实现未解析反馈数据区末尾两个字节。 |
| 377-380 | 选择方向和该型号的线性量程，加锁保护位置与补偿反馈写入。 |
| 381 | 将 pr 线性映射到角度量程，乘方向得到 q_ros。第 252 行将输出力矩转回电机坐标，二者方向约定一致。 |
| 382-383 | 把下标、实测角和标识符位 21～16 是否非零传入补偿模块。控制器单独保存每轴接收时刻，计算力矩无需绕经 ROS 话题。 |
| 384-385 | 同样换算出 ROS 速度和反馈力矩。effort 是设备反馈，不能由它直接读出软件刚刚算出的重力前馈。 |
| 386-391 | 收齐所有轴后加 ROS 时间戳，发布一次 JointState 并重置标志。时间戳代表整组发布时刻，各轴可能来自不同采样时刻。 |
| 392-396 | 回到轮询。若某轴一直缺帧，整组发布会等待。其它轴的 CAN 反馈仍能逐条进入缓存。 |

<a id="enable"></a>

## 电机使能帧 · [L398–411](src/motor_can_node.cpp#L398)

~~~cpp
398    void enable_motor(int motor_id, int bus_idx) {
399      struct can_frame frame{};
400      frame.can_id = (0x03 << 24) | (motor_id & 0xFF);
401      frame.can_id |= CAN_EFF_FLAG;  // 扩展帧
402      frame.can_dlc = 8;
403      memset(frame.data, 0, 8);  // 有些电机允许状态数据填入，这里用全0
405      if (write(sockets_[bus_idx], &frame, sizeof(frame)) != sizeof(frame)) {
406          RCLCPP_ERROR(rclcpp::get_logger("motor_can_node"), "Failed to send enable frame for motor %d", motor_id);
407      } else {
408          RCLCPP_INFO(rclcpp::get_logger("motor_can_node"), "Sent enable frame for motor %d", motor_id);
409      }
410    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 398-403 | 以通信类型 0x03 和电机 ID 形成扩展帧，清零 8 字节数据区。第 120 行在启动时逐轴调用。 |
| 405-410 | 判断本机 write 是否写入完整帧，写入成功后打印 Sent enable frame。代码没有在此等待设备应答或检查运行模式。 |

<a id="zero"></a>

## 机械置零与保存 · [L412–452](src/motor_can_node.cpp#L412)

~~~cpp
412    int set_zero_position(uint8_t motor_id, int bus_idx) {
413      struct can_frame frm{};
414      frm.can_id = ((0x06 & 0x1F) << 24) | (motor_id & 0xFF);  // 通信类型 6 + 电机ID
415      frm.can_id |= CAN_EFF_FLAG;
416      frm.can_dlc = 8;
417      memset(frm.data, 0, 8);
418      frm.data[0] = 1;  // 启动机械零位设置
420      ssize_t nbytes = write(sockets_[bus_idx], &frm, sizeof(frm));
421      if (nbytes != sizeof(frm)) {
422        RCLCPP_WARN(this->get_logger(), "Failed to send zeroing cmd to motor %d", motor_id);
423        return -1;
424      }
426      return 0;
427    }
429    int save_motor_config(uint8_t motor_id, int bus_idx) {
430      struct can_frame frame{};
431      frame.can_id = ((0x16 & 0x1F) << 24) | (motor_id & 0xFF);  // 通信类型22 + 电机ID
432      frame.can_id |= CAN_EFF_FLAG;
433      frame.can_dlc = 8;
434      frame.data[0] = 0x01;
435      frame.data[1] = 0x02;
436      frame.data[2] = 0x03;
437      frame.data[3] = 0x04;
438      frame.data[4] = 0x05;
439      frame.data[5] = 0x06;
440      frame.data[6] = 0x07;
441      frame.data[7] = 0x08;
443      if (write(sockets_[bus_idx], &frame, sizeof(frame)) != sizeof(frame)) {
444        RCLCPP_WARN(this->get_logger(), "Failed to send save command to motor %d", motor_id);
445        return -1;
446      } else {
447        RCLCPP_INFO(this->get_logger(), "Sent save config command to motor %d", motor_id);
448      }
450      return 0;
451    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 412-418 | 设置通信类型 0x06，数据区首字节写 1，其余清零。发送后可能改变控制器的机械零位基准。 |
| 420-427 | 写入失败返回 −1，成功返回 0。调用方用这个返回值决定是否继续。 |
| 429-433 | 保存配置帧的通信类型为 0x16，即十进制 22。 |
| 434-441 | 将数据区固定写成 01 02 03 04 05 06 07 08。这是保存指令的内容，与关节角无关。 |
| 443-451 | 写入完整帧后打印保存日志并返回 0。这里没有读回校验。 |

<a id="param"></a>

## 写电机参数 · [L453–484](src/motor_can_node.cpp#L453)

~~~cpp
453    int set_motor_parameter(uint8_t motor_id, int bus_idx, uint16_t index, float value, char mode) {
454      struct can_frame frame{};
455      frame.can_id = ((0x12 & 0x1F) << 24) | (motor_id & 0xFF);  // 18 + 电机ID
456      frame.can_id |= CAN_EFF_FLAG;
457      frame.can_dlc = 8;
458      frame.data[0] = index;
459      frame.data[1] = index>>8;
460      frame.data[2] = 0x00;
461      frame.data[3] = 0x00;
463      if (mode == 'p')
464      {
465        memcpy(&frame.data[4], &value, 4);
466      }
467      else if (mode == 'j')
468      {
469        frame.data[4] = (uint8_t)value;
470        frame.data[5] = 0x00;
471        frame.data[6] = 0x00;
472        frame.data[7] = 0x00;
473      }
475      if (write(sockets_[bus_idx], &frame, sizeof(frame)) != sizeof(frame)) {
476        RCLCPP_WARN(this->get_logger(), "Failed to send set parameter command to motor %d", motor_id);
477        return -1;
478      } else {
479        RCLCPP_INFO(this->get_logger(), "Sent set parameter command to motor %d", motor_id);
480      }
482      return 0;
483    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 453-457 | 参数包括电机 ID、总线下标、参数索引、值和编码模式。通信类型 0x12 对应十进制 18。 |
| 458-461 | 索引低字节在前，字节 2、3 清零。若索引是 0x7029，前四字节为 29 70 00 00。 |
| 463-466 | 模式 p 用 memcpy 复制 float 的四个字节，沿用主机字节序。 |
| 467-473 | 模式 j 只写一个字节的整数值，其余三个字节清零。第 504 行实际使用这个分支。 |
| 475-483 | 写入失败时返回 −1。调用处只传入 j，函数本身未显式拒绝未知模式。 |

<a id="service"></a>

## 置零服务的执行顺序 · [L485–537](src/motor_can_node.cpp#L485)

~~~cpp
485    void handle_zero_service(
486      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
487      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
488      std::lock_guard<std::mutex> lock(can_mutex);
489      (void)request;
490      // 写入新的电机零位会改变 q_ros 的基准，因此要先停用补偿并重做零位标定。
491      if (gravity_.configured()) {
492        response->success = false;
493        response->message = "Disable gravity compensation before resetting motor zeros and recalibrate the model offsets.";
494        return;
495      }
496      int ret;
498      bool all_sent = true;
499      for (size_t i = 0; i < motor_count_; ++i) {
500        int bus_idx = motor_can_mapping_[i];
501        uint8_t motor_id = motor_ids_[i];
504        ret = set_motor_parameter(motor_id, bus_idx, 0x7029, 1, 'j');
505        rclcpp::sleep_for(std::chrono::milliseconds(1));
506        if(ret)
507        {
508          all_sent = false;
509          break;
510        }
512        ret = set_zero_position(motor_id, bus_idx);
513        rclcpp::sleep_for(std::chrono::milliseconds(1));
514        if(ret)
515        {
516          all_sent = false;
517          break;
518        }
520        ret = save_motor_config(motor_id, bus_idx);
521        rclcpp::sleep_for(std::chrono::milliseconds(1));
522        if(ret)
523        {
524          all_sent = false;
525          break;
526        }
527      }
529      if (all_sent) {
530        response->success = true;
531        response->message = "Zero position command sent to all motors.";
532      } else {
533        response->success = false;
534        response->message = "Failed to send some zero commands.";
535      }
536    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 485-489 | Trigger 请求没有附加参数。整个服务持有 can_mutex，包括内部等待时间，期间普通发送循环会被阻塞。 |
| 490-495 | 只要启动时已成功配置补偿，服务就拒绝置零。即使当前正在位置模式也会拒绝，因为置零会改变模型角度映射。 |
| 496-501 | 逐个取电机 ID 和总线，all_sent 记录写入过程是否出现失败。 |
| 504-510 | 首先向索引 0x7029 写整数 1，等 1 ms，失败就停止。源码没有解释该寄存器在不同固件中的含义。 |
| 512-518 | 请求将当前机械位置置零，再等待 1 ms 并检查返回值。 |
| 520-527 | 请求保存参数，再等待 1 ms 并检查返回值。任意步骤失败都会结束本轮循环，已写入的轴不会自动回滚。 |
| 529-536 | 返回 success 与 message。成功表示各次本地写入均成功，代码未逐轴读取保存后的零位。因此这里只作代码说明。 |

<a id="selftest"></a>

## 内置自测轨迹 · [L538–581](src/motor_can_node.cpp#L538)

~~~cpp
538    void traj_pos_command_cb(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
539      if (msg->data.size() != motor_count_) {
540        RCLCPP_WARN(get_logger(), "position command size mismatch");
541        return;
542      }
544      if (trajectory_running_.exchange(true)) return;
545      if (trajectory_thread_.joinable()) trajectory_thread_.join();
546      trajectory_thread_ = std::thread(&MotorCANNode::traj_position_control, this, msg);
547    }
549    void traj_position_control(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
550      const std::chrono::milliseconds cycle_time(20);
551      auto next_cycle = std::chrono::steady_clock::now();
552      std_msgs::msg::Float64MultiArray cmd_msg;
553      cmd_msg.data.resize(motor_count_, 0.0);
554      std::vector<float> target_pos;
556      target_pos.resize(motor_count_, 0.0);
557      for (size_t i = 0; i < motor_count_; ++i) {
558        target_pos[i] = msg->data[i];
559      }
561      const int num_steps = 300;
562      for (int count = 0; count <= num_steps && run_recv_ && rclcpp::ok(); ++count)
563      {
564        float phase = std::clamp<float>(float(count) / num_steps, 0, 1);
566        {
567          std::lock_guard<std::mutex> lock(can_mutex);
568          if (!gravity_.has_usable_feedback()) break;
569          for (int i = 0; i < motor_count_; i++) {
570            cmd_msg.data[i] = (1 - phase) * js.position[i] + phase * target_pos[i];
571          }
572        }
574        command_pub_->publish(cmd_msg);
576        next_cycle += cycle_time;
577        std::this_thread::sleep_until(next_cycle);
578      }
579      trajectory_running_ = false;
580    }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 538-542 | 接收一组目标角，先检查数组长度。第 272 行的普通位置回调还会检查数值是否有限。 |
| 544-547 | 原子 exchange 将运行标志置真并返回旧值。若已有自测正在执行，直接忽略本次请求。否则回收旧线程并启动新的插值线程。 |
| 549-553 | 周期 20 ms，名义频率 50 Hz。分配一组输出角度，初始计划时刻取单调时钟当前值。 |
| 554-559 | 将消息中的 double 目标拷入 float 数组，插值时使用该数组。 |
| 561-564 | 计数 0 到 300，共 301 个采样点。首末点计划相差 6 秒。运行标志或 ROS 上下文失效时提前退出。 |
| 566-568 | 锁内读取实测角。已配置补偿且反馈无效时中断自测。 |
| 569-572 | 每次都用最新实测角计算 (1−phase) × q_measured + phase × q_target。例如 phase=0.5，实测 0.4，目标 1.0，输出 0.7 rad。实际曲线随反馈变化。 |
| 574 | 解锁后将结果发到普通位置命令话题，随后经本节点第 126 行订阅进入位置回调。外部对齐也使用同一话题，两路同时发指令会交错更新缓存。 |
| 576-580 | 累加计划时刻并休眠，循环结束后清掉运行标志。末点发送后也会执行一次等待。 |

<a id="schedule"></a>

## 线程调度与 CPU 亲和性 · [L582–626](src/motor_can_node.cpp#L582)

~~~cpp
582  public:
583    void control_loop()
584    {
585      send_all_cmds();
586    }
587  };
589  int set_thread_priority(int target_prio) {
590    for (int prio = target_prio; prio >= 0; --prio) {
591        sched_param param{.sched_priority = prio};
592        int ret = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
593        if (ret == 0) {
594            std::cout << "sucess prio = " << prio << std::endl;
595            return prio;
596        }
597    }
598    // 最后尝试默认策略
599    sched_param param{.sched_priority = 0};
600    pthread_setschedparam(pthread_self(), SCHED_OTHER, &param);
601    std::cout << "use default prio : 0" << std::endl;
602    return 0;
603  }
605  void check_priority() {
606    int policy;
607    sched_param param;
608    pthread_getschedparam(pthread_self(), &policy, &param);
609    const char* policy_str = (policy == SCHED_FIFO) ? "SCHED_FIFO" :
610                             (policy == SCHED_OTHER) ? "SCHED_OTHER" : "UNKNOWN";
611    std::cout << "实际策略: " << policy_str << ", 实际优先级: " << param.sched_priority << std::endl;
612  }
614  void bind_to_cpu(int cpu_id) {
615    cpu_set_t cpuset;
616    CPU_ZERO(&cpuset);
617    CPU_SET(cpu_id, &cpuset);
618    pthread_t thread = pthread_self();
619    int ret = pthread_setaffinity_np(thread, sizeof(cpu_set_t), &cpuset);
620    if (ret != 0) {
621        std::cerr << "绑定CPU失败: " << strerror(errno) << std::endl;
622    } else {
623        std::cout << "线程绑定到CPU " << cpu_id << std::endl;
624    }
625  }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 582-587 | control_loop 是发送线程的公开入口，每调用一次发送一轮电机命令。 |
| 589-597 | 从要求的优先级开始向下尝试 SCHED_FIFO。pthread_setschedparam 返回 0 才算设置成功。 |
| 598-603 | 尝试失败后请求普通调度策略。第 640 行会再查看实际调度状态。 |
| 605-612 | 查询当前线程调度策略和优先级，输出 FIFO、OTHER 或 UNKNOWN。源码中请求 90 并不能保证运行时获得 90。 |
| 614-619 | 清空 CPU 集，仅设置给定逻辑 CPU，再设置当前线程的亲和性。main 在创建节点之前调用。 |
| 620-625 | 绑定失败只打印错误，程序继续。发送周期和 CPU 编号属于不同维度的设置。 |

<a id="main"></a>

## 程序入口与退出 · [L627–655](src/motor_can_node.cpp#L627)

~~~cpp
627  int main(int argc, char ** argv) {
628    bind_to_cpu(6);
629    rclcpp::init(argc, argv);
630    std::shared_ptr<MotorCANNode> node;
631    try {
632      node = std::make_shared<MotorCANNode>();
633    } catch (const std::exception & error) {
634      RCLCPP_FATAL(rclcpp::get_logger("motor_can_node"), "%s", error.what());
635      rclcpp::shutdown();
636      return 1;
637    }
638    std::thread high_pri_thread([node](){
639      set_thread_priority(90);
640      check_priority();
641      auto interval = std::chrono::duration<double>(1.0 / static_cast<double>(node->control_frequency_));
642      const auto cycle_time = std::chrono::duration_cast<FeedbackClock::duration>(interval);
643      auto next_cycle = std::chrono::steady_clock::now();
644      while(rclcpp::ok()){
645        node->control_loop();
646        next_cycle += cycle_time;
647  		  std::this_thread::sleep_until(next_cycle);
648      }
649    });
650    rclcpp::spin(node);
651    rclcpp::shutdown();
652    high_pri_thread.join();
653    return 0;
654  }
~~~

| 行号 | 执行过程与原因 |
|---|---|
| 627-629 | 先尝试绑定逻辑 CPU 6，再初始化 ROS 2。读者可以从此处沿调用栈回到第 44 行。 |
| 630-637 | 构造节点。异常时打印 FATAL、关闭 ROS 并返回 1。构造成功时已完成 CAN 使能请求并启动接收线程。 |
| 638-640 | 按值捕获共享指针，新线程持有节点生命周期。线程尝试设实时优先级 90 并输出实际值。 |
| 641-643 | 用 1/f 计算秒数，再转成单调时钟的 duration。当前 f=200 Hz，对应 0.005 s。next_cycle 初始化为当前时刻。 |
| 644-649 | 每轮调用 control_loop，累加计划周期后 sleep_until。若处理超时，可能紧接着执行下一轮。源码没有硬实时周期保证。 |
| 650 | 主线程执行 rclcpp::spin，处理三个订阅回调和一个服务回调。发送和接收线程与这些回调并行运行。 |
| 651-655 | 关闭上下文，等待发送线程结束，再随共享指针释放进入第 149 行析构函数。 |

<a id="gravity"></a>

## 重力补偿内部如何计算

位置控制阶段，驱动向电机发送角度、速度和增益。手动阶段，Kp、Kd 都设为零，主动支撑来自前馈力矩。可以用下面的简化关系理解三项作用，实际电流环由电机固件实现。

```text
τ_cmd ≈ Kp × (q_target − q) + Kd × (v_target − v) + τ_feedforward
```

[控制器](src/gravity_compensation_controller.cpp) 负责何时计算、何时撤销。[动力学实现](src/gravity_compensation.cpp#L90) 负责给定姿态时的力矩。令 d 为电机到 ROS 的方向，s 为 ROS 到 URDF 的方向，b 为模型零偏。各数组按轴对应，乘法表示逐元素计算。

```text
q_ros     = d × q_motor
q_urdf    = s × q_ros + b
τ_urdf    = computeGeneralizedGravity(model, data, q_urdf)
τ_ros     = ramp × clamp(scale × s × τ_urdf, −limit, +limit)
τ_motor   = d × τ_ros
```

1. **关节名决定索引。** 模型初始化时根据名字保存 idx_q 与 idx_v。第 102 行把各轴写入模型位置向量，第 121 行按广义速度索引取回对应力矩。即便两个数组顺序不同，也可以逐轴对应。
2. **姿态决定力臂。** 对固定基座，静止时抵消自重所需的广义力矩可写为重力势能对关节角的梯度。肩关节通常要承担后续多个连杆的重力矩，所以求 J2 时要传入整个姿态。第 112 行一次求解整组，算法没有读入关节速度、加速度或从臂测力。
3. **方向决定符号。** 由虚功相等，τ_ros × δq_ros = τ_urdf × δq_urdf。由于 δq_urdf = s × δq_ros，反向映射力矩时也乘 s。常量 b 的微分为零，所以不向力矩加偏移。主从对齐的偏移另用于两台机械臂之间的位置映射。
4. **力矩随时间渐入。** ramp = min(进入后经过的秒数 / 0.75, 1)。先按比例缩放再限幅，最后乘 ramp。渐入作用于接入阶段，持续拖动时每周期根据新姿态重算。它没有对每次姿态变化施加独立的力矩变化率约束。

### 手松开之后会发生什么

补偿足够准确、主臂已静止、没有其他外力时，前馈可抵消静态自重。若手松开前主臂还在运动，零阻尼指令不会主动把速度降至零。重力方向、质量和质心的误差、逐轴饱和或进入初期渐入不足，都可能留下净力矩。当前实现没有闭环锁定松手位置的机制。

| 状态 | Kp / Kd | 位置目标 | 前馈 |
|---|---|---|---|
| 启动后尚未收到指令 | 0 / 0 | 初始为零 | 0 |
| 已接受位置命令 | 30 / 2 | 经限位和换向 | 0 |
| 手动、补偿关闭 | 0 / 0 | 缓存可更新 | 0 |
| 手动、补偿开启且健康 | 0 / 0 | 缓存可更新 | 逐轴重力力矩 |
| 手动、补偿故障锁存且按钮按住 | 0 / teleop_kd_values | 位置环未接管 | 软件缓存清零 |
| 退出、补偿已配置且反馈有效 | 30 / 2 | 退出瞬间实测角 | 0 |
| 退出、补偿已配置且反馈异常 | 0 / 0 | 等待有效反馈及新位置指令 | 0 |
| 退出、补偿关闭 | 30 / 2 | 最近缓存的目标 | 0 |

无论是否启用补偿，任一轴缺帧、报告故障或反馈年龄超过 50 ms，都会影响整组姿态的可用性。进入前检查失败会拒绝切换。运行中故障会锁存，持续发送 true 也无法清除，须松开按钮并在连续健康 500 ms 后调用 `/master/reset_fault`。超时按本机收到每轴帧的单调时钟计算。这里的清零指软件准备下发的前馈值，CAN 断线时无法据此确认硬件已经执行。

<a id="example"></a>

## J2 数值算例 · 从反馈角算到 CAN ID

下面使用配置中的 J2 电机 ID 2、方向 −1 和 RS00 编码范围。模型方向、零偏、求解力矩与限幅均为演算假设，方便手算核对。

| 步骤 | 代入过程 | 结果 |
|---|---|---|
| 电机测角 | 假设解码后为 −0.40 rad，忽略测角量化误差 | q_motor = −0.40 rad |
| L381 | −1 × (−0.40) | q_ros = +0.40 rad |
| 模型换算 | 假设 s = +1，b = −0.10 rad | q_urdf = +0.30 rad |
| 整臂求解 | 假设该姿态下 J2 需要 +2.40 N·m | τ_urdf = +2.40 N·m |
| 缩放和限幅 | 假设 scale = 1，上限 2.00 N·m | +2.00 N·m |
| 渐入 | 已过 0.375 s，ramp = 0.5 | τ_ros = +1.00 N·m |
| L252 | −1 × (+1.00) | τ_motor = −1.00 N·m |
| L241 | 截去 (−1 + 14) × 65535 / 28 的小数部分 | 30426，即 0x76DA |
| L242 | 类型 0x01，力矩 0x76DA，电机 0x02 | 29 位标识符 0x0176DA02 |
| L253 | 设置 SocketCAN 的 CAN_EFF_FLAG | Linux can_id 字段为 0x8176DA02 |

检查方向时可把一个关节的反馈和前馈都换回 ROS 方向再比较。此例中电机收到负力矩，换回 ROS 方向为正。判断能否抵消重力还须知道该姿态下真实的重力方向。

<a id="handoff"></a>

## 接口与变更边界

| 需要核查的行为 | 驱动入口 | 具体实现 |
|---|---|---|
| 读取参数、检查模型和力矩量程 | L73–88 | [configure](src/gravity_compensation_controller.cpp#L10) |
| 逐轴缓存反馈、记录接收时刻和故障 | L382 | [on_feedback](src/gravity_compensation_controller.cpp) |
| 模式切换与退出策略 | L312–329 | [set_teleoperation](src/gravity_compensation_controller.cpp) |
| 使用关节角求重力 | L248 | [compute](src/gravity_compensation.cpp#L90) |
| 取出电机方向的力矩、处理发送异常 | L252、264 | [motor_torque 与 on_send_failure](src/gravity_compensation_controller.cpp) |
| 配置入口、模型标定和测试 | 启动时读取 | [启动文件](launch/motor_can.launch.py) · [参数](config/motor_config.yaml) · [测试](test/test_gravity_compensation.cpp) |

**与基线 e840aed 对照。** 原始驱动已具备电机使能、收发帧、位置命令、手动零增益、置零和自测。原版位置回调将前馈写为零，当前版本由发送线程在 L252 统一填入。重力模块另接管了模式状态、反馈时效、故障锁存和退出保持策略。原版五参数编码、各型号量程和自测插值公式沿用至今。

同一批修改还涉及驱动自身的参数和 socket 校验、接收轮询、线程回收及并发自测限制。评审重力算法时可集中看模型、控制器和上表的接入点。评审嵌入式运行行为时还应检查这些线程与通信变化。

以下命令只读取本机文件，方便打开文档后对照当前工作区。第一条 diff 覆盖工作区相对基线的已跟踪改动，包括已进入暂存区的修改。

```bash
cd /home/likunwei/ws_master_arm/src/motor_can_ros2
git diff e840aed -- src/motor_can_node.cpp
nl -ba src/motor_can_node.cpp | sed -n '245,396p'
sha256sum src/motor_can_node.cpp
```
