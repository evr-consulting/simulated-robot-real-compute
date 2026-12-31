// ROS 2 node of the safety gate: cmd_vel_raw -> [gate] -> cmd_vel.
//
// All the decision logic lives in evr_safety::step (a pure function, tested without ROS). This
// node only reads the inputs, timestamps their arrival, calls step(), and publishes the command,
// the status and the log.
//
// Clock: std::chrono::steady_clock (and a wall timer), deliberately independent of /clock. If the
// simulation (or a `ros2 bag play`) stops, the ROS clock stops too and the timeouts could never
// expire. Consequence: timeouts are in REAL seconds; with a slow simulation (real-time factor < 1),
// use longer timeouts.
//
// Not tested on a physical robot (see SAFETY.md).

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "evr_safety/auto_ack.hpp"
#include "evr_safety/gate_core.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialized_message.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/time.h"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace evr_safety
{
namespace
{

double steady_now_s()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

const char * level_name(Level l)
{
  switch (l) {
    case Level::OK: return "OK";
    case Level::WARN: return "WARN";
    default: return "ERROR";
  }
}

std::string join(const std::vector<std::string> & v, const char * sep)
{
  std::string s;
  for (size_t k = 0; k < v.size(); ++k) {
    if (k) {
      s += sep;
    }
    s += v[k];
  }
  return s;
}

std::string expand_home(const std::string & path)
{
  if (!path.empty() && path[0] == '~') {
    if (const char * home = std::getenv("HOME")) {
      return std::string(home) + path.substr(1);
    }
  }
  return path;
}

std::string fmt(const char * f, double v)
{
  char buf[64];
  std::snprintf(buf, sizeof buf, f, v);
  return buf;
}

}  // namespace

class SafetyGateNode : public rclcpp::Node
{
public:
  SafetyGateNode()
  : rclcpp::Node("safety_gate")
  {
    // --- parameters -----------------------------------------------------
    const auto cmd_in = declare_parameter<std::string>("cmd_in_topic", "cmd_vel_raw");
    const auto cmd_out = declare_parameter<std::string>("cmd_out_topic", "cmd_vel");
    const auto lidar_topic = declare_parameter<std::string>("lidar_topic", "/point_cloud");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    tf_parent_ = declare_parameter<std::string>("tf_parent", "odom");
    tf_child_ = declare_parameter<std::string>("tf_child", "base_link");
    double rate_hz = number("rate_hz", 20.0);
    const Params defaults;
    params_.lidar_timeout_s = number("lidar_timeout_s", defaults.lidar_timeout_s);
    params_.odom_timeout_s = number("odom_timeout_s", defaults.odom_timeout_s);
    params_.tf_timeout_s = number("tf_timeout_s", defaults.tf_timeout_s);
    params_.cmd_timeout_s = number("cmd_timeout_s", defaults.cmd_timeout_s);
    params_.max_linear = number("max_linear", defaults.max_linear);
    params_.max_angular = number("max_angular", defaults.max_angular);
    const auto log_dir = declare_parameter<std::string>("log_dir", "~/evr_runs/safety");
    // SIMULATION ONLY. 0.0 = off (default): only a human acknowledgement releases the gate.
    auto_ack_ = AutoAck(number("auto_ack_after_s", 0.0));
    if (auto_ack_.enabled()) {
      RCLCPP_WARN(
        get_logger(),
        "AUTOMATIC ACKNOWLEDGEMENT ON (simulation only): the gate releases itself after %g s of "
        "healthy inputs. Never use this on a physical robot.", auto_ack_.delay_s());
    }
    if (!(rate_hz > 0.0)) {
      RCLCPP_WARN(get_logger(), "rate_hz must be above zero, using 20 Hz");
      rate_hz = 20.0;
    }

    open_log(expand_home(log_dir));

    // --- TF -------------------------------------------------------------
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    // --- inputs ---------------------------------------------------------
    // Serialized callbacks: the messages are not deserialized (the cloud is heavy); only their
    // arrival matters.
    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      lidar_topic, rclcpp::SensorDataQoS(),
      [this](std::shared_ptr<rclcpp::SerializedMessage>) {
        std::lock_guard<std::mutex> lk(mtx_);
        lidar_rx_ = steady_now_s();
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(),
      [this](std::shared_ptr<rclcpp::SerializedMessage>) {
        std::lock_guard<std::mutex> lk(mtx_);
        odom_rx_ = steady_now_s();
      });
    tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100),
      [this](std::shared_ptr<rclcpp::SerializedMessage>) {
        std::lock_guard<std::mutex> lk(mtx_);
        tf_rx_ = steady_now_s();
      });
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_in, rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        cmd_ = {msg->linear.x, msg->linear.y, msg->angular.z};
        cmd_rx_ = steady_now_s();
      });

    // --- outputs --------------------------------------------------------
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_out, rclcpp::QoS(10));
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      "/safety/status", rclcpp::QoS(10));
    // At shutdown (Ctrl-C, SIGTERM) rclcpp closes the context BEFORE the destructor runs, so a zero
    // command published from the destructor would be lost. A pre-shutdown callback runs while the
    // context is still valid. From then on the output is forced to zero.
    shutdown_cb_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this] {
        stopping_ = true;
        publish_zero();
        // Let the middleware send it before the context is torn down.
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      });
    ack_srv_ = create_service<std_srvs::srv::Trigger>(
      "/safety/acknowledge",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        std::lock_guard<std::mutex> lk(mtx_);
        auto ev = evaluate(true);
        publish(ev.first, ev.second);
        const std::string result = ev.second.ack_result.value_or("no-op");
        response->success = (result == "accepted");
        response->message = result;
        log_event("ack", ev.second.level, ev.second.reasons, result);
      });

    // A wall timer, not a ROS-time timer: it keeps ticking when /clock stops.
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate_hz)),
      [this] {on_timer();});

    RCLCPP_INFO(
      get_logger(), "safety_gate ready: %s -> %s, starting LATCHED (call /safety/acknowledge)",
      cmd_in.c_str(), cmd_out.c_str());
  }

  ~SafetyGateNode() override
  {
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_cb_);
    publish_zero();  // normal destruction without a shutdown (best effort)
  }

private:
  using Evaluation = std::pair<Inputs, Output>;

  // A number that may be written as an integer in a YAML file (1 instead of 1.0).
  double number(const std::string & name, double def)
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.dynamic_typing = true;
    declare_parameter(name, rclcpp::ParameterValue(def), d);
    const auto p = get_parameter(name);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      return static_cast<double>(p.as_int());
    }
    return p.as_double();
  }

  bool tf_ok()
  {
    try {
      // With an error string, tf2 reports an unknown frame there instead of logging a warning
      // at each call (the frames do not exist until the first /tf arrives).
      std::string why;
      return tf_buffer_->canTransform(tf_parent_, tf_child_, tf2::TimePointZero, &why);
    } catch (const std::exception &) {
      return false;  // unknown frame names and other TF errors count as "not resolved"
    }
  }

  Evaluation evaluate(bool ack)
  {
    Inputs in;
    in.now = steady_now_s();
    in.lidar_rx = lidar_rx_;
    in.odom_rx = odom_rx_;
    in.tf_rx = tf_rx_;
    in.tf_ok = tf_ok();
    in.cmd_rx = cmd_rx_;
    in.cmd = cmd_;
    in.ack = ack;
    Output out;
    try {
      auto r = step(params_, state_, in);
      state_ = r.first;
      out = r.second;
    } catch (const std::exception & e) {  // fail-safe: any internal error stops
      RCLCPP_ERROR(get_logger(), "internal error, stopping: %s", e.what());
      state_ = State{true, {"INTERNAL_ERROR"}};
      out = Output{Level::ERROR, {"INTERNAL_ERROR"}, {0.0, 0.0, 0.0}, std::nullopt};
    }
    return {in, out};
  }

  void publish_zero() noexcept
  {
    try {
      cmd_pub_->publish(geometry_msgs::msg::Twist());
    } catch (...) {
    }
  }

  void on_timer()
  {
    if (stopping_) {
      return;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    auto ev = evaluate(false);
    // Optional, simulation only. The helper decides when to try; the core still decides whether the
    // acknowledgement is accepted (healthy inputs and zero command), as for the service call.
    const bool healthy = health_faults(params_, ev.first).empty();
    if (auto_ack_.due(ev.first.now, healthy, state_.latched)) {
      ev = evaluate(true);
      const std::string result = ev.second.ack_result.value_or("no-op");
      log_event("auto_ack", ev.second.level, ev.second.reasons, result);
      RCLCPP_WARN(
        get_logger(), "automatic acknowledgement (simulation only): %s", result.c_str());
    }
    publish(ev.first, ev.second);
  }

  void publish(const Inputs & in, const Output & out)
  {
    if (stopping_) {
      publish_zero();
      return;
    }
    geometry_msgs::msg::Twist twist;
    twist.linear.x = out.cmd_out[0];
    twist.linear.y = out.cmd_out[1];
    twist.angular.z = out.cmd_out[2];
    cmd_pub_->publish(twist);

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.level = static_cast<uint8_t>(out.level);  // OK 0, WARN 1, ERROR 2: same numbers
    status.name = "safety_gate";
    status.message = out.reasons.empty() ? "OK" : join(out.reasons, ",");
    status.hardware_id = "evr_safety";

    auto kv = [](const std::string & k, const std::string & v) {
        diagnostic_msgs::msg::KeyValue e;
        e.key = k;
        e.value = v;
        return e;
      };
    auto age = [&in](const std::optional<double> & rx) {
        return rx ? fmt("%.3f", in.now - *rx) : std::string("never");
      };
    status.values = {
      kv("latched", state_.latched ? "True" : "False"),
      kv("lidar_age_s", age(in.lidar_rx)),
      kv("odom_age_s", age(in.odom_rx)),
      kv("tf_age_s", age(in.tf_rx)),
      kv("cmd_age_s", age(in.cmd_rx)),
      kv("auto_ack_after_s", auto_ack_.enabled() ? fmt("%g", auto_ack_.delay_s()) : "off"),
    };
    status_pub_->publish(status);

    const auto key = std::make_pair(out.level, out.reasons);
    if (!last_logged_ || *last_logged_ != key) {
      last_logged_ = key;
      log_event("state", out.level, out.reasons, "");
    }
  }

  // CSV log (one line at each state change) ------------------------------
  void open_log(const std::string & directory)
  {
    try {
      std::filesystem::create_directories(directory);
      const std::time_t t = std::time(nullptr);
      std::tm tm{};
      localtime_r(&t, &tm);
      char stamp[32];
      std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", &tm);
      const std::string path = directory + "/safety_events_" + stamp + ".csv";
      log_file_.open(path);
      if (!log_file_) {
        throw std::runtime_error("cannot open " + path);
      }
      log_file_ << "t_epoch,time_iso,kind,level,reasons,detail\n";
      log_file_.flush();
      RCLCPP_INFO(get_logger(), "event log: %s", path.c_str());
    } catch (const std::exception & e) {
      if (log_file_.is_open()) {
        log_file_.close();
      }
      RCLCPP_WARN(get_logger(), "log disabled: %s", e.what());
    }
  }

  void log_event(
    const std::string & kind, Level level, const std::vector<std::string> & reasons,
    const std::string & detail)
  {
    if (!log_file_.is_open()) {
      return;
    }
    const auto now = std::chrono::system_clock::now();
    const double epoch = std::chrono::duration<double>(now.time_since_epoch()).count();
    const std::time_t secs = std::chrono::system_clock::to_time_t(now);
    const int ms = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
    std::tm tm{};
    localtime_r(&secs, &tm);
    char base[32];
    std::strftime(base, sizeof base, "%Y-%m-%dT%H:%M:%S", &tm);
    char iso[48];
    std::snprintf(iso, sizeof iso, "%s.%03d", base, ms);
    log_file_ << fmt("%.3f", epoch) << ',' << iso << ',' << kind << ',' << level_name(level) << ','
              << join(reasons, "|") << ',' << detail << '\n';
    log_file_.flush();
  }

  Params params_;
  State state_;
  AutoAck auto_ack_;
  std::string tf_parent_, tf_child_;

  std::mutex mtx_;
  std::atomic<bool> stopping_{false};
  rclcpp::PreShutdownCallbackHandle shutdown_cb_;
  std::optional<double> lidar_rx_, odom_rx_, tf_rx_, cmd_rx_;
  Vec3 cmd_{0.0, 0.0, 0.0};
  std::optional<std::pair<Level, std::vector<std::string>>> last_logged_;
  std::ofstream log_file_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ack_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace evr_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<evr_safety::SafetyGateNode>();
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
