// cmd_vel_mux: single gate between every velocity source and the Create 3 base.
//
//  * Priority inputs (e.g. joy > teleop > nav). An input is active while it keeps
//    publishing; it expires after its timeout (Wi-Fi drop / crashed node => stop).
//  * Speed limits on the output.
//  * E-stop: std_msgs/Bool on `estop` (latched). true => zero output until false.
//  * Collision guard: LaserScan points inside the robot's travel corridor reduce
//    and finally zero the linear speed in that direction. Rotation stays allowed
//    so the robot can always turn away. To avoid stop-and-go jerking:
//      - clearance is the guard_min_points-th closest corridor point (one noisy ray
//        cannot block the robot),
//      - a blocked direction stays blocked until clearance > stop + guard_hysteresis,
//      - the speed scale drops at once but recovers at most guard_release_rate per second.
//  * When nothing is active it sends a few zero commands then goes silent, so it
//    does not fight Create 3 actions (dock/undock) that drive the base themselves.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;
using Twist = geometry_msgs::msg::Twist;

namespace
{
bool finite_twist(const Twist & t)
{
  for (double v : {t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z}) {
    if (!std::isfinite(v)) {return false;}
  }
  return true;
}
}  // namespace

class CmdVelMux : public rclcpp::Node
{
public:
  CmdVelMux()
  : Node("cmd_vel_mux")
  {
    const auto names = declare_parameter<std::vector<std::string>>(
      "input_names", {"joy", "teleop", "nav"});
    const auto topics = declare_parameter<std::vector<std::string>>(
      "input_topics", {"cmd_vel_joy", "cmd_vel_teleop", "cmd_vel_nav_smoothed"});
    const auto timeouts = declare_parameter<std::vector<double>>(
      "input_timeouts", {0.5, 0.5, 0.5});
    if (names.empty() || names.size() != topics.size() || names.size() != timeouts.size()) {
      throw std::invalid_argument("input_names/input_topics/input_timeouts must have equal size");
    }
    const auto output = declare_parameter<std::string>("output_topic", "cmd_vel");
    const double rate = declare_parameter<double>("rate", 20.0);
    max_linear_ = declare_parameter<double>("max_linear", 0.30);
    max_angular_ = declare_parameter<double>("max_angular", 1.9);
    guard_ = declare_parameter<bool>("collision_guard", true);
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "scan");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    robot_radius_ = declare_parameter<double>("robot_radius", 0.18);
    corridor_margin_ = declare_parameter<double>("corridor_margin", 0.05);
    stop_distance_ = declare_parameter<double>("stop_distance", 0.10);
    slow_distance_ = declare_parameter<double>("slow_distance", 0.45);
    scan_timeout_ = declare_parameter<double>("scan_timeout", 0.5);
    min_points_ = declare_parameter<int>("guard_min_points", 3);
    hysteresis_ = declare_parameter<double>("guard_hysteresis", 0.03);
    release_rate_ = declare_parameter<double>("guard_release_rate", 1.0);
    if (min_points_ < 1 || hysteresis_ < 0.0 || release_rate_ <= 0.0) {
      throw std::invalid_argument("guard_min_points >= 1, guard_hysteresis >= 0, guard_release_rate > 0");
    }
    period_ = 1.0 / rate;
    for (double v : {rate, max_linear_, max_angular_, robot_radius_, slow_distance_, scan_timeout_}) {
      if (!std::isfinite(v) || v <= 0.0) {throw std::invalid_argument("rates/limits must be > 0");}
    }
    if (stop_distance_ < 0.0 || stop_distance_ >= slow_distance_) {
      throw std::invalid_argument("require 0 <= stop_distance < slow_distance");
    }

    out_pub_ = create_publisher<Twist>(output, rclcpp::QoS(10));
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "~/active", rclcpp::QoS(1).transient_local());

    inputs_.resize(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
      if (!std::isfinite(timeouts[i]) || timeouts[i] <= 0.0) {
        throw std::invalid_argument("input timeout must be > 0: " + names[i]);
      }
      inputs_[i].name = names[i];
      inputs_[i].timeout = rclcpp::Duration::from_seconds(timeouts[i]);
      inputs_[i].sub = create_subscription<Twist>(
        topics[i], rclcpp::QoS(10), [this, i](Twist::ConstSharedPtr msg) {
          if (!finite_twist(*msg)) {return;}
          inputs_[i].cmd = *msg;
          inputs_[i].stamp = now();
          inputs_[i].seen = true;
        });
      RCLCPP_INFO(get_logger(), "input %zu (priority %zu): %s <- %s", i, i,
        names[i].c_str(), inputs_[i].sub->get_topic_name());
    }

    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "estop", rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        if (m->data != estop_) {
          RCLCPP_WARN(get_logger(), "E-STOP %s", m->data ? "ENGAGED" : "released");
        }
        estop_ = m->data;
      });

    if (guard_) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
      scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr s) {on_scan(*s);});
    }

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] {tick();});
  }

  void stop()
  {
    if (rclcpp::ok()) {out_pub_->publish(Twist{});}
  }

private:
  struct Input
  {
    std::string name;
    rclcpp::Duration timeout{0, 0};
    rclcpp::Time stamp;
    Twist cmd;
    bool seen{false};
    rclcpp::Subscription<Twist>::SharedPtr sub;
  };

  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    if (!lidar_tf_ || lidar_frame_ != scan.header.frame_id) {
      try {
        const auto t = tf_buffer_->lookupTransform(base_frame_, scan.header.frame_id,
            tf2::TimePointZero);
        const auto & q = t.transform.rotation;
        lidar_tf_ = std::array<double, 3>{t.transform.translation.x, t.transform.translation.y,
          std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
        lidar_frame_ = scan.header.frame_id;
        RCLCPP_INFO(get_logger(), "collision guard: %s -> %s = (%.3f, %.3f, %.3f rad)",
          base_frame_.c_str(), lidar_frame_.c_str(), (*lidar_tf_)[0], (*lidar_tf_)[1],
          (*lidar_tf_)[2]);
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "collision guard waiting for TF %s -> %s: %s", base_frame_.c_str(),
          scan.header.frame_id.c_str(), e.what());
        return;
      }
    }
    const auto [tx, ty, tyaw] = *lidar_tf_;
    const double c = std::cos(tyaw), s = std::sin(tyaw);
    const double half_width = robot_radius_ + corridor_margin_;
    std::vector<double> front_hits, back_hits;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {continue;}
      const double a = scan.angle_min + i * scan.angle_increment;
      const double lx = r * std::cos(a), ly = r * std::sin(a);
      const double x = tx + c * lx - s * ly;
      const double y = ty + s * lx + c * ly;
      if (std::hypot(x, y) < robot_radius_) {continue;}  // own body / tower posts
      if (std::abs(y) > half_width) {continue;}
      // Clearance from the robot's circular edge along the travel direction.
      const double edge = std::sqrt(std::max(0.0, robot_radius_ * robot_radius_ - y * y));
      if (x > 0) {front_hits.push_back(x - edge);} else {back_hits.push_back(-x - edge);}
    }
    clear_front_ = nth_closest(front_hits);
    clear_back_ = nth_closest(back_hits);
    scan_stamp_ = now();
  }

  double nth_closest(std::vector<double> & hits) const
  {
    const size_t n = static_cast<size_t>(min_points_);
    if (hits.size() < n) {return std::numeric_limits<double>::infinity();}
    std::nth_element(hits.begin(), hits.begin() + (n - 1), hits.end());
    return hits[n - 1];
  }

  // Raw scale with hysteresis on the blocked state of one direction.
  double guard_scale(double clearance, bool & blocked) const
  {
    blocked = blocked ? clearance <= stop_distance_ + hysteresis_ : clearance <= stop_distance_;
    if (blocked) {return 0.0;}
    if (clearance >= slow_distance_) {return 1.0;}
    // Keep at least 20% so the robot can creep up to the stop line.
    const double k = (clearance - stop_distance_) / (slow_distance_ - stop_distance_);
    return 0.2 + 0.8 * k;
  }

  void tick()
  {
    const auto t = now();
    const Input * active = nullptr;
    for (const auto & in : inputs_) {
      if (in.seen && (t - in.stamp) <= in.timeout) {active = &in; break;}
    }
    std::string state = estop_ ? "estop" : (active ? active->name : "idle");

    Twist out;
    if (active && !estop_) {
      out.linear.x = std::clamp(active->cmd.linear.x, -max_linear_, max_linear_);
      out.angular.z = std::clamp(active->cmd.angular.z, -max_angular_, max_angular_);
      if (guard_) {
        const bool fresh = scan_stamp_.nanoseconds() > 0 &&
          (t - scan_stamp_).seconds() <= scan_timeout_;
        double k = 0.0;
        if (fresh) {
          const bool forward = out.linear.x >= 0;
          const double raw = guard_scale(forward ? clear_front_ : clear_back_,
              forward ? blocked_front_ : blocked_back_);
          double & filtered = forward ? k_front_ : k_back_;
          // Slow down immediately, speed up gradually.
          filtered = raw <= filtered ? raw : std::min(raw, filtered + release_rate_ * period_);
          k = filtered;
        }
        if (out.linear.x != 0.0 && k < 1.0) {
          state += fresh ? (k == 0.0 ? "+blocked" : "+slowed") : "+no_scan";
          if (k == 0.0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
              fresh ? "obstacle in path: linear motion blocked" :
              "scan stale: linear motion blocked");
          }
        }
        out.linear.x *= k;
      }
      zeros_left_ = 3;
      out_pub_->publish(out);
    } else if (zeros_left_ > 0 || estop_) {
      // E-stop keeps streaming zeros; otherwise send a short burst then go quiet.
      if (zeros_left_ > 0) {--zeros_left_;}
      out_pub_->publish(Twist{});
    }

    if (state != last_state_) {
      std_msgs::msg::String m;
      m.data = state;
      status_pub_->publish(m);
      RCLCPP_INFO(get_logger(), "state: %s", state.c_str());
      last_state_ = state;
    }
  }

  std::vector<Input> inputs_;
  rclcpp::Publisher<Twist>::SharedPtr out_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::optional<std::array<double, 3>> lidar_tf_;
  std::string lidar_frame_, base_frame_, last_state_;
  double max_linear_{}, max_angular_{}, robot_radius_{}, corridor_margin_{};
  double stop_distance_{}, slow_distance_{}, scan_timeout_{};
  double clear_front_{std::numeric_limits<double>::infinity()};
  double clear_back_{std::numeric_limits<double>::infinity()};
  int min_points_{3};
  double hysteresis_{0.03}, release_rate_{1.0}, period_{0.05};
  double k_front_{1.0}, k_back_{1.0};
  bool blocked_front_{false}, blocked_back_{false};
  rclcpp::Time scan_stamp_{0, 0, RCL_ROS_TIME};
  bool guard_{true}, estop_{false};
  int zeros_left_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<CmdVelMux>();
    // Send a final zero before the context goes down (Ctrl+C / SIGTERM).
    node->get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [weak = std::weak_ptr<CmdVelMux>(node)] {if (auto n = weak.lock()) {n->stop();}});
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("cmd_vel_mux"), "%s", e.what());
    code = 1;
  }
  if (rclcpp::ok()) {rclcpp::shutdown();}
  return code;
}
