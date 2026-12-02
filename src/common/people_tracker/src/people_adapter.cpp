// Ground-truth people source: simulator /human_states (social_nav_msgs/Agents) -> /people
// (social_nav_msgs/People: name = id, position x/y, velocity vx/vy). Same outputs as the leg
// tracker, so the navigation stack does not care which one runs:
//   /people          the simulated people the LiDAR can see (exact positions and velocities,
//                    but a person hidden behind a wall, furniture or another person is left out,
//                    as for a real sensor). line_of_sight:=false publishes every person.
//   /scan_filtered   /scan without the returns within person_clear_radius of a person, so the
//                    costmap obstacle layers see walls and furniture but not the people
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "social_nav_msgs/msg/agents.hpp"
#include "social_nav_msgs/msg/people.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class PeopleAdapter : public rclcpp::Node
{
public:
  PeopleAdapter()
  : Node("people_adapter"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    frame_ = declare_parameter<std::string>("frame_id", "");   // '' keeps the source frame
    person_clear_radius_ = declare_parameter<double>("person_clear_radius", 0.4);
    line_of_sight_ = declare_parameter<bool>("line_of_sight", true);
    person_radius_ = declare_parameter<double>("person_radius", 0.25);       // body half-width
    visibility_margin_ = declare_parameter<double>("visibility_margin", 0.4);  // ray may stop this far in front
    pub_ = create_publisher<social_nav_msgs::msg::People>("people", 5);
    filtered_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      declare_parameter<std::string>("filtered_scan_topic", "scan_filtered"), rclcpp::SensorDataQoS());
    sub_ = create_subscription<social_nav_msgs::msg::Agents>(
      "human_states", 5, [this](const social_nav_msgs::msg::Agents::SharedPtr msg) {onAgents(msg);});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      declare_parameter<std::string>("scan_topic", "scan"), rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr scan) {onScan(*scan);});
  }

private:
  void onAgents(const social_nav_msgs::msg::Agents::SharedPtr & msg)
  {
    agents_ = msg;
    social_nav_msgs::msg::People out;
    out.header = msg->header;
    if (!frame_.empty()) {
      out.header.frame_id = frame_;
    }
    out.people.reserve(msg->agents.size());
    for (const auto & agent : msg->agents) {
      if (line_of_sight_ && !visible(agent.position.position.x, agent.position.position.y)) {
        continue;
      }
      social_nav_msgs::msg::Person person;
      person.name = std::to_string(agent.id);
      person.position.x = agent.position.position.x;
      person.position.y = agent.position.position.y;
      person.velocity.x = agent.velocity.linear.x;
      person.velocity.y = agent.velocity.linear.y;
      person.reliability = 1.0;
      out.people.push_back(person);
    }
    pub_->publish(out);
  }

  // A person is visible when at least one LiDAR ray across their body reaches them: the ray's
  // return is not more than visibility_margin in front of the person's centre (it hit the person
  // or something behind), or there is no return although the person is within range.
  bool visible(double px, double py) const
  {
    if (!scan_) {
      return false;   // no scan yet: nothing is seen
    }
    const double dx = px - sensor_x_, dy = py - sensor_y_;
    const double d = std::hypot(dx, dy);
    if (d > scan_->range_max) {
      return false;
    }
    if (d <= person_radius_) {
      return true;
    }
    const double bearing = std::atan2(dy, dx) - sensor_yaw_;
    const double half = std::asin(std::min(1.0, person_radius_ / d));
    const double inc = std::abs(scan_->angle_increment);
    const auto n = static_cast<long>(scan_->ranges.size());
    if (n == 0 || inc <= 0.0) {
      return false;
    }
    for (double a = bearing - half; a <= bearing + half + 1e-9; a += inc) {
      // Wrap into the scan's angular interval.
      double rel = std::remainder(a - scan_->angle_min, 2.0 * M_PI);
      if (rel < 0.0) {
        rel += 2.0 * M_PI;
      }
      const long i = std::lround(rel / inc);
      if (i < 0 || i >= n) {
        continue;
      }
      const double r = scan_->ranges[static_cast<std::size_t>(i)];
      if (std::isnan(r) || r < scan_->range_min) {
        continue;
      }
      if (!std::isfinite(r) || r >= d - visibility_margin_) {
        return true;
      }
    }
    return false;
  }

  void onScan(const sensor_msgs::msg::LaserScan & scan)
  {
    auto filtered = scan;
    if (agents_ && !agents_->agents.empty()) {
      double sx, sy, syaw;
      try {
        const auto t = tf_buffer_.lookupTransform(agents_->header.frame_id, scan.header.frame_id,
            tf2::TimePointZero);
        const auto & q = t.transform.rotation;
        sx = t.transform.translation.x;
        sy = t.transform.translation.y;
        syaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        scan_ = std::make_shared<sensor_msgs::msg::LaserScan>(scan);
        sensor_x_ = sx;
        sensor_y_ = sy;
        sensor_yaw_ = syaw;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "scan filter: %s", ex.what());
        filtered_pub_->publish(filtered);
        return;
      }
      const double r2 = person_clear_radius_ * person_clear_radius_;
      for (std::size_t i = 0; i < filtered.ranges.size(); ++i) {
        const double r = filtered.ranges[i];
        if (!std::isfinite(r)) {
          continue;
        }
        const double a = scan.angle_min + scan.angle_increment * static_cast<double>(i) + syaw;
        const double x = sx + r * std::cos(a), y = sy + r * std::sin(a);
        for (const auto & agent : agents_->agents) {
          const double dx = x - agent.position.position.x, dy = y - agent.position.position.y;
          if (dx * dx + dy * dy < r2) {
            // "No return": the obstacle layer (inf_is_valid) clears along this ray.
            filtered.ranges[i] = std::numeric_limits<float>::infinity();
            break;
          }
        }
      }
    }
    filtered_pub_->publish(filtered);
  }

  std::string frame_;
  double person_clear_radius_{0.4};
  bool line_of_sight_{true};
  double person_radius_{0.25}, visibility_margin_{0.4};
  sensor_msgs::msg::LaserScan::SharedPtr scan_;   // last scan and its pose in the people frame
  double sensor_x_{0.0}, sensor_y_{0.0}, sensor_yaw_{0.0};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  social_nav_msgs::msg::Agents::SharedPtr agents_;
  rclcpp::Publisher<social_nav_msgs::msg::People>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr filtered_pub_;
  rclcpp::Subscription<social_nav_msgs::msg::Agents>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PeopleAdapter>());
  rclcpp::shutdown();
  return 0;
}
