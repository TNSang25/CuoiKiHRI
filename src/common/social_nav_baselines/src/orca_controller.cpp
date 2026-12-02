#include "social_nav_baselines/orca_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace social_nav_baselines
{
namespace
{
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
}  // namespace

void OrcaController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap)
{
  node_ = parent;
  tf_ = tf;
  costmap_ros_ = costmap;
  auto node = parent.lock();
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  auto param = [&](const std::string & key, double fallback) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, rclcpp::ParameterValue(fallback));
      return node->get_parameter(name + "." + key).as_double();
    };
  max_speed_ = max_speed_limit_ = param("max_speed", 0.5);
  max_angular_ = param("max_angular", 1.0);
  lookahead_ = param("lookahead", 0.6);
  neighbor_distance_ = param("neighbor_distance", 5.0);
  heading_gain_ = param("heading_gain", 2.5);
  collision_time_ = param("collision_time", 1.0);
  max_people_age_ = param("max_people_age", 1.0);
  orca_.robot_radius = param("robot_radius", 0.175) + param("safety_margin", 0.1);
  orca_.time_horizon = param("time_horizon", 2.0);
  orca_.time_step = param("time_step", 0.1);
  orca_.responsibility = param("responsibility", 0.5);
  nav2_util::declare_parameter_if_not_declared(node, name + ".people_topic", rclcpp::ParameterValue("/people"));
  const std::string topic = node->get_parameter(name + ".people_topic").as_string();
  people_sub_ = node->create_subscription<social_nav_msgs::msg::People>(
    topic, rclcpp::QoS(5), [this](const social_nav_msgs::msg::People::SharedPtr msg) {people_.store(msg);});
  RCLCPP_INFO(logger_, "ORCA controller: max %.2f m/s, horizon %.1f s, responsibility %.2f",
    max_speed_, orca_.time_horizon, orca_.responsibility);
}

void OrcaController::setPlan(const nav_msgs::msg::Path & path) {plan_ = path;}

void OrcaController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (speed_limit <= 0.0) {
    max_speed_ = max_speed_limit_;   // no limit
  } else {
    max_speed_ = percentage ? max_speed_limit_ * speed_limit / 100.0 : std::min(speed_limit, max_speed_limit_);
  }
}

std::vector<Vec2> OrcaController::planInCostmapFrame()
{
  std::vector<Vec2> points;
  if (plan_.poses.empty()) {
    return points;
  }
  double tx = 0.0, ty = 0.0, yaw = 0.0;
  const std::string target = costmap_ros_->getGlobalFrameID();
  if (!plan_.header.frame_id.empty() && plan_.header.frame_id != target) {
    const auto t = tf_->lookupTransform(target, plan_.header.frame_id, tf2::TimePointZero);
    tx = t.transform.translation.x;
    ty = t.transform.translation.y;
    yaw = yawOf(t.transform.rotation);
  }
  const double c = std::cos(yaw), s = std::sin(yaw);
  points.reserve(plan_.poses.size());
  for (const auto & p : plan_.poses) {
    const double x = p.pose.position.x, y = p.pose.position.y;
    points.push_back({c * x - s * y + tx, s * x + c * y + ty});
  }
  return points;
}

void OrcaController::toUnicycle(const Vec2 & target, double yaw, double & v, double & w) const
{
  const double speed = std::sqrt(absSq(target));
  if (speed < 1e-3) {
    v = w = 0.0;
    return;
  }
  const double error = wrap(std::atan2(target.y, target.x) - yaw);
  w = std::clamp(heading_gain_ * error, -max_angular_, max_angular_);
  v = std::clamp(speed * std::cos(error), 0.0, max_speed_);   // turn in place when facing away
}

bool OrcaController::rolloutFree(double x, double y, double yaw, double v, double w) const
{
  const auto * costmap = costmap_ros_->getCostmap();
  const double dt = 0.1;
  for (double t = dt; t <= collision_time_ + 1e-9; t += dt) {
    yaw += w * dt;
    x += v * std::cos(yaw) * dt;
    y += v * std::sin(yaw) * dt;
    unsigned int mx, my;
    if (!costmap->worldToMap(x, y, mx, my)) {
      return true;   // beyond the local costmap: nothing known to hit
    }
    const unsigned char cost = costmap->getCost(mx, my);
    if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE && cost != nav2_costmap_2d::NO_INFORMATION) {
      return false;
    }
  }
  return true;
}

geometry_msgs::msg::TwistStamped OrcaController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd.header.stamp = clock_->now();

  const Vec2 position{pose.pose.position.x, pose.pose.position.y};
  const double yaw = yawOf(pose.pose.orientation);
  const auto plan = planInCostmapFrame();
  if (plan.empty()) {
    return cmd;
  }

  // 1. Preferred velocity towards a carrot on the plan (from the closest plan point onwards).
  std::size_t closest = 0;
  double best = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < plan.size(); ++i) {
    const double d = absSq(plan[i] - position);
    if (d < best) {
      best = d;
      closest = i;
    }
  }
  std::size_t carrot = closest;
  while (carrot + 1 < plan.size() && std::sqrt(absSq(plan[carrot] - position)) < lookahead_) {
    ++carrot;
  }
  const Vec2 to_carrot = plan[carrot] - position;
  const double goal_distance = std::sqrt(absSq(plan.back() - position));
  const double preferred_speed = max_speed_ * std::min(1.0, goal_distance / lookahead_);
  const Vec2 preferred = normalize(to_carrot) * preferred_speed;

  // 2. ORCA constraints from nearby people.
  const Vec2 current{velocity.linear.x * std::cos(yaw), velocity.linear.x * std::sin(yaw)};
  const auto people = people_.snapshot(*tf_, costmap_ros_->getGlobalFrameID(), clock_->now(), max_people_age_);
  std::vector<Line> lines;
  for (const auto & p : people) {
    const Vec2 pos{p.x, p.y};
    if (std::sqrt(absSq(pos - position)) > neighbor_distance_) {
      continue;
    }
    lines.push_back(orcaLine(position, current, Neighbour{pos, {p.vx, p.vy}, 0.3}, orca_));
  }
  const Vec2 orca = solve(lines, preferred, max_speed_);

  // 3. Unicycle command, checked against static obstacles; nearest free alternative if blocked.
  double v, w;
  toUnicycle(orca, yaw, v, w);
  if (!rolloutFree(position.x, position.y, yaw, v, w)) {
    const double heading = std::atan2(orca.y, orca.x);
    const double speed = std::sqrt(absSq(orca));
    bool found = false;
    for (double scale : {1.0, 0.6, 0.3}) {
      for (int k = 1; k <= 6 && !found; ++k) {
        for (double sign : {1.0, -1.0}) {
          const double angle = heading + sign * k * M_PI / 12.0;
          toUnicycle(Vec2{std::cos(angle), std::sin(angle)} * (speed * scale), yaw, v, w);
          if (rolloutFree(position.x, position.y, yaw, v, w)) {
            found = true;
            break;
          }
        }
      }
      if (found) {
        break;
      }
    }
    if (!found) {
      // Keep turning towards the ORCA direction, but never drive into an obstacle.
      double ignored;
      toUnicycle(orca, yaw, ignored, w);
      v = 0.0;
    }
  }
  cmd.twist.linear.x = v;
  cmd.twist.angular.z = w;
  return cmd;
}

}  // namespace social_nav_baselines

PLUGINLIB_EXPORT_CLASS(social_nav_baselines::OrcaController, nav2_core::Controller)
