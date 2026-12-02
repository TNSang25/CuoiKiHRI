#include "social_nav_plugins/cross_behind_critic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{

void CrossBehindCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(weight_, "cost_weight", 10.0f);
  getParam(pass_distance_, "pass_distance", 2.0f);
  getParam(pass_offset_, "pass_offset", 0.7f);
  getParam(min_speed_, "min_speed", 0.2f);
  getParam(max_distance_, "max_distance", 6.0f);
  getParam(max_age_, "max_age", 1.0f);
  getParam(time_offset_, "time_offset", 1.0f);
  float min_angle_deg = 30.0f;
  getParam(min_angle_deg, "min_cross_angle", 30.0f);
  min_cross_angle_ = std::clamp(min_angle_deg, 0.0f, 89.0f) * static_cast<float>(M_PI) / 180.0f;
  std::string topic;
  getParam(topic, "people_topic", std::string("/people"));

  auto node = parent_.lock();
  sub_ = node->create_subscription<social_nav_msgs::msg::People>(
    topic, rclcpp::QoS(5),
    [this](const social_nav_msgs::msg::People::SharedPtr msg) {buffer_.store(msg);});
  RCLCPP_INFO(
    logger_, "CrossBehindCritic: pass %.1f m behind people crossing at %.0f-%.0f deg "
    "(crossing > %.1f m ahead of them is free), weight %.1f",
    pass_offset_, min_cross_angle_ * 180.0 / M_PI, 180.0 - min_cross_angle_ * 180.0 / M_PI,
    pass_distance_, weight_);
}

bool CrossBehindCritic::isCrossing(
  double robot_yaw, double person_vx, double person_vy, double min_speed, double min_angle)
{
  if (std::hypot(person_vx, person_vy) < min_speed) {
    return false;
  }
  const double rel = std::atan2(person_vy, person_vx) - robot_yaw;
  const double angle = std::abs(std::atan2(std::sin(rel), std::cos(rel)));   // [0, pi]
  return angle >= min_angle && angle <= M_PI - min_angle;
}

float CrossBehindCritic::crossingCost(
  const float * xs, const float * ys, std::size_t steps, float dt, float time_offset,
  float px, float py, float vx, float vy, float pass_offset, float pass_distance)
{
  const float speed = std::hypot(vx, vy);
  if (speed <= 0.0f || steps < 2) {
    return 0.0f;
  }
  const float ux = vx / speed, uy = vy / speed;
  // Signed lateral offset of the robot from the person's walking line.
  const auto side = [&](std::size_t k) {return ux * (ys[k] - py) - uy * (xs[k] - px);};
  float previous = side(0);
  for (std::size_t k = 1; k < steps; ++k) {
    const float current = side(k);
    if ((previous < 0.0f) != (current < 0.0f)) {
      // Interpolate the crossing between steps k-1 and k.
      const float w = previous / (previous - current);
      const float cx = xs[k - 1] + w * (xs[k] - xs[k - 1]);
      const float cy = ys[k - 1] + w * (ys[k] - ys[k - 1]);
      const float t = (static_cast<float>(k - 1) + w + time_offset) * dt;
      const float along = ux * (cx - px) + uy * (cy - py);   // crossing point along the line
      const float behind = speed * t - along;                // > 0: person already past it
      const float order = std::clamp((pass_offset - behind) / pass_offset, 0.0f, 2.0f);
      const float fade = std::clamp((behind + pass_distance + 0.5f) / 0.5f, 0.0f, 1.0f);
      return order * fade;
    }
    previous = current;
  }
  return 0.0f;   // does not cross the person's path within the horizon (yields)
}

void CrossBehindCritic::score(CriticData & data)
{
  if (!enabled_) {
    return;
  }
  auto node = parent_.lock();
  const auto people = buffer_.snapshot(
    *costmap_ros_->getTfBuffer(), costmap_ros_->getGlobalFrameID(), node->now(), max_age_, nullptr);
  if (people.empty()) {
    return;
  }
  const auto & pose = data.state.pose.pose;
  const double robot_yaw = std::atan2(
    2.0 * (pose.orientation.w * pose.orientation.z + pose.orientation.x * pose.orientation.y),
    1.0 - 2.0 * (pose.orientation.y * pose.orientation.y + pose.orientation.z * pose.orientation.z));

  const auto & tx = data.trajectories.x;
  const std::size_t batch = tx.shape(0), steps = tx.shape(1);
  const float * xs = tx.data();
  const float * ys = data.trajectories.y.data();
  const float dt = static_cast<float>(data.model_dt);
  std::vector<float> cost(batch, 0.0f);
  bool any = false;
  for (const auto & person : people) {
    if (std::hypot(person.x - pose.position.x, person.y - pose.position.y) > max_distance_ ||
      !isCrossing(robot_yaw, person.vx, person.vy, min_speed_, min_cross_angle_))
    {
      continue;
    }
    any = true;
    for (std::size_t b = 0; b < batch; ++b) {
      cost[b] += crossingCost(
        xs + b * steps, ys + b * steps, steps, dt, time_offset_,
        static_cast<float>(person.x), static_cast<float>(person.y),
        static_cast<float>(person.vx), static_cast<float>(person.vy), pass_offset_, pass_distance_);
    }
  }
  if (!any) {
    return;
  }
  for (std::size_t b = 0; b < batch; ++b) {
    data.costs(b) += cost[b] * weight_;
  }
}

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::CrossBehindCritic, mppi::critics::CriticFunction)
