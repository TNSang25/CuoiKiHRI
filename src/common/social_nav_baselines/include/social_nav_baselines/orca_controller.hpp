// Nav2 controller plugin: ORCA (van den Berg et al., 2011) among people, for a differential-drive
// robot. Baseline for the social MPPI method.
//
// Each cycle:
//   1. preferred velocity: towards a carrot `lookahead` metres along the global plan,
//      slowing down within `lookahead` of the goal;
//   2. ORCA: one half-plane per tracked person (position + velocity from /people) within
//      `neighbor_distance`; the robot takes `responsibility` of the avoidance (0.5 = reciprocal,
//      as in ORCA; people in the simulation do not reciprocate, a known ORCA weakness);
//   3. static obstacles: the holonomic ORCA velocity is turned into (v, w) and rolled out for
//      `collision_time`; if the rollout hits a lethal/inscribed cell, rotated and slower
//      candidates around it are tried, closest first, and the robot stops if none is free.
#ifndef SOCIAL_NAV_BASELINES__ORCA_CONTROLLER_HPP_
#define SOCIAL_NAV_BASELINES__ORCA_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "social_nav_baselines/orca.hpp"
#include "social_nav_msgs/msg/people.hpp"
#include "social_nav_plugins/people_model.hpp"

namespace social_nav_baselines
{

class OrcaController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override;
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  /// Global plan in the costmap frame.
  std::vector<Vec2> planInCostmapFrame();
  /// (v, w) that steers towards the holonomic velocity `target` from heading `yaw`.
  void toUnicycle(const Vec2 & target, double yaw, double & v, double & w) const;
  /// True if driving (v, w) from (x, y, yaw) for collision_time stays off lethal cells.
  bool rolloutFree(double x, double y, double yaw, double v, double w) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("OrcaController")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav_msgs::msg::Path plan_;
  social_nav_plugins::PeopleBuffer people_;
  rclcpp::Subscription<social_nav_msgs::msg::People>::SharedPtr people_sub_;

  OrcaParams orca_;
  double max_speed_{0.5}, max_speed_limit_{0.5}, max_angular_{1.0};
  double lookahead_{0.6}, neighbor_distance_{5.0}, heading_gain_{2.5};
  double collision_time_{1.0}, max_people_age_{1.0};
};

}  // namespace social_nav_baselines

#endif  // SOCIAL_NAV_BASELINES__ORCA_CONTROLLER_HPP_
