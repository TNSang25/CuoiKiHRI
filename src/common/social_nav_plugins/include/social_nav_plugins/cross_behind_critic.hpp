// MPPI critic: do not cut in front of a person who crosses the robot's path.
// A nearby person is "crossing" when the angle between the robot's heading and the person's
// walking direction is between 45 and 135 deg (slow people and people walking along the robot's
// path are ignored). For every sampled trajectory, at its closest approach to the person's
// predicted position p0 + v t (same t), if that approach is within `pass_distance` the distance c
// by which the robot passes behind the person (along the person's walking direction) is scored as
//   cost_weight * clamp((pass_offset - c) / pass_offset, 0, 2)
// i.e. 0 when the robot passes at least pass_offset behind, 1 through the person's position,
// up to 2 when it cuts across in front of them. The MPPI horizon is ~4.5 s, so the robot decides
// early to let the person go first instead of racing them to the crossing point.
#ifndef SOCIAL_NAV_PLUGINS__CROSS_BEHIND_CRITIC_HPP_
#define SOCIAL_NAV_PLUGINS__CROSS_BEHIND_CRITIC_HPP_

#include "social_nav_msgs/msg/people.hpp"
#include "social_nav_plugins/people_model.hpp"
#include "nav2_mppi_controller/critic_function.hpp"

namespace mppi::critics
{

class CrossBehindCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

  /// True when a person walking with (vx, vy) crosses the path of a robot heading robot_yaw.
  static bool isCrossing(double robot_yaw, double person_vx, double person_vy, double min_speed);

protected:
  social_nav_plugins::PeopleBuffer buffer_;
  rclcpp::Subscription<social_nav_msgs::msg::People>::SharedPtr sub_;
  float weight_{10.0f};
  float pass_distance_{2.0f};   // closest approach beyond which crossing order does not matter [m]
  float pass_offset_{0.7f};     // wanted distance behind the person [m]
  float min_speed_{0.2f};       // slower people have no walking direction [m/s]
  float max_distance_{6.0f};    // only people this close to the robot are considered [m]
  float max_age_{1.0f};
  float time_offset_{1.0f};
};

}  // namespace mppi::critics

#endif  // SOCIAL_NAV_PLUGINS__CROSS_BEHIND_CRITIC_HPP_
