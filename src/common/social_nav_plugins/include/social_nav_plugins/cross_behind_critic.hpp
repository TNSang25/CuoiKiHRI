// MPPI critic: let a person who crosses the robot's path go first, i.e. pass BEHIND them.
//
// A nearby person is "crossing" when the angle between the robot's heading and the person's
// walking direction u is between min_cross_angle and 180 - min_cross_angle (slow people and
// people walking along the robot's path are left to the other critics). The person is predicted
// at constant velocity along the line through their position with direction u.
//
// For every sampled trajectory, find the first step k at which it crosses that line. The crossing
// order is decided there:
//   behind = s * t_k - a_k     (s = person speed, a_k = robot position along u at step k)
// > 0: the person has already walked past the crossing point (robot passes behind them),
// < 0: the robot crosses in front of the person. The cost is
//   cost_weight * clamp((pass_offset - behind) / pass_offset, 0, 2) * fade,
// 0 when the robot passes at least pass_offset behind, 1 through the person, 2 when cutting in
// front. fade goes 1 -> 0 between pass_distance and pass_distance + 0.5 m in front: crossing well
// ahead of a person (they are still far from the crossing point) is not cutting in front.
// A trajectory that does not cross the person's line within the horizon (waiting, slowing down)
// costs nothing, so yielding is the cheap option, not "passing through the person".
#ifndef SOCIAL_NAV_PLUGINS__CROSS_BEHIND_CRITIC_HPP_
#define SOCIAL_NAV_PLUGINS__CROSS_BEHIND_CRITIC_HPP_

#include <cstddef>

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

  /// True when a person walking with (vx, vy) crosses the path of a robot heading robot_yaw:
  /// the angle between the two directions is in [min_angle, pi - min_angle].
  static bool isCrossing(
    double robot_yaw, double person_vx, double person_vy, double min_speed,
    double min_angle = kDefaultMinCrossAngle);

  /// Unweighted crossing-order cost of one trajectory (xs, ys: `steps` points, step k at time
  /// (k + time_offset) * dt) against a person at (px, py) walking with (vx, vy).
  static float crossingCost(
    const float * xs, const float * ys, std::size_t steps, float dt, float time_offset,
    float px, float py, float vx, float vy, float pass_offset, float pass_distance);

  static constexpr double kDefaultMinCrossAngle = M_PI / 6.0;   // 30 deg

protected:
  social_nav_plugins::PeopleBuffer buffer_;
  rclcpp::Subscription<social_nav_msgs::msg::People>::SharedPtr sub_;
  float weight_{10.0f};
  float pass_distance_{2.0f};   // crossing farther than this in front of a person is fine [m]
  float pass_offset_{0.7f};     // wanted distance behind the person [m]
  float min_speed_{0.2f};       // slower people have no walking direction [m/s]
  float max_distance_{6.0f};    // only people this close to the robot are considered [m]
  float max_age_{1.0f};
  float time_offset_{1.0f};
  float min_cross_angle_{static_cast<float>(kDefaultMinCrossAngle)};
};

}  // namespace mppi::critics

#endif  // SOCIAL_NAV_PLUGINS__CROSS_BEHIND_CRITIC_HPP_
