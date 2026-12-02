// Optimal Reciprocal Collision Avoidance (van den Berg, Guy, Lin, Manocha, ISRR 2011) for one
// robot among moving people. No ROS dependency, unit-testable.
//
// Each neighbour adds a half-plane of allowed robot velocities (its ORCA constraint); the new
// velocity is the one closest to the preferred velocity that satisfies every half-plane within
// the speed limit (2-D linear program). When the constraints cannot all be met, the velocity
// that violates them least is used (3-D linear program). The linear programs follow the
// reference implementation, RVO2 (Apache-2.0, https://gamma.cs.unc.edu/RVO2/).
#ifndef SOCIAL_NAV_BASELINES__ORCA_HPP_
#define SOCIAL_NAV_BASELINES__ORCA_HPP_

#include <cstddef>
#include <vector>

namespace social_nav_baselines
{

struct Vec2
{
  double x{0.0}, y{0.0};
  Vec2 operator+(const Vec2 & o) const {return {x + o.x, y + o.y};}
  Vec2 operator-(const Vec2 & o) const {return {x - o.x, y - o.y};}
  Vec2 operator*(double s) const {return {x * s, y * s};}
  Vec2 operator-() const {return {-x, -y};}
};

double dot(const Vec2 & a, const Vec2 & b);
double det(const Vec2 & a, const Vec2 & b);   // a.x b.y - a.y b.x
double absSq(const Vec2 & a);
Vec2 normalize(const Vec2 & a);

/// Allowed velocities lie on the left of the directed line: det(direction, point - v) <= 0.
struct Line
{
  Vec2 point, direction;
};

struct Neighbour
{
  Vec2 position, velocity;
  double radius{0.3};
};

struct OrcaParams
{
  double robot_radius{0.175};
  double time_horizon{2.0};     // velocities colliding within this time are forbidden [s]
  double time_step{0.1};        // resolution used when already overlapping [s]
  double responsibility{0.5};   // share of the avoidance taken by the robot (0.5 = reciprocal)
};

/// ORCA half-plane induced by one neighbour on the robot at `position` moving at `velocity`.
Line orcaLine(const Vec2 & position, const Vec2 & velocity, const Neighbour & other, const OrcaParams & p);

/// Velocity closest to `preferred` within `max_speed` that satisfies `lines` (least violation
/// if infeasible).
Vec2 solve(const std::vector<Line> & lines, const Vec2 & preferred, double max_speed);

}  // namespace social_nav_baselines

#endif  // SOCIAL_NAV_BASELINES__ORCA_HPP_
