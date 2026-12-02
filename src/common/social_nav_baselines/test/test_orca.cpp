#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "social_nav_baselines/orca.hpp"

using social_nav_baselines::Line;
using social_nav_baselines::Neighbour;
using social_nav_baselines::OrcaParams;
using social_nav_baselines::Vec2;
using social_nav_baselines::absSq;
using social_nav_baselines::det;
using social_nav_baselines::orcaLine;
using social_nav_baselines::solve;

namespace
{
bool satisfies(const Line & line, const Vec2 & v) {return det(line.direction, line.point - v) <= 1e-6;}
}  // namespace

TEST(Orca, UnconstrainedKeepsPreferredWithinSpeedLimit)
{
  const Vec2 v = solve({}, Vec2{0.3, 0.1}, 0.5);
  EXPECT_NEAR(v.x, 0.3, 1e-9);
  EXPECT_NEAR(v.y, 0.1, 1e-9);
  const Vec2 clipped = solve({}, Vec2{2.0, 0.0}, 0.5);
  EXPECT_NEAR(std::sqrt(absSq(clipped)), 0.5, 1e-9);
}

TEST(Orca, DistantStandingPersonDoesNotChangeVelocity)
{
  OrcaParams p;
  const Line line = orcaLine({0.0, 0.0}, {0.5, 0.0}, Neighbour{{8.0, 0.0}, {0.0, 0.0}, 0.3}, p);
  const Vec2 v = solve({line}, Vec2{0.5, 0.0}, 0.5);
  EXPECT_NEAR(v.x, 0.5, 1e-6);
  EXPECT_NEAR(v.y, 0.0, 1e-6);
}

TEST(Orca, HeadOnPersonForcesASideStep)
{
  OrcaParams p;
  p.responsibility = 1.0;   // robot avoids alone
  const Vec2 robot{0.0, 0.0}, current{0.5, 0.0}, preferred{0.5, 0.0};
  const Line line = orcaLine(robot, current, Neighbour{{2.0, 0.0}, {-0.8, 0.0}, 0.3}, p);
  EXPECT_FALSE(satisfies(line, preferred));   // driving straight is on a collision course
  const Vec2 v = solve({line}, preferred, 0.5);
  EXPECT_TRUE(satisfies(line, v));
  EXPECT_GT(std::abs(v.y) + (0.5 - v.x), 0.05);   // deviates or slows down
  EXPECT_LE(std::sqrt(absSq(v)), 0.5 + 1e-9);
}

TEST(Orca, InfeasibleConstraintsStillReturnBoundedVelocity)
{
  OrcaParams p;
  std::vector<Line> lines;
  // Overlapping people on both sides.
  lines.push_back(orcaLine({0.0, 0.0}, {0.0, 0.0}, Neighbour{{0.3, 0.0}, {0.0, 0.0}, 0.3}, p));
  lines.push_back(orcaLine({0.0, 0.0}, {0.0, 0.0}, Neighbour{{-0.3, 0.0}, {0.0, 0.0}, 0.3}, p));
  lines.push_back(orcaLine({0.0, 0.0}, {0.0, 0.0}, Neighbour{{0.0, 0.3}, {0.0, 0.0}, 0.3}, p));
  const Vec2 v = solve(lines, Vec2{0.5, 0.0}, 0.5);
  EXPECT_TRUE(std::isfinite(v.x) && std::isfinite(v.y));
  EXPECT_LE(std::sqrt(absSq(v)), 0.5 + 1e-6);
}
