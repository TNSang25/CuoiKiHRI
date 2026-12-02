#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "social_nav_plugins/cross_behind_critic.hpp"

using mppi::critics::CrossBehindCritic;

TEST(CrossBehind, OnlyCrossingPeopleCount)
{
  // Robot heading +x.
  EXPECT_TRUE(CrossBehindCritic::isCrossing(0.0, 0.1, -1.0, 0.2));
  EXPECT_FALSE(CrossBehindCritic::isCrossing(0.0, -1.0, 0.1, 0.2));   // oncoming
  EXPECT_FALSE(CrossBehindCritic::isCrossing(0.0, 1.0, 0.2, 0.2));    // same way
  EXPECT_FALSE(CrossBehindCritic::isCrossing(0.0, 0.05, 0.05, 0.2));  // standing
}

TEST(CrossBehind, FollowsRobotHeading)
{
  // Robot heading +y: a person walking +x crosses, one walking -y is oncoming.
  EXPECT_TRUE(CrossBehindCritic::isCrossing(M_PI / 2, 0.9, 0.0, 0.2));
  EXPECT_FALSE(CrossBehindCritic::isCrossing(M_PI / 2, 0.0, -0.9, 0.2));
}

TEST(CrossBehind, DiagonalCrossingCounts)
{
  // 35 deg off the robot heading: still a crossing with the default 30 deg gate.
  EXPECT_TRUE(CrossBehindCritic::isCrossing(0.0, std::cos(0.61), std::sin(0.61), 0.2));
}

namespace
{
// Robot driving +x from (0, 0) at `v` m/s, 60 steps of 0.1 s.
float straightRun(float v, float px, float py, float vx, float vy)
{
  std::vector<float> xs(60), ys(60, 0.0f);
  for (std::size_t k = 0; k < xs.size(); ++k) {
    xs[k] = v * 0.1f * static_cast<float>(k);
  }
  return CrossBehindCritic::crossingCost(
    xs.data(), ys.data(), xs.size(), 0.1f, 0.0f, px, py, vx, vy, 0.7f, 2.0f);
}
}  // namespace

TEST(CrossBehind, PassingBehindIsFree)
{
  // Person crosses x = 2 at 1 m/s from y = -1: at the robot's crossing (t = 2 s) they are 1 m past.
  EXPECT_FLOAT_EQ(straightRun(1.0f, 2.0f, -1.0f, 0.0f, 1.0f), 0.0f);
}

TEST(CrossBehind, CuttingInFrontIsExpensive)
{
  // Person still 1 m before the crossing point when the robot crosses: cutting in front.
  EXPECT_NEAR(straightRun(1.0f, 2.0f, -2.0f, 0.0f, 0.5f), 2.0f, 1e-3);
}

TEST(CrossBehind, CrossingFarAheadIsFree)
{
  // Person still 4 m away from the crossing point: not cutting in front of them.
  EXPECT_FLOAT_EQ(straightRun(1.0f, 2.0f, -5.0f, 0.0f, 0.5f), 0.0f);
}

TEST(CrossBehind, WaitingIsFree)
{
  // A robot that stays put never crosses the person's line.
  EXPECT_FLOAT_EQ(straightRun(0.0f, 2.0f, -1.0f, 0.0f, 1.0f), 0.0f);
}
