#include <gtest/gtest.h>

#include <cmath>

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
