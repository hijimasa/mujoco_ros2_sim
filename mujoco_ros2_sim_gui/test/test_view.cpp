// What the window tells and how its camera is placed.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "mujoco_ros2_sim_gui/view.hpp"

using namespace mujoco_ros2_sim_gui;

TEST(Pace, theRateTheTimeGoesAt)
{
  Pace pace;
  for (int i = 0; i <= 120; ++i) { pace.frame(i / 60.0, 5.0 + 0.5 * i / 60.0); }  // half as fast as the wall clock
  EXPECT_NEAR(pace.factor(), 0.5, 1e-6);
  for (int i = 121; i <= 200; ++i) { pace.frame(i / 60.0, 6.0); }  // standing for more than a second
  EXPECT_DOUBLE_EQ(pace.factor(), 0.0);
}

TEST(Pace, notCountedAcrossAReset)
{
  Pace pace;
  for (int i = 0; i <= 90; ++i) { pace.frame(i / 60.0, 30.0 + i / 60.0); }
  EXPECT_NEAR(pace.factor(), 1.0, 1e-6);
  // The time back at zero and going on.
  for (int i = 91; i <= 120; ++i) { pace.frame(i / 60.0, (i - 91) / 60.0); }
  EXPECT_NEAR(pace.factor(), 1.0, 1e-6);
}

TEST(StatusLine, saysOnlyWhatThereIsToSay)
{
  EXPECT_EQ(statusLine("playing", 12.3449, 0.998, "", false), "playing   12.34 s   x1.00");
  EXPECT_EQ(statusLine("paused", 3.0, 0.7, "", false), "paused   3.00 s");
  EXPECT_EQ(statusLine("stopped", 3.0, 0.0, "", false), "stopped   3.00 s");
  EXPECT_EQ(statusLine("playing", 1.0, 2.0, "robot1", true), "playing   1.00 s   x2.00   robot1   collision shapes");
}

TEST(Help, aKeyForEveryLine)
{
  const auto help = helpText();
  const auto lines = [](const std::string &s) { return std::count(s.begin(), s.end(), '\n'); };
  EXPECT_EQ(lines(help.first), lines(help.second));
}

TEST(Look, everythingInThePicture)
{
  const Look none = lookAtAll({}, 45.0);
  EXPECT_DOUBLE_EQ(none.distance, 6.0);
  // Two robots 10 m apart: the middle, from where both are inside half the field of view.
  const Look both = lookAtAll({{0.0, 0.0, 0.1}, {10.0, 0.0, 0.1}}, 45.0);
  EXPECT_DOUBLE_EQ(both.at[0], 5.0);
  EXPECT_DOUBLE_EQ(both.at[2], 0.1);
  const double half = 22.5 * 3.14159265358979323846 / 180.0;
  EXPECT_NEAR(both.distance, 6.0 / std::sin(half), 1e-9);
  EXPECT_GT(both.distance * std::sin(half), 5.0);
  // One robot: near, with room around it.
  EXPECT_NEAR(lookAtAll({{3.0, -2.0, 0.0}}, 45.0).distance, 1.0 / std::sin(half), 1e-9);
}

TEST(Look, fromAPlaceAtAPoint)
{
  using mujoco_ros2_sim_gui::lookFrom;
  // From 3 m behind and 4 m above, forward and down.
  const auto down = lookFrom({-3.0, 0.0, 4.0}, {0.0, 0.0, 0.0});
  EXPECT_NEAR(down.distance, 5.0, 1e-9);
  EXPECT_NEAR(down.azimuth, 0.0, 1e-9);
  EXPECT_NEAR(down.elevation, -std::asin(0.8) * 180.0 / M_PI, 1e-9);
  // From the right of a point 1 m up, level, looking along +y.
  const auto level = lookFrom({2.0, -6.0, 1.0}, {2.0, 0.0, 1.0});
  EXPECT_NEAR(level.distance, 6.0, 1e-9);
  EXPECT_NEAR(level.azimuth, 90.0, 1e-9);
  EXPECT_NEAR(level.elevation, 0.0, 1e-9);
  EXPECT_EQ(level.at[0], 2.0);
  // Straight down, and nowhere at all: no direction to turn to, none taken.
  EXPECT_NEAR(lookFrom({0.0, 0.0, 9.0}, {0.0, 0.0, 0.0}).elevation, -90.0, 1e-9);
  EXPECT_NEAR(lookFrom({1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}).distance, 1.0, 1e-9);
}

TEST(Picture, nameSortsByTime)
{
  const std::string a = pictureName(1798570000, 1, "png"), b = pictureName(1798570001, 2, "png");
  EXPECT_EQ(a.size(), b.size());
  EXPECT_EQ(a.substr(0, 11), "mujoco_sim_");
  EXPECT_EQ(a.substr(a.size() - 4), ".png");
  EXPECT_LT(a, b);
}
