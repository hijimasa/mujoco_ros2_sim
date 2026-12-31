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

TEST(Panel, aFileIsSpawnedOrLoadedByItsExtension)
{
  EXPECT_EQ(fileKind("/a/robot.urdf"), FileKind::Entity);
  EXPECT_EQ(fileKind("/a/Wall.STL"), FileKind::Entity);
  EXPECT_EQ(fileKind("course.obj"), FileKind::Entity);
  EXPECT_EQ(fileKind("/a/yard.sdf"), FileKind::World);
  EXPECT_EQ(fileKind("/a/yard.world"), FileKind::World);
  EXPECT_EQ(fileKind("scene.json"), FileKind::World);
  EXPECT_EQ(fileKind("/a/robot.urdf.xacro"), FileKind::Other);
  EXPECT_EQ(fileKind("/a.b/robot"), FileKind::Other);
  EXPECT_EQ(fileKind(""), FileKind::Other);
}

TEST(Panel, anEntityIsNamedAfterItsFile)
{
  EXPECT_EQ(entityName("/a/b/rover.urdf", {}), "rover");
  EXPECT_EQ(entityName("rover.urdf", {"rover"}), "rover_1");
  EXPECT_EQ(entityName("/a/rover.urdf", {"rover", "rover_1", "other"}), "rover_2");
  EXPECT_EQ(entityName("/a/my robot-2.urdf", {}), "my_robot_2");  // a name ROS takes in a topic
  EXPECT_EQ(entityName("/a/3d.stl", {}), "entity_3d");
  EXPECT_EQ(entityName("/a/.urdf", {}), "urdf");
  EXPECT_EQ(entityName("/a/__x--y__.urdf", {}), "x_y");
  EXPECT_EQ(entityName("/a/---.urdf", {}), "entity");
}

TEST(Panel, theFirstFreeMetreAlongX)
{
  EXPECT_EQ(freeSpot({}), (std::array<double, 2>{0.0, 0.0}));
  EXPECT_EQ(freeSpot({{0.2, 0.3}}), (std::array<double, 2>{2.0, 0.0}));  // (1, 0) is 0.85 m from it
  EXPECT_EQ(freeSpot({{0.0, 0.0}}), (std::array<double, 2>{1.0, 0.0}));
  EXPECT_EQ(freeSpot({{0.0, 0.0}, {1.0, 0.0}, {2.5, 0.0}}), (std::array<double, 2>{4.0, 0.0}));  // 2 and 3 are within 1 m of 2.5
  EXPECT_EQ(freeSpot({{0.0, 1.0}}), (std::array<double, 2>{0.0, 0.0}));  // 1 m away is free
  std::vector<std::array<double, 2>> full;
  for (int i = 0; i < 32; ++i) { full.push_back({static_cast<double>(i), 0.0}); }
  EXPECT_EQ(freeSpot(full), (std::array<double, 2>{0.0, 0.0}));  // none free: the origin
}

TEST(Panel, aSlidersRange)
{
  SliderRange r = sliderRange(false, true, -90.0, 45.0, 10.0);
  EXPECT_DOUBLE_EQ(r.low, -90.0);
  EXPECT_DOUBLE_EQ(r.high, 45.0);
  r = sliderRange(false, false, 0.0, 0.0, 700.0);  // a wheel: half a turn either way
  EXPECT_DOUBLE_EQ(r.low, -180.0);
  EXPECT_DOUBLE_EQ(r.high, 180.0);
  r = sliderRange(true, false, 0.0, 0.0, 0.2);  // a sliding joint without limits: around where it is
  EXPECT_DOUBLE_EQ(r.low, -0.3);
  EXPECT_DOUBLE_EQ(r.high, 0.7);
  r = sliderRange(true, true, 0.0, 0.4, 0.2);
  EXPECT_DOUBLE_EQ(r.high, 0.4);
}

TEST(Panel, theEndOfALongText)
{
  EXPECT_EQ(endOf("short", 10), "short");
  EXPECT_EQ(endOf("/a/long/path/robot.urdf", 13), "...robot.urdf");
  EXPECT_EQ(endOf("/a/long/path/robot.urdf", 13).size(), 13u);
  EXPECT_EQ(endOf("abcdef", 2), "ef");
}
