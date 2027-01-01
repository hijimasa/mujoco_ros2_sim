// What the window tells and how its camera is placed.
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include <algorithm>
#include <cmath>

#include "mujoco_ros2_sim_gui/view.hpp"

#include <cmath>

#include "mujoco_ros2_sim_core/scene.hpp"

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

TEST(Placed, theSizesAShapeCanHave)
{
  PlacedObject ball;
  ball.kind = PlacedKind::Sphere;
  ball.size = {0.4, 1.0, 2.0};
  EXPECT_EQ(tidied(ball).size, (std::array<double, 3>{0.4, 0.4, 0.4}));
  PlacedObject post;
  post.kind = PlacedKind::Cylinder;
  post.size = {0.2, 5.0, -1.5};
  EXPECT_EQ(tidied(post).size, (std::array<double, 3>{0.2, 0.2, 1.5}));
  PlacedObject box;
  box.size = {0.0, 1.0, 2.0};
  EXPECT_DOUBLE_EQ(tidied(box).size[0], 1e-3);
}

TEST(Placed, aUrdfFixedToTheWorld)
{
  PlacedObject post;
  post.kind = PlacedKind::Cylinder;
  post.size = {0.2, 0.2, 1.5};
  const std::string urdf = placedUrdf("Cylinder_0", post);
  EXPECT_NE(urdf.find("<robot name=\"Cylinder_0\">"), std::string::npos);
  EXPECT_NE(urdf.find("<link name=\"world\"/>"), std::string::npos);
  EXPECT_NE(urdf.find("<cylinder radius=\"0.1\" length=\"3\"/>"), std::string::npos);  // 0.2 across, twice 1.5 high
  PlacedObject ball;
  ball.kind = PlacedKind::Sphere;
  EXPECT_NE(placedUrdf("Sphere_0", ball).find("<sphere radius=\"0.5\"/>"), std::string::npos);
  EXPECT_NE(placedUrdf("Cube_0", PlacedObject()).find("<box size=\"1 1 1\"/>"), std::string::npos);
}

TEST(Placed, numbersAsTheyAreTyped)
{
  std::array<double, 3> v{};
  EXPECT_TRUE(threeNumbers("1 0 0.5", v));
  EXPECT_EQ(v, (std::array<double, 3>{1.0, 0.0, 0.5}));
  EXPECT_TRUE(threeNumbers(" -1.5,2 , 3e-1 ", v));
  EXPECT_EQ(v, (std::array<double, 3>{-1.5, 2.0, 0.3}));
  EXPECT_TRUE(threeNumbers("2", v));
  EXPECT_EQ(v, (std::array<double, 3>{2.0, 2.0, 2.0}));
  EXPECT_FALSE(threeNumbers("1 2", v));
  EXPECT_FALSE(threeNumbers("1 2 x", v));
  EXPECT_FALSE(threeNumbers("", v));
  EXPECT_EQ(threeText({1.0, -0.25, 0.5}), "1.00 -0.25 0.50");
}

TEST(Placed, aTurnThereAndBack)
{
  const std::array<double, 3> rpy = rpyOfQuat(quatOfRpy({10.0, -35.0, 120.0}));
  EXPECT_NEAR(rpy[0], 10.0, 1e-9);
  EXPECT_NEAR(rpy[1], -35.0, 1e-9);
  EXPECT_NEAR(rpy[2], 120.0, 1e-9);
  const std::array<double, 4> q = quatOfRpy({0.0, 0.0, 90.0});  // a quarter turn to the left
  EXPECT_NEAR(q[0], std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(q[3], std::sqrt(0.5), 1e-12);
}

// What the panel saves is what /load_world reads: the same shapes at the same places.
TEST(Placed, aSceneFileTheSimulatorReads)
{
  PlacedObject box;
  box.xyz     = {2.0, -1.0, 0.25};
  box.rpy_deg = {10.0, 20.0, 30.0};
  box.size    = {1.0, 2.0, 0.5};
  PlacedObject ball;
  ball.kind = PlacedKind::Sphere;
  ball.xyz  = {0.0, 3.0, 0.4};
  ball.size = {0.8, 0.8, 0.8};
  PlacedObject post;
  post.kind    = PlacedKind::Cylinder;
  post.xyz     = {-4.0, 0.0, 1.5};
  post.rpy_deg = {0.0, 90.0, 0.0};
  post.size    = {0.2, 0.2, 1.5};
  mujoco_sim::scene::Scene scene;
  std::string              error;
  ASSERT_TRUE(mujoco_sim::scene::parseSceneJson(sceneJson({box, ball, post}), scene, error)) << error;
  ASSERT_EQ(scene.objects.size(), 3u);
  const PlacedObject all[3] = {box, ball, post};
  for (int i = 0; i < 3; ++i)
  {
    const std::array<double, 4> q = quatOfRpy(all[i].rpy_deg);
    double same = 0.0;
    for (int k = 0; k < 3; ++k) { EXPECT_NEAR(scene.objects[i].pose.xyz[k], all[i].xyz[k], 1e-5) << i; }
    for (int k = 0; k < 4; ++k) { same += q[k] * scene.objects[i].pose.quat[k]; }
    EXPECT_NEAR(std::fabs(same), 1.0, 1e-6) << i;  // the same turn (a quaternion and its negative are one)
  }
  EXPECT_EQ(scene.objects[0].name, "Cube_0");
  EXPECT_EQ(scene.objects[0].shape, mujoco_sim::scene::Shape::Box);
  for (int k = 0; k < 3; ++k) { EXPECT_NEAR(scene.objects[0].size[k], box.size[k], 1e-6); }
  EXPECT_EQ(scene.objects[1].shape, mujoco_sim::scene::Shape::Ellipsoid);
  EXPECT_NEAR(scene.objects[1].size[0], 0.4, 1e-6);  // 0.8 across
  EXPECT_EQ(scene.objects[2].shape, mujoco_sim::scene::Shape::Cylinder);
  EXPECT_NEAR(scene.objects[2].size[0], 0.1, 1e-6);  // 0.2 across
  EXPECT_NEAR(scene.objects[2].size[1], 1.5, 1e-6);  // half of 3 high
  ASSERT_TRUE(mujoco_sim::scene::parseSceneJson(sceneJson({}), scene, error)) << error;
  EXPECT_TRUE(scene.objects.empty());
}

TEST(Preview, aPictureMadeSmaller)
{
  EXPECT_EQ(previewSize(800, 600, 360, 270), (std::array<int, 2>{360, 270}));
  EXPECT_EQ(previewSize(1920, 480, 360, 270), (std::array<int, 2>{360, 90}));
  EXPECT_EQ(previewSize(160, 120, 360, 270), (std::array<int, 2>{160, 120}));  // not made larger
  EXPECT_EQ(previewSize(0, 120, 360, 270), (std::array<int, 2>{0, 0}));
  // 4 x 2, the top row red and the bottom row blue: at 2 x 2 the first row drawn is the blue one.
  std::vector<unsigned char> picture;
  for (int i = 0; i < 4; ++i) { picture.insert(picture.end(), {255, 0, 0}); }
  for (int i = 0; i < 4; ++i) { picture.insert(picture.end(), {0, 0, 255}); }
  const std::vector<unsigned char> small = resized(picture, 4, 2, 2, 2);
  ASSERT_EQ(small.size(), 12u);
  EXPECT_EQ(small[2], 255);
  EXPECT_EQ(small[0], 0);
  EXPECT_EQ(small[6], 255);
  EXPECT_TRUE(resized(picture, 4, 3, 2, 2).empty());  // fewer pixels than it says
}

// A light is a link with the simulator's <light>; a colour is the material's.
TEST(Placed, lightsAndColours)
{
  PlacedObject light;
  light.kind = PlacedKind::SpotLight;
  light.rgb  = {1.0, 0.5, 2.0};  // out of range: kept within 0 to 1
  light.size = {3.0, 3.0, 3.0};  // a light has no size
  EXPECT_EQ(tidied(light).size[0], 1.0);
  const std::string urdf = placedUrdf("SpotLight_0", light);
  EXPECT_NE(urdf.find("<light type=\"spot\" rgb=\"1 0.5 1\"/>"), std::string::npos);
  EXPECT_NE(urdf.find("<link name=\"world\"/>"), std::string::npos);
  EXPECT_EQ(urdf.find("<geometry>"), std::string::npos);
  EXPECT_EQ(placedKindName(PlacedKind::DirectionalLight), "DirectionalLight");
  EXPECT_EQ(sceneTypeName(PlacedKind::DirectionalLight), "Directional Light");
  EXPECT_EQ(sceneTypeName(PlacedKind::Cube), "Cube");
  EXPECT_TRUE(isLight(PlacedKind::PointLight));
  EXPECT_FALSE(isLight(PlacedKind::Mesh));

  PlacedObject cube;
  cube.rgb = {0.1, 0.2, 0.3};
  EXPECT_NE(placedUrdf("Cube_0", cube).find("<color rgba=\"0.1 0.2 0.3 1\"/>"), std::string::npos);
  PlacedObject mesh;
  mesh.kind = PlacedKind::Mesh;
  EXPECT_TRUE(placedUrdf("Mesh_0", mesh).empty());  // spawned from its file
}

// Lights, colours and meshes come back from the scene file as they were written.
TEST(Placed, sceneFileOfLightsColoursAndMeshes)
{
  PlacedObject cube;
  cube.rgb = {0.1, 0.2, 0.3};
  PlacedObject light;
  light.kind    = PlacedKind::PointLight;
  light.xyz     = {1.0, 2.0, 3.0};
  light.rgb     = {1.0, 0.9, 0.8};
  PlacedObject mesh;
  mesh.kind      = PlacedKind::Mesh;
  mesh.mesh_path = "/tmp/a \"b\".stl";
  mujoco_sim::scene::Scene scene;
  std::string              error;
  ASSERT_TRUE(mujoco_sim::scene::parseSceneJson(sceneJson({cube, light, mesh}), scene, error)) << error;
  ASSERT_GE(scene.objects.size(), 2u);  // the mesh's file is not there: it may be left out
  EXPECT_TRUE(scene.objects[0].coloured);
  EXPECT_NEAR(scene.objects[0].rgba[2], 0.3, 1e-9);
  EXPECT_EQ(scene.objects[1].shape, mujoco_sim::scene::Shape::Light);
  EXPECT_EQ(scene.objects[1].light, "point");
  EXPECT_EQ(scene.objects[1].name, "PointLight_1");
  EXPECT_NEAR(scene.objects[1].pose.xyz[1], 2.0, 1e-9);
  EXPECT_NEAR(scene.objects[1].rgba[1], 0.9, 1e-9);
  EXPECT_NE(sceneJson({mesh}).find("\"meshPath\": \"/tmp/a \\\"b\\\".stl\""), std::string::npos);
  EXPECT_NE(sceneJson({mesh}).find("\"type\": \"Mesh\""), std::string::npos);
}

TEST(Placed, meshesOfAFolder)
{
  const std::filesystem::path dir = std::filesystem::temp_directory_path() / "mujoco_sim_gui_meshes_test";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir / "deeper");
  for (const char *name : {"b.STL", "a.obj", "notes.txt", "deeper/c.stl"})
  {
    std::ofstream(dir / name) << "x";
  }
  const std::vector<std::string> files = meshFilesOf(dir.string());
  ASSERT_EQ(files.size(), 2u);  // not the text, not what is deeper
  EXPECT_EQ(files[0], (dir / "a.obj").string());
  EXPECT_EQ(files[1], (dir / "b.STL").string());
  EXPECT_EQ(meshFilesOf((dir / "a.obj").string()).size(), 1u);
  EXPECT_TRUE(meshFilesOf((dir / "notes.txt").string()).empty());
  EXPECT_TRUE(meshFilesOf((dir / "none").string()).empty());
  std::filesystem::remove_all(dir);
}
