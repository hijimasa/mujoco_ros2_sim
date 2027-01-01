// Scene JSON, SDF worlds and waypoint motion: the Unity simulator's conventions turned into
// the world's (ROS) frame.
#include <gtest/gtest.h>

#include <cmath>

#include "mujoco_ros2_sim_core/scene.hpp"

using namespace mujoco_sim;
using namespace mujoco_sim::scene;

namespace
{
const double kPi = 3.14159265358979323846;

double yawOf(const Pose &pose)
{
  const auto &q = pose.quat;
  return std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
}
}  // namespace

// The moving cube of sim_test_utils/examples/test_contacts_and_obstacles.py: Unity x from
// -1.5 to 1.5 at z = 2 is ROS y from 1.5 to -1.5 at x = 2.
TEST(SceneJson, movingCubeOfTheExample)
{
  const std::string json = R"({"name": "moving_obstacle_world", "objects": [{"type": "Cube",
    "position": [-1.5, 0.5, 2.0], "rotationEuler": [0, 0, 0], "scale": [1, 1, 1], "isActive": true,
    "motion": {"speed": 1.0, "loop": "pingpong", "useTimes": false, "waypoints": [
      {"position": [-1.5, 0.5, 2.0], "yawDeg": 0, "time": 0}, {"position": [1.5, 0.5, 2.0], "yawDeg": 0, "time": 0}]}}]})";
  Scene       scene;
  std::string error;
  ASSERT_TRUE(parseSceneJson(json, scene, error)) << error;
  EXPECT_EQ(scene.name, "moving_obstacle_world");
  ASSERT_EQ(scene.objects.size(), 1u);
  const Object &cube = scene.objects[0];
  EXPECT_EQ(cube.name, "Cube_0");
  EXPECT_EQ(cube.shape, Shape::Box);
  EXPECT_NEAR(cube.pose.xyz[0], 2.0, 1e-12);
  EXPECT_NEAR(cube.pose.xyz[1], 1.5, 1e-12);
  EXPECT_NEAR(cube.pose.xyz[2], 0.5, 1e-12);
  ASSERT_EQ(cube.waypoints.size(), 2u);
  const Motion motion(cube);
  ASSERT_TRUE(motion.valid());
  EXPECT_NEAR(motion.at(0.0).xyz[1], 1.5, 1e-9);
  EXPECT_NEAR(motion.at(1.5).xyz[1], 0.0, 1e-9);   // 1 m/s: the middle after 1.5 s
  EXPECT_NEAR(motion.at(3.0).xyz[1], -1.5, 1e-9);
  EXPECT_NEAR(motion.at(4.0).xyz[1], -0.5, 1e-9);  // on its way back
  EXPECT_NEAR(motion.at(6.0).xyz[1], 1.5, 1e-9);
  EXPECT_NEAR(motion.at(1.0).xyz[0], 2.0, 1e-9);
  EXPECT_NEAR(motion.at(1.0).xyz[2], 0.5, 1e-9);
}

TEST(SceneJson, unityAxesAndShapes)
{
  // A box 1 (Unity x) by 2 (y, up) by 3 (z, ahead), turned 90 deg about Unity's y: Unity's
  // ahead goes to its right, which is the ROS x going to -y, a yaw of -90 deg.
  const std::string json = R"({"objects": [
    {"type": "Cube", "position": [1, 2, 3], "rotationEuler": [0, 90, 0], "scale": [1, 2, 3], "isActive": true},
    {"type": "Sphere", "position": [0, 0, 0], "scale": [2, 2, 2], "isActive": true},
    {"type": "Cylinder", "scale": [0.4, 1.5, 0.4], "isActive": true},
    {"type": "Point Light", "position": [0, 3, 1], "color": [1, 0.5, 0.25, 1], "isActive": true},
    {"type": "Capsule", "scale": [1, 1, 1], "color": [0.1, 0.2, 0.3, 1], "isActive": true},
    {"type": "Plane", "scale": [2, 1, 3], "isActive": true},
    {"type": "Cube", "isActive": false},
    {"type": "Cube"},
    {"type": "Quad", "isActive": true},
    {"type": "Mesh", "meshPath": "/nonexistent/thing.obj", "isActive": true}]})";
  Scene       scene;
  std::string error;
  ASSERT_TRUE(parseSceneJson(json, scene, error)) << error;
  ASSERT_EQ(scene.objects.size(), 6u);
  const Object &box = scene.objects[0];
  EXPECT_NEAR(box.pose.xyz[0], 3.0, 1e-12);
  EXPECT_NEAR(box.pose.xyz[1], -1.0, 1e-12);
  EXPECT_NEAR(box.pose.xyz[2], 2.0, 1e-12);
  EXPECT_NEAR(box.size[0], 3.0, 1e-12);  // Unity z is the ROS x
  EXPECT_NEAR(box.size[1], 1.0, 1e-12);
  EXPECT_NEAR(box.size[2], 2.0, 1e-12);
  EXPECT_NEAR(yawOf(box.pose), -kPi / 2, 1e-9);
  EXPECT_EQ(scene.objects[1].shape, Shape::Ellipsoid);
  EXPECT_NEAR(scene.objects[1].size[0], 1.0, 1e-12);  // a Unity sphere is 1 across
  EXPECT_EQ(scene.objects[2].shape, Shape::Cylinder);
  EXPECT_NEAR(scene.objects[2].size[0], 0.2, 1e-12);  // 1 across, 2 high
  EXPECT_NEAR(scene.objects[2].size[1], 1.5, 1e-12);
  EXPECT_EQ(scene.objects[3].name, "PointLight_3");   // a light: its colour, and where it is
  EXPECT_EQ(scene.objects[3].shape, Shape::Light);
  EXPECT_EQ(scene.objects[3].light, "point");
  EXPECT_NEAR(scene.objects[3].rgba[1], 0.5, 1e-12);
  EXPECT_NEAR(scene.objects[3].pose.xyz[0], 1.0, 1e-12);
  EXPECT_NEAR(scene.objects[3].pose.xyz[2], 3.0, 1e-12);
  EXPECT_FALSE(scene.objects[0].coloured);
  EXPECT_EQ(scene.objects[4].name, "Capsule_4");
  EXPECT_TRUE(scene.objects[4].coloured);
  EXPECT_NEAR(scene.objects[4].rgba[2], 0.3, 1e-12);
  EXPECT_NEAR(scene.objects[4].size[0], 0.5, 1e-12);
  EXPECT_NEAR(scene.objects[4].size[1], 0.5, 1e-12);  // 2 high over all: 1 between the caps' centres
  EXPECT_EQ(scene.objects[5].shape, Shape::Box);      // the plane, 10 by 10 in Unity
  EXPECT_NEAR(scene.objects[5].size[0], 30.0, 1e-12);
  EXPECT_NEAR(scene.objects[5].size[1], 20.0, 1e-12);
  // In the model: the light in a body of its own, and the colour on the capsule alone.
  const SceneModel model = sceneToMjcf(scene, MeshOptions());
  EXPECT_NE(model.model.bodies.find("<light name=\"@scene/PointLight_3/light\" type=\"spot\""), std::string::npos);
  EXPECT_NE(model.model.bodies.find("diffuse=\"1 0.5 0.25\""), std::string::npos);
  EXPECT_NE(model.model.bodies.find("cutoff=\"180\""), std::string::npos);  // all round
  EXPECT_NE(model.model.bodies.find("type=\"capsule\" size=\"0.5 0.5\" rgba=\"0.1 0.2 0.3 1\""), std::string::npos);
  EXPECT_EQ(model.model.bodies.find("type=\"box\" size=\"1.5 0.5 1\" rgba"), std::string::npos);
  EXPECT_TRUE(scene.unsupported_elements);  // the Quad
  EXPECT_TRUE(scene.missing_assets);        // the mesh
}

TEST(SceneJson, refusesWhatIsNotAScene)
{
  Scene       scene;
  std::string error;
  EXPECT_FALSE(parseSceneJson(R"({"name": "x"})", scene, error));
  EXPECT_FALSE(parseSceneJson("{\"objects\": [", scene, error));
  EXPECT_TRUE(parseSceneJson(R"({"name":"empty","objects":[]})", scene, error));
  EXPECT_EQ(scene.name, "empty");
  EXPECT_TRUE(scene.objects.empty());
}

// The actor of the same example file, and a static model.
TEST(Sdf, actorAndModel)
{
  const std::string sdf = R"(<?xml version='1.0'?>
    <sdf version='1.7'><world name='actor_world'>
      <physics type='ode'/>
      <light type='directional' name='sun'/>
      <model name='wall'><static>true</static><pose>1 2 0 0 0 1.5707963</pose>
        <link name='l'><pose>0 0 0.5 0 0 0</pose>
          <collision name='c'><geometry><box><size>9 9 9</size></box></geometry></collision>
          <visual name='v'><pose>0.5 0 0 0 0 0</pose><geometry><box><size>2 0.2 1</size></box></geometry></visual>
          <visual name='w'><geometry><cylinder><radius>0.3</radius><length>1.2</length></cylinder></geometry></visual>
        </link></model>
      <model name='ground'><static>1</static><link name='l'>
        <collision name='c'><geometry><plane><normal>0 0 1</normal><size>4 6</size></plane></geometry></collision></link></model>
      <actor name='patrol'>
        <link name='body'><visual name='v'><geometry><box><size>1 1 1</size></box></geometry></visual></link>
        <script><loop>true</loop>
          <trajectory id='0' type='walk'>
            <waypoint><time>0</time><pose>2 1.5 0.5 0 0 0</pose></waypoint>
            <waypoint><time>3</time><pose>2 -1.5 0.5 0 0 1.5707963</pose></waypoint>
            <waypoint><time>6</time><pose>2 1.5 0.5 0 0 0</pose></waypoint>
          </trajectory>
        </script>
      </actor>
      <road name='r'/>
    </world></sdf>)";
  Scene       scene;
  std::string error;
  ASSERT_TRUE(parseSdfWorld(sdf, "", {}, scene, error)) << error;
  EXPECT_EQ(scene.name, "actor_world");
  ASSERT_EQ(scene.objects.size(), 4u);
  // The visual box: the model at (1, 2) turned 90 deg, the link 0.5 up, the visual 0.5 along
  // the model's x, which is the world's y.
  const Object &box = scene.objects[0];
  EXPECT_EQ(box.name, "Cube_1");  // the light took number 0
  EXPECT_NEAR(box.pose.xyz[0], 1.0, 1e-6);
  EXPECT_NEAR(box.pose.xyz[1], 2.5, 1e-6);
  EXPECT_NEAR(box.pose.xyz[2], 0.5, 1e-9);
  EXPECT_NEAR(yawOf(box.pose), kPi / 2, 1e-6);
  EXPECT_NEAR(box.size[0], 2.0, 1e-12);
  EXPECT_EQ(scene.objects[1].shape, Shape::Cylinder);
  EXPECT_NEAR(scene.objects[1].size[1], 0.6, 1e-12);
  EXPECT_EQ(scene.objects[2].name, "Plane_3");  // from the collision: the link has no visual
  EXPECT_NEAR(scene.objects[2].size[0], 4.0, 1e-12);
  EXPECT_NEAR(scene.objects[2].size[1], 6.0, 1e-12);
  const Object &actor = scene.objects[3];
  ASSERT_EQ(actor.waypoints.size(), 3u);
  EXPECT_TRUE(actor.use_times);
  const Motion motion(actor);
  EXPECT_NEAR(motion.at(1.5).xyz[1], 0.0, 1e-9);
  EXPECT_NEAR(motion.at(1.5).xyz[0], 2.0, 1e-9);
  EXPECT_NEAR(yawOf(motion.at(1.5)), kPi / 4, 1e-6);
  EXPECT_NEAR(motion.at(7.5).xyz[1], 0.0, 1e-9);  // round and round: 6 s a lap
  EXPECT_TRUE(scene.unsupported_elements);        // the <road>
  EXPECT_FALSE(scene.missing_assets);

  EXPECT_FALSE(parseSdfWorld("<sdf version='1.7'><model name='m'/></sdf>", "", {}, scene, error));
  EXPECT_FALSE(parseSdfWorld("<robot/>", "", {}, scene, error));
  EXPECT_FALSE(parseSdfWorld("<sdf", "", {}, scene, error));
}

TEST(Motion, timesAreMadeToRiseAndYawTurnsTheShortWay)
{
  Object object;
  object.use_times = true;
  object.waypoints = {{{0, 0, 0}, 3.0, 0.0}, {{1, 0, 0}, -3.0, 2.0}, {{2, 0, 0}, -3.0, 1.0}};
  const Motion motion(object);
  // From 3.0 to -3.0 rad is 0.283 rad the short way, through pi.
  EXPECT_NEAR(std::fabs(yawOf(motion.at(1.0))), kPi, 0.01);
  // The third waypoint's time (1.0) is before the second's (2.0): taken as a millisecond after it.
  EXPECT_NEAR(motion.at(2.0005).xyz[0], 1.5, 1e-6);
}

TEST(SceneModel, bodiesAndMovers)
{
  Scene       scene;
  std::string error;
  ASSERT_TRUE(parseSceneJson(R"({"objects": [
    {"type": "Cube", "position": [0, 0.5, 2], "scale": [1, 1, 1], "isActive": true},
    {"type": "Sphere", "position": [0, 0.5, 4], "scale": [1, 1, 1], "isActive": true,
     "motion": {"speed": 2, "loop": "loop", "waypoints": [{"position": [0, 0.5, 4]}, {"position": [3, 0.5, 4]}]}}]})",
                             scene, error))
      << error;
  const SceneModel model = sceneToMjcf(scene, MeshOptions());
  EXPECT_NE(model.model.bodies.find("<body name=\"@scene/Cube_0\" pos=\"2 -0 0.5\""), std::string::npos) << model.model.bodies;
  EXPECT_NE(model.model.bodies.find("<body name=\"@scene/Sphere_1\""), std::string::npos);
  EXPECT_NE(model.model.bodies.find("mocap=\"true\""), std::string::npos);
  EXPECT_NE(model.model.bodies.find("type=\"ellipsoid\" size=\"0.5 0.5 0.5\""), std::string::npos);
  ASSERT_EQ(model.movers.size(), 1u);
  EXPECT_EQ(model.movers[0].body, "@scene/Sphere_1");
}
