// What the converter makes of the <ros2_control> block: the command interfaces (velocity,
// position, effort) and the command_timeout.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>

#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"

using namespace mujoco_sim;

namespace
{

// An arm on a fixed base, with one more joint beside it; what is asked is put in.
std::string urdf(const std::string &control, const std::string &more = "", const std::string &limit = "")
{
  return R"(<robot name="arm">
  <link name="world"/>
  <link name="base"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="arm"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="wheel"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="fix" type="fixed"><parent link="world"/><child link="base"/></joint>
  <joint name="arm_joint" type="revolute"><parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>)" +
         limit + R"(</joint>
  <joint name="wheel_joint" type="continuous"><parent link="base"/><child link="wheel"/><axis xyz="0 0 1"/></joint>
  <ros2_control name="arm" type="system">)" +
         control + R"(</ros2_control>)" + more + R"(
</robot>)";
}

const CommandedJoint *commandedOf(const RobotModel &model, const std::string &joint)
{
  const auto it = std::find_if(model.commanded.begin(), model.commanded.end(),
                               [&joint](const CommandedJoint &c) { return c.joint == joint; });
  return it == model.commanded.end() ? nullptr : &*it;
}

bool warned(const RobotModel &model, const std::string &text)
{
  return std::any_of(model.warnings.begin(), model.warnings.end(),
                     [&text](const std::string &w) { return w.find(text) != std::string::npos; });
}

}  // namespace

TEST(Commands, effortAloneIsTorqueControl)
{
  const RobotModel model = convertUrdf(
      urdf(R"(<joint name="arm_joint"><command_interface name="effort"/></joint>
              <joint name="wheel_joint"><command_interface name="velocity"/></joint>)"),
      "r", Pose());
  const CommandedJoint *arm = commandedOf(model, "arm_joint");
  ASSERT_NE(arm, nullptr);
  EXPECT_EQ(arm->interface, "effort");
  EXPECT_TRUE(std::isinf(arm->effort_limit));
  // A motor and nothing that holds the joint; the wheel's drive is as it was.
  EXPECT_NE(model.actuators.find("<motor name=\"r/arm_joint\" joint=\"r/arm_joint\"/>"), std::string::npos) << model.actuators;
  EXPECT_NE(model.actuators.find("<velocity name=\"r/wheel_joint\""), std::string::npos) << model.actuators;
  EXPECT_EQ(commandedOf(model, "wheel_joint")->interface, "velocity");
  EXPECT_DOUBLE_EQ(model.command_timeout, 0.0);
}

TEST(Commands, driveWithoutDampingLeavesTheWheelFree)
{
  const std::string control = R"(<joint name="wheel_joint"><command_interface name="velocity"/></joint>)";
  const std::string joint   = R"(<child link="wheel"/><axis xyz="0 0 1"/>)";
  const auto with = [&](const std::string &drive) {
    std::string text = urdf(control);
    text.insert(text.find(joint) + joint.size(), drive);
    return convertUrdf(text, "r", Pose()).actuators;
  };
  // No <drive>, or one with a damping: the velocity drive. A damping of 0 written out: no gain.
  EXPECT_NE(with("").find("kv=\"100\""), std::string::npos) << with("");
  EXPECT_NE(with(R"(<drive stiffness="0.0" damping="1.0e25"/>)").find("kv=\"100\""), std::string::npos);
  EXPECT_NE(with(R"(<drive stiffness="0.0" damping="0.0"/>)").find("<velocity name=\"r/wheel_joint\" joint=\"r/wheel_joint\" kv=\"0\"/>"),
            std::string::npos)
      << with(R"(<drive stiffness="0.0" damping="0.0"/>)");
  EXPECT_NE(with(R"(<drive stiffness="0.0"/>)").find("kv=\"100\""), std::string::npos);
}

TEST(Commands, effortLimitIsTheLesserOfTheTwoAsWritten)
{
  const std::string limit = R"(<limit lower="-1" upper="1" effort="5" velocity="10"/>)";
  // <limit effort> alone: N m as written, not the drives' pi/180.
  RobotModel model = convertUrdf(urdf(R"(<joint name="arm_joint"><command_interface name="effort"/></joint>)", "", limit),
                                 "r", Pose());
  EXPECT_DOUBLE_EQ(commandedOf(model, "arm_joint")->effort_limit, 5.0);
  EXPECT_NE(model.actuators.find("ctrllimited=\"true\" ctrlrange=\"-5 5\""), std::string::npos) << model.actuators;
  // The interface's max under it, of either sign.
  model = convertUrdf(urdf(R"(<joint name="arm_joint"><command_interface name="effort">
                               <param name="min">-2</param><param name="max">-2</param></command_interface></joint>)",
                           "", limit),
                      "r", Pose());
  EXPECT_DOUBLE_EQ(commandedOf(model, "arm_joint")->effort_limit, 2.0);
  // And over it.
  model = convertUrdf(urdf(R"(<joint name="arm_joint"><command_interface name="effort">
                               <param name="max">8</param></command_interface></joint>)",
                           "", limit),
                      "r", Pose());
  EXPECT_DOUBLE_EQ(commandedOf(model, "arm_joint")->effort_limit, 5.0);
}

TEST(Commands, effortBesidePositionKeepsTheDrive)
{
  const RobotModel model = convertUrdf(
      urdf(R"(<joint name="arm_joint"><command_interface name="effort"/><command_interface name="position"/></joint>)"),
      "r", Pose());
  EXPECT_EQ(commandedOf(model, "arm_joint")->interface, "position");
  EXPECT_NE(model.actuators.find("<position name=\"r/arm_joint\""), std::string::npos) << model.actuators;
  EXPECT_EQ(model.actuators.find("<motor"), std::string::npos);
  EXPECT_TRUE(warned(model, "effort beside position"));
}

TEST(Commands, servoModelOfAnEffortJointIsLeftOut)
{
  const RobotModel model = convertUrdf(
      urdf(R"(<joint name="arm_joint"><command_interface name="effort"/></joint>)",
           R"(<servo_model joint="arm_joint"><motor p_gain="20" d_gain="0.5"/></servo_model>)"),
      "r", Pose());
  EXPECT_TRUE(model.servos.empty());
  EXPECT_EQ(commandedOf(model, "arm_joint")->interface, "effort");
  EXPECT_TRUE(warned(model, "commanded by effort"));
}

TEST(Commands, commandTimeout)
{
  const std::string joints = R"(<joint name="wheel_joint"><command_interface name="velocity"/></joint>)";
  EXPECT_DOUBLE_EQ(convertUrdf(urdf(R"(<hardware><param name="command_timeout">0.5</param></hardware>)" + joints), "r", Pose())
                       .command_timeout,
                   0.5);
  // Not a time: none, and said so.
  const RobotModel bad =
      convertUrdf(urdf(R"(<hardware><param name="command_timeout">soon</param></hardware>)" + joints), "r", Pose());
  EXPECT_DOUBLE_EQ(bad.command_timeout, 0.0);
  EXPECT_TRUE(warned(bad, "command_timeout"));
  EXPECT_DOUBLE_EQ(
      convertUrdf(urdf(R"(<hardware><param name="command_timeout">-1</param></hardware>)" + joints), "r", Pose()).command_timeout,
      0.0);
}

// A <light> in a link is a light of the model, at the link and shining along its x.
TEST(Lights, inALinkOfTheUrdf)
{
  const std::string lamp = R"(<?xml version="1.0"?><robot name="lamp"><link name="world"/>
    <link name="body"><light type="spot" rgb="0 1 0" cutoff="20"/><light type="point"/></link>
    <joint name="fixed" type="fixed"><parent link="world"/><child link="body"/></joint></robot>)";
  const RobotModel model = convertUrdf(lamp, "lamp", Pose());
  EXPECT_NE(model.bodies.find("<light name=\"lamp/body/light\" type=\"spot\" pos=\"0 0 0\" dir=\"1 0 0\" diffuse=\"0 1 0\""), std::string::npos)
      << model.bodies;
  EXPECT_NE(model.bodies.find("cutoff=\"20\""), std::string::npos);
  EXPECT_NE(model.bodies.find("<light name=\"lamp/body/light1\""), std::string::npos);  // white, all round
  EXPECT_NE(model.bodies.find("diffuse=\"1 1 1\""), std::string::npos);
  EXPECT_NE(model.bodies.find("cutoff=\"180\""), std::string::npos);
  EXPECT_NE(lightXml("sun", "directional", {1.0, 1.0, 0.5}).find("type=\"directional\""), std::string::npos);
  EXPECT_THROW(lightXml("x", "laser", {1.0, 1.0, 1.0}), std::runtime_error);
}
