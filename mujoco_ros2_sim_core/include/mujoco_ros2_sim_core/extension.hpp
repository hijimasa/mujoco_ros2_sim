// Extensions of the simulator: what is not needed by every robot (the sensors, what one
// kind of robot needs) lives in a package of its own and is loaded into the node
// when that package is installed and asked for (parameter "extensions").
//
// An extension is a class derived from Extension, exported with pluginlib:
//   PLUGINLIB_EXPORT_CLASS(my_package::MyExtension, mujoco_sim::Extension)
// with a plugin description for the package "mujoco_ros2_sim_core". The node tells it of every robot
// that comes and goes, and calls it before and after every step of the physics. It keeps
// what it knows of each robot itself.
//
// Every call but configure() is made with the simulation's lock held; an extension that
// hears of something on a thread of its own (a parameter set, a message) takes that lock
// (configure() hands it over) before it touches what the calls use.
#pragma once

#include <mujoco/mujoco.h>

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "mujoco_ros2_sim_core/overlay.hpp"
#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"

namespace mujoco_sim
{

// Whose a body is: the entity and its link, empty for the world's own.
struct BodyOwner
{
  std::string entity, link;
};

// The simulation as an extension is handed it: good for the length of the call.
struct Simulation
{
  mjModel       *model{nullptr};  // not const: a sensor may put shapes into another group for the length of its rays
  mjData        *data{nullptr};
  long long      steps{0};  // steps of the physics since the last reset
  const std::vector<BodyOwner> *body_owners{nullptr};  // by the body's number
  // The name a contact's other side goes by: the entity, "Plane" for the floor, or the
  // shape's name for the world's other shapes.
  std::function<std::string(int geom)> contact_name;
  // What the sensors have to show to a window (overlay.hpp); the node's, never null in a call.
  Overlay *overlay{nullptr};
};

class Extension
{
public:
  virtual ~Extension() = default;

  // Once, before anything else: declare parameters, keep the node for publishers and the lock.
  virtual void configure(rclcpp::Node &node, std::mutex &simulation_lock)
  {
    (void)node;
    (void)simulation_lock;
  }
  // The <sensor type="..."> of a URDF that this extension reads itself (the converter then
  // leaves them alone instead of warning of a type it does not know).
  virtual std::vector<std::string> sensorTypes() const { return {}; }
  // Before a robot's URDF is converted: MJCF this extension wants in the robot's model - to
  // go into a link's <body> (added to link_children[<link>]) or among the <sensor>s. Names
  // in it are to be scoped(robot_name, ...).
  virtual void modelAdditions(const std::string &robot_name, const std::string &urdf_xml,
                              std::map<std::string, std::string> &link_children, std::string &sensors)
  {
    (void)robot_name;
    (void)urdf_xml;
    (void)link_children;
    (void)sensors;
  }
  // A robot has been read from its URDF and is about to be put into the model: take from the
  // URDF what is this extension's. Throw std::runtime_error to refuse the robot.
  virtual void robotAdded(const RobotModel &robot, const std::string &urdf_xml)
  {
    (void)robot;
    (void)urdf_xml;
  }
  // The robot is gone (deleted, the world unloaded, or it could not be put into the model).
  virtual void robotRemoved(const std::string &name) { (void)name; }
  // The model was compiled anew (after every robot that comes or goes): every number of a
  // body, a joint or a shape may have changed. A robot the extension knows may be missing
  // from the model for the moment (a world being loaded): its bodies are then not found.
  virtual void modelCompiled(const Simulation &simulation) { (void)simulation; }
  // Before a step: forces and torques are added to data->xfrc_applied (it is zero at the
  // start of the step; other extensions add theirs to it as well).
  virtual void beforeStep(const Simulation &simulation) { (void)simulation; }
  // After a step: what is measured and published.
  virtual void afterStep(const Simulation &simulation) { (void)simulation; }
  // The simulation was put back to its start.
  virtual void stateReset(const Simulation &simulation) { (void)simulation; }
};

// The simulation's time as a stamp, to the nearest nanosecond. (Rounding the fraction alone
// turned 1.9999999999 s, which is what 2000 steps of 1 ms add up to, into 1.000000000 s.)
inline builtin_interfaces::msg::Time stampOf(double t)
{
  builtin_interfaces::msg::Time stamp;
  const long long               nanoseconds = std::llround(t * 1e9);
  stamp.sec                                 = static_cast<int32_t>(nanoseconds / 1000000000LL);
  stamp.nanosec                             = static_cast<uint32_t>(nanoseconds % 1000000000LL);
  return stamp;
}

// How many steps of the physics lie between two messages at a rate.
inline int stepsPer(const mjModel *model, double rate_hz)
{
  return std::max(1, static_cast<int>(std::lround(1.0 / (rate_hz * model->opt.timestep))));
}

// The shapes of the robot whose root body this is, and the groups they are in.
inline void robotGeoms(const mjModel *model, int root_body, std::vector<int> &geoms, std::vector<int> &groups)
{
  geoms.clear();
  groups.clear();
  for (int g = 0; g < model->ngeom; ++g)
  {
    if (model->body_rootid[model->geom_bodyid[g]] == root_body)
    {
      geoms.push_back(g);
      groups.push_back(model->geom_group[g]);
    }
  }
}

// A body and the bodies fixed to it (without a joint between them), as one rigid thing: the
// Unity simulator's URDF importer gives a link on a fixed joint no body of its own.
inline std::vector<int> rigidGroup(const mjModel *model, int anchor)
{
  std::vector<int> group;
  for (int b = anchor; b >= 0 && b < model->nbody; ++b)  // a body's parent comes before it: one pass
  {
    bool fixed_to_group = false;
    if (b != anchor && model->body_jntnum[b] == 0)
    {
      for (int member : group)
      {
        fixed_to_group = fixed_to_group || member == model->body_parentid[b];
      }
    }
    if (b == anchor || fixed_to_group)
    {
      group.push_back(b);
    }
  }
  return group;
}

}  // namespace mujoco_sim
