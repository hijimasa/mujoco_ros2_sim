// What drives a robot from outside besides its joints, as the Unity simulator has it: the
// thrusters (<sensor type="thruster">, the Unity simulator's LinkThruster) and the drive of
// the whole robot by a body velocity (<sensor type="body_twist_drive">, its BodyTwistDrive).
// Part of the node itself, written as an extension: it is always there, and does nothing for
// a robot whose URDF has neither.
#include "drives_extension.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32.hpp>

#include <tinyxml2.h>

#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>

#include "mujoco_ros2_sim_core/drives.hpp"
#include "mujoco_ros2_sim_core/urdf_xml.hpp"

namespace mujoco_sim
{
namespace
{

using tinyxml2::XMLElement;
using urdf::childValue;
using urdf::vec3;

// A topic of the URDF from the root, so that a namespace can go before it.
std::string rooted(const std::string &topic) { return !topic.empty() && topic[0] == '/' ? topic : "/" + topic; }

struct Parsed
{
  std::vector<ThrusterSpec>   thrusters;
  std::vector<TwistDriveSpec> twist_drives;
};

// The two <sensor> types of a URDF's <simulation> (or <unity>). Throws std::runtime_error
// with what is wrong.
Parsed parseUrdf(const std::string &urdf_xml)
{
  tinyxml2::XMLDocument document;
  if (document.Parse(urdf_xml.c_str()) != tinyxml2::XML_SUCCESS)
  {
    throw std::runtime_error("the URDF is not XML");
  }
  const XMLElement *root = document.FirstChildElement("robot");
  if (!root)
  {
    throw std::runtime_error("the URDF has no <robot>");
  }
  std::set<std::string> links;
  for (const XMLElement *l = root->FirstChildElement("link"); l; l = l->NextSiblingElement("link"))
  {
    links.insert(l->Attribute("name") ? l->Attribute("name") : "");
  }
  Parsed out;
  // The sensors are in <simulation>, or in <unity> as the older URDFs have it (the Unity
  // simulator looks for them in that order). A sensor's name is the link it sits on.
  const char *sensors_in = root->FirstChildElement("simulation") ? "simulation" : "unity";
  for (const XMLElement *unity = root->FirstChildElement(sensors_in); unity; unity = unity->NextSiblingElement(sensors_in))
  {
    for (const XMLElement *s = unity->FirstChildElement("sensor"); s; s = s->NextSiblingElement("sensor"))
    {
      const std::string link = s->Attribute("name") ? s->Attribute("name") : "";
      const std::string type = s->Attribute("type") ? s->Attribute("type") : "";
      if (!links.count(link))
      {
        continue;  // the converter has warned of it
      }
      if (type == "thruster")
      {
        ThrusterSpec thruster;
        thruster.link = link;
        thruster.id   = s->Attribute("id") ? s->Attribute("id") : "";
        const XMLElement *origin = s->FirstChildElement("origin");
        const XMLElement *axis   = s->FirstChildElement("axis");
        thruster.position        = vec3(origin ? origin->Attribute("xyz") : nullptr);
        const std::array<double, 3> along = vec3(axis ? axis->Attribute("xyz") : nullptr, {1.0, 0.0, 0.0});
        const double                length = std::sqrt(along[0] * along[0] + along[1] * along[1] + along[2] * along[2]);
        if (length < 1e-9)
        {
          throw std::runtime_error("thruster on '" + link + "': the axis has no length");
        }
        // The axis is given in the thruster's own frame, which <origin rpy> turns against the link's.
        const Pose   turn = poseFromRpy({0.0, 0.0, 0.0}, vec3(origin ? origin->Attribute("rpy") : nullptr));
        const double w = turn.quat[0], x = turn.quat[1], y = turn.quat[2], z = turn.quat[3];
        const double R[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
                                {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
                                {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
        for (size_t k = 0; k < 3; ++k)
        {
          thruster.direction[k] = (R[k][0] * along[0] + R[k][1] * along[1] + R[k][2] * along[2]) / length;
        }
        thruster.max_force        = childValue(s, "max_force", thruster.max_force);
        thruster.initial_throttle = childValue(s, "initial_throttle", thruster.initial_throttle);
        const XMLElement *topic   = s->FirstChildElement("command_topic");
        thruster.command_topic    = topic && topic->GetText() ? topic->GetText() : "";
        out.thrusters.push_back(thruster);
      }
      else if (type == "body_twist_drive")
      {
        TwistDriveSpec drive;
        const XMLElement *topic = s->FirstChildElement("command_topic");
        drive.command_topic            = topic && topic->GetText() ? topic->GetText() : "";
        drive.max_linear_velocity      = childValue(s, "max_linear_velocity", drive.max_linear_velocity);
        drive.max_angular_velocity     = childValue(s, "max_angular_velocity", drive.max_angular_velocity);
        drive.max_linear_acceleration  = childValue(s, "max_linear_acceleration", drive.max_linear_acceleration);
        drive.max_angular_acceleration = childValue(s, "max_angular_acceleration", drive.max_angular_acceleration);
        drive.command_timeout          = childValue(s, "command_timeout", drive.command_timeout);
        out.twist_drives.push_back(drive);
      }
    }
  }
  return out;
}

// The drive by a body velocity (<sensor type="body_twist_drive">): the last command and what
// the robot weighs.
// A thruster (<sensor type="thruster">): the throttle it was last told, from its topic.
struct Thruster
{
  ThrusterSpec                                              spec;
  int                                                       body{-1};
  double                                                    throttle{0.0};
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr   subscription;
};

struct TwistDrive
{
  TwistDriveSpec                                             spec;
  double                                                     vx{0.0}, vy{0.0}, wz{0.0};  // the command, in the body's frame
  double                                                     last_command{0.0};          // [s] simulated time
  bool                                                       has_command{false};
  double                                                     yaw_inertia{1.0};  // of the whole robot about the vertical through its centre of mass
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription;
};

struct Robot
{
  std::string             name, root_link;
  int                     root_body{-1};
  std::vector<TwistDrive> twist_drives;
  std::vector<Thruster>   thrusters;
};

class DrivesExtension : public Extension
{
public:
  void configure(rclcpp::Node &node, std::mutex &simulation_lock) override
  {
    node_ = &node;
    lock_ = &simulation_lock;
  }

  std::vector<std::string> sensorTypes() const override { return {"body_twist_drive", "thruster"}; }

  void robotAdded(const RobotModel &robot, const std::string &urdf_xml) override
  {
    const Parsed parsed = parseUrdf(urdf_xml);
    if (parsed.thrusters.empty() && parsed.twist_drives.empty())
    {
      return;
    }
    const std::string &name = robot.name;
    Robot             &mine = robots_[name];
    mine.name               = name;
    mine.root_link          = robot.root_link;
    for (const auto &spec : parsed.thrusters)
    {
      Thruster thruster;
      thruster.spec     = spec;
      thruster.throttle = spec.initial_throttle;
      mine.thrusters.push_back(std::move(thruster));
    }
    for (const auto &spec : parsed.twist_drives)
    {
      TwistDrive drive;
      drive.spec = spec;
      mine.twist_drives.push_back(drive);
    }
    // The drives by a body velocity listen from here on (the robot is in the model now).
    for (size_t i = 0; i < mine.twist_drives.size(); ++i)
    {
      const std::string topic = robot.topic_namespace + (mine.twist_drives[i].spec.command_topic.empty()
                                                              ? "/" + name + "/cmd_vel"
                                                              : rooted(mine.twist_drives[i].spec.command_topic));
      mine.twist_drives[i].subscription = node_->create_subscription<geometry_msgs::msg::Twist>(
          topic, 10, [this, name, i](const geometry_msgs::msg::Twist::SharedPtr msg) {
            std::lock_guard<std::mutex> guard(*lock_);
            const auto                  it = robots_.find(name);
            if (it == robots_.end() || i >= it->second.twist_drives.size())
            {
              return;
            }
            TwistDrive &drive  = it->second.twist_drives[i];
            drive.vx           = msg->linear.x;
            drive.vy           = msg->linear.y;
            drive.wz           = msg->angular.z;
            drive.last_command = data_->time;
            drive.has_command  = true;
          });
      RCLCPP_INFO(node_->get_logger(), "spawn '%s': driven by a body velocity on %s", name.c_str(), topic.c_str());
    }
    // The thrusters as well; one without a topic keeps its initial throttle.
    for (size_t i = 0; i < mine.thrusters.size(); ++i)
    {
      const ThrusterSpec &spec = mine.thrusters[i].spec;
      if (!spec.command_topic.empty())
      {
        mine.thrusters[i].subscription = node_->create_subscription<std_msgs::msg::Float32>(
            robot.topic_namespace + rooted(spec.command_topic), 10,
            [this, name, i](const std_msgs::msg::Float32::SharedPtr msg) {
              std::lock_guard<std::mutex> guard(*lock_);
              const auto                  it = robots_.find(name);
              if (it != robots_.end() && i < it->second.thrusters.size() && std::isfinite(msg->data))
              {
                it->second.thrusters[i].throttle = msg->data;
              }
            });
      }
      RCLCPP_INFO(node_->get_logger(), "spawn '%s': thruster%s%s on %s, up to %.1f N along (%.3f, %.3f, %.3f) of the link, throttle %s",
                  name.c_str(), spec.id.empty() ? "" : " ", spec.id.c_str(), spec.link.c_str(), spec.max_force, spec.direction[0],
                  spec.direction[1], spec.direction[2],
                  spec.command_topic.empty() ? ("fixed at " + std::to_string(spec.initial_throttle)).c_str()
                                             : ("from " + spec.command_topic).c_str());
    }
  }

  void robotRemoved(const std::string &name) override { robots_.erase(name); }

  void modelCompiled(const Simulation &simulation) override
  {
    take(simulation);
    for (auto &entry : robots_)
    {
      const std::string &name  = entry.first;
      Robot             &robot = entry.second;
      robot.root_body          = mj_name2id(model_, mjOBJ_BODY, scoped(name, robot.root_link).c_str());
      if (robot.root_body < 0)
      {
        continue;  // not in the model for the moment
      }
      // What a twist drive turns: the whole robot's inertia about the vertical through its
      // centre of mass, as it stands now.
      for (auto &drive : robot.twist_drives)
      {
        const mjtNum *com     = data_->subtree_com + 3 * robot.root_body;
        double        inertia = 0.0;
        for (int b = robot.root_body; b < model_->nbody; ++b)
        {
          if (model_->body_rootid[b] != robot.root_body)
          {
            continue;
          }
          const mjtNum *at = data_->xipos + 3 * b;
          const mjtNum *R  = data_->ximat + 9 * b;
          inertia += model_->body_mass[b] * ((at[0] - com[0]) * (at[0] - com[0]) + (at[1] - com[1]) * (at[1] - com[1]));
          for (int axis = 0; axis < 3; ++axis)
          {
            inertia += model_->body_inertia[3 * b + axis] * R[6 + axis] * R[6 + axis];  // the principal axis against the vertical
          }
        }
        drive.yaw_inertia = std::max(inertia, 1e-4);
      }
      for (auto &thruster : robot.thrusters)
      {
        thruster.body = mj_name2id(model_, mjOBJ_BODY, scoped(name, thruster.spec.link).c_str());
      }
    }
  }

  void beforeStep(const Simulation &simulation) override
  {
    take(simulation);
    for (auto &r : robots_)
    {
      for (auto &drive : r.second.twist_drives)
      {
        applyTwistDrive(r.second, drive);
      }
      for (const auto &thruster : r.second.thrusters)
      {
        // The Unity simulator's LinkThruster: the throttle, kept within -1 and 1, times
        // max_force, along the thruster's direction and at its place on the link.
        const ThrusterSpec &spec  = thruster.spec;
        const double        size  = std::min(1.0, std::max(-1.0, thruster.throttle)) * spec.max_force;
        if (thruster.body < 0 || std::abs(size) <= 0.01)
        {
          continue;
        }
        const mjtNum *R = data_->xmat + 9 * thruster.body;
        mjtNum        force[3], offset[3], at[3], arm[3], moment[3];
        mju_mulMatVec(force, R, spec.direction.data(), 3, 3);
        mju_scl3(force, force, size);
        mju_mulMatVec(offset, R, spec.position.data(), 3, 3);
        mju_add3(at, data_->xpos + 3 * thruster.body, offset);
        mju_sub3(arm, at, data_->xipos + 3 * thruster.body);  // xfrc_applied acts at the centre of mass
        mju_cross(moment, arm, force);
        mjtNum *applied = data_->xfrc_applied + 6 * thruster.body;
        for (int k = 0; k < 3; ++k)
        {
          applied[k]     += force[k];
          applied[3 + k] += moment[k];
        }
      }
    }
  }

  void stateReset(const Simulation &simulation) override
  {
    take(simulation);
    for (auto &entry : robots_)
    {
      for (auto &drive : entry.second.twist_drives)
      {
        drive.has_command = false;  // the time starts again: the last command is no command any more
      }
    }
  }

private:
  void take(const Simulation &simulation)
  {
    model_ = simulation.model;
    data_  = simulation.data;
  }

  // The free joint at the root of a robot that can move; -1 for one fixed in the world.
  int rootJoint(const Robot &robot) const
  {
    const int joint = mj_name2id(model_, mjOBJ_JOINT, scoped(robot.name, "root").c_str());
    return (joint >= 0 && model_->jnt_type[joint] == mjJNT_FREE) ? joint : -1;
  }

  // The Unity simulator's BodyTwistDrive: a force and a torque on the robot that take its
  // velocity to the commanded one within one step, as far as the acceleration limits allow.
  // Only the two horizontal directions and the turning about the vertical are driven; the
  // rest is left to gravity and the contacts. Without a command, or after command_timeout
  // without one, the target is zero: the robot is held still (its floor friction is next
  // to nothing, it would drift for ever).
  void applyTwistDrive(const Robot &robot, TwistDrive &drive)
  {
    const int joint = rootJoint(robot);
    if (joint < 0)
    {
      return;
    }
    const TwistDriveSpec &spec = drive.spec;
    const bool active = drive.has_command && !(spec.command_timeout > 0.0 && data_->time - drive.last_command > spec.command_timeout);
    const double vx = active ? drive.vx : 0.0, vy = active ? drive.vy : 0.0, wz = active ? drive.wz : 0.0;
    const double dt = model_->opt.timestep;
    const int    root = robot.root_body;
    const mjtNum *q   = data_->qpos + model_->jnt_qposadr[joint] + 3;

    // The command is in the body's frame: turned into the world's and laid flat.
    const mjtNum body_target[3] = {vx, vy, 0.0};
    mjtNum       target[3];
    mju_rotVecQuat(target, body_target, q);
    target[2]          = 0.0;
    const double speed = std::sqrt(target[0] * target[0] + target[1] * target[1]);
    if (speed > spec.max_linear_velocity)
    {
      target[0] *= spec.max_linear_velocity / speed;
      target[1] *= spec.max_linear_velocity / speed;
    }
    // The velocity of the whole robot's centre of mass.
    twist_jacobian_.resize(static_cast<size_t>(3 * model_->nv));
    mj_jacSubtreeCom(model_, data_, twist_jacobian_.data(), root);
    mjtNum current[3];
    mju_mulMatVec(current, twist_jacobian_.data(), data_->qvel, 3, model_->nv);
    double accel[2] = {(target[0] - current[0]) / dt, (target[1] - current[1]) / dt};
    const double a   = std::sqrt(accel[0] * accel[0] + accel[1] * accel[1]);
    if (a > spec.max_linear_acceleration)
    {
      accel[0] *= spec.max_linear_acceleration / a;
      accel[1] *= spec.max_linear_acceleration / a;
    }
    const double mass     = model_->body_subtreemass[root];
    const mjtNum force[3] = {accel[0] * mass, accel[1] * mass, 0.0};
    // The force has to act at the whole robot's centre of mass; put on the root link it acts
    // at that link's, and the torque of the arm between the two is taken off.
    const mjtNum *com   = data_->subtree_com + 3 * root;
    const mjtNum *at    = data_->xipos + 3 * root;
    const mjtNum  lever[3] = {at[0] - com[0], at[1] - com[1], at[2] - com[2]};
    mjtNum        torque[3];
    mju_cross(torque, lever, force);
    mju_scl3(torque, torque, -1.0);

    // Turning: the root's angular velocity about the vertical (a free joint has it in the body's frame).
    const mjtNum *local = data_->qvel + model_->jnt_dofadr[joint] + 3;
    mjtNum        world[3];
    mju_rotVecQuat(world, local, q);
    const double target_yaw = std::min(std::max(wz, -spec.max_angular_velocity), spec.max_angular_velocity);
    const double turn       = std::min(std::max((target_yaw - world[2]) / dt, -spec.max_angular_acceleration),
                                       spec.max_angular_acceleration);
    torque[2] += turn * drive.yaw_inertia;

    mjtNum *applied = data_->xfrc_applied + 6 * root;
    for (int k = 0; k < 3; ++k)
    {
      applied[k] += force[k];
      applied[3 + k] += torque[k];
    }
  }

  rclcpp::Node *node_{nullptr};
  std::mutex   *lock_{nullptr};
  mjModel      *model_{nullptr};
  mjData       *data_{nullptr};
  std::map<std::string, Robot> robots_;
  std::vector<mjtNum>          twist_jacobian_;  // of a robot's centre of mass, for its twist drive
};

}  // namespace

std::shared_ptr<Extension> makeDrivesExtension() { return std::make_shared<DrivesExtension>(); }

}  // namespace mujoco_sim
