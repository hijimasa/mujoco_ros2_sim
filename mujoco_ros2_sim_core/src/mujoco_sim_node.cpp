// mujoco_sim_node: a MuJoCo simulator behind the topics and services of the Unity simulator
// (Unity_ROS2_Robot_Simulator), so that the URDFs, the launch files and the programs written
// for that one run against it unchanged.
//
//   services (simulation_interfaces)
//     /spawn_entity  /delete_entity  /get_entities
//     /set_simulation_state  /get_simulation_state  /reset_simulation
//   per robot (topics as the URDF's <ros2_control> block names them)
//     <joint_commands_topic>  in   sensor_msgs/JointState (position, velocity or effort, as the
//                                  joint's command interface says), one message per interface, with
//                                  only the joints commanded on it (topic_based_ros2_control)
//     <joint_states_topic>    out  every moving joint: angle (not wrapped), rate, drive torque
//     <ground_truth_topic>    out  geometry_msgs/PoseStamped of the root link
//     /<robot>/<link>/scan    out  sensor_msgs/LaserScan, per <unity><sensor type="lidar">
//     /<robot>/<link>/imu     out  sensor_msgs/Imu, per <unity><sensor type="imu">
//   /clock                    out  the simulation's time; every stamp above is in it
//
// The model is one MuJoCo model of the world file and every robot; it is compiled again on
// each spawn and delete, and the state of the robots that stay is carried over by name.
//
// Entities without moving joints (walls, boxes) are objects: the robots collide with them and
// the LiDARs see them.
//
// What is not needed by every robot (the sensors, the window) is in extensions:
// see mujoco_ros2_sim_core/extension.hpp.
//
// Not done yet: two robots do not collide with each other.
#include <mujoco/mujoco.h>

#include <rcl/error_handling.h>
#include <rcl/service.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <simulation_extra_interfaces/srv/apply_link_wrench.hpp>
#include <simulation_extra_interfaces/srv/get_contact_events.hpp>
#include <simulation_interfaces/action/simulate_steps.hpp>
#include <simulation_interfaces/srv/delete_entity.hpp>
#include <simulation_interfaces/srv/get_available_worlds.hpp>
#include <simulation_interfaces/srv/get_current_world.hpp>
#include <simulation_interfaces/srv/get_entities.hpp>
#include <simulation_interfaces/srv/get_entities_states.hpp>
#include <simulation_interfaces/srv/get_entity_bounds.hpp>
#include <simulation_interfaces/srv/get_entity_info.hpp>
#include <simulation_interfaces/srv/get_entity_state.hpp>
#include <simulation_interfaces/srv/get_named_pose_bounds.hpp>
#include <simulation_interfaces/srv/get_named_poses.hpp>
#include <simulation_interfaces/srv/get_simulator_features.hpp>
#include <simulation_interfaces/srv/get_spawnables.hpp>
#include <simulation_interfaces/srv/set_entity_info.hpp>
#include <simulation_interfaces/srv/spawn_entities.hpp>
#include <simulation_interfaces/srv/set_entity_state.hpp>
#include <simulation_interfaces/srv/get_simulation_state.hpp>
#include <simulation_interfaces/srv/reset_simulation.hpp>
#include <simulation_interfaces/srv/load_world.hpp>
#include <simulation_interfaces/srv/set_simulation_state.hpp>
#include <simulation_interfaces/srv/step_simulation.hpp>
#include <simulation_interfaces/srv/unload_world.hpp>
#include <simulation_interfaces/srv/spawn_entity.hpp>

#include <atomic>
#include <chrono>
#include <ctime>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <limits>
#include <list>
#include <cstdlib>
#include <map>
#include <set>
#include <tuple>
#include <memory>
#include <mutex>
#include <random>
#include <regex>
#include <sstream>
#include <thread>

#include <pluginlib/class_loader.hpp>

#include "drives_extension.hpp"
#include "mujoco_ros2_sim_core/extension.hpp"
#include "mujoco_ros2_sim_core/resources.hpp"
#include "mujoco_ros2_sim_core/scene.hpp"
#include "mujoco_ros2_sim_core/servo.hpp"
#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"

namespace mujoco_sim
{

using simulation_interfaces::msg::Result;
using simulation_interfaces::msg::SimulationState;

namespace
{
// The velocity drives. A velocity-commanded joint is driven by
//   force = kv (command - speed), within the joint's force limit,
// with the speed taken at the end of the step, so that the drive is stable for a joint of
// any inertia (a small wheel has 1e-4 kg m^2 against kv dt = 100 * 0.001). An actuator of
// MuJoCo's does not give that: while its force is at the limit it is put on as it stands,
// which throws a light joint past its command in one step and back in the next (the wheels
// of a small robot jumped by 17 rad/s every step), and within the limit the contacts are
// solved without knowing that the force will fall as the joint follows, so that a wheel
// pushes the floor with kv times the whole error.
//
// So each drive is a constraint, solved together with the contacts: a row of the kind
// MuJoCo makes for friction in a joint ("hold the speed at zero with at most this force",
// here a fixed tendon over the joint with frictionloss = the limit), whose softness is set
// so that it gives the law above, and whose zero is moved to the command in the control
// callback - the one place between MuJoCo's writing the rows' references and its solving
// them. The actuator stays in the model with its gain at zero: it holds the command.
struct VelocityDrive
{
  std::string actuator_name, tendon_name;
  int         actuator{-1}, tendon{-1}, dof{-1};
  double      kv{0.0};  // [N m s/rad] or [N s/m], as the model text gave it
};
// Without a force limit in the URDF: a limit that is never met.
constexpr double kNoForceLimit = 1e9;

// What the callback needs, of the model the node runs (the callback is one for the process).
const mjModel   *drive_model = nullptr;
std::vector<int> drive_actuator_of_tendon;  // -1: not a drive

void moveDriveReferences(const mjModel *m, mjData *d)
{
  if (m != drive_model) { return; }
  // The friction rows come after the equalities. Reference acceleration: -B (speed - command).
  for (int i = d->ne; i < d->ne + d->nf; ++i)
  {
    if (d->efc_type[i] != mjCNSTR_FRICTION_TENDON) { continue; }
    const int a = drive_actuator_of_tendon[static_cast<size_t>(d->efc_id[i])];
    if (a >= 0) { d->efc_aref[i] += d->efc_KBIP[4 * i + 1] * d->ctrl[a]; }
  }
}

std::string readFile(const std::string &path)
{
  std::ifstream in(path);
  if (!in)
  {
    throw std::runtime_error("cannot read " + path);
  }
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

// A file's name without its directories and its extension.
std::string stemOf(const std::string &path)
{
  const size_t      slash = path.rfind('/');
  const std::string file  = slash == std::string::npos ? path : path.substr(slash + 1);
  const size_t      dot   = file.rfind('.');
  return dot == std::string::npos || dot == 0 ? file : file.substr(0, dot);
}

// A text between the quotes of a JSON string.
std::string jsonEscaped(const std::string &text)
{
  std::string out;
  for (const char c : text)
  {
    if (c == '"' || c == '\\') { out += '\\'; }
    out += c == '\n' ? ' ' : c;
  }
  return out;
}

simulation_interfaces::msg::Bounds boundsMessage(const resources::Bounds &bounds)
{
  simulation_interfaces::msg::Bounds message;
  message.type = static_cast<uint8_t>(bounds.type);
  for (const auto &point : bounds.points)
  {
    geometry_msgs::msg::Vector3 v;
    v.x = point[0];
    v.y = point[1];
    v.z = point[2];
    message.points.push_back(v);
  }
  return message;
}

std::string joined(const std::vector<std::string> &parts)
{
  std::string out;
  for (size_t i = 0; i < parts.size(); ++i) { out += (i ? "; " : "") + parts[i]; }
  return out;
}

// The most steps one request may ask for (/step_simulation, /simulate_steps), as in the Unity
// simulator: a mistyped request does not take the simulator away for hours.
const uint64_t kMaxStepsPerCall = 100000;

}  // namespace

// A force and a torque on one link for a number of steps (/apply_link_wrench).
struct ActiveWrench
{
  std::string body;  // the link's body in the model, "<entity>/<link>"
  mjtNum      force[3], torque[3];
  long long   remaining_steps;
};

// What one link of an entity touched, and how hard, since the last reset or clear
// (/get_contact_events).
struct ContactAggregate
{
  uint32_t count{0};  // times the contact began
  double   first_time{0.0}, last_time{0.0};
  double   max_impulse{0.0};  // [N s] the largest in one physics step
};

struct Robot
{
  RobotModel model;
  // What is told of the entity (/get_entity_info, and what /get_entities filters by).
  uint8_t                  category{simulation_interfaces::msg::EntityCategory::CATEGORY_OBJECT};
  std::string              description;
  std::vector<std::string> tags;
  int        root_body{-1};
  int        collision_slot{-1};            // which of the robots' collision bits is this one's (-1: not given yet)
  std::vector<int> qpos_adr, dof_adr;       // per model.joints
  std::vector<int> geoms, geom_groups;      // the robot's own shapes and the groups they are in
  std::map<std::string, int>         actuator;   // by URDF joint name
  std::map<std::string, std::string> interface;  // by URDF joint name
  std::map<std::string, double>      effort_limit;  // of the effort joints, by URDF joint name
  std::map<std::string, double>      velocity_limit;  // <limit velocity> of the commanded joints, by URDF joint name
  // Where the position-commanded joints with a velocity limit are to go, by URDF joint name:
  // the actuator's goal is led there no faster than the limit (slewPositions).
  std::map<std::string, double>      position_goal;
  // The watch on the commands (RobotModel::command_timeout): the physics steps since the
  // last one, and whether the drives have been stopped for want of one.
  bool     command_seen{false}, command_timed_out{false};
  uint64_t steps_since_command{0};
  // The joints with a <servo_model>: the rotor of each, and where its joint and its actuator
  // are in the compiled model.
  struct Servo
  {
    servo::Spec  spec;
    servo::State state;
    int          actuator{-1}, qpos_adr{-1}, dof_adr{-1};
  };
  std::map<std::string, Servo> servos;  // by URDF joint name
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr       joint_states_publisher;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr    ground_truth_publisher;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr    joint_command_subscription;
};

class MujocoSimNode : public rclcpp::Node
{
  using SimulateSteps       = simulation_interfaces::action::SimulateSteps;
  using SimulateStepsHandle = rclcpp_action::ServerGoalHandle<SimulateSteps>;

public:
  MujocoSimNode() : Node("mujoco_sim")
  {
    world_path_        = declare_parameter<std::string>("world", "");
    realtime_factor_   = declare_parameter<double>("realtime_factor", 1.0);
    joint_states_rate_ = declare_parameter<double>("joint_states_rate", 50.0);
    ground_truth_rate_ = declare_parameter<double>("ground_truth_rate", 50.0);
    clock_rate_        = declare_parameter<double>("clock_rate", 100.0);
    seed_              = static_cast<uint32_t>(declare_parameter<int>("seed", 1));
    options_.velocity_kv  = declare_parameter<double>("velocity_kv", options_.velocity_kv);
    options_.position_kp  = declare_parameter<double>("position_kp", options_.position_kp);
    options_.position_dampratio = declare_parameter<double>("position_dampratio", options_.position_dampratio);
    options_.effort_scale = declare_parameter<double>("effort_scale", options_.effort_scale);
    options_.servo_joint_side_scale = declare_parameter<double>("servo_joint_side_scale", options_.servo_joint_side_scale);
    options_.visuals          = declare_parameter<bool>("visuals", options_.visuals);
    robot_collisions_         = declare_parameter<bool>("robot_collisions", true);
    options_.decompose_meshes = declare_parameter<bool>("mesh_decomposition", options_.decompose_meshes);
    options_.decomposition_max_hulls =
        static_cast<int>(declare_parameter<int>("mesh_decomposition_max_hulls", options_.decomposition_max_hulls));
    options_.decomposition_resolution =
        static_cast<int>(declare_parameter<int>("mesh_decomposition_resolution", options_.decomposition_resolution));
    options_.decomposition_min_ratio =
        declare_parameter<double>("mesh_decomposition_min_ratio", options_.decomposition_min_ratio);
    mesh_options_.shell_thickness = declare_parameter<double>("mesh_shell_thickness", mesh_options_.shell_thickness);
    mesh_options_.friction        = declare_parameter<double>("mesh_friction", mesh_options_.friction);
    mesh_options_.hfield_cell     = declare_parameter<double>("mesh_hfield_cell", mesh_options_.hfield_cell);
    mesh_options_.hfield_min_triangles =
        static_cast<int>(declare_parameter<int>("mesh_hfield_min_triangles", mesh_options_.hfield_min_triangles));
    if (mesh_options_.hfield_cell <= 0.0 || mesh_options_.shell_thickness <= 0.0)
    {
      throw std::runtime_error("mesh_hfield_cell and mesh_shell_thickness must be positive");
    }
    step_request_dt_      = declare_parameter<double>("step_simulation_dt", step_request_dt_);
    solver_iterations_    = static_cast<int>(declare_parameter<int>("solver_iterations", 0));
    physics_rate_         = declare_parameter<double>("physics_rate", 0.0);
    if (physics_rate_ != 0.0 && (physics_rate_ < 10.0 || physics_rate_ > 10000.0))
    {
      throw std::runtime_error("physics_rate is 0 (as the world file says) or 10 to 10000 [Hz]");
    }
    ground_               = declare_parameter<bool>("ground", true);
    lights_               = declare_parameter<bool>("lights", true);
    playing_              = !declare_parameter<bool>("start_paused", false);
    if (world_path_.empty())
    {
      throw std::runtime_error("parameter 'world' (the path of a MuJoCo world file) is not set");
    }
    world_xml_ = readFile(world_path_);
    // The node's own world counts as the loaded one. It cannot be given as a file to
    // /load_world (it is MJCF, not a scene), so its resource is the scene "nothing on the
    // floor": handing what /get_current_world returns back to /load_world restores it.
    built_in_world_.name        = stemOf(world_path_);
    built_in_world_.description = "Built-in world of the simulator (" + world_path_ + ")";
    built_in_world_.world_resource.resource_string = "{\"name\":\"" + jsonEscaped(built_in_world_.name) +
                                                     "\",\"description\":\"" + jsonEscaped(built_in_world_.description) +
                                                     "\",\"tags\":[],\"objects\":[]}";
    current_world_ = built_in_world_;
    resources_     = resources::loadConfig(declare_parameter<std::string>("simulation_resources", ""));
    options_.package_roots = resources_.spawnable_paths;  // where package:// is looked up as well
    stopped_               = !playing_;                    // started paused: nothing has run yet
    if (!resources_.error.empty())
    {
      RCLCPP_ERROR(get_logger(), "%s", resources_.error.c_str());
    }
    for (const auto &warning : resources_.warnings)
    {
      RCLCPP_WARN(get_logger(), "simulation resources: %s", warning.c_str());
    }
    if (!resources_.path.empty())
    {
      RCLCPP_INFO(get_logger(), "simulation resources %s: %zu spawnable paths, %zu world paths, %zu named poses",
                  resources_.path.c_str(), resources_.spawnable_paths.size(), resources_.world_paths.size(),
                  resources_.named_poses.size());
    }
    loadExtensions(declare_parameter<std::vector<std::string>>("extensions", {"all"}));
    // What can be changed while the node runs: how fast it goes against the clock, how long
    // the solver works on a step, and whether the world's floor and lights are there.
    settings_on_set_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto &p : parameters)
      {
        const std::string &name = p.get_name();
        if (name == "physics_rate")
        {
          // Everything that counts steps (the rates of the sensors and of the topics) counts anew:
          // the model is put together again, as when a robot comes.
          if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
              (p.as_double() != 0.0 && (p.as_double() < 10.0 || p.as_double() > 10000.0)))
          {
            result.successful = false;
            result.reason     = "physics_rate is 0 (as the world file says) or 10 to 10000 [Hz]";
            return result;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          const double                before = physics_rate_;
          physics_rate_                      = p.as_double();
          if (model_ && physics_rate_ != before)
          {
            rebuild();
            RCLCPP_INFO(get_logger(), "the physics now steps %.4g ms (%.0f Hz)", model_->opt.timestep * 1e3, 1.0 / model_->opt.timestep);
          }
          continue;
        }
        if (name != "realtime_factor" && name != "solver_iterations" && name != "ground" && name != "lights")
        {
          continue;
        }
        if ((name == "realtime_factor" && (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE || p.as_double() <= 0.0)) ||
            (name == "solver_iterations" && (p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER || p.as_int() < 0 || p.as_int() > 1000)) ||
            ((name == "ground" || name == "lights") && p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL))
        {
          result.successful = false;
          result.reason     = name == "realtime_factor"     ? "realtime_factor is a number above 0"
                              : name == "solver_iterations" ? "solver_iterations is 0 (as the world file says) to 1000"
                                                            : name + " is true or false";
          return result;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (name == "realtime_factor") { realtime_factor_ = p.as_double(); }
        if (name == "solver_iterations") { solver_iterations_ = static_cast<int>(p.as_int()); }
        if (name == "ground") { ground_ = p.as_bool(); }
        if (name == "lights") { lights_ = p.as_bool(); }
        if (model_)
        {
          applySettings();
        }
      }
      return result;
    });
    {
      std::lock_guard<std::mutex> lock(mutex_);
      rebuild();
    }
    clock_publisher_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

    spawn_service_ = serve<simulation_interfaces::srv::SpawnEntity>("/spawn_entity", &MujocoSimNode::onSpawn);
    delete_service_ = serve<simulation_interfaces::srv::DeleteEntity>("/delete_entity", &MujocoSimNode::onDelete);
    apply_wrench_service_ = serve<simulation_extra_interfaces::srv::ApplyLinkWrench>("/apply_link_wrench", &MujocoSimNode::onApplyWrench);
    contact_events_service_ = serve<simulation_extra_interfaces::srv::GetContactEvents>("/get_contact_events", &MujocoSimNode::onGetContactEvents);
    get_entity_state_service_ = serve<simulation_interfaces::srv::GetEntityState>("/get_entity_state", &MujocoSimNode::onGetEntityState);
    set_entity_state_service_ = serve<simulation_interfaces::srv::SetEntityState>("/set_entity_state", &MujocoSimNode::onSetEntityState);
    entities_service_ = serve<simulation_interfaces::srv::GetEntities>("/get_entities", &MujocoSimNode::onGetEntities);
    set_state_service_ = serve<simulation_interfaces::srv::SetSimulationState>("/set_simulation_state", &MujocoSimNode::onSetState);
    get_state_service_ = serve<simulation_interfaces::srv::GetSimulationState>("/get_simulation_state", &MujocoSimNode::onGetState);
    reset_service_ = serve<simulation_interfaces::srv::ResetSimulation>("/reset_simulation", &MujocoSimNode::onReset);
    step_service_ = serve<simulation_interfaces::srv::StepSimulation>("/step_simulation", &MujocoSimNode::onStep);
    load_world_service_ = serve<simulation_interfaces::srv::LoadWorld>("/load_world", &MujocoSimNode::onLoadWorld);
    unload_world_service_ = serve<simulation_interfaces::srv::UnloadWorld>("/unload_world", &MujocoSimNode::onUnloadWorld);
    spawn_entities_service_ = serve<simulation_interfaces::srv::SpawnEntities>("/spawn_entities", &MujocoSimNode::onSpawnEntities);
    entities_states_service_ = serve<simulation_interfaces::srv::GetEntitiesStates>("/get_entities_states", &MujocoSimNode::onGetEntitiesStates);
    get_entity_info_service_ = serve<simulation_interfaces::srv::GetEntityInfo>("/get_entity_info", &MujocoSimNode::onGetEntityInfo);
    set_entity_info_service_ = serve<simulation_interfaces::srv::SetEntityInfo>("/set_entity_info", &MujocoSimNode::onSetEntityInfo);
    entity_bounds_service_ = serve<simulation_interfaces::srv::GetEntityBounds>("/get_entity_bounds", &MujocoSimNode::onGetEntityBounds);
    spawnables_service_ = serve<simulation_interfaces::srv::GetSpawnables>("/get_spawnables", &MujocoSimNode::onGetSpawnables);
    named_poses_service_ = serve<simulation_interfaces::srv::GetNamedPoses>("/get_named_poses", &MujocoSimNode::onGetNamedPoses);
    named_pose_bounds_service_ = serve<simulation_interfaces::srv::GetNamedPoseBounds>("/get_named_pose_bounds", &MujocoSimNode::onGetNamedPoseBounds);
    features_service_ = serve<simulation_interfaces::srv::GetSimulatorFeatures>("/get_simulator_features", &MujocoSimNode::onGetFeatures);
    current_world_service_ = serve<simulation_interfaces::srv::GetCurrentWorld>("/get_current_world", &MujocoSimNode::onGetCurrentWorld);
    available_worlds_service_ = serve<simulation_interfaces::srv::GetAvailableWorlds>("/get_available_worlds", &MujocoSimNode::onGetAvailableWorlds);
    // Goals are always taken: what is wrong with one (not paused, too many steps) is told in
    // the result, with the goal aborted, as the action's definition has it.
    simulate_steps_server_ = rclcpp_action::create_server<SimulateSteps>(
        this, "/simulate_steps",
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const SimulateSteps::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<SimulateStepsHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const std::shared_ptr<SimulateStepsHandle> handle) { onStepsGoal(handle); });

    RCLCPP_INFO(get_logger(), "MuJoCo %s, world %s, step %.4g ms, %s", mj_versionString(), world_path_.c_str(),
                model_->opt.timestep * 1e3, playing_ ? "playing" : "paused");
    thread_ = std::thread(&MujocoSimNode::run, this);
  }

  ~MujocoSimNode() override
  {
    running_ = false;
    if (thread_.joinable())
    {
      thread_.join();
    }
    if (stepping_thread_.joinable())
    {
      stepping_thread_.join();
    }
    extensions_.clear();  // before the loader that holds their code
    if (data_) { mj_deleteData(data_); }
    if (drive_model == model_) { drive_model = nullptr; }
    if (model_) { mj_deleteModel(model_); }
  }

private:
  // ---- the extensions --------------------------------------------------------------------

  // The extensions asked for: "all" for every one that is installed, or their names.
  void loadExtensions(const std::vector<std::string> &wanted)
  {
    // The node's own: the thrusters and the drive by a body velocity (drives_extension.cpp).
    {
      std::shared_ptr<Extension> drives = makeDrivesExtension();
      drives->configure(*this, mutex_);
      extensions_.push_back(drives);
      for (const std::string &type : drives->sensorTypes()) { options_.extension_sensor_types.push_back(type); }
    }
    std::vector<std::string> names = extension_loader_.getDeclaredClasses();
    std::sort(names.begin(), names.end());
    const bool all = std::find(wanted.begin(), wanted.end(), "all") != wanted.end();
    for (const std::string &want : wanted)
    {
      if (want != "all" && !want.empty() && std::find(names.begin(), names.end(), want) == names.end())
      {
        std::string known;
        for (const std::string &n : names) { known += (known.empty() ? "" : ", ") + n; }
        throw std::runtime_error("extension '" + want + "' is not installed (installed: " + (known.empty() ? "none" : known) + ")");
      }
    }
    for (const std::string &name : names)
    {
      if (!all && std::find(wanted.begin(), wanted.end(), name) == wanted.end())
      {
        continue;
      }
      std::shared_ptr<Extension> extension = extension_loader_.createSharedInstance(name);
      extension->configure(*this, mutex_);
      extensions_.push_back(extension);
      for (const std::string &type : extension->sensorTypes()) { options_.extension_sensor_types.push_back(type); }
      RCLCPP_INFO(get_logger(), "extension '%s'", name.c_str());
    }
  }

  Simulation simulation()
  {
    Simulation s;
    s.model       = model_;
    s.data        = data_;
    s.steps       = steps_;
    s.body_owners = &body_owner_;
    s.contact_name = [this](int geom) { return contactName(geom); };
    s.overlay      = &overlay_;
    return s;
  }

  void forgetRobot(const std::string &name)
  {
    for (auto &extension : extensions_) { extension->robotRemoved(name); }
    overlay_.forget(name);
  }

  // ---- the model ------------------------------------------------------------------------

  // Compiles the world and every robot; the state of what stays is carried over by name.
  // Throws (and leaves the running model as it was) when the model does not compile.
  void rebuild()
  {
    std::vector<RobotModel> models;
    models.push_back(scene_model_.model);  // the scenery of the world that is loaded
    for (const auto &r : robots_)
    {
      models.push_back(r.second->model);
    }
    const std::string xml = composeModel(world_xml_, models);
    char              error[1000] = "";
    mjSpec           *spec        = mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error));
    if (!spec)
    {
      throw std::runtime_error(std::string("MuJoCo does not parse the model: ") + error);
    }
    std::vector<VelocityDrive> drives = makeVelocityDrives(spec);
    mjModel *model = mj_compile(spec, nullptr);
    if (!model)
    {
      const std::string why = mjs_getError(spec);
      mj_deleteSpec(spec);
      throw std::runtime_error("MuJoCo does not compile the model: " + why);
    }
    mj_deleteSpec(spec);
    mjData *data = mj_makeData(model);

    if (model_)
    {
      data->time = data_->time;
      for (int j = 0; j < model_->njnt; ++j)
      {
        const char *name = mj_id2name(model_, mjOBJ_JOINT, j);
        const int   to   = name ? mj_name2id(model, mjOBJ_JOINT, name) : -1;
        if (to < 0 || model->jnt_type[to] != model_->jnt_type[j])
        {
          continue;
        }
        const int nq = model_->jnt_type[j] == mjJNT_FREE ? 7 : (model_->jnt_type[j] == mjJNT_BALL ? 4 : 1);
        const int nv = model_->jnt_type[j] == mjJNT_FREE ? 6 : (model_->jnt_type[j] == mjJNT_BALL ? 3 : 1);
        std::copy_n(data_->qpos + model_->jnt_qposadr[j], nq, data->qpos + model->jnt_qposadr[to]);
        std::copy_n(data_->qvel + model_->jnt_dofadr[j], nv, data->qvel + model->jnt_dofadr[to]);
      }
      for (int a = 0; a < model_->nu; ++a)
      {
        const char *name = mj_id2name(model_, mjOBJ_ACTUATOR, a);
        const int   to   = name ? mj_name2id(model, mjOBJ_ACTUATOR, name) : -1;
        if (to >= 0)
        {
          data->ctrl[to] = data_->ctrl[a];
        }
      }
      mj_deleteData(data_);
      mj_deleteModel(model_);
    }
    model_ = model;
    data_  = data;
    compiled_iterations_ = model_->opt.iterations;
    if (physics_rate_ > 0.0)
    {
      model_->opt.timestep = 1.0 / physics_rate_;
    }
    floor_as_compiled_.clear();
    lights_as_compiled_.clear();
    applySettings();
    resolveVelocityDrives(drives);
    mj_forward(model_, data_);
    for (auto &r : robots_)
    {
      resolve(*r.second);
    }
    // The scenery that moves: the bodies MuJoCo lets be put by hand.
    mover_mocap_.clear();
    for (const auto &mover : scene_model_.movers)
    {
      const int body = mj_name2id(model_, mjOBJ_BODY, mover.body.c_str());
      mover_mocap_.push_back(body >= 0 ? model_->body_mocapid[body] : -1);
    }
    // Whose each body is, for the contact records.
    body_owner_.assign(static_cast<size_t>(model_->nbody), BodyOwner());
    for (int b = 1; b < model_->nbody; ++b)
    {
      const char       *body_name = mj_id2name(model_, mjOBJ_BODY, b);
      const std::string full      = body_name ? body_name : "";
      const size_t      slash     = full.find('/');
      if (slash != std::string::npos && robots_.count(full.substr(0, slash)))
      {
        body_owner_[static_cast<size_t>(b)] = {full.substr(0, slash), full.substr(slash + 1)};
      }
    }
    clock_every_ = stepsPer(clock_rate_);
    // Last, with everything of the new model in place (the owners above among it).
    for (auto &extension : extensions_) { extension->modelCompiled(simulation()); }
  }

  // The settings that can be changed while the node runs, put on the model as it is now:
  // solver_iterations (0: what the world file says), ground (false: the world's own planes
  // are not there - nothing rests on them, no ray meets them, no camera sees them) and lights
  // (false: the world's lights are out; what the headlight gives from all around stays).
  void applySettings()
  {
    model_->opt.iterations = solver_iterations_ > 0 ? solver_iterations_ : compiled_iterations_;
    if (floor_as_compiled_.empty())
    {
      for (int g = 0; g < model_->ngeom; ++g)
      {
        if (model_->geom_bodyid[g] == 0 && model_->geom_type[g] == mjGEOM_PLANE)
        {
          floor_as_compiled_.push_back({g, model_->geom_contype[g], model_->geom_conaffinity[g], model_->geom_rgba[4 * g + 3]});
        }
      }
    }
    for (const FloorAsCompiled &floor : floor_as_compiled_)
    {
      model_->geom_contype[floor.geom]      = ground_ ? floor.contype : 0;
      model_->geom_conaffinity[floor.geom]  = ground_ ? floor.conaffinity : 0;
      model_->geom_rgba[4 * floor.geom + 3] = ground_ ? floor.alpha : 0.0f;
    }
    if (lights_as_compiled_.empty())
    {
      lights_as_compiled_.assign(model_->light_active, model_->light_active + model_->nlight);
    }
    for (int l = 0; l < model_->nlight; ++l)
    {
      model_->light_active[l] = lights_ ? lights_as_compiled_[static_cast<size_t>(l)] : 0;
    }
  }

  int stepsPer(double rate_hz) const
  {
    return std::max(1, static_cast<int>(std::lround(1.0 / (rate_hz * model_->opt.timestep))));
  }

  int idOf(int type, const std::string &name) const
  {
    const int id = mj_name2id(model_, type, name.c_str());
    if (id < 0)
    {
      throw std::runtime_error("'" + name + "' is not in the compiled model");
    }
    return id;
  }

  // Robots collide with each other, not with themselves. The model text gives every shape of
  // a robot (an entity with joints) contype 2 and conaffinity 1: it meets the world and the
  // objects (contype 1, conaffinity 1) and no robot's shape, its own included - within one
  // robot wheels and body may overlap. Here each robot gets a bit of its own for contype and
  // every bit but that one for conaffinity, so that its shapes meet those of every other
  // robot and still not each other. There are 30 such bits (bit 0 is the world's): from the
  // 31st robot on, bits are shared, and two robots with the same bit pass through each other.
  void collideWithOtherRobots(Robot &robot)
  {
    if (!robot_collisions_) { return; }
    const bool is_robot = std::any_of(robot.geoms.begin(), robot.geoms.end(), [this](int g) {
      return model_->geom_contype[g] == 2 && model_->geom_conaffinity[g] == 1;
    });
    if (!is_robot) { return; }
    if (robot.collision_slot < 0)
    {
      std::vector<int> users(30, 0);
      for (const auto &r : robots_)
      {
        if (r.second->collision_slot >= 0) { ++users[static_cast<size_t>(r.second->collision_slot)]; }
      }
      robot.collision_slot = static_cast<int>(std::min_element(users.begin(), users.end()) - users.begin());
      if (users[static_cast<size_t>(robot.collision_slot)] > 0)
      {
        RCLCPP_WARN(get_logger(), "'%s': more than 30 robots, it does not collide with those that share its collision bit",
                    robot.model.name.c_str());
      }
    }
    const int own = 1 << (1 + robot.collision_slot);
    for (int g : robot.geoms)
    {
      if (model_->geom_contype[g] == 2 && model_->geom_conaffinity[g] == 1)
      {
        model_->geom_contype[g]     = own;
        model_->geom_conaffinity[g] = 0x7fffffff & ~own;
      }
    }
    // MuJoCo first sorts out pairs of bodies by what their shapes have together, which it
    // worked out when the model was compiled.
    std::set<int> bodies;
    for (int g : robot.geoms) { bodies.insert(model_->geom_bodyid[g]); }
    for (int b : bodies)
    {
      int contype = 0, conaffinity = 0;
      for (int g = model_->body_geomadr[b]; g < model_->body_geomadr[b] + model_->body_geomnum[b]; ++g)
      {
        contype |= model_->geom_contype[g];
        conaffinity |= model_->geom_conaffinity[g];
      }
      model_->body_contype[b]     = contype;
      model_->body_conaffinity[b] = conaffinity;
    }
  }

  // The robot's places in the compiled model.
  void resolve(Robot &robot)
  {
    const std::string &name = robot.model.name;
    robot.root_body         = idOf(mjOBJ_BODY, scoped(name, robot.model.root_link));
    robot.geoms.clear();
    robot.geom_groups.clear();
    for (int g = 0; g < model_->ngeom; ++g)
    {
      if (model_->body_rootid[model_->geom_bodyid[g]] == robot.root_body)
      {
        robot.geoms.push_back(g);
        robot.geom_groups.push_back(model_->geom_group[g]);
      }
    }
    collideWithOtherRobots(robot);
    robot.qpos_adr.clear();
    robot.dof_adr.clear();
    for (const auto &joint : robot.model.joints)
    {
      const int id = idOf(mjOBJ_JOINT, scoped(name, joint));
      robot.qpos_adr.push_back(model_->jnt_qposadr[id]);
      robot.dof_adr.push_back(model_->jnt_dofadr[id]);
    }
    robot.actuator.clear();
    for (const auto &commanded : robot.model.commanded)
    {
      robot.actuator[commanded.joint]  = idOf(mjOBJ_ACTUATOR, scoped(name, commanded.joint));
      robot.interface[commanded.joint] = commanded.interface;
      robot.effort_limit[commanded.joint] = commanded.effort_limit;
      robot.velocity_limit[commanded.joint] = commanded.velocity_limit;
    }
    for (auto &entry : robot.servos)
    {
      const int joint       = idOf(mjOBJ_JOINT, scoped(name, entry.first));
      entry.second.actuator = robot.actuator.at(entry.first);
      entry.second.qpos_adr = model_->jnt_qposadr[joint];
      entry.second.dof_adr  = model_->jnt_dofadr[joint];
    }
  }

  // ---- stepping and publishing ----------------------------------------------------------

  void run()
  {
    auto next = std::chrono::steady_clock::now();
    while (running_ && rclcpp::ok())
    {
      double step_s;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        step_s = model_->opt.timestep / std::max(1e-3, realtime_factor_);
        if (playing_)
        {
          stepOnce();
        }
      }
      next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(step_s));
      const auto now = std::chrono::steady_clock::now();
      if (now > next + std::chrono::milliseconds(100))
      {
        // Far behind (a slow spell, or a spawn): go on from here, without a burst of steps.
        next = now;
      }
      std::this_thread::sleep_until(next);
    }
  }

  void publish()
  {
    const auto stamp = stampOf(data_->time);
    if (steps_ % clock_every_ == 0)
    {
      rosgraph_msgs::msg::Clock clock;
      clock.clock = stamp;
      clock_publisher_->publish(clock);
    }
    const bool joint_states_due = steps_ % stepsPer(joint_states_rate_) == 0;
    const bool ground_truth_due = steps_ % stepsPer(ground_truth_rate_) == 0;
    for (auto &entry : robots_)
    {
      Robot &robot = *entry.second;
      if (joint_states_due && robot.joint_states_publisher)
      {
        sensor_msgs::msg::JointState msg;
        msg.header.stamp = stamp;
        msg.name         = robot.model.joints;
        for (size_t i = 0; i < robot.model.joints.size(); ++i)
        {
          msg.position.push_back(data_->qpos[robot.qpos_adr[i]]);
          msg.velocity.push_back(data_->qvel[robot.dof_adr[i]]);
          msg.effort.push_back(data_->qfrc_actuator[robot.dof_adr[i]] + drive_effort_[static_cast<size_t>(robot.dof_adr[i])]);
        }
        robot.joint_states_publisher->publish(msg);
      }
      if (ground_truth_due && robot.ground_truth_publisher)
      {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp       = stamp;
        msg.header.frame_id    = "world";
        const mjtNum *p        = data_->xpos + 3 * robot.root_body;
        const mjtNum *q        = data_->xquat + 4 * robot.root_body;
        msg.pose.position.x    = p[0];
        msg.pose.position.y    = p[1];
        msg.pose.position.z    = p[2];
        msg.pose.orientation.w = q[0];
        msg.pose.orientation.x = q[1];
        msg.pose.orientation.y = q[2];
        msg.pose.orientation.z = q[3];
        robot.ground_truth_publisher->publish(msg);
      }
    }
    for (auto &extension : extensions_) { extension->afterStep(simulation()); }
  }

  // ---- commands -------------------------------------------------------------------------

  // A service whose response is kept until its client can take it.
  //
  // rclcpp sends a response once and drops it ("failed to send response ... (timeout)") when
  // the client's side of the reply is not known to this node yet. A client that calls the
  // moment it sees the service - one process for one call, as spawn_entity is - can be that
  // early; without a time limit of its own it then waits for ever. So the response is sent
  // here, and one that could not go is tried again from a timer.
  template <typename S>
  typename rclcpp::Service<S>::SharedPtr
  serve(const std::string &name, void (MujocoSimNode::*handler)(std::shared_ptr<typename S::Request>,
                                                                std::shared_ptr<typename S::Response>))
  {
    return create_service<S>(
        name, [this, name, handler](std::shared_ptr<rclcpp::Service<S>> service, std::shared_ptr<rmw_request_id_t> id,
                                    std::shared_ptr<typename S::Request> request) {
          RCLCPP_DEBUG(get_logger(), "request of %s", name.c_str());
          auto response = std::make_shared<typename S::Response>();
          (this->*handler)(request, response);
          respond(name, [service, id, response]() {
            return rcl_send_response(service->get_service_handle().get(), id.get(), response.get());
          });
        });
  }

  void respond(const std::string &name, std::function<rcl_ret_t()> send)
  {
    const rcl_ret_t result = send();
    if (result == RCL_RET_OK)
    {
      return;
    }
    if (result != RCL_RET_TIMEOUT)
    {
      RCLCPP_ERROR(get_logger(), "failed to send the response of %s: %s", name.c_str(), rcl_get_error_string().str);
      rcl_reset_error();
      return;
    }
    rcl_reset_error();
    RCLCPP_DEBUG(get_logger(), "the client of %s is not ready for the response: kept", name.c_str());
    late_responses_.push_back({name, std::move(send), std::chrono::steady_clock::now() + kLateResponseLimit});
    if (!late_response_timer_)
    {
      late_response_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { sendLateResponses(); });
    }
  }

  // One try of the rmw waits up to 0.1 s for the client by itself, so this is not a busy loop.
  void sendLateResponses()
  {
    for (auto it = late_responses_.begin(); it != late_responses_.end();)
    {
      const rcl_ret_t result = it->send();
      if (result == RCL_RET_OK)
      {
        RCLCPP_DEBUG(get_logger(), "the kept response of %s was sent", it->name.c_str());
        it = late_responses_.erase(it);
        continue;
      }
      const std::string why = rcl_get_error_string().str;
      rcl_reset_error();
      if (result != RCL_RET_TIMEOUT || std::chrono::steady_clock::now() > it->give_up)
      {
        RCLCPP_WARN(get_logger(), "the response of %s was not sent: %s", it->name.c_str(), why.c_str());
        it = late_responses_.erase(it);
        continue;
      }
      ++it;
    }
    if (late_responses_.empty())
    {
      late_response_timer_.reset();
    }
  }

  void onJointCommand(const std::string &robot_name, const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto                  it = robots_.find(robot_name);
    if (it == robots_.end())
    {
      return;
    }
    Robot &robot = *it->second;
    // A command is a sign of life, whatever is in it.
    robot.command_seen        = true;
    robot.command_timed_out   = false;
    robot.steps_since_command = 0;
    for (size_t i = 0; i < msg->name.size(); ++i)
    {
      const auto actuator = robot.actuator.find(msg->name[i]);
      if (actuator == robot.actuator.end())
      {
        continue;
      }
      // A joint with a servo model: the command is the servo's, position and velocity both,
      // whichever interface the joint is commanded by (as in the Unity simulator).
      const auto servo_at = robot.servos.find(msg->name[i]);
      if (servo_at != robot.servos.end())
      {
        Robot::Servo &servo = servo_at->second;
        if (!servo.state.started)
        {
          servo::reset(servo.state, data_->qpos[servo.qpos_adr]);
        }
        const double nothing = std::numeric_limits<double>::quiet_NaN();
        servo::command(servo.state, i < msg->position.size() ? msg->position[i] : nothing,
                       i < msg->velocity.size() ? msg->velocity[i] : nothing);
        continue;
      }
      const std::string &interface = robot.interface[msg->name[i]];
      if (interface == "effort")
      {
        // Held until the next command, as an effort interface is; position and velocity are
        // not this joint's.
        if (i < msg->effort.size() && std::isfinite(msg->effort[i]))
        {
          const double limit            = robot.effort_limit[msg->name[i]];
          data_->ctrl[actuator->second] = std::clamp(msg->effort[i], -limit, limit);
        }
      }
      else if (interface == "velocity" && i < msg->velocity.size())
      {
        // No faster than the joint's <limit velocity>, the joint's top speed in the Unity simulator.
        const double limit            = robot.velocity_limit[msg->name[i]];
        data_->ctrl[actuator->second] = std::clamp(msg->velocity[i], -limit, limit);
      }
      else if (interface == "position" && i < msg->position.size())
      {
        // A goal beyond the joint's limits is taken to the limit: the limit is a soft one here,
        // and a stiff drive would push the joint past it (the Unity simulator's is hard).
        double    goal  = msg->position[i];
        const int joint = model_->actuator_trnid[2 * actuator->second];
        if (joint >= 0 && model_->jnt_limited[joint])
        {
          goal = std::clamp(goal, model_->jnt_range[2 * joint], model_->jnt_range[2 * joint + 1]);
        }
        // With a <limit velocity> the actuator's goal is led there at that speed at most: a
        // goal far away would otherwise be a blow of kp times the distance (a steering joint
        // sent 90 degrees at once threw its robot about).
        if (std::isfinite(robot.velocity_limit[msg->name[i]])) { robot.position_goal[msg->name[i]] = goal; }
        else { data_->ctrl[actuator->second] = goal; }
      }
    }
  }

  // ---- services -------------------------------------------------------------------------

  void onSpawn(const std::shared_ptr<simulation_interfaces::srv::SpawnEntity::Request>  request,
               std::shared_ptr<simulation_interfaces::srv::SpawnEntity::Response>       response)
  {
    const auto spawned = spawn(request->name, request->allow_renaming, request->entity_resource,
                               request->entity_namespace, request->initial_pose);
    response->result      = spawned.result;
    response->entity_name = spawned.entity_name;
  }

  // /spawn_entities: each request as /spawn_entity takes it, one after the other; those that
  // can be spawned are, and the result of each is told.
  void onSpawnEntities(const std::shared_ptr<simulation_interfaces::srv::SpawnEntities::Request> request,
                       std::shared_ptr<simulation_interfaces::srv::SpawnEntities::Response>      response)
  {
    bool failed = false;
    for (const auto &one : request->spawn_requests)
    {
      response->results.push_back(
          spawn(one.name, one.allow_renaming, one.entity_resource, one.entity_namespace, one.initial_pose));
      failed = failed || response->results.back().result.result != Result::RESULT_OK;
    }
    response->result.result = failed ? simulation_interfaces::srv::SpawnEntities::Response::ENTITIES_SPAWN_FAILED
                                     : Result::RESULT_OK;
    response->result.error_message = failed ? "At least one spawn request failed; see results" : "";
  }

  // One entity put into the world.
  simulation_interfaces::msg::SpawnResult spawn(const std::string &requested_name, bool allow_renaming,
                                                const simulation_interfaces::msg::Resource &resource,
                                                const std::string                          &entity_namespace,
                                                const geometry_msgs::msg::PoseStamped      &initial_pose)
  {
    using Response = simulation_interfaces::msg::SpawnResult;
    Response  spawned;
    Response *response = &spawned;
    // The model is made ready without holding the simulation (cutting a robot's collision
    // meshes into convex pieces takes seconds); it is held from where the robot is put in.
    // The robots are changed by the services only, which run one at a time, so that looking
    // at them here needs no lock.
    if (!world_loaded_)
    {
      response->result.result        = Result::RESULT_INCORRECT_STATE;
      response->result.error_message = "No world is loaded; call load_world first";
      return spawned;
    }
    // A mesh file (.stl, .obj) is a fixed object; anything else is a URDF.
    const std::string &uri  = resource.uri;
    const std::string  path = uri.rfind("file://", 0) == 0 ? uri.substr(7) : uri;
    const bool         mesh = isMeshFile(path);
    std::string        urdf;
    if (!mesh)
    {
      try
      {
        urdf = path.empty() ? resource.resource_string : readFile(path);
      }
      catch (const std::exception &e)
      {
        response->result.result        = Response::NO_RESOURCE;
        response->result.error_message = e.what();
        return spawned;
      }
      if (urdf.empty())
      {
        response->result.result        = Response::NO_RESOURCE;
        response->result.error_message = "neither a uri nor a resource string";
        return spawned;
      }
    }

    // Without a name the entity is called as the URDF's <robot name="...">, as in the Unity
    // simulator (launch files rely on it); a mesh, as its file without the extension.
    std::string name = requested_name;
    if (name.empty())
    {
      name = mesh ? stemOf(path) : urdfRobotName(urdf);
    }
    if (name.empty() || name.find('/') != std::string::npos)
    {
      response->result.result        = Response::NAME_INVALID;
      response->result.error_message = "no name, or a name with '/': '" + name + "'";
      return spawned;
    }
    if (robots_.count(name))
    {
      // Taken: with allow_renaming the first of name_1, name_2, ... that is free.
      std::string free_name;
      for (int i = 1; allow_renaming && i < 1000 && free_name.empty(); ++i)
      {
        const std::string candidate = name + "_" + std::to_string(i);
        free_name                   = robots_.count(candidate) ? "" : candidate;
      }
      if (free_name.empty())
      {
        response->result.result        = Response::NAME_NOT_UNIQUE;
        response->result.error_message = allow_renaming
                                             ? "Entity name '" + name + "' is already taken, and so are '" + name + "_1' to '" + name + "_999'"
                                             : "Entity name '" + name + "' is already taken; set allow_renaming to spawn anyway";
        return spawned;
      }
      name = free_name;
    }
    // entity_namespace goes before every topic of the entity ("/<namespace>/<topic>"), so
    // that two robots of one URDF, whose topics the URDF gives, do not share them.
    std::string topic_namespace = entity_namespace;
    while (!topic_namespace.empty() && topic_namespace.front() == '/') { topic_namespace.erase(0, 1); }
    while (!topic_namespace.empty() && topic_namespace.back() == '/') { topic_namespace.pop_back(); }
    if (!topic_namespace.empty())
    {
      if (!std::regex_match(topic_namespace, std::regex("[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*")))
      {
        response->result.result        = Response::NAMESPACE_INVALID;
        response->result.error_message = "entity_namespace '" + entity_namespace + "' is not a ROS namespace";
        return spawned;
      }
      topic_namespace = "/" + topic_namespace;
    }

    Pose        pose;
    const auto &p    = initial_pose.pose;
    const double norm = std::sqrt(p.orientation.w * p.orientation.w + p.orientation.x * p.orientation.x +
                                  p.orientation.y * p.orientation.y + p.orientation.z * p.orientation.z);
    if (!(std::isfinite(p.position.x) && std::isfinite(p.position.y) && std::isfinite(p.position.z) && std::isfinite(norm)))
    {
      response->result.result        = Response::INVALID_POSE;
      response->result.error_message = "initial_pose has a value that is not finite";
      return spawned;
    }
    pose.xyz = {p.position.x, p.position.y, p.position.z};
    if (norm > 1e-9)
    {
      pose.quat = {p.orientation.w / norm, p.orientation.x / norm, p.orientation.y / norm, p.orientation.z / norm};
    }

    auto robot = std::make_shared<Robot>();
    robot->category    = mesh ? simulation_interfaces::msg::EntityCategory::CATEGORY_OBJECT
                              : simulation_interfaces::msg::EntityCategory::CATEGORY_ROBOT;
    robot->description = "Spawned from " + (uri.empty() ? std::string("a resource string") : uri);
    try
    {
      ConvertOptions options = options_;
      if (!mesh)
      {
        for (auto &extension : extensions_) { extension->modelAdditions(name, urdf, options.link_children, options.sensors); }
      }
      robot->model = mesh ? convertMesh(path, name, pose, mesh_options_) : convertUrdf(urdf, name, pose, options);
    }
    catch (const std::exception &e)
    {
      response->result.result        = Response::RESOURCE_PARSE_ERROR;
      response->result.error_message = e.what();
      RCLCPP_ERROR(get_logger(), "spawn '%s': %s", name.c_str(), e.what());
      return spawned;
    }
    for (const auto &n : robot->model.notes)
    {
      RCLCPP_INFO(get_logger(), "spawn '%s': %s", name.c_str(), n.c_str());
    }
    for (servo::Spec spec : robot->model.servos)
    {
      spec.command_period          = step_request_dt_;  // the rate the Unity simulator takes commands at
      robot->servos[spec.joint].spec = spec;
    }
    for (const auto &w : robot->model.warnings)
    {
      RCLCPP_WARN(get_logger(), "spawn '%s': %s", name.c_str(), w.c_str());
    }
    const auto rooted = [](const std::string &topic) { return !topic.empty() && topic[0] == '/' ? topic : "/" + topic; };
    robot->model.topic_namespace = topic_namespace;
    if (!robot->model.fixed)
    {
      robot->model.joint_states_topic   = topic_namespace + rooted(robot->model.joint_states_topic);
      robot->model.joint_commands_topic = topic_namespace + rooted(robot->model.joint_commands_topic);
      robot->model.ground_truth_topic   = topic_namespace + rooted(robot->model.ground_truth_topic);
      try
      {
        robot->joint_states_publisher =
            create_publisher<sensor_msgs::msg::JointState>(robot->model.joint_states_topic, 10);
        robot->ground_truth_publisher =
            create_publisher<geometry_msgs::msg::PoseStamped>(robot->model.ground_truth_topic, 10);
        // It is heard from here on; until the robot is in the model the commands find no one.
        robot->joint_command_subscription = create_subscription<sensor_msgs::msg::JointState>(
            robot->model.joint_commands_topic, 10,
            [this, name](const sensor_msgs::msg::JointState::SharedPtr msg) { onJointCommand(name, msg); });
      }
      catch (const std::exception &e)
      {
        // A name ROS does not take in a topic.
        response->result.result        = Response::NAME_INVALID;
        response->result.error_message = e.what();
        return spawned;
      }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    robots_[name] = robot;
    try
    {
      if (!mesh)
      {
        for (auto &extension : extensions_) { extension->robotAdded(robot->model, urdf); }
      }
      rebuild();
    }
    catch (const std::exception &e)
    {
      robots_.erase(name);
      forgetRobot(name);
      response->result.result        = Response::RESOURCE_PARSE_ERROR;
      response->result.error_message = e.what();
      RCLCPP_ERROR(get_logger(), "spawn '%s': %s", name.c_str(), e.what());
      return spawned;
    }
    response->result.result = Result::RESULT_OK;
    response->entity_name   = name;
    if (robot->model.fixed)
    {
      RCLCPP_INFO(get_logger(),
                  "spawned '%s' at (%.3f, %.3f, %.3f): a mesh, %zu convex pieces, %zu convex patches of %zu triangles, "
                  "%zu triangles one by one, %zu triangles as a height field",
                  name.c_str(), pose.xyz[0], pose.xyz[1], pose.xyz[2], robot->model.mesh_solids,
                  robot->model.mesh_patches, robot->model.mesh_patch_triangles, robot->model.mesh_shell_triangles,
                  robot->model.mesh_hfield_triangles);
      return spawned;
    }
    RCLCPP_INFO(get_logger(), "spawned '%s' at (%.3f, %.3f, %.3f): %zu joints, %zu driven%s%s", name.c_str(), pose.xyz[0],
                pose.xyz[1], pose.xyz[2], robot->model.joints.size(), robot->model.commanded.size(),
                topic_namespace.empty() ? "" : ", topics under ", topic_namespace.c_str());
    return spawned;
  }

  void onDelete(const std::shared_ptr<simulation_interfaces::srv::DeleteEntity::Request> request,
                std::shared_ptr<simulation_interfaces::srv::DeleteEntity::Response>      response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto                  it = robots_.find(request->entity);
    if (it == robots_.end())
    {
      response->result.result        = Result::RESULT_NOT_FOUND;
      response->result.error_message = "no entity '" + request->entity + "'";
      return;
    }
    const auto robot = it->second;
    robots_.erase(it);
    try
    {
      rebuild();
    }
    catch (const std::exception &e)
    {
      robots_[request->entity]       = robot;
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = e.what();
      return;
    }
    // What it touched, and what it was pushed with, goes with it.
    for (auto record = contact_records_.begin(); record != contact_records_.end();)
    {
      record = std::get<0>(record->first) == request->entity ? contact_records_.erase(record) : std::next(record);
    }
    forgetRobot(request->entity);
    const std::string own = scoped(request->entity, "");
    wrenches_.erase(std::remove_if(wrenches_.begin(), wrenches_.end(),
                                   [&own](const ActiveWrench &w) { return w.body.rfind(own, 0) == 0; }),
                    wrenches_.end());
    response->result.result = Result::RESULT_OK;
    RCLCPP_INFO(get_logger(), "deleted '%s'", request->entity.c_str());
  }

  // The free joint at the root of an entity that can move; -1 for one fixed in the world
  // (a mesh file, a URDF rooted at "world").
  int rootJoint(const Robot &robot) const
  {
    const int joint = mj_name2id(model_, mjOBJ_JOINT, scoped(robot.model.name, "root").c_str());
    return (joint >= 0 && model_->jnt_type[joint] == mjJNT_FREE) ? joint : -1;
  }

  // Pose, velocity and acceleration of the entity's root, in the world's frame.
  void onGetEntityState(const std::shared_ptr<simulation_interfaces::srv::GetEntityState::Request> request,
                        std::shared_ptr<simulation_interfaces::srv::GetEntityState::Response>      response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto                  it = robots_.find(request->entity);
    if (it == robots_.end())
    {
      response->result.result        = Result::RESULT_NOT_FOUND;
      response->result.error_message = "no entity '" + request->entity + "'";
      return;
    }
    mj_rnePostConstraint(model_, data_);
    response->state         = stateOf(*it->second);
    response->result.result = Result::RESULT_OK;
  }

  // After mj_rnePostConstraint (the accelerations are of it).
  simulation_interfaces::msg::EntityState stateOf(const Robot &robot) const
  {
    simulation_interfaces::msg::EntityState state;
    const int     body = robot.root_body;
    const mjtNum *p    = data_->xpos + 3 * body;
    const mjtNum *q    = data_->xquat + 4 * body;
    state.header.stamp    = stampOf(data_->time);
    state.header.frame_id = "world";
    state.pose.position.x = p[0];
    state.pose.position.y = p[1];
    state.pose.position.z = p[2];
    state.pose.orientation.w = q[0];
    state.pose.orientation.x = q[1];
    state.pose.orientation.y = q[2];
    state.pose.orientation.z = q[3];
    // MuJoCo gives rotation first, then translation; with the gravity it holds against in
    // the acceleration (a body at rest "accelerates" upwards), which is taken out here.
    mjtNum velocity[6], acceleration[6];
    mj_objectVelocity(model_, data_, mjOBJ_BODY, body, velocity, 0);
    mj_objectAcceleration(model_, data_, mjOBJ_BODY, body, acceleration, 0);
    state.twist.angular.x = velocity[0];
    state.twist.angular.y = velocity[1];
    state.twist.angular.z = velocity[2];
    state.twist.linear.x  = velocity[3];
    state.twist.linear.y  = velocity[4];
    state.twist.linear.z  = velocity[5];
    if (rootJoint(robot) >= 0)
    {
      state.acceleration.angular.x = acceleration[0];
      state.acceleration.angular.y = acceleration[1];
      state.acceleration.angular.z = acceleration[2];
      state.acceleration.linear.x  = acceleration[3] + model_->opt.gravity[0];
      state.acceleration.linear.y  = acceleration[4] + model_->opt.gravity[1];
      state.acceleration.linear.z  = acceleration[5] + model_->opt.gravity[2];
    }
    return state;
  }

  // Puts the entity's root at a pose and gives it a velocity, at once. The joints stay as
  // they are. An entity fixed in the world is moved as well (its place in the model is
  // changed); it cannot be given a velocity. An acceleration cannot be set and is ignored.
  void onSetEntityState(const std::shared_ptr<simulation_interfaces::srv::SetEntityState::Request> request,
                        std::shared_ptr<simulation_interfaces::srv::SetEntityState::Response>      response)
  {
    using Response = simulation_interfaces::srv::SetEntityState::Response;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto                  it = robots_.find(request->entity);
    if (it == robots_.end())
    {
      response->result.result        = Result::RESULT_NOT_FOUND;
      response->result.error_message = "no entity '" + request->entity + "'";
      return;
    }
    Robot     &robot = *it->second;
    const int  joint = rootJoint(robot);
    const auto &pose  = request->state.pose;
    const auto &twist = request->state.twist;
    const double norm = std::sqrt(pose.orientation.w * pose.orientation.w + pose.orientation.x * pose.orientation.x +
                                  pose.orientation.y * pose.orientation.y + pose.orientation.z * pose.orientation.z);
    if (request->set_pose &&
        !(std::isfinite(pose.position.x) && std::isfinite(pose.position.y) && std::isfinite(pose.position.z) &&
          std::isfinite(norm) && std::fabs(norm - 1.0) <= 1e-3))
    {
      response->result.result        = Response::INVALID_POSE;
      response->result.error_message = "pose is invalid (a value that is not finite, or a quaternion that is not of unit length)";
      return;
    }
    const bool moving = twist.linear.x != 0.0 || twist.linear.y != 0.0 || twist.linear.z != 0.0 ||
                        twist.angular.x != 0.0 || twist.angular.y != 0.0 || twist.angular.z != 0.0;
    if (request->set_twist && joint < 0 && moving)
    {
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = "'" + request->entity + "' is fixed in the world; it cannot be given a velocity";
      return;
    }
    if (request->set_pose)
    {
      Pose target;
      target.xyz  = {pose.position.x, pose.position.y, pose.position.z};
      target.quat = {pose.orientation.w / norm, pose.orientation.x / norm, pose.orientation.y / norm,
                     pose.orientation.z / norm};
      if (joint >= 0)
      {
        mjtNum *qpos = data_->qpos + model_->jnt_qposadr[joint];
        std::copy_n(target.xyz.begin(), 3, qpos);
        std::copy_n(target.quat.begin(), 4, qpos + 3);
      }
      else
      {
        // Its place is part of the model: changed in the compiled one, and in the text the
        // model is made from again at the next spawn or delete.
        try
        {
          setRootPose(robot.model, target);
        }
        catch (const std::exception &e)
        {
          response->result.result        = Result::RESULT_OPERATION_FAILED;
          response->result.error_message = e.what();
          return;
        }
        std::copy_n(target.xyz.begin(), 3, model_->body_pos + 3 * robot.root_body);
        std::copy_n(target.quat.begin(), 4, model_->body_quat + 4 * robot.root_body);
      }
    }
    if (request->set_twist && joint >= 0)
    {
      // A free joint's velocity: translation in the world's frame, rotation in the body's own.
      const mjtNum *q    = data_->qpos + model_->jnt_qposadr[joint] + 3;
      mjtNum       *qvel = data_->qvel + model_->jnt_dofadr[joint];
      const mjtNum  world[3] = {twist.angular.x, twist.angular.y, twist.angular.z};
      mjtNum        inverse[4], local[3];
      mju_negQuat(inverse, q);
      mju_rotVecQuat(local, world, inverse);
      qvel[0] = twist.linear.x;
      qvel[1] = twist.linear.y;
      qvel[2] = twist.linear.z;
      std::copy_n(local, 3, qvel + 3);
    }
    mj_forward(model_, data_);
    response->result.result = Result::RESULT_OK;
    if (request->set_acceleration)
    {
      response->result.error_message = "acceleration is ignored by this simulator; pose and twist were applied";
    }
  }

  // The box around all of the entity's shapes: along the axes of the world, or (frame >= 0)
  // in the frame of that body. False for an entity without shapes.
  bool boxAround(const Robot &robot, int frame, resources::Vec3 &low, resources::Vec3 &high) const
  {
    bool any = false;
    for (const int g : robot.geoms)
    {
      if (model_->geom_type[g] == mjGEOM_PLANE)
      {
        continue;  // without end
      }
      const mjtNum *box = model_->geom_aabb + 6 * g;  // centre and half sizes, in the shape's frame
      const mjtNum *at  = data_->geom_xpos + 3 * g;
      const mjtNum *mat = data_->geom_xmat + 9 * g;
      for (int corner = 0; corner < 8; ++corner)
      {
        mjtNum local[3], point[3];
        for (int k = 0; k < 3; ++k) { local[k] = box[k] + ((corner >> k) & 1 ? box[3 + k] : -box[3 + k]); }
        for (int i = 0; i < 3; ++i) { point[i] = at[i] + mat[3 * i] * local[0] + mat[3 * i + 1] * local[1] + mat[3 * i + 2] * local[2]; }
        if (frame >= 0)
        {
          const mjtNum *origin = data_->xpos + 3 * frame, *axes = data_->xmat + 9 * frame;
          const mjtNum  d[3]   = {point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]};
          for (int j = 0; j < 3; ++j) { point[j] = axes[j] * d[0] + axes[3 + j] * d[1] + axes[6 + j] * d[2]; }
        }
        for (size_t k = 0; k < 3; ++k)
        {
          low[k]  = any ? std::min(low[k], static_cast<double>(point[k])) : point[k];
          high[k] = any ? std::max(high[k], static_cast<double>(point[k])) : point[k];
        }
        any = true;
      }
    }
    return any;
  }

  // The entities the filters let through (/get_entities, /get_entities_states): a name that
  // the regular expression matches as a whole, one of the categories, the tags, and a box
  // around the entity that reaches into the bounds. What is left empty filters nothing.
  // False, with the result filled, for filters that cannot be applied.
  bool filtered(const simulation_interfaces::msg::EntityFilters &filters, std::vector<std::string> &names, Result &result)
  {
    using Bounds = simulation_interfaces::msg::Bounds;
    std::regex pattern;
    if (!filters.filter.empty())
    {
      try
      {
        pattern = std::regex(filters.filter);
      }
      catch (const std::regex_error &e)
      {
        result.result        = Result::RESULT_OPERATION_FAILED;
        result.error_message = "Invalid regular expression in filters.filter: " + std::string(e.what());
        return false;
      }
    }
    if (!resources::knownTagMode(filters.tags.tags, filters.tags.filter_mode))
    {
      result.result        = Result::RESULT_OPERATION_FAILED;
      result.error_message = "Unknown tags filter_mode " + std::to_string(filters.tags.filter_mode) +
                             "; expected FILTER_MODE_ANY(0) or FILTER_MODE_ALL(1)";
      return false;
    }
    resources::Bounds bounds;
    bounds.type = filters.bounds.type;
    if (bounds.type != Bounds::TYPE_EMPTY)
    {
      if (bounds.type != Bounds::TYPE_BOX && bounds.type != Bounds::TYPE_SPHERE && bounds.type != Bounds::TYPE_CONVEX_HULL)
      {
        result.result        = Result::RESULT_FEATURE_UNSUPPORTED;
        result.error_message = "Bounds filter of type " + std::to_string(bounds.type) + " is not supported";
        return false;
      }
      if (filters.bounds.points.size() < resources::pointsNeeded(bounds.type))
      {
        result.result        = Result::RESULT_OPERATION_FAILED;
        result.error_message = bounds.type == Bounds::TYPE_CONVEX_HULL ? "TYPE_CONVEX_HULL needs at least three points"
                                                                       : "Bounds filter needs two points";
        return false;
      }
      for (const auto &point : filters.bounds.points) { bounds.points.push_back({point.x, point.y, point.z}); }
    }
    for (const auto &entry : robots_)
    {
      const Robot &robot = *entry.second;
      if (!filters.filter.empty() && !std::regex_match(entry.first, pattern))
      {
        continue;
      }
      if (!filters.categories.empty() &&
          std::none_of(filters.categories.begin(), filters.categories.end(),
                       [&robot](const simulation_interfaces::msg::EntityCategory &c) { return c.category == robot.category; }))
      {
        continue;
      }
      if (!resources::matchesTags(robot.tags, filters.tags.tags, filters.tags.filter_mode))
      {
        continue;
      }
      if (bounds.type != Bounds::TYPE_EMPTY)
      {
        resources::Vec3 low, high;
        if (!boxAround(robot, -1, low, high))
        {
          // Without shapes: the point where it is.
          const mjtNum *at = data_->xpos + 3 * robot.root_body;
          low = high = {at[0], at[1], at[2]};
        }
        if (!resources::overlaps(bounds, low, high))
        {
          continue;
        }
      }
      names.push_back(entry.first);
    }
    result.result = Result::RESULT_OK;
    return true;
  }

  void onGetEntities(const std::shared_ptr<simulation_interfaces::srv::GetEntities::Request> request,
                     std::shared_ptr<simulation_interfaces::srv::GetEntities::Response>      response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    filtered(request->filters, response->entities, response->result);
  }

  void onGetEntitiesStates(const std::shared_ptr<simulation_interfaces::srv::GetEntitiesStates::Request> request,
                           std::shared_ptr<simulation_interfaces::srv::GetEntitiesStates::Response>      response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!filtered(request->filters, response->entities, response->result))
    {
      return;
    }
    mj_rnePostConstraint(model_, data_);
    for (const auto &name : response->entities) { response->states.push_back(stateOf(*robots_.at(name))); }
  }

  // What the entity is: a robot (from a URDF) or an object (from a mesh file) with where it
  // was spawned from, until /set_entity_info says otherwise.
  void onGetEntityInfo(const std::shared_ptr<simulation_interfaces::srv::GetEntityInfo::Request> request,
                       std::shared_ptr<simulation_interfaces::srv::GetEntityInfo::Response>      response)
  {
    const auto it = robots_.find(request->entity);
    if (it == robots_.end())
    {
      response->result.result        = Result::RESULT_NOT_FOUND;
      response->result.error_message = "No entity named '" + request->entity + "'";
      return;
    }
    response->info.category.category = it->second->category;
    response->info.description       = it->second->description;
    response->info.tags              = it->second->tags;
    response->result.result          = Result::RESULT_OK;
  }

  void onSetEntityInfo(const std::shared_ptr<simulation_interfaces::srv::SetEntityInfo::Request> request,
                       std::shared_ptr<simulation_interfaces::srv::SetEntityInfo::Response>      response)
  {
    using Category = simulation_interfaces::msg::EntityCategory;
    const auto it = robots_.find(request->entity);
    if (it == robots_.end())
    {
      response->result.result        = Result::RESULT_NOT_FOUND;
      response->result.error_message = "No entity named '" + request->entity + "'";
      return;
    }
    const uint8_t category = request->info.category.category;
    if (category != Category::CATEGORY_OBJECT && category != Category::CATEGORY_ROBOT && category != Category::CATEGORY_HUMAN &&
        category != Category::CATEGORY_DYNAMIC_OBJECT && category != Category::CATEGORY_STATIC_OBJECT)
    {
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = "Unknown entity category " + std::to_string(category);
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    it->second->category    = category;
    it->second->description = request->info.description;
    it->second->tags        = request->info.tags;
    response->result.result = Result::RESULT_OK;
  }

  // The box around the entity's shapes, in the frame of its root link: [max, min], as the
  // Unity simulator gives it.
  void onGetEntityBounds(const std::shared_ptr<simulation_interfaces::srv::GetEntityBounds::Request> request,
                         std::shared_ptr<simulation_interfaces::srv::GetEntityBounds::Response>      response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto                  it = robots_.find(request->entity);
    if (it == robots_.end())
    {
      response->result.result        = Result::RESULT_NOT_FOUND;
      response->result.error_message = "No entity named '" + request->entity + "'";
      return;
    }
    resources::Bounds bounds;
    resources::Vec3   low, high;
    response->result.result = Result::RESULT_OK;
    if (boxAround(*it->second, it->second->root_body, low, high))
    {
      bounds.type   = resources::Bounds::kBox;
      bounds.points = {high, low};
    }
    else
    {
      response->result.error_message = "Entity '" + request->entity + "' has no shapes; its bounds are empty";
    }
    response->bounds = boundsMessage(bounds);
  }

  // ---- what there is to spawn, and where (simulation_resources.json) ----------------------

  void onGetSpawnables(const std::shared_ptr<simulation_interfaces::srv::GetSpawnables::Request> request,
                       std::shared_ptr<simulation_interfaces::srv::GetSpawnables::Response>      response)
  {
    std::vector<std::string> problems;
    if (!resources_.error.empty()) { problems.push_back(resources_.error); }
    for (const auto &found : resources::findSpawnables(resources_.spawnable_paths, request->sources, problems))
    {
      simulation_interfaces::msg::Spawnable spawnable;
      spawnable.entity_resource.uri = resources::fileUri(found.path);
      spawnable.description         = found.description;
      response->spawnables.push_back(spawnable);
    }
    response->result.result        = Result::RESULT_OK;
    response->result.error_message = joined(problems);
  }

  void onGetNamedPoses(const std::shared_ptr<simulation_interfaces::srv::GetNamedPoses::Request> request,
                       std::shared_ptr<simulation_interfaces::srv::GetNamedPoses::Response>      response)
  {
    if (!resources::knownTagMode(request->tags.tags, request->tags.filter_mode))
    {
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = "Unknown tags filter_mode " + std::to_string(request->tags.filter_mode) +
                                       "; expected FILTER_MODE_ANY(0) or FILTER_MODE_ALL(1)";
      return;
    }
    for (const auto &pose : resources_.named_poses)
    {
      if (!resources::matchesTags(pose.tags, request->tags.tags, request->tags.filter_mode))
      {
        continue;
      }
      simulation_interfaces::msg::NamedPose message;
      message.name               = pose.name;
      message.description        = pose.description;
      message.tags               = pose.tags;
      message.pose.position.x    = pose.position[0];
      message.pose.position.y    = pose.position[1];
      message.pose.position.z    = pose.position[2];
      message.pose.orientation.x = pose.orientation[0];
      message.pose.orientation.y = pose.orientation[1];
      message.pose.orientation.z = pose.orientation[2];
      message.pose.orientation.w = pose.orientation[3];
      response->poses.push_back(message);
    }
    response->result.result        = Result::RESULT_OK;
    response->result.error_message = resources_.error;
  }

  void onGetNamedPoseBounds(const std::shared_ptr<simulation_interfaces::srv::GetNamedPoseBounds::Request> request,
                            std::shared_ptr<simulation_interfaces::srv::GetNamedPoseBounds::Response>      response)
  {
    for (const auto &pose : resources_.named_poses)
    {
      if (pose.name == request->name)
      {
        response->bounds        = boundsMessage(pose.bounds);
        response->result.result = Result::RESULT_OK;
        return;
      }
    }
    response->result.result        = Result::RESULT_NOT_FOUND;
    response->result.error_message = "No named pose called '" + request->name + "'";
  }

  // What this simulator does of simulation_interfaces: every service it has, and nothing it
  // has not.
  void onGetFeatures(const std::shared_ptr<simulation_interfaces::srv::GetSimulatorFeatures::Request>,
                     std::shared_ptr<simulation_interfaces::srv::GetSimulatorFeatures::Response> response)
  {
    using F = simulation_interfaces::msg::SimulatorFeatures;
    response->features.features = {
        F::SPAWNING, F::DELETING, F::NAMED_POSES, F::POSE_BOUNDS, F::ENTITY_TAGS, F::ENTITY_BOUNDS, F::ENTITY_BOUNDS_BOX,
        F::ENTITY_BOUNDS_CONVEX, F::ENTITY_CATEGORIES, F::SPAWNING_RESOURCE_STRING, F::ENTITY_STATE_GETTING,
        F::ENTITY_STATE_SETTING, F::ENTITY_INFO_GETTING, F::ENTITY_INFO_SETTING, F::SPAWNABLES, F::SIMULATION_RESET,
        F::SIMULATION_RESET_TIME, F::SIMULATION_RESET_STATE, F::SIMULATION_RESET_SPAWNED, F::SIMULATION_STATE_GETTING,
        F::SIMULATION_STATE_SETTING, F::SIMULATION_STATE_PAUSE, F::STEP_SIMULATION_SINGLE, F::STEP_SIMULATION_MULTIPLE,
        F::STEP_SIMULATION_ACTION, F::WORLD_LOADING, F::WORLD_RESOURCE_STRING, F::WORLD_TAGS, F::WORLD_UNLOADING,
        F::WORLD_INFO_GETTING, F::AVAILABLE_WORLDS, F::SPAWNING_ENTITIES};
    response->features.spawn_formats = {"urdf", "stl", "obj"};
    response->features.custom_info =
        "mujoco_sim (MuJoCo " + std::string(mj_versionString()) + "). Spawns URDF robots (uri or resource string) and "
        "STL/OBJ mesh files as fixed objects. Worlds are scene JSON or SDF files. Entity bounds are boxes in the root "
        "link's frame; a convex hull is taken as a bounds filter only. Besides simulation_interfaces: "
        "/apply_link_wrench and /get_contact_events (simulation_extra_interfaces).";
  }

  // The state as simulation_interfaces names it.
  uint8_t stateNow() const
  {
    return !world_loaded_ ? SimulationState::STATE_NO_WORLD
           : playing_     ? SimulationState::STATE_PLAYING
           : stopped_     ? SimulationState::STATE_STOPPED
                          : SimulationState::STATE_PAUSED;
  }

  // Every entity out of the model, with what was held of them (wrenches, contact records).
  // The time goes on from where it is. False, with why, when the model does not compile
  // without them (then nothing is changed).
  bool removeAllEntities(std::string &why)
  {
    if (!robots_.empty())
    {
      const auto gone = robots_;
      robots_.clear();
      try
      {
        rebuild();
      }
      catch (const std::exception &e)
      {
        robots_ = gone;
        rebuild();
        why = e.what();
        return false;
      }
      for (const auto &r : gone) { forgetRobot(r.first); }
    }
    const double now = data_->time;
    resetState();
    data_->time = now;
    mj_forward(model_, data_);
    return true;
  }

  // /set_simulation_state, as the Unity simulator takes it: playing and paused; stopped is
  // paused with every entity removed (SimulationState.msg: "equivalent to pausing and
  // resetting with ALL"; the time is not put back, as there); quitting ends the node.
  void onSetState(const std::shared_ptr<simulation_interfaces::srv::SetSimulationState::Request> request,
                  std::shared_ptr<simulation_interfaces::srv::SetSimulationState::Response>      response)
  {
    using Response = simulation_interfaces::srv::SetSimulationState::Response;
    std::lock_guard<std::mutex> lock(mutex_);
    const uint8_t               target = request->state.state;
    response->result.result = Result::RESULT_OK;
    if (target == stateNow())
    {
      response->result.result        = Response::ALREADY_IN_TARGET_STATE;
      response->result.error_message = "Already in requested state";
    }
    else if (!world_loaded_ && target != SimulationState::STATE_QUITTING)
    {
      response->result.result        = Response::INCORRECT_TRANSITION;
      response->result.error_message = "No world is loaded; call load_world first";
    }
    else if (target == SimulationState::STATE_PLAYING || target == SimulationState::STATE_PAUSED)
    {
      playing_ = target == SimulationState::STATE_PLAYING;
      stopped_ = false;
    }
    else if (target == SimulationState::STATE_STOPPED)
    {
      std::string why;
      if (!removeAllEntities(why))
      {
        response->result.result        = Response::STATE_TRANSITION_ERROR;
        response->result.error_message = "Failed to enter state " + std::to_string(target) + ": " + why;
        return;
      }
      playing_              = false;
      stopped_              = true;
      stepping_interrupted_ = stepping_;
    }
    else if (target == SimulationState::STATE_QUITTING)
    {
      // After the answer is out.
      playing_    = false;
      quit_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
        RCLCPP_INFO(get_logger(), "quitting (set_simulation_state)");
        rclcpp::shutdown();
      });
    }
    else
    {
      response->result.result        = Response::INCORRECT_TRANSITION;
      response->result.error_message = target == SimulationState::STATE_NO_WORLD || target == SimulationState::STATE_LOADING_WORLD
                                           ? "STATE_NO_WORLD / STATE_LOADING_WORLD are set by the world interfaces, not by this service"
                                           : "Invalid simulation state requested";
    }
  }

  void onGetState(const std::shared_ptr<simulation_interfaces::srv::GetSimulationState::Request>,
                  std::shared_ptr<simulation_interfaces::srv::GetSimulationState::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    response->state.state   = stateNow();
    response->result.result = Result::RESULT_OK;
  }

  // /step_simulation: paused, so many steps at once, as fast as they compute. One step of
  // the request is step_simulation_dt of simulated time (0.02 s, the Unity simulator's
  // physics frame, by default), which is a whole number of MuJoCo's steps.
  void onStep(const std::shared_ptr<simulation_interfaces::srv::StepSimulation::Request> request,
              std::shared_ptr<simulation_interfaces::srv::StepSimulation::Response>      response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!world_loaded_)
    {
      response->result.result        = Result::RESULT_INCORRECT_STATE;
      response->result.error_message = "No world is loaded";
      return;
    }
    if (playing_)
    {
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = "Simulation must be paused to step; it is playing";
      return;
    }
    if (stepping_)
    {
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = "A simulate_steps goal is stepping the simulation";
      return;
    }
    if (request->steps > kMaxStepsPerCall)
    {
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = "steps=" + std::to_string(request->steps) + " exceeds the per-call limit of " +
                                       std::to_string(kMaxStepsPerCall);
      return;
    }
    for (uint64_t i = 0; i < request->steps * static_cast<uint64_t>(stepsPerRequestStep()); ++i)
    {
      stepOnce();
    }
    response->result.result = Result::RESULT_OK;
  }

  // One step of a request is step_simulation_dt: so many of MuJoCo's.
  int stepsPerRequestStep() const
  {
    return std::max(1, static_cast<int>(std::lround(step_request_dt_ / model_->opt.timestep)));
  }

  // /simulate_steps: as /step_simulation, with word after each step of how many are done and
  // left, and it can be cancelled. The services are served between the steps.
  void onStepsGoal(const std::shared_ptr<SimulateStepsHandle> handle)
  {
    auto           result = std::make_shared<SimulateSteps::Result>();
    const uint64_t steps  = handle->get_goal()->steps;
    bool           start  = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      result->result.result = Result::RESULT_OPERATION_FAILED;
      if (!world_loaded_)
      {
        result->result.result        = Result::RESULT_INCORRECT_STATE;
        result->result.error_message = "No world is loaded";
      }
      else if (playing_)
      {
        result->result.error_message = "Simulation must be paused to step; it is playing";
      }
      else if (stepping_)
      {
        result->result.error_message = "Another simulate_steps goal is stepping the simulation";
      }
      else if (steps > kMaxStepsPerCall)
      {
        result->result.error_message = "steps=" + std::to_string(steps) + " exceeds the per-call limit of " +
                                       std::to_string(kMaxStepsPerCall);
      }
      else
      {
        result->result.result = Result::RESULT_OK;
        start                 = steps > 0;
        stepping_             = start;
        stepping_interrupted_ = false;
      }
    }
    if (!start)
    {
      if (result->result.result == Result::RESULT_OK) { handle->succeed(result); }
      else { handle->abort(result); }
      return;
    }
    if (stepping_thread_.joinable())
    {
      stepping_thread_.join();  // of a goal that is over
    }
    stepping_thread_ = std::thread(&MujocoSimNode::simulateSteps, this, handle);
  }

  void simulateSteps(const std::shared_ptr<SimulateStepsHandle> handle)
  {
    auto           result   = std::make_shared<SimulateSteps::Result>();
    auto           feedback = std::make_shared<SimulateSteps::Feedback>();
    const uint64_t steps    = handle->get_goal()->steps;
    bool           canceled = false;
    result->result.result   = Result::RESULT_OK;
    for (uint64_t done = 0; done < steps && result->result.result == Result::RESULT_OK && !canceled;)
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!running_ || !rclcpp::ok())
        {
          result->result.result        = Result::RESULT_OPERATION_FAILED;
          result->result.error_message = "The simulator is shutting down";
        }
        else if (handle->is_canceling())
        {
          canceled = true;
        }
        else if (stepping_interrupted_ || !world_loaded_)
        {
          result->result.result        = Result::RESULT_OPERATION_FAILED;
          result->result.error_message = "Stepping was interrupted by a reset or a change of world after " +
                                         std::to_string(done) + " of " + std::to_string(steps) + " steps";
        }
        else if (playing_)
        {
          result->result.result        = Result::RESULT_OPERATION_FAILED;
          result->result.error_message = "The simulation was set playing after " + std::to_string(done) + " of " +
                                         std::to_string(steps) + " steps";
        }
        else
        {
          for (int i = 0; i < stepsPerRequestStep(); ++i) { stepOnce(); }
          ++done;
        }
      }
      if (result->result.result == Result::RESULT_OK && !canceled)
      {
        feedback->completed_steps = done;
        feedback->remaining_steps = steps - done;
        handle->publish_feedback(feedback);
      }
      std::this_thread::yield();  // the services wait for the simulation between the steps
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stepping_ = false;
    }
    try
    {
      if (canceled) { handle->canceled(result); }
      else if (result->result.result == Result::RESULT_OK) { handle->succeed(result); }
      else { handle->abort(result); }
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN(get_logger(), "simulate_steps: %s", e.what());
    }
  }

  // /load_world: the scenery of a scene JSON or an SDF world in the place of what was
  // loaded before, on the floor of the node's own world file. As in the Unity simulator
  // every entity is removed, the time starts again and the simulation is left stopped.
  void onLoadWorld(const std::shared_ptr<simulation_interfaces::srv::LoadWorld::Request> request,
                   std::shared_ptr<simulation_interfaces::srv::LoadWorld::Response>      response)
  {
    using Response = simulation_interfaces::srv::LoadWorld::Response;
    const std::string &uri = request->world_resource.uri;
    std::string        text, world_name = "inline", resolved_uri, base_dir;
    bool               sdf = false;
    if (!uri.empty())
    {
      if (uri.rfind("file:///", 0) != 0)
      {
        response->result.result        = Response::UNSUPPORTED_FORMAT;
        response->result.error_message = "Only local file URIs are supported, got '" + uri + "'";
        return;
      }
      const std::string path  = uri.substr(7);
      const size_t      dot   = path.rfind('.'), slash = path.rfind('/');
      std::string       ext   = dot == std::string::npos || dot < slash ? "" : path.substr(dot);
      std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      sdf = ext == ".sdf" || ext == ".world";
      if (!sdf && ext != ".json")
      {
        response->result.result        = Response::UNSUPPORTED_FORMAT;
        response->result.error_message = "Expected a .json (scene JSON) or .sdf/.world (SDF) path";
        return;
      }
      try
      {
        text = readFile(path);
      }
      catch (const std::exception &)
      {
        response->result.result        = Response::MISSING_ASSETS;
        response->result.error_message = "World file not found: " + path;
        return;
      }
      world_name   = path.substr(slash + 1, dot - slash - 1);
      resolved_uri = uri;
      base_dir     = path.substr(0, slash);
    }
    else if (!request->world_resource.resource_string.empty())
    {
      text               = request->world_resource.resource_string;
      const size_t first = text.find_first_not_of(" \t\r\n");
      sdf                = first != std::string::npos && text[first] == '<';
    }
    else
    {
      response->result.result        = Response::NO_RESOURCE;
      response->result.error_message = "Both uri and resource_string are empty";
      return;
    }
    scene::Scene parsed;
    std::string  error;
    if (!(sdf ? scene::parseSdfWorld(text, base_dir, scene::modelSearchRoots(base_dir), parsed, error)
              : scene::parseSceneJson(text, parsed, error)))
    {
      response->result.result        = Response::RESOURCE_PARSE_ERROR;
      response->result.error_message = error;
      return;
    }
    scene::SceneModel next = scene::sceneToMjcf(parsed, mesh_options_);

    std::lock_guard<std::mutex> lock(mutex_);
    const auto                  robots_before = robots_;
    const scene::SceneModel     scene_before  = scene_model_;
    robots_.clear();
    scene_model_ = next;
    try
    {
      rebuild();
    }
    catch (const std::exception &e)
    {
      robots_      = robots_before;
      scene_model_ = scene_before;
      rebuild();
      response->result.result        = Response::RESOURCE_PARSE_ERROR;
      response->result.error_message = e.what();
      RCLCPP_ERROR(get_logger(), "load_world: %s", e.what());
      return;
    }
    for (const auto &r : robots_before) { forgetRobot(r.first); }
    resetState();
    data_->time           = 0.0;
    scenery_time_offset_  = 0.0;
    stepping_interrupted_ = stepping_;
    playing_      = false;
    stopped_      = true;
    world_loaded_ = true;
    const resources::World told = resources::describeWorld(parsed, world_name);
    current_world_.name         = told.name;
    current_world_.description  = told.description;
    current_world_.tags         = told.tags;
    current_world_.world_resource.uri             = resolved_uri;
    current_world_.world_resource.resource_string = resolved_uri.empty() ? text : "";
    response->world = current_world_;

    std::vector<std::string> messages = parsed.messages;
    messages.insert(messages.end(), next.messages.begin(), next.messages.end());
    for (size_t i = 0; i < messages.size(); ++i)
    {
      response->result.error_message += (i ? "; " : "") + messages[i];
    }
    const bool missing = parsed.missing_assets || next.missing_assets;
    response->result.result = (missing && !request->ignore_missing_or_unsupported_assets) ? Response::MISSING_ASSETS
                              : (parsed.unsupported_elements && request->fail_on_unsupported_element)
                                    ? Response::UNSUPPORTED_ELEMENTS
                                    : Result::RESULT_OK;
    RCLCPP_INFO(get_logger(), "loaded world '%s': %zu objects, %zu of them moving%s%s", current_world_.name.c_str(),
                parsed.objects.size(), next.movers.size(), messages.empty() ? "" : "; ",
                response->result.error_message.substr(0, 600).c_str());
  }

  // /unload_world: the scenery and every entity removed. The node's own floor stays, and
  // nothing runs until a world is loaded again.
  void onUnloadWorld(const std::shared_ptr<simulation_interfaces::srv::UnloadWorld::Request>,
                     std::shared_ptr<simulation_interfaces::srv::UnloadWorld::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!world_loaded_)
    {
      response->result.result        = simulation_interfaces::srv::UnloadWorld::Response::NO_WORLD_LOADED;
      response->result.error_message = "No world is loaded";
      return;
    }
    const auto gone = robots_;
    robots_.clear();
    scene_model_ = scene::SceneModel();
    rebuild();
    for (const auto &r : gone) { forgetRobot(r.first); }
    resetState();
    data_->time           = 0.0;
    scenery_time_offset_  = 0.0;
    stepping_interrupted_ = stepping_;
    playing_      = false;
    stopped_      = true;
    world_loaded_ = false;
    response->result.result = Result::RESULT_OK;
    RCLCPP_INFO(get_logger(), "unloaded the world");
  }

  // /get_current_world: the world /load_world put there; before any, the node's own.
  void onGetCurrentWorld(const std::shared_ptr<simulation_interfaces::srv::GetCurrentWorld::Request>,
                         std::shared_ptr<simulation_interfaces::srv::GetCurrentWorld::Response> response)
  {
    if (!world_loaded_)
    {
      response->result.result        = simulation_interfaces::srv::GetCurrentWorld::Response::NO_WORLD_LOADED;
      response->result.error_message = "No world is loaded";
      return;
    }
    response->world         = current_world_;
    response->result.result = Result::RESULT_OK;
  }

  // /get_available_worlds: the scene JSON and SDF files under world_paths of the simulation
  // resources and under the request's additional_sources. All of them are local files, so
  // that offline_only changes nothing.
  void onGetAvailableWorlds(const std::shared_ptr<simulation_interfaces::srv::GetAvailableWorlds::Request> request,
                            std::shared_ptr<simulation_interfaces::srv::GetAvailableWorlds::Response>      response)
  {
    if (!resources::knownTagMode(request->filter.tags, request->filter.filter_mode))
    {
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = "Unknown tags filter_mode " + std::to_string(request->filter.filter_mode) +
                                       "; expected FILTER_MODE_ANY(0) or FILTER_MODE_ALL(1)";
      return;
    }
    std::vector<std::string> problems;
    if (!resources_.error.empty()) { problems.push_back(resources_.error); }
    for (const auto &found : resources::findWorlds(resources_.world_paths, request->additional_sources, problems))
    {
      if (!resources::matchesTags(found.tags, request->filter.tags, request->filter.filter_mode))
      {
        continue;
      }
      simulation_interfaces::msg::WorldResource world;
      world.name               = found.name;
      world.description        = found.description;
      world.tags               = found.tags;
      world.world_resource.uri = resources::fileUri(found.path);
      response->worlds.push_back(world);
    }
    response->result.error_message = joined(problems);
    response->result.result        = (!problems.empty() && !request->continue_on_error)
                                         ? simulation_interfaces::srv::GetAvailableWorlds::Response::DEFAULT_SOURCES_FAILED
                                         : Result::RESULT_OK;
  }

  // /reset_simulation, by its scope: the time to zero (TIME), every entity where it was
  // spawned and at rest, and the moving scenery where it starts (STATE), every entity removed
  // (SPAWNED); with no scope, all of it. As in the Unity simulator a reset neither starts nor
  // stops the simulation, and ends a /simulate_steps that is running.
  void onReset(const std::shared_ptr<simulation_interfaces::srv::ResetSimulation::Request> request,
               std::shared_ptr<simulation_interfaces::srv::ResetSimulation::Response>      response)
  {
    using Request = simulation_interfaces::srv::ResetSimulation::Request;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!world_loaded_)
    {
      response->result.result        = Result::RESULT_INCORRECT_STATE;
      response->result.error_message = "No world is loaded; call load_world first";
      return;
    }
    const uint8_t scope   = request->scope == Request::SCOPE_DEFAULT ? Request::SCOPE_ALL : request->scope;
    const bool    time    = scope & Request::SCOPE_TIME;
    const bool    state   = scope & Request::SCOPE_STATE;
    const bool    spawned = scope & Request::SCOPE_SPAWNED;
    if (!time && !state && !spawned)
    {
      response->result.result        = Result::RESULT_FEATURE_UNSUPPORTED;
      response->result.error_message = "scope " + std::to_string(request->scope) + " has none of TIME(1), STATE(2), SPAWNED(4)";
      return;
    }
    std::string why;
    if (spawned && !removeAllEntities(why))
    {
      response->result.result        = Result::RESULT_OPERATION_FAILED;
      response->result.error_message = why;
      return;
    }
    stepping_interrupted_ = stepping_;
    const double now      = data_->time;
    const double scenery  = state ? 0.0 : now + scenery_time_offset_;  // where the moving scenery is on its way
    if (state || spawned)
    {
      resetState();  // the time as well, which is put back below
    }
    else
    {
      // The time alone: what was counted from it starts again as well.
      for (auto &extension : extensions_) { extension->stateReset(simulation()); }
    }
    data_->time          = time ? 0.0 : now;
    scenery_time_offset_ = scenery - data_->time;
    mj_forward(model_, data_);
    response->result.result = Result::RESULT_OK;
    RCLCPP_INFO(get_logger(), "reset:%s%s%s", time ? " time" : "", state ? " state" : "", spawned ? " spawned" : "");
  }

  void resetState()
  {
    mj_resetData(model_, data_);
    mj_forward(model_, data_);
    // The servos' rotors where their joints are again, at rest and commanded to stay: a
    // transmission left wound up would kick the joint at the first step.
    for (auto &r : robots_)
    {
      for (auto &entry : r.second->servos) { servo::reset(entry.second.state, data_->qpos[entry.second.qpos_adr]); }
    }
    // The commands are gone with the state (mj_resetData): the watch waits for the next one.
    for (auto &r : robots_)
    {
      r.second->command_seen = r.second->command_timed_out = false;
      r.second->steps_since_command                        = 0;
      r.second->position_goal.clear();
    }
    steps_ = 0;
    wrenches_.clear();
    contact_records_.clear();
    touching_.clear();
    for (auto &extension : extensions_) { extension->stateReset(simulation()); }
  }

  // ---- wrenches and contact records -------------------------------------------------------

  // One step of the physics, with what goes before and after it.
  void stepOnce()
  {
    applyWrenches();
    moveScenery();
    watchCommands();
    slewPositions();
    driveServos();
    mj_step(model_, data_);
    readDriveEfforts();
    ++steps_;
    recordContacts();
    publish();
  }

  // A robot whose commands have stopped coming for its command_timeout: its velocity and
  // effort commands to zero, once, as a motor driver stops when its bus falls silent. The
  // position commands are held, a servo model's too (its velocity command to zero). The next
  // command puts it back to work.
  void watchCommands()
  {
    for (auto &r : robots_)
    {
      Robot &robot = *r.second;
      if (robot.model.command_timeout <= 0.0 || !robot.command_seen || robot.command_timed_out)
      {
        continue;
      }
      if (static_cast<double>(robot.steps_since_command++) * model_->opt.timestep <= robot.model.command_timeout)
      {
        continue;
      }
      for (const auto &entry : robot.actuator)
      {
        const auto servo_at = robot.servos.find(entry.first);
        if (servo_at != robot.servos.end())
        {
          servo::command(servo_at->second.state, std::numeric_limits<double>::quiet_NaN(), 0.0);
        }
        else if (robot.interface[entry.first] != "position")
        {
          data_->ctrl[entry.second] = 0.0;
        }
      }
      robot.command_seen      = false;
      robot.command_timed_out = true;
      RCLCPP_WARN(get_logger(), "'%s': no command for %.2f s, drives stopped (command_timeout)", r.first.c_str(),
                  robot.model.command_timeout);
    }
  }

  // The velocity drives of the model about to be compiled, each turned from the actuator that
  // the model text gives into the constraint described at VelocityDrive: every actuator on a
  // hinge or slide joint that is a plain velocity drive, force = kv (command - speed). (The
  // joints with a servo model have an actuator of another make, and their own drive.)
  std::vector<VelocityDrive> makeVelocityDrives(mjSpec *spec) const
  {
    std::vector<VelocityDrive> drives;
    for (mjsElement *e = mjs_firstElement(spec, mjOBJ_ACTUATOR); e; e = mjs_nextElement(spec, e))
    {
      mjsActuator *actuator = mjs_asActuator(e);
      const double kv       = actuator->gainprm[0];
      if (actuator->trntype != mjTRN_JOINT || actuator->gaintype != mjGAIN_FIXED || actuator->biastype != mjBIAS_AFFINE ||
          !(kv > 0.0) || actuator->biasprm[0] != 0.0 || actuator->biasprm[1] != 0.0 || actuator->biasprm[2] != -kv)
      {
        continue;
      }
      const std::string joint_name = mjs_getString(actuator->target);
      mjsElement       *joint_at   = mjs_findElement(spec, mjOBJ_JOINT, joint_name.c_str());
      const mjsJoint   *joint      = joint_at ? mjs_asJoint(joint_at) : nullptr;
      if (!joint || (joint->type != mjJNT_HINGE && joint->type != mjJNT_SLIDE)) { continue; }
      const bool limited = actuator->forcelimited == mjLIMITED_TRUE ||
                           (actuator->forcelimited == mjLIMITED_AUTO && actuator->forcerange[0] < actuator->forcerange[1]);
      const double limit = limited ? std::min(-actuator->forcerange[0], actuator->forcerange[1]) : kNoForceLimit;
      if (!(limit > 0.0)) { continue; }

      VelocityDrive drive;
      drive.actuator_name = mjs_getString(mjs_getName(e));
      drive.tendon_name   = drive.actuator_name + "/velocity_drive";
      mjsTendon *tendon   = mjs_addTendon(spec, nullptr);
      mjs_setName(tendon->element, drive.tendon_name.c_str());
      mjs_wrapJoint(tendon, joint_name.c_str(), 1.0);
      tendon->frictionloss = limit;
      // The softness that gives the gain is set once the model is there (resolveVelocityDrives);
      // the actuator's own force goes.
      drive.kv               = kv;
      actuator->gainprm[0]   = 0.0;
      actuator->biasprm[2]   = 0.0;
      actuator->forcelimited = mjLIMITED_FALSE;
      drives.push_back(drive);
    }
    return drives;
  }

  // The drives' places in the compiled model, and the softness of their rows. A row gives
  //   force = (reference acceleration - acceleration) / R,   reference = (command - speed) B,
  // so R = 1 / (kv dt) and B = 1 / dt make it kv (command - speed after the step). MuJoCo
  // takes R as (1 - d) / d times the tendon's inverse inertia and B as 2 / (d timeconst),
  // d being the impedance (kept by MuJoCo within 0.0001 and 0.9999, which is where a drive
  // comes out softer or stiffer than its kv: a joint lighter than kv dt / 10000, or heavier
  // than kv dt * 10000).
  void resolveVelocityDrives(std::vector<VelocityDrive> drives)
  {
    const double dt = model_->opt.timestep;
    drive_actuator_of_tendon.assign(static_cast<size_t>(model_->ntendon), -1);
    drive_effort_.assign(static_cast<size_t>(model_->nv), 0.0);
    for (VelocityDrive &drive : drives)
    {
      drive.actuator = mj_name2id(model_, mjOBJ_ACTUATOR, drive.actuator_name.c_str());
      drive.tendon   = mj_name2id(model_, mjOBJ_TENDON, drive.tendon_name.c_str());
      drive.dof      = model_->jnt_dofadr[model_->actuator_trnid[2 * drive.actuator]];
      const int    t         = drive.tendon;
      const double softness  = 1.0 / (drive.kv * dt);
      const double impedance = std::clamp(1.0 / (1.0 + softness / model_->tendon_invweight0[t]), mjMINIMP, mjMAXIMP);
      model_->tendon_solimp_fri[mjNIMP * t]     = impedance;
      model_->tendon_solimp_fri[mjNIMP * t + 1] = impedance;
      model_->tendon_solref_fri[mjNREF * t]     = 2.0 * dt / impedance;
      model_->tendon_solref_fri[mjNREF * t + 1] = 1.0;
      drive_actuator_of_tendon[static_cast<size_t>(t)] = drive.actuator;
    }
    velocity_drives_ = std::move(drives);
    drive_model      = model_;
    mjcb_control     = moveDriveReferences;
  }

  // What the drives pushed with in the step just made, for the joint states' effort.
  void readDriveEfforts()
  {
    for (const VelocityDrive &drive : velocity_drives_) { drive_effort_[static_cast<size_t>(drive.dof)] = 0.0; }
    for (int i = data_->ne; i < data_->ne + data_->nf; ++i)
    {
      if (data_->efc_type[i] != mjCNSTR_FRICTION_TENDON) { continue; }
      const int a = drive_actuator_of_tendon[static_cast<size_t>(data_->efc_id[i])];
      if (a >= 0) { drive_effort_[static_cast<size_t>(model_->jnt_dofadr[model_->actuator_trnid[2 * a]])] = data_->efc_force[i]; }
    }
  }

  // The goals of the position-commanded joints that have a <limit velocity>, a step nearer to
  // where the last command wants them.
  void slewPositions()
  {
    for (auto &r : robots_)
    {
      Robot &robot = *r.second;
      for (const auto &entry : robot.position_goal)
      {
        const auto actuator = robot.actuator.find(entry.first);
        if (actuator == robot.actuator.end()) { continue; }
        const double most = robot.velocity_limit[entry.first] * model_->opt.timestep;
        double      &ctrl = data_->ctrl[actuator->second];
        ctrl += std::clamp(entry.second - ctrl, -most, most);
      }
    }
  }

  // The servo models' rotors over the step to come, and what their transmissions give the
  // joints (servo.hpp). The damper's strength changes with how far the gears are engaged.
  void driveServos()
  {
    for (auto &r : robots_)
    {
      for (auto &entry : r.second->servos)
      {
        Robot::Servo       &servo = entry.second;
        const servo::Output out   = servo::advance(servo.spec, servo.state, data_->qpos[servo.qpos_adr],
                                                   data_->qvel[servo.dof_adr], model_->opt.timestep);
        data_->ctrl[servo.actuator]                              = out.drive;
        model_->actuator_biasprm[mjNBIAS * servo.actuator + 2] = -out.damping_now;
      }
    }
  }

  // The scenery on waypoints, put where it is at the end of the step to come. It pushes what
  // is in its way and is not pushed back.
  void moveScenery()
  {
    for (size_t i = 0; i < scene_model_.movers.size() && i < mover_mocap_.size(); ++i)
    {
      const int mocap = mover_mocap_[i];
      if (mocap < 0)
      {
        continue;
      }
      const Pose pose = scene_model_.movers[i].motion.at(data_->time + scenery_time_offset_ + model_->opt.timestep);
      std::copy_n(pose.xyz.begin(), 3, data_->mocap_pos + 3 * mocap);
      std::copy_n(pose.quat.begin(), 4, data_->mocap_quat + 4 * mocap);
    }
  }

  // The active wrenches put on their links for the step to come: at the link's centre of
  // mass, in the world's frame.
  void applyWrenches()
  {
    const bool drives = !extensions_.empty();
    if (wrenches_.empty() && !wrenches_applied_ && !drives)
    {
      return;
    }
    mju_zero(data_->xfrc_applied, 6 * model_->nbody);
    wrenches_applied_ = !wrenches_.empty() || drives;
    for (auto &extension : extensions_) { extension->beforeStep(simulation()); }
    for (auto it = wrenches_.begin(); it != wrenches_.end();)
    {
      const int body = mj_name2id(model_, mjOBJ_BODY, it->body.c_str());
      if (body < 0 || it->remaining_steps <= 0)
      {
        it = wrenches_.erase(it);  // done, or its entity is gone
        continue;
      }
      mjtNum *applied = data_->xfrc_applied + 6 * body;
      for (int k = 0; k < 3; ++k)
      {
        applied[k] += it->force[k];
        applied[3 + k] += it->torque[k];
      }
      --it->remaining_steps;
      ++it;
    }
  }

  // The name a contact's other side goes by: the entity, or for the world's own shapes
  // "Plane" for a plane (the floor's name in the Unity simulator, which the callers filter
  // by) and the shape's name otherwise.
  std::string contactName(int geom) const
  {
    const BodyOwner &owner = body_owner_[static_cast<size_t>(model_->geom_bodyid[geom])];
    if (!owner.entity.empty())
    {
      return owner.entity;
    }
    // A piece of the loaded world's scenery: "@scene/Cube_0" is "Cube_0".
    const char       *body_name = mj_id2name(model_, mjOBJ_BODY, model_->geom_bodyid[geom]);
    const std::string body      = body_name ? body_name : "";
    const std::string prefix    = std::string(scene::kScenePrefix) + "/";
    if (body.rfind(prefix, 0) == 0)
    {
      return body.substr(prefix.size(), body.find('/', prefix.size()) - prefix.size());
    }
    if (model_->geom_type[geom] == mjGEOM_PLANE)
    {
      return "Plane";
    }
    const char *name = mj_id2name(model_, mjOBJ_GEOM, geom);
    return name ? name : "world";
  }

  // After a step: what each link of each entity touches, added to the records. A contact
  // begins when a link touches something it did not touch in the step before.
  void recordContacts()
  {
    using Key = std::tuple<std::string, std::string, std::string>;
    std::map<Key, std::array<double, 3>> forces;  // of this step, added up for each record
    for (int i = 0; i < data_->ncon; ++i)
    {
      const mjContact &contact = data_->contact[i];
      if (contact.efc_address < 0)
      {
        continue;  // not in the solver: no force
      }
      const BodyOwner &first  = body_owner_[static_cast<size_t>(model_->geom_bodyid[contact.geom[0]])];
      const BodyOwner &second = body_owner_[static_cast<size_t>(model_->geom_bodyid[contact.geom[1]])];
      if (first.entity.empty() && second.entity.empty())
      {
        continue;
      }
      if (first.entity == second.entity)
      {
        continue;  // an entity's own links against each other
      }
      mjtNum wrench[6], world[3];
      mj_contactForce(model_, data_, i, wrench);
      mju_mulMatTVec(world, contact.frame, wrench, 3, 3);  // from the contact's frame
      for (int side = 0; side < 2; ++side)
      {
        const BodyOwner &owner = side == 0 ? first : second;
        if (owner.entity.empty())
        {
          continue;
        }
        auto &sum = forces[Key(owner.entity, owner.link, contactName(contact.geom[1 - side]))];
        for (size_t k = 0; k < 3; ++k)
        {
          sum[k] += world[k];
        }
      }
    }
    std::set<Key> now;
    for (const auto &entry : forces)
    {
      now.insert(entry.first);
      const bool        known  = contact_records_.count(entry.first) > 0;
      ContactAggregate &record = contact_records_[entry.first];
      if (!known)
      {
        record.first_time = data_->time;
      }
      if (!touching_.count(entry.first))
      {
        ++record.count;
      }
      record.last_time   = data_->time;
      const auto &f      = entry.second;
      record.max_impulse = std::max(record.max_impulse,
                                    std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) * model_->opt.timestep);
    }
    touching_.swap(now);
  }

  void onApplyWrench(const std::shared_ptr<simulation_extra_interfaces::srv::ApplyLinkWrench::Request> request,
                     std::shared_ptr<simulation_extra_interfaces::srv::ApplyLinkWrench::Response>      response)
  {
    using Response = simulation_extra_interfaces::srv::ApplyLinkWrench::Response;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto                  it = robots_.find(request->entity);
    if (it == robots_.end())
    {
      response->result        = Response::RESULT_NOT_FOUND;
      response->error_message = "Entity '" + request->entity + "' not found";
      return;
    }
    const std::string link = request->link.empty() ? it->second->model.root_link : request->link;
    const std::string name = scoped(request->entity, link);
    const int         body = mj_name2id(model_, mjOBJ_BODY, name.c_str());
    // A link welded to the world (of a mesh file, of a URDF rooted at "world") cannot be pushed.
    if (body < 0 || model_->body_weldid[body] == 0)
    {
      response->result        = Response::RESULT_NOT_FOUND;
      response->error_message = "Link '" + request->link + "' that can move not found on '" + request->entity + "'";
      return;
    }
    const auto &force = request->wrench.force, &torque = request->wrench.torque;
    if (!(std::isfinite(force.x) && std::isfinite(force.y) && std::isfinite(force.z) && std::isfinite(torque.x) &&
          std::isfinite(torque.y) && std::isfinite(torque.z) && std::isfinite(request->duration)))
    {
      response->result        = Response::RESULT_OPERATION_FAILED;
      response->error_message = "wrench contains non-finite values";
      return;
    }
    // The duration in simulated seconds as steps; 0 is exactly one step.
    ActiveWrench wrench;
    wrench.body            = name;
    wrench.force[0]        = force.x;
    wrench.force[1]        = force.y;
    wrench.force[2]        = force.z;
    wrench.torque[0]       = torque.x;
    wrench.torque[1]       = torque.y;
    wrench.torque[2]       = torque.z;
    wrench.remaining_steps = request->duration <= 0.0
                                 ? 1
                                 : std::max(1LL, static_cast<long long>(std::ceil(request->duration / model_->opt.timestep - 1e-9)));
    wrenches_.push_back(wrench);
    response->result = Response::RESULT_OK;
  }

  void onGetContactEvents(const std::shared_ptr<simulation_extra_interfaces::srv::GetContactEvents::Request> request,
                          std::shared_ptr<simulation_extra_interfaces::srv::GetContactEvents::Response>      response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = contact_records_.begin(); it != contact_records_.end();)
    {
      if (!request->entity.empty() && std::get<0>(it->first) != request->entity)
      {
        ++it;
        continue;
      }
      simulation_extra_interfaces::msg::ContactRecord record;
      record.entity      = std::get<0>(it->first);
      record.link        = std::get<1>(it->first);
      record.other       = std::get<2>(it->first);
      record.count       = it->second.count;
      record.first_time  = it->second.first_time;
      record.last_time   = it->second.last_time;
      record.max_impulse = it->second.max_impulse;
      response->contacts.push_back(record);
      if (request->clear)
      {
        // What is still touching begins again in the next step.
        touching_.erase(it->first);
        it = contact_records_.erase(it);
      }
      else
      {
        ++it;
      }
    }
    response->result = simulation_extra_interfaces::srv::GetContactEvents::Response::RESULT_OK;
  }

  std::string    world_path_, world_xml_;
  double         realtime_factor_{1.0}, joint_states_rate_{50.0}, ground_truth_rate_{50.0}, clock_rate_{100.0};
  // Settings that can be changed while the node runs (applySettings), and what the model
  // had where they reach into it.
  int            solver_iterations_{0}, compiled_iterations_{100};
  double         physics_rate_{0.0};  // [Hz]; 0: the world file's timestep
  bool           ground_{true}, lights_{true};
  struct FloorAsCompiled
  {
    int   geom, contype, conaffinity;
    float alpha;
  };
  std::vector<FloorAsCompiled> floor_as_compiled_;
  std::vector<mjtBool>         lights_as_compiled_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr settings_on_set_;
  uint32_t       seed_{1};
  ConvertOptions options_;
  bool           robot_collisions_{true};  // robots collide with each other (collideWithOtherRobots)
  scene::SceneModel         scene_model_;         // the scenery of the world that is loaded
  std::vector<VelocityDrive> velocity_drives_;    // of the model that runs
  std::vector<double>       drive_effort_;        // for each degree of freedom, its velocity drive's force in the last step
  std::vector<int>          mover_mocap_;         // for each of its movers, the mocap body's number
  bool                      world_loaded_{true};  // false after /unload_world
  simulation_interfaces::msg::WorldResource current_world_;
  double                    step_request_dt_{0.02};  // of one step of /step_simulation
  rclcpp::Service<simulation_interfaces::srv::StepSimulation>::SharedPtr step_service_;
  rclcpp::Service<simulation_interfaces::srv::LoadWorld>::SharedPtr      load_world_service_;
  rclcpp::Service<simulation_interfaces::srv::UnloadWorld>::SharedPtr    unload_world_service_;
  // The loader before the extensions: it holds their code and has to outlive them.
  pluginlib::ClassLoader<Extension>       extension_loader_{"mujoco_ros2_sim_core", "mujoco_sim::Extension"};
  std::vector<std::shared_ptr<Extension>> extensions_;
  mujoco_sim::Overlay                     overlay_;  // what the sensors show to a window
  std::vector<ActiveWrench> wrenches_;
  bool                      wrenches_applied_{false};  // xfrc_applied holds something to take away again
  std::vector<BodyOwner>    body_owner_;               // by body id
  std::map<std::tuple<std::string, std::string, std::string>, ContactAggregate> contact_records_;  // entity, link, other
  std::set<std::tuple<std::string, std::string, std::string>>                   touching_;         // in the last step
  MeshOptions    mesh_options_;

  std::mutex                                    mutex_;  // the model, the data, the robots
  mjModel                                      *model_{nullptr};
  mjData                                       *data_{nullptr};
  std::map<std::string, std::shared_ptr<Robot>> robots_;
  bool                                          playing_{true};
  long long                                     steps_{0};
  int                                           clock_every_{1};
  std::atomic<bool>                             running_{true};
  std::thread                                   thread_;

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr                     clock_publisher_;
  rclcpp::Service<simulation_interfaces::srv::SpawnEntity>::SharedPtr         spawn_service_;
  rclcpp::Service<simulation_interfaces::srv::DeleteEntity>::SharedPtr        delete_service_;
  rclcpp::Service<simulation_interfaces::srv::GetEntities>::SharedPtr         entities_service_;
  rclcpp::Service<simulation_interfaces::srv::GetEntityState>::SharedPtr      get_entity_state_service_;
  rclcpp::Service<simulation_extra_interfaces::srv::ApplyLinkWrench>::SharedPtr  apply_wrench_service_;
  rclcpp::Service<simulation_extra_interfaces::srv::GetContactEvents>::SharedPtr contact_events_service_;
  rclcpp::Service<simulation_interfaces::srv::SetEntityState>::SharedPtr      set_entity_state_service_;
  rclcpp::Service<simulation_interfaces::srv::SetSimulationState>::SharedPtr  set_state_service_;
  rclcpp::Service<simulation_interfaces::srv::GetSimulationState>::SharedPtr  get_state_service_;
  rclcpp::Service<simulation_interfaces::srv::ResetSimulation>::SharedPtr     reset_service_;
  rclcpp::Service<simulation_interfaces::srv::SpawnEntities>::SharedPtr        spawn_entities_service_;
  rclcpp::Service<simulation_interfaces::srv::GetEntitiesStates>::SharedPtr    entities_states_service_;
  rclcpp::Service<simulation_interfaces::srv::GetEntityInfo>::SharedPtr        get_entity_info_service_;
  rclcpp::Service<simulation_interfaces::srv::SetEntityInfo>::SharedPtr        set_entity_info_service_;
  rclcpp::Service<simulation_interfaces::srv::GetEntityBounds>::SharedPtr      entity_bounds_service_;
  rclcpp::Service<simulation_interfaces::srv::GetSpawnables>::SharedPtr        spawnables_service_;
  rclcpp::Service<simulation_interfaces::srv::GetNamedPoses>::SharedPtr        named_poses_service_;
  rclcpp::Service<simulation_interfaces::srv::GetNamedPoseBounds>::SharedPtr   named_pose_bounds_service_;
  rclcpp::Service<simulation_interfaces::srv::GetSimulatorFeatures>::SharedPtr features_service_;
  rclcpp::Service<simulation_interfaces::srv::GetCurrentWorld>::SharedPtr      current_world_service_;
  rclcpp::Service<simulation_interfaces::srv::GetAvailableWorlds>::SharedPtr   available_worlds_service_;
  rclcpp_action::Server<SimulateSteps>::SharedPtr                              simulate_steps_server_;
  std::thread                                   stepping_thread_;           // of /simulate_steps
  bool                                          stepping_{false};           // it is at work (held by mutex_)
  bool                                          stepping_interrupted_{false};  // a state change came meanwhile
  bool                                          stopped_{false};            // not playing, and nothing in the world has run: STATE_STOPPED
  rclcpp::TimerBase::SharedPtr                  quit_timer_;
  struct LateResponse
  {
    std::string                           name;
    std::function<rcl_ret_t()>            send;
    std::chrono::steady_clock::time_point give_up;
  };
  static constexpr std::chrono::seconds kLateResponseLimit{10};
  std::list<LateResponse>               late_responses_;   // touched by the executor's thread only
  rclcpp::TimerBase::SharedPtr          late_response_timer_;
  resources::Config                             resources_;                 // simulation_resources.json
  simulation_interfaces::msg::WorldResource     built_in_world_;            // the node's own world file
  double                                        scenery_time_offset_{0.0};  // the moving scenery's clock less the simulation's
};

}  // namespace mujoco_sim

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<mujoco_sim::MujocoSimNode>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("mujoco_sim"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
