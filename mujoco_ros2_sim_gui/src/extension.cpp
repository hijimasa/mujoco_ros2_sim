// The extension "gui" of mujoco_sim_node: a window on the simulation.
//
// What is in it: the world and the robots as the cameras see them, from a camera moved with
// the mouse; a grid on the ground; one line of status at the foot; a handful of keys (H
// lists them); and, when asked for (E), a panel at the left: play and pause, a file to spawn
// or a world to load, boxes, balls and cylinders to place and to save as a scene, the
// entities, the joints of the one chosen as sliders, what its sensors measure drawn into the
// picture (a LiDAR's points, the paths of the satellites' signals, a depth camera's points,
// a camera's picture), and a few settings of the simulation. A file dropped on the window is
// spawned or loaded as well. The simulation does
// not wait for the window: the window takes the simulation's lock only to gather what it draws.
//
// Parameters (the window is not shown unless asked for):
//   gui          true: the window is open. It can be set while the node runs; closing the
//                window sets it to false and leaves the simulation going.
//   gui_width, gui_height   the window's size when it opens [pixels]
//   gui_picture  set to a path while the node runs: the next frame is saved there (PNG)
//   gui_panel    true: the panel is open (as with E). It can be set while the node runs.
//   gui_fps      the most frames a second the window draws; 0 (the default): as the display
//                asks for them. It can be set while the node runs.
//   gui_camera   where the view starts: [eye x, y, z, looked-at x, y, z] in the world [m].
//                Empty (the default): the origin from 6 m, and the first robot brought into
//                the picture. It can be set while the node runs.
//   gui_record_dir, gui_record_fps   a directory set while the window is open: the frames
//                are saved there as frame_000000.png ..., one for every 1 / gui_record_fps
//                of simulated time at the most (default 30), with frames.ffconcat that tells
//                how long each stood (ffmpeg -f concat -i frames.ffconcat ...). "" stops.
//
// Play, pause, step and reset, spawning, deleting and loading a world go through the node's
// own services, and a joint's slider through the robot's command topic, as any other client's do,
// and the state on the status line is what /get_simulation_state says (asked five times a
// second: an extension is not told of it, and it cannot be told from the time alone - one
// step by hand moves the time as well).
#ifdef MUJOCO_SIM_GUI_HAVE_GL
#define GL_GLEXT_PROTOTYPES  // glUseProgram, glActiveTexture: newer than the GL header's own
#endif
#include <GLFW/glfw3.h>
#ifdef MUJOCO_SIM_GUI_HAVE_GL
#include <GL/glext.h>
#endif

#include <mujoco/mujoco.h>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/joint_state.hpp>
#include <simulation_interfaces/srv/delete_entity.hpp>
#include <simulation_interfaces/srv/get_simulation_state.hpp>
#include <simulation_interfaces/srv/get_spawnables.hpp>
#include <simulation_interfaces/srv/load_world.hpp>
#include <simulation_interfaces/srv/reset_simulation.hpp>
#include <simulation_interfaces/srv/set_entity_state.hpp>
#include <simulation_interfaces/srv/set_simulation_state.hpp>
#include <simulation_interfaces/srv/spawn_entity.hpp>
#include <simulation_interfaces/srv/step_simulation.hpp>
#include <simulation_interfaces/srv/unload_world.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#ifdef MUJOCO_SIM_GUI_HAVE_PNG
#include <png.h>
#endif

#include "mujoco_ros2_sim_core/extension.hpp"
#include "mujoco_ros2_sim_core/scene.hpp"
#include "mujoco_ros2_sim_gui/view.hpp"

namespace mujoco_ros2_sim_gui
{

using mujoco_sim::Simulation;
using simulation_interfaces::msg::SimulationState;
using simulation_interfaces::srv::DeleteEntity;
using simulation_interfaces::srv::GetSimulationState;
using simulation_interfaces::srv::GetSpawnables;
using simulation_interfaces::srv::LoadWorld;
using simulation_interfaces::srv::SpawnEntity;
using simulation_interfaces::srv::UnloadWorld;
using simulation_interfaces::srv::ResetSimulation;
using simulation_interfaces::srv::SetEntityState;
using simulation_interfaces::srv::SetSimulationState;
using simulation_interfaces::srv::StepSimulation;

class GuiExtension : public mujoco_sim::Extension
{
public:
  ~GuiExtension() override
  {
    quit_ = true;
    if (thread_.joinable())
    {
      thread_.join();
    }
  }

  void configure(rclcpp::Node &node, std::mutex &simulation_lock) override
  {
    node_   = &node;
    lock_   = &simulation_lock;
    wanted_ = node.declare_parameter<bool>("gui", false);
    width_  = static_cast<int>(node.declare_parameter<int>("gui_width", 1280));
    height_ = static_cast<int>(node.declare_parameter<int>("gui_height", 720));
    node.declare_parameter<std::string>("gui_picture", "");
    setCamera(node.declare_parameter<std::vector<double>>("gui_camera", std::vector<double>()));
    record_fps_ = node.declare_parameter<double>("gui_record_fps", 30.0);
    record_dir_ = node.declare_parameter<std::string>("gui_record_dir", "");
    panel_wanted_ = node.declare_parameter<bool>("gui_panel", false);
    fps_wanted_   = static_cast<int>(node.declare_parameter<int>("gui_fps", 0));
    move_client_  = node.create_client<SetEntityState>("/set_entity_state");
    spawn_client_      = node.create_client<SpawnEntity>("/spawn_entity");
    delete_client_     = node.create_client<DeleteEntity>("/delete_entity");
    load_client_       = node.create_client<LoadWorld>("/load_world");
    unload_client_     = node.create_client<UnloadWorld>("/unload_world");
    spawnables_client_ = node.create_client<GetSpawnables>("/get_spawnables");
    state_client_ = node.create_client<SetSimulationState>("/set_simulation_state");
    get_client_   = node.create_client<GetSimulationState>("/get_simulation_state");
    reset_client_ = node.create_client<ResetSimulation>("/reset_simulation");
    step_client_  = node.create_client<StepSimulation>("/step_simulation");
    on_set_       = node.add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &parameters) {
      for (const auto &p : parameters)
      {
        if (p.get_name() == "gui" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
        {
          wanted_ = p.as_bool();
        }
        else if (p.get_name() == "gui_panel" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
        {
          panel_wanted_ = p.as_bool();
        }
        else if (p.get_name() == "gui_fps" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        {
          fps_wanted_ = static_cast<int>(std::clamp<long>(p.as_int(), 0, 1000));
        }
        else if (p.get_name() == "realtime_factor" || p.get_name() == "solver_iterations" || p.get_name() == "ground" ||
                 p.get_name() == "lights")
        {
          panel_stale_ = true;  // the panel shows them
        }
        else if (p.get_name() == "gui_picture" && p.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
        {
          std::lock_guard<std::mutex> own(own_lock_);
          picture_path_ = p.as_string();
        }
        else if (p.get_name() == "gui_camera" && p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
        {
          if (!setCamera(p.as_double_array()))
          {
            rcl_interfaces::msg::SetParametersResult refused;
            refused.successful = false;
            refused.reason     = "gui_camera takes six numbers: eye x, y, z and looked-at x, y, z (or none)";
            return refused;
          }
        }
        else if (p.get_name() == "gui_record_dir" && p.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
        {
          std::lock_guard<std::mutex> own(own_lock_);
          record_dir_ = p.as_string();
        }
        else if (p.get_name() == "gui_record_fps" && p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
          record_fps_ = p.as_double();
        }
      }
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      return result;
    });
    thread_ = std::thread(&GuiExtension::run, this);
  }

  // These are called with the simulation's lock held; the window's thread takes the same
  // lock before it reads what they leave.
  void robotAdded(const mujoco_sim::RobotModel &robot, const std::string &) override
  {
    Commands &commands = commands_[robot.name];
    commands.topic     = robot.joint_commands_topic;
    for (const auto &joint : robot.commanded)
    {
      commands.by_position[joint.joint] = joint.interface == "position";
    }
    for (const auto &servo : robot.servos)
    {
      commands.by_position[servo.joint] = true;  // a servo takes a position whatever its interface
    }
  }
  void robotRemoved(const std::string &name) override { commands_.erase(name); }
  void modelCompiled(const Simulation &simulation) override
  {
    model_   = simulation.model;
    data_    = simulation.data;
    overlay_ = simulation.overlay;
    owners_ = simulation.body_owners ? *simulation.body_owners : std::vector<mujoco_sim::BodyOwner>();
    ++model_version_;
    pert_.active = 0;  // the bodies have other numbers now
    pert_.select = 0;
  }
  // The pull of the mouse (Ctrl + drag) on the body it holds, added to what else is applied.
  void beforeStep(const Simulation &simulation) override
  {
    if (pert_.active && pert_.select > 0 && pert_.select < simulation.model->nbody)
    {
      mjtNum *applied = simulation.data->xfrc_applied + 6 * pert_.select;
      mjtNum  others[6];
      mju_copy(others, applied, 6);
      mjv_applyPerturbForce(simulation.model, simulation.data, &pert_);
      mju_addTo(applied, others, 6);
    }
  }
  void afterStep(const Simulation &simulation) override { data_ = simulation.data; }
  void stateReset(const Simulation &simulation) override { data_ = simulation.data; }

private:
  struct Entity
  {
    std::string name;
    int         root{-1};
  };
  struct Move
  {
    int    action;
    double dx, dy;
  };
  // What a drag that began with Ctrl or Shift held does.
  enum class Held
  {
    None,
    Ask,      // pressed: what is under the cursor says which of the others it is
    Perturb,  // Ctrl: pulls at a body
    Object,   // Shift, on an object placed from the panel: moves it
    View,     // Shift, on anything else: the view, as without this
  };
  struct HeldMove
  {
    double dx, dy;
    bool   shift;
  };
  // How a robot's joints are commanded (from its URDF, with the simulation's lock held).
  struct Commands
  {
    std::string                 topic;
    std::map<std::string, bool> by_position;  // the commanded joints: true for those that take a position
  };
  // A joint of the entity chosen in the panel: its slider.
  struct JointRow
  {
    std::string joint;  // URDF name
    int         qpos_adr{-1};
    double      scale{1.0};  // what the slider shows for 1 rad (1 m)
    bool        commanded{false};
    mjtNum      value{0.0};  // the slider's
    double      actual{0.0};
  };
  // An object placed from the panel (a box, a ball, a cylinder): what it was made with.
  struct Placed
  {
    PlacedObject object;
    bool         seen{false};  // it is among the entities (not before the simulator has put it there)
  };
  // A camera's picture as it is drawn into the window.
  struct Preview
  {
    std::string                label;
    int                        width{0}, height{0};
    std::vector<unsigned char> rgb;  // the bottom row first
  };
  // A file asked for with the desktop's own dialog, which runs beside the window.
  struct Chosen
  {
    std::mutex  lock;
    bool        done{false};
    std::string path;
  };
  // What is written with the keys.
  enum Written
  {
    kSpawnPath = 0,
    kWorldPath,
    kScenePath,
    kMeshPath,
    kPosition,  // from here on: numbers
    kRotation,
    kSize,
    kColour,
    kPhysics,
    kWritten,
  };
  // Something a sensor of the entity chosen can show: its check box.
  struct SensorRow
  {
    mujoco_sim::Overlay::Key key;
    int                      on{0};
    int                      row{-1};  // the row's own value (a group of one, never lit)
  };
  // What a click on an item of the panel does.
  enum class Do
  {
    Nothing,
    PlayPause,
    Step,
    Reset,
    Write,
    Browse,
    Place,
    PlaceMeshes,
    SaveScene,
    LoadScene,
    Setting,
    Spawn,
    SpawnListed,
    LoadWorld,
    UnloadWorld,
    Choose,
    Follow,
    Delete,
    Copy,
    View,
    Look,
    Joint,
    Sensor,
  };
  struct Action
  {
    Do  what{Do::Nothing};
    int index{0};
  };
  struct Shown
  {
    std::array<double, 3> at;
    std::array<float, 4>  rgba;
    double                size;
  };
  enum Section
  {
    kSimulation = 0,
    kSpawn,
    kWorld,
    kObjects,
    kEntities,
    kJoints,
    kSensors,
    kView,
    kSettings,
    kSections,
  };

  // ---- the window's thread ---------------------------------------------------------------

  void run()
  {
    bool glfw = false;
    while (!quit_)
    {
      if (!wanted_)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }
      if (!glfw)
      {
        glfwSetErrorCallback([](int, const char *what) {
          RCLCPP_WARN(rclcpp::get_logger("mujoco_sim.gui"), "window system: %s", what);
        });
        glfw = glfwInit() == GLFW_TRUE;
      }
      if (!glfw || !open())
      {
        RCLCPP_WARN(node_->get_logger(), "gui: no window can be opened (no display?); the simulation goes on without one");
        giveUp();
        continue;
      }
      RCLCPP_INFO(node_->get_logger(), "gui: window open (H in the window lists the keys)");
      while (!quit_ && wanted_ && !glfwWindowShouldClose(window_))
      {
        frame();
      }
      const bool closed_by_hand = glfwWindowShouldClose(window_);
      close();
      if (closed_by_hand)
      {
        RCLCPP_INFO(node_->get_logger(), "gui: window closed; the simulation goes on (ros2 param set %s gui true opens it again)",
                    node_->get_fully_qualified_name());
        giveUp();
      }
    }
    // glfwTerminate is left out on purpose: the window is destroyed in close(), and what
    // GLFW itself holds goes with the process. Called here, it ended the node in a
    // segmentation fault every time a window had been open (WSLg, Mesa's D3D12 driver:
    // seemingly a thread of the driver's that runs on after its library is taken away).
    (void)glfw;
  }

  // No window from here on, until "gui" is set again.
  void giveUp()
  {
    wanted_ = false;
    if (!quit_)
    {
      try
      {
        node_->set_parameter(rclcpp::Parameter("gui", false));
      }
      catch (const std::exception &)
      {
      }
    }
  }

  bool open()
  {
    glfwDefaultWindowHints();
    glfwWindowHint(GLFW_SAMPLES, 4);
    window_ = glfwCreateWindow(std::max(320, width_), std::max(240, height_), "mujoco_sim", nullptr, nullptr);
    if (!window_)
    {
      return false;
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);
    fps_        = 0;
    frame_at_   = 0.0;
    counted_at_ = glfwGetTime();
    counted_    = 0;
    glfwSetWindowUserPointer(window_, this);
    glfwSetKeyCallback(window_, [](GLFWwindow *w, int key, int, int action, int mods) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->onKey(key, action, mods);
    });
    glfwSetMouseButtonCallback(window_, [](GLFWwindow *w, int button, int action, int mods) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->onButton(button, action, mods);
    });
    glfwSetCharCallback(window_, [](GLFWwindow *w, unsigned int code) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->writingCharacter(code);
    });
    glfwSetDropCallback(window_, [](GLFWwindow *w, int count, const char **paths) {
      auto *self = static_cast<GuiExtension *>(glfwGetWindowUserPointer(w));
      self->dropped_.insert(self->dropped_.end(), paths, paths + count);
    });
    glfwSetCursorPosCallback(window_, [](GLFWwindow *w, double x, double y) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->onCursor(x, y);
    });
    glfwSetScrollCallback(window_, [](GLFWwindow *w, double x, double y) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->onScroll(x, y);
    });
    if (!camera_set_)
    {
      mjv_defaultCamera(&camera_);
      camera_.lookat[0] = camera_.lookat[1] = 0.0;
      camera_.lookat[2]                     = 0.3;
      camera_.distance                      = 6.0;
      camera_.azimuth                       = 135.0;
      camera_.elevation                     = -25.0;
      camera_set_                           = true;
    }
    mjv_defaultOption(&option_);
    mjv_defaultPerturb(&object_pert_);
    {
      std::lock_guard<std::mutex> lock(*lock_);  // the simulation reads it before a step
      mjv_defaultPerturb(&pert_);
    }
    std::fill(std::begin(view_), std::end(view_), 0);
    held_ = Held::None;
    for (int g = 0; g < mjNGROUP; ++g)
    {
      option_.geomgroup[g] = 1;  // which shapes are drawn is said by hidden_, as for the cameras
    }
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&context_);
    context_version_ = -1;
    opened_at_       = glfwGetTime();
    pace_            = Pace();
    std::memset(&ui_, 0, sizeof ui_);
    std::memset(&ui_state_, 0, sizeof ui_state_);
    panel_       = false;
    panel_stale_ = true;
    writing_     = nullptr;
    return true;
  }

  void close()
  {
    endRecording();
    {
      // Nobody looks any more: the sensors need not keep what they showed.
      std::lock_guard<std::mutex> lock(*lock_);
      if (overlay_)
      {
        for (const auto &key : wanted_shown_)
        {
          overlay_->want(key.first, key.second, false);
        }
      }
      wanted_shown_.clear();
    }
    mjr_freeContext(&context_);
    mjv_freeScene(&scene_);
    glfwDestroyWindow(window_);
    window_ = nullptr;
    moves_.clear();
  }

  void frame()
  {
    glfwPollEvents();
    int width = 0, height = 0;
    glfwGetFramebufferSize(window_, &width, &height);
    if (width <= 0 || height <= 0)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      return;
    }
    const mjrRect window = {0, 0, width, height};
    pace();
    takeChosen();
    if (panel_wanted_ && panel_stale_)
    {
      settingsNow();  // before the simulation's lock is taken: see there
    }
    if (panel_ != panel_wanted_)
    {
      panel_       = panel_wanted_;
      panel_stale_ = true;
      if (panel_)
      {
        askSpawnables();
      }
    }
    double time  = 0.0;
    bool   drawn = false;
    {
      std::lock_guard<std::mutex> lock(*lock_);
      if (model_ && data_)
      {
        if (context_version_ != model_version_)
        {
          modelChanged();
        }
        gatherForPanel();
        if (panel_ && panel_stale_)
        {
          buildPanel();
        }
        layout(width, height);
        if (hidden_stale_)
        {
          whatIsHidden();
          hidden_stale_ = false;
        }
        placeCamera();
        camera_moved_ = camera_moved_ || !moves_.empty();
        for (const Move &move : moves_)
        {
          mjv_moveCamera(model_, move.action, move.dx, move.dy, &camera_);
        }
        held();
        if (select_)
        {
          select();
        }
        if (pick_)
        {
          pick();
        }
        if (see_all_)
        {
          seeAll();
        }
        mjv_updateScene(model_, data_, &option_, pert_.active ? &pert_ : nullptr, &camera_, mjCAT_ALL, &scene_);
        scene_.flags[mjRND_WIREFRAME] = view_[kWireframe] ? 1 : 0;
        leaveOutHidden();
        lightForTheEye();
        time  = data_->time;
        drawn = true;
      }
      moves_.clear();
      held_moves_.clear();
      select_ = see_all_ = pick_ = false;
    }
    if (!drawn)
    {
      dropped_.clear();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      return;
    }
    takeDropped();
    moveObject();
    if (grid_)
    {
      addGrid();
    }
    addShown();
    const mjrRect viewport = ui_state_.rect[2];  // the picture: what the panel leaves of the window
    if (panel_)
    {
      mjr_rectangle(ui_state_.rect[1], ui_.color.master[0], ui_.color.master[1], ui_.color.master[2], 1.0f);
    }
    mjr_render(viewport, &scene_, &context_);
    drawPoints();
    drawPreviews(viewport);
    pace_.frame(glfwGetTime(), time);
    askState();
    const int         state  = state_;
    std::string       status = statusLine(state == SimulationState::STATE_PLAYING    ? "playing"
                                          : state == SimulationState::STATE_PAUSED   ? "paused"
                                          : state == SimulationState::STATE_STOPPED  ? "stopped"
                                          : state == SimulationState::STATE_NO_WORLD ? "no world"
                                                                                     : "",
                                          time, pace_.factor(), camera_name_.empty() ? followed_ : "camera " + camera_name_,
                                          collision_shapes_);
    if (panel_ && frames_per_second_ > 0)
    {
      status += "   " + std::to_string(frames_per_second_) + " fps";
    }
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport, status.c_str(), nullptr, &context_);
    if (help_)
    {
      const auto help = helpText();
      mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, help.first.c_str(), help.second.c_str(), &context_);
    }
    else if (glfwGetTime() - opened_at_ < 8.0)
    {
      mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMRIGHT, viewport, "H: keys   E: panel", nullptr, &context_);
    }
    if (writing_)
    {
      static const char *const what[kWritten] = {"File", "World", "Scene file", "A mesh, or a folder of meshes", "Position x y z [m]",
                                                 "Turn roll pitch yaw [deg]", "Size x y z (one number: all three)",
                                                 "Colour r g b (0 to 1; one number: grey)",
                                                 "Physics steps a second [Hz] (0: as the world file says)"};
      const std::string text = std::string(what[writing_what_]) + ": " + endOf(*writing_, 100) +
                               "_\nEnter: done   Esc: as it was   Ctrl+V: paste   Ctrl+U: empty";
      mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, text.c_str(), nullptr, &context_);
    }
    const std::string notice = noticeNow();
    if (!notice.empty())
    {
      mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, viewport, notice.c_str(), nullptr, &context_);
    }
    if (panel_)
    {
      slidersFollow();
      mjui_render(&ui_, &ui_state_, &context_);
    }
    savePicture(window);
    record(window, time);
    glfwSwapBuffers(window_);
  }

  // The simulator's state, asked for now and then; the answer comes on the node's thread.
  void askState()
  {
    const double now = glfwGetTime();
    if (now - asked_at_ < 0.2 || !get_client_->service_is_ready())
    {
      return;
    }
    asked_at_ = now;
    get_client_->async_send_request(std::make_shared<GetSimulationState::Request>(),
                                    [this](rclcpp::Client<GetSimulationState>::SharedFuture answer) {
                                      state_ = answer.get()->state.state;
                                    });
  }

  // ---- with the simulation's lock held ----------------------------------------------------

  // The model was compiled anew: what is drawn from it is made again, and what the window
  // knows by a body's number is found again by name.
  void modelChanged()
  {
    float scale_x = 1.0f, scale_y = 1.0f;
    glfwGetWindowContentScale(window_, &scale_x, &scale_y);
    mjv_freeScene(&scene_);
    mjv_makeScene(model_, &scene_, 40000);
    mjr_makeContext(model_, &context_, scale_x >= 1.75f ? mjFONTSCALE_200 : (scale_x >= 1.25f ? mjFONTSCALE_150 : mjFONTSCALE_100));
    mjr_setBuffer(mjFB_WINDOW, &context_);
    whatIsHidden();
    const bool had_none = entities_.empty();
    entities_.clear();
    for (int b = 1; b < model_->nbody; ++b)
    {
      if (model_->body_parentid[b] == 0 && static_cast<size_t>(b) < owners_.size() && !owners_[static_cast<size_t>(b)].entity.empty())
      {
        entities_.push_back({owners_[static_cast<size_t>(b)].entity, b});
      }
    }
    std::sort(entities_.begin(), entities_.end(), [](const Entity &a, const Entity &b) { return a.name < b.name; });
    // The first robot to come is brought into the picture, unless the view has been moved by
    // hand: the window opens on an empty floor, and a robot is small from where that is seen.
    if (had_none && !entities_.empty() && !camera_moved_)
    {
      see_all_ = true;
    }
    if (!followed_.empty())
    {
      const auto it = std::find_if(entities_.begin(), entities_.end(), [this](const Entity &e) { return e.name == followed_; });
      if (it == entities_.end())
      {
        free();
      }
      else
      {
        camera_.trackbodyid = it->root;
      }
    }
    if (!camera_name_.empty())
    {
      const int id = mj_name2id(model_, mjOBJ_CAMERA, camera_name_.c_str());
      if (id < 0)
      {
        free();
      }
      else
      {
        camera_.fixedcamid = id;
      }
    }
    // A contact's force is drawn as an arrow: 0.3 m for the weight of the heaviest thing
    // there is (MuJoCo's own 5 mm a newton is metres long under a robot).
    double heaviest = 1.0;
    for (int b = 1; b < model_->nbody; ++b)
    {
      if (model_->body_parentid[b] == 0)
      {
        heaviest = std::max(heaviest, static_cast<double>(model_->body_subtreemass[b]));
      }
    }
    model_->vis.map.force = static_cast<float>(0.3 / (heaviest * 9.81));
    held_                 = Held::None;
    moving_.clear();
    context_version_ = model_version_;
    panel_stale_     = true;  // the context was made anew, and with it what the panel is drawn into
  }

  void whatIsHidden()
  {
    // What is left out, as the cameras leave it out: the convex pieces of cut meshes and the
    // collision shapes of a link that has <visual> shapes. With C it is the other way round.
    const auto is_visual = [this](int g) {
      return model_->geom_group[g] == mujoco_sim::kGroupMeshPieces && model_->geom_contype[g] == 0 &&
             model_->geom_conaffinity[g] == 0;
    };
    std::vector<char> has_visual(static_cast<size_t>(model_->nbody), 0);
    for (int g = 0; g < model_->ngeom; ++g)
    {
      has_visual[static_cast<size_t>(model_->geom_bodyid[g])] |= is_visual(g) ? 1 : 0;
    }
    hidden_.assign(static_cast<size_t>(model_->ngeom), 0);
    for (int g = 0; g < model_->ngeom; ++g)
    {
      const bool visual = is_visual(g);
      const bool for_the_eye =
          visual || !(model_->geom_group[g] == mujoco_sim::kGroupMeshPieces || has_visual[static_cast<size_t>(model_->geom_bodyid[g])]);
      hidden_[static_cast<size_t>(g)] = collision_shapes_ ? visual : !for_the_eye;
    }
  }

  void leaveOutHidden()
  {
    int kept = 0;
    for (int i = 0; i < scene_.ngeom; ++i)
    {
      const mjvGeom &geom = scene_.geoms[i];
      if (geom.objtype == mjOBJ_GEOM && geom.objid >= 0 && static_cast<size_t>(geom.objid) < hidden_.size() &&
          hidden_[static_cast<size_t>(geom.objid)])
      {
        continue;
      }
      if (kept != i)
      {
        scene_.geoms[kept] = geom;
      }
      ++kept;
    }
    scene_.ngeom = kept;
  }

  // The world's lights are set for the cameras' pictures, and bright: on the screen a white
  // robot then burns out against a pale floor. Here, and only here (the scene is the window's
  // own), they are turned down. (A shadow would show where a wheel meets the ground, but
  // MuJoCo's shadow map gives black specks on this floor and no shadow: tried, and left out.)
  void lightForTheEye()
  {
    for (int i = 0; i < scene_.nlight; ++i)
    {
      for (int c = 0; c < 3; ++c)
      {
        scene_.lights[i].ambient[c] *= 0.8f;
        scene_.lights[i].diffuse[c] *= 0.72f;
      }
    }
  }

  void follow(const Entity &entity)
  {
    camera_moved_       = true;
    camera_.type        = mjCAMERA_TRACKING;
    camera_.trackbodyid = entity.root;
    followed_           = entity.name;
  }

  void free()
  {
    if (camera_.type == mjCAMERA_FIXED)
    {
      // Out of a robot's camera: the view is put where all can be seen, not left inside it.
      see_all_ = true;
    }
    camera_.type        = mjCAMERA_FREE;  // looking where it last looked
    camera_.trackbodyid = -1;
    camera_.fixedcamid  = -1;
    followed_.clear();
    camera_name_.clear();
  }

  // The view through the next (or the one before) of the cameras the robots carry; after the
  // last, the window's own view again.
  void nextCamera(int step)
  {
    if (!model_ || model_->ncam <= 0)
    {
      notice("no robot here has a camera");
      return;
    }
    int now = camera_.type == mjCAMERA_FIXED ? camera_.fixedcamid : -1;
    now     = now + step < -1 ? model_->ncam - 1 : now + step >= model_->ncam ? -1 : now + step;
    if (now < 0)
    {
      free();
      return;
    }
    const char *name    = mj_id2name(model_, mjOBJ_CAMERA, now);
    camera_.type        = mjCAMERA_FIXED;
    camera_.fixedcamid  = now;
    camera_.trackbodyid = -1;
    camera_moved_       = true;
    followed_.clear();
    camera_name_ = name ? name : std::to_string(now);
  }

  // From above (north up: x to the right, y up), from the front (towards -x) or from the
  // left side (towards -y), at the distance and the point the view has.
  void look(int which)
  {
    const std::string kept = followed_;
    if (camera_.type == mjCAMERA_FIXED)
    {
      free();
      see_all_ = false;
    }
    camera_.azimuth   = which == 0 ? 90.0 : which == 1 ? 180.0 : -90.0;
    camera_.elevation = which == 0 ? -90.0 : 0.0;
    camera_moved_     = true;
    (void)kept;
  }

  // What the body under the cursor is: the body, the point of it, and the entity it is of.
  bool under(int &body, mjtNum point[3], std::string &entity)
  {
    const mjrRect &picture = ui_state_.rect[2];
    if (picture.width <= 0 || picture.height <= 0)
    {
      return false;
    }
    int geom = -1, flex = -1, skin = -1;
    body = mjv_select(model_, data_, &option_, static_cast<double>(picture.width) / picture.height,
                      (ui_state_.x - picture.left) / picture.width, (ui_state_.y - picture.bottom) / picture.height, &scene_, point, &geom,
                      &flex, &skin);
    if (body <= 0)
    {
      return false;
    }
    const int  root = model_->body_rootid[body];
    const auto it   = std::find_if(entities_.begin(), entities_.end(), [root](const Entity &e) { return e.root == root; });
    entity          = it != entities_.end() ? it->name : "";
    return true;
  }

  // The entity under the cursor is the one chosen (a click in the picture), as by its row.
  void pick()
  {
    int         body = -1;
    mjtNum      point[3];
    std::string entity;
    if (under(body, point, entity) && !entity.empty() && entity != selected_)
    {
      selected_    = entity;
      panel_stale_ = true;
    }
  }

  // A drag with Ctrl or Shift held, with the simulation's lock held: what it took hold of when
  // the button went down, and what the moves since do to that.
  void held()
  {
    if (let_go_)
    {
      pert_.active = 0;
      held_        = Held::None;
      let_go_      = false;
      moving_.clear();
    }
    if (held_ == Held::Ask)
    {
      int         body = -1;
      mjtNum      point[3];
      std::string entity;
      const bool  hit = under(body, point, entity);
      if (held_with_ctrl_)
      {
        held_ = Held::None;
        if (hit)
        {
          mjtNum from_body[3];
          mju_sub3(from_body, point, data_->xpos + 3 * body);
          mju_mulMatTVec3(pert_.localpos, data_->xmat + 9 * body, from_body);
          pert_.select     = body;
          pert_.flexselect = pert_.skinselect = -1;
          mjv_initPerturb(model_, data_, &scene_, &pert_);
          pert_.active = held_button_ == GLFW_MOUSE_BUTTON_LEFT ? mjPERT_ROTATE : mjPERT_TRANSLATE;
          held_        = Held::Perturb;
          if (model_->body_weldid[body] == 0)
          {
            notice("that is fixed to the world: a pull does not move it (Shift + drag moves what was placed from the panel)");
          }
        }
      }
      else
      {
        const auto placed = hit ? placed_.find(entity) : placed_.end();
        held_             = Held::View;
        if (placed != placed_.end() && placed->second.seen)
        {
          mjv_defaultPerturb(&object_pert_);
          object_pert_.select = model_->body_rootid[body];
          mjv_initPerturb(model_, data_, &scene_, &object_pert_);
          object_pert_.active = mjPERT_TRANSLATE;
          mju_copy3(object_from_, object_pert_.refpos);
          object_at_   = placed->second.object.xyz;
          moving_      = entity;
          held_        = Held::Object;
          selected_    = entity;
          panel_stale_ = true;
        }
      }
    }
    for (const HeldMove &move : held_moves_)
    {
      const bool left = held_button_ == GLFW_MOUSE_BUTTON_LEFT;
      if (held_ == Held::Perturb)
      {
        mjv_movePerturb(model_, data_, left ? (move.shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V) : (move.shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V),
                        move.dx, move.dy, &scene_, &pert_);
      }
      else if (held_ == Held::View)
      {
        mjv_moveCamera(model_, left ? mjMOUSE_ROTATE_V : mjMOUSE_MOVE_V, move.dx, move.dy, &camera_);
        camera_moved_ = true;
      }
      else if (held_ == Held::Object)
      {
        const auto placed = placed_.find(moving_);
        if (placed == placed_.end())
        {
          continue;
        }
        PlacedObject &object = placed->second.object;
        if (left)
        {
          // Along the ground, under the cursor.
          mjv_movePerturb(model_, data_, mjMOUSE_MOVE_H, move.dx, move.dy, &scene_, &object_pert_);
          object.xyz[0] = object_at_[0] + (object_pert_.refpos[0] - object_from_[0]);
          object.xyz[1] = object_at_[1] + (object_pert_.refpos[1] - object_from_[1]);
        }
        else
        {
          object.rpy_deg[2] += 180.0 * move.dx;  // about the vertical: half a turn for the window's height
        }
        object        = tidied(object);
        object_moved_ = true;
        panel_stale_  = true;
      }
    }
  }

  // The object moved with the mouse is put where it is now, one request at a time (the
  // simulation answers each before the next is sent).
  void moveObject()
  {
    if (!object_moved_ || move_pending_->load())
    {
      return;
    }
    const auto placed = placed_.find(selected_);
    object_moved_     = false;
    if (placed == placed_.end() || !move_client_->service_is_ready())
    {
      return;
    }
    auto request      = std::make_shared<SetEntityState::Request>();
    request->entity   = placed->first;
    request->set_pose = true;
    setPose(request->state.pose, placed->second.object);
    move_pending_->store(true);
    move_client_->async_send_request(request, [pending = move_pending_](rclcpp::Client<SetEntityState>::SharedFuture) { pending->store(false); });
  }

  // The robot under the cursor is followed.
  void select()
  {
    const mjrRect &picture = ui_state_.rect[2];
    if (picture.width <= 0 || picture.height <= 0)
    {
      return;
    }
    mjtNum    point[3];
    int       geom = -1, flex = -1, skin = -1;
    const int body = mjv_select(model_, data_, &option_, static_cast<double>(picture.width) / picture.height,
                                (ui_state_.x - picture.left) / picture.width, (ui_state_.y - picture.bottom) / picture.height,
                                &scene_, point, &geom, &flex, &skin);
    if (body <= 0)
    {
      return;
    }
    const int  root = model_->body_rootid[body];
    const auto it   = std::find_if(entities_.begin(), entities_.end(), [root](const Entity &e) { return e.root == root; });
    if (it != entities_.end())
    {
      follow(*it);
    }
  }

  void seeAll()
  {
    std::vector<std::array<double, 3>> points;
    for (const Entity &e : entities_)
    {
      const mjtNum *p = data_->subtree_com + 3 * e.root;  // its middle: a root link may sit at one end of its robot
      points.push_back({p[0], p[1], p[2]});
    }
    const Look look = lookAtAll(points, model_->vis.global.fovy);
    free();
    std::copy(look.at.begin(), look.at.end(), camera_.lookat);
    camera_.distance = look.distance;
  }

  // ---- the panel: with the simulation's lock held --------------------------------------------

  // What the panel and the picture need of the simulation for this frame: where the entities
  // are, what the sensors offer and what they measured, where the chosen entity's joints are.
  void gatherForPanel()
  {
    places_.clear();
    for (const Entity &e : entities_)
    {
      places_.push_back({data_->xpos[3 * e.root], data_->xpos[3 * e.root + 1]});
    }
    if (!selected_.empty() &&
        std::none_of(entities_.begin(), entities_.end(), [this](const Entity &e) { return e.name == selected_; }))
    {
      selected_.clear();
      panel_stale_ = true;
    }
    for (auto it = placed_.begin(); it != placed_.end();)
    {
      const bool there = std::any_of(entities_.begin(), entities_.end(), [&it](const Entity &e) { return e.name == it->first; });
      if (there != it->second.seen)
      {
        panel_stale_ = true;
      }
      if (!there && it->second.seen)
      {
        it = placed_.erase(it);  // deleted
        continue;
      }
      it->second.seen = there;
      ++it;
    }
    shown_.clear();
    previews_.clear();
    const mjrRect &picture = ui_state_.rect[2];
    if (overlay_)
    {
      if (overlay_->offers() != offers_)
      {
        offers_      = overlay_->offers();
        panel_stale_ = true;
      }
      for (auto it = wanted_shown_.begin(); it != wanted_shown_.end();)
      {
        it = offers_.count(*it) ? std::next(it) : wanted_shown_.erase(it);  // its robot is gone
      }
      for (const auto &key : offers_)
      {
        const bool on = wanted_shown_.count(key) > 0;
        if (on != overlay_->wanted(key.first, key.second))
        {
          overlay_->want(key.first, key.second, on);
        }
      }
      for (const auto &layer : overlay_->layers())
      {
        const bool coloured = layer.second.point_colors.size() == layer.second.points.size();
        for (size_t i = 0; i < layer.second.points.size(); ++i)
        {
          std::array<float, 4> rgba = layer.second.point_rgba;
          if (coloured)
          {
            std::copy(layer.second.point_colors[i].begin(), layer.second.point_colors[i].end(), rgba.begin());
          }
          shown_.push_back({layer.second.points[i].at, rgba, layer.second.point_size});
        }
        if (layer.second.image_width > 0 && previews_.size() < 6)
        {
          const std::array<int, 2> size = previewSize(layer.second.image_width, layer.second.image_height,
                                                      std::min(360, picture.width / 3), std::min(270, picture.height / 3));
          Preview preview;
          preview.label  = layer.first.second;
          preview.width  = size[0];
          preview.height = size[1];
          preview.rgb    = resized(layer.second.image, layer.second.image_width, layer.second.image_height, size[0], size[1]);
          if (!preview.rgb.empty())
          {
            previews_.push_back(std::move(preview));
          }
        }
        shown_lines_.insert(shown_lines_.end(), layer.second.lines.begin(), layer.second.lines.end());
      }
    }
    for (JointRow &row : joint_rows_)
    {
      row.actual = row.qpos_adr >= 0 && row.qpos_adr < model_->nq ? data_->qpos[row.qpos_adr] * row.scale : 0.0;
    }
  }

  // The panel made anew: whenever what it lists has changed (an entity came or went, another
  // one was chosen, a sensor's offer, the list of what can be spawned).
  void buildPanel()
  {
    // What the user left open and how far down, kept.
    int       open[kSections] = {mjSECT_OPEN, mjSECT_OPEN, mjSECT_CLOSED, mjSECT_CLOSED, mjSECT_OPEN, mjSECT_OPEN, mjSECT_OPEN, mjSECT_CLOSED};
    const int scroll          = ui_.scroll;
    for (int i = 0; i < ui_.nsect && i < kSections; ++i)
    {
      open[i] = ui_.sect[i].state;
    }
    std::memset(&ui_, 0, sizeof ui_);
    ui_.spacing       = mjui_themeSpacing(0);
    ui_.color         = mjui_themeColor(0);
    ui_.spacing.total = ui_.spacing.total * 3 / 2;  // names of joints and of files are long
    ui_.spacing.label = ui_.spacing.label * 3 / 2;
    ui_.rectid        = 1;
    ui_.auxid         = 0;
    ui_.radiocol      = 1;
    for (int c = 0; c < 3; ++c)
    {
      ui_.color.radio[c] = 0.5f * ui_.color.button[c];  // the rows are groups of one: plain, not lit
    }
    std::fill(std::begin(not_chosen_), std::end(not_chosen_), -1);
    for (auto &actions : actions_)
    {
      actions.clear();
    }

    std::vector<mjuiDef> defs;
    int                  section = -1;
    const auto begin = [&](int which, const char *title) {
      defs.clear();
      section = which;
      defs.push_back(def(mjITEM_SECTION, title, open[which], nullptr, ""));
    };
    const auto item = [&](int type, const std::string &name, int state, void *data, const std::string &other, Action action) {
      defs.push_back(def(type, name, state, data, other));
      actions_[section].push_back(action);
    };
    const auto end = [&]() {
      defs.push_back(def(mjITEM_END, "", 0, nullptr, ""));
      mjui_add(&ui_, defs.data());
    };

    begin(kSimulation, "Simulation");
    item(mjITEM_BUTTON, "Play / Pause", 1, nullptr, "", {Do::PlayPause, 0});
    item(mjITEM_BUTTON, "Step", 1, nullptr, "", {Do::Step, 0});
    item(mjITEM_BUTTON, "Reset", 1, nullptr, "", {Do::Reset, 0});
    end();

    std::vector<std::pair<std::string, std::string>> listed;
    {
      std::lock_guard<std::mutex> own(own_lock_);
      listed = spawnables_;
    }
    begin(kSpawn, "Spawn");
    item(mjITEM_RADIO, "", 1, &not_chosen_[kSpawnPath], fileLabel(spawn_path_), {Do::Write, kSpawnPath});
    item(mjITEM_BUTTON, "Spawn", 1, nullptr, "", {Do::Spawn, 0});
    item(mjITEM_BUTTON, "Browse", 1, nullptr, "", {Do::Browse, kSpawnPath});
    item(mjITEM_STATIC, "or drop a file", 1, nullptr, " ", {});
    for (size_t i = 0; i < listed.size() && i < 40; ++i)
    {
      item(mjITEM_BUTTON, rowLabel(listed[i].first), 1, nullptr, "", {Do::SpawnListed, static_cast<int>(i)});
    }
    end();

    begin(kWorld, "World");
    item(mjITEM_RADIO, "", 1, &not_chosen_[kWorldPath], fileLabel(world_path_), {Do::Write, kWorldPath});
    item(mjITEM_BUTTON, "Load", 1, nullptr, "", {Do::LoadWorld, 0});
    item(mjITEM_BUTTON, "Unload", 1, nullptr, "", {Do::UnloadWorld, 0});
    item(mjITEM_BUTTON, "Browse", 1, nullptr, "", {Do::Browse, kWorldPath});
    end();

    // Boxes, balls, cylinders, lights and meshes to place: where, how turned, how large and of
    // what colour is written into the four rows - of the one chosen among the entities when it
    // was placed from here, and of the next one otherwise. What was placed is saved as a scene
    // file, and read from one.
    const auto        placed = placed_.find(selected_);
    const bool        of_one = placed != placed_.end() && placed->second.seen;
    const PlacedObject &edited = of_one ? placed->second.object : next_;
    begin(kObjects, "Objects");
    item(mjITEM_BUTTON, "Cube", 1, nullptr, "", {Do::Place, static_cast<int>(PlacedKind::Cube)});
    item(mjITEM_BUTTON, "Sphere", 1, nullptr, "", {Do::Place, static_cast<int>(PlacedKind::Sphere)});
    item(mjITEM_BUTTON, "Cylinder", 1, nullptr, "", {Do::Place, static_cast<int>(PlacedKind::Cylinder)});
    item(mjITEM_BUTTON, "Sun light", 1, nullptr, "", {Do::Place, static_cast<int>(PlacedKind::DirectionalLight)});
    item(mjITEM_BUTTON, "Point light", 1, nullptr, "", {Do::Place, static_cast<int>(PlacedKind::PointLight)});
    item(mjITEM_BUTTON, "Spot light", 1, nullptr, "", {Do::Place, static_cast<int>(PlacedKind::SpotLight)});
    item(mjITEM_STATIC, of_one ? rowLabel("of " + endOf(selected_, 30) + ":") : "of the next one placed:", 1, nullptr, " ", {});
    item(mjITEM_RADIO, "", 1, &not_chosen_[kPosition], rowLabel("at    " + threeText(edited.xyz) + " m"), {Do::Write, kPosition});
    item(mjITEM_RADIO, "", 1, &not_chosen_[kRotation], rowLabel("turn  " + threeText(edited.rpy_deg) + " deg"), {Do::Write, kRotation});
    item(mjITEM_RADIO, "", 1, &not_chosen_[kSize], rowLabel("size  " + threeText(edited.size)), {Do::Write, kSize});
    item(mjITEM_RADIO, "", 1, &not_chosen_[kColour], rowLabel("colour " + threeText(edited.rgb)), {Do::Write, kColour});
    item(mjITEM_RADIO, "", 1, &not_chosen_[kMeshPath], mesh_path_.empty() ? "press to type a mesh or a folder" : rowLabel(endOf(mesh_path_, 36)),
         {Do::Write, kMeshPath});
    item(mjITEM_BUTTON, "Meshes", 1, nullptr, "", {Do::PlaceMeshes, 0});
    item(mjITEM_BUTTON, "Browse", 1, nullptr, "", {Do::Browse, kMeshPath});
    item(mjITEM_RADIO, "", 1, &not_chosen_[kScenePath], scene_path_.empty() ? "press to type a scene file" : rowLabel(scene_path_),
         {Do::Write, kScenePath});
    item(mjITEM_BUTTON, "Save", 1, nullptr, "", {Do::SaveScene, 0});
    item(mjITEM_BUTTON, "Load", 1, nullptr, "", {Do::LoadScene, 0});
    item(mjITEM_BUTTON, "Browse", 1, nullptr, "", {Do::Browse, kScenePath});
    end();

    // The entities, a row each (a radio group of one, which is as wide as the panel: a name is
    // long): the one chosen has a ">" before it; choosing it again lets go of it.
    begin(kEntities, "Entities");
    chosen_.assign(entities_.size(), 0);
    if (entities_.empty())
    {
      item(mjITEM_STATIC, "(no entities)", 1, nullptr, " ", {});
    }
    for (size_t i = 0; i < entities_.size() && i < static_cast<size_t>(mjMAXUIITEM - 4); ++i)
    {
      chosen_[i] = -1;
      item(mjITEM_RADIO, "", 1, &chosen_[i], (entities_[i].name == selected_ ? "> " : "- ") + rowLabel(endOf(entities_[i].name, mjMAXUINAME - 4)),
           {Do::Choose, static_cast<int>(i)});
    }
    item(mjITEM_BUTTON, "Follow", selected_.empty() ? 0 : 1, nullptr, "", {Do::Follow, 0});
    item(mjITEM_BUTTON, "Delete", selected_.empty() ? 0 : 1, nullptr, "", {Do::Delete, 0});
    item(mjITEM_BUTTON, "Copy", of_one ? 1 : 0, nullptr, "", {Do::Copy, 0});
    end();

    // The joints of the one chosen: a slider each, in degrees (metres for a sliding joint).
    // A joint that takes a position can be moved with it; of the others it shows where they are.
    joint_rows_.clear();
    const auto chosen = std::find_if(entities_.begin(), entities_.end(), [this](const Entity &e) { return e.name == selected_; });
    std::vector<std::string> ranges;
    if (chosen != entities_.end())
    {
      const auto        commands = commands_.find(selected_);
      const std::string prefix   = selected_ + "/";
      for (int j = 0; j < model_->njnt && joint_rows_.size() < static_cast<size_t>(mjMAXUIITEM - 2); ++j)
      {
        const int type = model_->jnt_type[j];
        if ((type != mjJNT_HINGE && type != mjJNT_SLIDE) || model_->body_rootid[model_->jnt_bodyid[j]] != chosen->root)
        {
          continue;
        }
        const char *full = mj_id2name(model_, mjOBJ_JOINT, j);
        std::string name = full ? full : "";
        if (name.compare(0, prefix.size(), prefix) != 0)
        {
          continue;  // not a joint of the URDF (a servo's rotor, a drive's own)
        }
        name.erase(0, prefix.size());
        JointRow row;
        row.joint    = name;
        row.qpos_adr = model_->jnt_qposadr[j];
        row.scale    = type == mjJNT_SLIDE ? 1.0 : 180.0 / 3.14159265358979323846;
        if (commands != commands_.end())
        {
          const auto by = commands->second.by_position.find(name);
          row.commanded = by != commands->second.by_position.end() && by->second;
        }
        row.actual = data_->qpos[row.qpos_adr] * row.scale;
        row.value  = row.actual;
        const SliderRange range = sliderRange(type == mjJNT_SLIDE, model_->jnt_limited[j] != 0, model_->jnt_range[2 * j] * row.scale,
                                              model_->jnt_range[2 * j + 1] * row.scale, row.actual);
        char text[64];
        std::snprintf(text, sizeof text, "%.6g %.6g", range.low, range.high);
        ranges.push_back(text);
        joint_rows_.push_back(row);
      }
    }
    begin(kJoints, "Joints  [deg, m]");
    if (chosen == entities_.end())
    {
      item(mjITEM_STATIC, "(choose an entity)", 1, nullptr, " ", {});
    }
    else if (joint_rows_.empty())
    {
      item(mjITEM_STATIC, "(no movable joints)", 1, nullptr, " ", {});
    }
    for (size_t i = 0; i < joint_rows_.size(); ++i)
    {
      item(mjITEM_SLIDERNUM, rowLabel(joint_rows_[i].joint), joint_rows_[i].commanded ? 1 : 0, &joint_rows_[i].value,
           ranges[i], {Do::Joint, static_cast<int>(i)});
    }
    end();

    // What its sensors can show in the picture, a row each: off until asked for, and left on
    // when another entity is chosen.
    sensor_rows_.clear();
    const std::string prefix = selected_ + "/";
    for (const auto &key : offers_)
    {
      if (!selected_.empty() && key.second.compare(0, prefix.size(), prefix) == 0)
      {
        sensor_rows_.push_back({key, wanted_shown_.count(key) ? 1 : 0});
      }
    }
    begin(kSensors, "Sensors");
    if (selected_.empty())
    {
      item(mjITEM_STATIC, "(choose an entity)", 1, nullptr, " ", {});
    }
    else if (sensor_rows_.empty())
    {
      item(mjITEM_STATIC, "(nothing to show)", 1, nullptr, " ", {});
    }
    for (size_t i = 0; i < sensor_rows_.size(); ++i)
    {
      const std::string link = sensor_rows_[i].key.second.substr(prefix.size());
      const std::string &kind = sensor_rows_[i].key.first;
      const std::string  what = kind == "lidar" ? " points" : kind == "gnss" ? " gnss rays" : kind == "camera" ? " image" : kind == "depth" ? " depth points" : " " + kind;
      sensor_rows_[i].row = -1;
      item(mjITEM_RADIO, "", 1, &sensor_rows_[i].row, (sensor_rows_[i].on ? "[x] " : "[  ] ") + rowLabel(endOf(link, mjMAXUINAME - 7 - what.size()) + what),
           {Do::Sensor, static_cast<int>(i)});
    }
    end();

    // What the picture shows besides the shapes, and from where.
    begin(kView, "View");
    item(mjITEM_CHECKINT, "Contacts", 1, &view_[kContacts], "", {Do::View, kContacts});
    item(mjITEM_CHECKINT, "Forces", 1, &view_[kForces], "", {Do::View, kForces});
    item(mjITEM_CHECKINT, "Mass centres", 1, &view_[kMassCentres], "", {Do::View, kMassCentres});
    item(mjITEM_CHECKINT, "Inertia", 1, &view_[kInertia], "", {Do::View, kInertia});
    item(mjITEM_CHECKINT, "Joints", 1, &view_[kJointAxes], "", {Do::View, kJointAxes});
    item(mjITEM_CHECKINT, "Frames", 1, &view_[kFrames], "", {Do::View, kFrames});
    item(mjITEM_CHECKINT, "Transparent", 1, &view_[kTransparent], "", {Do::View, kTransparent});
    item(mjITEM_CHECKINT, "Wireframe", 1, &view_[kWireframe], "", {Do::View, kWireframe});
    item(mjITEM_CHECKINT, "Orthographic", 1, &view_[kOrthographic], "", {Do::View, kOrthographic});
    item(mjITEM_BUTTON, "Top", 1, nullptr, "", {Do::Look, 0});
    item(mjITEM_BUTTON, "Front", 1, nullptr, "", {Do::Look, 1});
    item(mjITEM_BUTTON, "Side", 1, nullptr, "", {Do::Look, 2});
    item(mjITEM_BUTTON, "Free", 1, nullptr, "", {Do::Look, 5});
    item(mjITEM_BUTTON, "Camera <", 1, nullptr, "", {Do::Look, 3});
    item(mjITEM_BUTTON, "Camera >", 1, nullptr, "", {Do::Look, 4});
    end();

    // What of the simulation can be changed while it runs (the node's parameters), and of the window.
    grid_on_ = grid_ ? 1 : 0;
    char step[48];
    std::snprintf(step, sizeof step, "physics %.0f Hz (%.4g ms)", 1.0 / model_->opt.timestep, model_->opt.timestep * 1e3);
    begin(kSettings, "Settings");
    item(mjITEM_SLIDERNUM, "speed x", 1, &speed_, "0.1 10", {Do::Setting, 0});
    item(mjITEM_SLIDERINT, "solver iter.", 1, &iterations_, "0 200", {Do::Setting, 1});
    item(mjITEM_SLIDERINT, "max fps", 1, &fps_limit_, "0 240", {Do::Setting, 5});
    item(mjITEM_CHECKINT, "Floor", 1, &floor_on_, "", {Do::Setting, 2});
    item(mjITEM_CHECKINT, "Lights", 1, &lights_on_, "", {Do::Setting, 3});
    item(mjITEM_CHECKINT, "Grid", 1, &grid_on_, "", {Do::Setting, 4});
    item(mjITEM_RADIO, "", 1, &not_chosen_[kPhysics], step, {Do::Write, kPhysics});
    end();

    mjui_resize(&ui_, &context_);
    mjr_addAux(ui_.auxid, ui_.width, ui_.maxheight, ui_.spacing.samples, &context_);
    ui_.scroll = std::max(0, std::min(scroll, ui_.maxheight - 1));
    int width = 0, height = 0;
    glfwGetFramebufferSize(window_, &width, &height);
    layout(width, height);
    mjui_update(-1, -1, &ui_, &ui_state_, &context_);
    panel_stale_  = false;
    followed_at_  = -1.0;
  }

  static mjuiDef def(int type, const std::string &name, int state, void *data, const std::string &other)
  {
    mjuiDef d{};
    d.type  = type;
    d.state = state;
    d.pdata = data;
    std::snprintf(d.name, sizeof d.name, "%s", name.c_str());
    std::snprintf(d.other, sizeof d.other, "%s", other.c_str());
    d.otherint = type == mjITEM_STATIC ? 1 : 0;  // a static text: its lines
    return d;
  }

  // The button of a file's path: pressed, the path is written with the keys. (The panel's own
  // text field holds 39 characters, and a path is longer.)
  static std::string fileLabel(const std::string &path)
  {
    return path.empty() ? "press to type or paste a path" : rowLabel(path);
  }

  // A text as a row of the panel takes it: no longer than the panel's limit (38 characters for
  // an element of a group; one more and MuJoCo ends the program), nothing but plain characters.
  static std::string rowLabel(const std::string &text)
  {
    std::string label = endOf(text, mjMAXUINAME - 2);
    for (char &c : label)
    {
      c = static_cast<unsigned char>(c) < 32 || static_cast<unsigned char>(c) > 126 ? '?' : c;
    }
    return label.empty() ? "?" : label;
  }

  // A key while a path is being written.
  void writingKey(int key, int mods)
  {
    if (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER || key == GLFW_KEY_ESCAPE)
    {
      written(key != GLFW_KEY_ESCAPE);
    }
    else if (key == GLFW_KEY_BACKSPACE && !writing_->empty())
    {
      do
      {
        writing_->pop_back();
      } while (!writing_->empty() && (static_cast<unsigned char>(writing_->back()) & 0xC0) == 0x80);  // a whole character
      if (!writing_->empty() && (static_cast<unsigned char>(writing_->back()) & 0xC0) == 0xC0)
      {
        writing_->pop_back();
      }
    }
    else if (key == GLFW_KEY_U && (mods & GLFW_MOD_CONTROL))
    {
      writing_->clear();
    }
    else if (key == GLFW_KEY_V && (mods & GLFW_MOD_CONTROL))
    {
      if (const char *pasted = glfwGetClipboardString(window_))
      {
        for (const char *c = pasted; *c; ++c)
        {
          if (static_cast<unsigned char>(*c) >= 32)
          {
            writing_->push_back(*c);
          }
        }
      }
    }
  }

  // The writing is over: kept (Enter, a press elsewhere) or as it was before (Esc). Numbers
  // that were written are taken by the object they are of.
  void written(bool kept)
  {
    if (!kept)
    {
      *writing_ = before_;
    }
    else if (writing_what_ == kPhysics)
    {
      takeRate();
    }
    else if (writing_what_ >= kPosition)
    {
      takeNumbers();
    }
    writing_     = nullptr;
    panel_stale_ = true;
  }

  void writingCharacter(unsigned int code)
  {
    if (!writing_ || code < 32 || code == 127)
    {
      return;
    }
    if (code < 0x80)
    {
      writing_->push_back(static_cast<char>(code));
    }
    else if (code < 0x800)
    {
      writing_->push_back(static_cast<char>(0xC0 | (code >> 6)));
      writing_->push_back(static_cast<char>(0x80 | (code & 0x3F)));
    }
    else if (code < 0x10000)
    {
      writing_->push_back(static_cast<char>(0xE0 | (code >> 12)));
      writing_->push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
      writing_->push_back(static_cast<char>(0x80 | (code & 0x3F)));
    }
  }

  // The window's parts: all of it, the panel at its left, and the picture in what is left.
  void layout(int width, int height)
  {
    const int panel   = panel_ && !panel_stale_ ? std::min(ui_.width, width / 2) : 0;
    ui_state_.nrect   = 3;
    ui_state_.rect[0] = {0, 0, width, height};
    ui_state_.rect[1] = {0, 0, panel, height};
    ui_state_.rect[2] = {panel, 0, width - panel, height};
  }

  // ---- the panel: on the window's thread ------------------------------------------------------

  // The sliders show where the joints are, ten times a second, but for one that is held.
  void slidersFollow()
  {
    const double now = glfwGetTime();
    if (joint_rows_.empty() || now - followed_at_ < 0.1)
    {
      return;
    }
    followed_at_ = now;
    bool moved   = false;
    for (size_t i = 0; i < joint_rows_.size(); ++i)
    {
      const bool held = ui_state_.dragrect == ui_.rectid && ui_.mousesect == kJoints + 1 && ui_.mouseitem == static_cast<int>(i);
      if (!held && joint_rows_[i].value != joint_rows_[i].actual)
      {
        joint_rows_[i].value = joint_rows_[i].actual;
        moved                = true;
      }
    }
    if (moved)
    {
      mjui_update(kJoints, -1, &ui_, &ui_state_, &context_);
    }
  }

  // An item of the panel was pressed, moved or changed.
  void onItem(const mjuiItem *changed)
  {
    if (!changed || changed->sectionid < 0 || changed->sectionid >= kSections ||
        changed->itemid < 0 || static_cast<size_t>(changed->itemid) >= actions_[changed->sectionid].size())
    {
      return;
    }
    const Action action = actions_[changed->sectionid][static_cast<size_t>(changed->itemid)];
    switch (action.what)
    {
      case Do::PlayPause: playPause(); break;
      case Do::Step: step(); break;
      case Do::Reset: reset(); break;
      case Do::Write:
        writing_what_ = action.index;
        if (action.index == kPhysics)
        {
          char rate[32];
          std::snprintf(rate, sizeof rate, "%.6g", physics_rate_);
          numbers_ = rate;
          writing_ = &numbers_;
        }
        else if (action.index >= kPosition)
        {
          const auto          placed = placed_.find(selected_);
          const PlacedObject &edited = placed != placed_.end() && placed->second.seen ? placed->second.object : next_;
          numbers_ = threeText(action.index == kPosition   ? edited.xyz
                               : action.index == kRotation ? edited.rpy_deg
                               : action.index == kSize     ? edited.size
                                                           : edited.rgb);
          writing_ = &numbers_;
        }
        else
        {
          writing_ = pathWritten(action.index);
        }
        before_      = *writing_;
        panel_stale_ = true;  // the row is not left lit
        break;
      case Do::Browse: browse(action.index); break;
      case Do::Place: place(static_cast<PlacedKind>(action.index)); break;
      case Do::PlaceMeshes: placeMeshes(mesh_path_); break;
      case Do::SaveScene: saveScene(); break;
      case Do::LoadScene: loadScene(); break;
      case Do::Setting: setting(action.index); break;
      case Do::Spawn: give(spawn_path_); break;
      case Do::SpawnListed:
      {
        std::string uri;
        {
          std::lock_guard<std::mutex> own(own_lock_);
          uri = static_cast<size_t>(action.index) < spawnables_.size() ? spawnables_[static_cast<size_t>(action.index)].second : "";
        }
        spawn(uri);
        break;
      }
      case Do::LoadWorld: loadWorld(world_path_); break;
      case Do::UnloadWorld:
        call(unload_client_, std::make_shared<UnloadWorld::Request>(), "unload the world",
             [](const UnloadWorld::Response &r) { return r.result; });
        break;
      case Do::Choose:
        if (static_cast<size_t>(action.index) < entities_.size())
        {
          const std::string &name = entities_[static_cast<size_t>(action.index)].name;
          selected_               = name == selected_ ? "" : name;
          panel_stale_            = true;
        }
        break;
      case Do::Follow:
      {
        const auto it = std::find_if(entities_.begin(), entities_.end(), [this](const Entity &e) { return e.name == selected_; });
        if (it != entities_.end())
        {
          follow(*it);
        }
        break;
      }
      case Do::Delete: deleteChosen(); break;
      case Do::Copy: copyChosen(); break;
      case Do::View: viewChanged(); break;
      case Do::Look:
        if (action.index < 3)
        {
          look(action.index);
        }
        else if (action.index == 5)
        {
          free();
        }
        else
        {
          nextCamera(action.index == 3 ? -1 : 1);
        }
        break;
      case Do::Joint:
        if (static_cast<size_t>(action.index) < joint_rows_.size())
        {
          command(joint_rows_[static_cast<size_t>(action.index)]);
        }
        break;
      case Do::Sensor:
        if (static_cast<size_t>(action.index) < sensor_rows_.size())
        {
          const SensorRow &row = sensor_rows_[static_cast<size_t>(action.index)];
          if (!row.on)
          {
            wanted_shown_.insert(row.key);
          }
          else
          {
            wanted_shown_.erase(row.key);
          }
          panel_stale_ = true;
        }
        break;
      default: break;
    }
  }

  void deleteChosen()
  {
    if (!selected_.empty())
    {
      auto request    = std::make_shared<DeleteEntity::Request>();
      request->entity = selected_;
      call(delete_client_, request, "delete " + selected_, [](const DeleteEntity::Response &r) { return r.result; });
    }
  }

  // One more of the object chosen (one placed from the panel), a metre along x from it.
  void copyChosen()
  {
    const auto placed = placed_.find(selected_);
    if (placed == placed_.end() || !placed->second.seen)
    {
      notice("what was placed from the panel can be copied: choose one");
      return;
    }
    PlacedObject object = placed->second.object;
    object.xyz[0] += 1.0;
    const std::string name = placedName(object.kind);
    placed_[name]          = {object, false};
    spawnPlaced(name, object);
  }

  // The checks of the View section, as the picture is drawn.
  void viewChanged()
  {
    option_.flags[mjVIS_CONTACTPOINT] = view_[kContacts] ? 1 : 0;
    option_.flags[mjVIS_CONTACTFORCE] = view_[kForces] ? 1 : 0;
    option_.flags[mjVIS_COM]          = view_[kMassCentres] ? 1 : 0;
    option_.flags[mjVIS_INERTIA]      = view_[kInertia] ? 1 : 0;
    option_.flags[mjVIS_JOINT]        = view_[kJointAxes] ? 1 : 0;
    option_.flags[mjVIS_TRANSPARENT]  = view_[kTransparent] ? 1 : 0;
    option_.frame                     = view_[kFrames] ? mjFRAME_BODY : mjFRAME_NONE;
    camera_.orthographic              = view_[kOrthographic] ? 1 : 0;
  }

  // ---- objects placed from the panel ------------------------------------------------------------

  void spawnPlaced(const std::string &name, const PlacedObject &object)
  {
    auto request                              = std::make_shared<SpawnEntity::Request>();
    request->name                             = name;
    if (object.kind == PlacedKind::Mesh)
    {
      request->entity_resource.uri = object.mesh_path;  // a mesh file is a fixed object to the simulator
    }
    else
    {
      request->entity_resource.resource_string = placedUrdf(name, object);
    }
    setPose(request->initial_pose.pose, object);
    call(spawn_client_, request, "place " + name, [](const SpawnEntity::Response &r) { return r.result; });
  }

  static void setPose(geometry_msgs::msg::Pose &pose, const PlacedObject &object)
  {
    const std::array<double, 4> q = quatOfRpy(object.rpy_deg);
    pose.position.x    = object.xyz[0];
    pose.position.y    = object.xyz[1];
    pose.position.z    = object.xyz[2];
    pose.orientation.w = q[0];
    pose.orientation.x = q[1];
    pose.orientation.y = q[2];
    pose.orientation.z = q[3];
  }

  // A name no entity has: "Cube_0", "Cube_1", ... (the Unity simulator's names).
  std::string placedName(PlacedKind kind) const
  {
    for (int n = 0;; ++n)
    {
      const std::string name = placedKindName(kind) + "_" + std::to_string(n);
      if (!placed_.count(name) && std::none_of(entities_.begin(), entities_.end(), [&name](const Entity &e) { return e.name == name; }))
      {
        return name;
      }
    }
  }

  // One more object, with what the three rows say of the next one.
  void place(PlacedKind kind)
  {
    PlacedObject object = next_;
    object.kind         = kind;
    object              = tidied(object);
    const std::string name = placedName(kind);
    placed_[name]          = {object, false};
    spawnPlaced(name, object);
  }

  // The meshes of a file or a folder, all where the rows say the next object goes (the Unity
  // simulator's "load a folder of meshes").
  void placeMeshes(const std::string &given)
  {
    const std::string              path  = pathOf(given);
    const std::vector<std::string> files = meshFilesOf(path);
    if (files.empty())
    {
      notice(path.empty() ? "no mesh or folder given" : "no .stl or .obj: " + endOf(path, 60));
      return;
    }
    for (const std::string &file : files)
    {
      PlacedObject object = next_;
      object.kind         = PlacedKind::Mesh;
      object.mesh_path    = file;
      object              = tidied(object);
      const std::string name = placedName(object.kind);
      placed_[name]          = {object, false};
      spawnPlaced(name, object);
    }
    notice("placed " + std::to_string(files.size()) + (files.size() == 1 ? " mesh of " : " meshes of ") + endOf(path, 50));
  }

  // The rate of the physics was written: the node's parameter is set (the model is compiled again).
  void takeRate()
  {
    char        *end  = nullptr;
    const double rate = std::strtod(numbers_.c_str(), &end);
    if (end == numbers_.c_str())
    {
      notice("a number is wanted: the steps a second, or 0 for what the world file says");
      return;
    }
    try
    {
      const auto result = node_->set_parameter(rclcpp::Parameter("physics_rate", rate));
      if (!result.successful)
      {
        notice("the rate was not taken: " + result.reason);
      }
    }
    catch (const std::exception &e)
    {
      notice(std::string("the rate was not taken: ") + e.what());
    }
  }

  std::string *pathWritten(int which)
  {
    return which == kSpawnPath ? &spawn_path_ : which == kWorldPath ? &world_path_ : which == kScenePath ? &scene_path_ : &mesh_path_;
  }

  // Three numbers were written into one of the rows.
  void takeNumbers()
  {
    std::array<double, 3> numbers{};
    if (!threeNumbers(numbers_, numbers))
    {
      notice("three numbers are wanted, as in 1 0 0.5");
      return;
    }
    const auto    placed = placed_.find(selected_);
    const bool    of_one = placed != placed_.end() && placed->second.seen;
    PlacedObject &object = of_one ? placed->second.object : next_;
    const bool shaped = !isLight(object.kind) && object.kind != PlacedKind::Mesh;
    if (of_one && ((writing_what_ == kSize && !shaped) || (writing_what_ == kColour && object.kind == PlacedKind::Mesh)))
    {
      notice(writing_what_ == kSize ? "a light or a mesh has no size to set" : "a mesh keeps the colour of its file");
      return;
    }
    (writing_what_ == kPosition ? object.xyz : writing_what_ == kRotation ? object.rpy_deg : writing_what_ == kSize ? object.size : object.rgb) =
        numbers;
    object = tidied(object);
    if (!of_one)
    {
      return;
    }
    const std::string name = placed->first;
    if (writing_what_ == kSize || writing_what_ == kColour)
    {
      // Another size or colour is another shape: the object is taken away and put back.
      placed->second.seen = false;
      auto request        = std::make_shared<DeleteEntity::Request>();
      request->entity     = name;
      if (delete_client_->service_is_ready())
      {
        const PlacedObject again = object;
        delete_client_->async_send_request(request, [this, name, again](rclcpp::Client<DeleteEntity>::SharedFuture) { spawnPlaced(name, again); });
      }
    }
    else
    {
      auto request      = std::make_shared<SetEntityState::Request>();
      request->entity   = name;
      request->set_pose = true;
      setPose(request->state.pose, object);
      call(move_client_, request, "move " + name, [](const SetEntityState::Response &r) { return r.result; });
    }
  }

  // What was placed from here, as a scene file.
  void saveScene()
  {
    const std::string path = pathOf(scene_path_);
    if (path.empty())
    {
      notice("no scene file given");
      return;
    }
    std::vector<PlacedObject> objects;
    for (const auto &placed : placed_)
    {
      if (placed.second.seen)
      {
        objects.push_back(placed.second.object);
      }
    }
    std::ofstream file(path);
    file << sceneJson(objects);
    file.close();
    notice(file ? "saved " + std::to_string(objects.size()) + " objects to " + endOf(path, 60) : "could not write " + endOf(path, 60));
  }

  // The boxes, balls, cylinders, lights and meshes of a scene file, placed beside what is there
  // (the Unity simulator's Load). What else the file has - objects that move, meshes that are
  // scaled or in the ROS axes - is the World's to load.
  void loadScene()
  {
    const std::string path = pathOf(scene_path_);
    std::ifstream     file(path);
    std::stringstream text;
    text << file.rdbuf();
    mujoco_sim::scene::Scene scene;
    std::string              error;
    if (path.empty() || !file || !mujoco_sim::scene::parseSceneJson(text.str(), scene, error))
    {
      notice(path.empty() ? "no scene file given" : !file ? "could not read " + endOf(path, 60) : error);
      return;
    }
    int taken = 0, left = 0;
    for (const auto &object : scene.objects)
    {
      using mujoco_sim::scene::Shape;
      const bool at_its_middle = object.offset[0] == 0.0 && object.offset[1] == 0.0 && object.offset[2] == 0.0;
      const bool plain_mesh    = object.shape == Shape::Mesh && object.mesh_y_up && !object.mesh_path.empty() &&
                                 object.mesh_scale == std::array<double, 3>{1.0, 1.0, 1.0};
      if (!object.waypoints.empty() || !at_its_middle || object.shape == Shape::Capsule || (object.shape == Shape::Mesh && !plain_mesh))
      {
        ++left;
        continue;
      }
      PlacedObject made;
      made.kind = object.shape == Shape::Box         ? PlacedKind::Cube
                  : object.shape == Shape::Ellipsoid ? PlacedKind::Sphere
                  : object.shape == Shape::Cylinder  ? PlacedKind::Cylinder
                  : object.shape == Shape::Mesh      ? PlacedKind::Mesh
                  : object.light == "directional"    ? PlacedKind::DirectionalLight
                  : object.light == "spot"           ? PlacedKind::SpotLight
                                                     : PlacedKind::PointLight;
      made.mesh_path = object.mesh_path;
      if (object.coloured || object.shape == Shape::Light)
      {
        made.rgb = {object.rgba[0], object.rgba[1], object.rgba[2]};
      }
      made.xyz     = object.pose.xyz;
      made.rpy_deg = rpyOfQuat(object.pose.quat);
      made.size    = object.shape == Shape::Box         ? object.size
                     : object.shape == Shape::Ellipsoid ? std::array<double, 3>{2.0 * object.size[0], 2.0 * object.size[1], 2.0 * object.size[2]}
                                                        : std::array<double, 3>{2.0 * object.size[0], 2.0 * object.size[0], object.size[1]};
      made         = tidied(made);
      const std::string name = placedName(made.kind);
      placed_[name]          = {made, false};
      spawnPlaced(name, made);
      ++taken;
    }
    notice("placed " + std::to_string(taken) + " objects of " + endOf(path, 40) +
           (left ? "; " + std::to_string(left) + " left out (moving ones, scaled meshes: World > Load takes those)" : ""));
  }

  // ---- settings ------------------------------------------------------------------------------

  // The node's parameters as the panel shows them. Read on the window's thread before it takes
  // the simulation's lock: a parameter being set holds the parameters and waits for that lock.
  void settingsNow()
  {
    try
    {
      speed_      = node_->get_parameter("realtime_factor").as_double();
      iterations_ = static_cast<int>(node_->get_parameter("solver_iterations").as_int());
      floor_on_   = node_->get_parameter("ground").as_bool() ? 1 : 0;
      lights_on_  = node_->get_parameter("lights").as_bool() ? 1 : 0;
      physics_rate_ = node_->get_parameter("physics_rate").as_double();
    }
    catch (const std::exception &)
    {
    }
    fps_limit_ = fps_wanted_;
  }

  // A setting was changed in the panel: the node's parameter is set, as by any other client.
  void setting(int which)
  {
    try
    {
      switch (which)
      {
        case 0: node_->set_parameter(rclcpp::Parameter("realtime_factor", static_cast<double>(speed_))); break;
        case 1: node_->set_parameter(rclcpp::Parameter("solver_iterations", iterations_)); break;
        case 2: node_->set_parameter(rclcpp::Parameter("ground", floor_on_ != 0)); break;
        case 3: node_->set_parameter(rclcpp::Parameter("lights", lights_on_ != 0)); break;
        case 4: grid_ = grid_on_ != 0; break;
        case 5: node_->set_parameter(rclcpp::Parameter("gui_fps", fps_limit_)); break;
        default: break;
      }
    }
    catch (const std::exception &e)
    {
      notice(std::string("the setting was not taken: ") + e.what());
    }
  }

  // No more frames a second than gui_fps asks for (0: as the display asks for them), and how
  // many there were in the last second.
  void pace()
  {
    const int wanted = fps_wanted_;
    if (wanted != fps_)
    {
      fps_ = wanted;
      glfwSwapInterval(fps_ > 0 ? 0 : 1);
    }
    double now = glfwGetTime();
    if (fps_ > 0)
    {
      const double next = frame_at_ + 1.0 / fps_;
      if (now < next)
      {
        std::this_thread::sleep_for(std::chrono::duration<double>(next - now));
        now = glfwGetTime();
      }
      frame_at_ = now;
    }
    ++counted_;
    if (now - counted_at_ >= 1.0)
    {
      frames_per_second_ = static_cast<int>(std::lround(counted_ / (now - counted_at_)));
      counted_at_        = now;
      counted_           = 0;
    }
  }

  // ---- a file chosen with the desktop's dialog ----------------------------------------------------

  static bool onPath(const std::string &program)
  {
    const char *path = std::getenv("PATH");
    std::stringstream dirs(path ? path : "");
    std::string       dir;
    while (std::getline(dirs, dir, ':'))
    {
      if (!dir.empty() && ::access((dir + "/" + program).c_str(), X_OK) == 0)
      {
        return true;
      }
    }
    return false;
  }

  // The desktop's file dialog (zenity or kdialog, whichever is there) for one of the paths
  // (for the meshes: a folder); it runs beside the window, and what it gives is taken when it is done.
  void browse(int which)
  {
    if (chosen_file_)
    {
      notice("a file dialog is open already");
      return;
    }
    const bool        save = which == kScenePath;
    const bool        folder = which == kMeshPath;
    const std::string title  = which == kSpawnPath   ? "A URDF or a mesh to spawn"
                               : which == kWorldPath ? "A world to load"
                               : which == kScenePath ? "A scene file"
                                                     : "A folder of meshes";
    std::string       command;
    if (onPath("zenity"))
    {
      command = "zenity --file-selection --title='" + title + "'" + (save ? " --save" : "") + (folder ? " --directory" : "") + " 2>/dev/null";
    }
    else if (onPath("kdialog"))
    {
      command = std::string("kdialog --title '") + title + "' " + (save ? "--getsavefilename" : folder ? "--getexistingdirectory" : "--getopenfilename") +
                " . 2>/dev/null";
    }
    else
    {
      notice("no file dialog here (zenity or kdialog): type, paste or drop the path");
      return;
    }
    chosen_file_  = std::make_shared<Chosen>();
    chosen_which_ = which;
    std::thread([command, chosen = chosen_file_]() {
      std::string path;
      if (FILE *pipe = popen(command.c_str(), "r"))
      {
        char buffer[4096];
        while (std::fgets(buffer, sizeof buffer, pipe))
        {
          path += buffer;
        }
        pclose(pipe);
      }
      while (!path.empty() && (path.back() == '\n' || path.back() == '\r'))
      {
        path.pop_back();
      }
      std::lock_guard<std::mutex> lock(chosen->lock);
      chosen->path = path;
      chosen->done = true;
    }).detach();
  }

  void takeChosen()
  {
    if (!chosen_file_)
    {
      return;
    }
    std::string path;
    {
      std::lock_guard<std::mutex> lock(chosen_file_->lock);
      if (!chosen_file_->done)
      {
        return;
      }
      path = chosen_file_->path;
    }
    chosen_file_.reset();
    if (!path.empty())
    {
      *pathWritten(chosen_which_) = path;
      panel_stale_ = true;
    }
  }

  // A picture into a part of the window: every pixel of it a point in its colour, all in one
  // go. (Two other ways were tried with Mesa's D3D12 driver: MuJoCo's own mjr_drawPixels
  // showed nothing, and a texture on a rectangle showed the picture but left letters of the
  // panel's text - which that driver draws from a texture of its own - replaced by others.)
  void drawPicture(const Preview &preview, const mjrRect &at)
  {
#ifdef MUJOCO_SIM_GUI_HAVE_GL
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glUseProgram(0);
    glViewport(at.left, at.bottom, at.width, at.height);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0.0, at.width, 0.0, at.height, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glActiveTexture(GL_TEXTURE1);
    glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDisable(GL_FOG);
    glDisable(GL_MULTISAMPLE);
    glDisable(GL_POINT_SMOOTH);
    glPointSize(1.0f);
    glBegin(GL_POINTS);  // the picture's first row is its bottom one
    const unsigned char *pixel = preview.rgb.data();
    for (int y = 0; y < preview.height; ++y)
    {
      for (int x = 0; x < preview.width; ++x, pixel += 3)
      {
        glColor3ub(pixel[0], pixel[1], pixel[2]);
        glVertex2f(x + 0.5f, y + 0.5f);
      }
    }
    glEnd();
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glPopAttrib();
#else
    mjr_rectangle(at, 0.1f, 0.1f, 0.1f, 1.0f);
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, at, "built without OpenGL: no picture", nullptr, &context_);
    (void)preview;
#endif
  }

  // The cameras' pictures that were asked for, one above the other at the picture's right.
  void drawPreviews(const mjrRect &picture)
  {
    int bottom = picture.bottom + 8;
    for (const Preview &preview : previews_)
    {
      if (bottom + preview.height > picture.bottom + picture.height || preview.width > picture.width)
      {
        break;
      }
      const mjrRect at = {picture.left + picture.width - preview.width - 8, bottom, preview.width, preview.height};
      drawPicture(preview, at);
      mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, at, endOf(preview.label, 40).c_str(), nullptr, &context_);
      bottom += preview.height + 8;
    }
  }

  // A slider was moved: the joint is told where to go, on the robot's command topic.
  void command(const JointRow &row)
  {
    std::string topic;
    {
      std::lock_guard<std::mutex> lock(*lock_);
      const auto                  commands = commands_.find(selected_);
      topic                                = commands == commands_.end() ? "" : commands->second.topic;
    }
    if (topic.empty() || !row.commanded)
    {
      return;
    }
    auto &publisher = command_publishers_[topic];
    if (!publisher)
    {
      publisher = node_->create_publisher<sensor_msgs::msg::JointState>(topic, 10);
    }
    sensor_msgs::msg::JointState message;
    message.name.push_back(row.joint);
    message.position.push_back(row.value / row.scale);
    publisher->publish(message);
  }

  // A file given to the window: spawned or loaded, by what it is.
  void give(const std::string &given)
  {
    std::error_code failed;
    if (std::filesystem::is_directory(pathOf(given), failed))
    {
      mesh_path_   = pathOf(given);
      panel_stale_ = true;
      placeMeshes(mesh_path_);
      return;
    }
    switch (fileKind(given))
    {
      case FileKind::Entity: spawn(given); break;
      case FileKind::World: loadWorld(given); break;
      default: notice(given.empty() ? "no file given" : "neither a URDF or a mesh (.urdf, .stl, .obj) nor a world (.json, .sdf, .world): " + endOf(given, 60)); break;
    }
  }

  void takeDropped()
  {
    for (const std::string &path : dropped_)
    {
      give(path);
    }
    dropped_.clear();
  }

  static std::string pathOf(const std::string &given)
  {
    std::string path = given.rfind("file://", 0) == 0 ? given.substr(7) : given;
    while (!path.empty() && (path.back() == ' ' || path.back() == '\n'))
    {
      path.pop_back();
    }
    std::error_code   failed;
    const std::string absolute = std::filesystem::absolute(path, failed).string();
    return failed || path.empty() ? path : absolute;
  }

  // A robot or an object from a file: named after the file and put at the first free metre
  // along x, as the service is asked to by any other client.
  void spawn(const std::string &given)
  {
    const std::string path = pathOf(given);
    if (path.empty())
    {
      notice("no file given");
      return;
    }
    std::vector<std::string> taken;
    for (const Entity &e : entities_)
    {
      taken.push_back(e.name);
    }
    const std::array<double, 2> at = freeSpot(places_);
    auto request                   = std::make_shared<SpawnEntity::Request>();
    request->name                  = entityName(path, taken);
    request->allow_renaming        = true;
    request->entity_resource.uri   = path;
    request->initial_pose.pose.position.x    = at[0];
    request->initial_pose.pose.position.y    = at[1];
    request->initial_pose.pose.orientation.w = 1.0;
    places_.push_back(at);  // until it is in the model: the next of several dropped at once goes beside it
    call(spawn_client_, request, "spawn " + request->name, [](const SpawnEntity::Response &r) { return r.result; });
  }

  void loadWorld(const std::string &given)
  {
    const std::string path = pathOf(given);
    if (path.empty())
    {
      notice("no file given");
      return;
    }
    auto request                = std::make_shared<LoadWorld::Request>();
    request->world_resource.uri = "file://" + path;
    call(load_client_, request, "load " + endOf(path, 50), [](const LoadWorld::Response &r) { return r.result; });
  }

  // A request to one of the node's services whose outcome the user is told of.
  template <typename Client, typename Request, typename ResultOf>
  void call(const std::shared_ptr<Client> &client, const std::shared_ptr<Request> &request, const std::string &what, ResultOf result_of)
  {
    if (!client->service_is_ready())
    {
      notice(what + ": the service is not there");
      return;
    }
    client->async_send_request(request, [this, what, result_of](typename Client::SharedFuture answer) {
      const auto result = result_of(*answer.get());
      notice(result.result == simulation_interfaces::msg::Result::RESULT_OK ? what + ": done" : what + ": " + result.error_message);
    });
  }

  // What can be spawned by name (/get_spawnables), asked for when the panel opens.
  void askSpawnables()
  {
    if (!spawnables_client_->service_is_ready())
    {
      return;
    }
    spawnables_client_->async_send_request(std::make_shared<GetSpawnables::Request>(),
                                           [this](rclcpp::Client<GetSpawnables>::SharedFuture answer) {
                                             std::vector<std::pair<std::string, std::string>> found;
                                             for (const auto &spawnable : answer.get()->spawnables)
                                             {
                                               const std::string &uri   = spawnable.entity_resource.uri;
                                               const size_t       slash = uri.rfind('/');
                                               found.emplace_back(slash == std::string::npos ? uri : uri.substr(slash + 1), uri);
                                             }
                                             std::lock_guard<std::mutex> own(own_lock_);
                                             if (found != spawnables_)
                                             {
                                               spawnables_  = found;
                                               panel_stale_ = true;
                                             }
                                           });
  }

  // A line for the user at the top of the picture, for a few seconds (and in the log).
  void notice(const std::string &text)
  {
    RCLCPP_INFO(node_->get_logger(), "gui: %s", text.c_str());
    std::lock_guard<std::mutex> own(own_lock_);
    notice_    = text;
    notice_at_ = -1.0;  // from the next frame
  }

  std::string noticeNow()
  {
    std::lock_guard<std::mutex> own(own_lock_);
    if (notice_.empty())
    {
      return "";
    }
    const double now = glfwGetTime();
    if (notice_at_ < 0.0)
    {
      notice_at_ = now;
    }
    if (now - notice_at_ > 6.0)
    {
      notice_.clear();
    }
    return endOf(notice_, 110);
  }

  void playPause()
  {
    auto request         = std::make_shared<SetSimulationState::Request>();
    request->state.state = state_ == SimulationState::STATE_PLAYING ? SimulationState::STATE_PAUSED : SimulationState::STATE_PLAYING;
    send(state_client_, request);
    state_    = request->state.state;  // until the simulator says so itself, or otherwise
    asked_at_ = glfwGetTime();
  }

  void step()
  {
    if (state_ != SimulationState::STATE_PLAYING)
    {
      auto request   = std::make_shared<StepSimulation::Request>();
      request->steps = 1;
      send(step_client_, request);
    }
  }

  void reset()
  {
    auto request   = std::make_shared<ResetSimulation::Request>();
    request->scope = ResetSimulation::Request::SCOPE_TIME | ResetSimulation::Request::SCOPE_STATE;
    send(reset_client_, request);
  }

  // The mouse and the keys as the panel wants to know them: in the frame's pixels, from the bottom.
  void uiState(int mods)
  {
    int window_width = 1, window_height = 1, width = 1, height = 1;
    glfwGetWindowSize(window_, &window_width, &window_height);
    glfwGetFramebufferSize(window_, &width, &height);
    const double scale = static_cast<double>(width) / std::max(1, window_width);
    const double x = cursor_x_ * scale, y = height - cursor_y_ * scale;
    ui_state_.dx      = x - ui_state_.x;
    ui_state_.dy      = y - ui_state_.y;
    ui_state_.x       = x;
    ui_state_.y       = y;
    ui_state_.left    = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    ui_state_.right   = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    ui_state_.middle  = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
    ui_state_.control = (mods & GLFW_MOD_CONTROL) != 0;
    ui_state_.shift   = (mods & GLFW_MOD_SHIFT) != 0;
    ui_state_.alt     = (mods & GLFW_MOD_ALT) != 0;
    ui_state_.mouserect =
        ui_state_.nrect > 1 ? mjr_findRect(static_cast<int>(std::lround(x)), static_cast<int>(std::lround(y)), ui_state_.nrect - 1, ui_state_.rect + 1) + 1 : 0;
  }

  int modsNow() const
  {
    const auto down = [this](int a, int b) { return glfwGetKey(window_, a) == GLFW_PRESS || glfwGetKey(window_, b) == GLFW_PRESS; };
    return (down(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_RIGHT_CONTROL) ? GLFW_MOD_CONTROL : 0) |
           (down(GLFW_KEY_LEFT_SHIFT, GLFW_KEY_RIGHT_SHIFT) ? GLFW_MOD_SHIFT : 0) | (down(GLFW_KEY_LEFT_ALT, GLFW_KEY_RIGHT_ALT) ? GLFW_MOD_ALT : 0);
  }

  bool panelReady() const { return panel_ && !panel_stale_ && context_version_ >= 0; }

  void onScroll(double x, double y)
  {
    uiState(modsNow());
    if (panelReady() && ui_state_.mouserect == ui_.rectid)
    {
      ui_state_.type = mjEVENT_SCROLL;
      ui_state_.sx   = x;
      ui_state_.sy   = y;
      onItem(mjui_event(&ui_, &ui_state_, &context_));
      return;
    }
    moves_.push_back({mjMOUSE_ZOOM, 0.0, 0.05 * y});  // away from the hand: nearer
  }

  // ---- drawing ---------------------------------------------------------------------------

  // A mark in its own colour wherever it is: half from itself, and no gloss (with all of it
  // from itself the light's share comes on top, and an orange turns yellow).
  static void asItIs(mjvGeom *geom)
  {
    geom->emission  = 0.5f;
    geom->specular  = 0.0f;
    geom->shininess = 0.0f;
  }

  // The points the sensors measured, over the scene that was just drawn: a square for each,
  // facing the eye, all of them in one go. (As shapes of the scene, one call each, five
  // thousand of them took a second a frame with Mesa's D3D12 driver.) MuJoCo leaves its view
  // and its depths in place after drawing, and the squares go by them: what stands in front
  // of a point hides it.
  void drawPoints()
  {
#ifdef MUJOCO_SIM_GUI_HAVE_GL
    if (shown_.empty())
    {
      return;
    }
    const mjvGLCamera &eye = scene_.camera[0];
    const double       f[3] = {eye.forward[0], eye.forward[1], eye.forward[2]}, u[3] = {eye.up[0], eye.up[1], eye.up[2]};
    const double       r[3] = {f[1] * u[2] - f[2] * u[1], f[2] * u[0] - f[0] * u[2], f[0] * u[1] - f[1] * u[0]};
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glPushClientAttrib(GL_CLIENT_ALL_ATTRIB_BITS);  // how pixels are unpacked among them: MuJoCo's text goes by it
    glUseProgram(0);
    glActiveTexture(GL_TEXTURE1);
    glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_LIGHTING);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDisable(GL_FOG);
    glEnable(GL_DEPTH_TEST);
    glBegin(GL_QUADS);
    for (const Shown &point : shown_)
    {
      const double h = 0.5 * point.size;
      glColor3f(point.rgba[0], point.rgba[1], point.rgba[2]);
      for (int corner = 0; corner < 4; ++corner)
      {
        const double a = (corner == 0 || corner == 3) ? -h : h, b = corner < 2 ? -h : h;
        glVertex3d(point.at[0] + a * r[0] + b * u[0], point.at[1] + a * r[1] + b * u[1], point.at[2] + a * r[2] + b * u[2]);
      }
    }
    glEnd();
    glPopClientAttrib();
    glPopAttrib();
#endif
  }

  // What the sensors measured, into the picture: a thin rod for each line (their sizes are of
  // the world, as the things they lie among); and, in a window built without OpenGL's own
  // calls, a small cube for each point.
  void addShown()
  {
#ifndef MUJOCO_SIM_GUI_HAVE_GL
    for (const Shown &point : shown_)
    {
      if (scene_.ngeom >= scene_.maxgeom)
      {
        break;
      }
      const mjtNum size[3] = {0.5 * point.size, 0.5 * point.size, 0.5 * point.size};
      mjvGeom     *geom    = scene_.geoms + scene_.ngeom++;
      mjv_initGeom(geom, mjGEOM_BOX, size, point.at.data(), nullptr, point.rgba.data());
      asItIs(geom);
      geom->category = mjCAT_DECOR;
    }
#endif
    for (const mujoco_sim::OverlayLine &line : shown_lines_)
    {
      if (scene_.ngeom >= scene_.maxgeom)
      {
        break;
      }
      mjvGeom *geom = scene_.geoms + scene_.ngeom++;
      mjv_initGeom(geom, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, line.rgba.data());
      mjv_connector(geom, mjGEOM_CAPSULE, 0.5 * line.width, line.from.data(), line.to.data());
      asItIs(geom);
      geom->category = mjCAT_DECOR;
    }
    shown_lines_.clear();
  }

  // Lines on the ground every metre around where the camera looks (every fifth a little
  // stronger): the floor is one colour, and without them nothing shows how far a robot went.
  void addGrid()
  {
    const int    half = static_cast<int>(std::clamp(std::ceil(camera_.distance * 1.5), 5.0, 40.0));
    const double cx = std::round(camera_.lookat[0]), cy = std::round(camera_.lookat[1]), z = 0.003;
    for (int i = -half; i <= half && scene_.ngeom + 2 <= scene_.maxgeom; ++i)
    {
      for (int along_y = 0; along_y < 2; ++along_y)
      {
        const double at     = (along_y ? cx : cy) + i;
        const bool   strong = static_cast<long long>(std::llround(at)) % 5 == 0;
        const float  rgba[4] = {0.25f, 0.27f, 0.30f, strong ? 0.55f : 0.22f};
        const mjtNum from[3] = {along_y ? at : cx - half, along_y ? cy - half : at, z};
        const mjtNum to[3]   = {along_y ? at : cx + half, along_y ? cy + half : at, z};
        mjvGeom     *line    = scene_.geoms + scene_.ngeom++;
        mjv_initGeom(line, mjGEOM_LINE, nullptr, nullptr, nullptr, rgba);
        mjv_connector(line, mjGEOM_LINE, 1.0, from, to);
      }
    }
  }

  // The view asked for with gui_camera, taken once for each time it is set. A view that was
  // asked for is not left for the first robot (as one moved by hand is not).
  void placeCamera()
  {
    std::vector<double> wanted;
    {
      std::lock_guard<std::mutex> own(own_lock_);
      wanted.swap(camera_wanted_);
    }
    if (wanted.size() != 6)
    {
      return;
    }
    const LookFrom look = lookFrom({wanted[0], wanted[1], wanted[2]}, {wanted[3], wanted[4], wanted[5]});
    free();
    std::copy(look.at.begin(), look.at.end(), camera_.lookat);
    camera_.distance  = look.distance;
    camera_.azimuth   = look.azimuth;
    camera_.elevation = look.elevation;
    camera_moved_     = true;
  }

  // gui_camera as it was given: six numbers are kept for the window's thread, none is
  // nothing to do, anything else is refused.
  bool setCamera(const std::vector<double> &given)
  {
    if (!given.empty() && given.size() != 6)
    {
      return false;
    }
    std::lock_guard<std::mutex> own(own_lock_);
    camera_wanted_ = given;
    return true;
  }

  // The frame just drawn, the bottom row first, written to a file: PNG (quickly packed for a
  // recording, where there are many) or, without libpng, PPM.
  bool writeFrame(const std::string &path, const mjrRect &viewport, bool quickly)
  {
    std::vector<unsigned char> rgb(static_cast<size_t>(3) * viewport.width * viewport.height);
    mjr_readPixels(rgb.data(), nullptr, viewport, &context_);
#ifdef MUJOCO_SIM_GUI_HAVE_PNG
    png_image image{};
    image.version = PNG_IMAGE_VERSION;
    image.width   = static_cast<png_uint_32>(viewport.width);
    image.height  = static_cast<png_uint_32>(viewport.height);
    image.format  = PNG_FORMAT_RGB;
    image.flags   = quickly ? PNG_IMAGE_FLAG_FAST : 0;
    return png_image_write_to_file(&image, path.c_str(), 0, rgb.data(), -3 * viewport.width, nullptr) != 0;
#else
    (void)quickly;
    if (FILE *file = std::fopen(path.c_str(), "wb"))
    {
      std::fprintf(file, "P6\n%d %d\n255\n", viewport.width, viewport.height);
      for (int row = viewport.height - 1; row >= 0; --row)
      {
        std::fwrite(rgb.data() + static_cast<size_t>(3) * viewport.width * row, 1, static_cast<size_t>(3) * viewport.width, file);
      }
      return std::fclose(file) == 0;
    }
    return false;
#endif
  }

  // The recording (gui_record_dir): the frame just drawn is kept when the simulated time has
  // gone on by 1 / gui_record_fps since the last one kept. The window does not draw at an
  // even rate, least of all against the simulated time, so the list beside the frames says
  // how long each one stood; it is written as the frames come, and holds whatever happens.
  void record(const mjrRect &viewport, double time)
  {
    std::string dir;
    {
      std::lock_guard<std::mutex> own(own_lock_);
      dir = record_dir_;
    }
    if (dir != recording_to_)
    {
      endRecording();
      if (dir.empty())
      {
        return;
      }
      std::error_code failed;
      std::filesystem::create_directories(dir, failed);
      record_list_ = std::fopen((std::filesystem::path(dir) / "frames.ffconcat").string().c_str(), "w");
      if (!record_list_)
      {
        RCLCPP_WARN(node_->get_logger(), "gui: no recording, %s cannot be written to", dir.c_str());
        std::lock_guard<std::mutex> own(own_lock_);
        record_dir_.clear();
        return;
      }
      std::fputs("ffconcat version 1.0\n", record_list_);
      recording_to_ = dir;
      recorded_     = 0;
      RCLCPP_INFO(node_->get_logger(), "gui: recording to %s", dir.c_str());
    }
    if (recording_to_.empty())
    {
      return;
    }
    const double period = 1.0 / std::clamp(record_fps_.load(), 1.0, 240.0);
    // The time went back (a reset): the recording goes on from here.
    if (recorded_ > 0 && time < recorded_at_)
    {
      recorded_at_ = time - period;
    }
    if (recorded_ > 0 && time - recorded_at_ < period - 1e-9)
    {
      return;
    }
    char name[32];
#ifdef MUJOCO_SIM_GUI_HAVE_PNG
    std::snprintf(name, sizeof name, "frame_%06d.png", recorded_);
#else
    std::snprintf(name, sizeof name, "frame_%06d.ppm", recorded_);
#endif
    if (!writeFrame((std::filesystem::path(recording_to_) / name).string(), viewport, true))
    {
      RCLCPP_WARN(node_->get_logger(), "gui: the recording stops, %s could not be written", name);
      {
        std::lock_guard<std::mutex> own(own_lock_);
        record_dir_.clear();
      }
      endRecording();
      return;
    }
    if (recorded_ > 0)
    {
      std::fprintf(record_list_, "duration %.6f\n", time - recorded_at_);
    }
    std::fprintf(record_list_, "file %s\n", name);
    std::fflush(record_list_);
    recorded_at_ = time;
    ++recorded_;
  }

  void endRecording()
  {
    if (recording_to_.empty())
    {
      return;
    }
    // The last frame stands for one period (ffmpeg's concat wants a duration for each).
    std::fprintf(record_list_, "duration %.6f\n", 1.0 / std::clamp(record_fps_.load(), 1.0, 240.0));
    std::fclose(record_list_);
    record_list_ = nullptr;
    RCLCPP_INFO(node_->get_logger(), "gui: %d frames recorded to %s (frames.ffconcat lists them)", recorded_, recording_to_.c_str());
    recording_to_.clear();
  }

  // The frame just drawn saved as it is seen, if one was asked for.
  void savePicture(const mjrRect &viewport)
  {
    std::string path;
    {
      std::lock_guard<std::mutex> own(own_lock_);
      path.swap(picture_path_);
    }
    if (path.empty())
    {
      return;
    }
    const bool saved = writeFrame(path, viewport, false);
    std::error_code   ignored;
    const std::string full = std::filesystem::absolute(path, ignored).string();
    if (saved)
    {
      RCLCPP_INFO(node_->get_logger(), "gui: picture saved to %s", full.c_str());
    }
    else
    {
      RCLCPP_WARN(node_->get_logger(), "gui: the picture could not be written to %s", full.c_str());
    }
  }

  // ---- what is pressed and moved (on the window's thread, from glfwPollEvents) -------------

  void onKey(int key, int action, int mods)
  {
    if (action == GLFW_RELEASE)
    {
      return;
    }
    // A path is being written: the keys are its letters.
    if (writing_)
    {
      writingKey(key, mods);
      return;
    }
    if (action == GLFW_REPEAT && key != GLFW_KEY_RIGHT)
    {
      return;
    }
    switch (key)
    {
      case GLFW_KEY_SPACE: playPause(); break;
      case GLFW_KEY_RIGHT: step(); break;
      case GLFW_KEY_R:
        if (mods & GLFW_MOD_CONTROL)
        {
          reset();
        }
        break;
      case GLFW_KEY_E:
        panel_wanted_ = !panel_wanted_;
        try
        {
          node_->set_parameter(rclcpp::Parameter("gui_panel", panel_wanted_.load()));
        }
        catch (const std::exception &)
        {
        }
        break;
      case GLFW_KEY_TAB:
        if (!entities_.empty())
        {
          auto it = std::find_if(entities_.begin(), entities_.end(), [this](const Entity &e) { return e.name == followed_; });
          follow(it == entities_.end() || ++it == entities_.end() ? entities_.front() : *it);
        }
        break;
      case GLFW_KEY_ESCAPE: free(); break;
      case GLFW_KEY_LEFT_BRACKET: nextCamera(-1); break;
      case GLFW_KEY_RIGHT_BRACKET: nextCamera(1); break;
      case GLFW_KEY_DELETE: deleteChosen(); break;
      case GLFW_KEY_D:
        if (mods & GLFW_MOD_CONTROL)
        {
          copyChosen();
        }
        break;
      case GLFW_KEY_F: see_all_ = true; break;
      case GLFW_KEY_C:
        collision_shapes_ = !collision_shapes_;
        hidden_stale_     = true;
        break;
      case GLFW_KEY_G: grid_ = !grid_; break;
      case GLFW_KEY_P:
      {
        std::lock_guard<std::mutex> own(own_lock_);
        picture_path_ = pictureName(static_cast<long long>(std::time(nullptr)), ++pictures_,
#ifdef MUJOCO_SIM_GUI_HAVE_PNG
                                    "png"
#else
                                    "ppm"
#endif
        );
        break;
      }
      case GLFW_KEY_H: help_ = !help_; break;
      default: break;
    }
  }

  void onButton(int button, int action, int mods)
  {
    if (writing_ && action == GLFW_PRESS)
    {
      written(true);  // a press anywhere ends the writing, as Enter does
    }
    uiState(mods);
    const bool to_panel = panelReady() && (action == GLFW_PRESS ? ui_state_.mouserect == ui_.rectid : ui_state_.dragrect == ui_.rectid);
    if (to_panel)
    {
      const int which = button == GLFW_MOUSE_BUTTON_LEFT ? mjBUTTON_LEFT : button == GLFW_MOUSE_BUTTON_RIGHT ? mjBUTTON_RIGHT : mjBUTTON_MIDDLE;
      if (action == GLFW_PRESS)
      {
        const double now      = glfwGetTime();
        ui_state_.doubleclick = which == ui_state_.button && now - ui_state_.buttontime < 0.25;
        ui_state_.type        = mjEVENT_PRESS;
        ui_state_.button      = which;
        ui_state_.buttontime  = now;
        ui_state_.dragrect    = ui_.rectid;
        ui_state_.dragbutton  = which;
      }
      else
      {
        ui_state_.type = mjEVENT_RELEASE;
      }
      onItem(mjui_event(&ui_, &ui_state_, &context_));
      if (action != GLFW_PRESS)
      {
        ui_state_.dragrect = ui_state_.dragbutton = 0;
      }
      return;
    }
    if (action != GLFW_PRESS)
    {
      ui_state_.dragrect = ui_state_.dragbutton = 0;
    }
    // With Ctrl a body is pulled at; with Shift an object placed from the panel is moved.
    if (action == GLFW_PRESS && (mods & (GLFW_MOD_CONTROL | GLFW_MOD_SHIFT)) && button != GLFW_MOUSE_BUTTON_MIDDLE)
    {
      held_           = Held::Ask;
      held_with_ctrl_ = (mods & GLFW_MOD_CONTROL) != 0;
      held_button_    = button;
      held_moves_.clear();
      return;
    }
    if (action == GLFW_RELEASE && held_ != Held::None && button == held_button_)
    {
      let_go_ = true;
      return;
    }
    // A click in the picture (the button let go where it went down) chooses what is there.
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE && std::hypot(cursor_x_ - press_x_, cursor_y_ - press_y_) < 3.0 &&
        glfwGetTime() - last_press_ < 0.4)
    {
      pick_ = true;
    }

    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS)
    {
      const double now = glfwGetTime();
      if (now - last_press_ < 0.3 && std::hypot(cursor_x_ - press_x_, cursor_y_ - press_y_) < 5.0)
      {
        select_ = true;
      }
      last_press_ = now;
      press_x_    = cursor_x_;
      press_y_    = cursor_y_;
    }
  }

  void onCursor(double x, double y)
  {
    const double dx = x - cursor_x_, dy = y - cursor_y_;
    cursor_x_ = x;
    cursor_y_ = y;
    uiState(modsNow());
    if (panelReady() && ui_state_.dragrect == ui_.rectid)
    {
      ui_state_.type = mjEVENT_MOVE;
      onItem(mjui_event(&ui_, &ui_state_, &context_));
      return;  // a slider is held, not the view
    }
    int window_width = 1, window_height = 1;
    glfwGetWindowSize(window_, &window_width, &window_height);
    const double scale = 1.0 / std::max(1, window_height);
    const bool   shift = glfwGetKey(window_, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window_, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
    if (held_ != Held::None)
    {
      held_moves_.push_back({dx * scale, dy * scale, shift});
      return;
    }
    if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS)
    {
      moves_.push_back({mjMOUSE_ROTATE_V, dx * scale, dy * scale});
    }
    else if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS)
    {
      moves_.push_back({shift ? mjMOUSE_MOVE_V : mjMOUSE_MOVE_H, dx * scale, dy * scale});
    }
    else if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS)
    {
      moves_.push_back({mjMOUSE_ZOOM, 0.0, dy * scale});
    }
  }

  // A request to one of the node's services; what comes back is the node's to log.
  template <typename Client, typename Request>
  void send(const std::shared_ptr<Client> &client, const std::shared_ptr<Request> &request)
  {
    if (client->service_is_ready())
    {
      client->async_send_request(request, [](typename Client::SharedFuture) {});
    }
  }

  rclcpp::Node *node_{nullptr};
  std::mutex   *lock_{nullptr};
  rclcpp::Client<SetSimulationState>::SharedPtr                     state_client_;
  rclcpp::Client<GetSimulationState>::SharedPtr                     get_client_;
  rclcpp::Client<ResetSimulation>::SharedPtr                        reset_client_;
  rclcpp::Client<StepSimulation>::SharedPtr                         step_client_;
  rclcpp::Client<SpawnEntity>::SharedPtr                            spawn_client_;
  rclcpp::Client<DeleteEntity>::SharedPtr                           delete_client_;
  rclcpp::Client<LoadWorld>::SharedPtr                              load_client_;
  rclcpp::Client<UnloadWorld>::SharedPtr                            unload_client_;
  rclcpp::Client<GetSpawnables>::SharedPtr                          spawnables_client_;
  rclcpp::Client<SetEntityState>::SharedPtr                         move_client_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_;
  std::thread       thread_;
  std::atomic<bool> quit_{false}, wanted_{false};
  std::atomic<bool> panel_wanted_{false};  // gui_panel, and the key E
  std::atomic<int>  fps_wanted_{0};        // gui_fps
  std::atomic<bool> panel_stale_{true};    // the panel is to be made anew
  std::atomic<int>  state_{-1};  // SimulationState of the last answer, -1 before the first
  int               width_{1280}, height_{720};
  std::mutex          own_lock_;       // of picture_path_, camera_wanted_, record_dir_, spawnables_ and notice_
  std::vector<std::pair<std::string, std::string>> spawnables_;  // what /get_spawnables lists: a name, and the uri
  std::string notice_;          // the last thing the user was told
  double      notice_at_{0.0};  // and when (the window's clock)
  std::string         picture_path_;   // where the next frame is to be saved
  std::vector<double> camera_wanted_;  // gui_camera, until the window has taken it
  std::string         record_dir_;     // gui_record_dir
  std::atomic<double> record_fps_{30.0};

  // Under the simulation's lock.
  mjModel *model_{nullptr};
  mjData  *data_{nullptr};
  std::vector<mujoco_sim::BodyOwner> owners_;
  long long model_version_{0};
  mujoco_sim::Overlay            *overlay_{nullptr};
  std::map<std::string, Commands> commands_;  // by robot

  // The window's thread alone.
  GLFWwindow *window_{nullptr};
  mjvCamera   camera_;
  mjvOption   option_;
  mjvScene    scene_;
  mjrContext  context_;
  bool        camera_set_{false}, camera_moved_{false};
  long long   context_version_{-1};
  std::vector<char>   hidden_;    // for each geom: not drawn
  std::vector<Entity> entities_;  // by name
  std::string         followed_;  // the entity the camera follows, "" for none
  std::vector<Move>   moves_;
  enum ViewCheck
  {
    kContacts = 0,
    kForces,
    kMassCentres,
    kInertia,
    kJointAxes,
    kFrames,
    kTransparent,
    kWireframe,
    kOrthographic,
    kViewChecks,
  };
  int                   view_[kViewChecks]{};  // the checks of the View section
  std::string           camera_name_;          // the robot's camera the view is through, "" for the window's own
  mjvPerturb            pert_{};               // the pull of the mouse at a body (read by the simulation before a step)
  mjvPerturb            object_pert_{};        // the same arithmetic, for an object moved along the ground
  Held                  held_{Held::None};
  bool                  held_with_ctrl_{false}, let_go_{false}, pick_{false}, object_moved_{false};
  int                   held_button_{0};
  std::vector<HeldMove> held_moves_;
  std::string           moving_;               // the object that is moved
  mjtNum                object_from_[3]{};     // where the drag began, and where the object was then
  std::array<double, 3> object_at_{};
  std::shared_ptr<std::atomic<bool>> move_pending_{std::make_shared<std::atomic<bool>>(false)};
  bool   select_{false}, see_all_{false}, hidden_stale_{false};
  bool   collision_shapes_{false}, grid_{true}, help_{false};
  double cursor_x_{0.0}, cursor_y_{0.0}, press_x_{0.0}, press_y_{0.0}, last_press_{-1.0}, opened_at_{0.0}, asked_at_{-1.0};
  int    pictures_{0};
  Pace   pace_;
  std::string recording_to_;          // the directory of the recording that runs, "" for none
  FILE       *record_list_{nullptr};  // its frames.ffconcat
  int         recorded_{0};           // frames kept
  double      recorded_at_{0.0};      // the simulated time of the last one

  // The panel (the window's thread alone).
  mjUI      ui_;
  mjuiState ui_state_;
  bool      panel_{false};
  std::string  spawn_path_, world_path_, scene_path_, mesh_path_;  // the files written into the panel
  double       physics_rate_{0.0};  // the node's physics_rate (0: the world file's step)
  std::string  numbers_;                  // an object's place, turn or size while it is written
  std::string *writing_{nullptr};         // the one of them that is being written, with the keys
  int          writing_what_{kSpawnPath}; // which (Written)
  std::string  before_;                   // and what it was (Esc)
  std::map<std::string, Placed> placed_;  // the objects placed from the panel, by name
  PlacedObject                  next_;    // where, how turned and how large the next one is
  std::vector<Preview>          previews_;      // the cameras' pictures of this frame
  std::shared_ptr<Chosen>       chosen_file_;   // the file dialog that is open, if one is
  int                           chosen_which_{kSpawnPath};
  mjtNum speed_{1.0};                     // the settings as the panel shows them
  int    iterations_{0}, floor_on_{1}, lights_on_{1}, grid_on_{1}, fps_limit_{0};
  int    fps_{0};                         // the limit the window keeps now
  double frame_at_{0.0}, counted_at_{0.0};
  int    counted_{0}, frames_per_second_{0};
  std::string                        selected_;  // the entity chosen in the panel, "" for none
  std::vector<int>                   chosen_;    // the rows of the entities: 0 for the one chosen, -1 for the others
  int                                not_chosen_[kWritten]{-1, -1, -1, -1, -1, -1, -1, -1, -1};  // the rows that are written into, never lit
  std::vector<JointRow>              joint_rows_;
  std::vector<SensorRow>             sensor_rows_;
  std::vector<Action>                actions_[kSections];  // what each item of a section does
  std::set<mujoco_sim::Overlay::Key> offers_;        // what the sensors can show
  std::set<mujoco_sim::Overlay::Key> wanted_shown_;  // and what of it is shown
  std::vector<Shown>                 shown_;         // the points of this frame
  std::vector<mujoco_sim::OverlayLine> shown_lines_; // and its lines
  std::vector<std::array<double, 2>> places_;        // where the entities are (x, y)
  std::vector<std::string>           dropped_;       // files dropped on the window
  double                             followed_at_{-1.0};
  std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr> command_publishers_;
};

}  // namespace mujoco_ros2_sim_gui

PLUGINLIB_EXPORT_CLASS(mujoco_ros2_sim_gui::GuiExtension, mujoco_sim::Extension)
