// The extension "gui" of mujoco_sim_node: a window on the simulation.
//
// What is in it, and no more: the world and the robots as the cameras see them, from a
// camera moved with the mouse; a grid on the ground; one line of status at the foot; a
// handful of keys (H lists them). No panels. The simulation does not wait for the window:
// the window takes the simulation's lock only to gather what it draws.
//
// Parameters (the window is not shown unless asked for):
//   gui          true: the window is open. It can be set while the node runs; closing the
//                window sets it to false and leaves the simulation going.
//   gui_width, gui_height   the window's size when it opens [pixels]
//   gui_picture  set to a path while the node runs: the next frame is saved there (PNG)
//   gui_camera   where the view starts: [eye x, y, z, looked-at x, y, z] in the world [m].
//                Empty (the default): the origin from 6 m, and the first robot brought into
//                the picture. It can be set while the node runs.
//   gui_record_dir, gui_record_fps   a directory set while the window is open: the frames
//                are saved there as frame_000000.png ..., one for every 1 / gui_record_fps
//                of simulated time at the most (default 30), with frames.ffconcat that tells
//                how long each stood (ffmpeg -f concat -i frames.ffconcat ...). "" stops.
//
// Play, pause, step and reset go through the node's own services, as any other client's do,
// and the state on the status line is what /get_simulation_state says (asked five times a
// second: an extension is not told of it, and it cannot be told from the time alone - one
// step by hand moves the time as well).
#include <GLFW/glfw3.h>

#include <mujoco/mujoco.h>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include <simulation_interfaces/srv/get_simulation_state.hpp>
#include <simulation_interfaces/srv/reset_simulation.hpp>
#include <simulation_interfaces/srv/set_simulation_state.hpp>
#include <simulation_interfaces/srv/step_simulation.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef MUJOCO_SIM_GUI_HAVE_PNG
#include <png.h>
#endif

#include "mujoco_ros2_sim_core/extension.hpp"
#include "mujoco_ros2_sim_gui/view.hpp"

namespace mujoco_ros2_sim_gui
{

using mujoco_sim::Simulation;
using simulation_interfaces::msg::SimulationState;
using simulation_interfaces::srv::GetSimulationState;
using simulation_interfaces::srv::ResetSimulation;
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
  void modelCompiled(const Simulation &simulation) override
  {
    model_  = simulation.model;
    data_   = simulation.data;
    owners_ = simulation.body_owners ? *simulation.body_owners : std::vector<mujoco_sim::BodyOwner>();
    ++model_version_;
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
    glfwSetWindowUserPointer(window_, this);
    glfwSetKeyCallback(window_, [](GLFWwindow *w, int key, int, int action, int mods) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->onKey(key, action, mods);
    });
    glfwSetMouseButtonCallback(window_, [](GLFWwindow *w, int button, int action, int) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->onButton(button, action);
    });
    glfwSetCursorPosCallback(window_, [](GLFWwindow *w, double x, double y) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->onCursor(x, y);
    });
    glfwSetScrollCallback(window_, [](GLFWwindow *w, double, double y) {
      static_cast<GuiExtension *>(glfwGetWindowUserPointer(w))->moves_.push_back({mjMOUSE_ZOOM, 0.0, 0.05 * y});  // away from the hand: nearer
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
    for (int g = 0; g < mjNGROUP; ++g)
    {
      option_.geomgroup[g] = 1;  // which shapes are drawn is said by hidden_, as for the cameras
    }
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&context_);
    context_version_ = -1;
    opened_at_       = glfwGetTime();
    pace_            = Pace();
    return true;
  }

  void close()
  {
    endRecording();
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
    const mjrRect viewport = {0, 0, width, height};
    double        time     = 0.0;
    bool          drawn    = false;
    {
      std::lock_guard<std::mutex> lock(*lock_);
      if (model_ && data_)
      {
        if (context_version_ != model_version_)
        {
          modelChanged();
        }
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
        if (select_)
        {
          select(static_cast<double>(width) / height);
        }
        if (see_all_)
        {
          seeAll();
        }
        mjv_updateScene(model_, data_, &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
        leaveOutHidden();
        lightForTheEye();
        time  = data_->time;
        drawn = true;
      }
      moves_.clear();
      select_ = see_all_ = false;
    }
    if (!drawn)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      return;
    }
    if (grid_)
    {
      addGrid();
    }
    mjr_render(viewport, &scene_, &context_);
    pace_.frame(glfwGetTime(), time);
    askState();
    const int         state  = state_;
    const std::string status = statusLine(state == SimulationState::STATE_PLAYING    ? "playing"
                                          : state == SimulationState::STATE_PAUSED   ? "paused"
                                          : state == SimulationState::STATE_STOPPED  ? "stopped"
                                          : state == SimulationState::STATE_NO_WORLD ? "no world"
                                                                                     : "",
                                          time, pace_.factor(), followed_, collision_shapes_);
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport, status.c_str(), nullptr, &context_);
    if (help_)
    {
      const auto help = helpText();
      mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, help.first.c_str(), help.second.c_str(), &context_);
    }
    else if (glfwGetTime() - opened_at_ < 8.0)
    {
      mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMRIGHT, viewport, "H: keys", nullptr, &context_);
    }
    savePicture(viewport);
    record(viewport, time);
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
    mjv_makeScene(model_, &scene_, 20000);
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
    context_version_ = model_version_;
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
    camera_.type        = mjCAMERA_FREE;  // looking where it last looked
    camera_.trackbodyid = -1;
    followed_.clear();
  }

  // The robot under the cursor is followed.
  void select(double aspect)
  {
    int window_width = 1, window_height = 1;
    glfwGetWindowSize(window_, &window_width, &window_height);
    mjtNum    point[3];
    int       geom = -1, flex = -1, skin = -1;
    const int body = mjv_select(model_, data_, &option_, aspect, cursor_x_ / std::max(1, window_width),
                                1.0 - cursor_y_ / std::max(1, window_height), &scene_, point, &geom, &flex, &skin);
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

  // ---- drawing ---------------------------------------------------------------------------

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
    if (action == GLFW_RELEASE || (action == GLFW_REPEAT && key != GLFW_KEY_RIGHT))
    {
      return;
    }
    switch (key)
    {
      case GLFW_KEY_SPACE:
      {
        auto request         = std::make_shared<SetSimulationState::Request>();
        request->state.state = state_ == SimulationState::STATE_PLAYING ? SimulationState::STATE_PAUSED : SimulationState::STATE_PLAYING;
        send(state_client_, request);
        state_    = request->state.state;  // until the simulator says so itself, or otherwise
        asked_at_ = glfwGetTime();
        break;
      }
      case GLFW_KEY_RIGHT:
        if (state_ != SimulationState::STATE_PLAYING)
        {
          auto request   = std::make_shared<StepSimulation::Request>();
          request->steps = 1;
          send(step_client_, request);
        }
        break;
      case GLFW_KEY_R:
        if (mods & GLFW_MOD_CONTROL)
        {
          auto request   = std::make_shared<ResetSimulation::Request>();
          request->scope = ResetSimulation::Request::SCOPE_TIME | ResetSimulation::Request::SCOPE_STATE;
          send(reset_client_, request);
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

  void onButton(int button, int action)
  {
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
    int window_width = 1, window_height = 1;
    glfwGetWindowSize(window_, &window_width, &window_height);
    const double scale = 1.0 / std::max(1, window_height);
    const bool   shift = glfwGetKey(window_, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window_, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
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
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_;
  std::thread       thread_;
  std::atomic<bool> quit_{false}, wanted_{false};
  std::atomic<int>  state_{-1};  // SimulationState of the last answer, -1 before the first
  int               width_{1280}, height_{720};
  std::mutex          own_lock_;       // of picture_path_, camera_wanted_ and record_dir_
  std::string         picture_path_;   // where the next frame is to be saved
  std::vector<double> camera_wanted_;  // gui_camera, until the window has taken it
  std::string         record_dir_;     // gui_record_dir
  std::atomic<double> record_fps_{30.0};

  // Under the simulation's lock.
  mjModel *model_{nullptr};
  mjData  *data_{nullptr};
  std::vector<mujoco_sim::BodyOwner> owners_;
  long long model_version_{0};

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
  bool   select_{false}, see_all_{false}, hidden_stale_{false};
  bool   collision_shapes_{false}, grid_{true}, help_{false};
  double cursor_x_{0.0}, cursor_y_{0.0}, press_x_{0.0}, press_y_{0.0}, last_press_{-1.0}, opened_at_{0.0}, asked_at_{-1.0};
  int    pictures_{0};
  Pace   pace_;
  std::string recording_to_;          // the directory of the recording that runs, "" for none
  FILE       *record_list_{nullptr};  // its frames.ffconcat
  int         recorded_{0};           // frames kept
  double      recorded_at_{0.0};      // the simulated time of the last one
};

}  // namespace mujoco_ros2_sim_gui

PLUGINLIB_EXPORT_CLASS(mujoco_ros2_sim_gui::GuiExtension, mujoco_sim::Extension)
