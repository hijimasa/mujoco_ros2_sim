// The sensors as an extension of mujoco_sim: LiDAR, IMU, contact sensor and the cameras of
// each robot's URDF, on the topics the Unity simulator has them on.
#include <mujoco_ros2_sim_core/extension.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>

#include <cmath>
#include <map>
#include <memory>
#include <random>

#include "camera_renderer.hpp"
#include "gnss_guide.hpp"
#include "mujoco_ros2_sim_sensors/sensors.hpp"

namespace mujoco_ros2_sim_sensors
{
using namespace mujoco_sim;

struct Lidar
{
  LidarSpec                                                    spec;
  int                                                          body{-1};
  int                                                          every{1};  // steps between scans
  std::vector<mjtNum>                                          directions, distances;
  std::vector<int>                                             geoms;
  std::mt19937                                                 random;
  std::string                                                  shown;  // its name in the overlay: "<robot>/<link>"
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr    publisher;
};

struct Imu
{
  ImuSpec                                             spec;
  int                                                 quat_adr{-1}, gyro_adr{-1}, acc_adr{-1};
  int                                                 every{1};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher;
};

// A contact sensor (<sensor type="contact">): what touches the link's own collision shapes,
// other entities and the world only. As the Unity simulator's ContactSensor: the number of
// times something began to touch (never set back), whether anything touches or has touched
// since the last message, and the force and torque of what touches now, on the link, about
// its origin and in its frame.
// The Unity simulator's physics goes in steps of 0.02 s and this one's in steps of 1 ms, in
// which a hard contact chatters (apart for a step or two, together again). So, to see what
// the Unity simulator sees: a touch is over when it has been gone for a whole such step
// (contact_sensor_window), and the force is the mean over the last whole one.
struct ContactSensor
{
  ContactSpec                                                         spec;
  int                                                                 body{-1};
  int                                                                 every{1};
  std::map<std::string, double>                                       touching;  // the other sides by name: when last seen
  double                                                              sum_force[3]{0.0, 0.0, 0.0}, sum_torque[3]{0.0, 0.0, 0.0};
  int                                                                 summed{0};
  int                                                                 count{0};
  bool                                                                touched_since_sample{false};
  double                                                              force[3]{0.0, 0.0, 0.0}, torque[3]{0.0, 0.0, 0.0};  // world frame, the mean of the last window
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr                  count_publisher;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr                   state_publisher;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr     wrench_publisher;
};

// A colour camera (<sensor type="camera">): the picture, raw or as JPEG, and its geometry.
struct Camera
{
  CameraSpec                                                       spec;
  int                                                              id{-1};  // the camera's number in the model
  int                                                              every{1};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr            image_publisher;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr  jpeg_publisher;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr       info_publisher;
  FisheyeMap                                                       fisheye;  // of a wide angle camera
  // The depth: its rays' directions in the camera's frame (right, up; ahead is 1), one for
  // each pixel of the coarser picture the rays are cast at.
  int                                                              ray_width{0}, ray_height{0};
  std::vector<float>                                               ray_right, ray_up;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr            depth_publisher;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr       depth_info_publisher;
  std::string                                                      shown;  // "<robot>/<link>": what a window knows it by
};

struct Robot
{
  std::string                root_link;
  int                        root_body{-1};
  std::vector<int>           geoms, geom_groups;  // the robot's own shapes and the groups they are in
  std::vector<Lidar>         lidars;
  std::vector<Imu>           imus;
  std::vector<ContactSensor> contacts;
  std::vector<Camera>        cameras;
};

class SensorsExtension : public Extension
{
public:
  void configure(rclcpp::Node &node, std::mutex &simulation_lock) override
  {
    node_            = &node;
    seed_            = static_cast<uint32_t>(node.get_parameter("seed").as_int());
    contact_window_  = std::max(0.0, node.declare_parameter<double>("contact_sensor_window", contact_window_));
    depth_ray_scale_ = std::min(1.0, std::max(0.05, node.declare_parameter<double>("depth_ray_scale", depth_ray_scale_)));
    gnss_guide_->configure(node, simulation_lock);
  }

  std::vector<std::string> sensorTypes() const override
  {
    std::vector<std::string>       types = sensors::sensorTypes();
    const std::vector<std::string> more  = gnss_guide_->sensorTypes();
    types.insert(types.end(), more.begin(), more.end());
    return types;
  }

  void modelAdditions(const std::string &robot_name, const std::string &urdf_xml,
                      std::map<std::string, std::string> &link_children, std::string &sensors) override
  {
    sensors::modelAdditions(sensors::parseUrdf(urdf_xml), robot_name, link_children, sensors);
  }

  void robotAdded(const RobotModel &robot, const std::string &urdf_xml) override
  {
    gnss_guide_->robotAdded(robot, urdf_xml);
    const sensors::Parsed parsed = sensors::parseUrdf(urdf_xml);
    for (const std::string &warning : parsed.warnings)
    {
      RCLCPP_WARN(node_->get_logger(), "spawn '%s': %s", robot.name.c_str(), warning.c_str());
    }
    if (parsed.lidars.empty() && parsed.imus.empty() && parsed.contacts.empty() && parsed.cameras.empty())
    {
      return;
    }
    const std::string &name = robot.name;
    Robot             &mine = robots_[name];
    mine.root_link          = robot.root_link;
    uint32_t sensor_index = 0;
    for (const auto &spec : parsed.lidars)
    {
      Lidar lidar;
      lidar.spec = spec;
      lidar.random.seed(seed_ + static_cast<uint32_t>(std::hash<std::string>()(name + "/" + spec.link)) + sensor_index++);
      lidar.publisher = node_->create_publisher<sensor_msgs::msg::LaserScan>(robot.topic_namespace + "/" + name + "/" + spec.link + "/scan", 10);
      mine.lidars.push_back(std::move(lidar));
    }
    for (const auto &spec : parsed.contacts)
    {
      ContactSensor     sensor;
      const std::string base = robot.topic_namespace + "/" + name + "/" + spec.link;
      sensor.spec            = spec;
      sensor.count_publisher = node_->create_publisher<std_msgs::msg::Int32>(base + "/contact_count", 10);
      if (spec.publish_state)
      {
        sensor.state_publisher = node_->create_publisher<std_msgs::msg::Bool>(base + "/contact", 10);
      }
      if (spec.publish_wrench)
      {
        sensor.wrench_publisher = node_->create_publisher<geometry_msgs::msg::WrenchStamped>(base + "/contact/wrench", 10);
      }
      RCLCPP_INFO(node_->get_logger(), "spawn '%s': contact sensor on %s at %.1f Hz%s%s", name.c_str(), spec.link.c_str(), spec.rate_hz,
                  spec.publish_state ? ", state" : "", spec.publish_wrench ? ", wrench" : "");
      mine.contacts.push_back(std::move(sensor));
    }
    for (const auto &spec : parsed.imus)
    {
      Imu imu;
      imu.spec      = spec;
      imu.publisher = node_->create_publisher<sensor_msgs::msg::Imu>(robot.topic_namespace + "/" + name + "/" + spec.link + "/imu", 10);
      mine.imus.push_back(std::move(imu));
    }
    for (const auto &spec : parsed.cameras)
    {
      Camera            camera;
      const std::string base = robot.topic_namespace + "/" + name + "/" + spec.link;
      camera.spec            = spec;
      // The topics are the Unity simulator's: a depth camera's are depth_image_raw and
      // depth_camera_info; an RGB-D camera's are under depth/ and color/.
      if (spec.kind == CameraSpec::Kind::Panorama)
      {
        // The Unity simulator's topics: the picture is a JPEG (sensor_msgs/CompressedImage)
        // on panoramic_image_raw itself.
        camera.fisheye        = makePanoramaMap(spec.width, spec.height);
        camera.info_publisher = node_->create_publisher<sensor_msgs::msg::CameraInfo>(base + "/panoramic_camera_info", 10);
#ifdef MUJOCO_SIM_SENSORS_HAVE_JPEG
        camera.jpeg_publisher = node_->create_publisher<sensor_msgs::msg::CompressedImage>(base + "/panoramic_image_raw", 10);
#else
        camera.image_publisher = node_->create_publisher<sensor_msgs::msg::Image>(base + "/panoramic_image_raw", 10);
        RCLCPP_WARN(node_->get_logger(), "spawn '%s': built without libjpeg, %s/panoramic_image_raw is a raw picture (sensor_msgs/Image)",
                    name.c_str(), base.c_str());
#endif
        RCLCPP_INFO(node_->get_logger(), "spawn '%s': panoramic camera on %s, %d x %d at %.1f Hz, from 6 cube faces of %d x %d",
                    name.c_str(), spec.link.c_str(), spec.width, spec.height, spec.rate_hz, camera.fisheye.face_size,
                    camera.fisheye.face_size);
        mine.cameras.push_back(std::move(camera));
        continue;
      }
      if (spec.kind == CameraSpec::Kind::Fisheye)
      {
        // The Unity simulator's topics, raw pictures only.
        camera.fisheye         = makeFisheyeMap(spec.width, spec.height, spec.viewAngleDegrees() * 3.14159265358979 / 180.0);
        camera.info_publisher  = node_->create_publisher<sensor_msgs::msg::CameraInfo>(base + "/fisheye_camera_info", 10);
        camera.image_publisher = node_->create_publisher<sensor_msgs::msg::Image>(base + "/fisheye_image_raw", 10);
        int faces = 0;
        for (bool used : camera.fisheye.used) { faces += used ? 1 : 0; }
        RCLCPP_INFO(node_->get_logger(),
                    "spawn '%s': wide angle camera on %s, %d x %d at %.1f Hz, equidistant fisheye of %.1f deg, from %d cube "
                    "faces of %d x %d",
                    name.c_str(), spec.link.c_str(), spec.width, spec.height, spec.rate_hz, spec.viewAngleDegrees(), faces,
                    camera.fisheye.face_size, camera.fisheye.face_size);
        mine.cameras.push_back(std::move(camera));
        continue;
      }
      if (spec.kind != CameraSpec::Kind::Color)
      {
        const bool rgbd = spec.kind == CameraSpec::Kind::Rgbd;
        camera.depth_publisher =
            node_->create_publisher<sensor_msgs::msg::Image>(base + (rgbd ? "/depth/image_raw" : "/depth_image_raw"), 10);
        camera.depth_info_publisher =
            node_->create_publisher<sensor_msgs::msg::CameraInfo>(base + (rgbd ? "/depth/camera_info" : "/depth_camera_info"), 10);
        RCLCPP_INFO(node_->get_logger(), "spawn '%s': %s on %s, %d x %d at %.1f Hz, %.1f deg high, depth to %.1f m", name.c_str(),
                    rgbd ? "RGB-D camera" : "depth camera", spec.link.c_str(), spec.width, spec.height, spec.rate_hz,
                    spec.fovyDegrees(), spec.clip_far);
      }
      if (spec.kind == CameraSpec::Kind::Depth)
      {
        mine.cameras.push_back(std::move(camera));
        continue;
      }
      const std::string colour = spec.kind == CameraSpec::Kind::Rgbd ? base + "/color" : base;
      camera.info_publisher    = node_->create_publisher<sensor_msgs::msg::CameraInfo>(colour + "/camera_info", 10);
#ifdef MUJOCO_SIM_SENSORS_HAVE_JPEG
      const bool jpeg = spec.jpeg;
#else
      const bool jpeg = false;
      if (spec.jpeg)
      {
        RCLCPP_WARN(node_->get_logger(), "spawn '%s': built without libjpeg, the camera on %s gives raw pictures", name.c_str(),
                    spec.link.c_str());
      }
#endif
      if (jpeg)
      {
        camera.jpeg_publisher = node_->create_publisher<sensor_msgs::msg::CompressedImage>(colour + "/image_raw/compressed", 10);
      }
      else
      {
        camera.image_publisher = node_->create_publisher<sensor_msgs::msg::Image>(colour + "/image_raw", 10);
      }
      RCLCPP_INFO(node_->get_logger(), "spawn '%s': camera on %s, %d x %d at %.1f Hz, %.1f deg high, %s", name.c_str(),
                  spec.link.c_str(), spec.width, spec.height, spec.rate_hz, spec.fovyDegrees(), jpeg ? "JPEG" : "raw");
      mine.cameras.push_back(std::move(camera));
    }
    RCLCPP_INFO(node_->get_logger(), "spawn '%s': %zu LiDAR, %zu IMU, %zu contact sensors, %zu cameras", name.c_str(),
                mine.lidars.size(), mine.imus.size(), mine.contacts.size(), mine.cameras.size());
  }

  void robotRemoved(const std::string &name) override
  {
    gnss_guide_->robotRemoved(name);
    robots_.erase(name);
  }

  void modelCompiled(const Simulation &simulation) override
  {
    gnss_guide_->modelCompiled(simulation);
    take(simulation);
    for (auto &entry : robots_)
    {
      const std::string &name  = entry.first;
      Robot             &robot = entry.second;
      robot.root_body          = mj_name2id(model_, mjOBJ_BODY, scoped(name, robot.root_link).c_str());
      robotGeoms(model_, robot.root_body, robot.geoms, robot.geom_groups);
      if (robot.root_body < 0)
      {
        continue;  // not in the model for the moment
      }
    for (auto &lidar : robot.lidars)
    {
      lidar.body  = mj_name2id(model_, mjOBJ_BODY, scoped(name, lidar.spec.link).c_str());
      lidar.every = stepsPer(model_, lidar.spec.rate_hz);
      lidar.shown = scoped(name, lidar.spec.link);
      if (overlay_)
      {
        overlay_->offer("lidar", lidar.shown);
      }
    }
    for (auto &camera : robot.cameras)
    {
      camera.id    = mj_name2id(model_, mjOBJ_CAMERA, scoped(name, camera.spec.link).c_str());
      camera.every = stepsPer(model_, camera.spec.rate_hz);
      camera.shown = scoped(name, camera.spec.link);
      if (overlay_)
      {
        // To a window: the picture of a camera that gives one, the points of one that gives depth.
        if (camera.spec.kind != CameraSpec::Kind::Depth)
        {
          overlay_->offer("camera", camera.shown);
        }
        if (camera.spec.kind == CameraSpec::Kind::Depth || camera.spec.kind == CameraSpec::Kind::Rgbd)
        {
          overlay_->offer("depth", camera.shown);
        }
      }
      if (camera.spec.kind == CameraSpec::Kind::Fisheye || camera.spec.kind == CameraSpec::Kind::Panorama)
      {
        CameraRenderer::reserve(model_, camera.fisheye.face_size, camera.fisheye.face_size);
      }
      else
      {
        CameraRenderer::reserve(model_, camera.spec.width, camera.spec.height);
      }
    }
    for (auto &sensor : robot.contacts)
    {
      sensor.body  = mj_name2id(model_, mjOBJ_BODY, scoped(name, sensor.spec.link).c_str());
      sensor.every = stepsPer(model_, sensor.spec.rate_hz);
    }
    for (auto &imu : robot.imus)
    {
      const std::string site = scoped(name, imu.spec.link);
      imu.quat_adr           = model_->sensor_adr[mj_name2id(model_, mjOBJ_SENSOR, (site + "/quat").c_str())];
      imu.gyro_adr           = model_->sensor_adr[mj_name2id(model_, mjOBJ_SENSOR, (site + "/gyro").c_str())];
      imu.acc_adr            = model_->sensor_adr[mj_name2id(model_, mjOBJ_SENSOR, (site + "/acc").c_str())];
      imu.every              = stepsPer(model_, imu.spec.rate_hz);
    }
    }
    // What the cameras leave out: the convex pieces of cut meshes (the mesh itself is shown),
    // and the collision shapes of a link that has <visual> shapes of its own. A <visual> is
    // in the pieces' group and collides with nothing.
    camera_hidden_.assign(static_cast<size_t>(model_->ngeom), 0);
    std::vector<char> has_visual(static_cast<size_t>(model_->nbody), 0);
    const auto        is_visual = [this](int g) {
      return model_->geom_group[g] == kGroupMeshPieces && model_->geom_contype[g] == 0 && model_->geom_conaffinity[g] == 0;
    };
    for (int g = 0; g < model_->ngeom; ++g)
    {
      has_visual[static_cast<size_t>(model_->geom_bodyid[g])] |= is_visual(g) ? 1 : 0;
    }
    for (int g = 0; g < model_->ngeom; ++g)
    {
      const bool visual = is_visual(g);
      camera_hidden_[static_cast<size_t>(g)] =
          !visual && (model_->geom_group[g] == kGroupMeshPieces || has_visual[static_cast<size_t>(model_->geom_bodyid[g])]);
    }
    renderer_.modelChanged();
  }

  void afterStep(const Simulation &simulation) override
  {
    gnss_guide_->afterStep(simulation);
    take(simulation);
    senseContacts();
    const builtin_interfaces::msg::Time stamp = stampOf(data_->time);
    for (auto &entry : robots_)
    {
      Robot &robot = entry.second;
      if (robot.root_body < 0)
      {
        continue;
      }
      for (auto &sensor : robot.contacts)
      {
        if (steps_ % sensor.every != 0)
        {
          continue;
        }
        std_msgs::msg::Int32 count;
        count.data = sensor.count;
        sensor.count_publisher->publish(count);
        if (sensor.state_publisher)
        {
          std_msgs::msg::Bool state;
          state.data = !sensor.touching.empty() || sensor.touched_since_sample;
          sensor.state_publisher->publish(state);
        }
        sensor.touched_since_sample = false;
        if (sensor.wrench_publisher)
        {
          geometry_msgs::msg::WrenchStamped msg;
          mjtNum                            force[3], torque[3];
          const mjtNum                     *R = data_->xmat + 9 * sensor.body;
          mju_mulMatTVec(force, R, sensor.force, 3, 3);  // into the link's frame
          mju_mulMatTVec(torque, R, sensor.torque, 3, 3);
          msg.header.stamp    = stamp;
          msg.header.frame_id = sensor.spec.link;
          msg.wrench.force.x  = force[0];
          msg.wrench.force.y  = force[1];
          msg.wrench.force.z  = force[2];
          msg.wrench.torque.x = torque[0];
          msg.wrench.torque.y = torque[1];
          msg.wrench.torque.z = torque[2];
          sensor.wrench_publisher->publish(msg);
        }
      }
      for (auto &imu : robot.imus)
      {
        if (steps_ % imu.every != 0)
        {
          continue;
        }
        // Angular rate and specific force (+g upwards at rest) in the sensor's frame.
        sensor_msgs::msg::Imu msg;
        msg.header.stamp          = stamp;
        msg.header.frame_id       = imu.spec.link;
        const mjtNum *s           = data_->sensordata;
        msg.orientation.w         = s[imu.quat_adr];
        msg.orientation.x         = s[imu.quat_adr + 1];
        msg.orientation.y         = s[imu.quat_adr + 2];
        msg.orientation.z         = s[imu.quat_adr + 3];
        msg.angular_velocity.x    = s[imu.gyro_adr];
        msg.angular_velocity.y    = s[imu.gyro_adr + 1];
        msg.angular_velocity.z    = s[imu.gyro_adr + 2];
        msg.linear_acceleration.x = s[imu.acc_adr];
        msg.linear_acceleration.y = s[imu.acc_adr + 1];
        msg.linear_acceleration.z = s[imu.acc_adr + 2];
        imu.publisher->publish(msg);
      }
      for (auto &lidar : robot.lidars)
      {
        if (steps_ % lidar.every == 0)
        {
          publishScan(robot, lidar, stamp);
        }
      }
      for (auto &camera : robot.cameras)
      {
        if (steps_ % camera.every == 0)
        {
          if (camera.spec.kind != CameraSpec::Kind::Depth)
          {
            publishCamera(camera, stamp);
          }
          if (camera.spec.kind == CameraSpec::Kind::Depth || camera.spec.kind == CameraSpec::Kind::Rgbd)
          {
            publishDepth(robot, camera, stamp);
          }
        }
      }
    }
  }

private:
  void take(const Simulation &simulation)
  {
    model_        = simulation.model;
    data_         = simulation.data;
    steps_        = simulation.steps;
    overlay_      = simulation.overlay;
    owners_       = simulation.body_owners;
    contact_name_ = simulation.contact_name;
  }

  // A pinhole with square pixels and the vertical field of view the camera was given.
  static sensor_msgs::msg::CameraInfo cameraInfo(const CameraSpec &spec, const std_msgs::msg::Header &header)
  {
    if (spec.kind == CameraSpec::Kind::Panorama)
    {
      // Equal angles across and down: pixels for a radian as the focal lengths, the middle
      // of the picture (straight ahead, level) as the principal point.
      sensor_msgs::msg::CameraInfo info;
      const double fx = spec.width / (2.0 * 3.14159265358979), fy = spec.height / 3.14159265358979;
      info.header           = header;
      info.width            = static_cast<uint32_t>(spec.width);
      info.height           = static_cast<uint32_t>(spec.height);
      info.distortion_model = "equirectangular";
      info.k = {fx, 0.0, 0.5 * spec.width, 0.0, fy, 0.5 * spec.height, 0.0, 0.0, 1.0};
      info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
      info.p = {fx, 0.0, 0.5 * spec.width, 0.0, 0.0, fy, 0.5 * spec.height, 0.0, 0.0, 0.0, 1.0, 0.0};
      return info;
    }
    if (spec.kind == CameraSpec::Kind::Fisheye)
    {
      // An equidistant fisheye lens (Kannala-Brandt without coefficients): a pixel's distance
      // from the middle is the focal length times the angle from the camera's axis, and the
      // view angle reaches from edge to edge.
      const double angle = spec.viewAngleDegrees() * 3.14159265358979 / 180.0;
      const double fx = spec.width / angle, fy = spec.height / angle;
      sensor_msgs::msg::CameraInfo info;
      info.header           = header;
      info.width            = static_cast<uint32_t>(spec.width);
      info.height           = static_cast<uint32_t>(spec.height);
      info.distortion_model = "equidistant";
      info.d.assign(4, 0.0);
      info.k = {fx, 0.0, 0.5 * spec.width, 0.0, fy, 0.5 * spec.height, 0.0, 0.0, 1.0};
      info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
      info.p = {fx, 0.0, 0.5 * spec.width, 0.0, 0.0, fy, 0.5 * spec.height, 0.0, 0.0, 0.0, 1.0, 0.0};
      return info;
    }
    const double focal = 0.5 * spec.height / std::tan(0.5 * spec.fovyDegrees() * 3.14159265358979 / 180.0);
    sensor_msgs::msg::CameraInfo info;
    info.header           = header;
    info.width            = static_cast<uint32_t>(spec.width);
    info.height           = static_cast<uint32_t>(spec.height);
    info.distortion_model = "plumb_bob";
    info.d.assign(5, 0.0);
    info.k = {focal, 0.0, 0.5 * spec.width, 0.0, focal, 0.5 * spec.height, 0.0, 0.0, 1.0};
    info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    info.p = {focal, 0.0, 0.5 * spec.width, 0.0, 0.0, focal, 0.5 * spec.height, 0.0, 0.0, 0.0, 1.0, 0.0};
    return info;
  }

  // The depth picture of a camera, as the Unity simulator makes it: a ray for each pixel of
  // a coarser picture (depth_ray_scale of the size, half by default) against what the LiDARs
  // see, the distance along the camera's axis in metres (32FC1), <clip><far> where nothing
  // is hit within that reach; each pixel of the full picture takes the coarse one it lies in.
  // The robot's own shapes are left out.
  void publishDepth(const Robot &robot, Camera &camera, const builtin_interfaces::msg::Time &stamp)
  {
    const CameraSpec &spec = camera.spec;
    const int rw = std::max(2, static_cast<int>(std::lround(spec.width * depth_ray_scale_)));
    const int rh = std::max(2, static_cast<int>(std::lround(spec.height * depth_ray_scale_)));
    if (camera.ray_width != rw || camera.ray_height != rh)
    {
      // A ray through the middle of each coarse pixel (the Unity simulator's grid reaches from
      // edge to edge instead, which is up to a coarse pixel off the pinhole of camera_info at
      // the picture's sides); the first row is the bottom one.
      const double tan_half = std::tan(0.5 * spec.fovyDegrees() * 3.14159265358979 / 180.0);
      const double aspect   = static_cast<double>(spec.width) / spec.height;
      camera.ray_width      = rw;
      camera.ray_height     = rh;
      camera.ray_right.resize(static_cast<size_t>(rw) * rh);
      camera.ray_up.resize(static_cast<size_t>(rw) * rh);
      for (int y = 0; y < rh; ++y)
      {
        for (int x = 0; x < rw; ++x)
        {
          camera.ray_right[static_cast<size_t>(y) * rw + x] = static_cast<float>(((2.0 * x + 1.0) / rw - 1.0) * tan_half * aspect);
          camera.ray_up[static_cast<size_t>(y) * rw + x]    = static_cast<float>(((2.0 * y + 1.0) / rh - 1.0) * tan_half);
        }
      }
    }
    // MuJoCo's camera looks along its -z, with its x to the right and its y up.
    const mjtNum *origin = data_->cam_xpos + 3 * camera.id;
    const mjtNum *R      = data_->cam_xmat + 9 * camera.id;
    const mjtNum  right[3] = {R[0], R[3], R[6]}, up[3] = {R[1], R[4], R[7]}, ahead[3] = {-R[2], -R[5], -R[8]};
    const int     n = rw * rh;
    ray_directions_.resize(static_cast<size_t>(3 * n));
    ray_distances_.resize(static_cast<size_t>(n));
    ray_geoms_.resize(static_cast<size_t>(n));
    depth_cosines_.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
    {
      const double a = camera.ray_right[static_cast<size_t>(i)], b = camera.ray_up[static_cast<size_t>(i)];
      const double l = 1.0 / std::sqrt(1.0 + a * a + b * b);
      for (int k = 0; k < 3; ++k)
      {
        ray_directions_[static_cast<size_t>(3 * i + k)] = (ahead[k] + a * right[k] + b * up[k]) * l;
      }
      depth_cosines_[static_cast<size_t>(i)] = static_cast<float>(l);  // of the ray against the camera's axis
    }
    const mjtByte groups[mjNGROUP] = {1, 1, 1, 0, 1, 0};
    for (int g : robot.geoms) { model_->geom_group[g] = 5; }
    mj_multiRay(model_, data_, origin, ray_directions_.data(), groups, 1, -1, ray_geoms_.data(), ray_distances_.data(),
                nullptr, n, spec.clip_far);
    for (size_t i = 0; i < robot.geoms.size(); ++i) { model_->geom_group[robot.geoms[i]] = robot.geom_groups[i]; }

    sensor_msgs::msg::Image msg;
    msg.header.stamp    = stamp;
    msg.header.frame_id = spec.link;
    msg.width           = static_cast<uint32_t>(spec.width);
    msg.height          = static_cast<uint32_t>(spec.height);
    msg.encoding        = "32FC1";
    msg.is_bigendian    = 0;
    msg.step            = static_cast<uint32_t>(4 * spec.width);
    msg.data.resize(static_cast<size_t>(4) * spec.width * spec.height);
    float *out = reinterpret_cast<float *>(msg.data.data());
    const float far = static_cast<float>(spec.clip_far);
    for (int row = 0; row < spec.height; ++row)
    {
      // The message's first row is the top one; the rays' first row is the bottom one.
      const int sy = (spec.height - 1 - row) * rh / spec.height;
      for (int col = 0; col < spec.width; ++col)
      {
        const size_t i     = static_cast<size_t>(sy) * rw + static_cast<size_t>(col * rw / spec.width);
        const double reach = ray_distances_[i];
        out[static_cast<size_t>(row) * spec.width + col] =
            (ray_geoms_[i] < 0 || reach < 0.0 || reach > spec.clip_far) ? far : std::min(far, static_cast<float>(reach) * depth_cosines_[i]);
      }
    }
    camera.depth_publisher->publish(msg);
    camera.depth_info_publisher->publish(cameraInfo(spec, msg.header));

    // For a window that wants them: the points the rays met (every few of them when they are
    // many: each is drawn as a shape), in the picture's colours when the camera gives one too.
    if (overlay_ && overlay_->wanted("depth", camera.shown))
    {
      const int                stride = std::max(1, static_cast<int>(std::ceil(std::sqrt(n / 8000.0))));
      const bool               coloured = spec.kind == CameraSpec::Kind::Rgbd &&
                                          camera_pixels_.size() == static_cast<size_t>(3) * spec.width * spec.height;
      mujoco_sim::OverlayLayer layer;
      layer.point_size = 0.03;
      for (int y = 0; y < rh; y += stride)
      {
        for (int x = 0; x < rw; x += stride)
        {
          const size_t i     = static_cast<size_t>(y) * rw + x;
          const double reach = ray_distances_[i];
          if (ray_geoms_[i] < 0 || reach < 0.0 || reach > spec.clip_far)
          {
            continue;
          }
          layer.points.push_back({{origin[0] + reach * ray_directions_[3 * i], origin[1] + reach * ray_directions_[3 * i + 1],
                                   origin[2] + reach * ray_directions_[3 * i + 2]}});
          if (coloured)
          {
            // The picture's first row is the top one; the rays' first row is the bottom one.
            const int            row = spec.height - 1 - std::min(spec.height - 1, (2 * y + 1) * spec.height / (2 * rh));
            const int            col = std::min(spec.width - 1, (2 * x + 1) * spec.width / (2 * rw));
            const unsigned char *at  = camera_pixels_.data() + 3 * (static_cast<size_t>(row) * spec.width + col);
            layer.point_colors.push_back({at[0] / 255.0f, at[1] / 255.0f, at[2] / 255.0f});
          }
        }
      }
      overlay_->put("depth", camera.shown, std::move(layer));
    }
  }

  // One picture of a camera, with its geometry. The camera sees the <visual> shapes, the
  // scenery and, of a link without visuals, its collision shapes.
  void publishCamera(Camera &camera, const builtin_interfaces::msg::Time &stamp)
  {
    const CameraSpec &spec = camera.spec;
    std::string       why;
    const bool drawn = (spec.kind == CameraSpec::Kind::Fisheye || spec.kind == CameraSpec::Kind::Panorama)
                           ? renderer_.renderFisheye(model_, data_, camera.id, camera.fisheye, camera_hidden_, camera_pixels_, why)
                           : renderer_.render(model_, data_, camera.id, spec.width, spec.height, camera_hidden_, camera_pixels_, why);
    if (!drawn)
    {
      if (!camera_failure_reported_)
      {
        camera_failure_reported_ = true;
        RCLCPP_ERROR(node_->get_logger(), "the cameras give no pictures: %s", why.c_str());
      }
      return;
    }
    if (!camera_device_reported_)
    {
      // Worth a look: with "llvmpipe" the pictures are drawn by the CPU, which is slow.
      camera_device_reported_ = true;
      RCLCPP_INFO(node_->get_logger(), "the cameras' pictures are drawn by %s", renderer_.device().c_str());
    }
    if (overlay_ && overlay_->wanted("camera", camera.shown))
    {
      mujoco_sim::OverlayLayer layer;
      layer.image_width  = spec.width;
      layer.image_height = spec.height;
      layer.image        = camera_pixels_;
      overlay_->put("camera", camera.shown, std::move(layer));
    }
    std_msgs::msg::Header header;
    header.stamp    = stamp;
    header.frame_id = spec.link;
    if (camera.jpeg_publisher)
    {
      sensor_msgs::msg::CompressedImage msg;
      msg.header = header;
      msg.format = "jpeg";
      msg.data   = encodeJpeg(camera_pixels_, spec.width, spec.height, spec.jpeg_quality);
      camera.jpeg_publisher->publish(msg);
    }
    else if (camera.image_publisher)
    {
      sensor_msgs::msg::Image msg;
      msg.header       = header;
      msg.width        = static_cast<uint32_t>(spec.width);
      msg.height       = static_cast<uint32_t>(spec.height);
      msg.encoding     = "rgb8";
      msg.is_bigendian = 0;
      msg.step         = static_cast<uint32_t>(3 * spec.width);
      msg.data         = camera_pixels_;
      camera.image_publisher->publish(msg);
    }
    camera.info_publisher->publish(cameraInfo(spec, header));
  }

  // Every ray of one turn from where the sensor is now (the turn takes no time).
  void publishScan(const Robot &robot, Lidar &lidar, const builtin_interfaces::msg::Time &stamp)
  {
    const LidarSpec &spec      = lidar.spec;
    const int        n         = spec.samples;
    const double     increment = (spec.angle_max - spec.angle_min) / n;
    const mjtNum    *origin    = data_->xpos + 3 * lidar.body;
    const mjtNum    *R         = data_->xmat + 9 * lidar.body;
    lidar.directions.resize(static_cast<size_t>(3 * n));
    lidar.distances.resize(static_cast<size_t>(n));
    lidar.geoms.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
    {
      const double a = spec.angle_min + i * increment;
      const double c = std::cos(a), s = std::sin(a);
      lidar.directions[3 * i]     = R[0] * c + R[1] * s;
      lidar.directions[3 * i + 1] = R[3] * c + R[4] * s;
      lidar.directions[3 * i + 2] = R[6] * c + R[7] * s;
    }
    // The rays see the solid shapes (the world, the objects, the other robots) and those for
    // the sensors only (weeds; tape, which lies under any scan). The robot's own shapes are
    // put aside (group 5) for the scan.
    const mjtByte groups[mjNGROUP] = {1, 1, 1, 0, 1, 0};
    for (int g : robot.geoms) { model_->geom_group[g] = 5; }
    mj_multiRay(model_, data_, origin, lidar.directions.data(), groups, 1, -1, lidar.geoms.data(),
                lidar.distances.data(), nullptr, n, spec.range_max);
    for (size_t i = 0; i < robot.geoms.size(); ++i) { model_->geom_group[robot.geoms[i]] = robot.geom_groups[i]; }

    sensor_msgs::msg::LaserScan msg;
    msg.header.stamp    = stamp;
    msg.header.frame_id = spec.link;
    msg.angle_min       = static_cast<float>(spec.angle_min);
    msg.angle_max       = static_cast<float>(spec.angle_min + (n - 1) * increment);
    msg.angle_increment = static_cast<float>(increment);
    msg.time_increment  = 0.0f;
    msg.scan_time       = static_cast<float>(1.0 / spec.rate_hz);
    msg.range_min       = static_cast<float>(spec.range_min);
    msg.range_max       = static_cast<float>(spec.range_max);
    msg.ranges.resize(static_cast<size_t>(n));
    std::normal_distribution<double> noise(0.0, spec.noise_stddev);
    for (int i = 0; i < n; ++i)
    {
      double r = lidar.distances[i];
      if (r >= 0.0 && spec.noise_stddev > 0.0)
      {
        r += noise(lidar.random);
      }
      msg.ranges[i] = (r >= spec.range_min && r < spec.range_max) ? static_cast<float>(r)
                                                                  : std::numeric_limits<float>::infinity();
    }
    lidar.publisher->publish(msg);

    // For a window that wants them: the points the rays met, as they were measured.
    if (overlay_ && overlay_->wanted("lidar", lidar.shown))
    {
      mujoco_sim::OverlayLayer layer;
      layer.points.reserve(static_cast<size_t>(n));
      for (int i = 0; i < n; ++i)
      {
        const double r = msg.ranges[static_cast<size_t>(i)];
        if (std::isfinite(r))
        {
          layer.points.push_back({{origin[0] + r * lidar.directions[3 * i], origin[1] + r * lidar.directions[3 * i + 1],
                                   origin[2] + r * lidar.directions[3 * i + 2]}});
        }
      }
      overlay_->put("lidar", lidar.shown, std::move(layer));
    }
  }

  // The contact sensors after a step: who touches each sensor's link now (another entity or
  // the world; the robot's own links do not count), a count for each that was not touching
  // the step before, and the force and torque on the link of all that touch.
  void senseContacts()
  {
    std::map<int, ContactSensor *> sensors;  // by body
    for (auto &entry : robots_)
    {
      for (auto &sensor : entry.second.contacts)
      {
        sensors[sensor.body] = &sensor;
      }
    }
    if (sensors.empty())
    {
      return;
    }
    for (int i = 0; i < data_->ncon; ++i)
    {
      const mjContact &contact = data_->contact[i];
      if (contact.efc_address < 0)
      {
        continue;  // not in the solver: no force
      }
      const int bodies[2] = {model_->geom_bodyid[contact.geom[0]], model_->geom_bodyid[contact.geom[1]]};
      for (int side = 0; side < 2; ++side)
      {
        const auto it = sensors.find(bodies[side]);
        if (it == sensors.end())
        {
          continue;
        }
        const BodyOwner &mine  = (*owners_)[static_cast<size_t>(bodies[side])];
        const BodyOwner &other = (*owners_)[static_cast<size_t>(bodies[1 - side])];
        if (mine.entity == other.entity)
        {
          continue;
        }
        ContactSensor    &sensor = *it->second;
        const std::string name =
            other.entity.empty() ? contact_name_(contact.geom[1 - side]) : other.entity + "/" + other.link;
        const auto seen = sensor.touching.find(name);
        if (seen == sensor.touching.end())
        {
          ++sensor.count;
          sensor.touched_since_sample = true;
          sensor.touching[name]       = data_->time;
        }
        else
        {
          seen->second = data_->time;
        }
        // The contact's force acts on the second shape, its opposite on the first.
        mjtNum wrench[6], force[3], torque[3], arm[3], moment[3];
        mj_contactForce(model_, data_, i, wrench);
        mju_mulMatTVec(force, contact.frame, wrench, 3, 3);
        mju_mulMatTVec(torque, contact.frame, wrench + 3, 3, 3);
        const double sign = side == 1 ? 1.0 : -1.0;
        mju_sub3(arm, contact.pos, data_->xpos + 3 * bodies[side]);
        mju_cross(moment, arm, force);
        for (int k = 0; k < 3; ++k)
        {
          sensor.sum_force[k]  += sign * force[k];
          sensor.sum_torque[k] += sign * (moment[k] + torque[k]);
        }
      }
    }
    const int window = std::max(1, static_cast<int>(std::lround(contact_window_ / model_->opt.timestep)));
    for (auto &entry : sensors)
    {
      ContactSensor &sensor = *entry.second;
      for (auto it = sensor.touching.begin(); it != sensor.touching.end();)
      {
        // Gone for a whole window (or seen in a future that a reset took away): over.
        const double gone = data_->time - it->second;
        it = (gone >= contact_window_ - 1e-9 || gone < 0.0) ? sensor.touching.erase(it) : std::next(it);
      }
      if (++sensor.summed >= window)
      {
        for (int k = 0; k < 3; ++k)
        {
          sensor.force[k]      = sensor.sum_force[k] / sensor.summed;
          sensor.torque[k]     = sensor.sum_torque[k] / sensor.summed;
          sensor.sum_force[k]  = 0.0;
          sensor.sum_torque[k] = 0.0;
        }
        sensor.summed = 0;
      }
    }
  }

  rclcpp::Node *node_{nullptr};
  mjModel      *model_{nullptr};
  mjData       *data_{nullptr};
  long long     steps_{0};
  mujoco_sim::Overlay *overlay_{nullptr};
  uint32_t      seed_{1};
  const std::vector<BodyOwner>        *owners_{nullptr};
  std::function<std::string(int geom)> contact_name_;
  std::map<std::string, Robot>         robots_;
  CameraRenderer            renderer_;
  std::vector<char>         camera_hidden_;  // for each geom: left out of the cameras' pictures
  std::vector<uint8_t>      camera_pixels_;
  std::vector<float>        depth_cosines_;
  double                    contact_window_{0.02};  // [s] a step of the Unity simulator's physics, for the contact sensors
  double                    depth_ray_scale_{0.5};  // of the picture's size: the grid the depth's rays are cast at
  bool                      camera_failure_reported_{false};
  bool                      camera_device_reported_{false};
  // The GNSS receivers and the magnetic guide sensors: a part with its own robots and rays.
  std::unique_ptr<mujoco_sim::Extension> gnss_guide_{makeGnssGuide()};
  std::vector<mjtNum>       ray_directions_, ray_distances_;  // of the rays of the LiDARs and the depth cameras
  std::vector<int>          ray_geoms_;
};

}  // namespace mujoco_ros2_sim_sensors

PLUGINLIB_EXPORT_CLASS(mujoco_ros2_sim_sensors::SensorsExtension, mujoco_sim::Extension)
