// The sensors of a robot's URDF that this package gives: <sensor> of the types lidar, imu,
// contact and the cameras (camera, depth_camera, rgbd_camera, wideanglecamera,
// panoramiccamera), in <simulation> (or <unity>), with the Unity simulator's defaults.
#pragma once

#include <algorithm>
#include <map>
#include <string>
#include <vector>

namespace mujoco_sim
{

struct LidarSpec
{
  std::string link;  // the URDF link the sensor sits on (the scan's frame_id)
  double      rate_hz{10.0};
  int         samples{360};
  double      angle_min{-3.14159265358979};
  double      angle_max{3.14159265358979};
  double      range_min{0.1};
  double      range_max{30.0};
  double      noise_stddev{0.0};
};

struct ImuSpec
{
  std::string link;
  double      rate_hz{50.0};
};

// <sensor type="contact">: what touches a link's own collision shapes (a bumper, a target
// plate), with the Unity simulator's defaults.
struct ContactSpec
{
  std::string link;
  double      rate_hz{10.0};
  bool        publish_state{true};   // <publish_state>: std_msgs/Bool on contact
  bool        publish_wrench{true};  // <publish_wrench>: geometry_msgs/WrenchStamped on contact/wrench
};

// <sensor type="camera">, "depth_camera" or "rgbd_camera": a camera on a link. It looks along
// the link's +x with the link's +z up (the Unity simulator's convention for a camera link).
// The depth is not drawn but measured with rays against the collision shapes, as the Unity
// simulator does it: the distance along the camera's axis, <clip><far> where nothing is hit.
struct CameraSpec
{
  enum class Kind { Color, Depth, Rgbd, Fisheye, Panorama };
  Kind        kind{Kind::Color};
  double      clip_near{0.05};  // [m] <clip><near>, of the depth (not used: the Unity simulator's rays start at the camera)
  double      clip_far{100.0};  // [m] <clip><far>: how far the depth's rays reach
  std::string link;
  double      rate_hz{10.0};
  // The URDF's <horizontal_fov> [rad]. The Unity simulator hands it, times 180 / 3.14, to
  // its camera as the VERTICAL field of view in degrees; so does this node (fovyDegrees).
  double horizontal_fov{1.0};
  int    width{640}, height{480};
  bool   jpeg{false};  // <image><format>jpeg: sensor_msgs/CompressedImage on image_raw/compressed
  int    jpeg_quality{75};

  double fovyDegrees() const { return std::min(horizontal_fov * 180.0 / 3.14, 179.0); }
  // <sensor type="wideanglecamera">: <horizontal_fov> is the whole view angle of the fisheye
  // lens, with the same factor, between 10 and 360 degrees.
  double viewAngleDegrees() const { return std::min(std::max(horizontal_fov * 180.0 / 3.14, 10.0), 360.0); }
};

namespace sensors
{

struct Parsed
{
  std::vector<LidarSpec>   lidars;
  std::vector<ImuSpec>     imus;
  std::vector<ContactSpec> contacts;
  std::vector<CameraSpec>  cameras;
  std::vector<std::string> warnings;
};

// The <sensor> types above.
const std::vector<std::string> &sensorTypes();

// Throws std::runtime_error with what is wrong.
Parsed parseUrdf(const std::string &urdf_xml);

// What the sensors need in the robot's MuJoCo model: a <camera> in the link of each camera
// and a site with its three sensors for each IMU. link_children by the link's name.
void modelAdditions(const Parsed &parsed, const std::string &robot_name, std::map<std::string, std::string> &link_children,
                    std::string &sensors);

}  // namespace sensors
}  // namespace mujoco_sim
