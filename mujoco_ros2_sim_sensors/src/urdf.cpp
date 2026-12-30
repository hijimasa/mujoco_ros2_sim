// See sensors.hpp.
#include "mujoco_ros2_sim_sensors/sensors.hpp"

#include <tinyxml2.h>

#include <cmath>
#include <cstdio>
#include <set>
#include <stdexcept>

#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"
#include "mujoco_ros2_sim_core/urdf_xml.hpp"

namespace mujoco_sim
{
namespace sensors
{

using tinyxml2::XMLElement;
using urdf::childFlag;
using urdf::childValue;
using urdf::flagOf;
using urdf::vec3;

const std::vector<std::string> &sensorTypes()
{
  static const std::vector<std::string> types = {"lidar", "imu", "contact", "camera", "depth_camera",
                                                 "rgbd_camera", "wideanglecamera", "panoramiccamera"};
  return types;
}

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
      if (type == "lidar")
      {
        LidarSpec         lidar;
        const XMLElement *ray        = s->FirstChildElement("ray");
        const XMLElement *scan       = ray ? ray->FirstChildElement("scan") : nullptr;
        const XMLElement *horizontal = scan ? scan->FirstChildElement("horizontal") : nullptr;
        const XMLElement *range      = ray ? ray->FirstChildElement("range") : nullptr;
        const XMLElement *noise      = ray ? ray->FirstChildElement("noise") : nullptr;
        lidar.link         = link;
        lidar.rate_hz      = childValue(s, "update_rate", lidar.rate_hz);
        lidar.samples      = static_cast<int>(childValue(horizontal, "samples", lidar.samples));
        lidar.angle_min    = childValue(horizontal, "min_angle", lidar.angle_min);
        lidar.angle_max    = childValue(horizontal, "max_angle", lidar.angle_max);
        lidar.range_min    = childValue(range, "min", lidar.range_min);
        lidar.range_max    = childValue(range, "max", lidar.range_max);
        lidar.noise_stddev = childValue(noise, "stddev", 0.0);
        if (lidar.samples < 1 || lidar.rate_hz <= 0.0)
        {
          throw std::runtime_error("lidar '" + link + "': samples and update_rate must be positive");
        }
        out.lidars.push_back(lidar);
      }
      else if (type == "imu")
      {
        ImuSpec imu;
        imu.link    = link;
        imu.rate_hz = childValue(s, "update_rate", imu.rate_hz);
        out.imus.push_back(imu);
      }
      else if (type == "contact")
      {
        ContactSpec contact;
        contact.link    = link;
        contact.rate_hz = childValue(s, "update_rate", contact.rate_hz);
        const auto flag = [s](const char *child, bool fallback) {
          const XMLElement *e = s->FirstChildElement(child);
          if (!e || !e->GetText())
          {
            return fallback;
          }
          const std::string text = e->GetText();
          return text == "true" || text == "True" || text == "1" ? true
                                                                 : (text == "false" || text == "False" || text == "0" ? false : fallback);
        };
        contact.publish_state  = flag("publish_state", contact.publish_state);
        contact.publish_wrench = flag("publish_wrench", contact.publish_wrench);
        if (contact.rate_hz <= 0.0)
        {
          throw std::runtime_error("contact sensor '" + link + "': update_rate must be positive");
        }
        out.contacts.push_back(contact);
      }
      else if (type == "camera" || type == "depth_camera" || type == "rgbd_camera" || type == "wideanglecamera" ||
               type == "panoramiccamera")
      {
        CameraSpec camera;
        camera.kind = type == "camera" ? CameraSpec::Kind::Color
                                       : (type == "depth_camera" ? CameraSpec::Kind::Depth
                                                                 : (type == "rgbd_camera" ? CameraSpec::Kind::Rgbd
                                                                                          : (type == "wideanglecamera" ? CameraSpec::Kind::Fisheye
                                                                                                                       : CameraSpec::Kind::Panorama)));
        const XMLElement *clip = s->FirstChildElement("clip");
        camera.clip_near       = childValue(clip, "near", camera.clip_near);
        camera.clip_far        = childValue(clip, "far", camera.clip_far);
        camera.link           = link;
        camera.rate_hz        = childValue(s, "update_rate", camera.rate_hz);
        camera.horizontal_fov = childValue(s, "horizontal_fov", camera.horizontal_fov);
        const XMLElement *image = s->FirstChildElement("image");
        camera.width          = static_cast<int>(childValue(image, "width", camera.width));
        camera.height         = static_cast<int>(childValue(image, "height", camera.height));
        const XMLElement *format = image ? image->FirstChildElement("format") : nullptr;
        const std::string wanted = format && format->GetText() ? format->GetText() : "raw";
        camera.jpeg           = wanted == "jpeg";
        camera.jpeg_quality   = std::min(100, std::max(1, static_cast<int>(childValue(image, "quality", camera.jpeg_quality))));
        if (wanted != "raw" && wanted != "jpeg")
        {
          out.warnings.push_back("camera '" + link + "': image format '" + wanted + "' is not known, raw is used");
        }
        if (camera.rate_hz <= 0.0 || camera.width < 1 || camera.height < 1 || camera.width > 8192 || camera.height > 8192 ||
            camera.horizontal_fov <= 0.0 || camera.clip_far <= 0.0)
        {
          throw std::runtime_error("camera '" + link + "': update_rate, horizontal_fov and the image's size must be positive");
        }
        out.cameras.push_back(camera);
      }
    }
  }
  return out;
}

void modelAdditions(const Parsed &parsed, const std::string &robot_name, std::map<std::string, std::string> &link_children,
                    std::string &sensors)
{
  const auto num = [](double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.10g", v);
    return std::string(buf);
  };
  // One camera of the model for a link, whatever the number of camera sensors on it (the
  // last one's field of view).
  std::map<std::string, double> camera_links;
  for (const CameraSpec &camera : parsed.cameras)
  {
    camera_links[camera.link] = camera.fovyDegrees();
  }
  for (const auto &entry : camera_links)
  {
    // MuJoCo's camera looks along its -z with its +y up: turned to look along the link's
    // +x with the link's +z up.
    link_children[entry.first] += "<camera name=\"" + scoped(robot_name, entry.first) +
                                  "\" xyaxes=\"0 -1 0 0 0 1\" fovy=\"" + num(entry.second) + "\"/>\n";
  }
  std::set<std::string> imu_links;
  for (const ImuSpec &imu : parsed.imus)
  {
    imu_links.insert(imu.link);
  }
  for (const std::string &link : imu_links)
  {
    const std::string site = scoped(robot_name, link);
    link_children[link] += "<site name=\"" + site + "\" size=\"0.01\"/>\n";
    sensors += "    <framequat name=\"" + site + "/quat\" objtype=\"site\" objname=\"" + site + "\"/>\n" +
               "    <gyro name=\"" + site + "/gyro\" site=\"" + site + "\"/>\n" +
               "    <accelerometer name=\"" + site + "/acc\" site=\"" + site + "\"/>\n";
  }
}

}  // namespace sensors
}  // namespace mujoco_sim
