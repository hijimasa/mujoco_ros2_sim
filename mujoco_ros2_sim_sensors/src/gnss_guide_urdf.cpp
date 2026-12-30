// See gnss_guide_urdf.hpp.
#include "mujoco_ros2_sim_sensors/gnss_guide_urdf.hpp"

#include <tinyxml2.h>

#include <cmath>
#include <set>
#include <stdexcept>

#include "mujoco_ros2_sim_core/urdf_xml.hpp"

namespace mujoco_sim
{
namespace gnss_guide
{

using tinyxml2::XMLElement;
using urdf::childFlag;
using urdf::childValue;

const std::vector<std::string> &sensorTypes()
{
  static const std::vector<std::string> types = {"gnss", "gnss_sky_view", "magnetic_guide"};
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
      if (type == "gnss")
      {
        gnss::ReceiverSpec receiver;
        receiver.link                  = link;
        receiver.rate_hz               = childValue(s, "update_rate", receiver.rate_hz);
        receiver.origin_latitude       = childValue(s, "origin_latitude", receiver.origin_latitude);
        receiver.origin_longitude      = childValue(s, "origin_longitude", receiver.origin_longitude);
        receiver.origin_altitude       = childValue(s, "origin_altitude", receiver.origin_altitude);
        receiver.seed                  = static_cast<int>(childValue(s, "seed", receiver.seed));
        receiver.reconvergence_sec     = childValue(s, "reconvergence_sec", receiver.reconvergence_sec);
        receiver.lock_seconds_for_fix  = childValue(s, "lock_seconds_for_fix", receiver.lock_seconds_for_fix);
        receiver.wrong_fix_probability = childValue(s, "wrong_fix_probability", receiver.wrong_fix_probability);
        receiver.start_converged       = childFlag(s, "start_converged", receiver.start_converged);
        receiver.stochastic_error      = childFlag(s, "stochastic_error", receiver.stochastic_error);
        receiver.publish_nmea          = childFlag(s, "publish_nmea", receiver.publish_nmea);
        if (receiver.rate_hz <= 0.0)
        {
          throw std::runtime_error("gnss '" + link + "': update_rate must be positive");
        }
        out.gnss_receivers.push_back(receiver);
      }
      else if (type == "gnss_sky_view")
      {
        gnss::SkyViewSpec sky;
        sky.link                   = link;
        sky.rate_hz                = childValue(s, "update_rate", sky.rate_hz);
        sky.satellite_count        = static_cast<int>(childValue(s, "satellite_count", sky.satellite_count));
        sky.elevation_mask_deg     = childValue(s, "elevation_mask", sky.elevation_mask_deg);
        sky.seed                   = static_cast<int>(childValue(s, "seed", sky.seed));
        sky.max_range              = childValue(s, "max_range", sky.max_range);
        sky.reflections            = childFlag(s, "reflections", sky.reflections);
        sky.reflection_spacing_deg = childValue(s, "reflection_spacing", sky.reflection_spacing_deg);
        sky.reflection_loss_db     = childValue(s, "reflection_loss_db", sky.reflection_loss_db);
        sky.hit_triggers           = childFlag(s, "hit_triggers", sky.hit_triggers);
        out.gnss_sky_views.push_back(sky);
      }
      else if (type == "magnetic_guide")
      {
        magnetic_guide::SensorSpec guide;
        guide.link       = link;
        guide.rate_hz    = childValue(s, "update_rate", guide.rate_hz);
        guide.width      = childValue(s, "width", guide.width);
        guide.pitch      = childValue(s, "pitch", guide.pitch);
        guide.min_height = childValue(s, "min_height", guide.min_height);
        guide.max_height = childValue(s, "max_height", guide.max_height);
        guide.noise_stddev = childValue(s->FirstChildElement("noise"), "stddev", guide.noise_stddev);
        const XMLElement *fork = s->FirstChildElement("fork");
        const std::string which = fork && fork->GetText() ? fork->GetText() : "nearest";
        if (which == "left")
        {
          guide.fork = magnetic_guide::ForkSelection::Left;
        }
        else if (which == "right")
        {
          guide.fork = magnetic_guide::ForkSelection::Right;
        }
        else if (which != "nearest")
        {
          out.warnings.push_back("magnetic_guide '" + link + "': <fork> '" + which + "' is not known, taken for nearest");
        }
        if (guide.rate_hz <= 0.0)
        {
          throw std::runtime_error("magnetic_guide '" + link + "': update_rate must be positive");
        }
        out.magnetic_guides.push_back(guide);
      }
    }
  }
  return out;
}

}  // namespace gnss_guide
}  // namespace mujoco_sim
