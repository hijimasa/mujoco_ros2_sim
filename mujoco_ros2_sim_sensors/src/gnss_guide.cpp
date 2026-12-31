// The GNSS receiver (<sensor type="gnss">, with gnss_sky_view) and the magnetic guide sensor
// (<sensor type="magnetic_guide">): a part of the extension "sensors" (extension.cpp hands
// every call on to it).
#include "gnss_guide.hpp"

#include <sensor_msgs/msg/nav_sat_fix.hpp>
#ifdef MUJOCO_SIM_SENSORS_HAVE_GPS_MSGS
#include <gps_msgs/msg/gps_fix.hpp>
#endif
#ifdef MUJOCO_SIM_SENSORS_HAVE_NMEA_MSGS
#include <nmea_msgs/msg/sentence.hpp>
#endif
#include <simulation_extra_interfaces/msg/magnetic_guide.hpp>

#include <cmath>
#include <ctime>
#include <map>
#include <memory>

#include "mujoco_ros2_sim_sensors/gnss.hpp"
#include "mujoco_ros2_sim_sensors/magnetic_guide.hpp"
#include "mujoco_ros2_sim_sensors/gnss_guide_urdf.hpp"

namespace mujoco_ros2_sim_sensors
{
namespace
{

using namespace mujoco_sim;

// A GNSS receiver (<sensor type="gnss">): the fix as the standard message, as gps_msgs/GPSFix
// (which tells an RTK fix from an RTK float and lists the satellites) and as NMEA sentences
// (what a receiver would put on a serial port). The last two only
// when the node was built with gps_msgs and nmea_msgs.
struct Gnss
{
  std::shared_ptr<gnss::Receiver>                              receiver;
  bool                                                         hit_triggers{false};
  int                                                          body{-1};
  int                                                          every{1};
  std::string                                                  shown;  // its name in the overlay: "<robot>/<link>"
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr    fix_publisher;
#ifdef MUJOCO_SIM_SENSORS_HAVE_GPS_MSGS
  rclcpp::Publisher<gps_msgs::msg::GPSFix>::SharedPtr          extended_fix_publisher;
#endif
#ifdef MUJOCO_SIM_SENSORS_HAVE_NMEA_MSGS
  rclcpp::Publisher<nmea_msgs::msg::Sentence>::SharedPtr       nmea_publisher;
#endif
};

// A magnetic guide sensor (<sensor type="magnetic_guide">): one ray down from each element of
// the bar, and what the nearest thing under it is.
struct MagneticGuide
{
  std::shared_ptr<magnetic_guide::Sensor>                                      sensor;
  int                                                                          body{-1};
  int                                                                          every{1};
  std::vector<uint8_t>                                                         samples;
  rclcpp::Publisher<simulation_extra_interfaces::msg::MagneticGuide>::SharedPtr publisher;
};

struct Robot
{
  std::string                name, root_link;
  int                        root_body{-1};
  std::vector<int>           geoms, geom_groups;  // the robot's own shapes and the groups they are in
  std::vector<Gnss>          gnss;
  std::vector<MagneticGuide> magnetic_guides;
};

class GnssGuide : public Extension
{
public:
  void configure(rclcpp::Node &node, std::mutex &simulation_lock) override
  {
    node_ = &node;
    lock_ = &simulation_lock;
    seed_ = static_cast<uint32_t>(node.get_parameter("seed").as_int());
  }

  std::vector<std::string> sensorTypes() const override { return gnss_guide::sensorTypes(); }

  void robotAdded(const RobotModel &robot, const std::string &urdf_xml) override
  {
    const gnss_guide::Parsed parsed = gnss_guide::parseUrdf(urdf_xml);
    for (const std::string &warning : parsed.warnings)
    {
      RCLCPP_WARN(node_->get_logger(), "spawn '%s': %s", robot.name.c_str(), warning.c_str());
    }
    if (parsed.magnetic_guides.empty() && parsed.gnss_receivers.empty())
    {
      return;
    }
    const std::string &name = robot.name;
    Robot             &mine = robots_[name];
    mine.name               = name;
    mine.root_link          = robot.root_link;
    for (const auto &spec : parsed.magnetic_guides)
    {
      MagneticGuide guide;
      guide.sensor = std::make_shared<magnetic_guide::Sensor>(
          spec, seed_ + static_cast<uint32_t>(std::hash<std::string>()(name + "/" + spec.link + "/magnetic_guide")));
      guide.publisher = node_->create_publisher<simulation_extra_interfaces::msg::MagneticGuide>(
          robot.topic_namespace + "/" + name + "/" + spec.link + "/magnetic_guide", 10);
      mine.magnetic_guides.push_back(std::move(guide));
    }
    for (const auto &spec : parsed.gnss_receivers)
    {
      // The sky of this receiver: the gnss_sky_view on the same link, wherever it is written.
      const gnss::SkyViewSpec *sky = nullptr;
      for (const auto &candidate : parsed.gnss_sky_views)
      {
        sky = candidate.link == spec.link ? &candidate : sky;
      }
      Gnss receiver;
      receiver.receiver      = std::make_shared<gnss::Receiver>(spec, sky);
      receiver.hit_triggers  = sky && sky->hit_triggers;
      const std::string base = robot.topic_namespace + "/" + name + "/" + spec.link;
      receiver.fix_publisher = node_->create_publisher<sensor_msgs::msg::NavSatFix>(base + "/fix", 10);
#ifdef MUJOCO_SIM_SENSORS_HAVE_GPS_MSGS
      receiver.extended_fix_publisher = node_->create_publisher<gps_msgs::msg::GPSFix>(base + "/extended_fix", 10);
#else
      RCLCPP_WARN(node_->get_logger(), "spawn '%s': built without gps_msgs, %s/extended_fix is not published", name.c_str(),
                  base.c_str());
#endif
#ifdef MUJOCO_SIM_SENSORS_HAVE_NMEA_MSGS
      if (spec.publish_nmea)
      {
        receiver.nmea_publisher = node_->create_publisher<nmea_msgs::msg::Sentence>(base + "/nmea", 10);
      }
#else
      RCLCPP_WARN(node_->get_logger(),
                  "spawn '%s': built without nmea_msgs, %s/nmea is not published (the robot's GPS gets nothing)",
                  name.c_str(), base.c_str());
#endif
      RCLCPP_INFO(node_->get_logger(), "spawn '%s': GNSS receiver on %s at %.1f Hz, %s", name.c_str(), spec.link.c_str(),
                  spec.rate_hz, sky ? "with the sky traced (satellites, reflections, RTK grades)" : "no sky traced: the exact position");
      mine.gnss.push_back(std::move(receiver));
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
      robotGeoms(model_, robot.root_body, robot.geoms, robot.geom_groups);
      if (robot.root_body < 0)
      {
        continue;  // not in the model for the moment
      }
    for (auto &guide : robot.magnetic_guides)
    {
      guide.body  = mj_name2id(model_, mjOBJ_BODY, scoped(name, guide.sensor->spec().link).c_str());
      guide.every = stepsPer(model_, guide.sensor->spec().rate_hz);
    }
    for (auto &receiver : robot.gnss)
    {
      receiver.body  = mj_name2id(model_, mjOBJ_BODY, scoped(name, receiver.receiver->spec().link).c_str());
      receiver.every = stepsPer(model_, receiver.receiver->spec().rate_hz);
      receiver.shown = scoped(name, receiver.receiver->spec().link);
      if (overlay_ && receiver.receiver->sky())
      {
        overlay_->offer("gnss", receiver.shown);
      }
    }
    }
  }

  void afterStep(const Simulation &simulation) override
  {
    take(simulation);
    const builtin_interfaces::msg::Time stamp = stampOf(data_->time);
    for (auto &entry : robots_)
    {
      Robot &robot = entry.second;
      for (auto &receiver : robot.gnss)
      {
        if (steps_ % receiver.every == 0)
        {
          publishGnss(robot, receiver, stamp);
        }
      }
      for (auto &guide : robot.magnetic_guides)
      {
        if (steps_ % guide.every == 0)
        {
          publishMagneticGuide(robot, guide, stamp);
        }
      }
    }
  }

private:
  void take(const Simulation &simulation)
  {
    model_   = simulation.model;
    data_    = simulation.data;
    steps_   = simulation.steps;
    overlay_ = simulation.overlay;
  }

  // One reading of a magnetic guide sensor. The bar's elements lie along the link's +y (the
  // first at the right end) and look along its -z: an element is over tape when the nearest
  // thing under it, no farther than max_height, is magnetic tape and at least min_height
  // away. Anything else that is nearer shields the tape. The robot's own shapes are left out.
  void publishMagneticGuide(const Robot &robot, MagneticGuide &guide, const builtin_interfaces::msg::Time &stamp)
  {
    const magnetic_guide::SensorSpec &spec = guide.sensor->spec();
    const mjtNum *origin = data_->xpos + 3 * guide.body;
    const mjtNum *R      = data_->xmat + 9 * guide.body;
    const mjtNum  down[3] = {-R[2], -R[5], -R[8]};
    const int     count   = guide.sensor->sampleCount();
    const mjtByte groups[mjNGROUP] = {1, 1, 1, 0, 1, 0};
    guide.samples.assign(static_cast<size_t>(count), magnetic_guide::kNone);
    for (int g : robot.geoms) { model_->geom_group[g] = 5; }
    for (int i = 0; i < count; ++i)
    {
      const double y       = magnetic_guide::samplePosition(i, count, static_cast<float>(spec.width));
      const mjtNum from[3] = {origin[0] + R[1] * y, origin[1] + R[4] * y, origin[2] + R[7] * y};
      int          geom    = -1;
      const mjtNum reach   = mj_ray(model_, data_, from, down, groups, 1, -1, &geom, nullptr);
      if (geom < 0 || reach < 0.0 || reach > spec.max_height + 0.001 || reach < spec.min_height)
      {
        continue;
      }
      const int group = model_->geom_group[geom];
      guide.samples[static_cast<size_t>(i)] = group == kGroupTapeTrack    ? magnetic_guide::kTrack
                                              : group == kGroupTapeMarker ? magnetic_guide::kMarker
                                                                          : magnetic_guide::kNone;
    }
    for (size_t i = 0; i < robot.geoms.size(); ++i) { model_->geom_group[robot.geoms[i]] = robot.geom_groups[i]; }

    const magnetic_guide::Reading &reading = guide.sensor->measure(guide.samples);
    simulation_extra_interfaces::msg::MagneticGuide msg;
    msg.header.stamp    = stamp;
    msg.header.frame_id = spec.link;
    msg.track_detected  = reading.track_detected;
    msg.position        = reading.track_position;
    msg.left_marker     = reading.left_marker_detected;
    msg.right_marker    = reading.right_marker_detected;
    msg.track_positions = reading.track_positions;
    guide.publisher->publish(msg);
  }

  // For a window that wants it: the way of each satellite's signal to the antenna. In line of
  // sight, a line towards the satellite; reflected, by the point it is reflected at; blocked,
  // a short one.
  void showSky(const Gnss &receiver, const gnss::Vec3 &antenna)
  {
    const gnss::SkyView *sky = receiver.receiver->sky();
    if (!overlay_ || !sky || !overlay_->wanted("gnss", receiver.shown))
    {
      return;
    }
    const double far = 25.0, stub = 3.0;  // [m] drawn of a path that goes on to the satellite, and of a blocked one
    const auto   along = [](const gnss::Vec3 &from, const gnss::Vec3 &direction, double length) {
      return std::array<double, 3>{from[0] + length * direction[0], from[1] + length * direction[1], from[2] + length * direction[2]};
    };
    mujoco_sim::OverlayLayer layer;
    for (const gnss::Satellite &satellite : sky->satellites)
    {
      const gnss::Vec3 towards = gnss::enuDirection(satellite.azimuth, satellite.elevation);  // east, north, up: the world's x, y, z
      if (satellite.visibility == gnss::Visibility::LineOfSight)
      {
        layer.lines.push_back({antenna, along(antenna, towards, far), {0.25f, 0.95f, 0.35f, 1.0f}, 0.05});
      }
      else if (satellite.visibility == gnss::Visibility::Nlos)
      {
        layer.lines.push_back({antenna, satellite.reflection_point, {1.0f, 0.65f, 0.1f, 1.0f}, 0.16});
        layer.lines.push_back({satellite.reflection_point, along(satellite.reflection_point, towards, far), {1.0f, 0.65f, 0.1f, 1.0f}, 0.16});
      }
      else if (satellite.visibility == gnss::Visibility::Blocked)
      {
        layer.lines.push_back({antenna, along(antenna, towards, stub), {0.8f, 0.2f, 0.2f, 0.45f}, 0.05});
      }
    }
    overlay_->put("gnss", receiver.shown, std::move(layer));
  }

  // One epoch of a GNSS receiver. The rays to the satellites (and, for the blocked ones, the
  // search for a reflected path) see what the LiDARs see, the robot's own shapes left out.
  void publishGnss(const Robot &robot, Gnss &receiver, const builtin_interfaces::msg::Time &stamp)
  {
    const mjtNum    *p = data_->xpos + 3 * receiver.body;
    const gnss::Vec3 antenna{p[0], p[1], p[2]};
    // Solid shapes block the sky; those for the sensors only (weeds, tape) when the URDF says so.
    const mjtByte    triggers = receiver.hit_triggers ? 1 : 0;
    const mjtByte    groups[mjNGROUP] = {1, triggers, triggers, 0, triggers, 0};
    const gnss::RayCaster cast = [&](const gnss::Vec3 &origin, const std::vector<gnss::Vec3> &directions,
                                     double max_distance, std::vector<gnss::RayHit> &hits) {
      const int n = static_cast<int>(directions.size());
      ray_directions_.resize(static_cast<size_t>(3 * n));
      ray_normals_.resize(static_cast<size_t>(3 * n));
      ray_distances_.resize(static_cast<size_t>(n));
      ray_geoms_.resize(static_cast<size_t>(n));
      for (int i = 0; i < n; ++i)
      {
        std::copy_n(directions[static_cast<size_t>(i)].begin(), 3, ray_directions_.begin() + 3 * i);
      }
      const mjtNum from[3] = {origin[0], origin[1], origin[2]};
      mj_multiRay(model_, data_, from, ray_directions_.data(), groups, 1, -1, ray_geoms_.data(), ray_distances_.data(),
                  ray_normals_.data(), n, max_distance);
      hits.assign(static_cast<size_t>(n), gnss::RayHit());
      for (int i = 0; i < n; ++i)
      {
        if (ray_geoms_[static_cast<size_t>(i)] < 0 || ray_distances_[static_cast<size_t>(i)] < 0.0)
        {
          continue;
        }
        gnss::RayHit &hit = hits[static_cast<size_t>(i)];
        hit.hit           = true;
        hit.distance      = ray_distances_[static_cast<size_t>(i)];
        hit.normal        = {ray_normals_[static_cast<size_t>(3 * i)], ray_normals_[static_cast<size_t>(3 * i + 1)],
                             ray_normals_[static_cast<size_t>(3 * i + 2)]};
      }
    };
    for (int g : robot.geoms) { model_->geom_group[g] = 5; }
    receiver.receiver->update(antenna, data_->time, cast);
    for (size_t i = 0; i < robot.geoms.size(); ++i) { model_->geom_group[robot.geoms[i]] = robot.geom_groups[i]; }

    const gnss::Receiver &r        = *receiver.receiver;
    const gnss::Solution &solution = r.solution();
    showSky(receiver, antenna);
    const double          variance = solution.horizontal_sigma * solution.horizontal_sigma;

    // NavSatFix cannot tell an RTK fix from an RTK float (both are GBAS_FIX): the grade is in
    // the covariance. The vertical sigma is twice the horizontal one.
    sensor_msgs::msg::NavSatFix fix;
    fix.header.stamp    = stamp;
    fix.header.frame_id = r.spec().link;
    fix.latitude        = r.latitude();
    fix.longitude       = r.longitude();
    fix.altitude        = r.altitude();
    fix.status.service  = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    fix.status.status   = solution.state == gnss::RtkState::NoFix    ? sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX
                          : solution.state == gnss::RtkState::Single ? sensor_msgs::msg::NavSatStatus::STATUS_FIX
                                                                     : sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    if (r.sky() == nullptr)
    {
      // No sky traced: the exact position, as the Unity simulator gives it, the covariance unknown.
      fix.status.status            = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
      fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    }
    else if (solution.state == gnss::RtkState::NoFix)
    {
      fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    }
    else
    {
      fix.position_covariance[0]   = variance;
      fix.position_covariance[4]   = variance;
      fix.position_covariance[8]   = variance * 4.0;
      fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    }
    receiver.fix_publisher->publish(fix);

#ifdef MUJOCO_SIM_SENSORS_HAVE_GPS_MSGS
    gps_msgs::msg::GPSFix extended;
    extended.header                    = fix.header;
    extended.status.header             = fix.header;
    extended.status.status             = solution.state == gnss::RtkState::Fix      ? gps_msgs::msg::GPSStatus::STATUS_RTK_FIX
                                         : solution.state == gnss::RtkState::Float  ? gps_msgs::msg::GPSStatus::STATUS_RTK_FLOAT
                                         : solution.state == gnss::RtkState::Single ? gps_msgs::msg::GPSStatus::STATUS_FIX
                                                                                    : gps_msgs::msg::GPSStatus::STATUS_NO_FIX;
    extended.status.position_source    = gps_msgs::msg::GPSStatus::SOURCE_GPS;
    extended.status.motion_source      = gps_msgs::msg::GPSStatus::SOURCE_POINTS;
    extended.status.orientation_source = gps_msgs::msg::GPSStatus::SOURCE_NONE;
    if (const gnss::SkyView *sky = r.sky())
    {
      // As a real receiver's: a satellite in line of sight is used and visible (45 dB-Hz),
      // a reflected one visible only and weaker by the reflection's loss, a blocked one neither.
      for (const gnss::Satellite &satellite : sky->satellites)
      {
        const bool direct = satellite.visibility == gnss::Visibility::LineOfSight;
        if (!direct && satellite.visibility != gnss::Visibility::Nlos)
        {
          continue;
        }
        if (direct)
        {
          extended.status.satellite_used_prn.push_back(satellite.prn);
        }
        const double degrees = 180.0 / 3.14159265358979;
        extended.status.satellite_visible_prn.push_back(satellite.prn);
        extended.status.satellite_visible_z.push_back(static_cast<int>(std::lround(satellite.elevation * degrees)));
        extended.status.satellite_visible_azimuth.push_back(
            static_cast<int>(std::lround(std::fmod(satellite.azimuth * degrees + 360.0, 360.0))));
        extended.status.satellite_visible_snr.push_back(45 + static_cast<int>(std::lround(satellite.relative_power_db)));
      }
      extended.status.satellites_used    = static_cast<uint16_t>(extended.status.satellite_used_prn.size());
      extended.status.satellites_visible = static_cast<uint16_t>(extended.status.satellite_visible_prn.size());
    }
    extended.latitude  = r.latitude();
    extended.longitude = r.longitude();
    extended.altitude  = r.altitude();
    extended.track     = r.courseDegrees();
    extended.speed     = r.groundSpeed();
    extended.hdop      = solution.hdop;
    extended.pdop      = solution.pdop;
    // The model does not have the vertical and time parts: unknown (<= 0), not invented.
    extended.vdop = extended.tdop = extended.gdop = -1.0;
    // err_* are 95 % bounds; the model works with one sigma.
    extended.err_horz = 1.96 * solution.horizontal_sigma;
    extended.err_vert = 1.96 * solution.horizontal_sigma * 2.0;
    extended.err      = 1.96 * solution.horizontal_sigma * std::sqrt(5.0);
    extended.err_track = extended.err_speed = extended.err_climb = extended.err_time = -1.0;
    extended.err_pitch = extended.err_roll = extended.err_dip = -1.0;
    extended.position_covariance[0]   = variance;
    extended.position_covariance[4]   = variance;
    extended.position_covariance[8]   = variance * 4.0;
    extended.position_covariance_type = gps_msgs::msg::GPSFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    receiver.extended_fix_publisher->publish(extended);
#endif

#ifdef MUJOCO_SIM_SENSORS_HAVE_NMEA_MSGS
    // A receiver without a fix sends no sentence: gpsd's GGA parser takes the position
    // whatever the quality field says. The time in the sentences is the wall clock's (UTC).
    const gnss::FixQuality quality = gnss::qualityOf(solution.state);
    if (receiver.nmea_publisher && quality != gnss::FixQuality::NoFix)
    {
      const auto        now     = std::chrono::system_clock::now();
      const std::time_t seconds = std::chrono::system_clock::to_time_t(now);
      std::tm           broken{};
      gmtime_r(&seconds, &broken);
      gnss::UtcTime utc;
      utc.year        = broken.tm_year + 1900;
      utc.month       = broken.tm_mon + 1;
      utc.day         = broken.tm_mday;
      utc.hour        = broken.tm_hour;
      utc.minute      = broken.tm_min;
      utc.second      = broken.tm_sec;
      utc.millisecond = static_cast<int>(
          std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
      nmea_msgs::msg::Sentence sentence;
      sentence.header   = fix.header;
      sentence.sentence = gnss::nmeaGga(r.latitude(), r.longitude(), r.altitude(), quality, utc,
                                        solution.usable_satellites, solution.hdop);
      receiver.nmea_publisher->publish(sentence);
      sentence.sentence =
          gnss::nmeaRmc(r.latitude(), r.longitude(), quality, utc, r.groundSpeed(), r.courseDegrees());
      receiver.nmea_publisher->publish(sentence);
    }
#endif
  }
  rclcpp::Node *node_{nullptr};
  std::mutex   *lock_{nullptr};
  mjModel      *model_{nullptr};
  mjData       *data_{nullptr};
  long long     steps_{0};
  mujoco_sim::Overlay *overlay_{nullptr};
  uint32_t      seed_{1};
  std::map<std::string, Robot> robots_;
  std::vector<mjtNum>          ray_directions_, ray_distances_, ray_normals_;  // of the GNSS receivers' rays
  std::vector<int>             ray_geoms_;
};

}  // namespace

std::unique_ptr<mujoco_sim::Extension> makeGnssGuide() { return std::make_unique<GnssGuide>(); }

}  // namespace mujoco_ros2_sim_sensors
