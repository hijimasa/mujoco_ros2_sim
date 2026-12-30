// The GNSS receiver of the Unity simulator, in C++: <sensor type="gnss"> and
// <sensor type="gnss_sky_view"> of a robot's URDF.
//
// A port of the C# in UnitySensors (hijimasa/UnitySensors, commit 2547377, the one the
// simulator is built from): Sensors/GNSS/{GnssConstellation, GnssReflection, GnssNlosBias,
// CarrierLockTracker, RtkQualityModel, GNSSSensor, GnssSkyViewSensor, NmeaProtocol}.cs and
// Utils/Geometry/GeoCoordinateConverter.cs. What it models and why is in
// the Unity simulator's docs/GNSS-Receiver.md and GNSS-Sky-View-Sensor.md; the numbers and the order of the random draws are kept,
// so that the same seed gives the same sky and the same errors. A change there has to be
// made here as well.
//
// Nothing in here knows MuJoCo or ROS: the rays are cast by whoever calls (RayCaster).
// Directions and positions are in the world's frame, which is ENU: x east, y north, z up.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace mujoco_sim
{
namespace gnss
{

using Vec3 = std::array<double, 3>;

// <sensor type="gnss"> of the URDF, with the Unity simulator's defaults.
struct ReceiverSpec
{
  std::string link;
  double      rate_hz{5.0};
  double      origin_latitude{35.71020206575301};
  double      origin_longitude{139.81070039691542};
  double      origin_altitude{3.0};
  int         seed{20260914};
  double      reconvergence_sec{8.0};
  double      lock_seconds_for_fix{8.0};
  double      wrong_fix_probability{0.01};
  bool        start_converged{true};
  bool        stochastic_error{true};
  bool        publish_nmea{true};
};

// <sensor type="gnss_sky_view"> of the URDF.
struct SkyViewSpec
{
  std::string link;
  double      rate_hz{5.0};
  int         satellite_count{24};
  double      elevation_mask_deg{15.0};
  int         seed{1};
  double      max_range{500.0};
  bool        reflections{true};
  double      reflection_spacing_deg{2.5};
  double      reflection_loss_db{-13.0};
  bool        hit_triggers{false};  // sensor-only shapes (weeds, magnetic tape) block the sky too
};

// System.Random of .NET (the subtractive generator its seeded constructor has always had),
// so that a seed gives the numbers it gives in the Unity simulator.
class DotNetRandom
{
public:
  explicit DotNetRandom(int seed = 0);
  double nextDouble();

private:
  int seed_array_[56];
  int inext_{0}, inextp_{21};
};

enum class Visibility
{
  LineOfSight = 0,
  Blocked     = 1,
  Nlos        = 2,
  BelowMask   = 3,
};

struct Satellite
{
  uint16_t   prn{0};
  float      azimuth{0.0f};    // [rad] from north towards east
  float      elevation{0.0f};  // [rad] above the horizon
  Visibility visibility{Visibility::LineOfSight};
  float      excess_path_length{0.0f};  // [m], of a reflected path
  float      relative_power_db{0.0f};   // [dB] against a clean direct signal
  Vec3       reflection_point{0.0, 0.0, 0.0};
};

constexpr float kUnsolvableDop = 99.0f;

struct SkyView
{
  int                    usable_satellites{0};
  float                  hdop{kUnsolvableDop};
  float                  pdop{kUnsolvableDop};
  std::vector<Satellite> satellites;
};

// count satellites above the mask, uniform in solid angle on a golden-angle spiral.
std::vector<Satellite> generateConstellation(int count, float elevation_mask_rad, int seed);

// Unit vector towards a satellite (east, north, up).
Vec3 enuDirection(float azimuth_rad, float elevation_rad);

// HDOP and PDOP of the satellites in line of sight. False (and both 99) with fewer than
// four of them or when they lie in one plane.
bool computeDop(const std::vector<Satellite> &satellites, float &hdop, float &pdop);

// The one-bounce reflection search's maths.
int               rayCountForSpacing(float spacing_rad);
std::vector<Vec3> launchDirections(int count);  // over the upper hemisphere
Vec3              requiredSatelliteDirection(const Vec3 &launch, const Vec3 &normal);
double            excessPathLength(double distance, const Vec3 &launch, const Vec3 &satellite);

struct RayHit
{
  bool   hit{false};
  double distance{0.0};
  Vec3   normal{0.0, 0.0, 1.0};  // of the surface, towards the side the ray came from
};

// Rays from one point: directions (unit vectors) in, one hit for each out. Nothing farther
// than max_distance counts.
using RayCaster = std::function<void(const Vec3 &origin, const std::vector<Vec3> &directions, double max_distance,
                                     std::vector<RayHit> &hits)>;

// What the antenna sees of the sky: one ray for each satellite, and for the blocked ones a
// search for a path by one reflection.
class SkyTracer
{
public:
  explicit SkyTracer(const SkyViewSpec &spec);
  const SkyView &measure(const Vec3 &antenna, const RayCaster &cast);
  const SkyView &view() const { return view_; }

private:
  SkyViewSpec       spec_;
  SkyView           view_;
  std::vector<Vec3> satellite_directions_, launch_directions_;
  double            match_cosine_{1.0};
};

// For how long each satellite's carrier phase has been unbroken.
class CarrierLockTracker
{
public:
  void update(const std::vector<uint16_t> &line_of_sight_prns, float dt);
  int  lockedFor(float seconds) const;
  void reset() { lock_seconds_.clear(); }

private:
  std::map<uint16_t, float> lock_seconds_;
};

// Worst to best.
enum class RtkState
{
  NoFix  = 0,
  Single = 1,
  Float  = 2,
  Fix    = 3,
};

struct Solution
{
  RtkState state{RtkState::NoFix};
  double   error_east{0.0}, error_north{0.0};  // [m] all of it, on the reported position
  double   bias_east{0.0}, bias_north{0.0};    // the slowly drifting part
  double   nlos_east{0.0}, nlos_north{0.0};    // the part from reflected signals
  bool     wrong_fix{false};
  double   wrong_fix_east{0.0}, wrong_fix_north{0.0};
  int      usable_satellites{0};
  int      nlos_satellites{0};
  int      locked_satellites{0};
  float    hdop{kUnsolvableDop}, pdop{kUnsolvableDop};
  double   horizontal_sigma{100.0};  // [m] what the grade is worth, for the covariance
};

struct RtkGrade
{
  int   min_satellites;
  float max_hdop;
  float bias_sigma;      // [m]
  float bias_tau;        // [s]
  float white_sigma;     // [m]
  float nlos_scale;      // the share of the geometric NLOS displacement this grade shows
  float nlos_limit;      // [m] cap on it, 0 for none
  float reported_sigma;  // [m]
};

struct HorizontalBias
{
  double east{0.0}, north{0.0};
  bool   solved{false};
};

// Where the reflected satellites' longer pseudoranges put the fix.
HorizontalBias nlosBias(const std::vector<Satellite> &satellites);

class RtkQualityModel
{
public:
  RtkGrade fix{6, 2.5f, 0.010f, 2.0f, 0.008f, 0.05f, 0.048f, 0.02f};
  RtkGrade float_grade{5, 6.0f, 0.350f, 30.0f, 0.030f, 0.1f, 0.0f, 0.30f};
  RtkGrade single{4, 99.0f, 1.500f, 60.0f, 0.300f, 1.0f, 0.0f, 1.50f};
  float    reconvergence_seconds{8.0f};
  float    lock_seconds_for_fix{8.0f};
  bool     start_converged{true};
  bool     stochastic_error{true};
  float    wrong_fix_probability{0.01f};
  float    wrong_fix_min_offset{0.08f};
  float    wrong_fix_max_offset{0.40f};

  explicit RtkQualityModel(int seed = 20260914) { reset(seed); }
  void     reset(int seed);
  // satellites_locked: how many have held their carrier long enough, or negative when that
  // is not known (the one timer decides then).
  Solution update(int usable_satellites, float hdop, float pdop, const std::vector<Satellite> *satellites, float dt,
                  int satellites_locked);
  RtkState state() const { return state_; }

private:
  const RtkGrade &gradeOf(RtkState state) const;
  void            resolveAmbiguities();
  double          nextGaussian();

  RtkState     state_{RtkState::Fix};
  float        fix_lock_seconds_{0.0f};
  double       bias_east_{0.0}, bias_north_{0.0};
  bool         wrong_fix_{false};
  double       wrong_fix_east_{0.0}, wrong_fix_north_{0.0};
  DotNetRandom random_;
  double       spare_gaussian_{0.0};
  bool         has_spare_gaussian_{false};
};

// Geodetic position of an ENU offset from an origin and back: the Gauss-Krueger projection
// about the origin (GRS80, scale 0.9999 on the origin's meridian).
class GeoConverter
{
public:
  GeoConverter(double origin_latitude, double origin_longitude, double origin_altitude);
  void fromEnu(double east, double north, double up, double &latitude, double &longitude, double &altitude) const;
  void toEnu(double latitude, double longitude, double altitude, double &east, double &north, double &up) const;

private:
  double latitude0_, longitude0_, altitude0_;
};

struct UtcTime
{
  int year{1970}, month{1}, day{1}, hour{0}, minute{0}, second{0}, millisecond{0};
};

enum class FixQuality
{
  NoFix        = 0,
  Standard     = 1,
  Differential = 2,
  RtkFix       = 4,
  RtkFloat     = 5,
};

// NMEA 0183 sentences with their checksum, without the CR LF.
std::string nmeaChecksum(const std::string &payload);
std::string nmeaGga(double latitude, double longitude, double altitude, FixQuality quality, const UtcTime &utc,
                    int satellites, double hdop);
std::string nmeaRmc(double latitude, double longitude, FixQuality quality, const UtcTime &utc,
                    double speed_metres_per_second, double course_degrees);
FixQuality  qualityOf(RtkState state);

// The receiver: the antenna's position, degraded as the surroundings would degrade it.
// Without a sky (no gnss_sky_view on the same link) it reports the exact position.
class Receiver
{
public:
  Receiver(const ReceiverSpec &spec, const SkyViewSpec *sky);
  // One epoch at simulation time 'now' [s] with the antenna at 'antenna'.
  void update(const Vec3 &antenna, double now, const RayCaster &cast);

  const ReceiverSpec &spec() const { return spec_; }
  double              latitude() const { return latitude_; }
  double              longitude() const { return longitude_; }
  double              altitude() const { return altitude_; }
  const Solution     &solution() const { return solution_; }
  const SkyView      *sky() const { return has_sky_ ? &tracer_.view() : nullptr; }
  double              groundSpeed() const { return ground_speed_; }      // [m/s], from successive fixes
  double              courseDegrees() const { return course_degrees_; }  // clockwise from north

private:
  void updateMotion(const Vec3 &antenna, double error_east, double error_north, double dt);

  ReceiverSpec       spec_;
  bool               has_sky_;
  SkyTracer          tracer_;
  double             sky_period_{0.2}, last_sky_{-1.0};
  RtkQualityModel    model_;
  CarrierLockTracker carrier_lock_;
  GeoConverter       converter_;
  Solution           solution_;
  double             latitude_{0.0}, longitude_{0.0}, altitude_{0.0};
  double             last_measured_{-1.0};
  double             ground_speed_{0.0}, course_degrees_{0.0};
  Vec3               previous_reported_{0.0, 0.0, 0.0};
  bool               has_previous_reported_{false};
};

}  // namespace gnss
}  // namespace mujoco_sim
