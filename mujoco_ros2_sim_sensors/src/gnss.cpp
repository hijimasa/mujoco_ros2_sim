// See gnss.hpp: a port of the Unity simulator's GNSS receiver (UnitySensors 2547377).
// Where the C# works in single precision (Mathf) this does too, so that a seed gives the
// same sky.
#include "mujoco_ros2_sim_sensors/gnss.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace mujoco_sim
{
namespace gnss
{
namespace
{

const float  kPi          = 3.14159274f;         // Mathf.PI
const float  kGoldenAngle = 2.39996322972865332f;
const double kPiDouble    = 3.14159265358979323846;
const int    kCandidatesPerSatellite = 4;

float repeat(float t, float length)  // Mathf.Repeat
{
  return std::min(std::max(t - std::floor(t / length) * length, 0.0f), length);
}

double dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

std::string fixed(double value, int decimals)
{
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
  return buffer;
}

// Degrees as NMEA's ddmm.mmmmmm / dddmm.mmmmmm.
std::string degreesMinutes(double degrees, int degree_digits)
{
  const double absolute = std::fabs(degrees);
  const int    whole    = static_cast<int>(absolute);
  const double minutes  = (absolute - whole) * 60.0;
  char         buffer[48];
  std::snprintf(buffer, sizeof(buffer), "%0*d%09.6f", degree_digits, whole, minutes);
  return buffer;
}

std::string utcOfDay(const UtcTime &utc)
{
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%02d%02d%02d.%03d", utc.hour, utc.minute, utc.second, utc.millisecond);
  return buffer;
}

std::string wrap(const std::string &payload) { return "$" + payload + "*" + nmeaChecksum(payload); }

double atanhOf(double x) { return 0.5 * std::log((1.0 + x) / (1.0 - x)); }

// The series of the projection, shared by both directions.
struct Projection
{
  double n, scale, origin_arc;  // third flattening; the scaled radius; the meridian arc to the origin
  double a[6];

  explicit Projection(double latitude0_rad)
  {
    const double semi_major = 6378137.0, inverse_flattening = 298.257222101, scale_factor = 0.9999;
    n    = 1.0 / (2.0 * inverse_flattening - 1.0);
    a[0] = 1.0 + std::pow(n, 2) / 4.0 + std::pow(n, 4) / 64.0;
    a[1] = -3.0 / 2.0 * (n - std::pow(n, 3) / 8.0 - std::pow(n, 5) / 64.0);
    a[2] = 15.0 / 16.0 * (std::pow(n, 2) - std::pow(n, 4) / 4.0);
    a[3] = -35.0 / 48.0 * (std::pow(n, 3) - 5.0 / 16.0 * std::pow(n, 5));
    a[4] = 315.0 / 512.0 * std::pow(n, 4);
    a[5] = -693.0 / 1280.0 * std::pow(n, 5);
    scale = scale_factor * semi_major / (1.0 + n) * a[0];
    double sum = 0.0;
    for (int j = 1; j <= 5; ++j)
    {
      sum += a[j] * std::sin(2 * j * latitude0_rad);
    }
    origin_arc = scale_factor * semi_major / (1.0 + n) * (a[0] * latitude0_rad + sum);
  }
};

}  // namespace

// ---- System.Random -------------------------------------------------------------------

DotNetRandom::DotNetRandom(int seed)
{
  const int big         = INT_MAX;
  const int subtraction = (seed == INT_MIN) ? INT_MAX : std::abs(seed);
  int       mj          = 161803398 - subtraction;
  int       mk          = 1;
  std::fill(std::begin(seed_array_), std::end(seed_array_), 0);
  seed_array_[55] = mj;
  for (int i = 1; i < 55; ++i)
  {
    const int ii    = (21 * i) % 55;
    seed_array_[ii] = mk;
    mk              = mj - mk;
    if (mk < 0)
    {
      mk += big;
    }
    mj = seed_array_[ii];
  }
  for (int k = 1; k < 5; ++k)
  {
    for (int i = 1; i < 56; ++i)
    {
      seed_array_[i] -= seed_array_[1 + (i + 30) % 55];
      if (seed_array_[i] < 0)
      {
        seed_array_[i] += big;
      }
    }
  }
  inext_  = 0;
  inextp_ = 21;
}

double DotNetRandom::nextDouble()
{
  const int big = INT_MAX;
  if (++inext_ >= 56) { inext_ = 1; }
  if (++inextp_ >= 56) { inextp_ = 1; }
  int value = seed_array_[inext_] - seed_array_[inextp_];
  if (value == big) { --value; }
  if (value < 0) { value += big; }
  seed_array_[inext_] = value;
  return value * (1.0 / big);
}

// ---- the sky -------------------------------------------------------------------------

std::vector<Satellite> generateConstellation(int count, float elevation_mask_rad, int seed)
{
  count              = std::max(0, count);
  elevation_mask_rad = std::min(std::max(elevation_mask_rad, 0.0f), 0.5f * kPi - 1e-3f);
  std::vector<Satellite> satellites(static_cast<size_t>(count));
  if (count == 0)
  {
    return satellites;
  }
  const float  sin_mask = std::sin(elevation_mask_rad);
  DotNetRandom random(seed);
  const float  azimuth_offset   = static_cast<float>(random.nextDouble()) * 2.0f * kPi;
  const float  elevation_jitter = static_cast<float>(random.nextDouble());
  for (int i = 0; i < count; ++i)
  {
    const float t             = (static_cast<float>(i) + elevation_jitter) / static_cast<float>(count);
    const float sin_elevation = sin_mask + t * (1.0f - sin_mask);
    Satellite  &satellite     = satellites[static_cast<size_t>(i)];
    satellite.prn             = static_cast<uint16_t>(i + 1);
    satellite.elevation       = std::asin(std::min(std::max(sin_elevation, -1.0f), 1.0f));
    satellite.azimuth         = repeat(azimuth_offset + static_cast<float>(i) * kGoldenAngle, 2.0f * kPi);
  }
  return satellites;
}

Vec3 enuDirection(float azimuth_rad, float elevation_rad)
{
  const float cos_elevation = std::cos(elevation_rad);
  return {static_cast<double>(cos_elevation * std::sin(azimuth_rad)),
          static_cast<double>(cos_elevation * std::cos(azimuth_rad)), static_cast<double>(std::sin(elevation_rad))};
}

bool computeDop(const std::vector<Satellite> &satellites, float &hdop, float &pdop)
{
  hdop = kUnsolvableDop;
  pdop = kUnsolvableDop;
  double normal[4][4] = {};
  int    usable       = 0;
  for (const Satellite &satellite : satellites)
  {
    if (satellite.visibility != Visibility::LineOfSight)
    {
      continue;
    }
    ++usable;
    const Vec3   enu    = enuDirection(satellite.azimuth, satellite.elevation);
    const double row[4] = {-enu[0], -enu[1], -enu[2], 1.0};
    for (int r = 0; r < 4; ++r)
    {
      for (int c = 0; c < 4; ++c)
      {
        normal[r][c] += row[r] * row[c];
      }
    }
  }
  if (usable < 4)
  {
    return false;
  }
  // Gauss-Jordan inverse with partial pivoting.
  double work[4][8] = {};
  for (int r = 0; r < 4; ++r)
  {
    for (int c = 0; c < 4; ++c)
    {
      work[r][c] = normal[r][c];
    }
    work[r][4 + r] = 1.0;
  }
  for (int col = 0; col < 4; ++col)
  {
    int pivot = col;
    for (int r = col + 1; r < 4; ++r)
    {
      if (std::fabs(work[r][col]) > std::fabs(work[pivot][col]))
      {
        pivot = r;
      }
    }
    if (std::fabs(work[pivot][col]) < 1e-12)
    {
      return false;  // the satellites lie in one plane
    }
    if (pivot != col)
    {
      for (int c = 0; c < 8; ++c)
      {
        std::swap(work[col][c], work[pivot][c]);
      }
    }
    const double scale = 1.0 / work[col][col];
    for (int c = 0; c < 8; ++c)
    {
      work[col][c] *= scale;
    }
    for (int r = 0; r < 4; ++r)
    {
      const double factor = work[r][col];
      if (r == col || factor == 0.0)
      {
        continue;
      }
      for (int c = 0; c < 8; ++c)
      {
        work[r][c] -= factor * work[col][c];
      }
    }
  }
  const double horizontal = work[0][4] + work[1][5];
  const double position   = horizontal + work[2][6];
  if (horizontal < 0.0 || position < 0.0 || std::isnan(position))
  {
    return false;
  }
  hdop = static_cast<float>(std::sqrt(horizontal));
  pdop = static_cast<float>(std::sqrt(position));
  return true;
}

int rayCountForSpacing(float spacing_rad)
{
  spacing_rad = std::max(spacing_rad, 1e-3f);
  return std::max(1, static_cast<int>(std::ceil(2.0f * kPi / (spacing_rad * spacing_rad))));
}

std::vector<Vec3> launchDirections(int count)
{
  std::vector<Vec3> directions(static_cast<size_t>(std::max(0, count)));
  for (int i = 0; i < count; ++i)
  {
    const float sin_elevation = (static_cast<float>(i) + 0.5f) / static_cast<float>(count);
    const float cos_elevation = std::sqrt(std::max(0.0f, 1.0f - sin_elevation * sin_elevation));
    const float azimuth       = static_cast<float>(i) * kGoldenAngle;
    directions[static_cast<size_t>(i)] = {static_cast<double>(cos_elevation * std::sin(azimuth)),
                                          static_cast<double>(cos_elevation * std::cos(azimuth)),
                                          static_cast<double>(sin_elevation)};
  }
  return directions;
}

Vec3 requiredSatelliteDirection(const Vec3 &launch, const Vec3 &normal)
{
  const double twice = 2.0 * dot(launch, normal);
  return {launch[0] - twice * normal[0], launch[1] - twice * normal[1], launch[2] - twice * normal[2]};
}

double excessPathLength(double distance, const Vec3 &launch, const Vec3 &satellite)
{
  return distance * (1.0 - dot(launch, satellite));
}

SkyTracer::SkyTracer(const SkyViewSpec &spec) : spec_(spec)
{
  spec_.satellite_count        = std::max(0, spec_.satellite_count);
  spec_.elevation_mask_deg     = std::min(std::max(spec_.elevation_mask_deg, 0.0), 60.0);
  spec_.max_range              = std::max(1.0, spec_.max_range);
  spec_.reflection_spacing_deg = std::min(std::max(spec_.reflection_spacing_deg, 0.5), 10.0);
  spec_.reflection_loss_db     = std::min(0.0, spec_.reflection_loss_db);
  const float degrees          = kPi / 180.0f;
  view_.satellites =
      generateConstellation(spec_.satellite_count, static_cast<float>(spec_.elevation_mask_deg) * degrees, spec_.seed);
  for (const Satellite &satellite : view_.satellites)
  {
    satellite_directions_.push_back(enuDirection(satellite.azimuth, satellite.elevation));
  }
  if (spec_.reflections && !view_.satellites.empty())
  {
    const float spacing = static_cast<float>(spec_.reflection_spacing_deg) * degrees;
    launch_directions_  = launchDirections(rayCountForSpacing(spacing));
    // A reflected direction is spread about as widely as the launch grid: a match a little
    // wider than one cell is taken.
    match_cosine_ = static_cast<double>(std::cos(1.5f * spacing));
  }
}

const SkyView &SkyTracer::measure(const Vec3 &antenna, const RayCaster &cast)
{
  std::vector<Satellite> working = view_.satellites;
  std::vector<RayHit>    hits;
  cast(antenna, satellite_directions_, spec_.max_range, hits);
  int usable = 0, blocked = 0;
  for (size_t i = 0; i < working.size(); ++i)
  {
    const bool hit                = i < hits.size() && hits[i].hit;
    working[i].visibility         = hit ? Visibility::Blocked : Visibility::LineOfSight;
    working[i].excess_path_length = 0.0f;
    working[i].relative_power_db  = 0.0f;
    working[i].reflection_point   = {0.0, 0.0, 0.0};
    (hit ? blocked : usable) += 1;
  }
  // The DOP is of the clean signals only: a satellite reached by reflection must never
  // make the geometry look better.
  float hdop, pdop;
  computeDop(working, hdop, pdop);

  if (blocked > 0 && !launch_directions_.empty())
  {
    // The sweep: where a ray strikes a surface from its front, the satellite direction that
    // path would have come from; kept for a blocked satellite it matches, the four shortest.
    const double        none = std::numeric_limits<double>::infinity();
    std::vector<double> candidate_excess(working.size() * kCandidatesPerSatellite, none);
    std::vector<Vec3>   candidate_point(working.size() * kCandidatesPerSatellite);
    cast(antenna, launch_directions_, spec_.max_range, hits);
    for (size_t i = 0; i < launch_directions_.size() && i < hits.size(); ++i)
    {
      if (!hits[i].hit)
      {
        continue;
      }
      const Vec3 &launch = launch_directions_[i];
      const Vec3 &normal = hits[i].normal;
      if (dot(launch, normal) >= 0.0)
      {
        continue;
      }
      const Vec3 required = requiredSatelliteDirection(launch, normal);
      for (size_t s = 0; s < working.size(); ++s)
      {
        if (working[s].visibility != Visibility::Blocked || dot(required, satellite_directions_[s]) < match_cosine_)
        {
          continue;
        }
        const double excess = excessPathLength(hits[i].distance, launch, satellite_directions_[s]);
        // The point lifted off the surface, so that the ray on to the sky does not start in it.
        const Vec3 point{antenna[0] + launch[0] * hits[i].distance + normal[0] * 0.01,
                         antenna[1] + launch[1] * hits[i].distance + normal[1] * 0.01,
                         antenna[2] + launch[2] * hits[i].distance + normal[2] * 0.01};
        const size_t base = s * kCandidatesPerSatellite;
        for (size_t k = 0; k < kCandidatesPerSatellite; ++k)
        {
          if (excess >= candidate_excess[base + k])
          {
            continue;
          }
          for (size_t shift = kCandidatesPerSatellite - 1; shift > k; --shift)
          {
            candidate_excess[base + shift] = candidate_excess[base + shift - 1];
            candidate_point[base + shift]  = candidate_point[base + shift - 1];
          }
          candidate_excess[base + k] = excess;
          candidate_point[base + k]  = point;
          break;
        }
        break;  // one candidate for a hit; another hit will serve another satellite
      }
    }
    // From each candidate on to its satellite: the shortest path with an open sky is taken.
    std::vector<RayHit> onward;
    for (size_t s = 0; s < working.size(); ++s)
    {
      for (size_t k = 0; k < kCandidatesPerSatellite && working[s].visibility == Visibility::Blocked; ++k)
      {
        const size_t slot = s * kCandidatesPerSatellite + k;
        if (std::isinf(candidate_excess[slot]))
        {
          break;
        }
        cast(candidate_point[slot], {satellite_directions_[s]}, spec_.max_range, onward);
        if (!onward.empty() && onward[0].hit)
        {
          continue;
        }
        working[s].visibility         = Visibility::Nlos;
        working[s].excess_path_length = static_cast<float>(candidate_excess[slot]);
        working[s].relative_power_db  = static_cast<float>(spec_.reflection_loss_db);
        working[s].reflection_point   = candidate_point[slot];
      }
    }
  }
  view_.satellites        = working;
  view_.usable_satellites = usable;
  view_.hdop              = hdop;
  view_.pdop              = pdop;
  return view_;
}

// ---- the receiver --------------------------------------------------------------------

void CarrierLockTracker::update(const std::vector<uint16_t> &line_of_sight_prns, float dt)
{
  if (!(dt > 0.0f))
  {
    dt = 0.0f;
  }
  // Entries are kept, at zero, when a satellite is lost.
  for (auto &entry : lock_seconds_)
  {
    if (std::find(line_of_sight_prns.begin(), line_of_sight_prns.end(), entry.first) == line_of_sight_prns.end())
    {
      entry.second = 0.0f;
    }
  }
  for (uint16_t prn : line_of_sight_prns)
  {
    const auto it = lock_seconds_.find(prn);
    lock_seconds_[prn] = it != lock_seconds_.end() ? it->second + dt : dt;
  }
}

int CarrierLockTracker::lockedFor(float seconds) const
{
  int count = 0;
  for (const auto &entry : lock_seconds_)
  {
    count += entry.second >= seconds ? 1 : 0;
  }
  return count;
}

HorizontalBias nlosBias(const std::vector<Satellite> &satellites)
{
  HorizontalBias bias;
  double         a[4][4] = {}, b[4] = {};
  int            tracked  = 0;
  bool           any_bias = false;
  for (const Satellite &satellite : satellites)
  {
    double pseudorange_bias;
    if (satellite.visibility == Visibility::LineOfSight)
    {
      pseudorange_bias = 0.0;
    }
    else if (satellite.visibility == Visibility::Nlos)
    {
      pseudorange_bias = satellite.excess_path_length;
      any_bias         = true;
    }
    else
    {
      continue;  // blocked outright, or below the mask
    }
    ++tracked;
    const float  cos_elevation = std::cos(satellite.elevation);
    const double east          = cos_elevation * std::sin(satellite.azimuth);
    const double north         = cos_elevation * std::cos(satellite.azimuth);
    const double up            = std::sin(satellite.elevation);
    const double row[4]        = {-east, -north, -up, 1.0};  // the last: the receiver's clock
    for (int r = 0; r < 4; ++r)
    {
      for (int c = 0; c < 4; ++c)
      {
        a[r][c] += row[r] * row[c];
      }
      b[r] += row[r] * pseudorange_bias;
    }
  }
  if (tracked < 4)
  {
    return bias;
  }
  if (!any_bias)
  {
    bias.solved = true;
    return bias;
  }
  // Gaussian elimination with partial pivoting.
  for (int col = 0; col < 4; ++col)
  {
    int pivot = col;
    for (int row = col + 1; row < 4; ++row)
    {
      if (std::fabs(a[row][col]) > std::fabs(a[pivot][col]))
      {
        pivot = row;
      }
    }
    if (std::fabs(a[pivot][col]) < 1e-12)
    {
      return bias;
    }
    if (pivot != col)
    {
      for (int c = 0; c < 4; ++c)
      {
        std::swap(a[pivot][c], a[col][c]);
      }
      std::swap(b[pivot], b[col]);
    }
    const double inverse_pivot = 1.0 / a[col][col];
    for (int row = col + 1; row < 4; ++row)
    {
      const double factor = a[row][col] * inverse_pivot;
      if (factor == 0.0)
      {
        continue;
      }
      for (int c = col; c < 4; ++c)
      {
        a[row][c] -= factor * a[col][c];
      }
      b[row] -= factor * b[col];
    }
  }
  double x[4] = {};
  for (int row = 3; row >= 0; --row)
  {
    double sum = b[row];
    for (int c = row + 1; c < 4; ++c)
    {
      sum -= a[row][c] * x[c];
    }
    x[row] = sum / a[row][row];
  }
  bias.east   = x[0];
  bias.north  = x[1];
  bias.solved = true;
  return bias;
}

void RtkQualityModel::reset(int seed)
{
  random_             = DotNetRandom(seed);
  has_spare_gaussian_ = false;
  bias_east_ = bias_north_ = 0.0;
  wrong_fix_               = false;
  wrong_fix_east_ = wrong_fix_north_ = 0.0;
  if (start_converged)
  {
    state_            = RtkState::Fix;
    fix_lock_seconds_ = reconvergence_seconds;
  }
  else
  {
    state_            = RtkState::Float;
    fix_lock_seconds_ = 0.0f;
  }
}

const RtkGrade &RtkQualityModel::gradeOf(RtkState state) const
{
  switch (state)
  {
    case RtkState::Fix:
      return fix;
    case RtkState::Float:
      return float_grade;
    default:
      // Without a fix the error goes on drifting as a single-point one would, so that the
      // solution comes back where it plausibly wandered to.
      return single;
  }
}

void RtkQualityModel::resolveAmbiguities()
{
  if (random_.nextDouble() >= wrong_fix_probability)
  {
    wrong_fix_      = false;
    wrong_fix_east_ = wrong_fix_north_ = 0.0;
    return;
  }
  // The wrong integers: an offset that stays for as long as this fix lasts.
  const double magnitude =
      wrong_fix_min_offset + random_.nextDouble() * std::max(0.0, static_cast<double>(wrong_fix_max_offset - wrong_fix_min_offset));
  const double bearing = 2.0 * kPiDouble * random_.nextDouble();
  wrong_fix_           = true;
  wrong_fix_east_      = magnitude * std::sin(bearing);
  wrong_fix_north_     = magnitude * std::cos(bearing);
}

double RtkQualityModel::nextGaussian()  // Box-Muller
{
  if (has_spare_gaussian_)
  {
    has_spare_gaussian_ = false;
    return spare_gaussian_;
  }
  double u1;
  do
  {
    u1 = random_.nextDouble();
  } while (u1 <= std::numeric_limits<double>::denorm_min());
  const double u2        = random_.nextDouble();
  const double magnitude = std::sqrt(-2.0 * std::log(u1));
  spare_gaussian_        = magnitude * std::sin(2.0 * kPiDouble * u2);
  has_spare_gaussian_    = true;
  return magnitude * std::cos(2.0 * kPiDouble * u2);
}

Solution RtkQualityModel::update(int usable_satellites, float hdop, float pdop,
                                 const std::vector<Satellite> *satellites, float dt, int satellites_locked)
{
  if (!(dt > 0.0f))
  {
    dt = 0.0f;
  }
  // The sky sets the ceiling; resolving the ambiguities decides whether it is reached.
  RtkState ceiling = RtkState::NoFix;
  if (usable_satellites >= fix.min_satellites && hdop <= fix.max_hdop)
  {
    ceiling = RtkState::Fix;
  }
  else if (usable_satellites >= float_grade.min_satellites && hdop <= float_grade.max_hdop)
  {
    ceiling = RtkState::Float;
  }
  else if (usable_satellites >= single.min_satellites)
  {
    ceiling = RtkState::Single;
  }
  const RtkState previous = state_;
  if (ceiling == RtkState::Fix)
  {
    fix_lock_seconds_ += dt;
    const bool resolved = satellites_locked >= 0 ? satellites_locked >= fix.min_satellites
                                                 : fix_lock_seconds_ >= reconvergence_seconds;
    state_ = resolved ? RtkState::Fix : RtkState::Float;
  }
  else
  {
    fix_lock_seconds_ = 0.0f;
    state_            = ceiling;
  }
  if (state_ == RtkState::Fix)
  {
    if (previous != RtkState::Fix)
    {
      resolveAmbiguities();
    }
  }
  else if (wrong_fix_)
  {
    wrong_fix_      = false;
    wrong_fix_east_ = wrong_fix_north_ = 0.0;
  }

  const RtkGrade &grade = gradeOf(state_);
  // First-order Gauss-Markov, discretised exactly; the bias carries over a change of grade.
  const double decay = grade.bias_tau > 0.0f ? std::exp(-dt / grade.bias_tau) : 0.0;
  const double sigma = stochastic_error ? grade.bias_sigma : 0.0f;
  const double drive = sigma * std::sqrt(std::max(0.0, 1.0 - decay * decay));
  bias_east_         = decay * bias_east_ + drive * nextGaussian();
  bias_north_        = decay * bias_north_ + drive * nextGaussian();

  Solution solution;
  solution.state             = state_;
  solution.bias_east         = bias_east_;
  solution.bias_north        = bias_north_;
  solution.usable_satellites = usable_satellites;
  solution.hdop              = hdop;
  solution.pdop              = pdop;
  solution.locked_satellites = satellites_locked;
  solution.horizontal_sigma  = grade.reported_sigma;
  solution.wrong_fix         = wrong_fix_;
  solution.wrong_fix_east    = wrong_fix_east_;
  solution.wrong_fix_north   = wrong_fix_north_;
  if (satellites && grade.nlos_scale > 0.0f)
  {
    for (const Satellite &satellite : *satellites)
    {
      solution.nlos_satellites += satellite.visibility == Visibility::Nlos ? 1 : 0;
    }
    const HorizontalBias bias = nlosBias(*satellites);
    if (bias.solved)
    {
      double east = grade.nlos_scale * bias.east, north = grade.nlos_scale * bias.north;
      if (grade.nlos_limit > 0.0f)
      {
        const double magnitude = std::sqrt(east * east + north * north);
        if (magnitude > grade.nlos_limit)
        {
          east *= grade.nlos_limit / magnitude;
          north *= grade.nlos_limit / magnitude;
        }
      }
      solution.nlos_east  = east;
      solution.nlos_north = north;
    }
  }
  const double white   = stochastic_error ? grade.white_sigma : 0.0f;
  solution.error_east  = bias_east_ + white * nextGaussian() + solution.nlos_east + wrong_fix_east_;
  solution.error_north = bias_north_ + white * nextGaussian() + solution.nlos_north + wrong_fix_north_;
  return solution;
}

// ---- geodetic ------------------------------------------------------------------------

GeoConverter::GeoConverter(double origin_latitude, double origin_longitude, double origin_altitude)
  : latitude0_(origin_latitude), longitude0_(origin_longitude), altitude0_(origin_altitude)
{
}

void GeoConverter::fromEnu(double east, double north, double up, double &latitude, double &longitude,
                           double &altitude) const
{
  const double     radians = kPiDouble / 180.0;
  const Projection p(latitude0_ * radians);
  const double     n   = p.n;
  const double     xi  = (north + p.origin_arc) / p.scale;
  const double     eta = east / p.scale;
  double           beta[6] = {};
  beta[1] = 1.0 / 2.0 * n - 2.0 / 3.0 * std::pow(n, 2) + 37.0 / 96.0 * std::pow(n, 3) - 1.0 / 360.0 * std::pow(n, 4) -
            81.0 / 512.0 * std::pow(n, 5);
  beta[2] = 1.0 / 48.0 * std::pow(n, 2) + 1.0 / 15.0 * std::pow(n, 3) - 437.0 / 1440.0 * std::pow(n, 4) +
            46.0 / 105.0 * std::pow(n, 5);
  beta[3] = 17.0 / 480.0 * std::pow(n, 3) - 37.0 / 840.0 * std::pow(n, 4) - 209.0 / 4480.0 * std::pow(n, 5);
  beta[4] = 4397.0 / 161280.0 * std::pow(n, 4) - 11.0 / 504.0 * std::pow(n, 5);
  beta[5] = 4583.0 / 161280.0 * std::pow(n, 5);
  double xi2 = 0.0, eta2 = 0.0;
  for (int j = 1; j <= 5; ++j)
  {
    xi2 += beta[j] * std::sin(2 * j * xi) * std::cosh(2 * j * eta);
    eta2 += beta[j] * std::cos(2 * j * xi) * std::sinh(2 * j * eta);
  }
  xi2  = xi - xi2;
  eta2 = eta - eta2;
  const double chi = std::asin(std::sin(xi2) / std::cosh(eta2));
  double       delta[7] = {};
  delta[1] = 2.0 * n - 2.0 / 3.0 * std::pow(n, 2) - 2.0 * std::pow(n, 3) + 116.0 / 45.0 * std::pow(n, 4) +
             26.0 / 45.0 * std::pow(n, 5) - 2854.0 / 675.0 * std::pow(n, 6);
  delta[2] = 7.0 / 3.0 * std::pow(n, 2) - 8.0 / 5.0 * std::pow(n, 3) - 227.0 / 45.0 * std::pow(n, 4) +
             2704.0 / 315.0 * std::pow(n, 5) + 2323.0 / 945.0 * std::pow(n, 6);
  delta[3] = 56.0 / 15.0 * std::pow(n, 3) - 136.0 / 35.0 * std::pow(n, 4) - 1262.0 / 105.0 * std::pow(n, 5) +
             73814.0 / 2835.0 * std::pow(n, 6);
  delta[4] = 4279.0 / 630.0 * std::pow(n, 4) - 332.0 / 35.0 * std::pow(n, 5) - 399572.0 / 14175.0 * std::pow(n, 6);
  delta[5] = 4174.0 / 315.0 * std::pow(n, 5) - 144838.0 / 6237.0 * std::pow(n, 6);
  delta[6] = 601676.0 / 22275.0 * std::pow(n, 6);
  double lat = chi;
  for (int j = 1; j <= 6; ++j)
  {
    lat += delta[j] * std::sin(2 * j * chi);
  }
  latitude  = lat / radians;
  longitude = (longitude0_ * radians + std::atan(std::sinh(eta2) / std::cos(xi2))) / radians;
  altitude  = up + altitude0_;
}

void GeoConverter::toEnu(double latitude, double longitude, double altitude, double &east, double &north,
                         double &up) const
{
  const double     radians = kPiDouble / 180.0;
  const Projection p(latitude0_ * radians);
  const double     n   = p.n;
  const double     lat = latitude * radians, lon = longitude * radians, lon0 = longitude0_ * radians;
  const double     t =
      std::sinh(atanhOf(std::sin(lat)) - (2.0 * std::sqrt(n)) / (1.0 + n) * atanhOf(2.0 * std::sqrt(n) / (1.0 + n) * std::sin(lat)));
  const double tb  = std::sqrt(1.0 + t * t);
  const double xi  = std::atan(t / std::cos(lon - lon0));
  const double eta = atanhOf(std::sin(lon - lon0) / tb);
  double       alpha[6] = {};
  alpha[1] = 1.0 / 2.0 * n - 2.0 / 3.0 * std::pow(n, 2) + 5.0 / 16.0 * std::pow(n, 3) + 41.0 / 180.0 * std::pow(n, 4) -
             127.0 / 288.0 * std::pow(n, 5);
  alpha[2] = 13.0 / 48.0 * std::pow(n, 2) - 3.0 / 5.0 * std::pow(n, 3) + 557.0 / 1440.0 * std::pow(n, 4) +
             281.0 / 630.0 * std::pow(n, 5);
  alpha[3] = 61.0 / 240.0 * std::pow(n, 3) - 103.0 / 140.0 * std::pow(n, 4) + 15061.0 / 26880.0 * std::pow(n, 5);
  alpha[4] = 49561.0 / 161280.0 * std::pow(n, 4) - 179.0 / 168.0 * std::pow(n, 5);
  alpha[5] = 34729.0 / 80640.0 * std::pow(n, 5);
  double x = 0.0, z = 0.0;
  for (int j = 1; j <= 5; ++j)
  {
    z += alpha[j] * std::sin(2 * j * xi) * std::cosh(2 * j * eta);
    x += alpha[j] * std::cos(2 * j * xi) * std::sinh(2 * j * eta);
  }
  east  = p.scale * (eta + x);
  north = p.scale * (xi + z) - p.origin_arc;
  up    = altitude - altitude0_;
}

// ---- NMEA ----------------------------------------------------------------------------

std::string nmeaChecksum(const std::string &payload)
{
  int sum = 0;
  for (char c : payload)
  {
    sum ^= static_cast<unsigned char>(c);
  }
  char buffer[8];
  std::snprintf(buffer, sizeof(buffer), "%02X", sum);
  return buffer;
}

// The altitude is the height above the ellipsoid, with a geoid separation of zero: what
// reads the sentence adds the two.
std::string nmeaGga(double latitude, double longitude, double altitude, FixQuality quality, const UtcTime &utc,
                    int satellites, double hdop)
{
  char count[16];
  std::snprintf(count, sizeof(count), "%02d", satellites);
  return wrap("GPGGA," + utcOfDay(utc) + "," + degreesMinutes(latitude, 2) + "," + (latitude >= 0.0 ? "N" : "S") + "," +
              degreesMinutes(longitude, 3) + "," + (longitude >= 0.0 ? "E" : "W") + "," +
              std::to_string(static_cast<int>(quality)) + "," + count + "," + fixed(hdop, 2) + "," + fixed(altitude, 3) +
              ",M,0.000,M,,");
}

std::string nmeaRmc(double latitude, double longitude, FixQuality quality, const UtcTime &utc,
                    double speed_metres_per_second, double course_degrees)
{
  const char *status = quality == FixQuality::NoFix ? "V" : "A";
  const char *mode   = quality == FixQuality::RtkFix         ? "R"
                       : quality == FixQuality::RtkFloat     ? "F"
                       : quality == FixQuality::Differential ? "D"
                       : quality == FixQuality::NoFix        ? "N"
                                                             : "A";
  char date[16];
  std::snprintf(date, sizeof(date), "%02d%02d%02d", utc.day, utc.month, utc.year % 100);
  return wrap("GPRMC," + utcOfDay(utc) + "," + status + "," + degreesMinutes(latitude, 2) + "," +
              (latitude >= 0.0 ? "N" : "S") + "," + degreesMinutes(longitude, 3) + "," + (longitude >= 0.0 ? "E" : "W") +
              "," + fixed(speed_metres_per_second / 0.514444, 2) + "," + fixed(course_degrees, 2) + "," + date + ",,," +
              mode);
}

FixQuality qualityOf(RtkState state)
{
  switch (state)
  {
    case RtkState::Fix:
      return FixQuality::RtkFix;
    case RtkState::Float:
      return FixQuality::RtkFloat;
    case RtkState::Single:
      return FixQuality::Standard;
    default:
      return FixQuality::NoFix;
  }
}

// ---- Receiver ------------------------------------------------------------------------

Receiver::Receiver(const ReceiverSpec &spec, const SkyViewSpec *sky)
  : spec_(spec)
  , has_sky_(sky != nullptr)
  , tracer_(sky ? *sky : SkyViewSpec())
  , model_(spec.seed)
  , converter_(spec.origin_latitude, spec.origin_longitude, spec.origin_altitude)
{
  if (sky && sky->rate_hz > 0.0)
  {
    sky_period_ = 1.0 / sky->rate_hz;
  }
  model_.reconvergence_seconds = static_cast<float>(spec.reconvergence_sec);
  model_.lock_seconds_for_fix  = static_cast<float>(spec.lock_seconds_for_fix);
  model_.wrong_fix_probability = static_cast<float>(spec.wrong_fix_probability);
  model_.start_converged       = spec.start_converged;
  model_.stochastic_error      = spec.stochastic_error;
  model_.reset(spec.seed);
  solution_.state            = RtkState::Fix;
  solution_.horizontal_sigma = model_.fix.reported_sigma;
}

void Receiver::update(const Vec3 &antenna, double now, const RayCaster &cast)
{
  const double period = spec_.rate_hz > 0.0 ? 1.0 / spec_.rate_hz : 0.2;
  if (!has_sky_)
  {
    // No sky traced: the exact position, not a guess at what a receiver might have done.
    solution_                  = Solution();
    solution_.state            = RtkState::Fix;
    solution_.horizontal_sigma = model_.fix.reported_sigma;
    converter_.fromEnu(antenna[0], antenna[1], antenna[2], latitude_, longitude_, altitude_);
    updateMotion(antenna, 0.0, 0.0, std::max(1e-3, period));
    return;
  }
  const double dt = last_measured_ < 0.0 ? period : std::max(0.0, now - last_measured_);
  last_measured_  = now;
  if (last_sky_ < 0.0 || now < last_sky_ || now - last_sky_ >= sky_period_ - 1e-9)
  {
    tracer_.measure(antenna, cast);
    last_sky_ = now;
  }
  const SkyView        &sky = tracer_.view();
  std::vector<uint16_t> line_of_sight;
  for (const Satellite &satellite : sky.satellites)
  {
    if (satellite.visibility == Visibility::LineOfSight)
    {
      line_of_sight.push_back(satellite.prn);
    }
  }
  carrier_lock_.update(line_of_sight, static_cast<float>(dt));
  solution_ = model_.update(sky.usable_satellites, sky.hdop, sky.pdop, &sky.satellites, static_cast<float>(dt),
                            carrier_lock_.lockedFor(model_.lock_seconds_for_fix));
  converter_.fromEnu(antenna[0] + solution_.error_east, antenna[1] + solution_.error_north, antenna[2], latitude_,
                     longitude_, altitude_);
  updateMotion(antenna, solution_.error_east, solution_.error_north, dt);
}

// Ground speed and course from successive REPORTED positions, as a receiver has them.
void Receiver::updateMotion(const Vec3 &antenna, double error_east, double error_north, double dt)
{
  const Vec3 reported{antenna[0] + error_east, antenna[1] + error_north, antenna[2]};
  if (has_previous_reported_ && dt > 0.0)
  {
    const double east = reported[0] - previous_reported_[0], north = reported[1] - previous_reported_[1];
    const double distance = std::sqrt(east * east + north * north);
    ground_speed_         = distance / dt;
    if (distance > 1e-4)
    {
      course_degrees_ = std::fmod(std::atan2(east, north) * 180.0 / kPiDouble + 360.0, 360.0);
    }
  }
  previous_reported_     = reported;
  has_previous_reported_ = true;
}

}  // namespace gnss
}  // namespace mujoco_sim
