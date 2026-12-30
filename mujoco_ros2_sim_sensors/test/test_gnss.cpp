// The GNSS receiver model against the numbers its C# original is documented and tested with
// (UnitySensors' Tests/Editor/Gnss*Tests.cs).
#include <gtest/gtest.h>

#include <cmath>

#include "mujoco_ros2_sim_sensors/gnss.hpp"

using namespace mujoco_sim::gnss;

namespace
{
const float kMask = 15.0f * 3.14159274f / 180.0f;
}

TEST(DotNetRandom, givesTheNumbersOfSystemRandom)
{
  EXPECT_NEAR(DotNetRandom(0).nextDouble(), 0.72624326996796, 1e-13);
  EXPECT_NEAR(DotNetRandom(1).nextDouble(), 0.248668584157093, 1e-13);
  DotNetRandom random(42);
  EXPECT_NEAR(random.nextDouble(), 0.668106465911542, 1e-13);
  EXPECT_NEAR(random.nextDouble(), 0.140907298373369, 1e-12);
}

TEST(Constellation, respectsCountAndMask)
{
  const auto satellites = generateConstellation(24, kMask, 1);
  ASSERT_EQ(satellites.size(), 24u);
  int per_quadrant[4] = {};
  for (const auto &satellite : satellites)
  {
    EXPECT_GE(satellite.elevation, kMask - 1e-4f);
    EXPECT_LE(satellite.elevation, 0.5f * 3.14159274f + 1e-4f);
    EXPECT_GE(satellite.azimuth, 0.0f);
    EXPECT_LT(satellite.azimuth, 2.0f * 3.14159274f + 1e-4f);
    ++per_quadrant[static_cast<int>(std::floor(satellite.azimuth / (0.5f * 3.14159274f))) & 3];
  }
  for (int count : per_quadrant)
  {
    EXPECT_GE(count, 2);
  }
  const auto other = generateConstellation(24, kMask, 8);
  bool       any   = false;
  for (size_t i = 0; i < satellites.size(); ++i)
  {
    any = any || std::fabs(satellites[i].azimuth - other[i].azimuth) > 1e-3f;
  }
  EXPECT_TRUE(any) << "another seed is another sky";
}

TEST(Constellation, enuDirectionFollowsTheAzimuthConvention)
{
  EXPECT_NEAR(enuDirection(0.0f, 0.0f)[1], 1.0, 1e-5);                        // north
  EXPECT_NEAR(enuDirection(0.5f * 3.14159274f, 0.0f)[0], 1.0, 1e-5);          // east
  EXPECT_NEAR(enuDirection(0.0f, 0.5f * 3.14159274f)[2], 1.0, 1e-5);          // up
}

// Open sky HDOP 0.54 / PDOP 1.10, half of it 1.44 / 2.30
// with 12 satellites.
TEST(Dop, matchesTheDocumentedValues)
{
  auto  satellites = generateConstellation(24, kMask, 1);
  float hdop, pdop;
  ASSERT_TRUE(computeDop(satellites, hdop, pdop));
  EXPECT_NEAR(hdop, 0.54f, 0.006f);
  EXPECT_NEAR(pdop, 1.10f, 0.006f);
  int remaining = 0;
  for (auto &satellite : satellites)
  {
    if (satellite.azimuth < 3.14159274f)
    {
      satellite.visibility = Visibility::Blocked;
    }
    else
    {
      ++remaining;
    }
  }
  EXPECT_EQ(remaining, 12);
  float half_hdop, half_pdop;
  ASSERT_TRUE(computeDop(satellites, half_hdop, half_pdop));
  EXPECT_NEAR(half_hdop, 1.44f, 0.006f);
  EXPECT_NEAR(half_pdop, 2.30f, 0.006f);
}

TEST(Dop, needsFourSatellites)
{
  auto satellites = generateConstellation(24, kMask, 1);
  for (size_t i = 3; i < satellites.size(); ++i)
  {
    satellites[i].visibility = Visibility::Blocked;
  }
  float hdop, pdop;
  EXPECT_FALSE(computeDop(satellites, hdop, pdop));
  EXPECT_EQ(hdop, kUnsolvableDop);
}

// A vertical wall: the excess path is 2 d cos^2(elevation), d the distance to where it is hit.
TEST(Reflection, verticalWallClosedForm)
{
  for (double elevation : {0.2, 0.6, 1.1})
  {
    const Vec3   launch{std::cos(elevation), 0.0, std::sin(elevation)};
    const Vec3   normal{-1.0, 0.0, 0.0};
    const Vec3   satellite = requiredSatelliteDirection(launch, normal);
    const double d         = 7.5;
    EXPECT_NEAR(satellite[0], -launch[0], 1e-12);
    EXPECT_NEAR(satellite[2], launch[2], 1e-12);
    EXPECT_NEAR(excessPathLength(d, launch, satellite), 2.0 * d * std::cos(elevation) * std::cos(elevation), 1e-9);
  }
  EXPECT_EQ(rayCountForSpacing(2.5f * 3.14159274f / 180.0f), 3301);
}

// A satellite in the east measured too long moves the fix to the west; a bias common to all
// goes to the clock and moves nothing.
TEST(NlosBias, signAndCommonBias)
{
  auto satellites = generateConstellation(12, kMask, 3);
  for (auto &satellite : satellites)
  {
    satellite.visibility = Visibility::LineOfSight;
  }
  Satellite east;
  east.azimuth            = 0.5f * 3.14159274f;
  east.elevation          = 0.4f;
  east.visibility         = Visibility::Nlos;
  east.excess_path_length = 10.0f;
  satellites.push_back(east);
  const HorizontalBias bias = nlosBias(satellites);
  ASSERT_TRUE(bias.solved);
  EXPECT_LT(bias.east, -0.1);
  EXPECT_LT(std::fabs(bias.north), std::fabs(bias.east));

  for (auto &satellite : satellites)
  {
    satellite.visibility         = Visibility::Nlos;
    satellite.excess_path_length = 5.0f;
  }
  const HorizontalBias common = nlosBias(satellites);
  ASSERT_TRUE(common.solved);
  EXPECT_NEAR(common.east, 0.0, 1e-6);
  EXPECT_NEAR(common.north, 0.0, 1e-6);
}

TEST(CarrierLock, brushingAPoleAgainstABridge)
{
  CarrierLockTracker        pole, bridge;
  std::vector<uint16_t>     all{1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
  const std::vector<uint16_t> eight{1, 2, 3, 4, 5, 6, 7, 8};
  for (int i = 0; i < 100; ++i)
  {
    pole.update(all, 0.2f);
    bridge.update(all, 0.2f);
  }
  EXPECT_EQ(pole.lockedFor(8.0f), 10);
  pole.update(eight, 0.2f);
  bridge.update({}, 0.2f);
  pole.update(all, 0.2f);
  bridge.update(all, 0.2f);
  EXPECT_EQ(pole.lockedFor(8.0f), 8);
  EXPECT_EQ(bridge.lockedFor(8.0f), 0);
}

TEST(RtkQualityModel, gradesFollowTheSkyAndTheLock)
{
  RtkQualityModel model;
  model.stochastic_error      = false;
  model.wrong_fix_probability = 0.0f;
  model.reset(1);
  Solution s = model.update(20, 0.6f, 1.1f, nullptr, 0.2f, 20);
  EXPECT_EQ(s.state, RtkState::Fix);
  EXPECT_DOUBLE_EQ(s.error_east, 0.0);
  EXPECT_NEAR(s.horizontal_sigma, 0.02, 1e-6);
  EXPECT_EQ(model.update(5, 3.0f, 5.0f, nullptr, 0.2f, 5).state, RtkState::Float);
  EXPECT_EQ(model.update(4, 9.0f, 12.0f, nullptr, 0.2f, 4).state, RtkState::Single);
  EXPECT_EQ(model.update(3, 99.0f, 99.0f, nullptr, 0.2f, 3).state, RtkState::NoFix);
  // The sky is open again, the carriers are not yet locked: float until six are.
  EXPECT_EQ(model.update(20, 0.6f, 1.1f, nullptr, 0.2f, 0).state, RtkState::Float);
  EXPECT_EQ(model.update(20, 0.6f, 1.1f, nullptr, 0.2f, 5).state, RtkState::Float);
  EXPECT_EQ(model.update(20, 0.6f, 1.1f, nullptr, 0.2f, 6).state, RtkState::Fix);
  // Without the lock count the one timer decides: 8 s of a fix-capable sky.
  EXPECT_EQ(model.update(5, 3.0f, 5.0f, nullptr, 0.2f, -1).state, RtkState::Float);
  int epochs = 0;
  while (epochs < 100 && model.update(20, 0.6f, 1.1f, nullptr, 0.2f, -1).state != RtkState::Fix)
  {
    ++epochs;
  }
  // 8 s at 0.2 s an epoch, give or take the rounding of the single-precision sum
  EXPECT_GE(epochs, 39);
  EXPECT_LE(epochs, 40);
}

TEST(RtkQualityModel, wrongFixIsAFixWithAStandingOffset)
{
  RtkQualityModel model;
  model.stochastic_error      = false;
  model.wrong_fix_probability = 1.0f;
  model.start_converged       = false;
  model.reset(5);
  Solution first = model.update(20, 0.6f, 1.1f, nullptr, 0.2f, 20);
  ASSERT_EQ(first.state, RtkState::Fix);
  ASSERT_TRUE(first.wrong_fix);
  const double offset = std::hypot(first.wrong_fix_east, first.wrong_fix_north);
  EXPECT_GE(offset, 0.08);
  EXPECT_LE(offset, 0.40);
  for (int i = 0; i < 300; ++i)
  {
    const Solution s = model.update(20, 0.6f, 1.1f, nullptr, 0.2f, 20);
    EXPECT_DOUBLE_EQ(s.error_east, first.error_east);
    EXPECT_DOUBLE_EQ(s.error_north, first.error_north);
  }
  EXPECT_FALSE(model.update(5, 3.0f, 5.0f, nullptr, 0.2f, 5).wrong_fix);
}

TEST(RtkQualityModel, biasStaysWithinItsGrade)
{
  RtkQualityModel model;
  model.wrong_fix_probability = 0.0f;
  model.reset(20260914);
  double sum = 0.0;
  const int n = 20000;
  for (int i = 0; i < n; ++i)
  {
    const Solution s = model.update(20, 0.6f, 1.1f, nullptr, 0.2f, 20);
    sum += s.error_east * s.error_east;
  }
  // bias 10 mm and white 8 mm: 12.8 mm together
  EXPECT_NEAR(std::sqrt(sum / n), 0.0128, 0.002);
}

TEST(Geo, originAndRoundTrip)
{
  const GeoConverter converter(36.549774, 139.928772, 100.0);
  double             latitude, longitude, altitude;
  converter.fromEnu(0.0, 0.0, 0.0, latitude, longitude, altitude);
  EXPECT_NEAR(latitude, 36.549774, 1e-10);
  EXPECT_NEAR(longitude, 139.928772, 1e-10);
  EXPECT_NEAR(altitude, 100.0, 1e-12);
  converter.fromEnu(120.0, -250.0, 1.5, latitude, longitude, altitude);
  EXPECT_LT(latitude, 36.549774);
  EXPECT_GT(longitude, 139.928772);
  // a metre of latitude is about 1 / 110950 of a degree here
  EXPECT_NEAR((36.549774 - latitude) * 110950.0, 250.0, 1.0);
  double east, north, up;
  converter.toEnu(latitude, longitude, altitude, east, north, up);
  EXPECT_NEAR(east, 120.0, 1e-6);
  EXPECT_NEAR(north, -250.0, 1e-6);
  EXPECT_NEAR(up, 1.5, 1e-9);
}

TEST(Nmea, sentences)
{
  EXPECT_EQ(nmeaChecksum("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"), "47");
  const UtcTime utc{2026, 12, 28, 9, 5, 7, 40};
  EXPECT_EQ(nmeaGga(36.549774, 139.928772, 100.25, FixQuality::RtkFix, utc, 20, 0.6123),
            "$GPGGA,090507.040,3632.986440,N,13955.726320,E,4,20,0.61,100.250,M,0.000,M,,*" +
                nmeaChecksum("GPGGA,090507.040,3632.986440,N,13955.726320,E,4,20,0.61,100.250,M,0.000,M,,"));
  EXPECT_EQ(nmeaRmc(-36.5, -139.25, FixQuality::RtkFloat, utc, 0.514444, 90.0),
            "$GPRMC,090507.040,A,3630.000000,S,13915.000000,W,1.00,90.00,281226,,,F*" +
                nmeaChecksum("GPRMC,090507.040,A,3630.000000,S,13915.000000,W,1.00,90.00,281226,,,F"));
  EXPECT_EQ(qualityOf(RtkState::Fix), FixQuality::RtkFix);
  EXPECT_EQ(qualityOf(RtkState::Float), FixQuality::RtkFloat);
  EXPECT_EQ(qualityOf(RtkState::Single), FixQuality::Standard);
  EXPECT_EQ(qualityOf(RtkState::NoFix), FixQuality::NoFix);
}

// A wall east of the antenna, 3 m away and 30 m high, running north-south without end.
TEST(SkyTracer, wallBlocksAndReflects)
{
  const double    wall_x = 3.0, wall_top = 30.0;
  const RayCaster wall = [&](const Vec3 &origin, const std::vector<Vec3> &directions, double max_distance,
                             std::vector<RayHit> &hits) {
    hits.assign(directions.size(), RayHit());
    for (size_t i = 0; i < directions.size(); ++i)
    {
      const Vec3 &d = directions[i];
      if (std::fabs(d[0]) < 1e-12)
      {
        continue;
      }
      const double t = (wall_x - origin[0]) / d[0];
      if (t <= 1e-9 || t > max_distance || origin[2] + t * d[2] > wall_top)
      {
        continue;
      }
      hits[i].hit      = true;
      hits[i].distance = t;
      hits[i].normal   = {origin[0] < wall_x ? -1.0 : 1.0, 0.0, 0.0};
    }
  };
  SkyViewSpec spec;
  SkyTracer   tracer(spec);
  const SkyView &view = tracer.measure({0.0, 0.0, 1.5}, wall);
  int los = 0, blocked = 0, nlos = 0;
  for (const Satellite &satellite : view.satellites)
  {
    const Vec3   d       = enuDirection(satellite.azimuth, satellite.elevation);
    const bool   behind  = d[0] > 0.0 && 1.5 + (wall_x / d[0]) * d[2] <= wall_top;
    los += satellite.visibility == Visibility::LineOfSight;
    blocked += satellite.visibility == Visibility::Blocked;
    nlos += satellite.visibility == Visibility::Nlos;
    EXPECT_EQ(satellite.visibility == Visibility::LineOfSight, !behind) << satellite.prn;
    // One wall cannot send a satellite behind it round to the antenna.
    EXPECT_NE(satellite.visibility, Visibility::Nlos);
  }
  EXPECT_EQ(view.usable_satellites, los);
  EXPECT_GT(blocked, 3);
  EXPECT_EQ(nlos, 0);

  // A second wall to the west, low enough to leave the western satellites in sight (2 m):
  // nothing changes for them. Then the antenna between two high walls: the eastern
  // satellites come by the western wall, with the closed form's excess path.
  const RayCaster canyon = [&](const Vec3 &origin, const std::vector<Vec3> &directions, double max_distance,
                               std::vector<RayHit> &hits) {
    hits.assign(directions.size(), RayHit());
    for (size_t i = 0; i < directions.size(); ++i)
    {
      const Vec3 &d = directions[i];
      for (double x : {-5.0, 3.0})
      {
        if (std::fabs(d[0]) < 1e-12)
        {
          continue;
        }
        const double t   = (x - origin[0]) / d[0];
        const double top = x > 0.0 ? 10.0 : 40.0;  // the eastern wall is the lower one
        if (t <= 1e-9 || t > max_distance || origin[2] + t * d[2] > top || (hits[i].hit && hits[i].distance < t))
        {
          continue;
        }
        hits[i].hit      = true;
        hits[i].distance = t;
        hits[i].normal   = {origin[0] < x ? -1.0 : 1.0, 0.0, 0.0};
      }
    }
  };
  SkyTracer      second(spec);
  const SkyView &between = second.measure({0.0, 0.0, 1.5}, canyon);
  int            reflected = 0;
  for (const Satellite &satellite : between.satellites)
  {
    if (satellite.visibility != Visibility::Nlos)
    {
      continue;
    }
    ++reflected;
    const Vec3 d = enuDirection(satellite.azimuth, satellite.elevation);
    EXPECT_GT(d[0], 0.0) << "reached by the western wall, so it is in the east";
    // The path leaves towards the west wall (5 m away) along the satellite's mirror image:
    // hit distance 5 / |d_x| ... within the sweep's grid (2.5 deg) of the closed form.
    const double hit_distance = 5.0 / std::fabs(d[0]);
    const double horizontal   = std::fabs(d[0]);  // cos of the angle between the path and the wall's normal
    EXPECT_NEAR(satellite.excess_path_length, 2.0 * hit_distance * horizontal * horizontal, 0.15 * satellite.excess_path_length + 0.3);
    EXPECT_NEAR(satellite.relative_power_db, -13.0f, 1e-6f);
  }
  EXPECT_GT(reflected, 0);
  EXPECT_LT(between.usable_satellites, 24);
}

TEST(Receiver, withoutASkyReportsThePosition)
{
  ReceiverSpec spec;
  spec.origin_latitude  = 36.549774;
  spec.origin_longitude = 139.928772;
  spec.origin_altitude  = 100.0;
  Receiver        receiver(spec, nullptr);
  const RayCaster none = [](const Vec3 &, const std::vector<Vec3> &d, double, std::vector<RayHit> &hits) {
    hits.assign(d.size(), RayHit());
  };
  receiver.update({10.0, 20.0, 1.0}, 0.0, none);
  receiver.update({10.0, 21.0, 1.0}, 0.2, none);
  const GeoConverter converter(36.549774, 139.928772, 100.0);
  double             east, north, up;
  converter.toEnu(receiver.latitude(), receiver.longitude(), receiver.altitude(), east, north, up);
  EXPECT_NEAR(east, 10.0, 1e-6);
  EXPECT_NEAR(north, 21.0, 1e-6);
  EXPECT_NEAR(up, 1.0, 1e-9);
  EXPECT_EQ(receiver.solution().state, RtkState::Fix);
  EXPECT_NEAR(receiver.groundSpeed(), 5.0, 1e-9);
  EXPECT_NEAR(receiver.courseDegrees(), 0.0, 1e-9);
  EXPECT_EQ(receiver.sky(), nullptr);
}

// As the original: the carriers have to be held for lock_seconds_for_fix (8 s) before the
// first fix, also when start_converged is set (that concerns the one timer only). A robot is
// in RTK float for its first 8 s.
TEST(Receiver, openSkyGivesAFixAfterTheLockTimeAndKeepsACentimetre)
{
  ReceiverSpec spec;
  SkyViewSpec  sky;
  Receiver     receiver(spec, &sky);
  const RayCaster open = [](const Vec3 &, const std::vector<Vec3> &d, double, std::vector<RayHit> &hits) {
    hits.assign(d.size(), RayHit());
  };
  const GeoConverter converter(spec.origin_latitude, spec.origin_longitude, spec.origin_altitude);
  double             worst = 0.0;
  for (int i = 0; i < 500; ++i)
  {
    receiver.update({3.0, 4.0, 1.5}, 0.2 * i, open);
    EXPECT_EQ(receiver.solution().state, 0.2 * i < 7.9 ? RtkState::Float : RtkState::Fix) << i;
    if (0.2 * i < 60.0)
    {
      continue;  // what the float left behind has faded (the fix's bias has a time constant of 2 s)
    }
    double east, north, up;
    converter.toEnu(receiver.latitude(), receiver.longitude(), receiver.altitude(), east, north, up);
    worst = std::max(worst, std::hypot(east - 3.0, north - 4.0));
    EXPECT_NEAR(east - 3.0, receiver.solution().error_east, 1e-6);
  }
  EXPECT_LT(worst, 0.08);
  EXPECT_GT(worst, 0.005);
  ASSERT_NE(receiver.sky(), nullptr);
  EXPECT_EQ(receiver.sky()->usable_satellites, 24);
}
