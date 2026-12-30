// The magnetic guide solver against its C# original's tests
// (UnitySensors' Tests/Editor/MagneticGuideSolverTests.cs).
#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>

#include "mujoco_ros2_sim_sensors/magnetic_guide.hpp"

using namespace mujoco_sim::magnetic_guide;

namespace
{
const float kWidth = 0.16f;
const int   kCount = 161;

struct Run
{
  int     from, to;
  uint8_t kind;
};

std::vector<uint8_t> samples(std::initializer_list<Run> runs)
{
  std::vector<uint8_t> s(kCount, kNone);
  for (const Run &run : runs)
  {
    for (int i = run.from; i <= run.to; ++i)
    {
      s[static_cast<size_t>(i)] = run.kind;
    }
  }
  return s;
}

Reading solved(const std::vector<uint8_t> &s, ForkSelection fork = ForkSelection::Nearest, float previous = 0.0f,
               bool had_track = false)
{
  return solve(s, kWidth, fork, previous, had_track);
}
}  // namespace

TEST(MagneticGuideSolver, samplePositionSpansMinusHalfToPlusHalf)
{
  EXPECT_NEAR(samplePosition(0, kCount, kWidth), -0.08f, 1e-6f);
  EXPECT_NEAR(samplePosition(80, kCount, kWidth), 0.0f, 1e-6f);
  EXPECT_NEAR(samplePosition(160, kCount, kWidth), 0.08f, 1e-6f);
}

TEST(MagneticGuideSolver, noTapeNoTrackNoMarkers)
{
  const Reading r = solved(samples({}));
  EXPECT_FALSE(r.track_detected);
  EXPECT_EQ(r.track_position, 0.0f);
  EXPECT_FALSE(r.left_marker_detected);
  EXPECT_FALSE(r.right_marker_detected);
  EXPECT_TRUE(r.track_positions.empty());
}

TEST(MagneticGuideSolver, centredTapeReportsZero)
{
  const Reading r = solved(samples({{68, 92, kTrack}}));
  EXPECT_TRUE(r.track_detected);
  EXPECT_NEAR(r.track_position, 0.0f, 1e-6f);
  EXPECT_EQ(r.track_positions.size(), 1u);
}

TEST(MagneticGuideSolver, tapeToTheLeftIsPositive)
{
  EXPECT_NEAR(solved(samples({{98, 122, kTrack}})).track_position, 0.030f, 1e-6f);
}

TEST(MagneticGuideSolver, oneMissingSampleDoesNotSplitTheTape)
{
  auto s = samples({{68, 92, kTrack}});
  s[80]  = kNone;
  const Reading r = solved(s);
  EXPECT_EQ(r.track_positions.size(), 1u);
  EXPECT_NEAR(r.track_position, 0.0f, 1e-6f);
}

TEST(MagneticGuideSolver, forkReportsBothTracksLeftToRight)
{
  const Reading r = solved(samples({{30, 50, kTrack}, {110, 130, kTrack}}));
  ASSERT_EQ(r.track_positions.size(), 2u);
  EXPECT_NEAR(r.track_positions[0], 0.040f, 1e-6f);
  EXPECT_NEAR(r.track_positions[1], -0.040f, 1e-6f);
}

TEST(MagneticGuideSolver, forkSelectionLeftRightNearest)
{
  const auto s = samples({{30, 50, kTrack}, {110, 130, kTrack}});
  EXPECT_NEAR(solved(s, ForkSelection::Left).track_position, 0.040f, 1e-6f);
  EXPECT_NEAR(solved(s, ForkSelection::Right).track_position, -0.040f, 1e-6f);
  EXPECT_NEAR(solved(s, ForkSelection::Nearest, -0.035f, true).track_position, -0.040f, 1e-6f);
  EXPECT_NEAR(solved(s, ForkSelection::Nearest, 0.02f, true).track_position, 0.040f, 1e-6f);
}

TEST(MagneticGuideSolver, markersAreSidedRelativeToTheTrack)
{
  const Reading right = solved(samples({{88, 112, kTrack}, {60, 80, kMarker}}));
  EXPECT_TRUE(right.track_detected);
  EXPECT_TRUE(right.right_marker_detected);
  EXPECT_FALSE(right.left_marker_detected);
  const Reading left = solved(samples({{68, 92, kTrack}, {120, 140, kMarker}}));
  EXPECT_TRUE(left.left_marker_detected);
  EXPECT_FALSE(left.right_marker_detected);
}

TEST(MagneticGuideSolver, markerWithoutTrackSidedByTheSensorCentre)
{
  const Reading r = solved(samples({{20, 40, kMarker}}));
  EXPECT_FALSE(r.track_detected);
  EXPECT_TRUE(r.right_marker_detected);
  EXPECT_FALSE(r.left_marker_detected);
}

TEST(MagneticGuideSensor, countsQuantisesAndKeepsTheFollowedTrack)
{
  SensorSpec spec;
  Sensor     sensor(spec);
  EXPECT_EQ(sensor.sampleCount(), 161);
  // A tape of 26 samples: its middle is between two elements, the report a whole millimetre.
  const Reading &one = sensor.measure(samples({{98, 123, kTrack}}));
  EXPECT_TRUE(one.track_detected);
  EXPECT_NEAR(std::fmod(std::fabs(one.track_position) + 1e-7f, 0.001f), 0.0f, 2e-6f);
  EXPECT_NEAR(one.track_position, 0.030f, 0.00051f);
  // A fork: the track on the side that was followed (the left one, +0.03) is kept.
  EXPECT_NEAR(sensor.measure(samples({{30, 50, kTrack}, {110, 130, kTrack}})).track_position, 0.040f, 1e-6f);
  EXPECT_NEAR(sensor.measure(samples({})).track_position, 0.0f, 0.0f);

  SensorSpec noisy;
  noisy.noise_stddev = 0.002;
  Sensor with_noise(noisy, 7);
  double sum = 0.0, squares = 0.0;
  const int n = 4000;
  for (int i = 0; i < n; ++i)
  {
    const float p = with_noise.measure(samples({{68, 92, kTrack}})).track_position;
    sum += p;
    squares += static_cast<double>(p) * p;
    EXPECT_LE(std::fabs(p), 0.08f + 1e-6f);
  }
  EXPECT_NEAR(sum / n, 0.0, 0.0002);
  EXPECT_NEAR(std::sqrt(squares / n), 0.002, 0.0003);
}
