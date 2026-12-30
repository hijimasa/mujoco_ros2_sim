// The magnetic guide (line) sensor of the Unity simulator, in C++: <sensor type="magnetic_guide">
// of a robot's URDF, a bar of Hall elements of the AGV kind (Roboteq MGS1600, Accurate
// UDS-1213) that reports where a magnetic tape lies under it and markers of the opposite
// polarity beside it. The Unity simulator's docs/Magnetic-Guide-Sensor.md says what is modelled.
//
// A port of UnitySensors' Sensors/MagneticGuide/{MagneticGuideSolver, MagneticGuideSensor}.cs
// (hijimasa/UnitySensors 2547377). Nothing in here knows MuJoCo or ROS: whoever calls says
// what is under each element of the bar.
#pragma once

#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace mujoco_sim
{
namespace magnetic_guide
{

enum class ForkSelection
{
  Nearest = 0,  // the track nearest to the one reported before
  Left    = 1,
  Right   = 2,
};

// <sensor type="magnetic_guide"> of the URDF, with the Unity simulator's defaults. The
// sensor's frame is the link's: +x ahead, +y to the left, the bar looks along -z.
struct SensorSpec
{
  std::string   link;
  double        rate_hz{50.0};
  double        width{0.16};        // [m] of the bar
  double        pitch{0.001};       // [m] between elements: the resolution of the position
  double        min_height{0.01};   // [m] a tape nearer than this is not read (the bar drags on it)
  double        max_height{0.06};   // [m] nor one farther than this (the field is too weak)
  ForkSelection fork{ForkSelection::Nearest};
  double        noise_stddev{0.0};  // [m] on the position
};

// What is under one element of the bar.
constexpr uint8_t kNone   = 0;
constexpr uint8_t kTrack  = 1;
constexpr uint8_t kMarker = 2;

// Lateral positions in metres, positive to the sensor's left, zero at its centre.
struct Reading
{
  bool               track_detected{false};
  float              track_position{0.0f};  // of the selected track; 0 without one
  bool               left_marker_detected{false};
  bool               right_marker_detected{false};
  std::vector<float> track_positions;       // every track under the bar, left to right
};

// Where element 'index' of 'count' is on a bar 'width' wide: from the right end to the left.
float samplePosition(int index, int count, float width);

// The samples (from the right end to the left) as a reading. A run of track samples is one
// track, its middle the position; one missing sample does not split a run. A run of marker
// samples is a marker, left or right of the selected track (of the bar's centre without one).
Reading solve(const std::vector<uint8_t> &samples, float width, ForkSelection fork, float previous_position,
              bool had_track);

class Sensor
{
public:
  explicit Sensor(const SensorSpec &spec, uint32_t seed = 1);
  const SensorSpec &spec() const { return spec_; }
  int               sampleCount() const;
  // One measurement from what is under each element (sampleCount() of them, from the right
  // end): the reading with the noise, in whole pitches, within the bar.
  const Reading &measure(const std::vector<uint8_t> &samples);
  const Reading &reading() const { return reading_; }

private:
  SensorSpec   spec_;
  Reading      reading_;
  std::mt19937 random_;
};

}  // namespace magnetic_guide
}  // namespace mujoco_sim
