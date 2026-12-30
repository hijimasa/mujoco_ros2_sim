// See magnetic_guide.hpp: a port of the Unity simulator's magnetic guide sensor.
#include "mujoco_ros2_sim_sensors/magnetic_guide.hpp"

#include <algorithm>
#include <cmath>

namespace mujoco_sim
{
namespace magnetic_guide
{
namespace
{

// The middles of the runs of 'kind', in the order of the samples (right to left).
void collectRuns(const std::vector<uint8_t> &samples, float width, uint8_t kind, std::vector<float> &centres)
{
  const int count     = static_cast<int>(samples.size());
  int       run_start = -1, run_end = -1;
  for (int i = 0; i <= count; ++i)
  {
    const bool hit = i < count && samples[static_cast<size_t>(i)] == kind;
    if (hit)
    {
      run_start = run_start < 0 ? i : run_start;
      run_end   = i;
      continue;
    }
    if (run_start < 0)
    {
      continue;
    }
    if (i + 1 < count && samples[static_cast<size_t>(i + 1)] == kind)
    {
      continue;  // a gap of one sample: the next goes on with the run
    }
    centres.push_back(0.5f * (samplePosition(run_start, count, width) + samplePosition(run_end, count, width)));
    run_start = run_end = -1;
  }
}

}  // namespace

float samplePosition(int index, int count, float width)
{
  if (count <= 1)
  {
    return 0.0f;
  }
  const float pitch = width / static_cast<float>(count - 1);
  return -0.5f * width + static_cast<float>(index) * pitch;
}

Reading solve(const std::vector<uint8_t> &samples, float width, ForkSelection fork, float previous_position,
              bool had_track)
{
  std::vector<float> tracks, markers;
  collectRuns(samples, width, kTrack, tracks);
  collectRuns(samples, width, kMarker, markers);
  std::reverse(tracks.begin(), tracks.end());  // left to right

  Reading reading;
  reading.track_positions = tracks;
  if (!tracks.empty())
  {
    reading.track_detected = true;
    if (fork == ForkSelection::Left)
    {
      reading.track_position = tracks.front();
    }
    else if (fork == ForkSelection::Right)
    {
      reading.track_position = tracks.back();
    }
    else
    {
      // The track that was followed; without one, the nearest to the bar's centre.
      const float target = had_track ? previous_position : 0.0f;
      float       best   = tracks.front();
      for (float t : tracks)
      {
        best = std::fabs(t - target) < std::fabs(best - target) ? t : best;
      }
      reading.track_position = best;
    }
  }
  const float reference = reading.track_detected ? reading.track_position : 0.0f;
  for (float marker : markers)
  {
    (marker > reference ? reading.left_marker_detected : reading.right_marker_detected) = true;
  }
  return reading;
}

Sensor::Sensor(const SensorSpec &spec, uint32_t seed) : spec_(spec), random_(seed)
{
  spec_.width        = std::max(0.001, spec_.width);
  spec_.pitch        = std::max(0.0001, spec_.pitch);
  spec_.min_height   = std::max(0.0, spec_.min_height);
  spec_.max_height   = std::max(spec_.min_height, spec_.max_height);
  spec_.noise_stddev = std::max(0.0, spec_.noise_stddev);
}

int Sensor::sampleCount() const
{
  // Mathf.RoundToInt rounds a half to the even number, as nearbyint does.
  return std::max(2, static_cast<int>(std::nearbyint(static_cast<float>(spec_.width) / static_cast<float>(spec_.pitch))) + 1);
}

const Reading &Sensor::measure(const std::vector<uint8_t> &samples)
{
  const float width = static_cast<float>(spec_.width), pitch = static_cast<float>(spec_.pitch);
  Reading     next  = solve(samples, width, spec_.fork, reading_.track_position, reading_.track_detected);
  if (next.track_detected)
  {
    float p = next.track_position;
    if (spec_.noise_stddev > 0.0)
    {
      p += static_cast<float>(std::normal_distribution<double>(0.0, spec_.noise_stddev)(random_));
    }
    // The real sensor reports whole millimetres (its pitch).
    p                   = std::nearbyint(p / pitch) * pitch;
    next.track_position = std::min(std::max(p, -0.5f * width), 0.5f * width);
  }
  reading_ = next;
  return reading_;
}

}  // namespace magnetic_guide
}  // namespace mujoco_sim
