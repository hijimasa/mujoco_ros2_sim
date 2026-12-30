// What the window tells and how its camera is placed: plain calculation, without MuJoCo,
// ROS or a window (the unit tests are of this).
#pragma once

#include <array>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace mujoco_ros2_sim_gui
{

// How fast the simulation goes, from its time as the window sees it frame by frame.
class Pace
{
public:
  // A frame: the wall clock and the simulation's time [s].
  void frame(double wall, double sim);
  // Simulated seconds per second of the wall clock over the last second.
  double factor() const { return factor_; }

private:
  std::deque<std::pair<double, double>> frames_;  // (wall, sim), the last second of them
  double factor_{0.0};
};

// The one line at the foot of the window, e.g. "playing   12.34 s   x1.00   robot1". The
// state is the simulator's word for it ("playing", "paused", "stopped", "no world"); how fast
// is told only of a simulation that is playing.
std::string statusLine(const std::string &state, double sim_time, double factor, const std::string &followed,
                       bool collision_shapes);

// The keys, for the help that H shows: what is pressed, and what it does.
std::pair<std::string, std::string> helpText();

// A camera that looks at a point from a distance, as MuJoCo's free camera does.
struct Look
{
  std::array<double, 3> at{0.0, 0.0, 0.0};
  double distance{6.0};
};

// The look that has every one of the points in the picture (the robots' places), with room
// around them: at their middle, from far enough for the farthest at a field of view of
// fovy degrees. No points: the origin from 6 m.
Look lookAtAll(const std::vector<std::array<double, 3>> &points, double fovy_deg);

// The name of a picture of the window taken at this time of the wall clock (local time).
std::string pictureName(long long seconds_since_epoch, int number, const std::string &extension);

}  // namespace mujoco_ros2_sim_gui
