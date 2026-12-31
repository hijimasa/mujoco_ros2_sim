// What the extensions have to show of what they measured: points and lines in the world,
// which a window may draw over the picture (the points a LiDAR's rays met, the paths of the
// satellites' signals). The node owns one Overlay and hands it to every extension with the
// Simulation; it is read and written with the simulation's lock held.
//
// An extension offers what a sensor of its robots could show (offer), a viewer says which of
// the offers it draws (want), and the extension puts a layer only of what is wanted: nothing
// is kept, and nothing costs, unless somebody looks.
#pragma once

#include <array>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace mujoco_sim
{

struct OverlayPoint
{
  std::array<double, 3> at;  // in the world [m]
};

struct OverlayLine
{
  std::array<double, 3> from, to;  // in the world [m]
  std::array<float, 4>  rgba;
  double                width;  // [m]
};

// One sensor's share: what it last measured.
struct OverlayLayer
{
  std::vector<OverlayPoint> points;
  std::array<float, 4>      point_rgba{0.3f, 1.0f, 0.35f, 1.0f};
  double                    point_size{0.05};  // [m]
  std::vector<OverlayLine>  lines;
};

class Overlay
{
public:
  using Key = std::pair<std::string, std::string>;  // the kind ("lidar", "gnss"), and "<robot>/<link>"

  // An extension: this sensor has something of this kind to show.
  void offer(const std::string &kind, const std::string &sensor) { offers_.insert({kind, sensor}); }
  const std::set<Key> &offers() const { return offers_; }
  // A viewer: this offer is drawn (or no longer: its layer is dropped).
  void want(const std::string &kind, const std::string &sensor, bool wanted)
  {
    if (wanted)
    {
      wanted_.insert({kind, sensor});
    }
    else
    {
      wanted_.erase({kind, sensor});
      layers_.erase({kind, sensor});
    }
  }
  bool wanted(const std::string &kind, const std::string &sensor) const { return wanted_.count({kind, sensor}) > 0; }
  // An extension: what the sensor measured, in place of what it measured before.
  void put(const std::string &kind, const std::string &sensor, OverlayLayer layer) { layers_[{kind, sensor}] = std::move(layer); }
  const std::map<Key, OverlayLayer> &layers() const { return layers_; }
  // A robot is gone: its sensors' offers and layers with it.
  void forget(const std::string &robot)
  {
    const std::string prefix = robot + "/";
    const auto mine = [&prefix](const Key &key) { return key.second.compare(0, prefix.size(), prefix) == 0; };
    for (auto it = offers_.begin(); it != offers_.end();) { it = mine(*it) ? offers_.erase(it) : std::next(it); }
    for (auto it = wanted_.begin(); it != wanted_.end();) { it = mine(*it) ? wanted_.erase(it) : std::next(it); }
    for (auto it = layers_.begin(); it != layers_.end();) { it = mine(it->first) ? layers_.erase(it) : std::next(it); }
  }

private:
  std::set<Key>               offers_, wanted_;
  std::map<Key, OverlayLayer> layers_;
};

}  // namespace mujoco_sim
