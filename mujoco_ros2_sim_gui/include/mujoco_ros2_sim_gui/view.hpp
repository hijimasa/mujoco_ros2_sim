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

// The free camera that stands at "eye" and looks at "at" (both in the world [m]): the point
// looked at, the distance to it, and the direction looked along as MuJoCo's free camera has
// it [degrees] (azimuth 0 looks along +x, 90 along +y; elevation -90 looks straight down).
// The two at one place: at "at" from 1 m, level, along +x.
struct LookFrom
{
  std::array<double, 3> at{0.0, 0.0, 0.0};
  double distance{1.0}, azimuth{0.0}, elevation{0.0};
};
LookFrom lookFrom(const std::array<double, 3> &eye, const std::array<double, 3> &at);

// The name of a picture of the window taken at this time of the wall clock (local time).
std::string pictureName(long long seconds_since_epoch, int number, const std::string &extension);

// ---- the panel -----------------------------------------------------------------------------

// What a file given to the window (dropped on it, or typed into the panel) is, by its
// extension: something to spawn (a URDF, a mesh), a world to load, or neither.
enum class FileKind
{
  Entity,
  World,
  Other,
};
FileKind fileKind(const std::string &path);

// The name of an entity spawned from a file: the file's name without its extension (what is
// no letter or digit made an underscore, as a name in a topic has to be), or that with _1,
// _2 ... when it is taken.
std::string entityName(const std::string &path, const std::vector<std::string> &taken);

// Where an entity spawned from the window is put: the first of (0, 0), (1, 0) ... (31, 0)
// that has nothing within 1 m of it; (0, 0) when none is free.
std::array<double, 2> freeSpot(const std::vector<std::array<double, 2>> &occupied);

// The range of a joint's slider, in what the slider shows (degrees, or metres for a sliding
// joint): the joint's limits; without limits, half a turn either way, or 0.5 m either way of
// where the joint is.
struct SliderRange
{
  double low{-180.0}, high{180.0};
};
SliderRange sliderRange(bool sliding, bool limited, double low, double high, double now);

// A text cut to at most 'most' characters, the end of it kept (a path's end says more than
// its start): "...tion/robots/arm.urdf".
std::string endOf(const std::string &text, size_t most);

// ---- objects placed from the panel -----------------------------------------------------------

// A box, a ball, a cylinder, a light or a mesh placed from the panel, as the Unity simulator's
// GUI places them: its middle at xyz in the world [m], turned by roll, pitch and yaw
// [degrees], and a size that is Unity's scale along the object's x, y and z: a Cube's edges
// [m]; a Sphere 'size' across (one number: the three are kept the same); a Cylinder 'size x'
// across and twice 'size z' high, along its z (x and y are kept the same). A light shines
// along its x and has no size; a mesh is as large as its file says.
enum class PlacedKind
{
  Cube,
  Sphere,
  Cylinder,
  DirectionalLight,
  PointLight,
  SpotLight,
  Mesh,
};
struct PlacedObject
{
  PlacedKind            kind{PlacedKind::Cube};
  std::array<double, 3> xyz{0.0, 0.0, 0.5};
  std::array<double, 3> rpy_deg{0.0, 0.0, 0.0};
  std::array<double, 3> size{1.0, 1.0, 1.0};
  std::array<double, 3> rgb{0.8, 0.8, 0.8};  // its colour, or the light it gives (0 to 1)
  std::string           mesh_path;           // of a Mesh: its file
};
// "Cube", "Sphere", "Cylinder", "DirectionalLight", "PointLight", "SpotLight", "Mesh": the
// first part of the object's name.
std::string placedKindName(PlacedKind kind);
// Its type in a scene file: the same, but "Directional Light", "Point Light", "Spot Light".
std::string sceneTypeName(PlacedKind kind);
bool        isLight(PlacedKind kind);
// The object with a size it can have: nothing smaller than a millimetre, a Sphere's three
// the same (the first), a Cylinder's x and y the same (the first).
PlacedObject tidied(PlacedObject object);
// The object as a URDF fixed to the world (the root link is "world"): where it is spawned it
// stays. A light is a link with a <light> (the simulator's own element). Empty for a Mesh,
// which is spawned from its file.
std::string placedUrdf(const std::string &name, const PlacedObject &object);
// Roll, pitch, yaw [degrees] as a quaternion (w, x, y, z), and back.
std::array<double, 4> quatOfRpy(const std::array<double, 3> &rpy_deg);
std::array<double, 3> rpyOfQuat(const std::array<double, 4> &quat);
// Three numbers as they are typed ("1 0 0.5", "1, 0, 0.5"; one number alone is taken three
// times), and as they are shown ("1.00 0.00 0.50").
bool        threeNumbers(const std::string &text, std::array<double, 3> &numbers);
std::string threeText(const std::array<double, 3> &numbers);
// The objects as a scene file of the Unity simulator (its coordinates: x right, y up, z
// ahead), which /load_world and the panel's Load read.
std::string sceneJson(const std::vector<PlacedObject> &objects);

// ---- pictures in the window --------------------------------------------------------------------

// The size a camera's picture is shown at: as large as fits 'most_width' by 'most_height'
// without growing, its proportions kept.
std::array<int, 2> previewSize(int width, int height, int most_width, int most_height);
// The picture (rgb, the top row first) at another size and the bottom row first, as it is drawn.
// The meshes of a path, as the Unity simulator's GUI takes a folder of them: every .stl and
// .obj right in the directory, in the order of their names; or the one file when it is one.
// Empty when there is none.
std::vector<std::string> meshFilesOf(const std::string &path);

std::vector<unsigned char> resized(const std::vector<unsigned char> &rgb, int width, int height, int to_width, int to_height);

}  // namespace mujoco_ros2_sim_gui
