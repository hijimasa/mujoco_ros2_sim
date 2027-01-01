// A robot's URDF (as it is given to the Unity simulator) turned into the
// pieces of a MuJoCo model, with the topics and sensors the URDF asks for.
//
// What is read from the URDF:
//   <link>/<joint>          bodies and joints (fixed, continuous, revolute, prismatic)
//   <collision>             sphere, box, cylinder, mesh (a file:// or plain path; MuJoCo
//                           collides with a mesh's convex hull, so a mesh that is not convex
//                           is cut into convex pieces by V-HACD first)
//   <collision_material>    friction (static), by the material's name; combine="minimum"
//                           makes the shape's own value the one used (MuJoCo's priority);
//                           <sensor_only/>: the shape is seen by the sensors and collides with
//                           nothing (weeds); <magnetic_tape polarity="track|marker"/>: that,
//                           and it is what a magnetic guide sensor reads
//   a root link named "world": the object is fixed where it is spawned (otherwise it is free)
//   <joint><drive>,<limit>  the wheel drives (see driveGain below)
//   <ros2_control>          which joints are commanded, by velocity, position or effort, and the
//                           topics (joint_commands_topic, joint_states_topic, ground_truth_topic)
//   <simulation><sensor>    (or <unity><sensor>, the older name)
//                           LiDARs (type "lidar"), IMUs (type "imu"), GNSS receivers (type "gnss",
//                           with the sky of a "gnss_sky_view" on the same link) and magnetic
//                           guide sensors (type "magnetic_guide"), by link name; and the drive
//                           by a body velocity (type "body_twist_drive"); cameras (type "camera",
//                           "depth_camera", "rgbd_camera", "wideanglecamera", "panoramiccamera")
//   <visual>                what the cameras see (box, cylinder, sphere, .stl / .obj mesh, with
//                           the <material>'s colour). It collides with nothing and no LiDAR
//                           sees it. Left out with ConvertOptions::visuals = false.
//   <light type= rgb= cutoff=>  in a <link>: a light at the link, shining along its x. type is
//                           "directional", "point" (the default) or "spot" (cutoff: degrees from
//                           the axis to the edge of the cone, 30 unless given); rgb is 0 to 1,
//                           white unless given. See lightXml.
//
// A mesh file (.stl, .obj) given in place of a URDF is a fixed object: see convertMesh.
#pragma once

#include "mujoco_ros2_sim_core/servo.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <map>
#include <string>
#include <vector>


namespace mujoco_sim
{

struct Pose
{
  std::array<double, 3> xyz{0.0, 0.0, 0.0};
  std::array<double, 4> quat{1.0, 0.0, 0.0, 0.0};  // w x y z
};

struct CommandedJoint
{
  std::string joint;      // URDF joint name
  std::string interface;  // "velocity", "position" or "effort"
  // Of an effort joint: the most torque (force) a command gives it [N m, N], the lesser of
  // the URDF's <limit effort> and the interface's <param name="max">, both as written.
  double effort_limit{std::numeric_limits<double>::infinity()};
  // The URDF's <limit velocity> [rad/s, m/s], as written; infinite when there is none. The
  // Unity simulator makes it the joint's top speed (ArticulationBody.maxJointVelocity).
  double velocity_limit{std::numeric_limits<double>::infinity()};
};

struct ConvertOptions
{
  // Gain of a velocity-commanded joint [N m s/rad] and of a position-commanded one
  // [N m/rad, N m s/rad]. The Unity simulator's <drive damping> is in its own units (per
  // degree) and is not carried over.
  double velocity_kv{100.0};
  // A position-commanded joint follows its command stiffly (the Unity simulator's drives
  // of these robots are given a stiffness of 1e25): critically damped, and kp as high as
  // the step allows for the joint's inertia (kp dt^2 / I well under 1 at 1 kHz and 0.05 kg m^2).
  double position_kp{20000.0};
  double position_dampratio{1.0};
  // <limit effort> is in the Unity simulator's units: the torque is effort * pi / 180
  // (its importer takes the number as given per degree). 1.0 if a URDF gives N m.
  // A position-commanded joint whose <drive stiffness> is under position_kp is a soft servo
  // of that stiffness and <drive damping>, as written [N m/rad, N m s/rad]: that is how the
  // Unity simulator's player holds it (v1.6.0, from the sag under a known weight: not
  // scaled by pi/180, whatever its guide says).
  double effort_scale{3.14159265358979 / 180.0};
  // servo::Spec::joint_side_scale of the joints with a <servo_model>.
  double servo_joint_side_scale{1.0};
  // A collision mesh (.stl, .obj) that is not convex is cut into convex pieces by V-HACD, as
  // the Unity simulator's URDF importer does (that one with V-HACD 2, this with 4.1: the same
  // method, not the same pieces). false: one convex hull for each mesh.
  // The <visual> shapes, for the cameras. Without them a camera sees the collision shapes.
  bool visuals{true};
  bool decompose_meshes{true};
  int  decomposition_max_hulls{64};
  // The number of voxels V-HACD works on (the Unity simulator's importer: 100000).
  int  decomposition_resolution{100000};
  // A mesh is cut only when its one hull has more than this many times the pieces' volume:
  // a wheel with a bore (1.2) stays one round hull, a body (1.7) or an arm (4) is cut.
  double decomposition_min_ratio{1.5};
  // <sensor> types that an extension of the simulator reads from the URDF itself: the
  // converter leaves them alone, without the warning an unknown type gets.
  std::vector<std::string> extension_sensor_types;
  // What the extensions add to the model of the robot being converted: MJCF to go into a
  // link's <body> (by the link's name), and children of <sensor>.
  std::map<std::string, std::string> link_children;
  std::string                        sensors;
  // Where a mesh given as package://<package>/<path> is looked for, besides the packages of
  // AMENT_PREFIX_PATH: under each of these, as <root>/<package>/, <root>/share/<package>/ and
  // <root>/<package>/share/<package>/ (a colcon install directory, of either layout).
  std::vector<std::string> package_roots;
};

struct RobotModel
{
  std::string name;
  std::string root_link;
  bool        articulated{false};  // has moving joints: a robot. Otherwise an object (a wall, a box).
  bool        fixed{false};        // a mesh file: it does not move and has no topics
  size_t      mesh_solids{0};           // a mesh file's convex solid pieces, one shape each
  size_t      mesh_shell_triangles{0};  // and the triangles of its other pieces, one shape each
  size_t      mesh_hfield_triangles{0}; // the triangles of the piece made a height field (terrain)
  size_t      mesh_patches{0};          // convex patches of the other pieces' surfaces, one shape each,
  size_t      mesh_patch_triangles{0};  // and the triangles in them (the rest are the shell triangles)
  std::string assets;     // children of <asset> (collision meshes)
  std::string bodies;     // <body> ... </body> for <worldbody>
  std::string actuators;  // children of <actuator>
  std::string sensors;    // children of <sensor>
  std::vector<std::string>    joints;  // moving joints, URDF names, in the URDF's order
  std::vector<CommandedJoint> commanded;
  // The commanded joints that have a <servo_model>: their commands go to the servo's rotor,
  // and their actuator (named as the joint) takes servo::Output::drive.
  std::vector<servo::Spec> servos;
  // <ros2_control><hardware><param name="command_timeout"> [s]: with no command for this
  // long the velocity and effort commands go to zero, as a motor driver stops when its bus
  // falls silent (the position commands are held). 0: the last command is kept for ever.
  double      command_timeout{0.0};
  std::string joint_commands_topic;
  std::string joint_states_topic;
  std::string ground_truth_topic;
  // What goes before every topic of the entity: "" or "/<entity_namespace>" (of the spawn
  // request). The three topics above have it already; the extensions put it before theirs.
  std::string topic_namespace;
  std::vector<std::string> warnings;
  std::vector<std::string> notes;  // what was done with the collision meshes
};

// The groups the shapes are in, which say what a sensor's rays meet: solid shapes, shapes
// for the sensors only (they collide with nothing), magnetic tape of either polarity (for the
// sensors only as well), and the convex pieces a collision mesh was cut into (they collide
// and no sensor sees them; the mesh itself is seen). Group 5 is the node's, for the shapes
// of the robot whose sensor is looking.
constexpr int kGroupSolid       = 0;
constexpr int kGroupSensorOnly  = 1;
constexpr int kGroupTapeTrack   = 2;
constexpr int kGroupMeshPieces  = 3;  // and the <visual> shapes, which collide with nothing (contype 0)
constexpr int kGroupTapeMarker  = 4;

// Names in the MuJoCo model: "<robot>/<URDF name>".
inline std::string scoped(const std::string &robot, const std::string &name) { return robot + "/" + name; }

// Throws std::runtime_error with what is wrong.
RobotModel convertUrdf(const std::string &urdf_xml, const std::string &name, const Pose &pose,
                       const ConvertOptions &options = ConvertOptions());

struct MeshOptions
{
  // A piece of a mesh that is not a convex solid collides as one wedge per triangle: the
  // triangle and a copy this far [m] from it (inside a closed piece, below an open one).
  double shell_thickness{0.01};
  // An open piece that faces up and has at least this many triangles is a terrain and becomes
  // a height field, its heights taken every hfield_cell [m]. 0: never (one wedge per triangle).
  int    hfield_min_triangles{2000};
  double hfield_cell{0.1};
  // As the floor of the world file; a robot's own value wins when it is higher.
  double friction{0.6};
  // The file's axes: its y up, as the Unity simulator takes a mesh given to /spawn_entity
  // (the file's (x, y, z) is the object's (z, x, y)); false: as they are (a mesh of an SDF
  // world). And a scale on the object's axes after that.
  bool                  y_up{true};
  std::array<double, 3> scale{1.0, 1.0, 1.0};
  // The object moves (scenery on waypoints): its body is one MuJoCo moves by hand.
  bool mocap{false};
};

// True for a mesh file by its extension (.stl, .obj; also .dae, .fbx, .ply, which the Unity
// simulator takes and convertMesh refuses), whatever the case.
bool isMeshFile(const std::string &path);

// A mesh file as the Unity simulator takes it from /spawn_entity: fixed in the world at
// 'pose', the file's (x, y, z) being the entity's (z, x, y) (the file's y is up), colliding
// and seen by the LiDARs. Binary and ASCII STL; of an OBJ the vertices and faces.
// Throws std::runtime_error with what is wrong.
RobotModel convertMesh(const std::string &path, const std::string &name, const Pose &pose,
                       const MeshOptions &options = MeshOptions());

// The name in the URDF's <robot name="...">; empty when there is none.
std::string urdfRobotName(const std::string &urdf_xml);

// The world file's text with the robots put in: bodies before the last </worldbody>,
// actuators and sensors before </mujoco>.
std::string composeModel(const std::string &world_xml, const std::vector<RobotModel> &robots);

// Puts the model's root at another pose (the first body of 'bodies'): for an object that is
// fixed in the world, whose place is written into the model.
void setRootPose(RobotModel &model, const Pose &pose);

Pose poseFromRpy(const std::array<double, 3> &xyz, const std::array<double, 3> &rpy);

// A light as an element of a MuJoCo body: at the body's origin, shining along the body's +x.
// 'kind' is "directional" (the same everywhere, as a sun), "point" (all around, weaker with
// the distance) or "spot" (a cone, 'cutoff_deg' from its axis to its edge); anything else
// throws std::runtime_error. It casts no shadow (see the world file on shadows).
std::string lightXml(const std::string &name, const std::string &kind, const std::array<double, 3> &rgb, double cutoff_deg = 30.0);

}  // namespace mujoco_sim
