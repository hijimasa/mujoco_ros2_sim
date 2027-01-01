#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"

#include "mujoco_ros2_sim_core/urdf_xml.hpp"

#include "mujoco_ros2_sim_core/mesh_io.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>

namespace mujoco_sim
{
namespace
{

// A mesh's filename as a path: file:// taken off, and package://<package>/<path> looked up
// in the packages of AMENT_PREFIX_PATH and under the roots given. What cannot be found is
// returned as it is (with its "://", by which it is told apart).
std::string meshFilePath(const std::string &filename, const std::vector<std::string> &package_roots)
{
  if (filename.rfind("file://", 0) == 0)
  {
    return filename.substr(7);
  }
  if (filename.rfind("package://", 0) != 0)
  {
    return filename;
  }
  const std::string rest  = filename.substr(10);
  const size_t      slash = rest.find('/');
  if (slash == std::string::npos || slash == 0)
  {
    return filename;
  }
  const std::string package = rest.substr(0, slash), path = rest.substr(slash);
  std::vector<std::string> candidates;
  const char       *ament = std::getenv("AMENT_PREFIX_PATH");
  std::stringstream prefixes(ament ? ament : "");
  for (std::string prefix; std::getline(prefixes, prefix, ':');)
  {
    if (!prefix.empty()) { candidates.push_back(prefix + "/share/" + package + path); }
  }
  for (const std::string &root : package_roots)
  {
    candidates.push_back(root + "/" + package + path);
    candidates.push_back(root + "/share/" + package + path);
    candidates.push_back(root + "/" + package + "/share/" + package + path);
  }
  for (const std::string &candidate : candidates)
  {
    if (std::ifstream(candidate).good())
    {
      return candidate;
    }
  }
  return filename;
}

using tinyxml2::XMLElement;

std::string num(double v)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.10g", v);
  return buf;
}

template <size_t N>
std::string nums(const std::array<double, N> &v)
{
  std::string s;
  for (size_t i = 0; i < N; ++i)
  {
    s += (i ? " " : "") + num(v[i]);
  }
  return s;
}

using urdf::childFlag;
using urdf::childValue;
using urdf::flagOf;
using urdf::originOf;
using urdf::quatFromRpy;
using urdf::vec3;

std::string lightElement(const std::string &name, const std::string &kind, const std::array<double, 3> &rgb, double cutoff_deg)
{
  if (kind != "directional" && kind != "point" && kind != "spot")
  {
    throw std::runtime_error("a light is directional, point or spot, not '" + kind + "'");
  }
  // A point light is written as a spot that is open all round: MuJoCo's renderer leaves what
  // type="point" lights dark (4.2).
  char text[400];
  std::snprintf(text, sizeof text,
                "<light name=\"%s\" type=\"%s\" pos=\"0 0 0\" dir=\"1 0 0\" diffuse=\"%.4g %.4g %.4g\" specular=\"0.1 0.1 0.1\" "
                "castshadow=\"false\"%s",
                name.c_str(), kind == "point" ? "spot" : kind.c_str(), std::clamp(rgb[0], 0.0, 1.0), std::clamp(rgb[1], 0.0, 1.0), std::clamp(rgb[2], 0.0, 1.0),
                kind == "point" ? " cutoff=\"180\" attenuation=\"1 0 0.02\"/>" : "");
  std::string xml = text;
  if (kind == "spot")
  {
    std::snprintf(text, sizeof text, " cutoff=\"%.4g\" exponent=\"5\"/>", std::clamp(cutoff_deg, 1.0, 90.0));
    xml += text;
  }
  else if (kind == "directional")
  {
    xml += "/>";
  }
  return xml;
}

std::string poseAttributes(const Pose &pose)
{
  return "pos=\"" + nums(pose.xyz) + "\" quat=\"" + nums(pose.quat) + "\"";
}

const char *need(const XMLElement *e, const char *attribute, const std::string &where)
{
  const char *v = e->Attribute(attribute);
  if (!v)
  {
    throw std::runtime_error(where + ": no '" + attribute + "'");
  }
  return v;
}

// The convex pieces of a collision mesh, kept for the next robot with the same mesh (cutting
// one takes seconds). By file, scale and settings; a file changed on disk is not noticed.
const detail::Decomposition &piecesOf(const std::string &file, const std::array<double, 3> &scale,
                                      const ConvertOptions &options)
{
  static std::mutex                                                                  mutex;
  static std::map<std::string, detail::Decomposition> cache;
  const std::string key = file + "|" + nums(scale) + "|" + std::to_string(options.decomposition_max_hulls) + "|" +
                          std::to_string(options.decomposition_resolution);
  std::lock_guard<std::mutex> lock(mutex);
  const auto                  it = cache.find(key);
  if (it != cache.end())
  {
    return it->second;
  }
  detail::TriangleSoup mesh = detail::readMeshFile(file);
  for (auto &v : mesh.vertices)
  {
    v = {v[0] * scale[0], v[1] * scale[1], v[2] * scale[2]};
  }
  detail::DecompositionOptions settings;
  settings.max_hulls  = options.decomposition_max_hulls;
  settings.resolution = options.decomposition_resolution;
  return cache[key] = detail::convexPieces(mesh, settings);
}


struct Converter
{
  const std::string    &robot;
  const ConvertOptions &options;
  RobotModel           &out;

  std::map<std::string, const XMLElement *>              links;
  std::map<std::string, std::vector<const XMLElement *>> children;  // by parent link
  std::map<std::string, double>                          friction;  // by collision material
  std::set<std::string>                                  friction_own;  // materials with combine="minimum"
  std::map<std::string, int>                             sensor_group;  // materials for the sensors only: their group
  std::map<std::string, std::string>                     colours;       // <material name> -> rgba
  std::map<std::string, std::string>                     visual_meshes; // by file and scale
  size_t                                                 solid_shapes{0}, sensor_shapes{0};
  std::map<std::string, std::vector<std::string>>        mesh_names;    // by file and scale: its shapes' meshes;
                                                                        // when cut, the pieces and last the whole
  std::ostringstream                                     assets;
  std::map<std::string, std::string>                     interface_of;  // commanded joints
  std::map<std::string, double>                          effort_max_of; // <param name="max"> of an effort interface
  std::map<std::string, const XMLElement *>              servo_of;      // <servo_model> by joint
  std::ostringstream                                     bodies, actuators, sensors;

  // The shapes of one <collision>: one, or the convex pieces of a mesh.
  std::vector<std::string> geomXml(const XMLElement *collision, const std::string &link)
  {
    const XMLElement *geometry = collision->FirstChildElement("geometry");
    if (!geometry)
    {
      throw std::runtime_error("link " + link + ": a <collision> without <geometry>");
    }
    const Pose               pose = originOf(collision);
    std::string              shape;
    std::vector<std::string> shapes;
    bool                     cut_mesh = false;  // shapes: a mesh's convex pieces, and last the mesh itself
    if (const XMLElement *sphere = geometry->FirstChildElement("sphere"))
    {
      shape = "type=\"sphere\" size=\"" + num(sphere->DoubleAttribute("radius")) + "\" pos=\"" + nums(pose.xyz) + "\"";
    }
    else if (const XMLElement *box = geometry->FirstChildElement("box"))
    {
      const auto size = vec3(need(box, "size", "link " + link + " <box>"));
      shape = "type=\"box\" size=\"" + nums(std::array<double, 3>{size[0] / 2, size[1] / 2, size[2] / 2}) + "\" " +
              poseAttributes(pose);
    }
    else if (const XMLElement *cylinder = geometry->FirstChildElement("cylinder"))
    {
      shape = "type=\"cylinder\" size=\"" + num(cylinder->DoubleAttribute("radius")) + " " +
              num(cylinder->DoubleAttribute("length") / 2) + "\" " + poseAttributes(pose);
    }
    else if (const XMLElement *mesh = geometry->FirstChildElement("mesh"))
    {
      const std::string file = meshFilePath(need(mesh, "filename", "link " + link + " <mesh>"), options.package_roots);
      if (file.find("://") != std::string::npos)
      {
        out.warnings.push_back("link " + link + ": collision mesh '" + file + "' is not found " +
                               "(a package:// is looked up in AMENT_PREFIX_PATH and spawnable_paths), left out");
        return {};
      }
      const std::string scale = mesh->Attribute("scale") ? mesh->Attribute("scale") : "1 1 1";
      std::vector<std::string> &names = mesh_names[file + "|" + scale];
      if (names.empty())
      {
        const std::string name = scoped(robot, "mesh" + std::to_string(mesh_names.size()));
        // A mesh that is not convex is cut into convex pieces, as the Unity simulator's URDF
        // importer does. One whose hull the cutting hardly makes smaller (a wheel with a bore:
        // V-HACD would still cut it into as many pieces as it may) stays one hull, MuJoCo's of
        // the file itself: round, as a wheel has to be.
        std::string how = "one convex hull";
        if (options.decompose_meshes)
        {
          try
          {
            const detail::Decomposition &result = piecesOf(file, vec3(scale.c_str()), options);
            const auto                  &cut    = result.pieces;
            const bool worth = cut.size() > 1 && result.hull_volume > options.decomposition_min_ratio * result.pieces_volume;
            char       share[80];
            std::snprintf(share, sizeof(share), "%zu convex pieces of %.0f %% of its hull's volume", cut.size(),
                          result.hull_volume > 0.0 ? 100.0 * result.pieces_volume / result.hull_volume : 0.0);
            how = worth ? share : "one convex hull (cutting it gives " + std::string(share) + ": convex enough)";
            for (size_t i = 0; worth && i < cut.size(); ++i)
            {
              std::string points;
              for (const auto &p : cut[i])
              {
                points += (points.empty() ? "" : " ") + nums(p);
              }
              names.push_back(name + "_" + std::to_string(i));
              assets << "    <mesh name=\"" << names.back() << "\" vertex=\"" << points << "\"/>\n";
            }
          }
          catch (const std::exception &e)
          {
            out.warnings.push_back("link " + link + ": collision mesh not cut into convex pieces (" + e.what() +
                                   "), one convex hull");
          }
        }
        // The file itself: the one shape of a mesh that is not cut; of one that is, what the
        // LiDARs see (MuJoCo's rays meet a mesh's own triangles, not its hull).
        names.push_back(name);
        assets << "    <mesh name=\"" << name << "\" file=\"" << file << "\" scale=\"" << scale << "\"/>\n";
        out.notes.push_back("link " + link + ": collision mesh " + file.substr(file.rfind('/') + 1) + " as " + how);
      }
      for (const std::string &name : names)
      {
        shapes.push_back("type=\"mesh\" mesh=\"" + name + "\" " + poseAttributes(pose));
      }
      cut_mesh = names.size() > 1;
    }
    else
    {
      out.warnings.push_back("link " + link + ": a collision shape of a kind not supported was left out");
      return {};
    }
    std::string       extra;
    int               sensors_only = -1;  // the group of a shape that is for the sensors only
    const XMLElement *material     = collision->FirstChildElement("collision_material");
    if (material && material->Attribute("name"))
    {
      const auto group = sensor_group.find(material->Attribute("name"));
      sensors_only     = group != sensor_group.end() ? group->second : -1;
      const auto it = friction.find(material->Attribute("name"));
      if (it != friction.end())
      {
        extra = " friction=\"" + num(it->second) + " 0.005 0.0001\"";
        if (friction_own.count(it->first))
        {
          extra += " priority=\"1\"";
        }
      }
    }
    // Who meets whom: a robot's shapes (contype 2, conaffinity 1) meet the world and the
    // objects (contype 1, conaffinity 1), not each other -- neither within one robot, where
    // wheels and body may overlap, nor between two robots (mujoco_sim_node gives each robot
    // bits of its own so that two robots do meet: collideWithOtherRobots). Objects meet
    // everything. They are in group 0, which the LiDARs see; a robot's own shapes are taken
    // out while its LiDARs scan (mujoco_sim_node).
    if (shapes.empty())
    {
      shapes.push_back(shape);
    }
    // A cut mesh: its pieces collide and are out of the LiDARs' sight (group 3); the mesh
    // itself is seen and collides with nothing.
    if (sensors_only >= 0)
    {
      // Seen by the sensors, colliding with nothing: of a mesh the mesh itself, not its pieces.
      ++sensor_shapes;
      return {"<geom " + shapes.back() + " group=\"" + std::to_string(sensors_only) +
              "\" contype=\"0\" conaffinity=\"0\"/>"};
    }
    ++solid_shapes;
    for (size_t i = 0; i < shapes.size(); ++i)
    {
      if (cut_mesh && i + 1 == shapes.size())
      {
        shapes[i] = "<geom " + shapes[i] + " contype=\"0\" conaffinity=\"0\"/>";
        continue;
      }
      shapes[i] = "<geom " + shapes[i] + extra + (cut_mesh ? " group=\"" + std::to_string(kGroupMeshPieces) + "\"" : "") +
                  (out.articulated ? " contype=\"2\"" : " contype=\"1\"") + " conaffinity=\"1\"/>";
    }
    return shapes;
  }

  // A <visual>: a shape for the cameras only. It has no mass, collides with nothing and is in
  // the group no sensor's ray sees.
  std::string visualXml(const XMLElement *visual, const std::string &link)
  {
    const XMLElement *geometry = visual->FirstChildElement("geometry");
    if (!geometry)
    {
      return "";
    }
    const Pose  pose = originOf(visual);
    std::string shape;
    if (const XMLElement *sphere = geometry->FirstChildElement("sphere"))
    {
      shape = "type=\"sphere\" size=\"" + num(sphere->DoubleAttribute("radius")) + "\" pos=\"" + nums(pose.xyz) + "\"";
    }
    else if (const XMLElement *box = geometry->FirstChildElement("box"))
    {
      const auto size = vec3(need(box, "size", "link " + link + " <box>"));
      shape = "type=\"box\" size=\"" + nums(std::array<double, 3>{size[0] / 2, size[1] / 2, size[2] / 2}) + "\" " +
              poseAttributes(pose);
    }
    else if (const XMLElement *cylinder = geometry->FirstChildElement("cylinder"))
    {
      shape = "type=\"cylinder\" size=\"" + num(cylinder->DoubleAttribute("radius")) + " " +
              num(cylinder->DoubleAttribute("length") / 2) + "\" " + poseAttributes(pose);
    }
    else if (const XMLElement *mesh = geometry->FirstChildElement("mesh"))
    {
      const std::string file = meshFilePath(mesh->Attribute("filename") ? mesh->Attribute("filename") : "", options.package_roots);
      std::string       extension = file.size() >= 4 ? file.substr(file.size() - 4) : "";
      for (char &ch : extension)
      {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
      }
      if (file.find("://") != std::string::npos || (extension != ".stl" && extension != ".obj"))
      {
        out.notes.push_back("link " + link + ": the visual mesh " + file.substr(file.rfind('/') + 1) +
                            (file.find("://") != std::string::npos ? " is not found" : " is not read (only .stl and .obj files are)") +
                            "; the cameras see the link's collision shapes");
        return "";
      }
      const std::string scale = mesh->Attribute("scale") ? mesh->Attribute("scale") : "1 1 1";
      std::string      &name  = visual_meshes[file + "|" + scale];
      if (name.empty())
      {
        name = scoped(robot, "visual" + std::to_string(visual_meshes.size()));
        assets << "    <mesh name=\"" << name << "\" file=\"" << file << "\" scale=\"" << scale << "\"/>\n";
      }
      shape = "type=\"mesh\" mesh=\"" + name + "\" " + poseAttributes(pose);
    }
    else
    {
      return "";
    }
    // The colour: of the <material> itself, or of the robot's material of that name.
    std::string       rgba     = "0.7 0.7 0.7 1";
    const XMLElement *material = visual->FirstChildElement("material");
    if (material)
    {
      const XMLElement *colour = material->FirstChildElement("color");
      if (colour && colour->Attribute("rgba"))
      {
        rgba = colour->Attribute("rgba");
      }
      else if (material->Attribute("name") && colours.count(material->Attribute("name")))
      {
        rgba = colours[material->Attribute("name")];
      }
    }
    return "<geom " + shape + " rgba=\"" + rgba + "\" mass=\"0\" group=\"" + std::to_string(kGroupMeshPieces) +
           "\" contype=\"0\" conaffinity=\"0\"/>";
  }

  void emitLink(const std::string &link, const XMLElement *joint, const Pose &pose, int depth)
  {
    const std::string indent(static_cast<size_t>(4 + 2 * depth), ' ');
    bodies << indent << "<body name=\"" << scoped(robot, link) << "\" " << poseAttributes(pose) << ">\n";
    if (!joint)
    {
      // A root link named "world" is the world: what hangs on it stays where it is spawned
      // (as in the Unity simulator). Any other root is free to move.
      if (link != "world")
      {
        bodies << indent << "  <freejoint name=\"" << scoped(robot, "root") << "\"/>\n";
      }
    }
    else
    {
      const std::string type = need(joint, "type", "joint");
      const std::string name = need(joint, "name", "joint");
      if (type != "fixed")
      {
        if (type != "continuous" && type != "revolute" && type != "prismatic")
        {
          throw std::runtime_error("joint " + name + ": type '" + type + "' is not supported");
        }
        const XMLElement *axis     = joint->FirstChildElement("axis");
        const XMLElement *dynamics = joint->FirstChildElement("dynamics");
        const XMLElement *limit    = joint->FirstChildElement("limit");
        bodies << indent << "  <joint name=\"" << scoped(robot, name) << "\" type=\""
               << (type == "prismatic" ? "slide" : "hinge") << "\" axis=\""
               << nums(vec3(axis ? axis->Attribute("xyz") : nullptr, {1.0, 0.0, 0.0})) << "\"";
        if (dynamics && dynamics->DoubleAttribute("damping") > 0.0)
        {
          bodies << " damping=\"" << num(dynamics->DoubleAttribute("damping")) << "\"";
        }
        if (dynamics && dynamics->DoubleAttribute("friction") > 0.0)
        {
          bodies << " frictionloss=\"" << num(dynamics->DoubleAttribute("friction")) << "\"";
        }
        const bool limited = type != "continuous" && limit && limit->Attribute("lower") && limit->Attribute("upper");
        if (limited)
        {
          // A hinge's range is in degrees: MJCF's default, which the model is written for
          // (composeModel refuses a world file that says otherwise).
          const double unit = type == "prismatic" ? 1.0 : 180.0 / 3.14159265358979323846;
          bodies << " range=\"" << num(limit->DoubleAttribute("lower") * unit) << " "
                 << num(limit->DoubleAttribute("upper") * unit) << "\"";
        }
        bodies << "/>\n";
        out.joints.push_back(name);

        const auto commanded = interface_of.find(name);
        if (commanded != interface_of.end())
        {
          std::string force;
          if (limit && limit->DoubleAttribute("effort") > 0.0)
          {
            const double f = limit->DoubleAttribute("effort") * options.effort_scale;
            force = " forcerange=\"" + num(-f) + " " + num(f) + "\"";
          }
          const std::string common =
              "name=\"" + scoped(robot, name) + "\" joint=\"" + scoped(robot, name) + "\"" + force;
          const XMLElement *drive      = joint->FirstChildElement("drive");
          const auto        servo_at   = servo_of.find(name);
          double            effort_limit = std::numeric_limits<double>::infinity();
          if (commanded->second == "effort")
          {
            // Torque control: the command's effort is the joint's generalized force, with no
            // drive beside it. The limits are taken as written, in N m (N): the Unity simulator
            // compares them with the commanded torque itself.
            const auto max = effort_max_of.find(name);
            if (max != effort_max_of.end()) { effort_limit = max->second; }
            if (limit && limit->DoubleAttribute("effort") > 0.0)
            {
              effort_limit = std::min(effort_limit, limit->DoubleAttribute("effort"));
            }
            actuators << "    <motor name=\"" << scoped(robot, name) << "\" joint=\"" << scoped(robot, name) << "\"";
            if (std::isfinite(effort_limit))
            {
              actuators << " ctrllimited=\"true\" ctrlrange=\"" << num(-effort_limit) << " " << num(effort_limit) << "\"";
            }
            actuators << "/>\n";
            out.notes.push_back("joint " + name + ": torque command" +
                                (std::isfinite(effort_limit) ? ", within " + num(effort_limit) : std::string(", no limit")));
          }
          else if (servo_at != servo_of.end())
          {
            // The joint's servo with friction and backlash: the node keeps its rotor and gives
            // the actuator the transmission's pull (servo.hpp); the spring and the damper to
            // the joint are the actuator's bias, the damper's part being set at every step.
            servo::Spec spec;
            spec.joint     = name;
            spec.joint_side_scale = options.servo_joint_side_scale;
            spec.prismatic = type == "prismatic";
            spec.limited   = limited;
            spec.lower     = limited ? limit->DoubleAttribute("lower") : 0.0;
            spec.upper     = limited ? limit->DoubleAttribute("upper") : 0.0;
            // What <motor> leaves out is the joint's own, as written (the Unity simulator
            // takes the numbers of <drive> and <limit effort> as SI ones here).
            spec.p_gain = drive ? drive->DoubleAttribute("stiffness") : 0.0;
            spec.d_gain = drive ? drive->DoubleAttribute("damping") : 0.0;
            if (limit && limit->DoubleAttribute("effort") > 0.0) { spec.torque_limit = limit->DoubleAttribute("effort"); }
            if (const XMLElement *motor = servo_at->second->FirstChildElement("motor"))
            {
              spec.inertia = motor->DoubleAttribute("inertia", spec.inertia);
              spec.p_gain  = motor->DoubleAttribute("p_gain", spec.p_gain);
              spec.d_gain  = motor->DoubleAttribute("d_gain", spec.d_gain);
              spec.torque_limit = motor->DoubleAttribute("torque_limit", spec.torque_limit);
            }
            if (const XMLElement *f = servo_at->second->FirstChildElement("friction"))
            {
              spec.static_friction   = f->DoubleAttribute("static", 0.0);
              spec.dynamic_friction  = f->DoubleAttribute("dynamic", 0.0);
              spec.stribeck_velocity = f->DoubleAttribute("stribeck_velocity", spec.stribeck_velocity);
              spec.viscous           = f->DoubleAttribute("viscous", 0.0);
            }
            if (const XMLElement *b = servo_at->second->FirstChildElement("backlash"))
            {
              spec.backlash_width = b->DoubleAttribute("width", 0.0);
              spec.stiffness      = b->DoubleAttribute("stiffness", spec.stiffness);
              spec.damping        = b->DoubleAttribute("damping", spec.damping);
            }
            if (spec.p_gain <= 0.0)
            {
              out.warnings.push_back("servo_model of joint " + name + ": no p_gain (nor a <drive stiffness>), the servo does not hold");
            }
            actuators << "    <general name=\"" << scoped(robot, name) << "\" joint=\"" << scoped(robot, name)
                      << "\" gainprm=\"1\" biastype=\"affine\" biasprm=\"0 " << num(-spec.joint_side_scale * spec.stiffness)
                      << " " << num(-spec.joint_side_scale * spec.damping) << "\"/>\n";
            out.servos.push_back(spec);
            out.notes.push_back("joint " + name + ": servo model, friction static " + num(spec.static_friction) + " dynamic " +
                                num(spec.dynamic_friction) + ", backlash " + num(spec.backlash_width) + ", transmission K " +
                                num(spec.stiffness) + " D " + num(spec.damping) + ", motor Kp " + num(spec.p_gain) + " Kd " +
                                num(spec.d_gain) + " J " + num(spec.inertia));
          }
          else if (commanded->second == "velocity")
          {
            // <drive stiffness="0" damping="0">: a drive that is written to push nothing, which
            // is how a URDF of the Unity simulator makes a wheel passive while it keeps its
            // command interface. With a gain here it would hold the wheel at the speed 0 of a
            // command that never comes: a brake, and the robot drags the wheel along the floor.
            const bool passive = drive && drive->Attribute("damping") && drive->DoubleAttribute("damping") == 0.0 &&
                                 drive->DoubleAttribute("stiffness") == 0.0;
            actuators << "    <velocity " << common << " kv=\"" << num(passive ? 0.0 : options.velocity_kv) << "\"/>\n";
            if (passive)
            {
              out.notes.push_back("joint " + name + ": <drive> with no stiffness and no damping, left to turn freely");
            }
          }
          else if (drive && drive->DoubleAttribute("stiffness") > 0.0 &&
                   drive->DoubleAttribute("stiffness") < options.position_kp)
          {
            // A soft position servo, as its <drive> says.
            actuators << "    <position " << common << " kp=\"" << num(drive->DoubleAttribute("stiffness")) << "\" kv=\""
                      << num(drive->DoubleAttribute("damping")) << "\"/>\n";
          }
          else
          {
            actuators << "    <position " << common << " kp=\"" << num(options.position_kp) << "\" dampratio=\""
                      << num(options.position_dampratio) << "\"/>\n";
          }
          double velocity_limit = std::numeric_limits<double>::infinity();
          if (limit && limit->DoubleAttribute("velocity") > 0.0) { velocity_limit = limit->DoubleAttribute("velocity"); }
          out.commanded.push_back({name, commanded->second, effort_limit, velocity_limit});
        }
      }
    }

    const XMLElement *element = links.at(link);
    if (const XMLElement *inertial = element->FirstChildElement("inertial"))
    {
      const Pose        pose_i  = originOf(inertial);
      const XMLElement *mass    = inertial->FirstChildElement("mass");
      const XMLElement *inertia = inertial->FirstChildElement("inertia");
      if (!mass || !inertia)
      {
        throw std::runtime_error("link " + link + ": <inertial> without <mass> or <inertia>");
      }
      // The inertia is given about the inertial frame's axes: turned into the link's axes
      // here (I' = R I R^T), since MuJoCo takes a full inertia matrix without an orientation.
      const double ixx = inertia->DoubleAttribute("ixx"), iyy = inertia->DoubleAttribute("iyy");
      const double izz = inertia->DoubleAttribute("izz"), ixy = inertia->DoubleAttribute("ixy");
      const double ixz = inertia->DoubleAttribute("ixz"), iyz = inertia->DoubleAttribute("iyz");
      const double I[3][3] = {{ixx, ixy, ixz}, {ixy, iyy, iyz}, {ixz, iyz, izz}};
      const double w = pose_i.quat[0], x = pose_i.quat[1], y = pose_i.quat[2], z = pose_i.quat[3];
      const double R[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
                              {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
                              {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
      double J[3][3] = {};
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
          for (int k = 0; k < 3; ++k)
            for (int l = 0; l < 3; ++l)
              J[a][b] += R[a][k] * I[k][l] * R[b][l];
      bodies << indent << "  <inertial pos=\"" << nums(pose_i.xyz) << "\" mass=\"" << num(mass->DoubleAttribute("value"))
             << "\" fullinertia=\"" << num(J[0][0]) << " " << num(J[1][1]) << " " << num(J[2][2]) << " " << num(J[0][1])
             << " " << num(J[0][2]) << " " << num(J[1][2]) << "\"/>\n";
    }
    for (const XMLElement *c = element->FirstChildElement("collision"); c; c = c->NextSiblingElement("collision"))
    {
      for (const std::string &geom : geomXml(c, link))
      {
        bodies << indent << "  " << geom << "\n";
      }
    }
    for (const XMLElement *v = options.visuals ? element->FirstChildElement("visual") : nullptr; v;
         v                   = v->NextSiblingElement("visual"))
    {
      const std::string geom = visualXml(v, link);
      if (!geom.empty())
      {
        bodies << indent << "  " << geom << "\n";
      }
    }
    // Lights on the link (not of URDF itself): <light type="directional|point|spot"
    // rgb="r g b" cutoff="degrees"/>, at the link's origin and shining along its +x.
    int lights = 0;
    for (const XMLElement *l = element->FirstChildElement("light"); l; l = l->NextSiblingElement("light"))
    {
      std::array<double, 3> rgb{1.0, 1.0, 1.0};
      if (l->Attribute("rgb"))
      {
        std::istringstream text(l->Attribute("rgb"));
        text >> rgb[0] >> rgb[1] >> rgb[2];
      }
      bodies << indent << "  "
             << lightElement(scoped(robot, link + "/light" + (lights ? std::to_string(lights) : std::string())),
                         l->Attribute("type") ? l->Attribute("type") : "point", rgb, l->DoubleAttribute("cutoff", 30.0))
             << "\n";
      ++lights;
    }
    // What the extensions add to this link (a camera, a site for an IMU).
    const auto extra = options.link_children.find(link);
    if (extra != options.link_children.end())
    {
      bodies << extra->second;
    }
    const auto it = children.find(link);
    if (it != children.end())
    {
      for (const XMLElement *child_joint : it->second)
      {
        emitLink(need(child_joint->FirstChildElement("child"), "link", "joint <child>"), child_joint,
                 originOf(child_joint), depth + 1);
      }
    }
    bodies << indent << "</body>\n";
  }
};

}  // namespace

Pose poseFromRpy(const std::array<double, 3> &xyz, const std::array<double, 3> &rpy)
{
  Pose pose;
  pose.xyz  = xyz;
  pose.quat = quatFromRpy(rpy);
  return pose;
}

void setRootPose(RobotModel &model, const Pose &pose)
{
  // Both converters write the root as <body name="..." pos="..." quat="...">.
  const size_t pos_at  = model.bodies.find(" pos=\"");
  const size_t quat_at = model.bodies.find(" quat=\"", pos_at == std::string::npos ? 0 : pos_at);
  const size_t end     = quat_at == std::string::npos ? std::string::npos : model.bodies.find('"', quat_at + 7);
  if (pos_at == std::string::npos || end == std::string::npos || pos_at > model.bodies.find('>'))
  {
    throw std::runtime_error("the model of '" + model.name + "' has no root pose to change");
  }
  model.bodies.replace(pos_at + 1, end - pos_at, poseAttributes(pose));
}

std::string urdfRobotName(const std::string &urdf_xml)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf_xml.c_str(), urdf_xml.size()) != tinyxml2::XML_SUCCESS)
  {
    return "";
  }
  const XMLElement *root = doc.FirstChildElement("robot");
  return (root && root->Attribute("name")) ? root->Attribute("name") : "";
}

RobotModel convertUrdf(const std::string &urdf_xml, const std::string &name, const Pose &pose,
                       const ConvertOptions &options)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf_xml.c_str(), urdf_xml.size()) != tinyxml2::XML_SUCCESS)
  {
    throw std::runtime_error(std::string("URDF does not parse: ") + doc.ErrorStr());
  }
  const XMLElement *root = doc.FirstChildElement("robot");
  if (!root)
  {
    throw std::runtime_error("URDF has no <robot>");
  }

  RobotModel out;
  out.name = name;
  Converter c{name, options, out, {}, {}, {}, {}, {}, {}, {}, 0, 0, {}, {}, {}, {}, {}, {}, {}, {}};

  std::set<std::string> child_links;
  for (const XMLElement *l = root->FirstChildElement("link"); l; l = l->NextSiblingElement("link"))
  {
    c.links[need(l, "name", "link")] = l;
  }
  for (const XMLElement *j = root->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint"))
  {
    const XMLElement *parent = j->FirstChildElement("parent");
    const XMLElement *child  = j->FirstChildElement("child");
    if (!parent || !child)
    {
      throw std::runtime_error(std::string("joint ") + need(j, "name", "joint") + ": no <parent> or <child>");
    }
    const std::string parent_link = need(parent, "link", "joint <parent>");
    const std::string child_link  = need(child, "link", "joint <child>");
    if (!c.links.count(parent_link) || !c.links.count(child_link))
    {
      throw std::runtime_error(std::string("joint ") + j->Attribute("name") + ": a link that does not exist");
    }
    c.children[parent_link].push_back(j);
    child_links.insert(child_link);
  }
  for (const XMLElement *m = root->FirstChildElement("material"); m; m = m->NextSiblingElement("material"))
  {
    const XMLElement *colour = m->FirstChildElement("color");
    if (m->Attribute("name") && colour && colour->Attribute("rgba"))
    {
      c.colours[m->Attribute("name")] = colour->Attribute("rgba");
    }
  }
  for (const XMLElement *m = root->FirstChildElement("collision_material"); m;
       m                   = m->NextSiblingElement("collision_material"))
  {
    const XMLElement *f = m->FirstChildElement("friction");
    if (m->Attribute("name") && f && f->Attribute("static"))
    {
      c.friction[m->Attribute("name")] = f->DoubleAttribute("static");
      // The Unity simulator takes the smaller of the two shapes' values for these (a caster
      // without friction on any floor): the shape's own value, whatever it meets.
      if (f->Attribute("combine") && std::string(f->Attribute("combine")) == "minimum")
      {
        c.friction_own.insert(m->Attribute("name"));
      }
    }
    if (!m->Attribute("name"))
    {
      continue;
    }
    // <sensor_only/> (value="false" takes it back) and <magnetic_tape polarity="track|marker"/>,
    // which is for the sensors only as well.
    const XMLElement *sensor_only = m->FirstChildElement("sensor_only");
    if (sensor_only && flagOf(sensor_only->Attribute("value"), true))
    {
      c.sensor_group[m->Attribute("name")] = kGroupSensorOnly;
    }
    if (const XMLElement *tape = m->FirstChildElement("magnetic_tape"))
    {
      std::string polarity = tape->Attribute("polarity") ? tape->Attribute("polarity") : "track";
      for (char &ch : polarity)
      {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
      }
      if (polarity != "track" && polarity != "marker")
      {
        out.warnings.push_back("collision_material '" + std::string(m->Attribute("name")) + "': polarity '" + polarity +
                               "' is not known, taken for track");
      }
      c.sensor_group[m->Attribute("name")] = polarity == "marker" ? kGroupTapeMarker : kGroupTapeTrack;
    }
  }

  // <ros2_control>: the commanded joints and the topics.
  out.joint_commands_topic = "/" + name + "/joint_command";
  out.joint_states_topic   = "/" + name + "/joint_states";
  out.ground_truth_topic   = "/" + name + "/ground_truth";
  for (const XMLElement *rc = root->FirstChildElement("ros2_control"); rc; rc = rc->NextSiblingElement("ros2_control"))
  {
    if (const XMLElement *hardware = rc->FirstChildElement("hardware"))
    {
      for (const XMLElement *p = hardware->FirstChildElement("param"); p; p = p->NextSiblingElement("param"))
      {
        const std::string key   = p->Attribute("name") ? p->Attribute("name") : "";
        const std::string value = p->GetText() ? p->GetText() : "";
        if (key == "joint_commands_topic") { out.joint_commands_topic = value; }
        if (key == "joint_states_topic") { out.joint_states_topic = value; }
        if (key == "ground_truth_topic") { out.ground_truth_topic = value; }
        if (key == "command_timeout")
        {
          try { out.command_timeout = std::max(0.0, std::stod(value)); }
          catch (const std::exception &) { out.warnings.push_back("command_timeout '" + value + "' is not a number, left out"); }
        }
      }
    }
    for (const XMLElement *j = rc->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint"))
    {
      if (!j->Attribute("name"))
      {
        continue;
      }
      // Position or velocity: the first of them written. Effort: torque control, when it is
      // the only one (with position or velocity beside it the drive is kept, as in the Unity
      // simulator).
      const std::string joint = j->Attribute("name");
      std::string       drive_interface;
      bool              effort = false;
      double            effort_max = std::numeric_limits<double>::infinity();
      for (const XMLElement *command = j->FirstChildElement("command_interface"); command;
           command = command->NextSiblingElement("command_interface"))
      {
        const std::string interface = command->Attribute("name") ? command->Attribute("name") : "";
        if (interface == "velocity" || interface == "position")
        {
          if (drive_interface.empty()) { drive_interface = interface; }
        }
        else if (interface == "effort")
        {
          effort = true;
          for (const XMLElement *p = command->FirstChildElement("param"); p; p = p->NextSiblingElement("param"))
          {
            if (p->Attribute("name") && std::string(p->Attribute("name")) == "max" && p->GetText())
            {
              const double max = std::fabs(std::atof(p->GetText()));
              if (max > 0.0) { effort_max = std::min(effort_max, max); }
            }
          }
        }
        else
        {
          out.warnings.push_back("joint " + joint + ": command interface '" + interface + "' is not supported");
        }
      }
      if (!drive_interface.empty())
      {
        c.interface_of[joint] = drive_interface;
        if (effort)
        {
          out.warnings.push_back("joint " + joint + ": effort beside " + drive_interface +
                                 " as command interfaces, commanded by " + drive_interface);
        }
      }
      else if (effort)
      {
        c.interface_of[joint] = "effort";
        if (std::isfinite(effort_max)) { c.effort_max_of[joint] = effort_max; }
      }
    }
  }

  // <servo_model joint="...">: read where the joint's actuator is made.
  for (const XMLElement *m = root->FirstChildElement("servo_model"); m; m = m->NextSiblingElement("servo_model"))
  {
    const std::string joint = m->Attribute("joint") ? m->Attribute("joint") : "";
    if (!c.interface_of.count(joint))
    {
      out.warnings.push_back("servo_model of joint '" + joint + "': not a joint commanded by position or velocity, left out");
      continue;
    }
    if (c.interface_of[joint] == "effort")
    {
      out.warnings.push_back("servo_model of joint '" + joint + "': the joint is commanded by effort, left out");
      continue;
    }
    c.servo_of[joint] = m;
  }

  // <unity><sensor>: the sensor's name is the link it sits on.
  // The sensors are in <simulation>, or in <unity> as the older URDFs have it (the Unity
  // simulator looks for them in that order).
  const char *sensors_in = root->FirstChildElement("simulation") ? "simulation" : "unity";
  for (const XMLElement *unity = root->FirstChildElement(sensors_in); unity; unity = unity->NextSiblingElement(sensors_in))
  {
    for (const XMLElement *s = unity->FirstChildElement("sensor"); s; s = s->NextSiblingElement("sensor"))
    {
      const std::string link = s->Attribute("name") ? s->Attribute("name") : "";
      const std::string type = s->Attribute("type") ? s->Attribute("type") : "";
      if (!c.links.count(link))
      {
        out.warnings.push_back("sensor '" + link + "': no link of that name, left out");
        continue;
      }
      if (std::find(options.extension_sensor_types.begin(), options.extension_sensor_types.end(), type) ==
          options.extension_sensor_types.end())
      {
        // (A type that an extension has named is that extension's.)
        out.warnings.push_back("sensor '" + link + "' of type '" + type + "' is not supported, left out");
      }
    }
  }

  for (const XMLElement *j = root->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint"))
  {
    out.articulated = out.articulated || std::string(need(j, "type", "joint")) != "fixed";
  }

  std::vector<std::string> roots;
  for (const auto &l : c.links)
  {
    if (!child_links.count(l.first))
    {
      roots.push_back(l.first);
    }
  }
  if (roots.size() != 1)
  {
    throw std::runtime_error("URDF must have one root link, has " + std::to_string(roots.size()));
  }
  out.root_link = roots[0];
  c.emitLink(roots[0], nullptr, pose, 0);
  if (roots[0] != "world" && c.sensor_shapes > 0 && c.solid_shapes == 0)
  {
    out.warnings.push_back("every collision shape is for the sensors only and the root link is not \"world\": "
                           "nothing holds it and it falls through the floor");
  }
  for (const auto &commanded : c.interface_of)
  {
    bool found = false;
    for (const auto &j : out.commanded)
    {
      found = found || j.joint == commanded.first;
    }
    if (!found)
    {
      out.warnings.push_back("ros2_control joint '" + commanded.first + "' is not a moving joint of the URDF");
    }
  }
  out.assets    = c.assets.str();
  out.bodies    = c.bodies.str();
  out.actuators = c.actuators.str();
  out.sensors   = c.sensors.str() + options.sensors;
  return out;
}

std::string composeModel(const std::string &world_xml, const std::vector<RobotModel> &robots)
{
  std::string assets, bodies, actuators, sensors;
  for (const auto &r : robots)
  {
    assets += r.assets;
    bodies += r.bodies;
    actuators += r.actuators;
    sensors += r.sensors;
  }
  std::string  xml      = world_xml;
  // The robots' joint ranges are written in degrees, MJCF's default.
  for (size_t at = xml.find("<compiler"); at != std::string::npos; at = xml.find("<compiler", at + 1))
  {
    const std::string element = xml.substr(at, xml.find('>', at) - at);
    if (element.find("radian") != std::string::npos)
    {
      throw std::runtime_error("the world file sets <compiler angle=\"radian\">: leave the angles in degrees");
    }
  }
  const size_t world_at = xml.rfind("</worldbody>");
  if (world_at == std::string::npos)
  {
    throw std::runtime_error("the world file has no </worldbody>");
  }
  xml.insert(world_at, bodies);
  const size_t end_at = xml.rfind("</mujoco>");
  if (end_at == std::string::npos)
  {
    throw std::runtime_error("the world file has no </mujoco>");
  }
  std::string tail;
  if (!assets.empty())
  {
    tail += "  <asset>\n" + assets + "  </asset>\n";
  }
  if (!actuators.empty())
  {
    tail += "  <actuator>\n" + actuators + "  </actuator>\n";
  }
  if (!sensors.empty())
  {
    tail += "  <sensor>\n" + sensors + "  </sensor>\n";
  }
  xml.insert(end_at, tail);
  return xml;
}

std::string lightXml(const std::string &name, const std::string &kind, const std::array<double, 3> &rgb, double cutoff_deg)
{
  return lightElement(name, kind, rgb, cutoff_deg);
}

}  // namespace mujoco_sim
