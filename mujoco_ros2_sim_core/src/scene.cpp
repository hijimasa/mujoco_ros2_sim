// See scene.hpp: scene JSON and SDF worlds as objects in the world's frame.
#include "mujoco_ros2_sim_core/scene.hpp"

#include "json.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <sys/stat.h>

namespace mujoco_sim
{
namespace scene
{
namespace
{

using Quat = std::array<double, 4>;  // w x y z
using Vec  = std::array<double, 3>;
const double kPi = 3.14159265358979323846;

Quat multiply(const Quat &a, const Quat &b)
{
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

Vec rotate(const Quat &q, const Vec &v)
{
  const Quat p = multiply(multiply(q, {0.0, v[0], v[1], v[2]}), {q[0], -q[1], -q[2], -q[3]});
  return {p[1], p[2], p[3]};
}

Quat aboutAxis(int axis, double angle)
{
  Quat q{std::cos(angle / 2), 0.0, 0.0, 0.0};
  q[static_cast<size_t>(axis + 1)] = std::sin(angle / 2);
  return q;
}

Pose compose(const Pose &parent, const Pose &child)
{
  Pose      out;
  const Vec moved = rotate(parent.quat, child.xyz);
  out.xyz         = {parent.xyz[0] + moved[0], parent.xyz[1] + moved[1], parent.xyz[2] + moved[2]};
  out.quat        = multiply(parent.quat, child.quat);
  return out;
}

bool fileExists(const std::string &path)
{
  struct stat info;
  return !path.empty() && stat(path.c_str(), &info) == 0 && S_ISREG(info.st_mode);
}

bool directoryExists(const std::string &path)
{
  struct stat info;
  return !path.empty() && stat(path.c_str(), &info) == 0 && S_ISDIR(info.st_mode);
}

std::string joinPath(const std::string &a, const std::string &b)
{
  return (a.empty() || a.back() == '/') ? a + b : a + "/" + b;
}

using json::Json;
using json::JsonReader;
using json::numbers;

// ---- Unity's frame ----------------------------------------------------------------------

Vec unityPosition(const std::vector<double> &p) { return {p[2], -p[0], p[1]}; }

// Quaternion.Euler(x, y, z) [deg]: about z, then x, then y (Unity's order), as a rotation in
// the ROS frame.
Quat unityEuler(double x, double y, double z)
{
  const double radians = kPi / 180.0;
  const Quat   u       = multiply(multiply(aboutAxis(1, y * radians), aboutAxis(0, x * radians)), aboutAxis(2, z * radians));
  // Unity (x, y, z, w) is ROS (-z, x, -y, w).
  return {u[0], -u[3], u[1], -u[2]};
}

// ---- SDF --------------------------------------------------------------------------------

using tinyxml2::XMLElement;

std::vector<double> floats(const char *text)
{
  std::vector<double> out;
  if (!text)
  {
    return out;
  }
  std::istringstream in(text);
  std::string        word;
  while (in >> word)
  {
    char        *end   = nullptr;
    const double value = std::strtod(word.c_str(), &end);
    if (end == word.c_str() || *end != '\0')
    {
      return {};
    }
    out.push_back(value);
  }
  return out;
}

const char *childText(const XMLElement *parent, const char *name)
{
  const XMLElement *e = parent ? parent->FirstChildElement(name) : nullptr;
  return e ? e->GetText() : nullptr;
}

std::string trimmed(const char *text)
{
  std::string s = text ? text : "";
  const size_t first = s.find_first_not_of(" \t\r\n"), last = s.find_last_not_of(" \t\r\n");
  return first == std::string::npos ? "" : s.substr(first, last - first + 1);
}

bool flag(const XMLElement *e, bool fallback)
{
  if (!e)
  {
    return fallback;
  }
  std::string t = trimmed(e->GetText());
  std::transform(t.begin(), t.end(), t.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return t == "1" || t == "true";
}

struct SdfContext
{
  Scene                         &scene;
  const std::vector<std::string> &roots;
  std::set<std::string>          noted;
  int                            count{0};  // of the objects made so far, lights included, for the names

  void note(const std::string &element)
  {
    if (noted.insert(element).second)
    {
      scene.messages.push_back("<" + element + "> is of no use to this simulator and was ignored");
    }
  }
};

Pose sdfPose(const XMLElement *pose, const std::string &label, SdfContext &ctx)
{
  Pose out;
  if (!pose)
  {
    return out;
  }
  if (pose->Attribute("relative_to") && *pose->Attribute("relative_to"))
  {
    ctx.scene.messages.push_back("pose relative_to='" + std::string(pose->Attribute("relative_to")) + "' of '" + label +
                                 "' is not supported (taken as relative to the parent)");
  }
  const std::vector<double> v = floats(pose->GetText());
  if (v.size() >= 3)
  {
    out.xyz = {v[0], v[1], v[2]};
  }
  if (v.size() >= 6)
  {
    out.quat = poseFromRpy({0.0, 0.0, 0.0}, {v[3], v[4], v[5]}).quat;
  }
  return out;
}

bool useModelPath(const std::string &path, std::string &model_dir, std::string &sdf_path)
{
  if (fileExists(path) && path.size() > 4 && path.compare(path.size() - 4, 4, ".sdf") == 0)
  {
    const size_t slash = path.rfind('/');
    model_dir          = slash == std::string::npos ? "" : path.substr(0, slash);
    sdf_path           = path;
    return true;
  }
  if (directoryExists(path) && fileExists(joinPath(path, "model.sdf")))
  {
    model_dir = path;
    sdf_path  = joinPath(path, "model.sdf");
    return true;
  }
  return false;
}

bool resolveModel(const std::string &uri, const std::vector<std::string> &roots, std::string &model_dir,
                  std::string &sdf_path)
{
  std::string relative = uri;
  if (uri.rfind("model://", 0) == 0)
  {
    relative = uri.substr(8);
  }
  else if (uri.rfind("file://", 0) == 0)
  {
    return useModelPath(uri.substr(7), model_dir, sdf_path);
  }
  else if (uri.find("://") != std::string::npos)
  {
    return false;  // from the network: not fetched
  }
  for (const std::string &root : roots)
  {
    if (!root.empty() && useModelPath(joinPath(root, relative), model_dir, sdf_path))
    {
      return true;
    }
  }
  return false;
}

bool resolveMesh(const std::string &uri, const std::string &base_dir, const std::vector<std::string> &roots,
                 std::string &path)
{
  if (uri.empty())
  {
    return false;
  }
  if (uri.rfind("model://", 0) == 0)
  {
    for (const std::string &root : roots)
    {
      if (!root.empty() && fileExists(joinPath(root, uri.substr(8))))
      {
        path = joinPath(root, uri.substr(8));
        return true;
      }
    }
    return false;
  }
  if (uri.rfind("file://", 0) == 0)
  {
    path = uri.substr(7);
    return fileExists(path);
  }
  if (uri[0] == '/')
  {
    path = uri;
    return fileExists(path);
  }
  path = joinPath(base_dir, uri);
  return !base_dir.empty() && fileExists(path);
}

// The first object a link gave, for an actor's trajectory; -1 when it gave none.
int sdfLink(const XMLElement *link, const Pose &model_pose, const std::string &base_dir, SdfContext &ctx,
            const std::string &model_name)
{
  const std::string label     = model_name + "/" + (link->Attribute("name") ? link->Attribute("name") : "");
  const Pose        link_pose = compose(model_pose, sdfPose(link->FirstChildElement("pose"), label, ctx));
  // The shapes are the visuals' (what the Unity simulator shows and collides with), the
  // collisions' when a link has no visual.
  const char *shapes_in = link->FirstChildElement("visual") ? "visual" : "collision";
  if (std::string(shapes_in) == "collision" && link->FirstChildElement("collision"))
  {
    ctx.scene.messages.push_back("link '" + label + "' has no <visual>: the shapes of its <collision> were used");
  }
  int first = -1;
  for (const XMLElement *visual = link->FirstChildElement(shapes_in); visual; visual = visual->NextSiblingElement(shapes_in))
  {
    const std::string name     = label + "/" + (visual->Attribute("name") ? visual->Attribute("name") : "");
    const Pose        pose     = compose(link_pose, sdfPose(visual->FirstChildElement("pose"), name, ctx));
    const XMLElement *geometry = visual->FirstChildElement("geometry");
    if (!geometry)
    {
      ctx.scene.unsupported_elements = true;
      ctx.scene.messages.push_back("'" + name + "' has no <geometry>");
      continue;
    }
    Object object;
    object.pose = pose;
    std::string type;
    if (const XMLElement *box = geometry->FirstChildElement("box"))
    {
      const std::vector<double> size = floats(childText(box, "size"));
      type                           = "Cube";
      object.shape                   = Shape::Box;
      object.size                    = size.size() >= 3 ? Vec{size[0], size[1], size[2]} : Vec{1.0, 1.0, 1.0};
    }
    else if (const XMLElement *cylinder = geometry->FirstChildElement("cylinder"))
    {
      const std::vector<double> radius = floats(childText(cylinder, "radius")), length = floats(childText(cylinder, "length"));
      type                             = "Cylinder";
      object.shape                     = Shape::Cylinder;
      object.size = {radius.empty() ? 0.5 : radius[0], 0.5 * (length.empty() ? 1.0 : length[0]), 0.0};
    }
    else if (const XMLElement *sphere = geometry->FirstChildElement("sphere"))
    {
      const std::vector<double> radius = floats(childText(sphere, "radius"));
      const double              r      = radius.empty() ? 0.5 : radius[0];
      type                             = "Sphere";
      object.shape                     = Shape::Ellipsoid;
      object.size                      = {r, r, r};
    }
    else if (const XMLElement *plane = geometry->FirstChildElement("plane"))
    {
      // A sheet of the given size facing along the normal: a slab a millimetre thick behind it.
      const std::vector<double> size = floats(childText(plane, "size")), normal = floats(childText(plane, "normal"));
      Vec                       n    = normal.size() >= 3 ? Vec{normal[0], normal[1], normal[2]} : Vec{0.0, 0.0, 1.0};
      const double              l    = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
      n                              = l > 1e-9 ? Vec{n[0] / l, n[1] / l, n[2] / l} : Vec{0.0, 0.0, 1.0};
      // The turn that takes z to the normal.
      Quat         align{1.0, 0.0, 0.0, 0.0};
      const double c = n[2];
      if (c < -1.0 + 1e-9)
      {
        align = {0.0, 1.0, 0.0, 0.0};
      }
      else
      {
        const double s = std::sqrt(2.0 * (1.0 + c));
        align          = {s / 2.0, -n[1] / s, n[0] / s, 0.0};
      }
      type             = "Plane";
      object.shape     = Shape::Box;
      object.size      = {size.size() >= 2 ? size[0] : 1.0, size.size() >= 2 ? size[1] : 1.0, 0.001};
      object.offset    = {0.0, 0.0, -0.0005};
      object.pose.quat = multiply(pose.quat, align);
    }
    else if (const XMLElement *mesh = geometry->FirstChildElement("mesh"))
    {
      const std::string uri = trimmed(childText(mesh, "uri"));
      if (!resolveMesh(uri, base_dir, ctx.roots, object.mesh_path))
      {
        ctx.scene.missing_assets = true;
        ctx.scene.messages.push_back("the mesh '" + uri + "' of '" + name + "' was not found");
        continue;
      }
      const std::vector<double> scale = floats(childText(mesh, "scale"));
      type                            = "RosMesh";
      object.shape                    = Shape::Mesh;
      object.mesh_y_up                = false;
      object.mesh_scale               = scale.size() >= 3 ? Vec{scale[0], scale[1], scale[2]} : Vec{1.0, 1.0, 1.0};
    }
    else
    {
      const XMLElement *other = geometry->FirstChildElement();
      ctx.scene.unsupported_elements = true;
      ctx.scene.messages.push_back("the geometry <" + std::string(other ? other->Name() : "?") + "> of '" + name +
                                   "' is not supported and was left out");
      continue;
    }
    object.name = type + "_" + std::to_string(ctx.count++);
    first       = first < 0 ? static_cast<int>(ctx.scene.objects.size()) : first;
    ctx.scene.objects.push_back(object);
  }
  return first;
}

void sdfModel(const XMLElement *model, const Pose &parent, const std::string &base_dir, SdfContext &ctx,
              const std::string &name_override, const Pose *pose_override, int force_static, int depth);

void sdfInclude(const XMLElement *include, const Pose &parent, SdfContext &ctx, int depth)
{
  const std::string uri = trimmed(childText(include, "uri"));
  if (uri.empty())
  {
    ctx.scene.unsupported_elements = true;
    ctx.scene.messages.push_back("an <include> has no <uri>");
    return;
  }
  if (depth > 4)
  {
    ctx.scene.unsupported_elements = true;
    ctx.scene.messages.push_back("includes are nested too deep (" + uri + ")");
    return;
  }
  std::string model_dir, sdf_path;
  if (!resolveModel(uri, ctx.roots, model_dir, sdf_path))
  {
    ctx.scene.missing_assets = true;
    ctx.scene.messages.push_back("the include '" + uri + "' was not found");
    return;
  }
  tinyxml2::XMLDocument doc;
  const XMLElement     *model = nullptr;
  if (doc.LoadFile(sdf_path.c_str()) == tinyxml2::XML_SUCCESS && doc.RootElement())
  {
    model = doc.RootElement()->FirstChildElement("model");
  }
  if (!model)
  {
    ctx.scene.unsupported_elements = true;
    ctx.scene.messages.push_back(sdf_path + " of the include '" + uri + "' has no <model> that reads");
    return;
  }
  const std::string name = trimmed(childText(include, "name"));
  Pose              pose;
  const XMLElement *pose_element = include->FirstChildElement("pose");
  if (pose_element)
  {
    pose = sdfPose(pose_element, name.empty() ? uri : name, ctx);
  }
  const XMLElement *is_static = include->FirstChildElement("static");
  sdfModel(model, parent, model_dir, ctx, name, pose_element ? &pose : nullptr, is_static ? (flag(is_static, false) ? 1 : 0) : -1,
           depth);
}

void sdfModel(const XMLElement *model, const Pose &parent, const std::string &base_dir, SdfContext &ctx,
              const std::string &name_override, const Pose *pose_override, int force_static, int depth)
{
  const std::string name = !name_override.empty() ? name_override : (model->Attribute("name") ? model->Attribute("name") : "");
  const Pose        pose = compose(parent, pose_override ? *pose_override : sdfPose(model->FirstChildElement("pose"), name, ctx));
  const bool is_static   = force_static >= 0 ? force_static == 1 : flag(model->FirstChildElement("static"), false);
  if (!is_static)
  {
    ctx.scene.messages.push_back("model '" + name + "' is not static; it was put as fixed scenery all the same");
  }
  for (const XMLElement *e = model->FirstChildElement(); e; e = e->NextSiblingElement())
  {
    const std::string tag = e->Name();
    if (tag == "link")
    {
      sdfLink(e, pose, base_dir, ctx, name);
    }
    else if (tag == "model")
    {
      sdfModel(e, pose, base_dir, ctx, "", nullptr, is_static ? 1 : -1, depth);
    }
    else if (tag == "include")
    {
      sdfInclude(e, pose, ctx, depth + 1);
    }
    else if (tag == "joint")
    {
      ctx.scene.messages.push_back("a <joint> of model '" + name + "' was ignored (the links stay where they are written)");
    }
    else if (tag != "pose" && tag != "static")
    {
      ctx.note(tag);
    }
  }
}

void sdfActor(const XMLElement *actor, const std::string &base_dir, SdfContext &ctx)
{
  const std::string name = actor->Attribute("name") ? actor->Attribute("name") : "";
  const XMLElement *link = actor->FirstChildElement("link");
  if (!link)
  {
    ctx.scene.unsupported_elements = true;
    ctx.scene.messages.push_back("actor '" + name + "' has no <link> (an actor of a skin only is not supported)");
    return;
  }
  std::vector<Waypoint> waypoints;
  const XMLElement     *script = actor->FirstChildElement("script");
  if (script)
  {
    if (script->FirstChildElement("loop") && !flag(script->FirstChildElement("loop"), true))
    {
      ctx.scene.messages.push_back("loop=false of actor '" + name + "' is not supported (it goes round and round)");
    }
    const XMLElement *trajectory = script->FirstChildElement("trajectory");
    for (const XMLElement *w = trajectory ? trajectory->FirstChildElement("waypoint") : nullptr; w;
         w                   = w->NextSiblingElement("waypoint"))
    {
      const std::vector<double> time = floats(childText(w, "time")), p = floats(childText(w, "pose"));
      if (time.empty() || time[0] < 0.0 || p.size() < 3)
      {
        continue;
      }
      Waypoint waypoint;
      waypoint.position = {p[0], p[1], p[2]};
      waypoint.yaw      = p.size() >= 6 ? p[5] : 0.0;
      waypoint.time     = time[0];
      waypoints.push_back(waypoint);
    }
  }
  const size_t before = ctx.scene.objects.size();
  // With a trajectory the link is placed by it; without one, by the actor's own pose.
  const Pose start = waypoints.empty() ? sdfPose(actor->FirstChildElement("pose"), name, ctx) : Pose();
  sdfLink(link, start, base_dir, ctx, name);
  if (waypoints.size() >= 2)
  {
    if (ctx.scene.objects.size() > before)
    {
      ctx.scene.objects[before].waypoints = waypoints;
      ctx.scene.objects[before].use_times = true;
      if (ctx.scene.objects.size() > before + 1)
      {
        ctx.scene.messages.push_back("only the first shape of actor '" + name + "' follows the trajectory");
      }
    }
  }
  else if (script)
  {
    ctx.scene.messages.push_back("actor '" + name + "' has no trajectory that reads and stands still");
  }
}

}  // namespace

bool parseSceneJson(const std::string &text, Scene &scene, std::string &error)
{
  scene = Scene();
  Json root;
  try
  {
    root = JsonReader(text).read();
  }
  catch (const std::exception &e)
  {
    error = std::string("the scene JSON does not read: ") + e.what();
    return false;
  }
  const Json *objects = root.get("objects");
  if (!objects || objects->type != Json::Array)
  {
    error = "the scene JSON has no \"objects\"";
    return false;
  }
  if (const Json *name = root.get("name"))
  {
    scene.name = name->string;
  }
  if (const Json *description = root.get("description"))
  {
    scene.description = description->string;
  }
  if (const Json *tags = root.get("tags"))
  {
    for (const Json &tag : tags->array)
    {
      scene.tags.push_back(tag.string);
    }
  }
  int count = 0;  // of the objects made so far, lights included: the Unity simulator's numbering
  for (const Json &data : objects->array)
  {
    const Json       *type_value = data.get("type");
    const std::string type       = type_value ? type_value->string : "";
    if (type.empty())
    {
      scene.unsupported_elements = true;
      scene.messages.push_back("an object without a type was left out");
      continue;
    }
    std::vector<double> p, r, s;
    Object              object;
    if (numbers(data.get("position"), 3, p))
    {
      object.pose.xyz = unityPosition(p);
    }
    if (numbers(data.get("rotationEuler"), 3, r))
    {
      object.pose.quat = unityEuler(r[0], r[1], r[2]);
    }
    if (!numbers(data.get("scale"), 3, s))
    {
      s = {1.0, 1.0, 1.0};
    }
    // A Unity scale (x, y, z) is along the object's ROS (y, z, x).
    const Vec scale{std::fabs(s[2]), std::fabs(s[0]), std::fabs(s[1])};
    std::vector<double> colour;
    if (numbers(data.get("color"), 4, colour) || numbers(data.get("color"), 3, colour))
    {
      object.coloured = true;
      std::copy(colour.begin(), colour.end(), object.rgba.begin());
    }
    const bool is_light = type == "Directional Light" || type == "Point Light" || type == "Spot Light";
    if (is_light)
    {
      object.shape = Shape::Light;
      object.light = type == "Directional Light" ? "directional" : type == "Point Light" ? "point" : "spot";
      if (!object.coloured)
      {
        object.rgba = {1.0, 1.0, 1.0, 1.0};
      }
    }
    else if (type == "Mesh" || type == "RosMesh")
    {
      const Json *path = data.get("meshPath");
      object.shape     = Shape::Mesh;
      object.mesh_path = path ? path->string : "";
      object.mesh_y_up = type == "Mesh";
      object.mesh_scale = scale;
      if (!fileExists(object.mesh_path))
      {
        scene.missing_assets = true;
        scene.messages.push_back("the mesh '" + object.mesh_path + "' could not be read");
        continue;
      }
    }
    else if (type == "Cube")
    {
      object.shape = Shape::Box;
      object.size  = scale;
    }
    else if (type == "Sphere")
    {
      object.shape = Shape::Ellipsoid;
      object.size  = {0.5 * scale[0], 0.5 * scale[1], 0.5 * scale[2]};
    }
    else if (type == "Cylinder" || type == "Capsule")
    {
      // Unity's are 1 across and 2 high, along its y. Scaled unevenly across it is taken round.
      const double radius = 0.25 * (scale[0] + scale[1]);
      if (std::fabs(scale[0] - scale[1]) > 1e-6)
      {
        scene.messages.push_back("a " + type + " scaled unevenly across was made round (radius " + std::to_string(radius) + ")");
      }
      object.shape = type == "Cylinder" ? Shape::Cylinder : Shape::Capsule;
      object.size  = {radius, type == "Cylinder" ? scale[2] : std::max(0.0, scale[2] - radius), 0.0};
    }
    else if (type == "Plane")
    {
      // Unity's plane is 10 by 10 and faces up: a slab a millimetre thick under it.
      object.shape  = Shape::Box;
      object.size   = {10.0 * scale[0], 10.0 * scale[1], 0.001};
      object.offset = {0.0, 0.0, -0.0005};
    }
    else
    {
      scene.unsupported_elements = true;
      scene.messages.push_back("the object type '" + type + "' is not supported and was left out");
      continue;
    }
    // The Unity simulator's names: "Cube_0", and a light's type without its blank ("PointLight_3").
    std::string stem = type;
    stem.erase(std::remove(stem.begin(), stem.end(), ' '), stem.end());
    object.name = stem + "_" + std::to_string(count++);
    if (const Json *motion = data.get("motion"))
    {
      if (const Json *speed = motion->get("speed"))
      {
        object.speed = speed->number;
      }
      if (const Json *use_times = motion->get("useTimes"))
      {
        object.use_times = use_times->boolean;
      }
      if (const Json *loop = motion->get("loop"))
      {
        object.pingpong = loop->string == "pingpong";
      }
      const Json *waypoints = motion->get("waypoints");
      for (const Json &w : waypoints ? waypoints->array : std::vector<Json>())
      {
        std::vector<double> at;
        if (!numbers(w.get("position"), 3, at))
        {
          continue;
        }
        Waypoint waypoint;
        waypoint.position = unityPosition(at);
        // A turn about Unity's y (up, left-handed) is the opposite turn about the ROS z.
        waypoint.yaw  = w.get("yawDeg") ? -w.get("yawDeg")->number * kPi / 180.0 : 0.0;
        waypoint.time = w.get("time") ? w.get("time")->number : 0.0;
        object.waypoints.push_back(waypoint);
      }
      if (waypoints && !waypoints->array.empty() && object.waypoints.size() < 2)
      {
        scene.unsupported_elements = true;
        scene.messages.push_back("the motion of '" + object.name + "' has fewer than two waypoints and was left out");
        object.waypoints.clear();
      }
    }
    // An object is there only when the JSON says "isActive": true (Unity's default for the
    // field is false).
    const Json *active = data.get("isActive");
    if (!(active && active->boolean))
    {
      scene.messages.push_back("'" + object.name + "' is not active and was left out");
      continue;
    }
    scene.objects.push_back(object);
  }
  if (scene.description.empty())
  {
    scene.description = "Scene JSON with " + std::to_string(objects->array.size()) + " object(s)";
  }
  return true;
}

bool parseSdfWorld(const std::string &xml, const std::string &base_dir, const std::vector<std::string> &model_roots,
                   Scene &scene, std::string &error)
{
  scene = Scene();
  tinyxml2::XMLDocument doc;
  if (doc.Parse(xml.c_str(), xml.size()) != tinyxml2::XML_SUCCESS)
  {
    error = std::string("the SDF does not read: ") + doc.ErrorStr();
    return false;
  }
  const XMLElement *root = doc.RootElement();
  if (!root || std::string(root->Name()) != "sdf")
  {
    error = "the root element is not <sdf>";
    return false;
  }
  const XMLElement *world = root->FirstChildElement("world");
  if (!world)
  {
    error = "there is no <world> in the <sdf> (an SDF of one model is not a world)";
    return false;
  }
  SdfContext ctx{scene, model_roots, {}, 0};
  scene.name = world->Attribute("name") ? world->Attribute("name") : "";
  for (const XMLElement *e = world->FirstChildElement(); e; e = e->NextSiblingElement())
  {
    const std::string tag = e->Name();
    if (tag == "model")
    {
      sdfModel(e, Pose(), base_dir, ctx, "", nullptr, -1, 0);
    }
    else if (tag == "include")
    {
      sdfInclude(e, Pose(), ctx, 0);
    }
    else if (tag == "actor")
    {
      sdfActor(e, base_dir, ctx);
    }
    else if (tag == "light")
    {
      ++ctx.count;  // no screen, no light
    }
    else if (tag == "physics" || tag == "scene" || tag == "gui" || tag == "audio" || tag == "wind" || tag == "atmosphere" ||
             tag == "magnetic_field" || tag == "gravity" || tag == "spherical_coordinates" || tag == "plugin")
    {
      ctx.note(tag);
    }
    else
    {
      scene.unsupported_elements = true;
      scene.messages.push_back("the element <" + tag + "> is not supported and was left out");
    }
  }
  scene.description = "SDF world with " + std::to_string(scene.objects.size()) + " object(s)";
  return true;
}

std::vector<std::string> modelSearchRoots(const std::string &world_dir)
{
  std::vector<std::string> roots;
  if (!world_dir.empty())
  {
    roots.push_back(world_dir);
    roots.push_back(joinPath(world_dir, "models"));
  }
  for (const char *variable : {"GZ_SIM_RESOURCE_PATH", "GAZEBO_MODEL_PATH"})
  {
    const char *value = std::getenv(variable);
    std::istringstream in(value ? value : "");
    std::string        path;
    while (std::getline(in, path, ':'))
    {
      if (!path.empty())
      {
        roots.push_back(path);
      }
    }
  }
  return roots;
}

Motion::Motion(const Object &object) : pingpong_(object.pingpong)
{
  if (object.waypoints.size() < 2)
  {
    return;
  }
  waypoints_ = object.waypoints;
  times_.assign(waypoints_.size(), 0.0);
  if (object.use_times)
  {
    // Made to rise, so that a broken input still moves on.
    double previous = 0.0;
    for (size_t i = 0; i < waypoints_.size(); ++i)
    {
      previous  = std::max(previous + (i == 0 ? 0.0 : 1e-3), waypoints_[i].time);
      times_[i] = previous;
    }
  }
  else
  {
    const double speed = std::max(0.01, object.speed);
    for (size_t i = 1; i < waypoints_.size(); ++i)
    {
      const Vec &a = waypoints_[i - 1].position, &b = waypoints_[i].position;
      times_[i]    = times_[i - 1] +
                  std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2])) / speed;
    }
  }
  total_ = std::max(times_.back(), 1e-3);
}

Pose Motion::at(double elapsed) const
{
  Pose pose;
  if (!valid())
  {
    return pose;
  }
  const auto repeat = [](double t, double length) { return t - std::floor(t / length) * length; };
  double     t;
  if (pingpong_)
  {
    const double cycle = repeat(elapsed, 2.0 * total_);
    t                  = cycle <= total_ ? cycle : 2.0 * total_ - cycle;
  }
  else
  {
    t = repeat(elapsed, total_);
  }
  size_t segment = 1;
  while (segment < waypoints_.size() - 1 && times_[segment] < t)
  {
    ++segment;
  }
  const double    t0 = times_[segment - 1], t1 = times_[segment];
  const double    u  = t1 > t0 ? std::min(1.0, std::max(0.0, (t - t0) / (t1 - t0))) : 0.0;
  const Waypoint &a = waypoints_[segment - 1], &b = waypoints_[segment];
  for (size_t k = 0; k < 3; ++k)
  {
    pose.xyz[k] = a.position[k] + u * (b.position[k] - a.position[k]);
  }
  // The shorter way round from one heading to the other.
  const double turn = std::remainder(b.yaw - a.yaw, 2.0 * kPi);
  pose.quat         = aboutAxis(2, a.yaw + u * turn);
  return pose;
}

SceneModel sceneToMjcf(const Scene &scene, const MeshOptions &mesh_options)
{
  SceneModel out;
  out.model.name  = kScenePrefix;
  out.model.fixed = true;
  const auto number = [](double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.10g", v);
    return std::string(buffer);
  };
  for (const Object &object : scene.objects)
  {
    const Motion      motion(object);
    const Pose        pose = motion.valid() ? motion.at(0.0) : object.pose;
    const std::string name = std::string(kScenePrefix) + "/" + object.name;
    if (object.shape == Shape::Mesh)
    {
      MeshOptions options = mesh_options;
      options.y_up        = object.mesh_y_up;
      options.scale       = object.mesh_scale;
      options.mocap       = motion.valid();
      try
      {
        const RobotModel mesh = convertMesh(object.mesh_path, name, pose, options);
        out.model.assets += mesh.assets;
        out.model.bodies += mesh.bodies;
        if (motion.valid())
        {
          out.movers.push_back({name + "/" + mesh.root_link, motion});
        }
      }
      catch (const std::exception &e)
      {
        out.missing_assets = true;
        out.messages.push_back("the mesh of '" + object.name + "' could not be used: " + e.what());
      }
      continue;
    }
    const std::string body = "    <body name=\"" + name + "\" pos=\"" + number(pose.xyz[0]) + " " + number(pose.xyz[1]) + " " +
                             number(pose.xyz[2]) + "\" quat=\"" + number(pose.quat[0]) + " " + number(pose.quat[1]) + " " +
                             number(pose.quat[2]) + " " + number(pose.quat[3]) + "\"" + (motion.valid() ? " mocap=\"true\"" : "") + ">\n";
    if (object.shape == Shape::Light)
    {
      out.model.bodies += body + "      " + lightXml(name + "/light", object.light, {object.rgba[0], object.rgba[1], object.rgba[2]}) +
                          "\n    </body>\n";
      if (motion.valid())
      {
        out.movers.push_back({name, motion});
      }
      continue;
    }
    std::string shape;
    switch (object.shape)
    {
      case Shape::Box:
        shape = "type=\"box\" size=\"" + number(0.5 * object.size[0]) + " " + number(0.5 * object.size[1]) + " " +
                number(0.5 * object.size[2]) + "\"";
        break;
      case Shape::Ellipsoid:
        shape = "type=\"ellipsoid\" size=\"" + number(object.size[0]) + " " + number(object.size[1]) + " " +
                number(object.size[2]) + "\"";
        break;
      case Shape::Cylinder:
        shape = "type=\"cylinder\" size=\"" + number(object.size[0]) + " " + number(object.size[1]) + "\"";
        break;
      default:
        shape = "type=\"capsule\" size=\"" + number(object.size[0]) + " " + number(object.size[1]) + "\"";
        break;
    }
    const std::string colour = object.coloured ? " rgba=\"" + number(object.rgba[0]) + " " + number(object.rgba[1]) + " " +
                                                     number(object.rgba[2]) + " " + number(object.rgba[3]) + "\""
                                               : "";
    out.model.bodies += body + "      <geom " + shape + colour + " pos=\"" + number(object.offset[0]) + " " + number(object.offset[1]) + " " +
                        number(object.offset[2]) + "\" friction=\"" + number(mesh_options.friction) +
                        " 0.005 0.0001\" contype=\"1\" conaffinity=\"1\"/>\n    </body>\n";
    if (motion.valid())
    {
      out.movers.push_back({name, motion});
    }
  }
  return out;
}

}  // namespace scene
}  // namespace mujoco_sim
