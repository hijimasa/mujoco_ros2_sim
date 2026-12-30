// urdf_to_mjcf <world.xml> <robot.urdf | mesh.stl | mesh.obj> <name> [x y z yaw [hfield_cell]] > model.xml
// (hfield_cell: for a mesh, the grid of a terrain's height field in metres; 0 for none)
// --one-hull before the other arguments: a URDF's collision meshes are not cut into convex pieces.
//
// The model mujoco_sim_node would build for one robot, as a file: to look at it in MuJoCo's
// viewer, or to run it without ROS.
#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"

#include <fstream>
#include <iostream>
#include <sstream>

namespace
{
std::string readFile(const char *path)
{
  std::ifstream in(path);
  if (!in)
  {
    throw std::runtime_error(std::string("cannot read ") + path);
  }
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}
}  // namespace

int main(int argc, char **argv)
{
  mujoco_sim::ConvertOptions options;
  if (argc > 1 && std::string(argv[1]) == "--one-hull")
  {
    options.decompose_meshes = false;
    --argc;
    ++argv;
  }
  if (argc != 4 && argc != 8 && argc != 9)
  {
    std::cerr << "usage: urdf_to_mjcf [--one-hull] <world.xml> <robot.urdf | mesh.stl | mesh.obj> <name> [x y z yaw [hfield_cell]]\n";
    return 64;
  }
  try
  {
    std::array<double, 3> xyz{0.0, 0.0, 0.0};
    double                yaw = 0.0;
    if (argc >= 8)
    {
      xyz = {std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6])};
      yaw = std::stod(argv[7]);
    }
    const auto pose  = mujoco_sim::poseFromRpy(xyz, {0.0, 0.0, yaw});
    mujoco_sim::MeshOptions mesh_options;
    if (argc == 9)
    {
      const double cell = std::stod(argv[8]);
      mesh_options.hfield_cell          = cell > 0.0 ? cell : mesh_options.hfield_cell;
      mesh_options.hfield_min_triangles = cell > 0.0 ? mesh_options.hfield_min_triangles : 0;
    }
    const auto robot = mujoco_sim::isMeshFile(argv[2]) ? mujoco_sim::convertMesh(argv[2], argv[3], pose, mesh_options)
                                                       : mujoco_sim::convertUrdf(readFile(argv[2]), argv[3], pose, options);
    for (const auto &n : robot.notes)
    {
      std::cerr << "note: " << n << "\n";
    }
    for (const auto &w : robot.warnings)
    {
      std::cerr << "warning: " << w << "\n";
    }
    std::cout << mujoco_sim::composeModel(readFile(argv[1]), {robot});
  }
  catch (const std::exception &e)
  {
    std::cerr << "urdf_to_mjcf: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
