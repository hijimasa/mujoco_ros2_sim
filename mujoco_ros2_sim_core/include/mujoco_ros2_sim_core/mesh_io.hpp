// Reading triangle meshes and cutting them into convex pieces: shared by the mesh files
// spawned as they are (mesh_to_mjcf.cpp) and the collision meshes of a URDF (urdf_to_mjcf.cpp).
#pragma once

#include <array>
#include <string>
#include <vector>

namespace mujoco_sim
{
namespace detail
{

struct TriangleSoup
{
  std::vector<std::array<double, 3>> vertices;
  std::vector<std::array<int, 3>>    triangles;
};

// Binary and ASCII STL; of a Wavefront OBJ the vertices and faces. The file's own axes.
// Throws std::runtime_error (a file that cannot be read, another format).
TriangleSoup readMeshFile(const std::string &path);

struct DecompositionOptions
{
  int max_hulls{64};
  int resolution{100000};
  int max_vertices_per_hull{64};
};

struct Decomposition
{
  std::vector<std::vector<std::array<double, 3>>> pieces;  // their corner points
  double pieces_volume{0.0};  // the pieces' volumes added up
  double hull_volume{0.0};    // the volume of the one convex hull of the whole mesh
};

// The mesh as convex pieces by V-HACD 4.1, run on one thread so that the same mesh gives the
// same pieces every time. No pieces when V-HACD gives up.
Decomposition convexPieces(const TriangleSoup &mesh, const DecompositionOptions &options);

}  // namespace detail
}  // namespace mujoco_sim
