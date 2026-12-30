// V-HACD (Khaled Mamou, BSD 3-Clause), the header-only version 4.1, fetched at build time
// (CMakeLists.txt). The Unity simulator's URDF importer cuts collision meshes with V-HACD 2:
// the same method, not the same pieces.
#include "mujoco_ros2_sim_core/mesh_io.hpp"

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wshadow"
#endif
#define ENABLE_VHACD_IMPLEMENTATION 1
#include <VHACD.h>
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace mujoco_sim
{
namespace detail
{

Decomposition convexPieces(const TriangleSoup &mesh, const DecompositionOptions &options)
{
  Decomposition out;
  if (mesh.triangles.empty())
  {
    return out;
  }
  std::vector<double>        points;
  std::vector<uint32_t>      indices;
  std::vector<VHACD::Vertex> cloud;
  points.reserve(3 * mesh.vertices.size());
  indices.reserve(3 * mesh.triangles.size());
  for (const auto &v : mesh.vertices)
  {
    points.insert(points.end(), v.begin(), v.end());
    cloud.emplace_back(v[0], v[1], v[2]);
  }
  for (const auto &t : mesh.triangles)
  {
    for (int i : t)
    {
      indices.push_back(static_cast<uint32_t>(i));
    }
  }

  // The one hull of everything, by V-HACD's own hull builder: its volume, from its faces.
  {
    const VHACD::ConvexHull hull(cloud, 1e-9);
    const auto             &pool = hull.GetVertexPool();
    double                  six  = 0.0;
    for (const auto &face : hull.GetList())
    {
      const VHACD::Vect3 a = pool[static_cast<size_t>(face.m_index[0])] - pool[0];
      const VHACD::Vect3 b = pool[static_cast<size_t>(face.m_index[1])] - pool[0];
      const VHACD::Vect3 c = pool[static_cast<size_t>(face.m_index[2])] - pool[0];
      six += a.Dot(b.Cross(c));
    }
    out.hull_volume = std::fabs(six) / 6.0;
  }

  VHACD::IVHACD::Parameters parameters;
  parameters.m_maxConvexHulls      = static_cast<uint32_t>(options.max_hulls);
  parameters.m_resolution          = static_cast<uint32_t>(options.resolution);
  parameters.m_maxNumVerticesPerCH = static_cast<uint32_t>(options.max_vertices_per_hull);
  parameters.m_asyncACD            = false;

  VHACD::IVHACD *vhacd = VHACD::CreateVHACD();
  if (vhacd->Compute(points.data(), static_cast<uint32_t>(mesh.vertices.size()), indices.data(),
                     static_cast<uint32_t>(mesh.triangles.size()), parameters))
  {
    for (uint32_t h = 0; h < vhacd->GetNConvexHulls(); ++h)
    {
      VHACD::IVHACD::ConvexHull hull;
      if (!vhacd->GetConvexHull(h, hull) || hull.m_points.size() < 4)
      {
        continue;
      }
      std::vector<std::array<double, 3>> piece;
      for (const auto &p : hull.m_points)
      {
        piece.push_back({p.mX, p.mY, p.mZ});
      }
      out.pieces.push_back(std::move(piece));
      out.pieces_volume += hull.m_volume;
    }
  }
  vhacd->Clean();
  vhacd->Release();
  return out;
}

}  // namespace detail
}  // namespace mujoco_sim
