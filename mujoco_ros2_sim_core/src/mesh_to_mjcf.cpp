// A mesh file (.stl, .obj) given to /spawn_entity, as a fixed part of the MuJoCo model.
//
// The Unity simulator loads such a file as it is, as a static triangle collider. MuJoCo
// collides a mesh by its convex hull only, so the file is taken apart here:
//   - the triangles are grouped into connected pieces (vertices closer than 10 um are one);
//   - a convex piece that is closed, or open only where it stands on the floor (a pod, a
//     pillar), becomes one mesh: its hull is the piece itself;
//   - a piece of many triangles that faces up (terrain) becomes a height field;
//   - every other piece (an L-shaped block, a floor slab with things standing on it) is
//     taken apart into patches of triangles that lie on their own convex hull, one mesh
//     each; what cannot be put into such a patch (a flat sheet with a notch) becomes one thin wedge per
//     triangle: the triangle, and a copy of it moved by the shell thickness -- to the inside
//     of a closed piece, to the underside of an open one.
// The LiDARs' rays meet the same shapes, from either side (the Unity simulator's LiDAR does
// not see a triangle from behind).
#include "mujoco_ros2_sim_core/urdf_to_mjcf.hpp"

#include "mujoco_ros2_sim_core/mesh_io.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace mujoco_sim
{
namespace
{

using Vec = std::array<double, 3>;
using Tri = std::array<int, 3>;

using Soup = detail::TriangleSoup;

Vec    sub(const Vec &a, const Vec &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec &a, const Vec &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec    cross(const Vec &a, const Vec &b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double length(const Vec &a) { return std::sqrt(dot(a, a)); }

std::string extensionOf(const std::string &path)
{
  const size_t dot_at = path.rfind('.');
  if (dot_at == std::string::npos || path.find('/', dot_at) != std::string::npos)
  {
    return "";
  }
  std::string e = path.substr(dot_at);
  std::transform(e.begin(), e.end(), e.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return e;
}

std::string readBytes(const std::string &path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in)
  {
    throw std::runtime_error("cannot read " + path);
  }
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

// Binary STL when the size is the one its triangle count gives (an ASCII file may begin with
// "solid" and so may a binary one), ASCII otherwise.
Soup readStl(const std::string &path)
{
  const std::string bytes = readBytes(path);
  Soup              soup;
  uint32_t          count = 0;
  if (bytes.size() >= 84)
  {
    std::memcpy(&count, bytes.data() + 80, 4);
  }
  if (bytes.size() >= 84 && bytes.size() == 84 + 50 * static_cast<size_t>(count))
  {
    soup.vertices.reserve(3 * static_cast<size_t>(count));
    for (uint32_t t = 0; t < count; ++t)
    {
      float v[9];
      std::memcpy(v, bytes.data() + 84 + 50 * static_cast<size_t>(t) + 12, sizeof(v));
      const int first = static_cast<int>(soup.vertices.size());
      for (int k = 0; k < 3; ++k)
      {
        soup.vertices.push_back({v[3 * k], v[3 * k + 1], v[3 * k + 2]});
      }
      soup.triangles.push_back({first, first + 1, first + 2});
    }
    return soup;
  }
  std::istringstream in(bytes);
  std::string        word;
  while (in >> word)
  {
    if (word != "vertex")
    {
      continue;
    }
    Vec v{};
    if (!(in >> v[0] >> v[1] >> v[2]))
    {
      throw std::runtime_error(path + ": neither a binary STL nor an ASCII one that reads");
    }
    soup.vertices.push_back(v);
    if (soup.vertices.size() % 3 == 0)
    {
      const int first = static_cast<int>(soup.vertices.size()) - 3;
      soup.triangles.push_back({first, first + 1, first + 2});
    }
  }
  return soup;
}

// Wavefront OBJ: "v" and "f" only. A face with more than three corners is cut into a fan.
Soup readObj(const std::string &path)
{
  std::istringstream in(readBytes(path));
  Soup               soup;
  std::string        line;
  int                line_number = 0;
  while (std::getline(in, line))
  {
    ++line_number;
    std::istringstream words(line);
    std::string        key;
    if (!(words >> key))
    {
      continue;
    }
    if (key == "v")
    {
      Vec v{};
      if (!(words >> v[0] >> v[1] >> v[2]))
      {
        throw std::runtime_error(path + " line " + std::to_string(line_number) + ": a vertex without three numbers");
      }
      soup.vertices.push_back(v);
    }
    else if (key == "f")
    {
      std::vector<int> corners;
      std::string      corner;
      while (words >> corner)
      {
        int index = 0;
        try
        {
          index = std::stoi(corner);  // stops at the '/' of "v/vt/vn"
        }
        catch (const std::exception &)
        {
          throw std::runtime_error(path + " line " + std::to_string(line_number) + ": face corner '" + corner + "'");
        }
        const int count = static_cast<int>(soup.vertices.size());
        index           = index < 0 ? count + index : index - 1;
        if (index < 0 || index >= count)
        {
          throw std::runtime_error(path + " line " + std::to_string(line_number) + ": a face names a vertex not there");
        }
        corners.push_back(index);
      }
      for (size_t i = 1; i + 1 < corners.size(); ++i)
      {
        soup.triangles.push_back({corners[0], corners[i], corners[i + 1]});
      }
    }
  }
  return soup;
}

// Vertices closer than 10 um made one; the triangles without an area left out, and of the
// triangles on the same three vertices only the first kept (a file with every face given
// twice, once each way round, so that the Unity simulator's LiDAR sees it from both sides).
Soup weld(const Soup &in, size_t &dropped, size_t &doubled)
{
  Soup                                    out;
  std::map<std::array<int64_t, 3>, int>   index_of;
  std::vector<int>                        to(in.vertices.size());
  std::set<Tri>                           seen;
  for (size_t i = 0; i < in.vertices.size(); ++i)
  {
    const Vec                   &v = in.vertices[i];
    const std::array<int64_t, 3> key{std::llround(v[0] * 1e5), std::llround(v[1] * 1e5), std::llround(v[2] * 1e5)};
    const auto                   it = index_of.find(key);
    if (it != index_of.end())
    {
      to[i] = it->second;
      continue;
    }
    to[i]         = static_cast<int>(out.vertices.size());
    index_of[key] = to[i];
    out.vertices.push_back(v);
  }
  for (const Tri &t : in.triangles)
  {
    const Tri u{to[static_cast<size_t>(t[0])], to[static_cast<size_t>(t[1])], to[static_cast<size_t>(t[2])]};
    if (u[0] == u[1] || u[1] == u[2] || u[0] == u[2])
    {
      ++dropped;
      continue;
    }
    const Vec &a = out.vertices[static_cast<size_t>(u[0])], &b = out.vertices[static_cast<size_t>(u[1])],
              &c = out.vertices[static_cast<size_t>(u[2])];
    const double twice_area = length(cross(sub(b, a), sub(c, a)));
    const double longest    = std::max({length(sub(b, a)), length(sub(c, b)), length(sub(a, c))});
    if (twice_area / longest < 1e-5)  // lower than 10 um on its longest side: a line
    {
      ++dropped;
      continue;
    }
    Tri key = u;
    std::sort(key.begin(), key.end());
    if (!seen.insert(key).second)
    {
      ++doubled;
      continue;
    }
    out.triangles.push_back(u);
  }
  return out;
}

int rootOf(std::vector<int> &parent, int i)
{
  while (parent[static_cast<size_t>(i)] != i)
  {
    parent[static_cast<size_t>(i)] = parent[static_cast<size_t>(parent[static_cast<size_t>(i)])];
    i                              = parent[static_cast<size_t>(i)];
  }
  return i;
}

std::string text(double v)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.8g", std::fabs(v) < 5e-9 ? 0.0 : v);
  return buf;
}

void appendVertex(std::string &to, const Vec &v)
{
  if (!to.empty())
  {
    to += ' ';
  }
  to += text(v[0]) + ' ' + text(v[1]) + ' ' + text(v[2]);
}

// How the piece's surface ends. Closed: every edge is shared by exactly two triangles.
// Open below only: the edges that belong to one triangle alone are all at the piece's lowest
// height -- something standing on the floor, made without its underside (map_editor's pillars).
// One-sided: no two neighbours turn against each other, so the piece has a front and a back.
struct Edges
{
  bool closed{true};
  bool open_below_only{true};
  bool one_sided{true};
};

Edges edgesOf(const Soup &soup, const std::vector<int> &faces)
{
  std::map<std::pair<int, int>, int> count, directed;
  double                             lowest = soup.vertices[static_cast<size_t>(soup.triangles[static_cast<size_t>(faces[0])][0])][2];
  for (int f : faces)
  {
    const Tri &t = soup.triangles[static_cast<size_t>(f)];
    for (size_t k = 0; k < 3; ++k)
    {
      const int a = t[k], b = t[(k + 1) % 3];
      ++count[{std::min(a, b), std::max(a, b)}];
      ++directed[{a, b}];
      lowest = std::min(lowest, soup.vertices[static_cast<size_t>(a)][2]);
    }
  }
  Edges edges;
  for (const auto &e : directed)
  {
    edges.one_sided = edges.one_sided && e.second == 1;
  }
  for (const auto &e : count)
  {
    if (e.second == 2)
    {
      continue;
    }
    edges.closed = false;
    if (e.second > 2 || soup.vertices[static_cast<size_t>(e.first.first)][2] > lowest + 1e-4 ||
        soup.vertices[static_cast<size_t>(e.first.second)][2] > lowest + 1e-4)
    {
      edges.open_below_only = false;
    }
  }
  return edges;
}

// Six times the volume a closed piece encloses: positive when its triangles turn
// anticlockwise seen from outside (their normals point out), negative when the other way.
double signedVolume(const Soup &soup, const std::vector<int> &faces)
{
  double volume = 0.0;
  const Vec &origin = soup.vertices[static_cast<size_t>(soup.triangles[static_cast<size_t>(faces[0])][0])];
  for (int f : faces)
  {
    const Tri &t = soup.triangles[static_cast<size_t>(f)];
    volume += dot(sub(soup.vertices[static_cast<size_t>(t[0])], origin),
                  cross(sub(soup.vertices[static_cast<size_t>(t[1])], origin),
                        sub(soup.vertices[static_cast<size_t>(t[2])], origin)));
  }
  return volume;
}

// Every vertex of the piece is on or behind every triangle's plane ('outward' is +1 or -1:
// which way the triangles' normals are to be read), and it is not flat: the piece lies on its
// own convex hull.
bool isConvex(const Soup &soup, const std::vector<int> &faces, const std::vector<int> &vertices, double outward)
{
  if (static_cast<double>(faces.size()) * static_cast<double>(vertices.size()) > 5e7)
  {
    return false;  // too large to look at; one triangle at a time is always right
  }
  Vec low = soup.vertices[static_cast<size_t>(vertices[0])], high = low;
  for (int v : vertices)
  {
    for (size_t k = 0; k < 3; ++k)
    {
      low[k]  = std::min(low[k], soup.vertices[static_cast<size_t>(v)][k]);
      high[k] = std::max(high[k], soup.vertices[static_cast<size_t>(v)][k]);
    }
  }
  const double tolerance = 1e-5 * std::max(1.0, length(sub(high, low)));
  double       deepest   = 0.0;
  for (int f : faces)
  {
    const Tri &t = soup.triangles[static_cast<size_t>(f)];
    const Vec &a = soup.vertices[static_cast<size_t>(t[0])];
    Vec        n = cross(sub(soup.vertices[static_cast<size_t>(t[1])], a), sub(soup.vertices[static_cast<size_t>(t[2])], a));
    const double l = outward / length(n);
    n              = {n[0] * l, n[1] * l, n[2] * l};
    for (int v : vertices)
    {
      const double side = dot(n, sub(soup.vertices[static_cast<size_t>(v)], a));
      if (side > tolerance)
      {
        return false;
      }
      deepest = std::min(deepest, side);
    }
  }
  return deepest < -100.0 * tolerance;
}

// Terrain as a MuJoCo height field: the piece's height at the points of a grid over its
// footprint ('up' is +1 or -1: which way its triangles' normals are to be read). MuJoCo
// collides with a height field as it is, hollows and all, at a cost that does not grow with
// the size of the terrain. Between the grid's points the surface is MuJoCo's own (each cell
// cut into two triangles), so a step in the mesh becomes a slope one cell wide.
// False (and nothing added) when the piece is not a terrain: more than a fiftieth of its area
// is walls or overhangs, or the grid would be too large.
bool heightField(const Soup &soup, const std::vector<int> &faces, const std::vector<int> &vertices, double up,
                 bool closed,
                 const std::string &field, const MeshOptions &options, std::string &assets, std::string &geom,
                 std::string &why_not)
{
  Vec low = soup.vertices[static_cast<size_t>(vertices[0])], high = low;
  for (int v : vertices)
  {
    for (size_t k = 0; k < 3; ++k)
    {
      low[k]  = std::min(low[k], soup.vertices[static_cast<size_t>(v)][k]);
      high[k] = std::max(high[k], soup.vertices[static_cast<size_t>(v)][k]);
    }
  }
  // What is steeper than 60 degrees or faces down is not terrain but a wall or an overhang: a
  // height field would make a slope one cell wide of it, and move what the LiDARs see by as
  // much. Of a closed piece (a terrain made as a block standing on the floor) the flat
  // underside and the sides that rise from it are left out of this.
  double area = 0.0, steep = 0.0;
  for (int f : faces)
  {
    const Tri &t = soup.triangles[static_cast<size_t>(f)];
    const Vec &a = soup.vertices[static_cast<size_t>(t[0])], &b = soup.vertices[static_cast<size_t>(t[1])],
              &c = soup.vertices[static_cast<size_t>(t[2])];
    const Vec    n     = cross(sub(b, a), sub(c, a));
    const double twice = length(n);
    area += twice;
    if (up * n[2] < 0.5 * twice && !(closed && std::min({a[2], b[2], c[2]}) <= low[2] + 1e-3))
    {
      steep += twice;
    }
  }
  if (steep > 0.02 * area)
  {
    char share[32];
    std::snprintf(share, sizeof(share), "%.0f %%", 100.0 * steep / area);
    why_not = std::string(share) + " of its area is walls or overhangs";
    return false;
  }
  const double span_x = high[0] - low[0], span_y = high[1] - low[1];
  if (span_x < options.hfield_cell || span_y < options.hfield_cell)
  {
    why_not = "it is narrower than a cell";
    return false;
  }
  const double cells = std::ceil(span_x / options.hfield_cell) * std::ceil(span_y / options.hfield_cell);
  if (cells > 2e7)
  {
    why_not = "the grid would have " + std::to_string(static_cast<long long>(cells)) + " cells";
    return false;
  }
  const int    nx = static_cast<int>(std::ceil(span_x / options.hfield_cell)) + 1;
  const int    ny = static_cast<int>(std::ceil(span_y / options.hfield_cell)) + 1;
  const double dx = span_x / (nx - 1), dy = span_y / (ny - 1);

  // The highest point of the piece above each grid point; NaN where there is none.
  const double        none = std::numeric_limits<double>::quiet_NaN();
  std::vector<double> height(static_cast<size_t>(nx) * static_cast<size_t>(ny), none);
  for (int f : faces)
  {
    const Tri &t = soup.triangles[static_cast<size_t>(f)];
    const Vec &a = soup.vertices[static_cast<size_t>(t[0])], &b = soup.vertices[static_cast<size_t>(t[1])],
              &c = soup.vertices[static_cast<size_t>(t[2])];
    const double det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
    if (std::fabs(det) < 1e-12)
    {
      continue;  // upright: its upper edge belongs to a neighbour as well
    }
    const int i0 = std::max(0, static_cast<int>(std::ceil((std::min({a[0], b[0], c[0]}) - low[0]) / dx - 1e-9)));
    const int i1 = std::min(nx - 1, static_cast<int>(std::floor((std::max({a[0], b[0], c[0]}) - low[0]) / dx + 1e-9)));
    const int j0 = std::max(0, static_cast<int>(std::ceil((std::min({a[1], b[1], c[1]}) - low[1]) / dy - 1e-9)));
    const int j1 = std::min(ny - 1, static_cast<int>(std::floor((std::max({a[1], b[1], c[1]}) - low[1]) / dy + 1e-9)));
    for (int j = j0; j <= j1; ++j)
    {
      for (int i = i0; i <= i1; ++i)
      {
        const double x = low[0] + i * dx - a[0], y = low[1] + j * dy - a[1];
        const double u = (x * (c[1] - a[1]) - (c[0] - a[0]) * y) / det;
        const double v = ((b[0] - a[0]) * y - x * (b[1] - a[1])) / det;
        if (u < -1e-9 || v < -1e-9 || u + v > 1.0 + 1e-9)
        {
          continue;
        }
        const double z = a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]);
        double      &h = height[static_cast<size_t>(j) * static_cast<size_t>(nx) + static_cast<size_t>(i)];
        if (std::isnan(h) || z > h)
        {
          h = z;
        }
      }
    }
  }
  // The grid points just off the piece's edge take a neighbour's height, so that the surface
  // reaches the edge. The others (off a footprint that is not a rectangle) are put a metre
  // below the lowest point: no ground there, and whatever leaves the terrain falls to the
  // world's floor as in the Unity simulator.
  std::vector<double> filled = height;
  bool                gaps   = false;
  for (int j = 0; j < ny; ++j)
  {
    for (int i = 0; i < nx; ++i)
    {
      double &h = filled[static_cast<size_t>(j) * static_cast<size_t>(nx) + static_cast<size_t>(i)];
      if (!std::isnan(h))
      {
        continue;
      }
      for (int q = std::max(0, j - 1); q <= std::min(ny - 1, j + 1); ++q)
      {
        for (int r = std::max(0, i - 1); r <= std::min(nx - 1, i + 1); ++r)
        {
          const double near = height[static_cast<size_t>(q) * static_cast<size_t>(nx) + static_cast<size_t>(r)];
          if (!std::isnan(near) && (std::isnan(h) || near > h))
          {
            h = near;
          }
        }
      }
      gaps = gaps || std::isnan(h);
    }
  }
  double lowest = std::numeric_limits<double>::infinity(), highest = -lowest;
  for (double h : filled)
  {
    if (!std::isnan(h))
    {
      lowest  = std::min(lowest, h);
      highest = std::max(highest, h);
    }
  }
  const double bottom = gaps ? lowest - 1.0 : lowest;
  const double range  = highest - bottom;
  if (!(range > 1e-3))
  {
    why_not = "it is flat";  // one triangle at a time keeps it exactly so
    return false;
  }

  // Heights as whole numbers from 0 (the bottom) to 65535 (the top): MuJoCo scales the
  // numbers it is given to the range in 'size', whatever their unit.
  std::string numbers;
  numbers.reserve(filled.size() * 6);
  // In the XML the rows come as in a picture: the first is the one at the far (+y) side.
  for (int j = ny - 1; j >= 0; --j)
  {
    for (int i = 0; i < nx; ++i)
    {
      const double h = filled[static_cast<size_t>(j) * static_cast<size_t>(nx) + static_cast<size_t>(i)];
      numbers += std::to_string(std::isnan(h) ? 0L : std::lround((h - bottom) / range * 65535.0));
      numbers += ' ';
    }
  }
  assets += "    <hfield name=\"" + field + "\" nrow=\"" + std::to_string(ny) + "\" ncol=\"" + std::to_string(nx) +
            "\" size=\"" + text(0.5 * span_x) + " " + text(0.5 * span_y) + " " + text(range) + " 0.1\" elevation=\"" +
            numbers + "\"/>\n";
  geom = "      <geom type=\"hfield\" pos=\"" + text(0.5 * (low[0] + high[0])) + " " + text(0.5 * (low[1] + high[1])) +
         " " + text(bottom) + "\" hfield=\"" + field;
  return true;
}

// A piece that is neither a convex solid nor a terrain, taken apart into patches: connected
// triangles that lie on their own convex hull, so that the hull's surface there is the
// piece's surface. Grown one triangle at a time from a seed: a neighbour joins when its
// corners are behind every plane of the patch and the patch's corners behind its plane
// ('outward' says which way the normals are to be read). A pod standing on a floor slab
// becomes one patch, the slab another.
// 'points' are the corners of the patch's shape; empty when it has to stay one wedge for
// each triangle: a single triangle, a flat patch with a hole or a notch (its hull would
// close them), or a patch with another part of the piece behind it (the outside of a cup:
// its hull would fill the cup).
struct Patch
{
  std::vector<int> faces;
  std::vector<Vec> points;
};

std::vector<Patch> convexPatches(const Soup &soup, const std::vector<int> &faces, const std::vector<int> &vertices,
                                 double outward, double thickness)
{
  const double tolerance = 1e-4;
  const size_t count     = faces.size();
  std::vector<Vec>    normal(count);
  std::vector<double> offset(count);
  std::map<std::pair<int, int>, std::vector<int>> by_edge;
  for (size_t i = 0; i < count; ++i)
  {
    const Tri &t = soup.triangles[static_cast<size_t>(faces[i])];
    const Vec &a = soup.vertices[static_cast<size_t>(t[0])];
    Vec        n = cross(sub(soup.vertices[static_cast<size_t>(t[1])], a), sub(soup.vertices[static_cast<size_t>(t[2])], a));
    const double l = outward / length(n);
    normal[i]      = {n[0] * l, n[1] * l, n[2] * l};
    offset[i]      = dot(normal[i], a);
    for (size_t k = 0; k < 3; ++k)
    {
      by_edge[{std::min(t[k], t[(k + 1) % 3]), std::max(t[k], t[(k + 1) % 3])}].push_back(static_cast<int>(i));
    }
  }
  std::vector<int> by_x = vertices;  // for "which corners are in this box"
  std::sort(by_x.begin(), by_x.end(), [&](int a, int b) {
    return soup.vertices[static_cast<size_t>(a)][0] < soup.vertices[static_cast<size_t>(b)][0];
  });

  std::vector<Patch>  patches;
  std::vector<int>    patch_of(count, -1), tried(count, -1);
  std::map<int, int>  corner_of;  // vertex -> the last patch it was put in
  for (size_t seed = 0; seed < count; ++seed)
  {
    if (patch_of[seed] >= 0)
    {
      continue;
    }
    const int        id = static_cast<int>(patches.size());
    // 'planes': one member for each different plane of the patch. A large flat part (a floor
    // of thousands of triangles) is one plane, and the tests below stay cheap.
    std::vector<int> members, planes, corners, queue{static_cast<int>(seed)};
    while (!queue.empty() && planes.size() < 5000)
    {
      const int f = queue.back();
      queue.pop_back();
      if (patch_of[static_cast<size_t>(f)] >= 0 || tried[static_cast<size_t>(f)] == id)
      {
        continue;
      }
      tried[static_cast<size_t>(f)] = id;
      const Tri &t                  = soup.triangles[static_cast<size_t>(faces[static_cast<size_t>(f)])];
      bool       fits               = true;
      for (int v : t)
      {
        const auto it = corner_of.find(v);
        if (it != corner_of.end() && it->second == id)
        {
          continue;
        }
        for (size_t g = 0; fits && g < planes.size(); ++g)
        {
          const size_t m = static_cast<size_t>(planes[g]);
          fits           = dot(normal[m], soup.vertices[static_cast<size_t>(v)]) - offset[m] <= tolerance;
        }
      }
      bool known_plane = false;
      for (size_t g = 0; fits && !known_plane && g < planes.size(); ++g)
      {
        const size_t m = static_cast<size_t>(planes[g]);
        known_plane    = dot(normal[m], normal[static_cast<size_t>(f)]) > 1.0 - 1e-10 &&
                         std::fabs(offset[m] - offset[static_cast<size_t>(f)]) < 1e-6;
      }
      for (size_t c = 0; fits && !known_plane && c < corners.size(); ++c)
      {
        fits = dot(normal[static_cast<size_t>(f)], soup.vertices[static_cast<size_t>(corners[c])]) -
                   offset[static_cast<size_t>(f)] <= tolerance;
      }
      if (!fits)
      {
        continue;
      }
      patch_of[static_cast<size_t>(f)] = id;
      members.push_back(f);
      if (!known_plane)
      {
        planes.push_back(f);
      }
      for (size_t k = 0; k < 3; ++k)
      {
        const auto it = corner_of.find(t[k]);
        if (it == corner_of.end() || it->second != id)
        {
          corner_of[t[k]] = id;
          corners.push_back(t[k]);
        }
        for (int next : by_edge[{std::min(t[k], t[(k + 1) % 3]), std::max(t[k], t[(k + 1) % 3])}])
        {
          queue.push_back(next);
        }
      }
    }

    Patch patch;
    for (int f : members)
    {
      patch.faces.push_back(faces[static_cast<size_t>(f)]);
    }
    patches.push_back(patch);
    if (members.size() < 2)
    {
      continue;
    }
    // How far the patch reaches behind its own planes, and its mean normal.
    double depth = 0.0, area = 0.0;
    Vec    mean{0.0, 0.0, 0.0}, low = soup.vertices[static_cast<size_t>(corners[0])], high = low;
    for (int f : members)
    {
      const size_t m = static_cast<size_t>(f);
      const Tri   &t = soup.triangles[static_cast<size_t>(faces[m])];
      const double a = 0.5 * length(cross(sub(soup.vertices[static_cast<size_t>(t[1])], soup.vertices[static_cast<size_t>(t[0])]),
                                          sub(soup.vertices[static_cast<size_t>(t[2])], soup.vertices[static_cast<size_t>(t[0])])));
      area += a;
      mean = {mean[0] + a * normal[m][0], mean[1] + a * normal[m][1], mean[2] + a * normal[m][2]};
    }
    for (int f : planes)
    {
      const size_t m = static_cast<size_t>(f);
      for (int c : corners)
      {
        depth = std::max(depth, offset[m] - dot(normal[m], soup.vertices[static_cast<size_t>(c)]));
      }
    }
    for (int c : corners)
    {
      for (size_t k = 0; k < 3; ++k)
      {
        low[k]  = std::min(low[k], soup.vertices[static_cast<size_t>(c)][k]);
        high[k] = std::max(high[k], soup.vertices[static_cast<size_t>(c)][k]);
      }
    }
    const double mean_length = length(mean);
    if (mean_length < 1e-12)
    {
      continue;
    }
    mean = {mean[0] / mean_length, mean[1] / mean_length, mean[2] / mean_length};

    if (depth < 1e-3)
    {
      // Flat: its hull in its plane must be the patch itself, by area.
      const Vec    &n = normal[static_cast<size_t>(members[0])];
      Vec           e1 = std::fabs(n[0]) < 0.9 ? cross(n, Vec{1.0, 0.0, 0.0}) : cross(n, Vec{0.0, 1.0, 0.0});
      const double  l1 = length(e1);
      e1               = {e1[0] / l1, e1[1] / l1, e1[2] / l1};
      const Vec     e2 = cross(n, e1);
      std::vector<std::array<double, 2>> flat;
      for (int c : corners)
      {
        flat.push_back({dot(e1, soup.vertices[static_cast<size_t>(c)]), dot(e2, soup.vertices[static_cast<size_t>(c)])});
      }
      std::sort(flat.begin(), flat.end());
      std::vector<std::array<double, 2>> hull(2 * flat.size());
      size_t                             h = 0;
      const auto turn = [](const std::array<double, 2> &o, const std::array<double, 2> &a, const std::array<double, 2> &b) {
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
      };
      for (size_t i = 0; i < flat.size(); ++i)
      {
        while (h >= 2 && turn(hull[h - 2], hull[h - 1], flat[i]) <= 0.0) { --h; }
        hull[h++] = flat[i];
      }
      for (size_t i = flat.size() - 1, lower = h + 1; i-- > 0;)
      {
        while (h >= lower && turn(hull[h - 2], hull[h - 1], flat[i]) <= 0.0) { --h; }
        hull[h++] = flat[i];
      }
      double hull_area = 0.0;
      for (size_t i = 0; i + 1 < h; ++i)
      {
        hull_area += 0.5 * (hull[i][0] * hull[i + 1][1] - hull[i + 1][0] * hull[i][1]);
      }
      // Holes that are the footprints of things standing on the patch (a floor under pods)
      // may be closed: what closes them is behind those things. Such a hole is a loop of
      // the patch's border where every neighbour across the border rises in front of the
      // plane. The largest loop is the outline.
      double closed_holes = 0.0;
      {
        std::map<int, int>  next;       // border: from vertex -> to vertex, the patch on its left
        std::map<int, bool> rises;      // by from vertex: the neighbour across goes to the front
        bool                simple = true;
        for (int f : members)
        {
          const Tri &t = soup.triangles[static_cast<size_t>(faces[static_cast<size_t>(f)])];
          for (size_t k = 0; k < 3; ++k)
          {
            const int a = t[k], b = t[(k + 1) % 3];
            int       inside = 0;
            bool      front  = false;
            for (int other : by_edge[{std::min(a, b), std::max(a, b)}])
            {
              if (patch_of[static_cast<size_t>(other)] == id)
              {
                ++inside;
                continue;
              }
              for (int v : soup.triangles[static_cast<size_t>(faces[static_cast<size_t>(other)])])
              {
                front = front || dot(n, soup.vertices[static_cast<size_t>(v)]) - offset[static_cast<size_t>(members[0])] > tolerance;
              }
            }
            if (inside == 1)
            {
              simple   = simple && !next.count(a);
              next[a]  = b;
              rises[a] = front;
            }
          }
        }
        std::vector<std::pair<double, bool>> loops;  // area in the plane, and whether it may be closed
        while (simple && !next.empty())
        {
          const int start = next.begin()->first;
          int       at    = start;
          double    twice = 0.0;
          bool      all   = true;
          for (size_t guard = 0; guard <= corners.size() + 1; ++guard)
          {
            const auto it = next.find(at);
            if (it == next.end())
            {
              simple = false;
              break;
            }
            const int  to = it->second;
            const Vec &p = soup.vertices[static_cast<size_t>(at)], &q = soup.vertices[static_cast<size_t>(to)];
            twice += dot(e1, p) * dot(e2, q) - dot(e1, q) * dot(e2, p);
            all = all && rises[at];
            next.erase(it);
            at = to;
            if (at == start)
            {
              break;
            }
          }
          simple = simple && at == start;
          loops.push_back({0.5 * std::fabs(twice), all});
        }
        if (simple && loops.size() > 1)
        {
          size_t outline = 0;
          for (size_t i = 1; i < loops.size(); ++i)
          {
            outline = loops[i].first > loops[outline].first ? i : outline;
          }
          for (size_t i = 0; i < loops.size(); ++i)
          {
            closed_holes += (i != outline && loops[i].second) ? loops[i].first : 0.0;
          }
        }
      }
      if (area + closed_holes < 0.999 * std::fabs(hull_area))
      {
        continue;
      }
    }
    else
    {
      // Nothing else of the piece may be behind the patch.
      bool behind = false;
      auto first  = std::lower_bound(by_x.begin(), by_x.end(), low[0], [&](int v, double x) {
        return soup.vertices[static_cast<size_t>(v)][0] < x;
      });
      for (auto it = first; !behind && it != by_x.end() && soup.vertices[static_cast<size_t>(*it)][0] <= high[0]; ++it)
      {
        const Vec &v     = soup.vertices[static_cast<size_t>(*it)];
        const auto mine  = corner_of.find(*it);
        if ((mine != corner_of.end() && mine->second == id) || v[1] < low[1] || v[1] > high[1] || v[2] < low[2] || v[2] > high[2])
        {
          continue;
        }
        behind = true;
        for (size_t g = 0; behind && g < planes.size(); ++g)
        {
          const size_t m = static_cast<size_t>(planes[g]);
          behind         = dot(normal[m], v) - offset[m] < -1e-3;
        }
      }
      if (behind)
      {
        continue;
      }
    }
    Patch &done = patches.back();
    for (int c : corners)
    {
      done.points.push_back(soup.vertices[static_cast<size_t>(c)]);
    }
    if (depth < thickness)  // thin: given the wedges' thickness, away from its front
    {
      for (int c : corners)
      {
        const Vec &v = soup.vertices[static_cast<size_t>(c)];
        done.points.push_back({v[0] - thickness * mean[0], v[1] - thickness * mean[1], v[2] - thickness * mean[2]});
      }
    }
  }
  return patches;
}

}  // namespace

detail::TriangleSoup detail::readMeshFile(const std::string &path)
{
  const std::string extension = extensionOf(path);
  if (extension == ".stl")
  {
    return readStl(path);
  }
  if (extension == ".obj")
  {
    return readObj(path);
  }
  throw std::runtime_error(path + ": not an .stl or .obj file");
}

bool isMeshFile(const std::string &path)
{
  // The mesh formats the Unity simulator takes; convertMesh says which of them it reads.
  const std::string e = extensionOf(path);
  return e == ".stl" || e == ".obj" || e == ".dae" || e == ".fbx" || e == ".ply";
}

RobotModel convertMesh(const std::string &path, const std::string &name, const Pose &pose, const MeshOptions &options)
{
  if (extensionOf(path) != ".stl" && extensionOf(path) != ".obj")
  {
    throw std::runtime_error(path + ": of the mesh files only .stl and .obj are read");
  }
  Soup raw = detail::readMeshFile(path);
  // The file's axes as the Unity simulator takes them: its importer mirrors x into Unity's
  // left-handed frame (y up), and Unity's (x, y, z) is ROS's (z, -x, y). Together a file's
  // (x, y, z) is the entity's (z, x, y): the file's y is up. The scripts that spawn these
  // files with a yaw of pi/2 are written for that.
  for (Vec &v : raw.vertices)
  {
    if (options.y_up)
    {
      v = {v[2], v[0], v[1]};
    }
    v = {v[0] * options.scale[0], v[1] * options.scale[1], v[2] * options.scale[2]};
  }
  size_t     dropped = 0, doubled = 0;
  const Soup soup    = weld(raw, dropped, doubled);
  if (soup.triangles.empty())
  {
    throw std::runtime_error(path + ": no triangle in it");
  }

  // Connected pieces, in the order of their first triangle.
  std::vector<int> parent(soup.vertices.size());
  for (size_t i = 0; i < parent.size(); ++i)
  {
    parent[i] = static_cast<int>(i);
  }
  for (const Tri &t : soup.triangles)
  {
    const int a = rootOf(parent, t[0]);
    parent[static_cast<size_t>(rootOf(parent, t[1]))] = a;
    parent[static_cast<size_t>(rootOf(parent, t[2]))] = a;
  }
  std::map<int, size_t>         piece_of;
  std::vector<std::vector<int>> pieces;
  for (size_t f = 0; f < soup.triangles.size(); ++f)
  {
    const int  root = rootOf(parent, soup.triangles[f][0]);
    const auto it   = piece_of.find(root);
    if (it == piece_of.end())
    {
      piece_of[root] = pieces.size();
      pieces.push_back({static_cast<int>(f)});
    }
    else
    {
      pieces[it->second].push_back(static_cast<int>(f));
    }
  }

  RobotModel out;
  out.name      = name;
  out.root_link = "mesh";
  out.fixed     = true;
  std::string assets, geoms;
  int         hfields = 0;
  const std::string geom_tail =
      "\" friction=\"" + text(options.friction) + " 0.005 0.0001\" contype=\"1\" conaffinity=\"1\"/>\n";
  for (const auto &faces : pieces)
  {
    std::vector<int> vertices;
    for (int f : faces)
    {
      for (int v : soup.triangles[static_cast<size_t>(f)])
      {
        vertices.push_back(v);
      }
    }
    std::sort(vertices.begin(), vertices.end());
    vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());

    // Which way a file's triangles turn cannot be relied on (map_editor's OBJ, written for
    // the Unity simulator's mirroring importer, has them inside out), and the Unity simulator
    // does not care. A convex piece that is closed, or open only where it stands on the
    // floor, is taken for a solid. A room made as one closed convex box cannot be told from
    // that and would be filled: make a room of walls, or leave its ceiling off.
    const Edges edges = edgesOf(soup, faces);
    if (edges.open_below_only && (isConvex(soup, faces, vertices, 1.0) || isConvex(soup, faces, vertices, -1.0)))
    {
      const std::string mesh = scoped(name, "solid" + std::to_string(out.mesh_solids++));
      std::string       points;
      for (int v : vertices)
      {
        appendVertex(points, soup.vertices[static_cast<size_t>(v)]);
      }
      assets += "    <mesh name=\"" + mesh + "\" vertex=\"" + points + "\"/>\n";
      geoms += "      <geom type=\"mesh\" mesh=\"" + mesh + geom_tail;
      continue;
    }
    // The other pieces, one wedge per triangle: the triangle, and a copy of it moved to the
    // side nothing comes from, so that the surface stays where it is. For a closed piece that
    // is its inside (known from the sign of its volume). For an open one with a front and a
    // back (terrain) it is the side that is below, taken over the whole piece: a bank that
    // hangs over is thickened into the ground like the rest. A piece that is neither, or one
    // that stands upright (a sheet for a wall), has no such side: triangle by triangle, below
    // it, or half to either side when it stands upright.
    double outward = 0.0;  // +1 or -1: which way the normals are to be read; 0: not known
    if (edges.one_sided && edges.closed)
    {
      outward = signedVolume(soup, faces) < 0.0 ? -1.0 : 1.0;
    }
    else if (edges.one_sided)
    {
      double up = 0.0, area = 0.0;
      for (int f : faces)
      {
        const Tri &t = soup.triangles[static_cast<size_t>(f)];
        const Vec  n = cross(sub(soup.vertices[static_cast<size_t>(t[1])], soup.vertices[static_cast<size_t>(t[0])]),
                             sub(soup.vertices[static_cast<size_t>(t[2])], soup.vertices[static_cast<size_t>(t[0])]));
        up += n[2];
        area += length(n);
      }
      if (std::fabs(up) >= 0.1 * area)
      {
        outward = up > 0.0 ? 1.0 : -1.0;
      }
    }
    // A piece of many triangles with a front and a back, the front upwards (open, or a block
    // with a flat underside) and without walls, is a terrain: a height field.
    if (outward != 0.0 && options.hfield_min_triangles > 0 &&
        faces.size() >= static_cast<size_t>(options.hfield_min_triangles))
    {
      std::string geom, why_not;
      if (heightField(soup, faces, vertices, outward, edges.closed, scoped(name, "hfield" + std::to_string(hfields)), options,
                      assets, geom, why_not))
      {
        geoms += geom + geom_tail;
        out.mesh_hfield_triangles += faces.size();
        ++hfields;
        continue;
      }
      out.notes.push_back("a piece of " + std::to_string(faces.size()) + " triangles is not made a height field (" +
                             why_not + "): convex patches of its surface");
    }
    // The rest: patches that lie on their own hull, one shape each, and what is left over,
    // one wedge for each triangle.
    std::vector<int> single = faces;
    if (outward != 0.0)
    {
      single.clear();
      for (const Patch &patch : convexPatches(soup, faces, vertices, outward, options.shell_thickness))
      {
        if (patch.points.empty())
        {
          single.insert(single.end(), patch.faces.begin(), patch.faces.end());
          continue;
        }
        const std::string mesh = scoped(name, "patch" + std::to_string(out.mesh_patches++));
        std::string       points;
        for (const Vec &v : patch.points)
        {
          appendVertex(points, v);
        }
        assets += "    <mesh name=\"" + mesh + "\" vertex=\"" + points + "\"/>\n";
        geoms += "      <geom type=\"mesh\" mesh=\"" + mesh + geom_tail;
        out.mesh_patch_triangles += patch.faces.size();
      }
    }
    for (int f : single)
    {
      const Tri &t = soup.triangles[static_cast<size_t>(f)];
      const Vec &a = soup.vertices[static_cast<size_t>(t[0])], &b = soup.vertices[static_cast<size_t>(t[1])],
                &c = soup.vertices[static_cast<size_t>(t[2])];
      Vec          n = cross(sub(b, a), sub(c, a));
      const double l = length(n);
      n              = {n[0] / l, n[1] / l, n[2] / l};
      double front = 0.0, back = -outward * options.shell_thickness;
      if (outward == 0.0)
      {
        if (std::fabs(n[2]) >= 0.1)
        {
          back = (n[2] > 0.0 ? -1.0 : 1.0) * options.shell_thickness;
        }
        else
        {
          front = 0.5 * options.shell_thickness;
          back  = -0.5 * options.shell_thickness;
        }
      }
      const std::string mesh = scoped(name, "shell" + std::to_string(out.mesh_shell_triangles++));
      std::string       points;
      for (const Vec *p : {&a, &b, &c})
      {
        appendVertex(points, {(*p)[0] + front * n[0], (*p)[1] + front * n[1], (*p)[2] + front * n[2]});
        appendVertex(points, {(*p)[0] + back * n[0], (*p)[1] + back * n[1], (*p)[2] + back * n[2]});
      }
      assets += "    <mesh name=\"" + mesh + "\" vertex=\"" + points + "\"/>\n";
      geoms += "      <geom type=\"mesh\" mesh=\"" + mesh + geom_tail;
    }
  }
  if (dropped)
  {
    out.warnings.push_back(std::to_string(dropped) + " triangles without an area were left out");
  }

  char place[200];
  std::snprintf(place, sizeof(place), "pos=\"%.10g %.10g %.10g\" quat=\"%.10g %.10g %.10g %.10g\"", pose.xyz[0],
                pose.xyz[1], pose.xyz[2], pose.quat[0], pose.quat[1], pose.quat[2], pose.quat[3]);
  out.assets = assets;
  out.bodies = "    <body name=\"" + scoped(name, out.root_link) + "\" " + place + (options.mocap ? " mocap=\"true\"" : "") +
               ">\n" + geoms + "    </body>\n";
  return out;
}

}  // namespace mujoco_sim
