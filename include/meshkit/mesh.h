#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "meshkit/vec3.h"

namespace meshkit {

constexpr double kInf = std::numeric_limits<double>::infinity();

/// Three indices into Mesh::vertices, counter-clockwise when seen from outside.
struct Triangle {
  uint32_t v[3];
};

/// Indexed triangle mesh. Vertices are shared between triangles: STL triangle soups are
/// welded on load, so topology (edges, neighbours) can be analysed.
struct Mesh {
  std::vector<Vec3f> vertices;
  std::vector<Triangle> triangles;

  std::array<Vec3, 3> corners(std::size_t t) const {
    const Triangle& tr = triangles[t];
    return {Vec3(vertices[tr.v[0]]), Vec3(vertices[tr.v[1]]), Vec3(vertices[tr.v[2]])};
  }
};

/// Axis-aligned bounding box. A default-constructed box is empty.
struct AABB {
  Vec3 min{kInf, kInf, kInf};
  Vec3 max{-kInf, -kInf, -kInf};

  void expand(const Vec3& p);
  bool empty() const { return min.x > max.x; }
  Vec3 size() const { return empty() ? Vec3{} : max - min; }
  Vec3 center() const { return empty() ? Vec3{} : (min + max) * 0.5; }
  double diagonal() const { return length(size()); }
};

AABB bounding_box(const Mesh& mesh);

double triangle_area(const Vec3& a, const Vec3& b, const Vec3& c);
/// Unit normal (right-hand rule over a, b, c); the zero vector for a degenerate triangle.
Vec3 triangle_normal(const Vec3& a, const Vec3& b, const Vec3& c);

double surface_area(const Mesh& mesh);

/// Volume enclosed by the mesh (divergence theorem: sum of signed tetrahedra).
/// Only meaningful for a closed, consistently oriented mesh; negative when the normals point
/// inward. See analyze_topology() to check those preconditions.
double signed_volume(const Mesh& mesh);

}  // namespace meshkit
