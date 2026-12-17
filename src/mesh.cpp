#include "meshkit/mesh.h"

#include <algorithm>

namespace meshkit {

void AABB::expand(const Vec3& p) {
  min = {std::min(min.x, p.x), std::min(min.y, p.y), std::min(min.z, p.z)};
  max = {std::max(max.x, p.x), std::max(max.y, p.y), std::max(max.z, p.z)};
}

AABB bounding_box(const Mesh& mesh) {
  AABB box;
  for (const Vec3f& v : mesh.vertices) box.expand(v);
  return box;
}

double triangle_area(const Vec3& a, const Vec3& b, const Vec3& c) {
  return 0.5 * length(cross(b - a, c - a));
}

Vec3 triangle_normal(const Vec3& a, const Vec3& b, const Vec3& c) {
  return normalized(cross(b - a, c - a));
}

double surface_area(const Mesh& mesh) {
  double sum = 0;
  for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
    const auto [a, b, c] = mesh.corners(t);
    sum += triangle_area(a, b, c);
  }
  return sum;
}

double signed_volume(const Mesh& mesh) {
  if (mesh.triangles.empty()) return 0;
  // For a closed mesh the result does not depend on the apex of the tetrahedra. Using the box
  // centre instead of the origin keeps the terms small, so a part modelled far from the origin
  // does not lose its volume to cancellation.
  const Vec3 ref = bounding_box(mesh).center();
  double sum = 0;
  for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
    const auto [a, b, c] = mesh.corners(t);
    sum += dot(a - ref, cross(b - ref, c - ref));
  }
  return sum / 6.0;
}

}  // namespace meshkit
