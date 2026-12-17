#include "meshkit/topology.h"

#include <algorithm>

namespace meshkit {

bool is_degenerate(const Vec3& a, const Vec3& b, const Vec3& c) {
  const Vec3 n = cross(b - a, c - a);  // |n| = 2 * area = longest edge * height
  const double l2 = std::max({dot(b - a, b - a), dot(c - b, c - b), dot(a - c, a - c)});
  return dot(n, n) <= 1e-20 * l2 * l2;
}

TopologyReport analyze_topology(const Mesh& mesh) {
  TopologyReport r;
  r.triangles = mesh.triangles.size();
  r.vertices = mesh.vertices.size();

  struct HalfEdge {
    uint64_t key;  // (min vertex << 32) | max vertex
    bool forward;  // traversed from min to max
  };
  std::vector<HalfEdge> edges;
  edges.reserve(3 * mesh.triangles.size());
  for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
    const uint32_t* v = mesh.triangles[t].v;
    const bool repeated = v[0] == v[1] || v[1] == v[2] || v[0] == v[2];
    const auto [a, b, c] = mesh.corners(t);
    if (repeated || is_degenerate(a, b, c)) r.degenerate.push_back(static_cast<uint32_t>(t));
    // (a, a, b) has no real edges: counting a-a and a-b twice made closed meshes look open and
    // non-manifold. Zero-area triangles with three distinct vertices are real faces and stay in.
    if (repeated) continue;
    for (int k = 0; k < 3; ++k) {
      const uint32_t p = v[k], q = v[(k + 1) % 3];
      const uint64_t lo = std::min(p, q), hi = std::max(p, q);
      edges.push_back({(lo << 32) | hi, p < q});
    }
  }
  r.degenerate_triangles = r.degenerate.size();

  std::sort(edges.begin(), edges.end(), [](const HalfEdge& x, const HalfEdge& y) { return x.key < y.key; });
  for (std::size_t i = 0; i < edges.size();) {
    std::size_t j = i + 1;
    while (j < edges.size() && edges[j].key == edges[i].key) ++j;
    const std::size_t uses = j - i;
    if (uses == 1) {
      ++r.boundary_edges;
    } else if (uses > 2) {
      ++r.non_manifold_edges;
      r.non_manifold.push_back({static_cast<uint32_t>(edges[i].key >> 32), static_cast<uint32_t>(edges[i].key)});
    } else if (edges[i].forward == edges[i + 1].forward) {
      ++r.inconsistent_edges;
    }
    i = j;
  }
  return r;
}

}  // namespace meshkit
