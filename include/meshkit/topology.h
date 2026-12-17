#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "meshkit/mesh.h"

namespace meshkit {

struct Edge {
  uint32_t a, b;  ///< vertex indices, a < b
};

/// Mesh health check. Tells whether volume and inside/outside queries can be trusted.
struct TopologyReport {
  std::size_t triangles = 0;
  std::size_t vertices = 0;
  std::size_t degenerate_triangles = 0;  ///< repeated vertex index, or (numerically) zero area
  std::size_t boundary_edges = 0;        ///< used by exactly one triangle: the mesh has a hole
  std::size_t non_manifold_edges = 0;    ///< used by three or more triangles
  std::size_t inconsistent_edges = 0;    ///< two triangles traverse it in the same direction (flipped face)
  std::vector<uint32_t> degenerate;      ///< triangle ids
  std::vector<Edge> non_manifold;

  bool closed() const { return boundary_edges == 0 && non_manifold_edges == 0; }
  bool consistently_oriented() const { return inconsistent_edges == 0; }
  /// Closed, manifold and consistently oriented: signed_volume() is meaningful.
  bool watertight() const { return closed() && consistently_oriented(); }
};

/// True if the triangle's height is below 1e-10 of its longest edge (collinear or coincident
/// corners). Relative, so it gives the same answer in millimetres and in metres.
bool is_degenerate(const Vec3& a, const Vec3& b, const Vec3& c);

TopologyReport analyze_topology(const Mesh& mesh);

}  // namespace meshkit
