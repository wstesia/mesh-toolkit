#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "meshkit/mesh.h"
#include "meshkit/ray.h"

namespace meshkit {

struct BvhOptions {
  int max_leaf_size = 4;  ///< nodes with more triangles than this are always split
  int bins = 16;          ///< SAH candidate split planes per axis
};

/// Bounding volume hierarchy over a mesh's triangles for closest-hit ray queries (picking).
/// Built top-down with a binned surface area heuristic; nodes live in one flat array, and
/// triangle corners are copied into leaf order so a leaf reads one contiguous block of memory.
/// The Bvh is a snapshot: rebuild it after the mesh changes.
class Bvh {
 public:
  struct Node {
    float lo[3];
    uint32_t index;  ///< inner node: left child (the right child is index + 1); leaf: first slot
    float hi[3];
    uint32_t count;  ///< triangles in a leaf; 0 for inner nodes
  };
  static_assert(sizeof(Node) == 32, "two nodes per 64-byte cache line");

  explicit Bvh(const Mesh& mesh, const BvhOptions& options = {});

  /// Closest triangle hit with t_min < t < t_max, or a Hit that converts to false.
  Hit intersect(const Ray& ray, double t_min = 0.0, double t_max = kInf) const;

  AABB bounds() const;
  std::size_t node_count() const { return nodes_.size(); }
  std::size_t triangle_count() const { return ids_.size(); }
  int depth() const { return depth_; }
  std::size_t memory_bytes() const;
  const std::vector<Node>& nodes() const { return nodes_; }

 private:
  struct TriVerts {
    Vec3f a, b, c;
  };
  std::vector<Node> nodes_;
  std::vector<TriVerts> verts_;  ///< triangle corners in leaf order
  std::vector<uint32_t> ids_;    ///< original triangle index of each leaf slot
  int depth_ = 0;
};

/// Wall thickness at a picked point: distance from the hit point, going into the part along the
/// face normal, to the next surface. Empty if the ray missed, the face is degenerate, or
/// nothing is behind it (an open sheet).
std::optional<double> wall_thickness(const Mesh& mesh, const Bvh& bvh, const Ray& ray, const Hit& hit);

}  // namespace meshkit
