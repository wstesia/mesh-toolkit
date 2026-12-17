#include "meshkit/bvh.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace meshkit {
namespace {

constexpr float kInfF = std::numeric_limits<float>::infinity();

struct Box {
  float lo[3] = {kInfF, kInfF, kInfF};
  float hi[3] = {-kInfF, -kInfF, -kInfF};

  void expand(const Vec3f& p) {
    lo[0] = std::min(lo[0], p.x), lo[1] = std::min(lo[1], p.y), lo[2] = std::min(lo[2], p.z);
    hi[0] = std::max(hi[0], p.x), hi[1] = std::max(hi[1], p.y), hi[2] = std::max(hi[2], p.z);
  }
  void expand(const Box& b) {
    for (int a = 0; a < 3; ++a) lo[a] = std::min(lo[a], b.lo[a]), hi[a] = std::max(hi[a], b.hi[a]);
  }
  double area() const {
    if (lo[0] > hi[0]) return 0;
    const double dx = double(hi[0]) - lo[0], dy = double(hi[1]) - lo[1], dz = double(hi[2]) - lo[2];
    return 2.0 * (dx * dy + dy * dz + dz * dx);
  }
};

inline float component(const Vec3f& p, int axis) { return axis == 0 ? p.x : (axis == 1 ? p.y : p.z); }

/// 1 + 2 * gamma(3) (Pharr, Jakob & Humphreys): widens the slab exit distance by the worst-case
/// rounding error so a ray that grazes a box face is not culled before its triangle is tested.
constexpr double kSlack = 1.0 + 2.0 * (3 * 0x1p-53) / (1 - 3 * 0x1p-53);

/// Ray/box slab test. inv = 1/dir (can be inf). If the origin is on a face plane we get
/// 0 * inf = NaN, and fmin/fmax ignore NaN, so that axis just doesn't limit the ray.
inline bool slab(const Bvh::Node& n, const double o[3], const double inv[3], double t0, double t1,
                 double& t_near) {
  for (int a = 0; a < 3; ++a) {
    double ta = (double(n.lo[a]) - o[a]) * inv[a];
    double tb = (double(n.hi[a]) - o[a]) * inv[a];
    if (ta > tb) std::swap(ta, tb);
    t0 = std::fmax(t0, ta);
    t1 = std::fmin(t1, tb * kSlack);
  }
  t_near = t0;
  return t0 <= t1;
}

}  // namespace

Bvh::Bvh(const Mesh& mesh, const BvhOptions& options) {
  const std::size_t n = mesh.triangles.size();
  if (n == 0) return;
  if (n >= kNoTriangle) throw std::length_error("Bvh: too many triangles for 32-bit indices");
  const uint32_t max_leaf = static_cast<uint32_t>(std::max(1, options.max_leaf_size));
  const int bins = std::clamp(options.bins, 2, 64);

  std::vector<Box> tri_box(n);
  std::vector<Vec3f> centroid(n);
  for (std::size_t i = 0; i < n; ++i) {
    Box b;
    for (uint32_t v : mesh.triangles[i].v) b.expand(mesh.vertices[v]);
    tri_box[i] = b;
    centroid[i] = {0.5f * (b.lo[0] + b.hi[0]), 0.5f * (b.lo[1] + b.hi[1]), 0.5f * (b.lo[2] + b.hi[2])};
  }
  ids_.resize(n);
  std::iota(ids_.begin(), ids_.end(), 0u);

  struct Task {
    uint32_t node, first, count;
    int depth;
  };
  struct Bin {
    Box box;
    uint32_t count = 0;
  };
  std::vector<Task> stack{{0, 0, static_cast<uint32_t>(n), 1}};
  std::vector<Bin> bin(bins);
  std::vector<double> right_area(bins);
  std::vector<uint32_t> right_count(bins);
  nodes_.reserve(2 * (n / max_leaf) + 1);
  nodes_.emplace_back();

  while (!stack.empty()) {
    const Task task = stack.back();
    stack.pop_back();
    depth_ = std::max(depth_, task.depth);
    const uint32_t end = task.first + task.count;

    Box bounds, cbounds;
    for (uint32_t i = task.first; i < end; ++i) {
      bounds.expand(tri_box[ids_[i]]);
      cbounds.expand(centroid[ids_[i]]);
    }
    {
      Node& node = nodes_[task.node];
      std::copy(bounds.lo, bounds.lo + 3, node.lo);
      std::copy(bounds.hi, bounds.hi + 3, node.hi);
      if (task.count <= max_leaf) {
        node.index = task.first;
        node.count = task.count;
        continue;
      }
    }

    // Binned SAH: bucket centroids along each axis, then pick the boundary between buckets
    // that minimises  count_left * area_left + count_right * area_right.
    int best_axis = -1, best_split = 0;
    double best_cost = kInf;
    for (int axis = 0; axis < 3; ++axis) {
      const double lo = cbounds.lo[axis];
      const double extent = double(cbounds.hi[axis]) - lo;
      if (!(extent > 0)) continue;
      const double k = bins / extent;
      for (Bin& b : bin) b = Bin{};
      for (uint32_t i = task.first; i < end; ++i) {
        const uint32_t id = ids_[i];
        const int b = std::min(bins - 1, static_cast<int>((component(centroid[id], axis) - lo) * k));
        ++bin[b].count;
        bin[b].box.expand(tri_box[id]);
      }
      Box acc;
      uint32_t cnt = 0;
      for (int s = bins - 1; s > 0; --s) {
        acc.expand(bin[s].box);
        cnt += bin[s].count;
        right_area[s] = acc.area();
        right_count[s] = cnt;
      }
      acc = Box{};
      cnt = 0;
      for (int s = 1; s < bins; ++s) {
        acc.expand(bin[s - 1].box);
        cnt += bin[s - 1].count;
        if (cnt == 0 || right_count[s] == 0) continue;
        const double cost = cnt * acc.area() + right_count[s] * right_area[s];
        if (cost < best_cost) best_cost = cost, best_axis = axis, best_split = s;
      }
    }

    uint32_t mid = task.first + task.count / 2;  // fallback: all centroids coincide
    if (best_axis >= 0) {
      const double lo = cbounds.lo[best_axis];
      const double k = bins / (double(cbounds.hi[best_axis]) - lo);
      const auto first = ids_.begin() + task.first;
      const auto split = std::partition(first, ids_.begin() + end, [&](uint32_t id) {
        return std::min(bins - 1, static_cast<int>((component(centroid[id], best_axis) - lo) * k)) < best_split;
      });
      mid = static_cast<uint32_t>(split - ids_.begin());
    }

    const uint32_t left = static_cast<uint32_t>(nodes_.size());
    nodes_.emplace_back();
    nodes_.emplace_back();
    nodes_[task.node].index = left;
    nodes_[task.node].count = 0;
    stack.push_back({left + 1, mid, end - mid, task.depth + 1});
    stack.push_back({left, task.first, mid - task.first, task.depth + 1});
  }

  verts_.resize(n);
  for (std::size_t s = 0; s < n; ++s) {
    const Triangle& t = mesh.triangles[ids_[s]];
    verts_[s] = {mesh.vertices[t.v[0]], mesh.vertices[t.v[1]], mesh.vertices[t.v[2]]};
  }
}

Hit Bvh::intersect(const Ray& ray, double t_min, double t_max) const {
  Hit best;
  if (nodes_.empty()) return best;
  const double o[3] = {ray.origin.x, ray.origin.y, ray.origin.z};
  const double inv[3] = {1.0 / ray.dir.x, 1.0 / ray.dir.y, 1.0 / ray.dir.z};

  struct Entry {
    uint32_t node;
    double t_near;
  };
  // Depth-first traversal holds at most one deferred sibling per level.
  Entry local[64];
  std::vector<Entry> heap;
  Entry* stack = local;
  if (depth_ + 1 > 64) {
    heap.resize(static_cast<std::size_t>(depth_) + 1);
    stack = heap.data();
  }

  double t_far = t_max;
  double t_root;
  if (!slab(nodes_[0], o, inv, t_min, t_far, t_root)) return best;
  int sp = 0;
  stack[sp++] = {0, t_root};
  while (sp > 0) {
    const Entry e = stack[--sp];
    if (e.t_near > t_far) continue;  // a closer hit was found after this node was pushed
    const Node& node = nodes_[e.node];
    if (node.count > 0) {
      for (uint32_t s = node.index; s < node.index + node.count; ++s) {
        const TriVerts& tv = verts_[s];
        double t, u, v;
        if (intersect_triangle(ray, tv.a, tv.b, tv.c, t_min, t_far, t, u, v)) {
          t_far = t;
          best = {true, t, ids_[s], u, v};
        }
      }
      continue;
    }
    double tl, tr;
    const bool hit_l = slab(nodes_[node.index], o, inv, t_min, t_far, tl);
    const bool hit_r = slab(nodes_[node.index + 1], o, inv, t_min, t_far, tr);
    // push the farther child first so the nearer one is visited first
    if (hit_l && hit_r) {
      if (tl <= tr) {
        stack[sp++] = {node.index + 1, tr};
        stack[sp++] = {node.index, tl};
      } else {
        stack[sp++] = {node.index, tl};
        stack[sp++] = {node.index + 1, tr};
      }
    } else if (hit_l) {
      stack[sp++] = {node.index, tl};
    } else if (hit_r) {
      stack[sp++] = {node.index + 1, tr};
    }
  }
  return best;
}

AABB Bvh::bounds() const {
  AABB box;
  if (nodes_.empty()) return box;
  box.expand({nodes_[0].lo[0], nodes_[0].lo[1], nodes_[0].lo[2]});
  box.expand({nodes_[0].hi[0], nodes_[0].hi[1], nodes_[0].hi[2]});
  return box;
}

std::size_t Bvh::memory_bytes() const {
  return nodes_.size() * sizeof(Node) + verts_.size() * sizeof(TriVerts) + ids_.size() * sizeof(uint32_t);
}

std::optional<double> wall_thickness(const Mesh& mesh, const Bvh& bvh, const Ray& ray, const Hit& hit) {
  if (!hit || hit.triangle >= mesh.triangles.size()) return std::nullopt;
  const auto [a, b, c] = mesh.corners(hit.triangle);
  const Vec3 n = triangle_normal(a, b, c);
  if (dot(n, n) == 0) return std::nullopt;
  // Go into the material: against the normal of a face the ray sees from the front.
  const Vec3 inward = dot(n, ray.dir) < 0 ? -n : n;
  const double eps = 1e-9 * std::max(1.0, bvh.bounds().diagonal());
  const Hit back = bvh.intersect({point_at(ray, hit.t), inward}, eps);
  if (!back) return std::nullopt;
  return back.t;
}

}  // namespace meshkit
