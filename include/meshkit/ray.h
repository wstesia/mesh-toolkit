#pragma once

#include <cstdint>
#include <limits>

#include "meshkit/mesh.h"

namespace meshkit {

constexpr uint32_t kNoTriangle = std::numeric_limits<uint32_t>::max();

struct Ray {
  Vec3 origin;
  Vec3 dir;  ///< need not be unit length; t is measured in multiples of dir
};

struct Hit {
  bool hit = false;
  double t = kInf;
  uint32_t triangle = kNoTriangle;
  double u = 0, v = 0;  ///< barycentric weights of corners 1 and 2 (corner 0 has 1 - u - v)

  explicit operator bool() const { return hit; }
};

inline Vec3 point_at(const Ray& r, double t) { return r.origin + r.dir * t; }

namespace detail {
/// dot(dir, P x Q) for origin-relative corners P, Q, always evaluated with the corners in one
/// canonical order and negated when they arrive swapped. The two triangles that share an edge
/// therefore run the identical computation and get exactly opposite values. Writing
/// dot(dir, cross(Q, P)) for the second triangle is NOT enough: compilers contract a*b - c*d into
/// a fused multiply-add (clang does on ARM64 by default), and then cross(Q, P) is no longer the
/// exact negation of cross(P, Q).
inline double edge_function(const Vec3& dir, const Vec3& P, const Vec3& Q) {
  const bool swapped = P.x != Q.x ? P.x > Q.x : (P.y != Q.y ? P.y > Q.y : P.z > Q.z);
  const double w = swapped ? dot(dir, cross(Q, P)) : dot(dir, cross(P, Q));
  return swapped ? -w : w;
}
}  // namespace detail

/// Watertight ray/triangle test. On a hit with t_min < t < t_max, returns true and sets t and
/// the barycentric coordinates u, v.
///
/// Each edge PQ is classified by the sign of dot(dir, (P - o) x (Q - o)). Neighbouring triangles
/// get exactly opposite values for their shared edge (see detail::edge_function), so a ray
/// through a common edge or vertex always hits at least one of them. Möller–Trumbore rounds each
/// triangle's barycentrics independently; the tests caught 16% of rays aimed at a shared edge
/// falling through the crack between two triangles.
inline bool intersect_triangle(const Ray& ray, const Vec3& a, const Vec3& b, const Vec3& c,
                               double t_min, double t_max, double& t, double& u, double& v) {
  const Vec3 A = a - ray.origin, B = b - ray.origin, C = c - ray.origin;
  const double w0 = detail::edge_function(ray.dir, B, C);  // edge b-c: weight of corner a
  const double w1 = detail::edge_function(ray.dir, C, A);  // edge c-a: weight of corner b
  const double w2 = detail::edge_function(ray.dir, A, B);  // edge a-b: weight of corner c
  // Outside if the edge signs disagree. Zero (exactly on an edge) counts as inside, and both
  // windings are accepted: picking hits back faces too.
  if ((w0 < 0 || w1 < 0 || w2 < 0) && (w0 > 0 || w1 > 0 || w2 > 0)) return false;
  const double det = w0 + w1 + w2;  // = dot(dir, normal * 2 * area)
  const Vec3 e1 = b - a, e2 = c - a;
  // |det| = |dir| * |e1 x e2| * |cos(angle to the normal)|. Comparing it with the same product
  // without the angles makes the test independent of scale: it rejects rays parallel to the
  // plane and zero-area triangles, but not triangles that are merely tiny or huge.
  if (!(det * det > 1e-24 * dot(ray.dir, ray.dir) * dot(e1, e1) * dot(e2, e2))) return false;
  const Vec3 n = cross(e1, e2);
  t = dot(n, A) / dot(n, ray.dir);
  u = w1 / det;
  v = w2 / det;
  return t > t_min && t < t_max;
}

/// Closest hit by testing every triangle: O(n) per ray. The reference the BVH is checked against.
Hit pick_brute_force(const Mesh& mesh, const Ray& ray, double t_min = 0.0, double t_max = kInf);

}  // namespace meshkit
