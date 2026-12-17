#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "helpers.h"
#include "meshkit/ray.h"

using namespace meshkit;
using namespace meshkit::test;

namespace {
Hit hit_single(const Vec3& a, const Vec3& b, const Vec3& c, const Ray& r, double t_min = 0, double t_max = kInf) {
  return pick_brute_force(single_triangle(a, b, c), r, t_min, t_max);
}
const Vec3 A{0, 0, 0}, B{1, 0, 0}, C{0, 1, 0};
}  // namespace

TEST(Ray, HitsWithTheRightDistanceAndBarycentrics) {
  const Hit h = hit_single(A, B, C, {{0.25, 0.5, 5}, {0, 0, -1}});
  ASSERT_TRUE(h);
  EXPECT_EQ(h.triangle, 0u);
  EXPECT_DOUBLE_EQ(h.t, 5);
  EXPECT_DOUBLE_EQ(h.u, 0.25);
  EXPECT_DOUBLE_EQ(h.v, 0.5);
}

TEST(Ray, BackFacesCountForPicking) {
  const Hit h = hit_single(A, B, C, {{0.25, 0.25, -5}, {0, 0, 1}});
  ASSERT_TRUE(h);
  EXPECT_DOUBLE_EQ(h.t, 5);
}

TEST(Ray, MissesOutsideBehindAndOutsideTheWindow) {
  EXPECT_FALSE(hit_single(A, B, C, {{1, 1, 5}, {0, 0, -1}}));         // beside the triangle
  EXPECT_FALSE(hit_single(A, B, C, {{0.25, 0.25, -5}, {0, 0, -1}}));  // triangle is behind the origin
  EXPECT_FALSE(hit_single(A, B, C, {{0.25, 0.25, 5}, {0, 0, -1}}, 0, 4.9));
  EXPECT_FALSE(hit_single(A, B, C, {{0.25, 0.25, 5}, {0, 0, -1}}, 5.1));
  EXPECT_TRUE(hit_single(A, B, C, {{0.25, 0.25, 5}, {0, 0, -1}}, 4.9, 5.1));
}

TEST(Ray, ParallelRaysNeverHit) {
  EXPECT_FALSE(hit_single(A, B, C, {{-1, 0.25, 0}, {1, 0, 0}}));  // in the plane, through the triangle
  EXPECT_FALSE(hit_single(A, B, C, {{-1, 0.25, 1}, {1, 0, 0}}));  // above the plane
}

TEST(Ray, DegenerateTrianglesAndBadRaysNeverHit) {
  const Ray down{{1, 0, 5}, {0, 0, -1}};
  EXPECT_FALSE(hit_single({0, 0, 0}, {1, 0, 0}, {2, 0, 0}, down));  // collinear
  EXPECT_FALSE(hit_single({1, 0, 0}, {1, 0, 0}, {1, 0, 0}, down));  // all corners coincide
  EXPECT_FALSE(hit_single({0, 0, 0}, {2, 0, 0}, {0, 0, 0}, down));  // two corners coincide
  EXPECT_FALSE(hit_single(A, B, C, {{0.25, 0.25, 5}, {0, 0, 0}}));  // zero direction
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(hit_single(A, B, C, {{nan, 0.25, 5}, {0, 0, -1}}));
}

TEST(Ray, WorksAtAnyScale) {
  // an absolute epsilon on the determinant would reject the small triangles here
  for (double s : {1e-6, 1e-3, 1.0, 1e3, 1e6}) {
    const Hit h = hit_single(A * s, B * s, C * s, {{0.25 * s, 0.25 * s, 5 * s}, {0, 0, -1}});
    ASSERT_TRUE(h) << "scale " << s;
    EXPECT_NEAR(h.t, 5 * s, 1e-12 * s) << "scale " << s;
  }
}

TEST(Ray, GrazingRayIsStillAccurate) {
  for (double angle : {1e-3, 1e-6, 1e-9}) {
    const Vec3 target{0.3, 0.3, 0};
    const Vec3 dir{std::cos(angle), 0, -std::sin(angle)};
    const Ray r{target - dir * 10.0, dir};
    const Hit h = hit_single(A, B, C, r);
    ASSERT_TRUE(h) << "angle " << angle;
    const Vec3 p = point_at(r, h.t);
    EXPECT_NEAR(p.x, 0.3, 1e-6) << "angle " << angle;
    EXPECT_NEAR(p.y, 0.3, 1e-12) << "angle " << angle;
  }
}

TEST(Ray, RaysThroughASharedEdgeNeverFallThroughTheCrack) {
  // Two triangles of a tilted, slightly folded quad share the diagonal p0-p2. Aim many rays at
  // points on that diagonal from random directions: each one must hit at least one triangle.
  // Directions from which the fold is a silhouette (one triangle seen from the front, the other
  // from the back) are skipped: there, rays just past the edge rightly miss both.
  Mesh m;
  m.vertices = {to_float({0.1, 0.2, 0.3}), to_float({3.7, 0.9, 1.1}), to_float({4.4, 3.3, 2.9}), to_float({0.6, 2.8, 1.7})};
  m.triangles = {{{0, 1, 2}}, {{0, 2, 3}}};
  const Vec3 p0 = m.vertices[0], p1 = m.vertices[1], p2 = m.vertices[2], p3 = m.vertices[3];
  const Vec3 n1 = cross(p1 - p0, p2 - p0), n2 = cross(p2 - p0, p3 - p0);
  std::mt19937_64 rng(7);
  std::uniform_real_distribution<double> u01(0, 1), unit(-1, 1);
  int rays = 0, misses = 0;
  for (int i = 0; i < 100000; ++i) {
    const Vec3 target = p0 + (p2 - p0) * u01(rng);
    const Vec3 d = normalized({unit(rng), unit(rng), unit(rng)});
    if (!(dot(d, n1) * dot(d, n2) > 0)) continue;
    ++rays;
    if (!pick_brute_force(m, {target - d * 10.0, d})) ++misses;
  }
  EXPECT_GT(rays, 90000);
  EXPECT_EQ(misses, 0);
}
