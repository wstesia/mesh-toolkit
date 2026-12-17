#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "helpers.h"
#include "meshkit/bvh.h"
#include "meshkit/generate.h"

using namespace meshkit;
using namespace meshkit::test;

namespace {

void expect_same(const Mesh& mesh, const Bvh& bvh, const std::vector<Ray>& rays) {
  const double tol = 1e-12 * std::max(1.0, bounding_box(mesh).diagonal());
  int checked_hits = 0;
  for (std::size_t i = 0; i < rays.size(); ++i) {
    const Hit a = pick_brute_force(mesh, rays[i]);
    const Hit b = bvh.intersect(rays[i]);
    ASSERT_EQ(a.hit, b.hit) << "ray " << i;
    if (a.hit) {
      ASSERT_NEAR(a.t, b.t, tol) << "ray " << i;
      ++checked_hits;
    }
  }
  EXPECT_GT(checked_hits, 0);
}

std::vector<Ray> camera_rays(const AABB& box, int n, uint64_t seed) {
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> unit(-1, 1), u01(0, 1);
  std::vector<Ray> rays;
  while (static_cast<int>(rays.size()) < n) {
    const Vec3 d{unit(rng), unit(rng), unit(rng)};
    if (dot(d, d) > 1 || dot(d, d) < 1e-6) continue;
    const Vec3 origin = box.center() + normalized(d) * box.diagonal();
    const Vec3 target{box.min.x + u01(rng) * (box.max.x - box.min.x), box.min.y + u01(rng) * (box.max.y - box.min.y),
                      box.min.z + u01(rng) * (box.max.z - box.min.z)};
    rays.push_back({origin, normalized(target - origin)});
  }
  return rays;
}

}  // namespace

TEST(Bvh, MatchesBruteForceOnATorus) {
  const Mesh torus = make_torus(40, 12, 64, 48);
  const Bvh bvh(torus);
  expect_same(torus, bvh, camera_rays(bounding_box(torus), 3000, 1));
}

TEST(Bvh, MatchesBruteForceOnARandomTriangleSoup) {
  // overlapping triangles of very different sizes, including long slivers; rays start
  // anywhere, including inside the cloud
  std::mt19937_64 rng(2);
  std::uniform_real_distribution<double> u01(0, 1), unit(-1, 1);
  Mesh soup_mesh;
  for (uint32_t i = 0; i < 4000; ++i) {
    const Vec3 c{u01(rng), u01(rng), u01(rng)};
    const double size = std::pow(10.0, -3 + 3 * u01(rng));
    for (int k = 0; k < 3; ++k) soup_mesh.vertices.push_back(to_float(c + Vec3{unit(rng), unit(rng), unit(rng)} * size));
    soup_mesh.triangles.push_back({{3 * i, 3 * i + 1, 3 * i + 2}});
  }
  const Bvh bvh(soup_mesh);
  std::vector<Ray> rays;
  for (int i = 0; i < 3000; ++i) {
    rays.push_back({{u01(rng), u01(rng), u01(rng)}, normalized({unit(rng), unit(rng), unit(rng)})});
  }
  expect_same(soup_mesh, bvh, rays);
}

TEST(Bvh, AxisAlignedRaysAndRaysOnBoxFaces) {
  // Zero direction components and origins exactly on a node's face plane are where a naive
  // slab test computes 0 * inf = NaN.
  const Mesh box = make_box({0, 0, 0}, {1, 1, 1});
  const Bvh bvh(box);
  std::vector<Ray> rays = {
      {{0.5, 0.5, -1}, {0, 0, 1}},    {{-1, 0.5, 0.5}, {1, 0, 0}},   {{0.5, 2, 0.5}, {0, -1, 0}},
      {{0, 0.5, -1}, {0, 0, 1}},      // origin on the plane x = 0, running along that face
      {{1, 1, -1}, {0, 0, 1}},        // exactly along an edge of the box
      {{0, 0, -1}, {0, 0, 1}},        // through a corner
      {{0.5, 0.5, 0.5}, {0, 0, 1}},   // from inside
      {{2, 2, 2}, {1, 0, 0}},         // pointing away
  };
  expect_same(box, bvh, rays);
  EXPECT_DOUBLE_EQ(bvh.intersect(rays[0]).t, 1.0);
  EXPECT_DOUBLE_EQ(bvh.intersect(rays[6]).t, 0.5);
  EXPECT_FALSE(bvh.intersect(rays[7]));
}

TEST(Bvh, EmptyAndSingleTriangleMeshes) {
  const Bvh empty{Mesh{}};
  EXPECT_FALSE(empty.intersect({{0, 0, 1}, {0, 0, -1}}));
  EXPECT_TRUE(empty.bounds().empty());

  const Mesh one = single_triangle({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
  const Bvh bvh(one);
  EXPECT_EQ(bvh.node_count(), 1u);
  const Hit h = bvh.intersect({{0.2, 0.2, 1}, {0, 0, -1}});
  ASSERT_TRUE(h);
  EXPECT_DOUBLE_EQ(h.t, 1);
}

TEST(Bvh, IdenticalCentroidsDoNotRecurseForever) {
  // 2000 triangles with the same centroid: no split plane separates them.
  Mesh m;
  for (uint32_t i = 0; i < 2000; ++i) {
    const double s = 1.0 + (i % 1000);  // half are exact duplicates, half are scaled copies
    m.vertices.push_back(to_float({-s, -s, 0}));
    m.vertices.push_back(to_float({2 * s, -s, 0}));
    m.vertices.push_back(to_float({-s, 2 * s, 0}));
    m.triangles.push_back({{3 * i, 3 * i + 1, 3 * i + 2}});
  }
  const Bvh bvh(m);
  EXPECT_LE(bvh.depth(), 20);
  expect_same(m, bvh, {{{0.1, 0.1, 5}, {0, 0, -1}}, {{900, -500, 5}, {0, 0, -1}}, {{5000, 0, 5}, {0, 0, -1}}});
}

TEST(Bvh, EveryTriangleIsInExactlyOneSmallLeafInsideItsParent) {
  const Mesh torus = make_torus(40, 12, 50, 30);
  const Bvh bvh(torus, {4, 16});
  const auto& nodes = bvh.nodes();
  std::vector<int> seen(torus.triangles.size(), 0);
  std::size_t leaf_total = 0;
  for (const Bvh::Node& n : nodes) {
    if (n.count > 0) {
      EXPECT_LE(n.count, 4u);
      leaf_total += n.count;
      continue;
    }
    for (uint32_t c : {n.index, n.index + 1}) {
      for (int a = 0; a < 3; ++a) {
        EXPECT_GE(nodes[c].lo[a], n.lo[a]);
        EXPECT_LE(nodes[c].hi[a], n.hi[a]);
      }
    }
  }
  EXPECT_EQ(leaf_total, torus.triangles.size());
  EXPECT_EQ(bvh.triangle_count(), torus.triangles.size());
}

TEST(Bvh, RespectsTheDistanceWindow) {
  // two parallel boxes along the ray: z in [0, 1] and [3, 4]
  Mesh m = make_box({0, 0, 0}, {1, 1, 1});
  const Mesh far = make_box({0, 0, 3}, {1, 1, 4});
  for (const Vec3f& v : far.vertices) m.vertices.push_back(v);
  for (Triangle t : far.triangles) {
    for (uint32_t& v : t.v) v += 8;
    m.triangles.push_back(t);
  }
  const Bvh bvh(m);
  const Ray up{{0.5, 0.5, -1}, {0, 0, 1}};
  EXPECT_DOUBLE_EQ(bvh.intersect(up).t, 1);
  EXPECT_DOUBLE_EQ(bvh.intersect(up, 1.5).t, 2);
  EXPECT_DOUBLE_EQ(bvh.intersect(up, 2.5).t, 4);
  EXPECT_FALSE(bvh.intersect(up, 0, 0.5));
}

TEST(Bvh, WallThickness) {
  const Mesh box = make_box({0, 0, 0}, {20, 10, 5});
  const Bvh bvh(box);
  const Ray down{{5, 5, 100}, {0, 0, -1}};
  EXPECT_NEAR(*wall_thickness(box, bvh, down, bvh.intersect(down)), 5.0, 1e-9);
  const Ray side{{-50, 3, 2}, {1, 0, 0}};
  EXPECT_NEAR(*wall_thickness(box, bvh, side, bvh.intersect(side)), 20.0, 1e-9);

  // through the tube of a torus from outside: about 2 * r
  const Mesh torus = make_torus(40, 12, 128, 96);
  const Bvh tb(torus);
  const Ray in{{100, 0.3, 0.2}, {-1, 0, 0}};
  EXPECT_NEAR(*wall_thickness(torus, tb, in, tb.intersect(in)), 24.0, 0.1);

  // an open sheet has nothing behind it
  const Mesh sheet = single_triangle({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
  const Bvh sb(sheet);
  const Ray r{{0.2, 0.2, 1}, {0, 0, -1}};
  EXPECT_FALSE(wall_thickness(sheet, sb, r, sb.intersect(r)).has_value());
  EXPECT_FALSE(wall_thickness(sheet, sb, r, Hit{}).has_value());
}
