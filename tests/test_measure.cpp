#include <gtest/gtest.h>

#include <cmath>

#include "helpers.h"
#include "meshkit/generate.h"
#include "meshkit/mesh.h"

using namespace meshkit;
using namespace meshkit::test;

TEST(Measure, BoxVolumeAreaAndBounds) {
  const Mesh box = make_box({0, 0, 0}, {20, 10, 5});
  EXPECT_DOUBLE_EQ(signed_volume(box), 1000.0);
  EXPECT_DOUBLE_EQ(surface_area(box), 700.0);
  const AABB bb = bounding_box(box);
  EXPECT_EQ(bb.min.x, 0);
  EXPECT_EQ(bb.min.y, 0);
  EXPECT_EQ(bb.min.z, 0);
  EXPECT_EQ(bb.max.x, 20);
  EXPECT_EQ(bb.max.y, 10);
  EXPECT_EQ(bb.max.z, 5);
  EXPECT_NEAR(bb.diagonal(), std::sqrt(525.0), 1e-12);
}

TEST(Measure, VolumeDoesNotDependOnWhereThePartIs) {
  for (double off : {0.0, 1e3, 1e5, 1e6}) {
    const Mesh box = make_box({off, off, off}, {off + 20, off + 10, off + 5});
    EXPECT_DOUBLE_EQ(signed_volume(box), 1000.0) << "offset " << off;
    EXPECT_DOUBLE_EQ(surface_area(box), 700.0) << "offset " << off;
  }
}

TEST(Measure, InsideOutMeshHasNegativeVolume) {
  EXPECT_DOUBLE_EQ(signed_volume(flipped(make_box({0, 0, 0}, {20, 10, 5}))), -1000.0);
}

TEST(Measure, TorusMatchesTheClosedForm) {
  const double R = 40, r = 12, pi = std::acos(-1.0);
  const Mesh torus = make_torus(R, r, 256, 128);
  const double volume = 2 * pi * pi * R * r * r, area = 4 * pi * pi * R * r;
  // an inscribed polyhedron is slightly smaller than the smooth torus
  EXPECT_NEAR(signed_volume(torus), volume, 2e-3 * volume);
  EXPECT_LT(signed_volume(torus), volume);
  EXPECT_NEAR(surface_area(torus), area, 2e-3 * area);
}

TEST(Measure, EmptyMesh) {
  const Mesh m;
  EXPECT_EQ(surface_area(m), 0);
  EXPECT_EQ(signed_volume(m), 0);
  EXPECT_TRUE(bounding_box(m).empty());
  EXPECT_EQ(bounding_box(m).diagonal(), 0);
}

TEST(Measure, DegenerateTrianglesHaveZeroAreaAndAZeroNormal) {
  const Vec3 collinear[3] = {{0, 0, 0}, {1, 1, 1}, {2, 2, 2}};
  const Vec3 coincident[3] = {{3, 4, 5}, {3, 4, 5}, {3, 4, 5}};
  for (const Vec3* t : {collinear, coincident}) {
    EXPECT_EQ(triangle_area(t[0], t[1], t[2]), 0);
    const Vec3 n = triangle_normal(t[0], t[1], t[2]);
    EXPECT_EQ(n.x, 0);  // zero, not NaN
    EXPECT_EQ(n.y, 0);
    EXPECT_EQ(n.z, 0);
  }
}
