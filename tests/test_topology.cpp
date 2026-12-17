#include <gtest/gtest.h>

#include "helpers.h"
#include "meshkit/generate.h"
#include "meshkit/topology.h"

using namespace meshkit;
using namespace meshkit::test;

TEST(Topology, ClosedBoxIsWatertight) {
  const TopologyReport r = analyze_topology(make_box({0, 0, 0}, {1, 2, 3}));
  EXPECT_EQ(r.triangles, 12u);
  EXPECT_EQ(r.degenerate_triangles, 0u);
  EXPECT_EQ(r.boundary_edges, 0u);
  EXPECT_EQ(r.non_manifold_edges, 0u);
  EXPECT_EQ(r.inconsistent_edges, 0u);
  EXPECT_TRUE(r.watertight());
}

TEST(Topology, TorusIsWatertight) {
  EXPECT_TRUE(analyze_topology(make_torus(40, 12, 40, 30)).watertight());
}

TEST(Topology, MissingTriangleLeavesAHole) {
  Mesh m = make_box({0, 0, 0}, {1, 1, 1});
  m.triangles.pop_back();
  const TopologyReport r = analyze_topology(m);
  EXPECT_EQ(r.boundary_edges, 3u);
  EXPECT_FALSE(r.closed());
  EXPECT_FALSE(r.watertight());
}

TEST(Topology, FlippedTriangleIsReported) {
  Mesh m = make_box({0, 0, 0}, {1, 1, 1});
  std::swap(m.triangles[4].v[1], m.triangles[4].v[2]);
  const TopologyReport r = analyze_topology(m);
  EXPECT_TRUE(r.closed());
  EXPECT_EQ(r.inconsistent_edges, 3u);
  EXPECT_FALSE(r.watertight());
}

TEST(Topology, FinOnAnEdgeIsNonManifold) {
  // a third triangle hanging off the box edge 0-1
  Mesh m = make_box({0, 0, 0}, {1, 1, 1});
  m.vertices.push_back({0.5f, -1.0f, -1.0f});
  m.triangles.push_back({{0, 1, 8}});
  const TopologyReport r = analyze_topology(m);
  EXPECT_EQ(r.non_manifold_edges, 1u);
  ASSERT_EQ(r.non_manifold.size(), 1u);
  EXPECT_EQ(r.non_manifold[0].a, 0u);
  EXPECT_EQ(r.non_manifold[0].b, 1u);
  EXPECT_EQ(r.boundary_edges, 2u);  // 1-8 and 8-0
  EXPECT_FALSE(r.closed());
}

TEST(Topology, ZeroAreaTriangleIsCounted) {
  Mesh m = single_triangle({0, 0, 0}, {1, 1, 1}, {3, 3, 3});
  const TopologyReport r = analyze_topology(m);
  EXPECT_EQ(r.degenerate_triangles, 1u);
  ASSERT_EQ(r.degenerate.size(), 1u);
  EXPECT_EQ(r.degenerate[0], 0u);
}

TEST(Topology, RepeatedIndexTriangleDoesNotBreakAClosedMesh) {
  // Exporters leave triangles like (a, a, b) behind after collapsing short edges. They have no
  // area and no real edges, so they must not turn a closed mesh into an open or non-manifold one.
  Mesh m = make_box({0, 0, 0}, {1, 1, 1});
  m.triangles.push_back({{0, 0, 1}});
  m.triangles.push_back({{2, 3, 3}});
  const TopologyReport r = analyze_topology(m);
  EXPECT_EQ(r.degenerate_triangles, 2u);
  EXPECT_EQ(r.boundary_edges, 0u);
  EXPECT_EQ(r.non_manifold_edges, 0u);
  EXPECT_EQ(r.inconsistent_edges, 0u);
  EXPECT_TRUE(r.watertight());
}

TEST(Topology, DegeneracyIsScaleInvariant) {
  for (double s : {1e-6, 1.0, 1e6}) {
    EXPECT_FALSE(is_degenerate(Vec3{0, 0, 0} * s, Vec3{1, 0, 0} * s, Vec3{0, 1, 0} * s)) << s;
    EXPECT_FALSE(is_degenerate(Vec3{0, 0, 0} * s, Vec3{1, 0, 0} * s, Vec3{0.5, 1e-6, 0} * s)) << s;  // thin but real
    EXPECT_TRUE(is_degenerate(Vec3{0, 0, 0} * s, Vec3{1, 0, 0} * s, Vec3{0.5, 1e-13, 0} * s)) << s;
    EXPECT_TRUE(is_degenerate(Vec3{0, 0, 0} * s, Vec3{1, 1, 1} * s, Vec3{2, 2, 2} * s)) << s;
  }
  EXPECT_TRUE(is_degenerate({1, 2, 3}, {1, 2, 3}, {1, 2, 3}));
}
