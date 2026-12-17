#include <gtest/gtest.h>

#include <cstring>
#include <fstream>
#include <limits>

#include "helpers.h"
#include "meshkit/generate.h"
#include "meshkit/io.h"
#include "meshkit/topology.h"

using namespace meshkit;
using namespace meshkit::test;

namespace {
std::string temp_path(const std::string& name) { return testing::TempDir() + "meshkit_" + name; }

template <class F>
std::string load_error(F&& f) {
  try {
    f();
  } catch (const LoadError& e) {
    return e.what();
  }
  return "(no LoadError)";
}
}  // namespace

TEST(Io, BinaryStlRoundTripWeldsTheSoup) {
  const std::string path = temp_path("box.stl");
  save_stl(make_box({0, 0, 0}, {20, 10, 5}), path);
  const Mesh m = load_mesh(path);
  EXPECT_EQ(m.triangles.size(), 12u);
  EXPECT_EQ(m.vertices.size(), 8u);  // 36 corners in the file, 8 distinct points
  EXPECT_DOUBLE_EQ(signed_volume(m), 1000.0);
  EXPECT_TRUE(analyze_topology(m).watertight());
}

TEST(Io, BinaryStlWhoseHeaderStartsWithSolid) {
  // Several CAD exporters write "solid ..." into the binary header.
  const Mesh m = parse_stl(binary_stl(soup(make_box({0, 0, 0}, {1, 1, 1})), "solid exported by SomeCAD"));
  EXPECT_EQ(m.triangles.size(), 12u);
  EXPECT_EQ(m.vertices.size(), 8u);
}

TEST(Io, BinaryStlWithZeroCountInTheHeaderUsesTheFileSize) {
  // Streaming writers that cannot seek back leave the count at 0.
  const Mesh m = parse_stl(binary_stl(soup(make_box({0, 0, 0}, {1, 1, 1})), "streamed", 0));
  EXPECT_EQ(m.triangles.size(), 12u);
}

TEST(Io, TruncatedBinaryStlIsAnError) {
  std::string bytes = binary_stl(soup(make_box({0, 0, 0}, {1, 1, 1})));
  bytes.resize(bytes.size() - 10);
  EXPECT_NE(load_error([&] { parse_stl(bytes); }).find("truncated"), std::string::npos);
}

TEST(Io, NonFiniteCoordinatesAreRejected) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  for (float bad : {nan, inf}) {
    const std::string bytes = binary_stl({{Vec3f{0, 0, 0}, Vec3f{1, 0, 0}, Vec3f{0, bad, 0}}});
    EXPECT_NE(load_error([&] { parse_stl(bytes); }).find("finite"), std::string::npos);
  }
  // fits in a double but overflows the float the mesh stores
  EXPECT_NE(load_error([] { parse_obj("v 1e300 0 0\n"); }).find("finite"), std::string::npos);
}

TEST(Io, PlusAndMinusZeroWeldToOneVertex) {
  // two triangles sharing the edge (0,0,0)-(1,0,0); the second writes the origin as -0.0
  const Mesh m = parse_stl(binary_stl({{Vec3f{0, 0, 0}, Vec3f{1, 0, 0}, Vec3f{0, 1, 0}},
                                       {Vec3f{-0.0f, 0, -0.0f}, Vec3f{0, -1, 0}, Vec3f{1, 0, 0}}}));
  EXPECT_EQ(m.vertices.size(), 4u);
  EXPECT_EQ(analyze_topology(m).boundary_edges, 4u);  // two triangles joined along one edge
}

TEST(Io, AsciiStl) {
  const std::string text =
      "solid my part v2\r\n"
      "  facet normal 0 0 1\r\n"
      "    outer loop\r\n"
      "      vertex 0 0 0\r\n"
      "      vertex 1.0e+00 0 0\r\n"
      "      vertex 0 1 0\r\n"
      "    endloop\r\n"
      "  endfacet\r\n"
      "  facet normal 0 0 1\n"
      "    outer loop\n"
      "      vertex 1 0 0\n"
      "      vertex 1 1 0\n"
      "      vertex 0 1 0\n"
      "    endloop\n"
      "  endfacet\n"
      "endsolid my part v2\n"
      "solid second\n"
      "  facet normal 0 0 0\n"
      "    outer loop\n"
      "      vertex 5 5 5\n      vertex 6 5 5\n      vertex 5 6 5\n"
      "    endloop\n"
      "  endfacet\n"
      "endsolid\n";
  const Mesh m = parse_stl(text);
  EXPECT_EQ(m.triangles.size(), 3u);
  EXPECT_EQ(m.vertices.size(), 7u);
}

TEST(Io, AsciiStlErrorsSayWhatWasExpected) {
  const std::string text = "solid x\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendfacet\n";
  EXPECT_NE(load_error([&] { parse_stl(text); }).find("expected 'endloop'"), std::string::npos);
  EXPECT_NE(load_error([&] { parse_stl("solid x\nfacet normal 0 0 1\nouter loop\nvertex 0 zero 0\n"); }).find("number"),
            std::string::npos);
}

TEST(Io, ObjFacesInEveryIndexFormat) {
  const std::string text =
      "# a comment\r\n"
      "mtllib part.mtl\r\n"
      "o part\r\n"
      "v 0 0 0\r\n"
      "v 1 0 0\r\n"
      "v 1 1 0\r\n"
      "v 0 1 0 1.0\r\n"  // optional w
      "vt 0 0\r\nvn 0 0 1\r\n"
      "\r\n"
      "g faces\r\n"
      "usemtl steel\r\n"
      "f 1 2 3\r\n"
      "f 1/1 2/1 3/1\r\n"
      "f 1//1 2//1 3//1\r\n"
      "f 1/1/1 2/1/1 3/1/1\r\n"
      "f -4 -3 -2\r\n"        // relative indices: vertices 1, 2, 3
      "f 1 2 3 4\r\n"         // quad -> 2 triangles
      "v 0.5 2 0\n"
      "f 1 2 3 5 4\n";        // pentagon -> 3 triangles
  const Mesh m = parse_obj(text);
  EXPECT_EQ(m.vertices.size(), 5u);
  ASSERT_EQ(m.triangles.size(), 10u);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(m.triangles[i].v[0], 0u);
    EXPECT_EQ(m.triangles[i].v[1], 1u);
    EXPECT_EQ(m.triangles[i].v[2], 2u);
  }
  EXPECT_EQ(m.triangles[6].v[2], 3u);  // second half of the quad: 1 3 4
  EXPECT_EQ(m.triangles[9].v[2], 3u);  // last fan triangle of the pentagon: 1 5 4
}

TEST(Io, ObjErrorsReportTheLine) {
  EXPECT_NE(load_error([] { parse_obj("v 0 0 0\nv 1 0 0\nf 1 2 0\n"); }).find("line 3"), std::string::npos);
  EXPECT_NE(load_error([] { parse_obj("v 0 0 0\nv 1 0 0\nf 1 x 2\n"); }).find("line 3"), std::string::npos);
  EXPECT_NE(load_error([] { parse_obj("v 1 2\n"); }).find("line 1"), std::string::npos);
  EXPECT_NE(load_error([] { parse_obj("v 0 0 0\nf 1 1\n"); }).find("line 2"), std::string::npos);
  EXPECT_NE(load_error([] { parse_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 9\n"); }).find("vertex 9"), std::string::npos);
  EXPECT_NE(load_error([] { parse_obj("v 0 0 0\nf -2 -1 1\n"); }).find("line 2"), std::string::npos);
}

TEST(Io, ObjRoundTripIsBitExact) {
  const Mesh src = make_torus(40, 12, 16, 12);
  const std::string path = temp_path("torus.obj");
  save_mesh(src, path);
  const Mesh m = load_mesh(path);
  ASSERT_EQ(m.vertices.size(), src.vertices.size());
  ASSERT_EQ(m.triangles.size(), src.triangles.size());
  EXPECT_EQ(std::memcmp(m.vertices.data(), src.vertices.data(), src.vertices.size() * sizeof(Vec3f)), 0);
  EXPECT_EQ(std::memcmp(m.triangles.data(), src.triangles.data(), src.triangles.size() * sizeof(Triangle)), 0);
}

TEST(Io, LoadMeshPicksTheFormatAndReportsBadFiles) {
  const std::string upper = temp_path("BOX.STL");
  save_stl(make_box({0, 0, 0}, {1, 1, 1}), upper);
  EXPECT_EQ(load_mesh(upper).triangles.size(), 12u);
  EXPECT_NE(load_error([] { load_mesh("part.ply"); }).find("unsupported"), std::string::npos);
  EXPECT_NE(load_error([] { load_mesh(temp_path("does_not_exist.stl")); }).find("cannot open"), std::string::npos);
}

TEST(Io, EmptyInputs) {
  EXPECT_NE(load_error([] { parse_stl(""); }).find("not an STL"), std::string::npos);
  const Mesh m = parse_obj("");
  EXPECT_TRUE(m.vertices.empty());
  EXPECT_TRUE(m.triangles.empty());
}
