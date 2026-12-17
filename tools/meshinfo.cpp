// meshinfo: load an STL/OBJ file, print its measurements and health, optionally pick with rays.
//
//   meshinfo part.stl
//   meshinfo part.obj --pick 0 0 100  0 0 -1     (ray origin, then direction)

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "meshkit/bvh.h"
#include "meshkit/io.h"
#include "meshkit/topology.h"

using namespace meshkit;
using Clock = std::chrono::steady_clock;

static double ms_since(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

static int usage() {
  std::fprintf(stderr, "usage: meshinfo FILE.(stl|obj) [--pick OX OY OZ DX DY DZ]...\n");
  return 2;
}

int main(int argc, char** argv) {
  if (argc < 2) return usage();
  std::vector<Ray> picks;
  for (int i = 2; i < argc; ++i) {
    if (std::string(argv[i]) != "--pick" || i + 6 >= argc) return usage();
    Ray r;
    r.origin = {std::atof(argv[i + 1]), std::atof(argv[i + 2]), std::atof(argv[i + 3])};
    r.dir = normalized({std::atof(argv[i + 4]), std::atof(argv[i + 5]), std::atof(argv[i + 6])});
    picks.push_back(r);
    i += 6;
  }

  Mesh mesh;
  auto t0 = Clock::now();
  try {
    mesh = load_mesh(argv[1]);
  } catch (const LoadError& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  std::printf("%s: loaded in %.1f ms\n", argv[1], ms_since(t0));

  const AABB box = bounding_box(mesh);
  const TopologyReport topo = analyze_topology(mesh);
  const Vec3 size = box.size();
  std::printf("  triangles          %zu\n", mesh.triangles.size());
  std::printf("  vertices           %zu\n", mesh.vertices.size());
  if (!box.empty()) {
    std::printf("  bounding box       [%g, %g, %g] .. [%g, %g, %g]\n", box.min.x, box.min.y, box.min.z, box.max.x,
                box.max.y, box.max.z);
    std::printf("  size               %g x %g x %g\n", size.x, size.y, size.z);
  }
  std::printf("  surface area       %.6g\n", surface_area(mesh));
  if (topo.watertight()) {
    const double v = signed_volume(mesh);
    std::printf("  volume             %.6g%s\n", std::fabs(v), v < 0 ? "  (normals point inward)" : "");
  } else {
    std::printf("  volume             n/a: mesh is not watertight\n");
  }
  std::printf("  degenerate tris    %zu\n", topo.degenerate_triangles);
  std::printf("  boundary edges     %zu\n", topo.boundary_edges);
  std::printf("  non-manifold edges %zu\n", topo.non_manifold_edges);
  std::printf("  flipped edges      %zu\n", topo.inconsistent_edges);

  if (picks.empty()) return 0;
  t0 = Clock::now();
  const Bvh bvh(mesh);
  std::printf("BVH: %zu nodes, depth %d, %.1f MB, built in %.1f ms\n", bvh.node_count(), bvh.depth(),
              bvh.memory_bytes() / 1e6, ms_since(t0));
  for (const Ray& r : picks) {
    t0 = Clock::now();
    const Hit h = bvh.intersect(r);
    const double us = ms_since(t0) * 1000;
    if (!h) {
      std::printf("pick: no hit (%.1f us)\n", us);
      continue;
    }
    const Vec3 p = point_at(r, h.t);
    std::printf("pick: triangle %u at (%g, %g, %g), distance %g (%.1f us)", h.triangle, p.x, p.y, p.z, h.t, us);
    if (const auto th = wall_thickness(mesh, bvh, r, h)) std::printf(", wall thickness %g", *th);
    std::printf("\n");
  }
  return 0;
}
