// bench_pick: picking cost per query, brute force vs BVH, on a 2M-triangle model.
//
//   bench_pick [NU NV] [--brute N] [--rays N]
//
// The model is a torus with 2 * NU * NV triangles (default 1000 x 1000 = 2,000,000). Rays come
// from random camera positions around the part and aim at random points in its bounding box,
// like clicks on a viewport. Every brute-force result is compared with the BVH result.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "meshkit/bvh.h"
#include "meshkit/generate.h"
#include "meshkit/ray.h"

using namespace meshkit;
using Clock = std::chrono::steady_clock;

static double ms_since(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

static double percentile(std::vector<double> v, double p) {
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<std::size_t>(p * (v.size() - 1) + 0.5))];
}

static double mean(const std::vector<double>& v) {
  double s = 0;
  for (double x : v) s += x;
  return s / v.size();
}

int main(int argc, char** argv) {
  uint32_t nu = 1000, nv = 1000;
  int brute_rays = 50, bvh_rays = 20000;
  std::vector<std::string> pos;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--brute" && i + 1 < argc) brute_rays = std::atoi(argv[++i]);
    else if (a == "--rays" && i + 1 < argc) bvh_rays = std::atoi(argv[++i]);
    else pos.push_back(a);
  }
  if (pos.size() == 2) nu = std::atoi(pos[0].c_str()), nv = std::atoi(pos[1].c_str());
  bvh_rays = std::max(bvh_rays, brute_rays);

  auto t0 = Clock::now();
  const Mesh mesh = make_torus(40, 12, nu, nv);
  std::printf("model: torus, %zu triangles, %zu vertices (generated in %.0f ms)\n", mesh.triangles.size(),
              mesh.vertices.size(), ms_since(t0));

  t0 = Clock::now();
  const Bvh bvh(mesh);
  std::printf("BVH: %zu nodes, depth %d, %.1f MB, built in %.0f ms\n", bvh.node_count(), bvh.depth(),
              bvh.memory_bytes() / 1e6, ms_since(t0));

  const AABB box = bounding_box(mesh);
  std::mt19937_64 rng(42);
  std::uniform_real_distribution<double> unit(-1.0, 1.0), u01(0.0, 1.0);
  std::vector<Ray> rays(bvh_rays);
  for (Ray& r : rays) {
    Vec3 d;
    do d = {unit(rng), unit(rng), unit(rng)};
    while (dot(d, d) > 1 || dot(d, d) < 1e-6);
    r.origin = box.center() + normalized(d) * box.diagonal();
    const Vec3 target{box.min.x + u01(rng) * (box.max.x - box.min.x), box.min.y + u01(rng) * (box.max.y - box.min.y),
                      box.min.z + u01(rng) * (box.max.z - box.min.z)};
    r.dir = normalized(target - r.origin);
  }

  std::vector<double> brute_ms;
  std::vector<Hit> brute_hits;
  for (int i = 0; i < brute_rays; ++i) {
    t0 = Clock::now();
    brute_hits.push_back(pick_brute_force(mesh, rays[i]));
    brute_ms.push_back(ms_since(t0));
  }

  std::vector<double> bvh_ms;
  std::vector<Hit> bvh_hits;
  bvh_hits.reserve(rays.size());
  for (const Ray& r : rays) {
    t0 = Clock::now();
    bvh_hits.push_back(bvh.intersect(r));
    bvh_ms.push_back(ms_since(t0));
  }

  int mismatches = 0;
  for (int i = 0; i < brute_rays; ++i) {
    const Hit& a = brute_hits[i];
    const Hit& b = bvh_hits[i];
    if (a.hit != b.hit || (a.hit && std::fabs(a.t - b.t) > 1e-9 * box.diagonal())) ++mismatches;
  }
  const auto hit_rate = std::count_if(bvh_hits.begin(), bvh_hits.end(), [](const Hit& h) { return h.hit; });

  std::printf("\n%-12s %8s %12s %12s %12s\n", "method", "rays", "mean", "median", "p99");
  std::printf("%-12s %8d %9.2f ms %9.2f ms %9.2f ms\n", "brute force", brute_rays, mean(brute_ms),
              percentile(brute_ms, 0.5), percentile(brute_ms, 0.99));
  std::printf("%-12s %8d %9.2f us %9.2f us %9.2f us\n", "BVH", bvh_rays, mean(bvh_ms) * 1e3,
              percentile(bvh_ms, 0.5) * 1e3, percentile(bvh_ms, 0.99) * 1e3);
  std::printf("\nspeedup (mean): %.0fx    rays that hit: %.0f%%    brute/BVH mismatches: %d of %d\n",
              mean(brute_ms) / mean(bvh_ms), 100.0 * hit_rate / bvh_hits.size(), mismatches, brute_rays);
  return mismatches == 0 ? 0 : 1;
}
