// bench_load: load time and heap allocations of the first-version loaders (bench/legacy_io.cpp)
// against the current ones (src/io.cpp), and a check that both produce identical meshes.
//
//   bench_load FILE...                 best of 3 runs each
//   bench_load FILE --only legacy --loop 8     keep loading for 8 s (attach a profiler)

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <sys/stat.h>
#include <vector>

#include "legacy_io.h"
#include "meshkit/io.h"

// Count every heap allocation the loaders make.
static std::size_t g_allocs = 0, g_bytes = 0;
void* operator new(std::size_t n) {
  ++g_allocs;
  g_bytes += n;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

using namespace meshkit;
using Clock = std::chrono::steady_clock;

struct Run {
  double ms = 1e300;
  std::size_t allocs = 0, bytes = 0;
  Mesh mesh;
};

template <class F>
static Run measure(F load, int repeat) {
  Run best;
  for (int i = 0; i < repeat; ++i) {
    const std::size_t a0 = g_allocs, b0 = g_bytes;
    const auto t0 = Clock::now();
    Mesh m = load();
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    if (ms < best.ms) best.ms = ms;
    best.allocs = g_allocs - a0;
    best.bytes = g_bytes - b0;
    best.mesh = std::move(m);
  }
  return best;
}

static bool identical(const Mesh& a, const Mesh& b) {
  return a.vertices.size() == b.vertices.size() && a.triangles.size() == b.triangles.size() &&
         std::memcmp(a.vertices.data(), b.vertices.data(), a.vertices.size() * sizeof(Vec3f)) == 0 &&
         std::memcmp(a.triangles.data(), b.triangles.data(), a.triangles.size() * sizeof(Triangle)) == 0;
}

int main(int argc, char** argv) {
  std::vector<std::string> files;
  std::string only;
  double loop_seconds = 0;
  int repeat = 3;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--only" && i + 1 < argc) only = argv[++i];
    else if (a == "--loop" && i + 1 < argc) loop_seconds = std::atof(argv[++i]);
    else if (a == "--repeat" && i + 1 < argc) repeat = std::atoi(argv[++i]);
    else files.push_back(a);
  }
  if (files.empty()) {
    std::fprintf(stderr, "usage: bench_load FILE... [--repeat N] [--only legacy|current --loop SECONDS]\n");
    return 2;
  }

  if (loop_seconds > 0) {  // profiling mode
    const auto t0 = Clock::now();
    int n = 0;
    while (std::chrono::duration<double>(Clock::now() - t0).count() < loop_seconds) {
      for (const std::string& f : files) {
        const Mesh m = only == "legacy" ? legacy::load_mesh(f) : load_mesh(f);
        n += m.triangles.empty() ? 0 : 1;
      }
    }
    std::printf("%d loads\n", n);
    return 0;
  }

  std::printf("%-22s %8s %12s %12s %8s %14s %14s  %s\n", "file", "MB", "first ver.", "current", "speedup",
              "allocs before", "allocs now", "same mesh");
  bool all_same = true;
  for (const std::string& f : files) {
    struct stat st {};
    stat(f.c_str(), &st);
    const Run old_run = measure([&] { return legacy::load_mesh(f); }, repeat);
    const Run new_run = measure([&] { return load_mesh(f); }, repeat);
    const bool same = identical(old_run.mesh, new_run.mesh);
    all_same = all_same && same;
    const std::string name = f.substr(f.find_last_of('/') + 1);
    std::printf("%-22s %8.1f %9.0f ms %9.0f ms %7.1fx %14zu %14zu  %s\n", name.c_str(), st.st_size / 1e6, old_run.ms,
                new_run.ms, old_run.ms / new_run.ms, old_run.allocs, new_run.allocs, same ? "yes" : "NO");
  }
  return all_same ? 0 : 1;
}
