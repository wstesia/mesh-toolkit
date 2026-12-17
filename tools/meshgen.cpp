// meshgen: write test models.
//
//   meshgen box OUT.(stl|obj)
//   meshgen torus NU NV OUT.(stl|obj)     2 * NU * NV triangles (1000 1000 -> 2M)
//   add --ascii to write ASCII instead of binary STL

#include <cstdio>
#include <cstdlib>
#include <string>

#include "meshkit/generate.h"
#include "meshkit/io.h"

using namespace meshkit;

int main(int argc, char** argv) {
  bool ascii = false;
  if (argc > 1 && std::string(argv[argc - 1]) == "--ascii") ascii = true, --argc;
  const std::string kind = argc > 1 ? argv[1] : "";
  Mesh mesh;
  std::string out;
  if (kind == "box" && argc == 3) {
    mesh = make_box({0, 0, 0}, {20, 10, 5});
    out = argv[2];
  } else if (kind == "torus" && argc == 5) {
    mesh = make_torus(40, 12, static_cast<uint32_t>(std::atoi(argv[2])), static_cast<uint32_t>(std::atoi(argv[3])));
    out = argv[4];
  } else {
    std::fprintf(stderr, "usage: meshgen box OUT | meshgen torus NU NV OUT   (OUT ends in .stl or .obj)\n");
    return 2;
  }
  if (ascii) save_stl(mesh, out, true);
  else save_mesh(mesh, out);
  std::printf("wrote %s: %zu triangles, %zu vertices\n", out.c_str(), mesh.triangles.size(), mesh.vertices.size());
  return 0;
}
