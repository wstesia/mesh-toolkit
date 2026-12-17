#include "meshkit/ray.h"

namespace meshkit {

Hit pick_brute_force(const Mesh& mesh, const Ray& ray, double t_min, double t_max) {
  Hit best;
  double t_far = t_max;
  for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
    const auto [a, b, c] = mesh.corners(i);
    double t, u, v;
    if (intersect_triangle(ray, a, b, c, t_min, t_far, t, u, v)) {
      t_far = t;
      best = {true, t, static_cast<uint32_t>(i), u, v};
    }
  }
  return best;
}

}  // namespace meshkit
