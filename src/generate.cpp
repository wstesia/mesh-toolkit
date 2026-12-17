#include "meshkit/generate.h"

#include <cmath>
#include <stdexcept>

namespace meshkit {

Mesh make_box(const Vec3& lo, const Vec3& hi) {
  Mesh m;
  // vertex i has x = hi.x if (i & 1), y = hi.y if (i & 2), z = hi.z if (i & 4)
  for (int i = 0; i < 8; ++i) {
    m.vertices.push_back(to_float({(i & 1) ? hi.x : lo.x, (i & 2) ? hi.y : lo.y, (i & 4) ? hi.z : lo.z}));
  }
  m.triangles = {{{0, 2, 1}}, {{1, 2, 3}},   // -z
                 {{4, 5, 6}}, {{5, 7, 6}},   // +z
                 {{0, 1, 5}}, {{0, 5, 4}},   // -y
                 {{2, 6, 7}}, {{2, 7, 3}},   // +y
                 {{0, 4, 6}}, {{0, 6, 2}},   // -x
                 {{1, 3, 7}}, {{1, 7, 5}}};  // +x
  return m;
}

Mesh make_torus(double R, double r, uint32_t nu, uint32_t nv) {
  if (nu < 3 || nv < 3) throw std::invalid_argument("make_torus: need at least 3 segments each way");
  const double two_pi = 2.0 * std::acos(-1.0);
  Mesh m;
  m.vertices.reserve(static_cast<std::size_t>(nu) * nv);
  m.triangles.reserve(2 * static_cast<std::size_t>(nu) * nv);
  for (uint32_t i = 0; i < nu; ++i) {
    const double u = two_pi * i / nu;
    for (uint32_t j = 0; j < nv; ++j) {
      const double v = two_pi * j / nv;
      const double ring = R + r * std::cos(v);
      m.vertices.push_back(to_float({ring * std::cos(u), ring * std::sin(u), r * std::sin(v)}));
    }
  }
  auto id = [nv](uint32_t i, uint32_t j) { return i * nv + j; };
  for (uint32_t i = 0; i < nu; ++i) {
    const uint32_t i1 = (i + 1) % nu;
    for (uint32_t j = 0; j < nv; ++j) {
      const uint32_t j1 = (j + 1) % nv;
      // d/du x d/dv points away from the tube axis, so these windings face outward
      m.triangles.push_back({{id(i, j), id(i1, j), id(i1, j1)}});
      m.triangles.push_back({{id(i, j), id(i1, j1), id(i, j1)}});
    }
  }
  return m;
}

}  // namespace meshkit
