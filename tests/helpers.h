#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "meshkit/mesh.h"

namespace meshkit::test {

inline Mesh single_triangle(const Vec3& a, const Vec3& b, const Vec3& c) {
  Mesh m;
  m.vertices = {to_float(a), to_float(b), to_float(c)};
  m.triangles = {{{0, 1, 2}}};
  return m;
}

inline Mesh flipped(Mesh m) {
  for (Triangle& t : m.triangles) std::swap(t.v[1], t.v[2]);
  return m;
}

using Facet = std::array<Vec3f, 3>;

inline std::vector<Facet> soup(const Mesh& m) {
  std::vector<Facet> out;
  for (const Triangle& t : m.triangles) out.push_back({m.vertices[t.v[0]], m.vertices[t.v[1]], m.vertices[t.v[2]]});
  return out;
}

/// Binary STL bytes. count < 0 writes the real triangle count into the header.
inline std::string binary_stl(const std::vector<Facet>& facets, const std::string& header = "meshkit test",
                              long long count = -1) {
  std::string out(80, ' ');
  std::memcpy(&out[0], header.data(), std::min<std::size_t>(80, header.size()));
  const uint32_t n = count < 0 ? static_cast<uint32_t>(facets.size()) : static_cast<uint32_t>(count);
  for (int i = 0; i < 4; ++i) out.push_back(static_cast<char>((n >> (8 * i)) & 0xff));
  for (const Facet& f : facets) {
    char rec[50] = {};
    for (int k = 0; k < 3; ++k) std::memcpy(rec + 12 + 12 * k, &f[k], 12);
    out.append(rec, 50);
  }
  return out;
}

}  // namespace meshkit::test
