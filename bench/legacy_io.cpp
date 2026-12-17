// The first version of the STL/OBJ loaders, kept unchanged as the baseline for bench_load.
// It reads through iostreams line by line, parses with operator>> and welds vertices with a
// std::map. src/io.cpp has the optimized version; both must produce identical meshes.

#include "legacy_io.h"

#include "meshkit/io.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <vector>

namespace meshkit::legacy {
namespace {

std::string read_file(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw LoadError("cannot open " + path);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::string extension(const std::string& path) {
  const auto dot = path.find_last_of('.');
  std::string ext = dot == std::string::npos ? "" : path.substr(dot + 1);
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
  return ext;
}

uint32_t read_u32_le(const char* p) {
  const auto* b = reinterpret_cast<const unsigned char*>(p);
  return uint32_t(b[0]) | uint32_t(b[1]) << 8 | uint32_t(b[2]) << 16 | uint32_t(b[3]) << 24;
}

/// NaN and infinity have no place in a part, and a NaN key would also break the ordering the
/// welder's map relies on.
void check_finite(const Vec3f& p, const std::string& where) {
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    throw LoadError(where + ": coordinate is not a finite number");
  }
}

bool starts_with_solid(std::string_view s) {
  std::size_t i = 0;
  while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
  return s.substr(i, 5) == "solid";
}

/// Merges STL corners with identical coordinates into shared vertices.
class Welder {
 public:
  explicit Welder(Mesh& mesh) : mesh_(mesh) {}
  uint32_t add(const Vec3f& p) {
    const auto [it, inserted] = index_.try_emplace({p.x, p.y, p.z}, static_cast<uint32_t>(mesh_.vertices.size()));
    if (inserted) mesh_.vertices.push_back(p);
    return it->second;
  }

 private:
  Mesh& mesh_;
  std::map<std::array<float, 3>, uint32_t> index_;
};

Mesh parse_stl_binary(std::string_view data) {
  uint64_t n = read_u32_le(data.data() + 80);
  // Writers that stream and cannot seek back leave the count at 0: trust the file size then.
  if (n == 0 && data.size() > 84 && (data.size() - 84) % 50 == 0) n = (data.size() - 84) / 50;
  if (data.size() < 84 + 50 * n) {
    throw LoadError("binary STL is truncated: header says " + std::to_string(n) + " triangles, file holds " +
                    std::to_string((data.size() - 84) / 50));
  }
  Mesh m;
  Welder welder(m);
  for (uint64_t i = 0; i < n; ++i) {
    const char* rec = data.data() + 84 + 50 * i;  // normal (12 bytes), 3 corners (36), attribute (2)
    Triangle t;
    for (int k = 0; k < 3; ++k) {
      float xyz[3];
      std::memcpy(xyz, rec + 12 + 12 * k, 12);  // little-endian floats, as on every supported host
      const Vec3f p{xyz[0], xyz[1], xyz[2]};
      check_finite(p, "binary STL triangle " + std::to_string(i + 1));
      t.v[k] = welder.add(p);
    }
    m.triangles.push_back(t);
  }
  return m;
}

Mesh parse_stl_ascii(std::string_view text) {
  std::istringstream in{std::string(text)};
  Mesh m;
  Welder welder(m);
  std::string tok;
  auto expect = [&](const char* word) {
    if (!(in >> tok) || tok != word) throw LoadError(std::string("ASCII STL: expected '") + word + "', got '" + tok + "'");
  };
  auto number = [&] {
    float v;
    if (!(in >> v)) throw LoadError("ASCII STL: expected a number");
    return v;
  };
  while (in >> tok) {
    if (tok == "solid" || tok == "endsolid") {
      std::getline(in, tok);  // the rest of the line is the solid's name
      continue;
    }
    if (tok != "facet") throw LoadError("ASCII STL: unexpected '" + tok + "'");
    expect("normal");
    number(), number(), number();
    expect("outer");
    expect("loop");
    Triangle t;
    for (int k = 0; k < 3; ++k) {
      expect("vertex");
      const float x = number(), y = number(), z = number();
      check_finite({x, y, z}, "ASCII STL facet " + std::to_string(m.triangles.size() + 1));
      t.v[k] = welder.add({x, y, z});
    }
    expect("endloop");
    expect("endfacet");
    m.triangles.push_back(t);
  }
  return m;
}

}  // namespace

Mesh parse_stl(std::string_view data) {
  // Binary STL: 80-byte header, uint32 count, 50 bytes per triangle. Some exporters begin the
  // binary header with "solid", so an exact size match decides before the ASCII keyword does.
  if (data.size() >= 84 && 84 + 50 * uint64_t(read_u32_le(data.data() + 80)) == data.size()) {
    return parse_stl_binary(data);
  }
  if (starts_with_solid(data)) return parse_stl_ascii(data);
  if (data.size() >= 84) return parse_stl_binary(data);
  throw LoadError("not an STL file: too short and no 'solid' keyword");
}

Mesh parse_obj(std::string_view text) {
  std::istringstream in{std::string(text)};
  Mesh m;
  std::string line;
  std::size_t line_no = 0;
  std::vector<int64_t> face;
  auto fail = [&](const std::string& what) { throw LoadError("OBJ line " + std::to_string(line_no) + ": " + what); };
  while (std::getline(in, line)) {
    ++line_no;
    std::istringstream ls(line);
    std::string tag;
    if (!(ls >> tag) || tag[0] == '#') continue;
    if (tag == "v") {
      double x, y, z;
      if (!(ls >> x >> y >> z)) fail("vertex needs three coordinates");
      const Vec3f p = to_float({x, y, z});
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) fail("coordinate is not a finite float");
      m.vertices.push_back(p);
    } else if (tag == "f") {
      face.clear();
      std::string tok;
      while (ls >> tok) {
        int64_t i = 0;
        try {
          i = std::stoll(tok.substr(0, tok.find('/')));
        } catch (const std::exception&) {
          fail("bad vertex index '" + tok + "'");
        }
        if (i < 0) i += static_cast<int64_t>(m.vertices.size()) + 1;  // relative to the last vertex
        if (i < 1 || i > int64_t(UINT32_MAX)) fail("vertex index out of range '" + tok + "'");
        face.push_back(i - 1);
      }
      if (face.size() < 3) fail("face needs at least three vertices");
      for (std::size_t k = 1; k + 1 < face.size(); ++k) {
        m.triangles.push_back({{uint32_t(face[0]), uint32_t(face[k]), uint32_t(face[k + 1])}});
      }
    }
    // vt, vn, o, g, s, usemtl, mtllib, l, p: not needed for geometry
  }
  for (const Triangle& t : m.triangles) {
    for (uint32_t v : t.v) {
      if (v >= m.vertices.size()) {
        throw LoadError("OBJ: a face uses vertex " + std::to_string(v + 1) + " but the file has only " +
                        std::to_string(m.vertices.size()));
      }
    }
  }
  return m;
}

Mesh load_mesh(const std::string& path) {
  const std::string ext = extension(path);
  if (ext == "stl") return parse_stl(read_file(path));
  if (ext == "obj") return parse_obj(read_file(path));
  throw LoadError("unsupported file type '." + ext + "'");
}

}  // namespace meshkit::legacy
