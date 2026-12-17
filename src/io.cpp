#include "meshkit/io.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <vector>

// Loaders v2 (v1 is in bench/legacy_io.cpp): one fread + std::from_chars instead of streams,
// flat hash table instead of std::map for welding, error strings only built on errors.

namespace meshkit {
namespace {

static_assert(sizeof(Vec3f) == 12, "Vec3f is read straight from STL records");

struct FileData {
  std::unique_ptr<char[]> bytes;
  std::size_t size = 0;
  std::string_view view() const { return {bytes.get(), size}; }
};

FileData read_file(const std::string& path) {
  std::unique_ptr<FILE, int (*)(FILE*)> f(std::fopen(path.c_str(), "rb"), &std::fclose);
  if (!f) throw LoadError("cannot open " + path);
  if (std::fseek(f.get(), 0, SEEK_END) != 0) throw LoadError("cannot read " + path);
  const long size = std::ftell(f.get());
  if (size < 0 || std::fseek(f.get(), 0, SEEK_SET) != 0) throw LoadError("cannot read " + path);
  FileData d;
  d.size = static_cast<std::size_t>(size);
  d.bytes.reset(new char[d.size ? d.size : 1]);  // uninitialised: fread fills it
  if (d.size && std::fread(d.bytes.get(), 1, d.size, f.get()) != d.size) throw LoadError("cannot read " + path);
  return d;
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

/// NaN and infinity have no place in a part (and NaN would break vertex welding).
inline bool finite3(const Vec3f& p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }

[[noreturn]] void not_finite(const std::string& where) {
  throw LoadError(where + ": coordinate is not a finite number");
}

bool starts_with_solid(std::string_view s) {
  std::size_t i = 0;
  while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
  return s.substr(i, 5) == "solid";
}

/// Merges STL corners at the same point into one vertex, in first-seen order. Open addressing
/// with linear probing over one flat array of vertex ids: no allocation per vertex and no
/// pointer chasing. Equality is float ==, so +0 and -0 weld; the hash adds 0.0f to map -0 to +0.
class Welder {
 public:
  Welder(Mesh& mesh, std::size_t expected_vertices) : mesh_(mesh) {
    mesh_.vertices.reserve(expected_vertices);
    resize(expected_vertices * 2);
  }

  uint32_t add(const Vec3f& p) {
    for (std::size_t i = hash(p) & mask_;; i = (i + 1) & mask_) {
      const uint32_t id = slots_[i];
      if (id == kEmpty) {
        const auto new_id = static_cast<uint32_t>(mesh_.vertices.size());
        slots_[i] = new_id;
        mesh_.vertices.push_back(p);
        if (2 * mesh_.vertices.size() > slots_.size()) resize(slots_.size() * 2);  // keep load <= 1/2
        return new_id;
      }
      const Vec3f& q = mesh_.vertices[id];
      if (q.x == p.x && q.y == p.y && q.z == p.z) return id;
    }
  }

 private:
  static constexpr uint32_t kEmpty = 0xffffffffu;

  static uint64_t hash(const Vec3f& p) {
    const float c[3] = {p.x + 0.0f, p.y + 0.0f, p.z + 0.0f};
    uint32_t b[3];
    std::memcpy(b, c, sizeof b);
    uint64_t h = (uint64_t(b[0]) << 32 | b[1]) * 0x9E3779B97F4A7C15ull ^ (uint64_t(b[2]) * 0xC2B2AE3D27D4EB4Full);
    h ^= h >> 31;
    h *= 0x94D049BB133111EBull;
    return h ^ (h >> 29);
  }

  void resize(std::size_t at_least) {
    std::size_t cap = 16;
    while (cap < at_least) cap <<= 1;
    slots_.assign(cap, kEmpty);
    mask_ = cap - 1;
    for (uint32_t id = 0; id < mesh_.vertices.size(); ++id) {
      std::size_t i = hash(mesh_.vertices[id]) & mask_;
      while (slots_[i] != kEmpty) i = (i + 1) & mask_;
      slots_[i] = id;
    }
  }

  Mesh& mesh_;
  std::vector<uint32_t> slots_;
  std::size_t mask_ = 0;
};

/// Whitespace-separated tokens and numbers over a buffer, without copying it.
class Cursor {
 public:
  explicit Cursor(std::string_view s) : p_(s.data()), end_(s.data() + s.size()) {}

  bool at_end() {
    skip_space();
    return p_ == end_;
  }
  std::string_view word() {
    skip_space();
    const char* b = p_;
    while (p_ < end_ && !is_space(*p_)) ++p_;
    return {b, static_cast<std::size_t>(p_ - b)};
  }
  void skip_line() {
    while (p_ < end_ && *p_ != '\n') ++p_;
  }
  template <class T>
  bool number(T& v) {
    skip_space();
    if (p_ < end_ && *p_ == '+') ++p_;  // from_chars does not take a leading '+'
    const auto r = std::from_chars(p_, end_, v);
    if (r.ec != std::errc{}) return false;
    p_ = r.ptr;
    return true;
  }

 private:
  static bool is_space(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f'; }
  void skip_space() {
    while (p_ < end_ && is_space(*p_)) ++p_;
  }
  const char* p_;
  const char* end_;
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
  m.triangles.reserve(n);
  Welder welder(m, n / 2 + 16);  // a closed mesh has about half as many vertices as triangles
  const char* rec = data.data() + 84;  // normal (12 bytes), 3 corners (36), attribute (2)
  for (uint64_t i = 0; i < n; ++i, rec += 50) {
    Triangle t;
    for (int k = 0; k < 3; ++k) {
      Vec3f p;
      std::memcpy(&p, rec + 12 + 12 * k, 12);  // little-endian floats, as on every supported host
      if (!finite3(p)) not_finite("binary STL triangle " + std::to_string(i + 1));
      t.v[k] = welder.add(p);
    }
    m.triangles.push_back(t);
  }
  return m;
}

Mesh parse_stl_ascii(std::string_view text) {
  Cursor in(text);
  Mesh m;
  Welder welder(m, text.size() / 500 + 16);  // ~250 bytes per facet, ~1 new vertex per 2 facets
  auto expect = [&](std::string_view w) {
    const std::string_view got = in.word();
    if (got != w) throw LoadError("ASCII STL: expected '" + std::string(w) + "', got '" + std::string(got) + "'");
  };
  auto number = [&] {
    float v;
    if (!in.number(v)) throw LoadError("ASCII STL: expected a number");
    return v;
  };
  while (!in.at_end()) {
    const std::string_view tok = in.word();
    if (tok == "solid" || tok == "endsolid") {
      in.skip_line();  // the rest of the line is the solid's name
      continue;
    }
    if (tok != "facet") throw LoadError("ASCII STL: unexpected '" + std::string(tok) + "'");
    expect("normal");
    number(), number(), number();
    expect("outer");
    expect("loop");
    Triangle t;
    for (int k = 0; k < 3; ++k) {
      expect("vertex");
      const float x = number(), y = number(), z = number();
      if (!finite3({x, y, z})) not_finite("ASCII STL facet " + std::to_string(m.triangles.size() + 1));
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
  Mesh m;
  std::vector<int64_t> face;
  std::size_t line_no = 0;
  auto fail = [&](const std::string& what) { throw LoadError("OBJ line " + std::to_string(line_no) + ": " + what); };
  const char* p = text.data();
  const char* const end = p + text.size();
  while (p < end) {
    const char* nl = static_cast<const char*>(std::memchr(p, '\n', static_cast<std::size_t>(end - p)));
    const char* line_end = nl ? nl : end;
    ++line_no;
    Cursor ls(std::string_view(p, static_cast<std::size_t>(line_end - p)));
    p = nl ? nl + 1 : end;

    const std::string_view tag = ls.word();
    if (tag.empty() || tag[0] == '#') continue;
    if (tag == "v") {
      double x = 0, y = 0, z = 0;
      if (!ls.number(x) || !ls.number(y) || !ls.number(z)) fail("vertex needs three coordinates");
      const Vec3f v = to_float({x, y, z});
      if (!finite3(v)) fail("coordinate is not a finite float");
      m.vertices.push_back(v);
    } else if (tag == "f") {
      face.clear();
      for (std::string_view tok = ls.word(); !tok.empty(); tok = ls.word()) {
        const std::string_view digits = tok.substr(0, tok.find('/'));  // v, v/vt, v//vn, v/vt/vn
        const char* b = digits.data();
        const char* e = b + digits.size();
        if (b < e && *b == '+') ++b;
        int64_t i = 0;
        const auto r = std::from_chars(b, e, i);
        if (r.ec != std::errc{} || r.ptr != e) fail("bad vertex index '" + std::string(tok) + "'");
        if (i < 0) i += static_cast<int64_t>(m.vertices.size()) + 1;  // relative to the last vertex
        if (i < 1 || i > int64_t(UINT32_MAX)) fail("vertex index out of range '" + std::string(tok) + "'");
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

Mesh load_stl(const std::string& path) { return parse_stl(read_file(path).view()); }
Mesh load_obj(const std::string& path) { return parse_obj(read_file(path).view()); }

Mesh load_mesh(const std::string& path) {
  const std::string ext = extension(path);
  if (ext == "stl") return load_stl(path);
  if (ext == "obj") return load_obj(path);
  throw LoadError("unsupported file type '." + ext + "' (expected .stl or .obj)");
}

void save_stl(const Mesh& mesh, const std::string& path, bool ascii) {
  std::ofstream out(path, std::ios::binary);
  if (!out) throw std::runtime_error("cannot write " + path);
  if (ascii) {
    std::string buf = "solid meshkit\n";
    char line[160];
    for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
      const auto [a, b, c] = mesh.corners(t);
      const Vec3 n = triangle_normal(a, b, c);
      buf.append(line, std::snprintf(line, sizeof line, "  facet normal %.9g %.9g %.9g\n    outer loop\n", n.x, n.y, n.z));
      for (const Vec3& p : {a, b, c}) {
        buf.append(line, std::snprintf(line, sizeof line, "      vertex %.9g %.9g %.9g\n", p.x, p.y, p.z));
      }
      buf += "    endloop\n  endfacet\n";
    }
    buf += "endsolid meshkit\n";
    out.write(buf.data(), static_cast<std::streamsize>(buf.size()));
    return;
  }
  char header[80] = {};
  std::snprintf(header, sizeof header, "meshkit binary STL");  // must not start with "solid"
  out.write(header, sizeof header);
  const uint32_t n = static_cast<uint32_t>(mesh.triangles.size());
  out.write(reinterpret_cast<const char*>(&n), 4);
  std::vector<char> buf(50 * mesh.triangles.size());
  for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
    const auto [a, b, c] = mesh.corners(t);
    const Vec3f normal = to_float(triangle_normal(a, b, c));
    char* rec = buf.data() + 50 * t;
    std::memcpy(rec, &normal, 12);
    for (int k = 0; k < 3; ++k) std::memcpy(rec + 12 + 12 * k, &mesh.vertices[mesh.triangles[t].v[k]], 12);
    rec[48] = rec[49] = 0;
  }
  out.write(buf.data(), static_cast<std::streamsize>(buf.size()));
}

void save_obj(const Mesh& mesh, const std::string& path) {
  std::ofstream out(path, std::ios::binary);
  if (!out) throw std::runtime_error("cannot write " + path);
  std::string buf;
  char line[128];
  for (const Vec3f& v : mesh.vertices) {
    // 9 significant digits round-trip a float exactly
    buf.append(line, std::snprintf(line, sizeof line, "v %.9g %.9g %.9g\n", v.x, v.y, v.z));
  }
  for (const Triangle& t : mesh.triangles) {
    buf.append(line, std::snprintf(line, sizeof line, "f %u %u %u\n", t.v[0] + 1, t.v[1] + 1, t.v[2] + 1));
  }
  out.write(buf.data(), static_cast<std::streamsize>(buf.size()));
}

void save_mesh(const Mesh& mesh, const std::string& path) {
  const std::string ext = extension(path);
  if (ext == "stl") return save_stl(mesh, path);
  if (ext == "obj") return save_obj(mesh, path);
  throw std::runtime_error("unsupported file type '." + ext + "' (expected .stl or .obj)");
}

}  // namespace meshkit
