#pragma once

#include <stdexcept>
#include <string>
#include <string_view>

#include "meshkit/mesh.h"

namespace meshkit {

/// Thrown for unreadable or malformed files; the message says what and where.
class LoadError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/// Loads .stl (binary or ASCII) or .obj, chosen by file extension.
Mesh load_mesh(const std::string& path);
Mesh load_stl(const std::string& path);
Mesh load_obj(const std::string& path);

/// Parsers working on file contents in memory (used by the loaders and the tests).
/// STL triangle soups are welded: corners with bit-identical coordinates become one vertex.
Mesh parse_stl(std::string_view bytes);
/// OBJ: v and f records (f accepts v, v/vt, v//vn, v/vt/vn and negative relative indices);
/// polygons are fan-triangulated; everything else (vt, vn, groups, materials) is ignored.
Mesh parse_obj(std::string_view text);

/// Writes by extension: .stl as binary STL (ASCII with save_stl(..., true)), .obj as OBJ.
void save_mesh(const Mesh& mesh, const std::string& path);
void save_stl(const Mesh& mesh, const std::string& path, bool ascii = false);
void save_obj(const Mesh& mesh, const std::string& path);

}  // namespace meshkit
