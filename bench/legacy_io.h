#pragma once

#include <string>
#include <string_view>

#include "meshkit/mesh.h"

/// First-version loaders (iostreams + std::map welding), kept as the benchmark baseline.
namespace meshkit::legacy {
Mesh parse_stl(std::string_view bytes);
Mesh parse_obj(std::string_view text);
Mesh load_mesh(const std::string& path);
}  // namespace meshkit::legacy
