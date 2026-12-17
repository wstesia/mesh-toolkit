#pragma once

#include <cstdint>

#include "meshkit/mesh.h"

namespace meshkit {

/// Closed box with outward normals: 8 vertices, 12 triangles.
Mesh make_box(const Vec3& lo, const Vec3& hi);

/// Closed torus around the z axis (major radius R, tube radius r) with nu * nv quads,
/// i.e. 2 * nu * nv triangles. Used for tests and for the 2M-triangle benchmark model.
Mesh make_torus(double R, double r, uint32_t nu, uint32_t nv);

}  // namespace meshkit
