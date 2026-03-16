#pragma once
// ============================================================================
// mesh_builder.h — Marching Cubes mesh extraction
// ============================================================================
#include "sdf_math.h"

void marchingCubes(const Grid3f& sdf, const Vec3& origin, float sdx,
                   int mnx, int mny, int mnz, float iso, Mesh& out);
