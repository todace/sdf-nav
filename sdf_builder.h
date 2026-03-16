#pragma once
// ============================================================================
// sdf_builder.h — SDF construction (Batty/Bridson fast-sweep + parity sign)
// ============================================================================
#include "sdf_math.h"

void buildSDF(const Mesh& mesh, const Vec3& origin, float dx, int ni, int nj, int nk,
              Grid3f& phi, int sweepPasses = 2);
