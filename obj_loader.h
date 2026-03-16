#pragma once
// ============================================================================
// obj_loader.h — OBJ file I/O
// ============================================================================
#include "sdf_math.h"

bool loadOBJ(const char* path, Mesh& m);
bool saveOBJ(const char* path, const Mesh& m);
