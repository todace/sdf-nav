# sdf-nav

SDF-based simplified collision geometry with gravity-aware navigation and A* pathfinding.

Generates agent-aware collision meshes from arbitrary triangle meshes using Signed Distance Fields (Batty/Bridson) and Marching Cubes extraction. Supports wall-running, ceiling-walking, and distorted gravity via runtime-placed gravity boxes.

## Architecture

| File | Description |
|------|-------------|
| `sdf_math.h` | Header-only math: Vec3, AABB, Grid3f/3i, Mesh, Tri |
| `obj_loader.h/.cpp` | OBJ file load/save |
| `sdf_builder.h/.cpp` | SDF generation — Batty/Bridson fast-sweep with parity sign detection, OpenMP parallel |
| `mesh_builder.h/.cpp` | Marching Cubes iso-surface extraction with edge deduplication |
| `nav_graph.h/.cpp` | Gravity boxes, walkable face detection, adjacency graph, A* pathfinding |
| `main.cpp` | SDL2 + ImGui sample application with 3D viewer |
| `tests.cpp` | 19 deterministic tests (24 checks), no SDL/GL dependency |

## Pipeline

1. Load triangle mesh (OBJ)
2. Build Signed Distance Field at configurable grid resolution
3. Extract simplified collision via Marching Cubes at `iso = -agentRadius` (erodes narrow passages)
4. Place gravity boxes (AABB regions with custom gravity direction)
5. Mark walkable faces (face normal opposes local gravity, area threshold, slope check)
6. Build navigation graph from shared-edge adjacency of walkable faces
7. A* pathfinding with Euclidean heuristic

## Build

### Dependencies

```bash
# Libraries (tests need only a C++17 compiler)
sudo apt install libsdl2-dev libglu1-mesa-dev
```

### Compile

```bash
make tests          # Test suite (no SDL/GL needed)
make sdf_nav_demo   # Full sample app
make test           # Build + run tests
```

### Build flags

`-O2 -std=c++17 -march=native -fopenmp`

## Test Suite

24 checks across 5 categories:

- **A. SDF Quality** — icosphere distance accuracy, resolution scaling, sign correctness
- **B. Mesh Builder** — triangle reduction, non-degenerate output, bounds, agent erosion
- **C. Gravity & Walkability** — floor/slope/wall walking, gravity box override, multi-zone
- **D. Pathfinding** — corridor traversal, disconnected regions, path optimality, cross-zone paths
- **E. Agent Size** — small agent through narrow passage, large agent blocked, zero-radius edge case

```
$ ./tests
SDF Nav Demo — Test Suite
=========================
...
Results: 24 passed, 0 failed
```

## Sample Application

SDL2 + OpenGL + ImGui interactive demo:

- **3D viewer** — orbit (RMB), pan (MMB), zoom (scroll)
- **SDF controls** — grid resolution (8–64), agent radius, agent height, iso offset, max slope
- **Gravity boxes** — place at runtime with configurable axis/direction and box size
- **Pathfinding** — click to place start/end points, A* path visualized in yellow
- **Color coding** — green (Y-down walkable), blue (X-gravity), orange (Z-gravity), magenta (ceiling)

Includes sample meshes from [recastnavigation](https://github.com/recastnavigation/recastnavigation):
- `nav_test.obj` (1612 tris → ~24 tris at 0.6 radius)
- `dungeon.obj` (10133 tris → ~1360 tris)

## Using as a Library

The core libraries (`sdf_math.h`, `sdf_builder`, `mesh_builder`, `obj_loader`, `nav_graph`) have zero dependencies beyond the C++ standard library and optionally OpenMP. They can be dropped into any project:

```cpp
#include "sdf_math.h"
#include "obj_loader.h"
#include "sdf_builder.h"
#include "mesh_builder.h"
#include "nav_graph.h"

Mesh mesh;
loadOBJ("level.obj", mesh);

// Build SDF
float dx = mesh.bounds.maxDim() / 32;
Vec3 origin = mesh.bounds.mn - Vec3(3*dx, 3*dx, 3*dx);
int ni = ..., nj = ..., nk = ...;
Grid3f sdf;
buildSDF(mesh, origin, dx, ni, nj, nk, sdf);

// Extract collision mesh eroded by agent radius
Mesh collision;
marchingCubes(sdf, origin, dx, 32, 32, 32, -agentRadius, collision);

// Build nav graph with gravity
std::vector<GravityBox> gboxes = { ... };
NavGraph nav;
nav.build(collision, gboxes, agentRadius, agentHeight, maxSlopeDeg);

// Pathfind
int startFace = closestFace(collision, startPos);
int endFace = closestFace(collision, endPos);
auto path = nav.findPath(collision, startFace, endFace);
```

## License

MIT
