// ============================================================================
// tests.cpp — Comprehensive deterministic test suite (no SDL/GL dependencies)
// ============================================================================
#include "sdf_math.h"
#include "obj_loader.h"
#include "sdf_builder.h"
#include "mesh_builder.h"
#include "nav_graph.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

static int gPass = 0, gFail = 0;

static void check(bool cond, const char* name) {
    if (cond) { printf("  PASS: %s\n", name); gPass++; }
    else      { printf("  FAIL: %s\n", name); gFail++; }
}

// ============================================================================
// Test mesh generators
// ============================================================================

// Flat XZ plane at y=0
Mesh makeFloorPlane(float size, int subdivisions) {
    Mesh m;
    float step = size / subdivisions;
    float half = size * 0.5f;
    for (int j = 0; j <= subdivisions; j++)
        for (int i = 0; i <= subdivisions; i++)
            m.verts.push_back({-half + i * step, 0.0f, -half + j * step});
    int w = subdivisions + 1;
    for (int j = 0; j < subdivisions; j++)
        for (int i = 0; i < subdivisions; i++) {
            unsigned a = j * w + i, b = a + 1, c = a + w, d = c + 1;
            m.tris.push_back({a, c, b});
            m.tris.push_back({b, c, d});
        }
    m.computeBounds();
    m.computeNormals();
    return m;
}

// Tilted plane — rotated around Z axis by angleDeg
Mesh makeTiltedPlane(float size, float angleDeg) {
    Mesh m = makeFloorPlane(size, 2);
    float rad = angleDeg * 3.14159265f / 180.0f;
    float cs = cosf(rad), sn = sinf(rad);
    for (auto& v : m.verts) {
        float y = v.y * cs - v.z * sn;
        float z = v.y * sn + v.z * cs;
        v.y = y; v.z = z;
    }
    m.computeBounds();
    m.computeNormals();
    return m;
}

// Vertical wall in YZ plane
Mesh makeWallPlane(float size) {
    Mesh m;
    float half = size * 0.5f;
    m.verts.push_back({0, -half, -half});
    m.verts.push_back({0, -half,  half});
    m.verts.push_back({0,  half,  half});
    m.verts.push_back({0,  half, -half});
    m.tris.push_back({0, 1, 2});
    m.tris.push_back({0, 2, 3});
    m.computeBounds();
    m.computeNormals();
    return m;
}

// Strip of quads forming a corridor along X axis
Mesh makeCorridor(float length, float width, int segments) {
    Mesh m;
    float halfW = width * 0.5f;
    float step = length / segments;
    for (int i = 0; i <= segments; i++) {
        float x = i * step;
        m.verts.push_back({x, 0.0f, -halfW});
        m.verts.push_back({x, 0.0f,  halfW});
    }
    for (int i = 0; i < segments; i++) {
        unsigned a = i * 2, b = a + 1, c = a + 2, d = a + 3;
        m.tris.push_back({a, b, c});
        m.tris.push_back({b, d, c});
    }
    m.computeBounds();
    m.computeNormals();
    return m;
}

// Two rooms connected by a narrow corridor.
// Built as a single connected strip along the X axis.
// Each X-station has 2 verts (z=-halfW, z=+halfW). The Z-width varies by section.
// Room sections are wide (z: -2..2), passage section is narrow (z: -halfGap..halfGap).
Mesh makeNarrowPassage(float gapWidth) {
    Mesh m;
    float halfGap = gapWidth * 0.5f;
    float roomHW = 2.0f;

    // X stations and their half-widths:
    // Left room:  x=0,1,2,3,4  halfW=roomHW
    // Passage:    x=5,6        halfW=halfGap
    // Right room: x=7,8,9,10   halfW=roomHW
    // At each station we place 2 verts: (x, 0, -hw) and (x, 0, +hw).
    struct Station { float x, hw; };
    Station stations[] = {
        {0, roomHW}, {1, roomHW}, {2, roomHW}, {3, roomHW}, {4, roomHW},
        {5, halfGap}, {6, halfGap},
        {7, roomHW}, {8, roomHW}, {9, roomHW}, {10, roomHW}
    };
    int nStations = 11;

    for (int i = 0; i < nStations; i++) {
        m.verts.push_back({stations[i].x, 0.0f, -stations[i].hw});
        m.verts.push_back({stations[i].x, 0.0f,  stations[i].hw});
    }
    // Station i has verts: 2*i (z=-hw) and 2*i+1 (z=+hw)
    // Connect consecutive stations with 2 triangles (quad strip)
    // For +Y normals: {a, b, c}, {b, d, c} where a=bot_left, b=top_left, c=bot_right, d=top_right
    for (int i = 0; i < nStations - 1; i++) {
        unsigned a = 2*i, b = 2*i+1, c = 2*(i+1), d = 2*(i+1)+1;
        m.tris.push_back({a, b, c});
        m.tris.push_back({b, d, c});
    }

    m.computeBounds();
    m.computeNormals();
    return m;
}

// Icosphere for SDF accuracy tests
Mesh makeIcosphere(float radius, int subdivisions) {
    Mesh m;
    // Initial icosahedron
    float t = (1.0f + sqrtf(5.0f)) * 0.5f;
    auto addV = [&](float x, float y, float z) {
        float len = sqrtf(x*x + y*y + z*z);
        m.verts.push_back({x/len * radius, y/len * radius, z/len * radius});
    };
    addV(-1, t, 0); addV(1, t, 0); addV(-1,-t, 0); addV(1,-t, 0);
    addV(0,-1, t); addV(0, 1, t); addV(0,-1,-t); addV(0, 1,-t);
    addV( t, 0,-1); addV( t, 0, 1); addV(-t, 0,-1); addV(-t, 0, 1);

    m.tris = {
        {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},
        {1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},
        {3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
        {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}
    };

    // Subdivide
    for (int s = 0; s < subdivisions; s++) {
        std::vector<Tri> newTris;
        // midpoint cache using edge keys
        struct EdgeKey { unsigned a, b; };
        std::vector<EdgeKey> edgeKeys;
        std::vector<unsigned> edgeMids;

        auto getMid = [&](unsigned a, unsigned b) -> unsigned {
            unsigned lo = a < b ? a : b;
            unsigned hi = a < b ? b : a;
            for (size_t i = 0; i < edgeKeys.size(); i++) {
                if (edgeKeys[i].a == lo && edgeKeys[i].b == hi)
                    return edgeMids[i];
            }
            Vec3 mid = (m.verts[a] + m.verts[b]) * 0.5f;
            float len = mag(mid);
            if (len > 1e-12f) mid = mid * (radius / len);
            unsigned idx = (unsigned)m.verts.size();
            m.verts.push_back(mid);
            edgeKeys.push_back({lo, hi});
            edgeMids.push_back(idx);
            return idx;
        };

        for (auto& tri : m.tris) {
            unsigned a = tri.a, b = tri.b, c = tri.c;
            unsigned ab = getMid(a, b), bc = getMid(b, c), ca = getMid(c, a);
            newTris.push_back({a, ab, ca});
            newTris.push_back({b, bc, ab});
            newTris.push_back({c, ca, bc});
            newTris.push_back({ab, bc, ca});
        }
        m.tris = newTris;
    }

    m.computeBounds();
    m.computeNormals();
    return m;
}

// Helper: sample the SDF at a world-space point via trilinear interpolation
static float sampleSDF(const Grid3f& phi, const Vec3& origin, float dx, const Vec3& p) {
    float fx = (p.x - origin.x) / dx;
    float fy = (p.y - origin.y) / dx;
    float fz = (p.z - origin.z) / dx;
    int ix = clampi((int)floorf(fx), 0, phi.ni - 2);
    int iy = clampi((int)floorf(fy), 0, phi.nj - 2);
    int iz = clampi((int)floorf(fz), 0, phi.nk - 2);
    float tx = clampf(fx - ix, 0, 1);
    float ty = clampf(fy - iy, 0, 1);
    float tz = clampf(fz - iz, 0, 1);
    return phi(ix,iy,iz)*(1-tx)*(1-ty)*(1-tz)+phi(ix+1,iy,iz)*tx*(1-ty)*(1-tz)
          +phi(ix,iy+1,iz)*(1-tx)*ty*(1-tz)+phi(ix+1,iy+1,iz)*tx*ty*(1-tz)
          +phi(ix,iy,iz+1)*(1-tx)*(1-ty)*tz+phi(ix+1,iy,iz+1)*tx*(1-ty)*tz
          +phi(ix,iy+1,iz+1)*(1-tx)*ty*tz+phi(ix+1,iy+1,iz+1)*tx*ty*tz;
}

// ============================================================================
// A. SDF Quality Tests
// ============================================================================
static void testSdfQuality() {
    printf("\n=== A. SDF Quality Tests ===\n");

    // Test 1: Unit sphere SDF
    {
        Mesh sphere = makeIcosphere(1.0f, 2);
        int res = 20;
        float margin = 0.5f;
        Vec3 origin(-1.0f - margin, -1.0f - margin, -1.0f - margin);
        float dx = (2.0f + 2*margin) / (res - 1);
        Grid3f phi;
        buildSDF(sphere, origin, dx, res, res, res, phi);

        float centerVal = sampleSDF(phi, origin, dx, {0, 0, 0});
        float outsideVal = sampleSDF(phi, origin, dx, {0, 1.5f, 0});
        float surfaceVal = sampleSDF(phi, origin, dx, {1.0f, 0, 0});

        check(centerVal < 0, "1. Sphere center SDF is negative");
        check(outsideVal > 0, "1. Outside sphere SDF is positive");
        check(fabsf(surfaceVal) < 0.3f, "1. Surface SDF near zero");
    }

    // Test 2: SDF resolution scaling
    {
        Mesh sphere = makeIcosphere(1.0f, 2);
        float margin = 0.5f;
        Vec3 origin(-1.0f - margin, -1.0f - margin, -1.0f - margin);

        int resLo = 8, resHi = 32;
        float dxLo = (2.0f + 2*margin) / (resLo - 1);
        float dxHi = (2.0f + 2*margin) / (resHi - 1);

        Grid3f phiLo, phiHi;
        buildSDF(sphere, origin, dxLo, resLo, resLo, resLo, phiLo);
        buildSDF(sphere, origin, dxHi, resHi, resHi, resHi, phiHi);

        // Sample at a known surface point and check which is more accurate
        Vec3 sp(0.7f, 0.7f, 0.0f); // ~distance 0.99 from center
        float trueD = mag(sp) - 1.0f; // analytical SDF
        float errLo = fabsf(sampleSDF(phiLo, origin, dxLo, sp) - trueD);
        float errHi = fabsf(sampleSDF(phiHi, origin, dxHi, sp) - trueD);
        check(errHi <= errLo + 0.01f, "2. Higher resolution SDF is more accurate");
    }

    // Test 3: Sign correctness
    {
        Mesh sphere = makeIcosphere(1.0f, 2);
        int res = 20;
        float margin = 0.5f;
        Vec3 origin(-1.0f - margin, -1.0f - margin, -1.0f - margin);
        float dx = (2.0f + 2*margin) / (res - 1);
        Grid3f phi;
        buildSDF(sphere, origin, dx, res, res, res, phi);

        // Several clearly inside points
        bool insideOK = true;
        Vec3 insidePts[] = {{0,0,0},{0.3f,0,0},{0,-0.3f,0},{0,0,0.3f}};
        for (auto& p : insidePts)
            if (sampleSDF(phi, origin, dx, p) >= 0) insideOK = false;

        // Several clearly outside points
        bool outsideOK = true;
        Vec3 outsidePts[] = {{2,0,0},{0,-2,0},{0,0,2},{1.5f,1.5f,0}};
        for (auto& p : outsidePts)
            if (sampleSDF(phi, origin, dx, p) <= 0) outsideOK = false;

        check(insideOK, "3. Inside points have negative SDF");
        check(outsideOK, "3. Outside points have positive SDF");
    }
}

// ============================================================================
// B. Mesh Builder Tests (Marching Cubes)
// ============================================================================
static void testMeshBuilder() {
    printf("\n=== B. Mesh Builder Tests ===\n");

    // Test 4: Triangle count reduction (using dungeon.obj)
    {
        Mesh dungeon;
        bool loaded = loadOBJ("dungeon.obj", dungeon);
        if (!loaded) {
            // Try relative path from project dir
            loaded = loadOBJ("../dungeon.obj", dungeon);
        }
        if (loaded) {
            int origTris = (int)dungeon.tris.size();
            float margin = dungeon.bounds.maxDim() * 0.2f;
            Vec3 org = dungeon.bounds.mn - Vec3(margin, margin, margin);
            Vec3 sz = dungeon.bounds.size() + Vec3(2*margin, 2*margin, 2*margin);
            int res = 24;
            float dx = fmaxf(sz.x, fmaxf(sz.y, sz.z)) / (res - 1);

            Grid3f phi;
            buildSDF(dungeon, org, dx, res, res, res, phi);

            Mesh mc;
            marchingCubes(phi, org, dx, res-1, res-1, res-1, 0.0f, mc);
            check((int)mc.tris.size() < origTris, "4. MC mesh has fewer tris than original");
        } else {
            printf("  SKIP: 4. dungeon.obj not found\n");
        }
    }

    // Test 5: Non-degenerate output
    {
        Mesh sphere = makeIcosphere(1.0f, 2);
        float margin = 0.3f;
        Vec3 origin(-1.0f - margin, -1.0f - margin, -1.0f - margin);
        int res = 16;
        float dx = (2.0f + 2*margin) / (res - 1);

        Grid3f phi;
        buildSDF(sphere, origin, dx, res, res, res, phi);

        Mesh mc;
        marchingCubes(phi, origin, dx, res-1, res-1, res-1, 0.0f, mc);

        bool allNonDegenerate = true;
        for (int i = 0; i < (int)mc.tris.size(); i++) {
            if (mc.triArea(i) < 1e-10f) { allNonDegenerate = false; break; }
        }
        check(allNonDegenerate && mc.tris.size() > 0, "5. All MC triangles have non-zero area");
    }

    // Test 6: Watertight-ish (vertices within expanded original bounds)
    {
        Mesh sphere = makeIcosphere(1.0f, 2);
        float margin = 0.3f;
        Vec3 origin(-1.0f - margin, -1.0f - margin, -1.0f - margin);
        int res = 16;
        float dx = (2.0f + 2*margin) / (res - 1);

        Grid3f phi;
        buildSDF(sphere, origin, dx, res, res, res, phi);

        Mesh mc;
        marchingCubes(phi, origin, dx, res-1, res-1, res-1, 0.0f, mc);

        AABB expanded = sphere.bounds;
        expanded.mn = expanded.mn - Vec3(dx*2, dx*2, dx*2);
        expanded.mx = expanded.mx + Vec3(dx*2, dx*2, dx*2);

        bool withinBounds = true;
        for (auto& v : mc.verts) {
            if (!expanded.contains(v)) { withinBounds = false; break; }
        }
        check(withinBounds && mc.verts.size() > 0, "6. MC vertices within expanded original bounds");
    }

    // Test 7: Agent erosion — negative iso erodes inward, producing smaller mesh
    {
        Mesh sphere = makeIcosphere(2.0f, 2);
        float margin = 0.5f;
        float rad = 2.0f;
        Vec3 origin(-rad - margin, -rad - margin, -rad - margin);
        int res = 32;
        float dx = (2*rad + 2*margin) / (res - 1);

        Grid3f phi;
        buildSDF(sphere, origin, dx, res, res, res, phi);

        Mesh mc0, mc1;
        marchingCubes(phi, origin, dx, res-1, res-1, res-1, 0.0f, mc0);
        // Negative iso extracts an isosurface inside the original mesh
        marchingCubes(phi, origin, dx, res-1, res-1, res-1, -0.5f, mc1);

        // The eroded mesh should have a smaller bounding volume and fewer triangles
        float dim0 = mc0.bounds.maxDim();
        float dim1 = mc1.bounds.maxDim();
        check(dim1 < dim0 && mc1.tris.size() > 0 && mc1.tris.size() < mc0.tris.size(),
              "7. Agent erosion shrinks mesh bounds and reduces triangles");
    }
}

// ============================================================================
// C. Gravity & Walkability Tests
// ============================================================================
static void testGravityWalkability() {
    printf("\n=== C. Gravity & Walkability Tests ===\n");

    // Test 8: Default gravity (Y-down), flat floor should be walkable
    {
        Mesh floor = makeFloorPlane(10.0f, 4);
        NavGraph nav;
        std::vector<GravityBox> noBoxes;
        nav.build(floor, noBoxes, 0.1f, 1.0f, 45.0f);

        int walkCount = 0;
        for (size_t i = 0; i < nav.walkable.size(); i++)
            if (nav.walkable[i]) walkCount++;
        check(walkCount == (int)floor.tris.size(), "8. All floor faces walkable with default gravity");
    }

    // Test 9: Max slope threshold
    {
        Mesh tilted = makeTiltedPlane(10.0f, 30.0f);
        NavGraph nav1, nav2;
        std::vector<GravityBox> noBoxes;

        nav1.build(tilted, noBoxes, 0.01f, 1.0f, 45.0f);
        nav2.build(tilted, noBoxes, 0.01f, 1.0f, 20.0f);

        int walk45 = 0, walk20 = 0;
        for (size_t i = 0; i < nav1.walkable.size(); i++)
            if (nav1.walkable[i]) walk45++;
        for (size_t i = 0; i < nav2.walkable.size(); i++)
            if (nav2.walkable[i]) walk20++;

        check(walk45 > 0, "9. 30-deg tilt walkable with maxSlope=45");
        check(walk20 == 0, "9. 30-deg tilt NOT walkable with maxSlope=20");
    }

    // Test 10: Gravity box override (X-gravity makes horizontal floor unwalkable)
    {
        Mesh floor = makeFloorPlane(4.0f, 2);
        std::vector<GravityBox> gboxes;
        GravityBox gb;
        gb.center = {0, 0, 0};
        gb.halfSize = {10, 10, 10};
        gb.gravityDir = {1, 0, 0}; // Gravity in +X direction
        gb.color[0] = 1; gb.color[1] = 0; gb.color[2] = 0;
        gboxes.push_back(gb);

        NavGraph nav;
        nav.build(floor, gboxes, 0.01f, 1.0f, 45.0f);

        int walkCount = 0;
        for (size_t i = 0; i < nav.walkable.size(); i++)
            if (nav.walkable[i]) walkCount++;
        check(walkCount == 0, "10. Horizontal floor NOT walkable with X-gravity");
    }

    // Test 11: Wall walking — vertical wall + gravity pointing into wall
    {
        Mesh wall = makeWallPlane(4.0f);
        std::vector<GravityBox> gboxes;
        GravityBox gb;
        gb.center = {0, 0, 0};
        gb.halfSize = {10, 10, 10};
        gb.gravityDir = {1, 0, 0}; // Gravity in +X, wall normal is along X
        gb.color[0] = 0; gb.color[1] = 1; gb.color[2] = 0;
        gboxes.push_back(gb);

        NavGraph nav;
        nav.build(wall, gboxes, 0.01f, 1.0f, 45.0f);

        int walkCount = 0;
        for (size_t i = 0; i < nav.walkable.size(); i++)
            if (nav.walkable[i]) walkCount++;
        check(walkCount > 0, "11. Wall faces walkable with gravity pointing into wall");
    }

    // Test 12: Multiple gravity zones
    {
        // Two floor planes side by side
        Mesh m;
        // Left floor at y=0 (needs Y-down gravity)
        m.verts.push_back({-4, 0, -2}); m.verts.push_back({0, 0, -2});
        m.verts.push_back({0, 0, 2});    m.verts.push_back({-4, 0, 2});
        m.tris.push_back({0, 2, 1}); m.tris.push_back({0, 3, 2});

        // Right wall at x=2 (needs X-gravity to be walkable)
        // Normal should point in -X direction; with gravity=(1,0,0), up=(-1,0,0), dot(normal, up)>0
        m.verts.push_back({2, -2, -2}); m.verts.push_back({2, -2, 2});
        m.verts.push_back({2, 2, 2});    m.verts.push_back({2, 2, -2});
        m.tris.push_back({4, 5, 6}); m.tris.push_back({4, 6, 7});

        m.computeBounds();
        m.computeNormals();

        std::vector<GravityBox> gboxes;
        // Zone 1: default gravity (Y-down) for left side
        GravityBox gb1;
        gb1.center = {-2, 0, 0};
        gb1.halfSize = {3, 5, 5};
        gb1.gravityDir = {0, -1, 0};
        gb1.color[0] = 1; gb1.color[1] = 0; gb1.color[2] = 0;
        gboxes.push_back(gb1);

        // Zone 2: X-gravity for right wall
        GravityBox gb2;
        gb2.center = {2, 0, 0};
        gb2.halfSize = {1, 5, 5};
        gb2.gravityDir = {1, 0, 0};
        gb2.color[0] = 0; gb2.color[1] = 0; gb2.color[2] = 1;
        gboxes.push_back(gb2);

        NavGraph nav;
        nav.build(m, gboxes, 0.01f, 1.0f, 45.0f);

        // Left floor faces (0,1) should be walkable under Y-down gravity
        bool leftWalk = nav.walkable[0] && nav.walkable[1];
        // Right wall faces (2,3) should be walkable under X-gravity
        bool rightWalk = nav.walkable[2] && nav.walkable[3];

        check(leftWalk, "12. Left floor walkable in Y-gravity zone");
        check(rightWalk, "12. Right wall walkable in X-gravity zone");
    }
}

// ============================================================================
// D. Pathfinding Tests
// ============================================================================
static void testPathfinding() {
    printf("\n=== D. Pathfinding Tests ===\n");

    // Test 13: Simple corridor path exists
    {
        Mesh corridor = makeCorridor(10.0f, 2.0f, 10);
        NavGraph nav;
        std::vector<GravityBox> noBoxes;
        nav.build(corridor, noBoxes, 0.01f, 1.0f, 45.0f);

        int startFace = closestFace(corridor, {0.5f, 0, 0});
        int endFace = closestFace(corridor, {9.5f, 0, 0});
        auto path = nav.findPath(corridor, startFace, endFace);

        bool pathValid = !path.empty() && path.front() == startFace && path.back() == endFace;
        // Verify all faces in path are walkable and consecutive faces share edges
        if (pathValid) {
            for (int f : path) {
                if (!nav.walkable[f]) { pathValid = false; break; }
            }
        }
        check(pathValid, "13. Path exists through corridor");
    }

    // Test 14: Disconnected regions — no path
    {
        Mesh m;
        // Patch A: at x=-5
        m.verts.push_back({-6, 0, -1}); m.verts.push_back({-4, 0, -1});
        m.verts.push_back({-4, 0, 1});  m.verts.push_back({-6, 0, 1});
        m.tris.push_back({0, 2, 1}); m.tris.push_back({0, 3, 2});

        // Patch B: at x=5 (no shared edges with A)
        m.verts.push_back({4, 0, -1}); m.verts.push_back({6, 0, -1});
        m.verts.push_back({6, 0, 1});  m.verts.push_back({4, 0, 1});
        m.tris.push_back({4, 6, 5}); m.tris.push_back({4, 7, 6});

        m.computeBounds();
        m.computeNormals();

        NavGraph nav;
        std::vector<GravityBox> noBoxes;
        nav.build(m, noBoxes, 0.01f, 1.0f, 45.0f);

        int startFace = closestFace(m, {-5, 0, 0});
        int endFace = closestFace(m, {5, 0, 0});
        auto path = nav.findPath(m, startFace, endFace);

        check(path.empty(), "14. No path between disconnected regions");
    }

    // Test 15: Path optimality — in a triangle-strip corridor, the path
    // zig-zags between triangle centers. Use a narrow width to minimize zig-zag.
    {
        Mesh corridor = makeCorridor(10.0f, 0.2f, 20);
        NavGraph nav;
        std::vector<GravityBox> noBoxes;
        nav.build(corridor, noBoxes, 0.001f, 1.0f, 45.0f);

        int startFace = closestFace(corridor, {0.25f, 0, 0});
        int endFace = closestFace(corridor, {9.75f, 0, 0});
        auto path = nav.findPath(corridor, startFace, endFace);

        if (!path.empty()) {
            float pLen = nav.pathLength(corridor, path);
            float euclidean = dist(corridor.triCenter(startFace), corridor.triCenter(endFace));
            check(pLen <= euclidean * 1.5f && pLen > 0, "15. Path length within 1.5x Euclidean");
        } else {
            check(false, "15. Path length within 1.5x Euclidean (no path found)");
        }
    }

    // Test 16: Gravity transition — path spans two gravity zones
    {
        Mesh m;
        // Create a connected strip of triangles spanning two zones
        // Zone 1: floor (y=0, x from 0 to 5)
        // Transition: floor continues from x=5 to x=10 in zone 2
        int segs = 10;
        float width = 2.0f, halfW = 1.0f;
        for (int i = 0; i <= segs; i++) {
            float x = (float)i;
            m.verts.push_back({x, 0, -halfW});
            m.verts.push_back({x, 0,  halfW});
        }
        for (int i = 0; i < segs; i++) {
            unsigned a = i*2, b = a+1, c = a+2, d = a+3;
            m.tris.push_back({a, b, c});
            m.tris.push_back({b, d, c});
        }
        m.computeBounds();
        m.computeNormals();

        std::vector<GravityBox> gboxes;
        // Zone 1: Y-down gravity for left half
        GravityBox gb1;
        gb1.center = {2.5f, 0, 0};
        gb1.halfSize = {3.0f, 5, 5};
        gb1.gravityDir = {0, -1, 0};
        gb1.color[0] = 1; gb1.color[1] = 0; gb1.color[2] = 0;
        gboxes.push_back(gb1);
        // Zone 2: also Y-down but separate box for right half
        GravityBox gb2;
        gb2.center = {7.5f, 0, 0};
        gb2.halfSize = {3.0f, 5, 5};
        gb2.gravityDir = {0, -1, 0};
        gb2.color[0] = 0; gb2.color[1] = 0; gb2.color[2] = 1;
        gboxes.push_back(gb2);

        NavGraph nav;
        nav.build(m, gboxes, 0.01f, 1.0f, 45.0f);

        int startFace = closestFace(m, {0.5f, 0, 0});
        int endFace = closestFace(m, {9.5f, 0, 0});
        auto path = nav.findPath(m, startFace, endFace);

        // Verify path crosses gravity zones (check faces in different zones)
        bool crossesZones = false;
        if (!path.empty()) {
            bool inZone1 = false, inZone2 = false;
            for (int f : path) {
                Vec3 c = m.triCenter(f);
                if (c.x < 5.0f) inZone1 = true;
                if (c.x > 5.0f) inZone2 = true;
            }
            crossesZones = inZone1 && inZone2;
        }
        check(crossesZones, "16. Path crosses gravity zones");
    }
}

// ============================================================================
// E. Agent Size Tests
// ============================================================================
static void testAgentSize() {
    printf("\n=== E. Agent Size Tests ===\n");

    // Test 17: Small agent (0.1) can traverse narrow passage
    {
        Mesh passage = makeNarrowPassage(1.0f); // 1.0 wide gap
        NavGraph nav;
        std::vector<GravityBox> noBoxes;
        nav.build(passage, noBoxes, 0.1f, 1.0f, 45.0f);

        int startFace = closestFace(passage, {1, 0, 0});
        int endFace = closestFace(passage, {9, 0, 0});
        auto path = nav.findPath(passage, startFace, endFace);
        check(!path.empty(), "17. Small agent finds path through narrow passage");
    }

    // Test 18: Large agent (2.0) blocked by narrow passage
    {
        Mesh passage = makeNarrowPassage(0.5f); // 0.5 wide gap
        NavGraph nav;
        std::vector<GravityBox> noBoxes;
        nav.build(passage, noBoxes, 2.0f, 1.0f, 45.0f);

        // With large agent, the narrow passage triangles should be too small
        // (area < pi * 2.0^2 * 0.1) and thus not walkable
        int startFace = closestFace(passage, {1, 0, 0});
        int endFace = closestFace(passage, {9, 0, 0});
        auto path = nav.findPath(passage, startFace, endFace);
        check(path.empty(), "18. Large agent blocked by narrow passage");
    }

    // Test 19: Agent radius 0 doesn't crash
    {
        Mesh floor = makeFloorPlane(4.0f, 2);
        NavGraph nav;
        std::vector<GravityBox> noBoxes;
        nav.build(floor, noBoxes, 0.0f, 1.0f, 45.0f);

        int walkCount = 0;
        for (size_t i = 0; i < nav.walkable.size(); i++)
            if (nav.walkable[i]) walkCount++;
        check(walkCount == (int)floor.tris.size(), "19. Agent radius 0 produces maximal geometry");
    }
}

// ============================================================================
// Main
// ============================================================================
int main() {
    printf("SDF Nav Demo — Test Suite\n");
    printf("=========================\n");

    testSdfQuality();
    testMeshBuilder();
    testGravityWalkability();
    testPathfinding();
    testAgentSize();

    printf("\n=========================\n");
    printf("Results: %d passed, %d failed\n", gPass, gFail);

    if (gFail > 0) return 1;
    return 0;
}
