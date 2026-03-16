#pragma once
// ============================================================================
// nav_graph.h — Navigation structures (walkable faces, A*, ray picking)
// ============================================================================
#include "sdf_math.h"
#include <vector>

struct GravityBox {
    Vec3 center;
    Vec3 halfSize;
    Vec3 gravityDir;
    float color[3];
};

struct NavGraph {
    std::vector<bool> walkable;
    std::vector<Vec3> gravityAt;
    std::vector<std::vector<int>> adj;

    void build(const Mesh& collision, const std::vector<GravityBox>& gboxes,
               float agentRadius, float agentHeight, float maxSlope);

    std::vector<int> findPath(const Mesh& mesh, int startFace, int goalFace) const;

    float pathLength(const Mesh& mesh, const std::vector<int>& path) const;
};

int closestFace(const Mesh& m, const Vec3& p);
int pickFace(const Mesh& m, const Vec3& ro, const Vec3& rd);
bool rayTriIntersect(const Vec3& ro, const Vec3& rd, const Vec3& v0, const Vec3& v1, const Vec3& v2, float& t);
