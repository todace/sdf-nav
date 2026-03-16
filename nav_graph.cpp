// ============================================================================
// nav_graph.cpp — Navigation structures (walkable faces, A*, ray picking)
// ============================================================================
#include "nav_graph.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <utility>

void NavGraph::build(const Mesh& collision, const std::vector<GravityBox>& gboxes,
                     float agentRadius, float agentHeight, float maxSlope) {
    int nf = (int)collision.tris.size();
    walkable.assign(nf, false);
    gravityAt.resize(nf);

    Vec3 defaultGrav(0, -1, 0);

    for (int i = 0; i < nf; i++) {
        Vec3 c = collision.triCenter(i);
        Vec3 grav = defaultGrav;
        for (auto& gb : gboxes) {
            Vec3 d = c - gb.center;
            if (fabsf(d.x) <= gb.halfSize.x &&
                fabsf(d.y) <= gb.halfSize.y &&
                fabsf(d.z) <= gb.halfSize.z) {
                grav = gb.gravityDir;
                break;
            }
        }
        gravityAt[i] = grav;

        Vec3 up = grav * -1.0f;
        float d = dot(collision.tri_normals[i], up);
        float cosSlope = cosf(maxSlope * 3.14159f / 180.0f);

        float area = collision.triArea(i);
        float minArea = 3.14159f * agentRadius * agentRadius * 0.1f;

        walkable[i] = (d >= cosSlope) && (area >= minArea);
    }

    // Sort-based adjacency: collect (edgeKey, faceIdx) pairs, sort, scan
    struct EdgeFace {
        uint64_t key;
        int face;
    };
    std::vector<EdgeFace> edgeFaces;
    edgeFaces.reserve(nf * 3);

    auto edgeKey = [](unsigned a, unsigned b) -> uint64_t {
        if (a > b) std::swap(a, b);
        return ((uint64_t)a << 32) | b;
    };

    for (int i = 0; i < nf; i++) {
        auto& t = collision.tris[i];
        unsigned verts[3] = {t.a, t.b, t.c};
        for (int e = 0; e < 3; e++) {
            edgeFaces.push_back({edgeKey(verts[e], verts[(e + 1) % 3]), i});
        }
    }

    std::sort(edgeFaces.begin(), edgeFaces.end(), [](const EdgeFace& a, const EdgeFace& b){
        return a.key < b.key;
    });

    adj.assign(nf, {});
    // Scan sorted array for adjacent faces sharing edges
    size_t idx = 0;
    while (idx < edgeFaces.size()) {
        size_t start = idx;
        while (idx < edgeFaces.size() && edgeFaces[idx].key == edgeFaces[start].key) idx++;
        // All entries [start..idx) share the same edge
        for (size_t i = start; i < idx; i++) {
            for (size_t j = i + 1; j < idx; j++) {
                int fi = edgeFaces[i].face, fj = edgeFaces[j].face;
                if (walkable[fi] && walkable[fj]) {
                    adj[fi].push_back(fj);
                    adj[fj].push_back(fi);
                }
            }
        }
    }
}

std::vector<int> NavGraph::findPath(const Mesh& mesh, int startFace, int goalFace) const {
    if (startFace < 0 || goalFace < 0) return {};
    if (startFace >= (int)walkable.size() || goalFace >= (int)walkable.size()) return {};
    if (!walkable[startFace] || !walkable[goalFace]) return {};

    int n = (int)walkable.size();
    std::vector<float> gScore(n, 1e30f);
    std::vector<float> fScore(n, 1e30f);
    std::vector<int> cameFrom(n, -1);
    std::vector<bool> closed(n, false);

    auto heuristic = [&](int a, int b) -> float {
        return dist(mesh.triCenter(a), mesh.triCenter(b));
    };

    using PQE = std::pair<float, int>;
    std::priority_queue<PQE, std::vector<PQE>, std::greater<PQE>> open;

    gScore[startFace] = 0;
    fScore[startFace] = heuristic(startFace, goalFace);
    open.push({fScore[startFace], startFace});

    while (!open.empty()) {
        auto [fs, cur] = open.top(); open.pop();
        if (cur == goalFace) break;
        if (closed[cur]) continue;
        closed[cur] = true;

        for (int nb : adj[cur]) {
            if (closed[nb]) continue;
            float tentG = gScore[cur] + dist(mesh.triCenter(cur), mesh.triCenter(nb));
            if (tentG < gScore[nb]) {
                cameFrom[nb] = cur;
                gScore[nb] = tentG;
                fScore[nb] = tentG + heuristic(nb, goalFace);
                open.push({fScore[nb], nb});
            }
        }
    }

    if (cameFrom[goalFace] == -1 && startFace != goalFace) return {};
    std::vector<int> path;
    for (int c = goalFace; c != -1; c = cameFrom[c])
        path.push_back(c);
    std::reverse(path.begin(), path.end());
    return path;
}

float NavGraph::pathLength(const Mesh& mesh, const std::vector<int>& path) const {
    if (path.size() < 2) return 0;
    float len = 0;
    for (size_t i = 1; i < path.size(); i++)
        len += dist(mesh.triCenter(path[i-1]), mesh.triCenter(path[i]));
    return len;
}

int closestFace(const Mesh& m, const Vec3& p) {
    int best = -1; float bestD = 1e30f;
    for (int i = 0; i < (int)m.tris.size(); i++) {
        float d = dist(p, m.triCenter(i));
        if (d < bestD) { bestD = d; best = i; }
    }
    return best;
}

bool rayTriIntersect(const Vec3& ro, const Vec3& rd, const Vec3& v0, const Vec3& v1, const Vec3& v2, float& t) {
    Vec3 e1 = v1 - v0, e2 = v2 - v0;
    Vec3 h = cross(rd, e2);
    float a = dot(e1, h);
    if (fabsf(a) < 1e-8f) return false;
    float f = 1.0f / a;
    Vec3 s = ro - v0;
    float u = f * dot(s, h);
    if (u < 0 || u > 1) return false;
    Vec3 q = cross(s, e1);
    float v = f * dot(rd, q);
    if (v < 0 || u + v > 1) return false;
    t = f * dot(e2, q);
    return t > 0.001f;
}

int pickFace(const Mesh& m, const Vec3& ro, const Vec3& rd) {
    int best = -1; float bestT = 1e30f;
    for (int i = 0; i < (int)m.tris.size(); i++) {
        float t;
        if (rayTriIntersect(ro, rd, m.verts[m.tris[i].a], m.verts[m.tris[i].b], m.verts[m.tris[i].c], t)) {
            if (t < bestT) { bestT = t; best = i; }
        }
    }
    return best;
}
