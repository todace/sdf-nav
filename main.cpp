// ============================================================================
// SDF Collision + Gravity Navigation Demo
// ============================================================================
// Full pipeline:
//   1. Load OBJ mesh (from recastnavigation samples)
//   2. Build Signed Distance Field with configurable resolution
//   3. Extract simplified collision geometry via Marching Cubes
//      - Collision is "agent-aware": expanded by agent capsule radius
//   4. Place gravity boxes at runtime (each box defines local gravity direction)
//   5. Mark walkable faces based on agent capsule fitting + gravity
//   6. Build navigation graph from walkable face adjacency
//   7. A* pathfinding with start/end point placement
//
// Controls:
//   RMB drag   - orbit camera
//   MMB drag   - pan camera
//   Scroll     - zoom
//   Left click - place start/end points (in placement mode)
//   G + click  - place gravity box
// ============================================================================

#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_opengl2.h"

#include <SDL2/SDL.h>
#include <SDL2/SDL_opengl.h>
#include <GL/glu.h>

#include "sdf_math.h"
#include "obj_loader.h"
#include "sdf_builder.h"
#include "mesh_builder.h"
#include "nav_graph.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

// ============================================================================
// GL HELPERS
// ============================================================================
void glDrawMesh(const Mesh& m, float r, float g, float b, float alpha, bool wireframe) {
    if (wireframe) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        glDisable(GL_LIGHTING);
        glColor4f(r, g, b, alpha);
        glBegin(GL_TRIANGLES);
        for (auto& t : m.tris) {
            glVertex3fv(&m.verts[t.a].x);
            glVertex3fv(&m.verts[t.b].x);
            glVertex3fv(&m.verts[t.c].x);
        }
        glEnd();
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    } else {
        glEnable(GL_LIGHTING);
        glEnable(GL_LIGHT0);
        float dif[4] = {r, g, b, alpha};
        float amb[4] = {r*0.3f, g*0.3f, b*0.3f, alpha};
        glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, dif);
        glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, amb);
        glBegin(GL_TRIANGLES);
        for (size_t i = 0; i < m.tris.size(); i++) {
            glNormal3fv(&m.tri_normals[i].x);
            glVertex3fv(&m.verts[m.tris[i].a].x);
            glVertex3fv(&m.verts[m.tris[i].b].x);
            glVertex3fv(&m.verts[m.tris[i].c].x);
        }
        glEnd();
        glDisable(GL_LIGHTING);
    }
}

void glDrawWalkableFaces(const Mesh& m, const NavGraph& nav) {
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glBegin(GL_TRIANGLES);
    for (size_t i = 0; i < m.tris.size(); i++) {
        if (!nav.walkable[i]) continue;
        Vec3 g = nav.gravityAt[i];
        float cr = 0.1f, cg = 0.8f, cb = 0.2f;
        if (fabsf(g.x) > 0.5f) { cr = 0.2f; cg = 0.3f; cb = 0.9f; }
        if (fabsf(g.z) > 0.5f) { cr = 0.9f; cg = 0.5f; cb = 0.1f; }
        if (g.y > 0.5f)        { cr = 0.9f; cg = 0.1f; cb = 0.9f; }
        float dif[4] = {cr, cg, cb, 1};
        float amb[4] = {cr*0.3f, cg*0.3f, cb*0.3f, 1};
        glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, dif);
        glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, amb);
        glNormal3fv(&m.tri_normals[i].x);
        glVertex3fv(&m.verts[m.tris[i].a].x);
        glVertex3fv(&m.verts[m.tris[i].b].x);
        glVertex3fv(&m.verts[m.tris[i].c].x);
    }
    glEnd();
    glDisable(GL_LIGHTING);
}

void glDrawPath(const Mesh& m, const std::vector<int>& path) {
    if (path.size() < 2) return;
    glDisable(GL_DEPTH_TEST);
    glLineWidth(4.0f);
    glColor3f(1, 1, 0);
    glBegin(GL_LINE_STRIP);
    for (int fi : path) {
        Vec3 c = m.triCenter(fi);
        Vec3 n = m.tri_normals[fi];
        c = c + n * 0.05f;
        glVertex3fv(&c.x);
    }
    glEnd();
    glLineWidth(1.0f);
    glEnable(GL_DEPTH_TEST);
}

void glDrawPoint(const Vec3& p, float r, float g, float b, float size) {
    glDisable(GL_DEPTH_TEST);
    glPointSize(size);
    glColor3f(r, g, b);
    glBegin(GL_POINTS);
    glVertex3fv(&p.x);
    glEnd();
    glPointSize(1.0f);
    glEnable(GL_DEPTH_TEST);
}

void glDrawBox(const Vec3& center, const Vec3& half, float r, float g, float b) {
    glColor4f(r, g, b, 0.25f);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    Vec3 mn = center - half, mx = center + half;
    glBegin(GL_QUADS);
    glVertex3f(mn.x,mn.y,mx.z);glVertex3f(mx.x,mn.y,mx.z);glVertex3f(mx.x,mx.y,mx.z);glVertex3f(mn.x,mx.y,mx.z);
    glVertex3f(mn.x,mn.y,mn.z);glVertex3f(mn.x,mx.y,mn.z);glVertex3f(mx.x,mx.y,mn.z);glVertex3f(mx.x,mn.y,mn.z);
    glVertex3f(mn.x,mx.y,mn.z);glVertex3f(mn.x,mx.y,mx.z);glVertex3f(mx.x,mx.y,mx.z);glVertex3f(mx.x,mx.y,mn.z);
    glVertex3f(mn.x,mn.y,mn.z);glVertex3f(mx.x,mn.y,mn.z);glVertex3f(mx.x,mn.y,mx.z);glVertex3f(mn.x,mn.y,mx.z);
    glVertex3f(mx.x,mn.y,mn.z);glVertex3f(mx.x,mx.y,mn.z);glVertex3f(mx.x,mx.y,mx.z);glVertex3f(mx.x,mn.y,mx.z);
    glVertex3f(mn.x,mn.y,mn.z);glVertex3f(mn.x,mn.y,mx.z);glVertex3f(mn.x,mx.y,mx.z);glVertex3f(mn.x,mx.y,mn.z);
    glEnd();
    glDisable(GL_BLEND);
    glColor3f(r, g, b);
    glBegin(GL_LINE_LOOP);glVertex3f(mn.x,mn.y,mn.z);glVertex3f(mx.x,mn.y,mn.z);glVertex3f(mx.x,mx.y,mn.z);glVertex3f(mn.x,mx.y,mn.z);glEnd();
    glBegin(GL_LINE_LOOP);glVertex3f(mn.x,mn.y,mx.z);glVertex3f(mx.x,mn.y,mx.z);glVertex3f(mx.x,mx.y,mx.z);glVertex3f(mn.x,mx.y,mx.z);glEnd();
    glBegin(GL_LINES);
    glVertex3f(mn.x,mn.y,mn.z);glVertex3f(mn.x,mn.y,mx.z);
    glVertex3f(mx.x,mn.y,mn.z);glVertex3f(mx.x,mn.y,mx.z);
    glVertex3f(mx.x,mx.y,mn.z);glVertex3f(mx.x,mx.y,mx.z);
    glVertex3f(mn.x,mx.y,mn.z);glVertex3f(mn.x,mx.y,mx.z);
    glEnd();
}

void glDrawArrow(const Vec3& from, const Vec3& to, float r, float g, float b) {
    glColor3f(r, g, b);
    glLineWidth(3.0f);
    glBegin(GL_LINES);
    glVertex3fv(&from.x);
    glVertex3fv(&to.x);
    glEnd();
    glLineWidth(1.0f);
    glPointSize(8.0f);
    glBegin(GL_POINTS);
    glVertex3fv(&to.x);
    glEnd();
    glPointSize(1.0f);
}

// ============================================================================
// CAMERA
// ============================================================================
struct Camera {
    Vec3 target;
    float dist_, yaw, pitch;
    Camera():target(0,5,0),dist_(30),yaw(45),pitch(30){}

    void getEye(Vec3& eye) const {
        float yr = yaw * 3.14159f / 180.0f, pr = pitch * 3.14159f / 180.0f;
        eye.x = target.x + dist_ * cosf(pr) * sinf(yr);
        eye.y = target.y + dist_ * sinf(pr);
        eye.z = target.z + dist_ * cosf(pr) * cosf(yr);
    }

    Vec3 getRayDir(int mx, int my, int winW, int winH) const {
        GLdouble mvMat[16], pjMat[16];
        GLint viewport[4];
        glGetDoublev(GL_MODELVIEW_MATRIX, mvMat);
        glGetDoublev(GL_PROJECTION_MATRIX, pjMat);
        glGetIntegerv(GL_VIEWPORT, viewport);
        double wx, wy, wz;
        double my_inv = viewport[3] - (double)my;
        gluUnProject(mx, my_inv, 0.0, mvMat, pjMat, viewport, &wx, &wy, &wz);
        Vec3 near((float)wx, (float)wy, (float)wz);
        gluUnProject(mx, my_inv, 1.0, mvMat, pjMat, viewport, &wx, &wy, &wz);
        Vec3 far_((float)wx, (float)wy, (float)wz);
        return normalize(far_ - near);
    }

    Vec3 getEyePos() const { Vec3 e; getEye(e); return e; }
};

// ============================================================================
// APPLICATION STATE
// ============================================================================
struct AppState {
    Mesh originalMesh;
    Mesh collisionMesh;
    Grid3f sdf;
    Vec3 sdfOrigin;
    float sdfDx = 0;

    int sdfResolution = 24;
    float agentRadius = 0.6f;
    float agentHeight = 2.0f;
    float maxSlope = 60.0f;
    float isoOffset = 0.0f;
    bool sdfDirty = true;

    bool showOriginal = true;
    bool showCollision = true;
    bool showWalkable = true;
    bool showGravBoxes = true;
    bool showPath = true;
    bool wireOriginal = true;
    bool wireCollision = false;

    std::vector<GravityBox> gravBoxes;
    int gravAxis = 1;
    bool gravNeg = true;
    float gravBoxSize[3] = {5, 5, 5};

    NavGraph navGraph;
    int startFace = -1, endFace = -1;
    std::vector<int> path;

    int mode = 0;
    Camera cam;
    char meshPath[256] = "nav_test.obj";

    int origTris = 0, collTris = 0, walkFaces = 0;
    float buildTimeMs = 0;
};

void rebuildCollision(AppState& app) {
    auto t0 = SDL_GetTicks();

    float totalOffset = app.agentRadius + app.isoOffset;

    AABB& bb = app.originalMesh.bounds;
    float maxDim = bb.maxDim();
    app.sdfDx = maxDim / app.sdfResolution;
    int pad = 3;
    app.sdfOrigin = bb.mn - Vec3(pad * app.sdfDx, pad * app.sdfDx, pad * app.sdfDx);
    Vec3 sdfMax = bb.mx + Vec3(pad * app.sdfDx, pad * app.sdfDx, pad * app.sdfDx);
    Vec3 span = sdfMax - app.sdfOrigin;
    int ni = (int)ceilf(span.x / app.sdfDx) + 1;
    int nj = (int)ceilf(span.y / app.sdfDx) + 1;
    int nk = (int)ceilf(span.z / app.sdfDx) + 1;

    printf("Building SDF %dx%dx%d (dx=%.3f, offset=%.2f)...\n", ni, nj, nk, app.sdfDx, totalOffset);
    buildSDF(app.originalMesh, app.sdfOrigin, app.sdfDx, ni, nj, nk, app.sdf);

    int mcRes = app.sdfResolution;
    marchingCubes(app.sdf, app.sdfOrigin, app.sdfDx, mcRes, mcRes, mcRes,
                  -totalOffset, app.collisionMesh);

    auto t1 = SDL_GetTicks();
    app.buildTimeMs = (float)(t1 - t0);
    app.origTris = (int)app.originalMesh.tris.size();
    app.collTris = (int)app.collisionMesh.tris.size();

    printf("  Done in %.0fms. Original: %d tris, Collision: %d tris\n",
           app.buildTimeMs, app.origTris, app.collTris);

    app.navGraph.build(app.collisionMesh, app.gravBoxes, app.agentRadius, app.agentHeight, app.maxSlope);
    app.walkFaces = 0;
    for (auto w : app.navGraph.walkable) if (w) app.walkFaces++;

    app.startFace = -1;
    app.endFace = -1;
    app.path.clear();
    app.sdfDirty = false;
}

void rebuildNav(AppState& app) {
    app.navGraph.build(app.collisionMesh, app.gravBoxes, app.agentRadius, app.agentHeight, app.maxSlope);
    app.walkFaces = 0;
    for (auto w : app.navGraph.walkable) if (w) app.walkFaces++;
    if (app.startFace >= 0 && app.endFace >= 0)
        app.path = app.navGraph.findPath(app.collisionMesh, app.startFace, app.endFace);
}

// ============================================================================
// MAIN
// ============================================================================
int main(int argc, char** argv) {
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) != 0) {
        fprintf(stderr, "SDL_Init error: %s\n", SDL_GetError());
        return 1;
    }

    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 4);

    int winW = 1400, winH = 900;
    SDL_Window* win = SDL_CreateWindow("SDF Collision + Gravity Navigation",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, winW, winH,
        SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE);
    SDL_GLContext glCtx = SDL_GL_CreateContext(win);
    SDL_GL_MakeCurrent(win, glCtx);
    SDL_GL_SetSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplSDL2_InitForOpenGL(win, glCtx);
    ImGui_ImplOpenGL2_Init();

    AppState app;
    if (argc > 1) strncpy(app.meshPath, argv[1], sizeof(app.meshPath) - 1);

    if (!loadOBJ(app.meshPath, app.originalMesh)) {
        fprintf(stderr, "Failed to load %s\n", app.meshPath);
        if (loadOBJ("nav_test.obj", app.originalMesh)) strcpy(app.meshPath, "nav_test.obj");
        else if (loadOBJ("dungeon.obj", app.originalMesh)) strcpy(app.meshPath, "dungeon.obj");
        else { fprintf(stderr, "No mesh found\n"); return 1; }
    }
    printf("Loaded %s: %zu verts, %zu tris\n", app.meshPath, app.originalMesh.verts.size(), app.originalMesh.tris.size());

    app.cam.target = app.originalMesh.bounds.center();
    app.cam.dist_ = app.originalMesh.bounds.maxDim() * 1.5f;

    rebuildCollision(app);

    bool running = true;
    bool mouseDown[3] = {};
    int lastMx = 0, lastMy = 0;

    while (running) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            ImGui_ImplSDL2_ProcessEvent(&ev);
            if (ev.type == SDL_QUIT) running = false;
            if (ev.type == SDL_WINDOWEVENT && ev.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
                winW = ev.window.data1;
                winH = ev.window.data2;
            }
            if (!ImGui::GetIO().WantCaptureMouse) {
                if (ev.type == SDL_MOUSEBUTTONDOWN) {
                    mouseDown[ev.button.button - 1] = true;
                    lastMx = ev.button.x; lastMy = ev.button.y;

                    if (ev.button.button == SDL_BUTTON_LEFT && app.collisionMesh.tris.size() > 0) {
                        Vec3 eye = app.cam.getEyePos();
                        Vec3 rd = app.cam.getRayDir(ev.button.x, ev.button.y, winW, winH);

                        if (app.mode == 1 || app.mode == 2) {
                            int face = pickFace(app.collisionMesh, eye, rd);
                            if (face >= 0) {
                                if (app.mode == 1) {
                                    app.startFace = face;
                                    printf("Start: face %d\n", face);
                                } else {
                                    app.endFace = face;
                                    printf("End: face %d\n", face);
                                }
                                if (app.startFace >= 0 && app.endFace >= 0)
                                    app.path = app.navGraph.findPath(app.collisionMesh, app.startFace, app.endFace);
                                app.mode = 0;
                            }
                        } else if (app.mode == 3) {
                            int face = pickFace(app.collisionMesh, eye, rd);
                            if (face >= 0) {
                                GravityBox gb;
                                gb.center = app.collisionMesh.triCenter(face);
                                gb.halfSize = Vec3(app.gravBoxSize[0], app.gravBoxSize[1], app.gravBoxSize[2]);
                                Vec3 gd(0,0,0);
                                gd[app.gravAxis] = app.gravNeg ? -1.0f : 1.0f;
                                gb.gravityDir = gd;
                                gb.color[0] = 0.2f + 0.6f * (app.gravAxis == 0);
                                gb.color[1] = 0.2f + 0.6f * (app.gravAxis == 1);
                                gb.color[2] = 0.2f + 0.6f * (app.gravAxis == 2);
                                app.gravBoxes.push_back(gb);
                                printf("Placed gravity box at (%.1f,%.1f,%.1f) grav=(%.0f,%.0f,%.0f)\n",
                                       gb.center.x, gb.center.y, gb.center.z, gd.x, gd.y, gd.z);
                                rebuildNav(app);
                                app.mode = 0;
                            }
                        }
                    }
                }
                if (ev.type == SDL_MOUSEBUTTONUP) mouseDown[ev.button.button - 1] = false;
                if (ev.type == SDL_MOUSEMOTION) {
                    int dx = ev.motion.x - lastMx, dy = ev.motion.y - lastMy;
                    if (mouseDown[2]) {
                        app.cam.yaw += dx * 0.3f;
                        app.cam.pitch += dy * 0.3f;
                        app.cam.pitch = clampf(app.cam.pitch, -89, 89);
                    }
                    if (mouseDown[1]) {
                        float yr = app.cam.yaw * 3.14159f / 180;
                        Vec3 right(cosf(yr), 0, -sinf(yr));
                        Vec3 up(0, 1, 0);
                        float scale = app.cam.dist_ * 0.002f;
                        app.cam.target = app.cam.target - right * (dx * scale) + up * (dy * scale);
                    }
                    lastMx = ev.motion.x; lastMy = ev.motion.y;
                }
                if (ev.type == SDL_MOUSEWHEEL) {
                    app.cam.dist_ *= (1.0f - ev.wheel.y * 0.1f);
                    app.cam.dist_ = clampf(app.cam.dist_, 0.5f, 500.0f);
                }
            }
        }

        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();

        ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(360, 0), ImGuiCond_FirstUseEver);
        ImGui::Begin("SDF Collision + Navigation");

        if (ImGui::CollapsingHeader("Mesh", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::InputText("OBJ File", app.meshPath, sizeof(app.meshPath));
            if (ImGui::Button("Load Mesh")) {
                Mesh newMesh;
                if (loadOBJ(app.meshPath, newMesh)) {
                    app.originalMesh = newMesh;
                    app.cam.target = app.originalMesh.bounds.center();
                    app.cam.dist_ = app.originalMesh.bounds.maxDim() * 1.5f;
                    app.sdfDirty = true;
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("nav_test.obj")) { strcpy(app.meshPath, "nav_test.obj"); Mesh m; if(loadOBJ("nav_test.obj",m)){app.originalMesh=m;app.cam.target=m.bounds.center();app.cam.dist_=m.bounds.maxDim()*1.5f;app.sdfDirty=true;} }
            ImGui::SameLine();
            if (ImGui::Button("dungeon.obj")) { strcpy(app.meshPath, "dungeon.obj"); Mesh m; if(loadOBJ("dungeon.obj",m)){app.originalMesh=m;app.cam.target=m.bounds.center();app.cam.dist_=m.bounds.maxDim()*1.5f;app.sdfDirty=true;} }
        }

        if (ImGui::CollapsingHeader("SDF Parameters", ImGuiTreeNodeFlags_DefaultOpen)) {
            app.sdfDirty |= ImGui::SliderInt("Grid Resolution", &app.sdfResolution, 8, 64);
            app.sdfDirty |= ImGui::SliderFloat("Agent Radius", &app.agentRadius, 0.1f, 3.0f);
            app.sdfDirty |= ImGui::SliderFloat("Agent Height", &app.agentHeight, 0.5f, 5.0f);
            app.sdfDirty |= ImGui::SliderFloat("Iso Offset", &app.isoOffset, -2.0f, 2.0f);
            app.sdfDirty |= ImGui::SliderFloat("Max Slope (deg)", &app.maxSlope, 10, 90);

            if (app.sdfDirty) {
                if (ImGui::Button("Rebuild SDF + Collision")) {
                    rebuildCollision(app);
                }
            }
            ImGui::Text("Build: %.0f ms", app.buildTimeMs);
            ImGui::Text("Original: %d tris", app.origTris);
            ImGui::Text("Collision: %d tris", app.collTris);
            ImGui::Text("Walkable faces: %d", app.walkFaces);
        }

        if (ImGui::CollapsingHeader("Gravity Boxes", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Text("Place boxes to define local gravity regions.");
            ImGui::Text("Faces inside a box use its gravity for walkability.");
            ImGui::Separator();
            const char* axes[] = {"X", "Y", "Z"};
            ImGui::Combo("Gravity Axis", &app.gravAxis, axes, 3);
            ImGui::Checkbox("Negative Direction", &app.gravNeg);
            ImGui::DragFloat3("Box Half Size", app.gravBoxSize, 0.1f, 0.5f, 50.0f);

            if (ImGui::Button("Place Gravity Box (click mesh)")) app.mode = 3;
            if (app.mode == 3) { ImGui::SameLine(); ImGui::TextColored(ImVec4(1,1,0,1), "PLACING..."); }

            ImGui::Separator();
            ImGui::Text("%d gravity boxes placed", (int)app.gravBoxes.size());
            for (int i = 0; i < (int)app.gravBoxes.size(); i++) {
                ImGui::PushID(i);
                auto& gb = app.gravBoxes[i];
                ImGui::Text("[%d] pos=(%.1f,%.1f,%.1f) grav=(%.0f,%.0f,%.0f)",
                    i, gb.center.x, gb.center.y, gb.center.z,
                    gb.gravityDir.x, gb.gravityDir.y, gb.gravityDir.z);
                ImGui::SameLine();
                if (ImGui::SmallButton("X")) {
                    app.gravBoxes.erase(app.gravBoxes.begin() + i);
                    rebuildNav(app);
                    ImGui::PopID();
                    break;
                }
                ImGui::PopID();
            }
            if (ImGui::Button("Clear All Boxes")) { app.gravBoxes.clear(); rebuildNav(app); }
            if (ImGui::Button("Rebuild Navigation")) rebuildNav(app);
        }

        if (ImGui::CollapsingHeader("Pathfinding", ImGuiTreeNodeFlags_DefaultOpen)) {
            if (ImGui::Button("Place Start Point")) app.mode = 1;
            if (app.mode == 1) { ImGui::SameLine(); ImGui::TextColored(ImVec4(0,1,0,1), "CLICK MESH"); }
            if (ImGui::Button("Place End Point")) app.mode = 2;
            if (app.mode == 2) { ImGui::SameLine(); ImGui::TextColored(ImVec4(1,0,0,1), "CLICK MESH"); }

            if (app.startFace >= 0) ImGui::Text("Start: face %d", app.startFace);
            if (app.endFace >= 0)   ImGui::Text("End: face %d", app.endFace);
            if (!app.path.empty())  ImGui::Text("Path: %d steps", (int)app.path.size());
            else if (app.startFace >= 0 && app.endFace >= 0) ImGui::TextColored(ImVec4(1,0.3f,0.3f,1), "No path found!");

            if (ImGui::Button("Clear Path")) { app.startFace = -1; app.endFace = -1; app.path.clear(); }
        }

        if (ImGui::CollapsingHeader("Display")) {
            ImGui::Checkbox("Original Mesh", &app.showOriginal);
            if (app.showOriginal) { ImGui::SameLine(); ImGui::Checkbox("Wire##orig", &app.wireOriginal); }
            ImGui::Checkbox("Collision Mesh", &app.showCollision);
            if (app.showCollision) { ImGui::SameLine(); ImGui::Checkbox("Wire##coll", &app.wireCollision); }
            ImGui::Checkbox("Walkable Faces", &app.showWalkable);
            ImGui::Checkbox("Gravity Boxes", &app.showGravBoxes);
            ImGui::Checkbox("Path", &app.showPath);
        }

        ImGui::Separator();
        const char* modeNames[] = {"Orbit Camera", "Place Start (click)", "Place End (click)", "Place Gravity Box (click)"};
        ImGui::Text("Mode: %s", modeNames[app.mode]);
        if (app.mode != 0 && ImGui::Button("Cancel")) app.mode = 0;

        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.6f,0.6f,0.6f,1), "RMB=orbit MMB=pan Scroll=zoom");

        ImGui::End();
        ImGui::Render();

        // === GL Rendering ===
        glViewport(0, 0, winW, winH);
        glClearColor(0.15f, 0.15f, 0.2f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_MULTISAMPLE);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        float aspect = (float)winW / (float)winH;
        float fov = 45.0f;
        float near_ = 0.1f, far_ = 1000.0f;
        float top = near_ * tanf(fov * 3.14159f / 360.0f);
        float right = top * aspect;
        glFrustum(-right, right, -top, top, near_, far_);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        Vec3 eye; app.cam.getEye(eye);
        gluLookAt(eye.x, eye.y, eye.z,
                  app.cam.target.x, app.cam.target.y, app.cam.target.z,
                  0, 1, 0);

        float lpos[4] = {eye.x, eye.y + 50, eye.z, 1};
        glLightfv(GL_LIGHT0, GL_POSITION, lpos);
        float white[4] = {1,1,1,1};
        glLightfv(GL_LIGHT0, GL_DIFFUSE, white);
        glLightfv(GL_LIGHT0, GL_SPECULAR, white);

        glColor3f(0.25f, 0.25f, 0.25f);
        glBegin(GL_LINES);
        for (int i = -20; i <= 20; i++) {
            glVertex3f((float)i, 0, -20); glVertex3f((float)i, 0, 20);
            glVertex3f(-20, 0, (float)i); glVertex3f(20, 0, (float)i);
        }
        glEnd();

        if (app.showOriginal && !app.originalMesh.tris.empty()) {
            if (app.wireOriginal)
                glDrawMesh(app.originalMesh, 0.5f, 0.5f, 0.6f, 1, true);
            else
                glDrawMesh(app.originalMesh, 0.5f, 0.5f, 0.6f, 1, false);
        }

        if (app.showCollision && !app.collisionMesh.tris.empty()) {
            if (app.wireCollision)
                glDrawMesh(app.collisionMesh, 0.2f, 0.7f, 0.9f, 1, true);
            else {
                glEnable(GL_BLEND);
                glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
                glDrawMesh(app.collisionMesh, 0.2f, 0.7f, 0.9f, 0.5f, false);
                glDisable(GL_BLEND);
            }
        }

        if (app.showWalkable && !app.collisionMesh.tris.empty()) {
            glEnable(GL_POLYGON_OFFSET_FILL);
            glPolygonOffset(-1, -1);
            glDrawWalkableFaces(app.collisionMesh, app.navGraph);
            glDisable(GL_POLYGON_OFFSET_FILL);
        }

        if (app.showGravBoxes) {
            for (auto& gb : app.gravBoxes) {
                glDrawBox(gb.center, gb.halfSize, gb.color[0], gb.color[1], gb.color[2]);
                Vec3 arrowEnd = gb.center + gb.gravityDir * (gb.halfSize.y * 0.8f);
                glDrawArrow(gb.center, arrowEnd, 1, 1, 0);
            }
        }

        if (app.startFace >= 0 && !app.collisionMesh.tris.empty()) {
            Vec3 p = app.collisionMesh.triCenter(app.startFace);
            p = p + app.collisionMesh.tri_normals[app.startFace] * 0.1f;
            glDrawPoint(p, 0, 1, 0, 16);
        }
        if (app.endFace >= 0 && !app.collisionMesh.tris.empty()) {
            Vec3 p = app.collisionMesh.triCenter(app.endFace);
            p = p + app.collisionMesh.tri_normals[app.endFace] * 0.1f;
            glDrawPoint(p, 1, 0, 0, 16);
        }

        if (app.showPath && !app.path.empty()) {
            glDrawPath(app.collisionMesh, app.path);
        }

        ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

        SDL_GL_SwapWindow(win);
    }

    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplSDL2_Shutdown();
    ImGui::DestroyContext();
    SDL_GL_DeleteContext(glCtx);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
