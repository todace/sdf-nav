#!/bin/bash
set -e
cd "$(dirname "$0")"

echo "Building SDF Navigation Demo..."
g++ -O2 -std=c++17 \
    -I./imgui \
    -o sdf_nav_demo \
    main.cpp \
    imgui/imgui.cpp \
    imgui/imgui_draw.cpp \
    imgui/imgui_tables.cpp \
    imgui/imgui_widgets.cpp \
    imgui/imgui_impl_sdl2.cpp \
    imgui/imgui_impl_opengl2.cpp \
    $(sdl2-config --cflags) \
    $(sdl2-config --libs) \
    -lGL -lGLU -lm

echo "Done! Run with: ./sdf_nav_demo [mesh.obj]"
echo "  Default mesh: nav_test.obj"
echo "  Also available: dungeon.obj"
