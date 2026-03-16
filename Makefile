CXX = g++
CXXFLAGS = -O2 -std=c++17 -march=native -I./imgui -fopenmp
LDFLAGS = $(shell sdl2-config --libs) -lGL -lGLU -lm -fopenmp

IMGUI_SRCS = imgui/imgui.cpp imgui/imgui_draw.cpp imgui/imgui_tables.cpp \
             imgui/imgui_widgets.cpp imgui/imgui_impl_sdl2.cpp imgui/imgui_impl_opengl2.cpp

LIB_SRCS = sdf_builder.cpp mesh_builder.cpp obj_loader.cpp nav_graph.cpp

# Main application
sdf_nav_demo: main.cpp $(LIB_SRCS) $(IMGUI_SRCS)
	$(CXX) $(CXXFLAGS) $(shell sdl2-config --cflags) -o $@ $^ $(LDFLAGS)

# Tests (no SDL/GL dependency)
tests: tests.cpp $(LIB_SRCS)
	$(CXX) $(CXXFLAGS) -o $@ $^ -lm -fopenmp

# Run tests
test: tests
	./tests

clean:
	rm -f sdf_nav_demo tests

.PHONY: test clean
