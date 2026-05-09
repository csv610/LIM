# LIM - Locally Injective Mapping

<p align="center">
  <img src="https://img.shields.io/badge/C%2B%2B-20-blue.svg" alt="C++20">
  <img src="https://img.shields.io/badge/License-MIT-green.svg" alt="License">
  <img src="https://img.shields.io/badge/Build-CMake-orange.svg" alt="Build">
</p>

## Overview

**LIM** (Locally Injective Mapping) is a C++ library for interactive mesh deformation based on the SLIM (Scalable Locally Injective Mapping) algorithm. This is a modern, refactored port of the original research implementation by [Christian Schüller](mailto:schuellc@inf.ethz.ch) from ETH Zurich (2013).

The library provides a clean, object-oriented interface for 2D mesh deformation with support for multiple energy types and interactive visualization.

---

## Original Research Code

This implementation is a **port of the original research code** developed by:

- **Christian Schüller** - Universitätstrasse 6, 8092 Zürich, Switzerland
- **Email**: schuellc@inf.ethz.ch
- **Year**: 2013

The original code was built on top of [libigl](https://github.com/libigl/libigl) and implemented the SLIM algorithm for locally injective mesh deformations.

---

## Refactoring Efforts

This codebase represents a significant **restructuring and modernization** of the original research code:

| Refactoring Aspect | Description |
|--------------------|-------------|
| **Pimpl Idiom** | Implemented the Pointer-to-Implementation pattern to hide Eigen/libigl dependencies from the public header |
| **C++ Modernization** | Upgraded to C++20 with proper use of smart pointers, lambda expressions, and standard containers |
| **Clean API Design** | Created a simple, high-level `MeshDeformation2D` class that abstracts away all Eigen matrix operations |
| **Threading Support** | Added asynchronous computation with `computeStepsAsync()` for non-blocking deformation in UI applications |
| **Stepwise Computation** | Implemented server-client pattern for incremental mesh updates during interactive deformation |
| **Early Termination** | Added movement threshold detection to stop computation when convergence is reached |
| **CMake Build System** | Replaced ad-hoc build scripts with modern CMake build configuration at project root |
| **Code Simplification** | Reduced code duplication by extracting common operations (mesh conversion, constraint assembly) into reusable methods |
| **Eigen Operations** | Replaced manual loops with efficient Eigen matrix operations for movement calculation |

---

## Features

- **Multiple Energy Types**: Dirichlet, Laplacian, Green, ARAP, LSCM
- **Fixed/Free Boundary**: Option to fix boundary vertices or allow them to move
- **Interactive Visualization**: OpenGL-based viewer with real-time feedback
- **Stepwise Deformation**: Compute intermediate steps for smooth animation
- **Async Computation**: Run deformation in background thread
- **Early Termination**: Automatically stop when movement falls below threshold

---

## Building

### Prerequisites

- C++20 compatible compiler (GCC, Clang, MSVC)
- [CMake](https://cmake.org/) 3.10+
- [Eigen3](https://eigen.tuxfamily.org/) 3.4+
- [libigl](https://github.com/libigl/libigl) (included as submodule)
- OpenGL, GLEW, GLFW3 (for viewer)

### Build Instructions

```bash
# Clone and navigate to project
cd LIM

# Create build directory
mkdir build && cd build

# Configure
cmake ..

# Build all targets
make -j4
```

### Build Targets

| Target | Description |
|--------|-------------|
| `lim` | Static library (liblim.a) |
| `dense_mesh_example` | Basic deformation example |
| `energy_benchmark` | Benchmark different energy types |
| `lim_viewer` | Interactive OpenGL viewer |

---

## Usage Examples

### Basic Deformation

```cpp
#include "MeshDeformation2D.h"

Mesh mesh = loadMesh("mesh.obj");
MeshDeformation2D deformation(mesh, MeshDeformation2D::EnergyType::ARAP);

std::map<int, Point> targets;
targets[10] = {1.5, 0.5, 0.0};  // Move vertex 10 to (1.5, 0.5, 0)

auto result = deformation.deform(targets, 100, true);

if (result.valid) {
    saveMesh("deformed.obj", result.mesh);
}
```

### Stepwise Computation (for UI/Visualization)

```cpp
// Compute deformation in steps
deformation.computeSteps(targets, 10, 10, true);

// Get latest step (client consumes only the most recent)
while (deformation.hasSteps()) {
    auto step = deformation.popLatest();
    updateVisualization(step.mesh);
}
```

### Asynchronous Computation

```cpp
// Start background computation
deformation.computeStepsAsync(targets, 5, 20, true);

// In UI loop, check for results
if (deformation.hasSteps()) {
    auto step = deformation.popLatest();
    displayMesh(step.mesh);
}

// Wait for completion when needed
deformation.waitForCompletion();
```

---

## Project Structure

```
LIM/
├── CMakeLists.txt           # Root CMake configuration
├── LICENSE                  # MIT License (Christian Schüller)
├── README.md                # This file
├── data/                    # Test meshes (.obj files)
├── src/
│   ├── Mesh.h              # Mesh data structure
│   ├── MeshDeformation2D.h # Main API header
│   └── MeshDeformation2D.cpp # Implementation (Pimpl)
├── examples/
│   ├── dense_mesh_example.cpp
│   ├── energy_benchmark.cpp
│   └── test_steps.cpp
└── viewer/
    └── main.cpp            # Interactive OpenGL viewer
```

---

## Running Examples

```bash
# Basic deformation example
./build/dense_mesh_example data/discBig.obj

# Energy benchmark
./build/energy_benchmark data/discSmall.obj

# Step computation tests
./build/test_steps data/discSmall.obj

# Interactive viewer
./build/lim_viewer data/dino.obj
```

---

## Viewer Controls

| Key | Action |
|-----|--------|
| `R` | Run solver continuously |
| `S` | Save deformed mesh |
| `W` | Toggle wireframe |
| `L` | Toggle vertex labels |
| `B` | Toggle boundary display |
| `P` | Pin/unpin selected vertex |
| `1-4` | Switch energy type |
| `Z` / `Esc` | Reset deformation |
| `Left Click` | Add/move handle |
| `Right Click` | Pan camera |
| `Scroll` | Zoom |

---

## License

This code is a port of the original research implementation:

```
LIM - Locally Injective Mapping
Copyright 2013 Christian Schüller
MIT License
```

See [LICENSE](LICENSE) file for full license text.

---

## Acknowledgments

- [Christian Schüller](mailto:schuellc@inf.ethz.ethz.ch) - Original implementation
- [libigl](https://github.com/libigl/libigl) - Geometry processing library
- [ETH Zürich](https://www.ethz.ch/) - Research institution

---

## Citation

If you use this code in your research, please cite:

```bibtex
@software{schueller2013lim,
  author = {Christian Schüller},
  title = {LIM - Locally Injective Mapping},
  year = {2013},
  institution = {ETH Zürich},
  address = {Zürich, Switzerland}
}
```