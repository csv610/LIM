#include "MeshDeformation2D.h"
#include <iostream>
#include <vector>
#include <cmath>
#include <iomanip>

int main() {
    std::cout << "Creating a dense square mesh and performing deformation (fixed boundary)..." << std::endl;

    // 1. Generate a 20x20 grid (21x21 vertices)
    int N = 20;
    Mesh mesh;
    mesh.verts_per_element = 3;

    for (int j = 0; j <= N; ++j) {
        for (int i = 0; i <= N; ++i) {
            mesh.vertices.push_back({(double)i / N, (double)j / N, 0.0});
        }
    }

    for (int j = 0; j < N; ++j) {
        for (int i = 0; i < N; ++i) {
            int v0 = j * (N + 1) + i;
            int v1 = v0 + 1;
            int v2 = (j + 1) * (N + 1) + i;
            int v3 = v2 + 1;
            mesh.elements.push_back(v0); mesh.elements.push_back(v1); mesh.elements.push_back(v3);
            mesh.elements.push_back(v0); mesh.elements.push_back(v3); mesh.elements.push_back(v2);
        }
    }

    // Save input mesh
    mesh.saveOFF("input.off");

    // 2. Initialize Deformation
    MeshDeformation2D deformation(mesh, MeshDeformation2D::EnergyType::ARAP);

    // 3. Define target: Move an internal vertex
    int picked_idx = (N / 4) * (N + 1) + (N / 4); // roughly (0.25, 0.25)
    std::map<int, Point> point_targets;
    point_targets[picked_idx] = {0.75, 0.75, 0.0}; // Move to (0.75, 0.75)

    // 4. Perform Deformation
    std::cout << "- Solving with fix_boundary = true..." << std::endl;
    auto result = deformation.deform(point_targets, 100, true);

    if (result.valid) {
        result.mesh.saveOFF("output.off");
        std::cout << "- Deformation successful!" << std::endl;

        // 5. Explicitly verify boundary is fixed
        int boundary_moved_count = 0;
        double max_boundary_drift = 0.0;
        
        for (int i = 0; i < (int)mesh.vertices.size(); ++i) {
            double x = mesh.vertices[i].x;
            double y = mesh.vertices[i].y;
            
            // Check if vertex is on the unit square boundary
            if (std::abs(x) < 1e-9 || std::abs(x - 1.0) < 1e-9 || 
                std::abs(y) < 1e-9 || std::abs(y - 1.0) < 1e-9) {
                
                double dx = result.mesh.vertices[i].x - mesh.vertices[i].x;
                double dy = result.mesh.vertices[i].y - mesh.vertices[i].y;
                double drift = std::sqrt(dx*dx + dy*dy);
                
                if (drift > 1e-10) {
                    boundary_moved_count++;
                }
                if (drift > max_boundary_drift) max_boundary_drift = drift;
            }
        }

        std::cout << "- Boundary Verification:" << std::endl;
        std::cout << "  - Max drift on boundary: " << max_boundary_drift << std::endl;
        std::cout << "  - Boundary vertices moved (>1e-10): " << boundary_moved_count << std::endl;
        
        if (boundary_moved_count == 0) {
            std::cout << "  - Result: Boundary is PERFECTLY FIXED." << std::endl;
        } else {
            std::cout << "  - Result: Boundary drift detected." << std::endl;
        }
        
        std::cout << "- Handle vertex 110 moved to: (" << result.mesh.vertices[picked_idx].x 
                  << ", " << result.mesh.vertices[picked_idx].y << ")" << std::endl;

    } else {
        std::cerr << "- ERROR: Solver failed." << std::endl;
    }

    return 0;
}
