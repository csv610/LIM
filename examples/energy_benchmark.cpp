#include "MeshDeformation2D.h"
#include <iostream>
#include <vector>
#include <cmath>
#include <iomanip>
#include <map>
#include <string>

Mesh create_rectangular_mesh(double width, double height, int res_x, int res_y) {
    Mesh mesh;
    mesh.verts_per_element = 3;

    for (int j = 0; j <= res_y; ++j) {
        for (int i = 0; i <= res_x; ++i) {
            mesh.vertices.push_back({(double)i / res_x * width, (double)j / res_y * height, 0.0});
        }
    }

    for (int j = 0; j < res_y; ++j) {
        for (int i = 0; i < res_x; ++i) {
            int v0 = j * (res_x + 1) + i;
            int v1 = v0 + 1;
            int v2 = (j + 1) * (res_x + 1) + i;
            int v3 = v2 + 1;
            mesh.elements.push_back(v0); mesh.elements.push_back(v1); mesh.elements.push_back(v3);
            mesh.elements.push_back(v0); mesh.elements.push_back(v3); mesh.elements.push_back(v2);
        }
    }
    return mesh;
}

#include <chrono>

void run_benchmark(MeshDeformation2D::EnergyType type, const std::string& name, const Mesh& mesh, int picked_idx, Point target) {
    MeshDeformation2D deformation(mesh, type);
    std::map<int, Point> point_targets;
    point_targets[picked_idx] = target;

    std::cout << std::left << std::setw(12) << name << " | ";
    
    auto start = std::chrono::high_resolution_clock::now();
    auto result = deformation.deform(point_targets, 200, true);
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> elapsed = end - start;

    if (result.valid) {
        // Measure boundary drift (should be 0 now because of forcing)
        double max_b_drift = 0.0;
        std::vector<int> b_idxs = deformation.getBoundaryIndices();
        for (int b_idx : b_idxs) {
            double bdx = result.mesh.vertices[b_idx].x - mesh.vertices[b_idx].x;
            double bdy = result.mesh.vertices[b_idx].y - mesh.vertices[b_idx].y;
            double bdist = std::sqrt(bdx*bdx + bdy*bdy);
            if (bdist > max_b_drift) max_b_drift = bdist;
        }

        std::cout << "Time: " << std::fixed << std::setprecision(2) << std::setw(8) << elapsed.count() << " ms | "
                  << "Energy: " << std::fixed << std::setprecision(6) << std::setw(10) << result.energy 
                  << " | Solver-Error: " << std::setprecision(6) << std::setw(8) << result.residual_drift 
                  << " | B-Drift: " << std::setprecision(6) << std::setw(8) << max_b_drift 
                  << " | Status: SUCCESS" << std::endl;
        
        std::string filename = "benchmark_" + name + ".off";
        result.mesh.saveOFF(filename);
    } else {
        std::cout << "Status: FAILED" << std::endl;
    }
}

int main() {
    double W = 10.0;
    double H = 5.0;
    int res_x = 100;
    int res_y = 50;

    std::cout << "Benchmarking Mesh Deformation Energies" << std::endl;
    std::cout << "Mesh: " << W << "x" << H << " Rectangle (" << res_x << "x" << res_y << " resolution)" << std::endl;
    std::cout << "Target: Moving center vertex from left to right" << std::endl;
    std::cout << std::string(70, '-') << std::endl;

    Mesh mesh = create_rectangular_mesh(W, H, res_x, res_y);
    
    // Pick vertex closest to center-left
    int picked_idx = (res_y / 2) * (res_x + 1) + (res_x / 10); 
    Point original_pos = mesh.vertices[picked_idx];
    Point target_pos = {W * 0.5, H * 0.5, 0.0};

    std::cout << "Picked Vertex Index: " << picked_idx << " at (" << original_pos.x << ", " << original_pos.y << ")" << std::endl;
    std::cout << "Target Position: (" << target_pos.x << ", " << target_pos.y << ")" << std::endl;
    std::cout << std::string(70, '-') << std::endl;

    run_benchmark(MeshDeformation2D::EnergyType::Dirichlet, "Dirichlet", mesh, picked_idx, target_pos);
    run_benchmark(MeshDeformation2D::EnergyType::Laplacian, "Laplacian", mesh, picked_idx, target_pos);
    run_benchmark(MeshDeformation2D::EnergyType::ARAP,      "ARAP",      mesh, picked_idx, target_pos);
    run_benchmark(MeshDeformation2D::EnergyType::LSCM,      "LSCM",      mesh, picked_idx, target_pos);

    std::cout << std::string(70, '-') << std::endl;
    return 0;
}
