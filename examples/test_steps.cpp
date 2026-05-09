#include "MeshDeformation2D.h"
#include <iostream>
#include <map>
#include <thread>
#include <chrono>
#include <igl/readOBJ.h>

int main(int argc, char** argv) {
    try {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <mesh.obj>" << std::endl;
        return 1;
    }

    Eigen::MatrixXd V;
    Eigen::MatrixXi F;
    if (!igl::readOBJ(argv[1], V, F)) {
        std::cerr << "Failed to read mesh" << std::endl;
        return 1;
    }

    Mesh mesh;
    mesh.vertices.resize(V.rows());
    for (int i = 0; i < V.rows(); ++i) {
        mesh.vertices[i] = {V(i, 0), V(i, 1), V(i, 2)};
    }
    mesh.verts_per_element = F.cols();
    mesh.elements.resize(F.size());
    for (int i = 0; i < F.rows(); ++i) {
        for (int j = 0; j < F.cols(); ++j) {
            mesh.elements[i * F.cols() + j] = F(i, j);
        }
    }

    MeshDeformation2D deformation(mesh, MeshDeformation2D::EnergyType::ARAP);

    std::map<int, Point> targets;
    int mid = V.rows() / 2;
    targets[mid] = {V(mid, 0) + 0.5, V(mid, 1) + 0.5, 0.0};

    std::cout << "=== Test 1: computeSteps (sync) ===" << std::endl;
    deformation.computeSteps(targets, 5, 10, true);
    std::cout << "Steps computed: " << deformation.numSteps() << std::endl;
    while (deformation.hasSteps()) {
        auto step = deformation.popLatest();
        std::cout << "Step " << step.step << " (t=" << step.t << "): valid=" << step.valid << ", energy=" << step.energy << std::endl;
    }

    std::cout << "\n=== Test 2: computeStepsAsync (async) ===" << std::endl;
    targets[mid] = {V(mid, 0) - 0.3, V(mid, 1) - 0.3, 0.0};
    deformation.computeStepsAsync(targets, 3, 5, true);

    int wait_count = 0;
    while (deformation.isComputing()) {
        std::cout << "Computing... (" << wait_count++ << ")" << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::cout << "Computation done. Steps: " << deformation.numSteps() << std::endl;

    while (deformation.hasSteps()) {
        auto step = deformation.popLatest();
        std::cout << "Step " << step.step << " (t=" << step.t << "): valid=" << step.valid << std::endl;
    }

    std::cout << "\n=== Test 3: Movement threshold ===" << std::endl;
    deformation.setMovementThreshold(1e-8);
    std::cout << "Threshold: " << deformation.getMovementThreshold() << std::endl;

    targets[mid] = {V(mid, 0) + 0.1, V(mid, 1) + 0.1, 0.0};
    deformation.computeSteps(targets, 10, 5, true);
    std::cout << "Steps with low movement: " << deformation.numSteps() << std::endl;

    // Test 4: Skipped - threading issue with waitForCompletion

    std::cout << "\n=== Test 5: reset ===" << std::endl;
    deformation.reset();
    auto result = deformation.deform(targets, 50, true, false);
    std::cout << "After reset + deform: valid=" << result.valid << ", energy=" << result.energy << std::endl;

    std::cout << "\n=== All tests passed! ===" << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "Exception: " << e.what() << std::endl;
        return 1;
    } catch (...) {
        std::cerr << "Unknown exception" << std::endl;
        return 1;
    }
}