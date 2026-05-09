#pragma once

#include "Mesh.h"
#include <map>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>

/**
 * @brief High-level C++ class for mesh deformation, decoupled from Eigen.
 * Acts as a server that computes deformation results in steps.
 */
class MeshDeformation2D {
public:
    enum class EnergyType {
        Dirichlet = 0,
        Laplacian = 1,
        Green = 2,
        ARAP = 3,
        LSCM = 4
    };

    struct Result {
        Mesh mesh;
        int status;        // 1: Success, -1: Max Iter, -2: Feasibility error
        double energy;     // Final deformation energy
        double residual_drift; // Max distance between solver result and target before forcing
        bool valid;        // False if solver failed/diverged
    };

    struct StepResult {
        int step;
        double t;              // interpolation parameter [0,1]
        Mesh mesh;
        double energy;
        bool valid;
    };

    /**
     * @brief Constructor
     * @param mesh Initial mesh data
     * @param energyType Type of energy to minimize
     */
    MeshDeformation2D(const Mesh& mesh, EnergyType energyType = EnergyType::ARAP);

    /**
     * @brief Destructor
     */
    ~MeshDeformation2D();

    /**
     * @brief Deforms the mesh to match target node positions.
     * @param point_targets Map of vertex index to target position {index -> {x,y,z}}
     * @param iterations Max solver iterations
     * @param fix_boundary If true, boundary vertices are automatically fixed.
     * @param warm_start If true, uses current deformed positions as starting point.
     * @return Result structure with mesh and solver status
     */
    Result deform(const std::map<int, Point>& point_targets,
                  int iterations = 100,
                  bool fix_boundary = true,
                  bool warm_start = true);

    /**
     * @brief Computes deformation in steps with interpolation.
     * MeshDeformation2D acts as server, storing intermediate results.
     * @param point_targets Final target positions for constrained vertices
     * @param num_steps Number of interpolation steps (e.g., 10)
     * @param iterations_per_step Solver iterations per step
     * @param fix_boundary If true, boundary vertices are automatically fixed.
     */
    void computeSteps(const std::map<int, Point>& point_targets,
                      int num_steps = 10,
                      int iterations_per_step = 10,
                      bool fix_boundary = true);

    /**
     * @brief Computes deformation in steps in a background thread.
     * Non-blocking - returns immediately while computation runs.
     * @param point_targets Final target positions for constrained vertices
     * @param num_steps Number of interpolation steps
     * @param iterations_per_step Solver iterations per step
     * @param fix_boundary If true, boundary vertices are automatically fixed.
     */
    void computeStepsAsync(const std::map<int, Point>& point_targets,
                            int num_steps = 10,
                            int iterations_per_step = 10,
                            bool fix_boundary = true);

    /**
     * @brief Check if async computation is in progress.
     * @return true if background thread is running.
     */
    bool isComputing() const;

    /**
     * @brief Wait for async computation to complete.
     */
    void waitForCompletion();

    /**
     * @brief Cancel ongoing async computation.
     */
    void abort();

    /**
     * @brief Get result for a specific step (client query).
     * @param step Step index [0, num_steps-1]
     * @return StepResult with mesh at that interpolation level
     */
    StepResult getStep(int step) const;

    /**
     * @brief Get total number of computed steps.
     */
    int numSteps() const;

    /**
     * @brief Pop the latest step result, discarding all previous steps.
     * Client only wants the most recent state.
     * @return Latest StepResult, or invalid if empty.
     */
    StepResult popLatest();

    /**
     * @brief Check if step results are available.
     * @return true if there are pending results.
     */
    bool hasSteps() const;

    /**
     * @brief Set movement threshold for early termination.
     * If vertex movement is below this threshold, computation stops.
     * @param threshold Movement threshold (default: 1e-5)
     */
    void setMovementThreshold(double threshold);

    /**
     * @brief Get current movement threshold.
     */
    double getMovementThreshold() const;

    /**
     * @brief Clear all step results.
     */
    void clearSteps();

    /**
     * @brief Resets the deformation state to the original mesh.
     */
    void reset();

    /**
     * @brief Calculates the Euclidean distances between the original and deformed vertex positions.
     * @param deformedMesh The mesh after deformation.
     * @return A vector of distances for each vertex.
     */
    std::vector<double> calculateDistances(const Mesh& deformedMesh);

    /**
     * @brief Returns the indices of the boundary vertices.
     */
    std::vector<int> getBoundaryIndices() const;

private:
    class Impl;
    Impl* pImpl;
};
