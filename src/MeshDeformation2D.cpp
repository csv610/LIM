#include "MeshDeformation2D.h"
#include <igl/slim.h>
#include <igl/boundary_facets.h>
#include <Eigen/Core>
#include <Eigen/Sparse>
#include <vector>
#include <set>
#include <cmath>
#include <deque>

class MeshDeformation2D::Impl {
public:
    Eigen::MatrixXd V_orig;
    Eigen::MatrixXi F;
    std::vector<int> original_elements;
    std::set<int> boundary_indices;

    Eigen::MatrixXd V_curr;
    igl::SLIMData slim_data;

    EnergyType energy_type;
    int dim;
    int verts_per_element;
    int slim_dim;

    Eigen::VectorXi last_b;
    EnergyType last_energy;
    bool precomputed = false;

    std::deque<StepResult> step_results;
    std::thread compute_thread;
    std::atomic<bool> computing{false};
    std::atomic<bool> cancel_computation{false};
    double movement_threshold = 1e-5;
    Eigen::MatrixXd prev_positions;

    static constexpr std::pair<EnergyType, igl::MappingEnergyType> ENERGY_MAP[] = {
        {EnergyType::Dirichlet, igl::SYMMETRIC_DIRICHLET},
        {EnergyType::Laplacian, igl::SYMMETRIC_DIRICHLET},
        {EnergyType::Green, igl::SYMMETRIC_DIRICHLET},
        {EnergyType::ARAP, igl::ARAP},
        {EnergyType::LSCM, igl::CONFORMAL}
    };

    static igl::MappingEnergyType toSlimEnergy(EnergyType type) {
        for (auto& [e, s] : ENERGY_MAP) {
            if (e == type) return s;
        }
        return igl::ARAP;
    }

    Impl(const Mesh& mesh, EnergyType energyType)
        : energy_type(energyType), last_energy((EnergyType)-1), precomputed(false) {
        verts_per_element = mesh.verts_per_element;
        dim = 3;
        slim_dim = (verts_per_element == 3) ? 2 : 3;

        V_orig.resize(mesh.vertices.size(), dim);
        for (size_t i = 0; i < mesh.vertices.size(); ++i) {
            V_orig.row(i) << mesh.vertices[i].x, mesh.vertices[i].y, mesh.vertices[i].z;
        }

        original_elements = mesh.elements;
        int num_elements = (int)mesh.elements.size() / verts_per_element;
        F.resize(num_elements, verts_per_element);
        for (int i = 0; i < num_elements; ++i) {
            for (int j = 0; j < verts_per_element; ++j) {
                F(i, j) = mesh.elements[i * verts_per_element + j];
            }
        }

        V_curr = V_orig;

        Eigen::MatrixXi BF;
        igl::boundary_facets(F, BF);
        for (int i = 0; i < BF.rows(); ++i) {
            for (int j = 0; j < BF.cols(); ++j) {
                boundary_indices.insert(BF(i, j));
            }
        }
    }

    ~Impl() {}

    void reset() { V_curr = V_orig; }

    Mesh toMesh() const {
        Mesh m;
        m.vertices.resize(V_curr.rows());
        for (int i = 0; i < V_curr.rows(); ++i) {
            m.vertices[i].x = V_curr(i, 0);
            m.vertices[i].y = V_curr(i, 1);
            m.vertices[i].z = (slim_dim == 3) ? V_curr(i, 2) : 0.0;
        }
        m.elements = original_elements;
        m.verts_per_element = verts_per_element;
        return m;
    }

    StepResult createStepResult(int step, double t) const {
        StepResult sr;
        sr.step = step;
        sr.t = t;
        sr.energy = slim_data.energy;
        sr.valid = V_curr.allFinite();
        if (sr.valid) sr.mesh = toMesh();
        return sr;
    }

    Result deform(const std::map<int, Point>& point_targets, int iterations, bool fix_boundary, bool warm_start) {
        Result res = {};

        if (V_orig.rows() == 0) return res;

        prepareVcurr(warm_start);
        auto [b, bc] = assembleConstraints(point_targets, fix_boundary);
        executeSolver(b, bc, iterations);
        applyHardConstraints(b, bc);

        res.residual_drift = calculateResidualDrift(b, bc);
        res.energy = slim_data.energy;
        res.status = V_curr.allFinite() ? 1 : -1;
        res.valid = V_curr.allFinite();

        if (res.valid) {
            res.mesh = toMesh();
        } else {
            reset();
        }
        return res;
    }

public:
    void computeSteps(const std::map<int, Point>& point_targets, int num_steps, int iterations_per_step, bool fix_boundary) {
        step_results.clear();
        cancel_computation = false;
        if (V_orig.rows() == 0 || num_steps <= 0) return;

        prev_positions = V_orig;
        Eigen::MatrixXd orig_pos = V_orig;

        for (int step = 0; step < num_steps; ++step) {
            if (cancel_computation) break;

            double t = (step + 1) / (double)num_steps;
            auto targets = interpolateTargets(point_targets, orig_pos, t);
            auto [b, bc] = assembleConstraints(targets, fix_boundary);

            prepareVcurr(step > 0);
            executeSolver(b, bc, iterations_per_step);

            step_results.push_back(createStepResult(step, t));

            if (step > 0 && hasConverged()) break;
        }
    }

    bool hasConverged() const {
        if (prev_positions.rows() == 0 || V_curr.rows() == 0) return false;
        int rows = std::min(prev_positions.rows(), V_curr.rows());
        double max_movement = (V_curr.topRows(rows) - prev_positions.topRows(rows)).lpNorm<Eigen::Infinity>();
        return max_movement < movement_threshold;
    }

    StepResult popLatest() {
        if (step_results.empty()) return {};
        StepResult result = step_results.back();
        step_results.clear();
        return result;
    }

    void computeStepsAsync(const std::map<int, Point>& point_targets, int num_steps, int iterations_per_step, bool fix_boundary) {
        if (computing.load()) return;
        cancel_computation = false;
        computing = true;
        compute_thread = std::thread([this, point_targets, num_steps, iterations_per_step, fix_boundary]() {
            try {
                computeSteps(point_targets, num_steps, iterations_per_step, fix_boundary);
            } catch (...) {
            }
            computing = false;
        });
    }

    void abort() {
        cancel_computation = true;
    }

    StepResult getStep(int step) const {
        if (step >= 0 && step < (int)step_results.size()) {
            return step_results[step];
        }
        return {};
    }

    int numSteps() const { return (int)step_results.size(); }

    void clearSteps() { step_results.clear(); }

    void setMovementThreshold(double threshold) { movement_threshold = threshold; }

    double getMovementThreshold() const { return movement_threshold; }

    bool hasSteps() const { return !step_results.empty(); }

    bool isComputing() const { return computing; }

    void waitForCompletion() {
        if (compute_thread.joinable()) compute_thread.join();
    }

private:
    void prepareVcurr(bool warm_start) {
        if (!warm_start || V_curr.cols() != slim_dim) {
            V_curr = V_orig;
            if (slim_dim == 2) V_curr.conservativeResize(V_orig.rows(), 2);
        }
    }

    std::pair<Eigen::VectorXi, Eigen::MatrixXd> assembleConstraints(const std::map<int, Point>& point_targets, bool fix_boundary) {
        std::map<int, Point> targets = point_targets;
        if (fix_boundary) {
            for (int b_idx : boundary_indices) {
                if (!targets.count(b_idx)) {
                    targets[b_idx] = {V_orig(b_idx, 0), V_orig(b_idx, 1), V_orig(b_idx, 2)};
                }
            }
        }

        Eigen::VectorXi b(targets.size());
        Eigen::MatrixXd bc(targets.size(), slim_dim);
        int i = 0;
        for (auto& [idx, p] : targets) {
            b(i) = idx;
            bc(i, 0) = p.x;
            bc(i, 1) = p.y;
            if (slim_dim == 3) bc(i, 2) = p.z;
            ++i;
        }
        return {b, bc};
    }

    std::map<int, Point> interpolateTargets(const std::map<int, Point>& targets, const Eigen::MatrixXd& orig, double t) const {
        std::map<int, Point> interp;
        for (auto& [idx, target] : targets) {
            interp[idx] = {
                orig(idx, 0) + t * (target.x - orig(idx, 0)),
                orig(idx, 1) + t * (target.y - orig(idx, 1)),
                (slim_dim == 3) ? (orig(idx, 2) + t * (target.z - orig(idx, 2))) : 0.0
            };
        }
        return interp;
    }

    void executeSolver(const Eigen::VectorXi& b, const Eigen::MatrixXd& bc, int iterations) {
        bool changed = !precomputed || b.size() != last_b.size() ||
                       (precomputed && (b - last_b).any()) ||
                       energy_type != last_energy;

        if (changed) {
            igl::slim_precompute(V_orig, F, V_curr, slim_data, toSlimEnergy(energy_type), b, bc, 1e12);
            last_b = b;
            last_energy = energy_type;
            precomputed = true;
        } else {
            slim_data.bc = bc;
        }
        V_curr = igl::slim_solve(slim_data, iterations);
    }

    double calculateResidualDrift(const Eigen::VectorXi& b, const Eigen::MatrixXd& bc) const {
        double max_drift = 0;
        for (int j = 0; j < b.size(); ++j) {
            int idx = b(j);
            double dist = (V_curr.row(idx) - bc.row(j)).norm();
            if (dist > max_drift) max_drift = dist;
        }
        return max_drift;
    }

    void applyHardConstraints(const Eigen::VectorXi& b, const Eigen::MatrixXd& bc) {
        for (int j = 0; j < b.size(); ++j) {
            V_curr.row(b(j)) = bc.row(j);
        }
    }

public:
    std::vector<double> calculateDistances(const Mesh& mesh) const {
        if (mesh.vertices.size() != (size_t)V_orig.rows()) return {};
        std::vector<double> distances;
        for (size_t i = 0; i < mesh.vertices.size(); ++i) {
            double dist = std::sqrt(std::pow(mesh.vertices[i].x - V_orig(i, 0), 2) +
                                    std::pow(mesh.vertices[i].y - V_orig(i, 1), 2) +
                                    std::pow(mesh.vertices[i].z - V_orig(i, 2), 2));
            distances.push_back(dist);
        }
        return distances;
    }

    std::vector<int> getBoundaryIndices() const {
        return std::vector<int>(boundary_indices.begin(), boundary_indices.end());
    }
};

MeshDeformation2D::MeshDeformation2D(const Mesh& mesh, EnergyType energyType) {
    pImpl = new Impl(mesh, energyType);
}

MeshDeformation2D::~MeshDeformation2D() {
    if (pImpl) {
        pImpl->cancel_computation = true;
        if (pImpl->compute_thread.joinable()) {
            pImpl->compute_thread.join();
        }
        delete pImpl;
        pImpl = nullptr;
    }
}

MeshDeformation2D::Result MeshDeformation2D::deform(const std::map<int, Point>& point_targets, int iterations, bool fix_boundary, bool warm_start) {
    return pImpl->deform(point_targets, iterations, fix_boundary, warm_start);
}

void MeshDeformation2D::reset() {
    pImpl->reset();
}

std::vector<double> MeshDeformation2D::calculateDistances(const Mesh& deformedMesh) {
    return pImpl->calculateDistances(deformedMesh);
}

std::vector<int> MeshDeformation2D::getBoundaryIndices() const {
    return pImpl->getBoundaryIndices();
}

void MeshDeformation2D::computeSteps(const std::map<int, Point>& point_targets, int num_steps, int iterations_per_step, bool fix_boundary) {
    pImpl->computeSteps(point_targets, num_steps, iterations_per_step, fix_boundary);
}

MeshDeformation2D::StepResult MeshDeformation2D::getStep(int step) const {
    return pImpl->getStep(step);
}

int MeshDeformation2D::numSteps() const {
    return pImpl->numSteps();
}

void MeshDeformation2D::clearSteps() {
    pImpl->clearSteps();
}

void MeshDeformation2D::setMovementThreshold(double threshold) {
    pImpl->setMovementThreshold(threshold);
}

double MeshDeformation2D::getMovementThreshold() const {
    return pImpl->getMovementThreshold();
}

MeshDeformation2D::StepResult MeshDeformation2D::popLatest() {
    return pImpl->popLatest();
}

bool MeshDeformation2D::hasSteps() const {
    return pImpl->hasSteps();
}

void MeshDeformation2D::computeStepsAsync(const std::map<int, Point>& point_targets, int num_steps, int iterations_per_step, bool fix_boundary) {
    pImpl->computeStepsAsync(point_targets, num_steps, iterations_per_step, fix_boundary);
}

bool MeshDeformation2D::isComputing() const {
    return pImpl->isComputing();
}

void MeshDeformation2D::waitForCompletion() {
    pImpl->waitForCompletion();
}

void MeshDeformation2D::abort() {
    pImpl->abort();
}
