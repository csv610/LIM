#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <iostream>

/**
 * @brief A simple point structure for 3D coordinates.
 */
struct Point {
    double x, y, z;
};

/**
 * @brief A mesh structure using only standard C++ types.
 */
class Mesh {
public:
    std::vector<Point> vertices;
    std::vector<int> elements; // Flat indices (3 per triangle, 4 per tetrahedron)
    int verts_per_element;     // 3 for 2D, 4 for 3D

    /**
     * @brief Saves the mesh to an OFF file.
     * @param filename Path to the output file.
     * @return true if successful, false otherwise.
     */
    bool saveOFF(const std::string& filename) const {
        std::ofstream out(filename);
        if (!out.is_open()) {
            std::cerr << "Failed to open " << filename << " for writing." << std::endl;
            return false;
        }

        int num_elements = (int)elements.size() / verts_per_element;
        out << "OFF" << std::endl;
        out << vertices.size() << " " << num_elements << " 0" << std::endl;

        for (const auto& v : vertices) {
            out << v.x << " " << v.y << " " << v.z << std::endl;
        }

        for (int i = 0; i < num_elements; ++i) {
            out << verts_per_element;
            for (int j = 0; j < verts_per_element; ++j) {
                out << " " << elements[i * verts_per_element + j];
            }
            out << std::endl;
        }

        return true;
    }
};
