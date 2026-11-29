#ifndef METALPHYSICSENGINE_PBD_HPP
#define METALPHYSICSENGINE_PBD_HPP
#include <vector>
#include <set>
#include <iostream>
#include <simd/simd.h>
#include "mesh/mesh.hpp"
struct Particle {
    std::vector<simd_float3> position;
    std::vector<simd_float3> velocity;
    std::vector<simd_float3> old_position;
    std::vector<float> inverse_mass;
};


// Contact Points
struct Contacts {
    std::vector<uint32_t> contactCount;
    std::vector<uint32_t> particleIndex;
    std::vector<float> normalX;
    std::vector<float> normalY;
    std::vector<float> normalZ;
    std::vector<float> planeOffset;
    std::vector<float> radius;
};


struct DistanceConstraints  {
    std::vector<uint32_t> particleA;
    std::vector<uint32_t> particleB;
    std::vector<float> restLength;
};

inline DistanceConstraints buildDistanceConstraints(
    const MeshData& mesh, const std::vector<simd_float3>& positions) {
    if (mesh.indices.size() % 3 != 0)
        throw std::invalid_argument("Distance constraints require triangle indices");
    std::set<std::pair<uint32_t, uint32_t>> edges;
    for (std::size_t t = 0; t < mesh.indices.size(); t += 3) {
        uint32_t ids[3];
        for (unsigned j = 0; j < 3; ++j) {
            const auto render = mesh.indices[t + j];
            if (render >= mesh.renderToParticle.size())
                throw std::out_of_range("Missing render-to-particle mapping");
            ids[j] = mesh.renderToParticle[render];
            if (ids[j] >= positions.size())
                throw std::out_of_range("Distance particle index out of range");
        }
        for (unsigned j = 0; j < 3; ++j) {
            auto a = ids[j], b = ids[(j + 1) % 3];
            if (a != b) edges.emplace(std::min(a, b), std::max(a, b));
        }
    }
    DistanceConstraints result;
    for (auto edge : edges) {
        result.particleA.push_back(edge.first);
        result.particleB.push_back(edge.second);
        result.restLength.push_back(simd_length(positions[edge.first] - positions[edge.second]));
    }
    return result;
}

struct Particle_pbd {
    std::vector<float> pos_x;
    std::vector<float> pos_y;
    std::vector<float> pos_z;

    std::vector<float> old_pos_x;
    std::vector<float> old_pos_y;
    std::vector<float> old_pos_z;

    std::vector<float> vel_x;
    std::vector<float> vel_y;
    std::vector<float> vel_z;

    std::vector<float> inverse_mass;

};

#endif