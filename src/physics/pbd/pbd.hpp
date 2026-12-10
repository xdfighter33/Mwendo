#ifndef METALPHYSICSENGINE_PBD_HPP
#define METALPHYSICSENGINE_PBD_HPP
#include <vector>
#include <set>
#include <algorithm>
#include <cmath>
#include <map>
#include <iostream>
#include <simd/simd.h>
#include "mesh/mesh.hpp"

inline constexpr unsigned solverIterations = 8;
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



struct BendingConstraints {
    std::vector<uint32_t> particleA;
    std::vector<uint32_t> particleB;
    std::vector<uint32_t> particleC;
    std::vector<uint32_t> particleD;
    std::vector<float> stiffness;
    std::vector<float> restAngle;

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


inline BendingConstraints buildBendingConstraints(
    const MeshData& mesh, const std::vector<simd_float3>& positions) {
    if (mesh.indices.size() % 3 != 0)
        throw std::invalid_argument("Bending constraints require triangle indices");
    std::map<std::pair<uint32_t, uint32_t>, std::vector<uint32_t>> oppositeVertices;
    for (std::size_t t = 0; t < mesh.indices.size(); t += 3) {
        uint32_t ids[3];
        for (unsigned j = 0; j < 3; ++j) {
            const auto render = mesh.indices[t + j];
            if (render >= mesh.renderToParticle.size())
                throw std::out_of_range("Missing render-to-particle mapping");
            ids[j] = mesh.renderToParticle[render];
            if (ids[j] >= positions.size())
                throw std::out_of_range("Bending particle index out of range");
        }
        const auto normal = simd_cross(positions[ids[1]] - positions[ids[0]],
                                       positions[ids[2]] - positions[ids[0]]);
        if (simd_length_squared(normal) == 0) continue;
        for (unsigned j = 0; j < 3; ++j) {
            const auto edge = std::minmax(ids[j], ids[(j + 1) % 3]);
            oppositeVertices[edge].push_back(ids[(j + 2) % 3]);
        }
    }

    BendingConstraints result;
    for (const auto& [edge, opposite] : oppositeVertices) {
        if (opposite.size() != 2 || opposite[0] == opposite[1]) continue;
        const auto [a, b] = edge;
        const auto axis = positions[b] - positions[a];
        // Orient the faces across the shared edge so a flat hinge has angle zero.
        const auto n1 = simd_normalize(simd_cross(axis, positions[opposite[0]] - positions[a]));
        const auto n2 = simd_normalize(simd_cross(positions[opposite[1]] - positions[a], axis));

        //Converting stiffness per step to per iteration
        const float stepStiffness = 0.9f;
        const float iterationStiffness = (1.0f - std::pow(1.0f-stepStiffness, 1.0f/solverIterations));
        result.particleA.push_back(a);
        result.particleB.push_back(b);
        result.particleC.push_back(opposite[0]);
        result.particleD.push_back(opposite[1]);
        result.restAngle.push_back(std::acos(std::clamp(simd_dot(n1, n2), -1.0f, 1.0f)));
        result.stiffness.push_back(iterationStiffness);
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