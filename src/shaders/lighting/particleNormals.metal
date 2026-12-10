#include <metal_stdlib>
using namespace metal;

kernel void computeParticleNormals(device const float3* positions [[buffer(0)]],
                                   device const uint* offsets [[buffer(1)]],
                                   device const uint2* neighbors [[buffer(2)]],
                                   device float3* normals [[buffer(3)]],
                                   uint particle [[thread_position_in_grid]])
{
    float3 center = positions[particle];
    float3 sum = 0.0f;
    for (uint j = offsets[particle]; j < offsets[particle + 1]; ++j) {
        uint2 pair = neighbors[j];
        // Unnormalized cross products weight each face by its area.
        sum += cross(positions[pair.x] - center, positions[pair.y] - center);
    }
    normals[particle] = dot(sum, sum) > 0.0f ? normalize(sum) : float3(0, 1, 0);
}
