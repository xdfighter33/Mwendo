#include <metal_stdlib>
using namespace metal;

kernel void resetContactCount(device atomic_uint* count [[buffer(8)]]) {
    atomic_store_explicit(count, 0u, memory_order_relaxed);
}

// Dispatch exactly one thread per particle. One plane means at most one
// contact per particle, so the list cannot exceed its particle-count capacity.
kernel void generateGroundContacts(
    device const float3* predicted [[buffer(0)]],
    device const float* inverseMass [[buffer(1)]],
    device uint* particleIndex [[buffer(2)]],
    device float* normalX [[buffer(3)]],
    device float* normalY [[buffer(4)]],
    device float* normalZ [[buffer(5)]],
    device float* planeOffset [[buffer(6)]],
    device float* radius [[buffer(7)]],
    device atomic_uint* count [[buffer(8)]],
    constant float2& ground [[buffer(9)]], // height, particle radius
    uint i [[thread_position_in_grid]])
{
    if (inverseMass[i] <= 0.0f || predicted[i].y - ground.y >= ground.x)
        return;
    uint slot = atomic_fetch_add_explicit(count, 1u, memory_order_relaxed);
    particleIndex[slot] = i;
    normalX[slot] = 0.0f;
    normalY[slot] = 1.0f;
    normalZ[slot] = 0.0f;
    planeOffset[slot] = ground.x;
    radius[slot] = ground.y;
}

kernel void solveContacts(
    device float3* predicted [[buffer(0)]],
    device const float* inverseMass [[buffer(1)]],
    device const uint* particleIndex [[buffer(2)]],
    device const float* normalX [[buffer(3)]],
    device const float* normalY [[buffer(4)]],
    device const float* normalZ [[buffer(5)]],
    device const float* planeOffset [[buffer(6)]],
    device const float* radius [[buffer(7)]],
    device atomic_uint* count [[buffer(8)]],
    uint slot [[thread_position_in_grid]])
{
    if (slot >= atomic_load_explicit(count, memory_order_relaxed)) return;
    uint i = particleIndex[slot];
    if (inverseMass[i] <= 0.0f) return;
    float3 normal(normalX[slot], normalY[slot], normalZ[slot]);
    float constraint = dot(normal, predicted[i]) - planeOffset[slot] - radius[slot];
    // Unit normals, one contact per particle: no concurrent position writes.
    if (constraint < 0.0f) predicted[i] -= constraint * normal;
}
