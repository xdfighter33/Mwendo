#include <metal_stdlib>
using namespace metal;

kernel void integrateParticles(
    device const float3* position [[buffer(0)]],
    device float3* predicted      [[buffer(1)]],
    device float3* oldPosition    [[buffer(2)]],
    device const float* inverseMass [[buffer(3)]],
    device float3* velocity       [[buffer(4)]],
    constant float& dt            [[buffer(5)]],
    uint i [[thread_position_in_grid]])
{
    oldPosition[i] = position[i];
    if (inverseMass[i] == 0.0f) {
        predicted[i] = position[i];
        velocity[i] = float3(0.0f);
        return;
    }

    const float3 gravity(0.0f, -9.0f, 0.0f);
    velocity[i] += gravity * dt;
    predicted[i] = position[i] + velocity[i] * dt;
}

kernel void reconstructVelocity(
    device const float3* startPosition  [[buffer(0)]],
    device const float3* solvedPosition [[buffer(1)]],
    device const float* inverseMass     [[buffer(3)]],
    device float3* velocity             [[buffer(4)]],
    constant float& timestepSeconds     [[buffer(5)]],
    uint particle [[thread_position_in_grid]])
{
    // Zero inverse mass means this particle is pinned.
    if (inverseMass[particle] == 0.0f) {
        velocity[particle] = float3(0.0f);
        return;
    }

    const float3 displacement = solvedPosition[particle] - startPosition[particle];
    velocity[particle] = displacement / timestepSeconds;
}
