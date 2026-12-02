#include <metal_stdlib>
using namespace metal;

kernel void DistanceConstraint(
    device float3* predicted          [[buffer(0)]],
    device const float* inverseMass   [[buffer(1)]],
    device const uint* particleA      [[buffer(2)]],
    device const uint* particleB      [[buffer(3)]],
    device const float* restLength    [[buffer(4)]],
    device const uint& edgeCount      [[buffer(5)]])
{
    for (uint edge = 0; edge < edgeCount; ++edge) {
        const uint a = particleA[edge];
        const uint b = particleB[edge];
        const float wa = inverseMass[a];
        const float wb = inverseMass[b];
        const float totalWeight = wa + wb;
        if (totalWeight <= 0.0f) continue;

        const float3 delta = predicted[b] - predicted[a];
        const float distance = length(delta);
        if (distance <= 1e-6f) continue;

        const float error = distance - restLength[edge];
        const float3 correction = (error / distance) * delta;

        predicted[a] += (wa / totalWeight) * correction;
        predicted[b] -= (wb / totalWeight) * correction;
    }
}