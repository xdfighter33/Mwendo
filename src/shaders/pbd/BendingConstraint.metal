#include <metal_stdlib>
using namespace metal;

kernel void BendingConstraint(
    device float3* predicted         [[buffer(0)]],
    device const float* inverseMass  [[buffer(1)]],
    device const uint* particleA     [[buffer(2)]],
    device const uint* particleB     [[buffer(3)]],
    device const uint* particleC     [[buffer(4)]],
    device const uint* particleD     [[buffer(5)]],
    device const float* stiffness    [[buffer(6)]],
    device const float* restAngle    [[buffer(7)]],
    device const uint& hingeCount    [[buffer(8)]])
{
    // One thread solves the hinges in order because neighboring hinges share particles.
    for (uint i = 0; i < hingeCount; ++i) {
        const uint a = particleA[i], b = particleB[i];
        const uint c = particleC[i], d = particleD[i];
        const float3 edge = predicted[b] - predicted[a];
        const float edgeLength = length(edge);
        if (edgeLength <= 1e-6f) continue;

        const float3 axis = edge / edgeLength;
        const float3 ac = predicted[c] - predicted[a];
        const float3 ad = predicted[d] - predicted[a];
        const float3 faceC = cross(axis, ac);
        const float3 faceD = cross(ad, axis);
        const float heightC = length(faceC), heightD = length(faceD);
        if (heightC <= 1e-6f || heightD <= 1e-6f) continue;

        const float3 normalC = faceC / heightC;
        const float3 normalD = faceD / heightD;
        const float angle = atan2(dot(axis, cross(normalC, normalD)), dot(normalC, normalD));
        // The builder stores an unsigned rest angle. Preserve the current fold direction.
        const float error = angle - (angle < 0.0f ? -restAngle[i] : restAngle[i]);

        const float3 gradC = -normalC / heightC;
        const float3 gradD = -normalD / heightD;
        const float3 gradB = -(dot(ac, axis) * gradC + dot(ad, axis) * gradD) / edgeLength;
        const float3 gradA = -(gradB + gradC + gradD);

        const float wa = inverseMass[a], wb = inverseMass[b];
        const float wc = inverseMass[c], wd = inverseMass[d];
        const float weight = wa * dot(gradA, gradA) + wb * dot(gradB, gradB)
                           + wc * dot(gradC, gradC) + wd * dot(gradD, gradD);
        if (weight <= 0.0f) continue;

        const float scale = -stiffness[i] * error / weight;
        predicted[a] += wa * scale * gradA;
        predicted[b] += wb * scale * gradB;
        predicted[c] += wc * scale * gradC;
        predicted[d] += wd * scale * gradD;
    }
}
