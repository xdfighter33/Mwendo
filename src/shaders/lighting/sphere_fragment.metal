#include "cube_shared.metalh"

fragment float4 sphereFragment(CubeVertexOut in [[stage_in]],
                             constant CubeUniforms &uniforms [[buffer(2)]]) {
    float3 normal = normalize(in.normal);
    float3 lightDirection = normalize(float3(-2.5, 4.0, -1.0) - in.worldPosition);
    float3 viewDirection = normalize(uniforms.cameraPosition.xyz - in.worldPosition);
    float3 halfVector = normalize(lightDirection + viewDirection);
    float diffuse = max(dot(normal, lightDirection), 0.0);
    float3 reflectDir = reflect(-lightDirection,normal);
    float specular =  pow(max(dot(viewDirection, reflectDir), 0.0f), 32.0f);

    float3 baseColor = float3(0.92, 0.53, 0.82);

    float3 color = baseColor * diffuse + float3(0.95f) * specular;
    return float4(color, 1.0);
}
