#ifndef LIB_LIGHT_UTIL
#define LIB_LIGHT_UTIL

#include "lib/light/struct.glsl"

uniform float clusterFar;

float fade(float x)
{
    x = clamp(x, 0.0, 1.0);
    x = 1.0 - x * x;
    x = 1.0 - x * x;
    return x;
}

float lambert(vec3 viewNormal, vec3 lightDir, vec3 viewDir)
{
    float lambert = dot(viewNormal, lightDir);
#ifndef GROUNDCOVER
    lambert = max(lambert, 0.0);
#else
    float eyeCosine = dot(viewNormal, viewDir);
    if (lambert < 0.0)
    {
        lambert = -lambert;
        eyeCosine = -eyeCosine;
    }
    lambert *= clamp(-8.0 * (1.0 - 0.3) * eyeCosine + 1.0, 0.3, 1.0);
#endif
    return lambert;
}

float specularIntensity(vec3 viewNormal, vec3 viewDir, float shininess, vec3 lightDir)
{
    if (dot(viewNormal, lightDir) > 0.0)
    {
        vec3 halfVec = normalize(lightDir - viewDir);
        float NdotH = max(dot(viewNormal, halfVec), 0.0);
        return pow(NdotH, shininess);
    }

    return 0.0;
}

float calcAttenuation(PointLight light, float dist) {
    float attenuation = 1.0 / (light.constant + light.linear * dist + light.quadratic * dist * dist);
    #if !@classicFalloff || @lightingMethodClustered
        // Fade illumination out to 0 when reaching the lights radius
        attenuation *= 1.0 - fade((dist / light.radius - 0.75) / 0.25);
    #endif
    return attenuation;
}

int getClusterTileIndex(vec2 screenRes, vec3 gridSize, float near, vec2 screenCoord, float viewSpaceZ) {
    float safeNear = max(near, 1e-4);
    float safeFar = max(clusterFar, safeNear * 1.0001);
    float depth = clamp(-viewSpaceZ, safeNear, safeFar);
    float maxZ = max(gridSize.z - 1.0, 0.0);
    int zTile = int(clamp(floor((log(depth / safeNear) * gridSize.z) / log(safeFar / safeNear)), 0.0, maxZ));
    vec2 tileSize = max(screenRes / vec2(gridSize.xy), vec2(1e-4));
    vec2 maxXY = max(gridSize.xy - vec2(1.0), vec2(0.0));
    ivec2 xyTile = ivec2(clamp(floor(screenCoord / tileSize), vec2(0.0), maxXY));
    int tileIndex = xyTile.x + (xyTile.y * int(gridSize.x)) + (zTile * int(gridSize.x) * int(gridSize.y));

    return tileIndex;
}

void calcDirectionalLighting(DirectionalLight light, vec3 viewDir, vec3 viewNormal, float shininess, inout vec3 diffuseLight, inout vec3 ambientLight, inout vec3 specularLight) {
    vec3 dir = normalize(light.position.xyz);
    ambientLight += light.ambient.xyz;
    diffuseLight += light.diffuse.xyz * lambert(viewNormal, dir, viewDir);
    specularLight += light.specular.xyz * specularIntensity(viewNormal, viewDir, shininess, dir);
}

// Ensure lights with bounds crossing the far cluster plane fade out.
// Without this there will be a hard cutoff where objects outside the cluster far plane are not lit.
float clusterFade(vec3 viewPos, float radius) {
#if @lightingMethodClustered
    float safeRadius = max(radius, 1e-4);
    return 1.0 - fade(clamp((-viewPos.z - (clusterFar - safeRadius)) / safeRadius, 0.0, 1.0));
#else
    return 1.0;
#endif
}

void calcPointLighting(PointLight light, vec3 viewDir, vec3 viewPos, vec3 viewNormal, float shininess, inout vec3 diffuseLight, inout vec3 ambientLight, inout vec3 specularLight) {
    if (light.radius <= 0.0)
        return;

    vec3 lightPos = light.position.xyz - viewPos;
    float lightDistance = length(lightPos);
    if (lightDistance <= 1e-6)
        return;

    // cull point lighting by radius, light is guaranteed to not fall outside this bound with our cutoff
#if !@classicFalloff
    if (lightDistance > light.radius)
        return;
#endif

    vec3 lightDir = lightPos / lightDistance;

    float attenuation = calcAttenuation(light, lightDistance) * clusterFade(viewPos, light.radius);

    diffuseLight += light.diffuse.xyz * lambert(viewNormal, lightDir, viewDir) * attenuation;
    ambientLight += light.ambient.xyz * attenuation;
    specularLight += light.specular.xyz * specularIntensity(viewNormal, viewDir, shininess, lightDir) * attenuation;
}

#endif
