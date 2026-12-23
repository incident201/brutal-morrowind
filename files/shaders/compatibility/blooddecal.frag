#version 120
#include "lib/core/fragment.h.glsl"
uniform vec2 screenRes;
uniform float near;
uniform float far;
#include "fog.glsl"
uniform sampler2D diffuseMap;
uniform float bloodScale;
uniform bool bloodFeather;
uniform bool bloodFogPass;
uniform float heldGripFade;
varying vec2 bloodUV;
varying vec3 bloodViewPos;
varying vec3 bloodParameters;
void main()
{
    // A growing pool uses the same projected geometry throughout.
    float scale = bloodScale > 0.0 ? bloodScale : 1.0;
    vec4 stain = texture2D(diffuseMap, vec2(0.5) + (bloodUV - vec2(0.5)) / scale);
    stain.a *= (1.0 - clamp(heldGripFade,0.0,1.0)) * clamp(getMaterial().diffuse.a,0.0,1.0)
        * (1.0 - clamp(bloodParameters.r,0.0,1.0)) * bloodParameters.b;
    // DecalModulate textures can have an opaque neutral background. Ignore
    // that background (including compression noise) before tinting dry blood.
    vec3 fromNeutral = abs(stain.rgb - vec3(128.0 / 255.0));
    float contrast = max(max(fromNeutral.r, fromNeutral.g), fromNeutral.b);
    stain.a *= smoothstep(2.0 / 255.0, 10.0 / 255.0, contrast);
    if (bloodFeather)
    {
        // Leave a gradual edge even when the decal texture reaches its border.
        vec2 edge = min(bloodUV, vec2(1.0) - bloodUV);
        vec2 feather = smoothstep(vec2(0.0), vec2(0.22, 0.13), edge);
        stain.a *= feather.x * feather.y;
    }
    // Dried blood is darker and browner than a fresh smear.
    stain.rgb = mix(stain.rgb, stain.rgb * vec3(0.62, 0.5, 0.42), clamp(bloodParameters.g,0.0,1.0));
    // Source DecalModulate uses DST_COLOR + SRC_COLOR (OUT = 2 * SRC * DST).
    // RGB128 is the neutral value in the original 8-bit textures. Respect alpha
    // even when transparent edge pixels contain saturated blood colours.
    vec3 modulation = vec3(0.5) + (stain.rgb - vec3(128.0 / 255.0)) * stain.a;
    vec3 factor = 2.0 * modulation;
    float visibility;
    vec3 fogVeil;
    computeFog(bloodViewPos, length(bloodViewPos), bloodViewPos.z, near, far, visibility, fogVeil);
    // The framebuffer already holds DST = visibility * surface + fogVeil.
    // Pass 1 (DST_COLOR, SRC_COLOR) multiplies DST by factor, darkening both
    // the surface and the fog in front of it. Pass 2 (ONE, ONE) restores
    // (1 - factor) * fogVeil so the result matches visibility * (factor * surface) + fogVeil.
    // Bright specular texels (factor > 1) fade their excess directly by visibility.
    vec3 effectiveFactor = min(factor, vec3(1.0)) + max(factor - vec3(1.0), vec3(0.0)) * visibility;
    if (bloodFogPass)
        gl_FragData[0] = vec4(max(vec3(0.0), vec3(1.0) - effectiveFactor) * fogVeil, 0.0);
    else
        gl_FragData[0] = vec4(0.5 * effectiveFactor, 0.0);
}
