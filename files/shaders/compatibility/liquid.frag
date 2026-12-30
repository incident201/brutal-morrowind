#version 120

uniform vec2 screenRes;
uniform float near;
uniform float far;
uniform sampler2D liquidMask;

#include "lib/core/fragment.h.glsl"
#include "fog.glsl"

varying vec4 tint;
varying vec4 optics;
varying vec3 viewPos;
varying vec3 viewNormal;
varying vec2 shapeUv;

void main()
{
    vec3 V = normalize(-viewPos);
    float opacity = tint.a;
    vec3 N = viewNormal;
    vec3 color;
#if @liquidPass == 2
    vec4 mask = texture2D(liquidMask, shapeUv * 0.5 + 0.5);
    float haze = optics.w;
    opacity *= mix(mask.r, mask.b, haze);
    if (opacity < 0.003)
        discard;
    vec3 illumination = sun.ambient.rgb + sun.diffuse.rgb * 0.72;
    color = (tint.rgb * (0.9 + 0.3 * mask.g) + mask.g * (1.0 - haze) * optics.x) * illumination;
#else
#if @liquidPass == 3
    float r2 = dot(shapeUv, shapeUv);
    if (r2 >= 1.0)
        discard;
    N.z = sqrt(1.0 - r2);
    opacity *= 1.0 - smoothstep(0.88, 1.0, r2);
#endif
    N = normalize(N);
    if (dot(N,V) < 0.0)
        N = -N;
    float thickness = clamp(dot(N, V), 0.0, 1.0);
    float fresnel = 0.025 + 0.975 * pow(1.0 - thickness, 4.5);
    float gloss = optics.x;
    vec3 diffuse, ambient, specular;
    doLighting(gl_FragCoord.xy, viewPos, N, mix(10.0, 130.0, gloss * gloss), 1.0, diffuse, ambient, specular);
    vec3 scatter = mix(tint.rgb, tint.rgb * tint.rgb, thickness * 0.45);
    vec3 R = reflect(-V,N);
    // A broad sky reflection and a narrow highlight, with no scene colour copy.
    vec3 reflectLight = ambient * (0.45 + 0.7 * smoothstep(-0.3, 0.5, R.y)) + sun.diffuse.rgb * 0.36;
    float shine = pow(max(dot(N, normalize(V + normalize(sun.position.xyz))), 0.0), 8.0 + 104.0 * gloss);
    vec3 glint = min(vec3(2.4), specular * (0.55 + 1.35 * gloss) + sun.diffuse.rgb * (shine * 0.75 * gloss));
    color = scatter * (ambient + diffuse * 0.74 + sun.diffuse.rgb * (0.17 * thickness));
    color = mix(color, reflectLight, min(0.92, fresnel + 0.085 * gloss)) + glint;
    float sheen = clamp(fresnel + dot(glint, vec3(0.28)), 0.0, 1.0);
    opacity *= mix(0.38 + 0.38 * thickness, 1.0, max(opacity * opacity, sheen));
    opacity += (1.0 - opacity) * sheen * min(1.0, tint.a * 2.0);
#endif
    color += tint.rgb * optics.y;
    color += vec3(1.35, 0.39, 0.045) * optics.z;
    gl_FragData[0] = applyFogAtPos(vec4(color, opacity), viewPos, near, far);
}
