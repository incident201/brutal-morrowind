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
#if @liquidPass == 4
varying vec4 wetState;
varying vec4 footprint;
#endif

void main()
{
    vec3 V = normalize(-viewPos);
    float opacity = tint.a;
    vec3 N = viewNormal;
    vec3 color;
#if @liquidPass == 5
    color = tint.rgb;
#elif @liquidPass == 4
    float age = wetState.x;
    float glow = wetState.y;
    float phase = wetState.w;
    float halfLength = footprint.x;
    bool trail = halfLength > 0.0;
    float tip = footprint.z;
    float front = halfLength * mix(1.0, 2.0 * footprint.y - 1.0, tip);
    vec2 uv = vec2(trail ? max(0.0, shapeUv.x - front) * tip : shapeUv.x, shapeUv.y);
    if (!trail)
        uv.y *= 1.12 + 0.22 * sin(phase * 2.0);
    // A broken meniscus and a thicker leading edge on a running film.
    float reach = trail ? 0.54 + 0.46 * tip * smoothstep(front - 0.66, front, shapeUv.x) :
        0.23 + 0.77 * wetState.z;
    float wave = sin(shapeUv.x * 6.7 + phase) * sin(shapeUv.y * 5.3 - phase);
    float edge = 0.13 * wave + 0.085 * sin(shapeUv.x * 3.0 - shapeUv.y * 2.0 + phase)
        + 0.06 * sin(16.0 * shapeUv.y + 11.0 * shapeUv.x + wave * 2.0)
        + 0.027 * sin(28.0 * shapeUv.y - 51.0 * shapeUv.x + phase);
    float d = length(uv) / reach + edge * (trail ? 0.39 : 1.0);
    float aa = clamp(fwidth(d), 0.025, 0.22);
    float coverage = 1.0 - smoothstep(1.0 - aa, 1.0 + aa, d);
    if (trail)
    {
        float join = min(0.18, halfLength * 0.55);
        coverage *= smoothstep(-halfLength - join, -halfLength + join, shapeUv.x);
        coverage *= 1.0 - (1.0 - tip) * smoothstep(halfLength - join, halfLength + join, shapeUv.x);
    }
    float moisture = optics.w * (1.0 - smoothstep(0.03, 0.8, age));
    float rim = smoothstep(0.76, 0.99, d);
    N = normalize(N);
    if (dot(N,V) < 0.0)
        N = -N;
    // Derive the local basis from projected coordinates, including slopes.
    vec3 dp1 = dFdx(viewPos), dp2 = dFdy(viewPos);
    vec2 st1 = dFdx(shapeUv), st2 = dFdy(shapeUv);
    if (coverage < 0.004)
        discard;
    vec3 T = dp1 * st2.y - dp2 * st1.y;
    T *= inversesqrt(max(1.e-10, dot(T,T))) * sign(st1.x * st2.y - st1.y * st2.x);
    vec3 B = cross(N, T);
    N = normalize(N + (T * uv.x + B * uv.y) * (rim * 0.19 * moisture)
        + (T * wave + B * edge) * (0.055 * moisture));
    float fresnel = pow(1.0 - max(0.0, dot(N,V)), 4.0);
    vec3 diffuse, ambient, specular;
    doLighting(gl_FragCoord.xy, viewPos, N, mix(8.0, 96.0, optics.x), 1.0, diffuse, ambient, specular);
    vec3 reflection = ambient + sun.diffuse.rgb * 0.45;
    color = tint.rgb * (ambient + diffuse) * (0.32 - 0.16 * moisture);
    color += (specular * 1.35 + reflection * (0.055 + 0.65 * fresnel + 0.13 * rim)) * moisture;
    color += tint.rgb * optics.y + vec3(1.5, 0.37, 0.03) * glow * (1.0 + 0.14 * wave);
    float fade = 1.0 - smoothstep(0.44, 1.0, age);
    opacity *= coverage * max(fade, glow) * (0.53 + 0.23 * moisture + 0.17 * rim);
    opacity = min(1.0, opacity * (1.0 + 0.55 * glow));
#elif @liquidPass == 2
    vec4 mask = texture2D(liquidMask, shapeUv * 0.5 + 0.5);
    float haze = optics.w;
    opacity *= mix(mask.r, mask.b, haze);
    if (opacity < 0.003)
        discard;
    vec3 illumination = sun.ambient.rgb + sun.diffuse.rgb * 0.72;
    color = (tint.rgb * (0.9 + 0.3 * mask.g) + mask.g * (1.0 - haze) * optics.x) * illumination;
#else
#if @liquidPass == 1
    // Closed liquid necks need one interface. The open crown is two sided.
    if (optics.w > 0.5 && !gl_FrontFacing)
        discard;
#endif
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
#if @liquidPass != 4
    color += tint.rgb * optics.y;
    color += vec3(1.35, 0.39, 0.045) * optics.z;
#endif
    gl_FragData[0] = applyFogAtPos(vec4(color, opacity), viewPos, near, far);
}
