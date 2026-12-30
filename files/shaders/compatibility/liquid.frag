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
varying vec4 coverA;
varying vec4 coverB;

// Evaluate smooth angular harmonics without a seam at +/- pi. A pool has
// a few broad lobes. A tiny bead needs a much simpler, rounded silhouette.
vec2 turn(vec2 a, vec2 b)
{
    return vec2(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x);
}

float poolDistance(vec2 uv, float phase)
{
    float r = length(uv);
    vec2 a = uv / max(r, 0.0001);
    vec2 b = turn(a, a);
    vec2 c = turn(a, b);
    vec2 e = turn(b, c);
    vec2 g = turn(b, e);
    vec2 axis = vec2(cos(phase), sin(phase));
    float broad = 0.092 * dot(b, axis) + 0.065 * dot(c, axis.yx);
    float lobes = (0.054 + 0.013 * axis.y) * dot(e, turn(axis, axis)) + 0.024 * g.y;
    return r / (0.955 + broad + lobes);
}

float coverAlpha(vec4 other, inout float rim)
{
    if (other.z == 0.0)
        return 0.0;
    float d = poolDistance(other.xy, abs(other.z) - 1.0);
    float aa = clamp(0.82 * fwidth(d), 0.016, 0.36);
    rim *= mix(1.0, smoothstep(0.89, 1.08, d), min(1.0, other.w * 5.0));
    return other.z < 0.0 ? 0.0 : other.w * (1.0 - smoothstep(1.0 - aa, 1.0 + aa, d));
}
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
    float moisture = wetState.x;
    float glow = wetState.y;
    float halfLength = footprint.x;
    bool trail = halfLength > 0.0;
    float phase = trail ? 0.0 : wetState.w;
    float tip = trail ? footprint.z : 0.0;
    float front = halfLength * mix(1.0, 2.0 * footprint.y - 1.0, tip);
    vec2 uv = vec2(trail ? max(0.0, shapeUv.x - front) * tip : shapeUv.x, shapeUv.y);
    // Round the advancing tip. The static edge is pinned to the wet surface.
    float reach = wetState.z;
    if (trail)
    {
        float along = clamp(wetState.z / max(0.0001, wetState.z + footprint.w), 0.0, 1.0);
        glow = mix(optics.z, glow, along);
        opacity = mix(optics.w, opacity, along);
        reach = 0.54 * mix(wetState.w, 1.0, along) + 0.46 * tip * smoothstep(front - 0.66, front, shapeUv.x);
    }
    float d = (trail ? length(uv) : poolDistance(uv, phase)) / reach;
    float aa = clamp(0.82 * fwidth(d), 0.016, 0.36);
    float coverage = 1.0 - smoothstep(1.0 - aa, 1.0 + aa, d);
    // Both sides use the same world-space joint. Exactly one side owns
    // a point on the cut, including on a curved path.
    if (trail && (wetState.z < 0.0 || (tip < 0.5 && footprint.w <= 0.0)))
        coverage = 0.0;
    float rim = smoothstep(0.87, 1.04, d) * (1.0 - smoothstep(0.045, 0.23, aa));
    float covered = coverAlpha(coverA, rim);
    covered = max(covered, coverAlpha(coverB, rim));
    // With source-over blending, contribute only the missing opacity.
    // Coincident wet footprints produce max(a,b) instead of a+b-a*b.
    opacity = max(0.0, opacity * coverage - covered) / max(0.0001, 1.0 - covered);
    N = normalize(N);
    if (dot(N,V) < 0.0)
        N = -N;
    // Derive the local basis from projected coordinates, including slopes.
    vec3 dp1 = dFdx(viewPos), dp2 = dFdy(viewPos);
    vec2 st1 = dFdx(shapeUv), st2 = dFdy(shapeUv);
    if (opacity < 0.002)
        discard;
    vec3 T = dp1 * st2.y - dp2 * st1.y;
    T *= inversesqrt(max(1.e-10, dot(T,T))) * sign(st1.x * st2.y - st1.y * st2.x);
    vec3 B = cross(N, T);
    float wave = trail ? 0.0 : sin(shapeUv.x * 3.1 + phase) * cos(shapeUv.y * 2.7 - phase);
    float radius = length(uv);
    vec3 radial = (T * uv.x + B * uv.y) / max(radius, 0.001);
    float crest = 0.0;
    if (!trail && footprint.w > 0.0)
    {
        float distance = radius * footprint.y;
        float t = footprint.z;
        float slope = sin(68.0 * distance - 20.0 * t + 1.7 * wave)
            + 0.48 * sin(109.0 * distance - 31.0 * t - 0.9 * wave + 2.4 * uv.x);
        float atten = smoothstep(0.0, 0.028, distance) * (1.0 - smoothstep(0.075, 0.34, distance));
        float breakup = 0.64 + 0.34 * sin(uv.y * 8.0 + 1.6 * wave + t * 5.0);
        crest = slope * footprint.w * atten * breakup * (1.0 - smoothstep(0.72, 1.0, d));
    }
    float lip = rim * (0.30 + 0.14 * wave);
    N = normalize(N + radial * ((lip + crest * 0.19) * moisture)
        + (T * wave + B * (0.6 - wave)) * (0.037 * moisture));
    float fresnel = pow(1.0 - max(0.0, dot(N,V)), 4.0);
    vec3 diffuse, ambient, specular;
    doLighting(gl_FragCoord.xy, viewPos, N, mix(8.0, 96.0, optics.x), 1.0, diffuse, ambient, specular);
    // The thin meniscus catches the sky on a small part of the contour.
    // Use world up so that pitching the camera does not rotate the sky.
    vec3 reflected = mat3(osg_ViewMatrixInverse) * reflect(-V, N);
    float sky = smoothstep(-0.15, 0.68, reflected.z);
    vec3 reflection = ambient * (0.67 + 0.55 * sky) + sun.diffuse.rgb * (0.17 + 0.32 * sky);
    color = tint.rgb * (ambient + diffuse) * (0.27 - 0.11 * moisture);
    float glint = max(0.0, -dot(radial, V) + 0.23 + 0.17 * wave);
    float bead = rim * (1.0 - smoothstep(0.933 - aa, 0.975 + aa, d));
    float sheen = glint * (lip * 1.05 + max(0.0, crest) * 0.44) + abs(crest) * 0.044;
    sheen += bead * smoothstep(0.24, 0.90, glint) * (1.9 + wave);
    color += (specular * (1.35 * optics.x) + reflection * (0.048 + (0.85 * fresnel + sheen) * optics.x)) * moisture;
    float thickness = (1.0 - rim * 0.48) * (0.84 + 0.16 * wave);
    color += tint.rgb * optics.y + vec3(1.45, 0.46, 0.045) * glow * thickness;
#elif @liquidPass == 2
    vec4 mask = texture2D(liquidMask, shapeUv * 0.5 + 0.5, -0.75);
    float haze = optics.w;
    // At a few pixels across, the lowest mip levels average in the
    // transparent border. Keep elongated highlights tapered at both ends.
    float r2 = dot(shapeUv, shapeUv);
    opacity *= mix(mask.r, mask.b, haze) * (1.0 - smoothstep(0.38, 1.0, r2));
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
    float sky = smoothstep(-0.3, 0.5, (mat3(osg_ViewMatrixInverse) * R).z);
    vec3 reflectLight = ambient * (0.45 + 0.7 * sky) + sun.diffuse.rgb * 0.36;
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
