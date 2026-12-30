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
varying vec4 drainage;
varying vec3 runoff;

// Evaluate smooth angular harmonics without a seam at +/- pi. A pool has
// a few broad lobes. A tiny bead needs a much simpler, rounded silhouette.
vec2 turn(vec2 a, vec2 b)
{
    return vec2(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x);
}

float outline(vec2 p, vec2 axis)
{
    float r = length(p);
    vec2 a = p / max(r, 0.0001);
    vec2 b = turn(a, a);
    vec2 c = turn(a, b);
    vec2 e = turn(b, c);
    vec2 g = turn(b, e);
    float broad = 0.092 * dot(b, axis) + 0.065 * dot(c, axis.yx);
    float lobes = (0.054 + 0.013 * axis.y) * dot(e, turn(axis, axis)) + 0.024 * g.y;
    return r / (0.955 + broad + lobes);
}

vec3 edge(float d)
{
    float aa = clamp(0.82 * fwidth(d), 0.016, 0.36);
    return vec3(d, aa, 1.0 - smoothstep(1.0 - aa, 1.0 + aa, d));
}

// Keep a translucent wet footprint after mobile volume drains out of it.
// The same function supplies the masks for overlapping stamps.
vec3 pool(vec2 uv, float phase, float flow)
{
    vec2 axis = vec2(cos(phase), sin(phase));
    if (flow == 0.0)
        return edge(outline(uv, axis));
    float thin = 1.0 - drainage.w;
    // Let a broad, damp impact fan gather towards the downhill channel.
    // Only the path actually supported by the surface can extend it.
    float pinch = smoothstep(-0.27, 0.92, uv.x);
    vec2 p = uv;
    p.y += flow * (0.044 * sin(5.3 * uv.x + phase) + 0.021 * cos(11.1 * uv.x - phase));
    p.x -= flow * (0.08 + 0.077 * thin);
    p /= mix(vec2(1.0), vec2(0.88 - 0.11 * thin, 0.94 - (0.58 + 0.14 * thin) * pinch), flow);
    vec3 sheet = edge(outline(p, axis));
    float ripple = sin(uv.y * 15.0 + sin(uv.x * 4.0 + phase)) * cos(uv.y * 10.0 - uv.x * 3.0);
    float density = 0.22 + 0.56 * drainage.w + 0.49 * pinch + 0.09 * ripple;
    float residue = 1.0 - smoothstep(0.51, 1.07, outline(uv, axis) + 0.05 * ripple);
    float envelope = 1.0 - 0.77 * smoothstep(0.30, 1.08, sheet.x);
    sheet.z = max(0.23 * flow * residue, sheet.z * mix(1.0, min(density, 1.0) * envelope, flow));
    return sheet;
}

float coverAlpha(vec4 other, float flow, inout float rim)
{
    if (other.z == 0.0)
        return 0.0;
    vec3 sampleFilm = pool(other.xy, abs(other.z) - 1.0, flow);
    rim *= mix(1.0, smoothstep(0.89, 1.08, sampleFilm.x), min(1.0, other.w * 5.0));
    return other.z < 0.0 ? 0.0 : other.w * sampleFilm.z;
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
    vec2 uv = vec2(trail ? max(0.0, shapeUv.x - front) * tip * 0.75 : shapeUv.x, shapeUv.y);
    // Round the advancing tip. The static edge is pinned to the wet surface.
    float reach = wetState.z;
    float pooling = 0.0;
    float path = 0.0;
    float fresh = 0.0;
    float feed = 0.0;
    if (trail)
    {
        float along = clamp(wetState.z / max(0.0001, wetState.z + footprint.w), 0.0, 1.0);
        glow = mix(optics.z, glow, along);
        opacity = mix(optics.w, opacity, along);
        path = drainage.x + along;
        float localAge = mix(runoff.x, runoff.y, along);
        fresh = 1.0 - smoothstep(0.05, 0.48 + 0.64 * drainage.w, localAge);
        if (coverA.z > 0.0)
            feed = drainage.y * (1.0 - smoothstep(0.36, 1.12, length(coverA.xy)));
        float stem = (0.205 + 0.19 * drainage.w) * (1.0 + 0.22 * sin(path * 1.15) + 0.14 * cos(path * 1.77));
        // The simulation already tapers the supported width with volume.
        // Keep only small local variations on top of that envelope.
        float width = 0.71 + 0.17 * drainage.w + 0.079 * sin(path * 0.79) + 0.047 * sin(path * 2.17);
        stem = mix(stem, mix(width, 0.96, feed), runoff.z);
        pooling = tip * smoothstep(0.0, 1.0, along) * smoothstep(front - 0.66, front + 0.19, shapeUv.x);
        reach = stem * mix(wetState.w, 1.0, along) * (1.0 + pooling * (0.11 * fresh - 0.12));
        uv.y += runoff.z * (0.083 * sin(0.47 * path) + 0.018 * sin(1.94 * path));
    }
    vec3 area = trail ? edge(length(uv) / reach) : pool(uv / reach, phase, drainage.x);
    float d = area.x, aa = area.y, coverage = area.z;
    float rim = smoothstep(0.87, 1.04, d) * (1.0 - smoothstep(0.045, 0.23, aa));
    if (!trail)
        rim *= (1.0 - smoothstep(1.0, 1.06, d)) * (1.0 - 0.69 * drainage.x * (1.0 - drainage.w));
    float covered = coverAlpha(coverA, drainage.y, rim);
    covered = max(covered, coverAlpha(coverB, drainage.z, rim));
    // With source-over blending, contribute only the missing opacity.
    // Coincident wet footprints produce max(a,b) instead of a+b-a*b.
    opacity = max(0.0, opacity * coverage - covered) / max(0.0001, 1.0 - covered);
    if (trail)
    {
        // A thin film remains pinned to the surface behind the front.
        // Taper its cross-section instead of rendering a constant solid tube.
        float shoulder = 1.0 - smoothstep(0.05, 1.07, d);
        float density = 0.56 + 0.30 * drainage.w + 0.28 * fresh + 0.12 * feed;
        opacity *= mix(1.0, min(1.0, density) * (0.27 + 0.73 * shoulder), runoff.z);
        // Different clipped triangles can round the signed distance to
        // opposite sides of zero in distant cells. Share a narrow band
        // across the bisector and contribute only the remaining opacity.
        vec2 distances = vec2(wetState.z, footprint.w);
        vec2 band = clamp(fwidth(distances), 0.06, 0.45);
        vec2 weights = smoothstep(-band, band, distances);
        // The channel emerges from within the impact film. Do not start
        // with a hard, bright cut at the first sample of a drained pool.
        if (coverA.z > 0.0 && drainage.y > 0.0)
            opacity *= smoothstep(0.26, 0.86, length(coverA.xy));
        opacity *= weights.x / max(0.0001, 1.0 - opacity * (1.0 - weights.x));
        opacity *= mix(weights.y, 1.0, tip);
    }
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
    float wave = trail ? 0.5 * sin(path * 1.47) : sin(shapeUv.x * 3.1 + phase) * cos(shapeUv.y * 2.7 - phase);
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
    float glimmer = smoothstep(-0.4, 0.9, sin((trail ? 2.1 * path : dot(shapeUv, vec2(13.0, 9.0)) + phase) + 2.0 * wave));
    sheen += bead * smoothstep(0.24, 0.90, glint) * (0.36 + 1.30 * glimmer + 0.29 * wave);
    if (trail)
    {
        // A narrow line along one shoulder of a rivulet can catch
        // the light even when the meniscus itself is sub-pixel.
        float glancing = 1.0 - smoothstep(0.0, 0.32 + aa, abs(uv.y / reach - 0.54));
        sheen += glancing * (0.13 + glimmer * 0.55) * (1.0 - 0.48 * pooling);
    }
    else if (drainage.x > 0.0)
    {
        // A few broken glints along the film. Warp the local slopes with
        // two different scales so they do not form parallel stripes.
        float ripple = sin(uv.y * 10.1 + 1.2 * phase + 2.3 * wave);
        float bend = sin(uv.x * 6.7 + 2.1 * ripple + phase);
        float ridge = sin(uv.y * 16.0 + 2.7 * bend + 3.2 * dot(B, V) - phase);
        float catchLight = smoothstep(0.52, 1.0, ridge) * smoothstep(0.04, 0.91, glimmer + 0.29 * ripple);
        sheen += drainage.x * (0.034 + 0.47 * catchLight) * (1.0 - smoothstep(0.48, 1.06, d));
    }
    sheen *= 1.0 - 0.78 * min(glow, 1.0);
    float highlight = trail ? 1.0 : mix(0.25, 1.0, smoothstep(0.012, 0.095, footprint.y));
    color += (min(vec3(1.2), specular * (1.35 * optics.x)) * highlight
        + reflection * (0.048 + (0.85 * fresnel + sheen) * optics.x)) * moisture;
    float thickness = 0.82 + 0.15 * wave;
    if (trail)
    {
        float channel = 1.0 - smoothstep(0.0, 0.57, abs(uv.y / reach + 0.27 * sin(0.58 * path)));
        float fluid = 0.38 + 0.37 * fresh + 0.08 * feed + drainage.w * 0.25;
        fluid += 0.34 * channel + 0.10 * sin(0.54 * path + 3.2 * uv.y) - 0.045 * cos(1.05 * path);
        thickness += 0.19 * pooling - 0.12 * (1.0 - pooling) * (0.5 - wave);
        thickness = mix(thickness, fluid + 0.11 * pooling * fresh, runoff.z);
    }
    else
    {
        float vertical = smoothstep(-0.44, 0.43, uv.x);
        float channels = sin(uv.y * 21.0 + 1.8 * wave + phase) * cos(uv.x * 6.0 - phase);
        thickness *= mix(1.0, 0.52 + 0.52 * vertical + 0.19 * channels, drainage.x);
    }
    thickness *= 1.0 - 0.62 * smoothstep(0.23, 1.0, d);
    color += tint.rgb * optics.y + vec3(1.47, 0.39 + 0.10 * thickness, 0.038) * glow * thickness;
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
#if @liquidPass == 0
    // Trace an approximate second interface through the drop. Keep the
    // actual scene visible through blending, without a framebuffer copy.
    if (shapeUv.x > 0.0)
    {
        vec3 into = refract(-V, N, 0.75);
        vec3 inward = 2.0 * dot(N, into) * into - N;
        vec3 outRay = refract(into, inward, 1.33);
        float horizon = (mat3(osg_ViewMatrixInverse) * outRay).z;
        float window = smoothstep(-0.35, 0.34, horizon);
        float edgeLight = (1.0 - smoothstep(0.02, 0.33, abs(horizon))) * thickness;
        vec3 transmitted = (ambient + 0.31 * sun.diffuse.rgb) * mix(tint.rgb, vec3(1.0), window * 0.66);
        float volume = shapeUv.x * (1.0 - fresnel) * (1.0 - opacity * opacity);
        color = mix(color, transmitted * (0.32 + 0.68 * window + edgeLight * gloss), 0.82 * volume);
        // Sky reflected off the back of a curved lobe remains visible
        // when the transmitted ray points at the dark ground.
        float flash = (1.0 - smoothstep(0.0, 0.31, abs((mat3(osg_ViewMatrixInverse) * R).z - 0.36)));
        color += (glint * 0.75 + reflectLight * (0.10 + 0.62 * flash) * gloss) * volume;
        opacity *= 1.0 - 0.44 * volume * (1.0 - sheen);
    }
#endif
    opacity *= mix(0.38 + 0.38 * thickness, 1.0, max(opacity * opacity, sheen));
    opacity += (1.0 - opacity) * sheen * min(1.0, tint.a * 2.0);
#endif
#if @liquidPass != 4
    color += tint.rgb * optics.y;
    color += vec3(1.35, 0.39, 0.045) * optics.z;
#endif
    gl_FragData[0] = applyFogAtPos(vec4(color, opacity), viewPos, near, far);
}
