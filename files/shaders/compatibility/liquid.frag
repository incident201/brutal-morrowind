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
#if @liquidPass == 4 || @liquidPass == 1
// A footprint can straddle the shore even when its centre is dry.
// The shared transparent bin deliberately overlaps the water plane.
// End the film itself there, allowing for the small depth bias.
float exposedFilm()
{
    if (!waterEnabled)
        return 1.0;
    float z = (osg_ViewMatrixInverse * vec4(viewPos, 1.0)).z;
    return smoothstep(0.14, 0.52, z - waterHeight);
}
#endif
#if @liquidPass == 1
varying vec3 coatingCoords;
#endif

// The same medium is seen on a receiver, at a lip and in flight.
// In particular, skipping the lens on a tiny drop must not turn its
// transmitted background into opaque, diffusely lit pigment.
vec3 wetTint(float depth)
{
    return tint.rgb * (0.27 - 0.11 * depth);
}

vec3 bodyTint(float thickness, float dense)
{
    vec3 pigment = mix(tint.rgb, tint.rgb * tint.rgb, thickness * 0.45);
    return mix(wetTint(thickness), pigment, dense);
}

vec3 skyLight(vec3 ambient, float sky)
{
    return ambient * (0.67 + 0.55 * sky) + sun.diffuse.rgb * (0.17 + 0.32 * sky);
}

#if @liquidPass == 0 || @liquidPass == 1 || @liquidPass == 4
#include "lib/view/depth.glsl"

uniform bool liquidRefraction;
uniform mat4 projectionMatrix;

// Project a displacement in view space onto the resolved opaque scene.
vec2 pixelScale()
{
    return 0.5 * screenRes * vec2(projectionMatrix[0][0], projectionMatrix[1][1]) / max(near, -viewPos.z);
}

vec2 displace(vec3 ray, vec2 scale)
{
    return (ray.xy - ray.z * viewPos.xy / viewPos.z) * scale;
}

#endif
#if @liquidPass == 0 || @liquidPass == 1
// Manual bilinear filtering rejects foreground texels individually. A
// rejected sample leaves the original scene visible at that weight.
vec4 lensTap(vec2 pixel)
{
    vec2 uv = pixel / screenRes;
    float z = linearizeDepth(sampleOpaqueDepthTex(uv).r, near, far);
    float weight = smoothstep(0.0, 0.4, z + viewPos.z);
    return vec4(sampleOpaqueColorTex(uv).rgb, 1.0) * weight;
}

vec4 throughDrop(vec3 V, vec3 N, float radius, float fresnel)
{
    if (radius <= 0.0 || !liquidRefraction || isReflection)
        return vec4(0.0);
    vec2 scale = pixelScale();
    float size = radius * scale.y;
    float amount = smoothstep(10.0, 20.0, size) * (1.0 - fresnel)
        * smoothstep(0.0, 0.56, tint.a) * (1.0 - smoothstep(0.78, 1.0, tint.a));
    if (amount < 0.005)
        return vec4(0.0);

    // Approximate the second interface by the local radius of the lobe
    // or stream. Bound the exit ray as it leaves the available screen data.
    vec3 inside = refract(-V, N, 0.75);
    float chord = -2.0 * dot(N, inside);
    vec3 back = -chord * inside - N;
    vec3 outside = refract(inside, back, 1.33333);
    float sceneZ = linearizeDepth(sampleOpaqueDepthTex(gl_FragCoord.xy / screenRes).r, near, far);
    float gap = max(0.0, sceneZ + viewPos.z);
    vec3 travel = inside * min(radius * chord, gap);
    travel += outside * clamp((gap + travel.z) / max(0.20, -outside.z), 0.0, 22.0 * radius);
    vec2 offset = displace(travel, scale) * (-viewPos.z / max(near, -viewPos.z - travel.z));
    vec2 pixel = gl_FragCoord.xy + offset;
    vec2 border = min(pixel, screenRes - pixel);
    // Both texel centres of the bilinear footprint must be on screen.
    amount *= smoothstep(0.5, 7.0, min(border.x, border.y));
    if (amount < 0.005)
        return vec4(0.0);
    vec2 lower = floor(pixel - 0.5) + 0.5;
    vec2 w = pixel - lower;
    vec4 lo = mix(lensTap(lower), lensTap(lower + vec2(1, 0)), w.x);
    vec4 hi = mix(lensTap(lower + vec2(0, 1)), lensTap(lower + vec2(1, 1)), w.x);
    return amount * mix(lo, hi, w.y);
}
#endif
#if @liquidPass == 4
#include "shadows_fragment.glsl"
varying vec4 wetState;
varying vec4 footprint;
varying vec4 coverA;
varying vec4 coverB;
varying vec4 drainage;
varying vec4 runoff;
varying vec4 course;
uniform sampler2D liquidSections;
uniform vec2 sectionCoords;
uniform bool liquidReflection;

// Trace a short segment only for visible, glossy film. q is travelled
// distance divided by view depth, so the samples form a straight line
// on screen even at shallow incidence. No extra scene pass or history.
vec4 filmReflection(vec3 V, vec3 N, vec3 plane, float pixels, float wet, float depth)
{
    float facing = dot(plane, V);
    if (!liquidReflection || isReflection || pixels < 42.0 || footprint.y < 0.17
        || wet < 0.08 || facing > 0.92 || facing < 0.025 || plane.z < -0.02)
        return vec4(0.0);
    float confidence = smoothstep(42.0, 80.0, pixels) * smoothstep(0.17, 0.30, footprint.y)
        * (1.0 - smoothstep(0.75, 0.92, facing)) * smoothstep(0.025, 0.09, facing);
    if (confidence < 0.01)
        return vec4(0.0);
    vec3 R = reflect(-V, normalize(mix(plane, N, 0.36)));
    float incidence = dot(plane, R);
    if (incidence < 0.025)
        return vec4(0.0);
    vec2 uv = gl_FragCoord.xy / screenRes;
    vec2 slope = 0.5 * vec2(projectionMatrix[0][0], projectionMatrix[1][1]) * R.xy + (uv - 0.5) * R.z;
    vec2 border = mix(uv, 1.0 - uv, step(vec2(0.0), slope)) - 1.0 / screenRes;
    vec2 last = border / max(vec2(0.0001), abs(slope));
    const float limit = 700.0; // world units
    float end = min(min(last.x, last.y), limit / max(near, depth - limit * R.z));
    if (end < 0.01)
        return vec4(0.0);
    float previous = 0.0;
    for (int i = 1; i <= 6; ++i)
    {
        float u = float(i) / 6.0;
        float q = end * u * (0.50 + 0.50 * u);
        float z = depth / (1.0 + q * R.z);
        if (z <= near)
            break;
        float opaque = linearizeDepth(sampleOpaqueDepthTex(uv + slope * q).r, near, far);
        if (opaque <= z)
        {
            // A long step can see the torso across the silhouette of a
            // nearer leg. Spend one extra depth tap only at a crossing.
            float mid = 0.5 * (previous + q);
            float centre = depth / (1.0 + mid * R.z);
            float value = linearizeDepth(sampleOpaqueDepthTex(uv + slope * mid).r, near, far);
            if (value <= centre)
            {
                q = mid;
                z = centre;
                opaque = value;
            }
            // Refine against a locally upright surface such as a post or
            // an actor. A foreground occluder cannot seed a distant hit.
            vec3 tangent = R - incidence * plane;
            float along = dot(viewPos * (depth / -viewPos.z), tangent) / max(0.001, dot(tangent, tangent));
            float distance = (opaque / z - 1.0) * along + q * opaque;
            float hit = distance / max(near, depth - R.z * distance);
            if (hit <= 0.0 || hit < previous - 0.04 || hit > end)
                return vec4(0.0);
            vec2 pixel = (uv + slope * hit) * screenRes;
            vec2 room = min(pixel, screenRes - pixel);
            confidence *= smoothstep(1.0, 22.0, min(room.x, room.y));
            vec2 sampleUv = (floor(pixel) + 0.5) / screenRes;
            float scene = linearizeDepth(sampleOpaqueDepthTex(sampleUv).r, near, far);
            float ray = depth - R.z * distance;
            float error = abs(scene - ray);
            confidence *= 1.0 - smoothstep(0.5 + 0.006 * ray, 1.0 + 0.037 * ray, error);
            confidence *= smoothstep(0.3, 3.0, incidence * distance)
                * (1.0 - smoothstep(0.65 * limit, limit, distance));
            if (confidence < 0.01)
                return vec4(0.0);
            return vec4(sampleOpaqueColorTex(sampleUv).rgb, confidence * wet);
        }
        previous = q;
    }
    return vec4(0.0);
}

// Always fetch at texel centres. A colour filtered across a depth edge
// could otherwise bring part of a nearby actor into the wet surface.
vec4 filmTap(vec2 offset, vec2 dz, float receiverZ)
{
    vec2 uv = (gl_FragCoord.xy + offset) / screenRes;
    float z = linearizeDepth(sampleOpaqueDepthTex(uv).r, near, far);
    float error = abs(z - receiverZ + dot(dz, offset));
    float weight = 1.0 - smoothstep(0.32, 0.82, error);
    return vec4(sampleOpaqueColorTex(uv).rgb, 1.0) * weight;
}

vec4 throughFilm(vec4 lit, vec3 N, vec3 plane, vec3 V, float height, vec2 dz, float density, float pixels, float receiverZ)
{
    if (pixels <= 16.0 || runoff.w >= 1.0 || !liquidRefraction || isReflection)
        return lit;
    vec2 scale = pixelScale();
    // The filter extends two pixels on either side of the visible film.
    vec2 border = min(gl_FragCoord.xy, screenRes - gl_FragCoord.xy);
    float amount = smoothstep(2.0, 5.0, min(border.x, border.y))
        * smoothstep(16.0, 32.0, pixels) * smoothstep(0.025, 0.71, height * scale.y)
        * (1.0 - runoff.w) * (1.0 - density) * min(1.9, 0.82 / max(density, 0.01));
    if (amount < 0.01)
        return lit;

    // Intersect the refracted ray with the receiver. A short four-tap
    // filter spreads transmitted light around the point of incidence.
    vec3 ray = refract(-V, N, 0.75);
    vec2 offset = displace(ray * (height / max(0.20, -dot(ray, plane))), scale);
    vec2 w = clamp(0.5 + 0.25 * offset, vec2(0.0), vec2(1.0));
    vec4 a = mix(filmTap(vec2(-2, -2), dz, receiverZ), filmTap(vec2(2, -2), dz, receiverZ), w.x);
    vec4 b = mix(filmTap(vec2(-2, 2), dz, receiverZ), filmTap(vec2(2, 2), dz, receiverZ), w.x);
    // The overlap and join weights above are already source-over weights.
    // Replace transmitted radiance without modifying those weights again.
    // Both samples include scene fog, so only their difference is added.
    vec4 background = mix(a, b, w.y);
    vec3 base = sampleOpaqueColorTex(gl_FragCoord.xy / screenRes).rgb;
    lit.rgb = max(vec3(0.0), lit.rgb + amount * (background.rgb - base * background.a));
    return lit;
}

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
vec3 pool(vec2 uv, float phase, float flow, float travel)
{
    vec2 axis = vec2(cos(phase), sin(phase));
    if (flow == 0.0)
        return edge(outline(uv, axis));
    // The thin film is drawn down into a sloping fan. Capillary pinning
    // keeps a faint, wider wet edge where the original splash stopped.
    float thin = 1.0 - drainage.w;
    float pinch = smoothstep(-0.06, 0.90, uv.x);
    vec2 p = uv;
    // A broad fan drains toward +x. Restrict its uphill reach while
    // leaving a thin residue at the original crest.
    float bias = 0.34 * flow * smoothstep(0.15, 2.0, travel);
    p.x = (p.x - bias) / (1.0 - bias);
    p.y += flow * (0.055 * sin(4.7 * uv.x + phase) + 0.046 * axis.x);
    p.x -= flow * (0.08 + 0.12 * thin + 0.13 * axis.y * uv.y
        + 0.097 * sin(8.7 * uv.y + phase) + 0.046 * cos(15.1 * uv.y + phase));
    p /= mix(vec2(1.0), vec2(0.86 - 0.16 * thin, 0.92 - (0.56 + 0.14 * thin) * pinch), flow);
    vec3 sheet = edge(outline(p, axis));
    float density = 0.47 + 0.33 * drainage.w + 0.23 * pinch;
    float residue = 1.0 - smoothstep(0.81, 1.08, outline(uv, axis));
    float retained = (1.0 - smoothstep(0.76, 1.03, sheet.x)) * density;
    sheet.z = mix(sheet.z, max(0.12 * residue, retained), flow);
    return sheet;
}

// At the hinge keep exactly the footprint on the upper face. Below
// it gravity draws the sheet into a thinner, slightly asymmetric fan.
// The same mask is used to uncover the simulated path leaving the fan.
float overLip(inout vec3 area, float phase)
{
    float fall = max(0.0, course.y);
    float side = course.z;
    float pulled = -course.x * fall * (1.0 - 0.46 * drainage.w);
    float bend = smoothstep(0.0, 0.13, pulled);
    float pin = 1.0 + 0.17 * sin(7.4 * side + phase) + 0.10 * cos(15.6 * side - phase);
    float t = pulled * pin;
    float width = 0.092 + 0.085 * drainage.w + 1.10 / (1.0 + t * (16.0 + 113.0 * t));
    float centre = bend * (0.024 * sin(6.7 * fall + phase) + 0.014 * cos(13.0 * fall - phase));
    float d = abs(side - centre) / width;
    float mobile = 1.0 - smoothstep(0.36, 1.12, d);
    float stain = 0.085 * (1.0 - smoothstep(0.6, 1.05, area.x));
    area.z *= mix(1.0, stain + (0.84 + 0.07 * drainage.w) * mobile, bend);
    // Let the measured rivulet take over the free end. Its leading tip
    // interpolates at the speed actually reached by the film.
    float front = min(course.w, 0.36);
    area.z *= 1.0 - smoothstep(0.55 * front + 0.015, front + 0.078, fall);
    area.x = mix(area.x, max(area.x, d), bend);
    return bend;
}

float coverAlpha(vec4 other, float flow, bool lip, inout float rim)
{
    // Older neighbours only suppress the rim. They cannot change
    // the opacity or lighting in the interior of a newer footprint.
    if (other.z == 0.0 || other.w <= 0.0 || (other.z < 0.0 && rim == 0.0))
        return 0.0;
    float travel = floor(abs(other.z) / 8.0) / 32.0;
    float phase = mod(abs(other.z), 8.0) - 1.0;
    vec3 sampleFilm = pool(other.xy, phase, flow, travel);
    if (lip)
        overLip(sampleFilm, phase);
    rim *= mix(1.0, smoothstep(0.89, 1.08, sampleFilm.x), min(1.0, other.w * 5.0));
    return other.z < 0.0 ? 0.0 : other.w * sampleFilm.z;
}

float channelWidth(float path, float feed)
{
    float width = 0.48 + 0.21 * drainage.w + 0.082 * sin(path * 1.17) + 0.052 * sin(path * 1.98);
    return mix(width, 0.99, feed);
}

float channelOffset(float path)
{
    return 0.126 * sin(0.47 * path) + 0.042 * cos(1.52 * path);
}

const float neckStart = 0.09;
const vec2 channelTransition = vec2(0.87, 1.15);

// Evaluate the measured channel in the same coordinates as the impact.
// Take the smooth union before evaluating thickness, normal and lighting.
float joinChannel(inout vec3 area, inout float fresh, inout float glow)
{
    vec4 section = texture2D(liquidSections, vec2(clamp(min(shapeUv.x, course.y) * sectionCoords.x
        + sectionCoords.y, sectionCoords.y, 1.0 - sectionCoords.y), course.x));
    float path = wetState.w + section.w;
    float age = max(0.0, course.z - section.z);
    float feed = 1.0 - smoothstep(0.36, 1.12, length(shapeUv));
    float width = channelWidth(path, feed) * section.y;
    float forward = max(0.0, shapeUv.x - course.y);
    float side = shapeUv.y - section.x + channelOffset(path) * section.y;
    float front = smoothstep(course.y - 0.08, course.y + 0.02, shapeUv.x);
    width = max(0.001, mix(width, 0.94 * section.y, front));
    float d = length(vec2(forward * 0.75, side)) / width;
    float neck = smoothstep(neckStart, 0.60, shapeUv.x) * smoothstep(0.04, 0.38, course.y);
    float channel = 1.0 - smoothstep(0.06, 1.05, d);
    float young = 1.0 - smoothstep(0.05, 0.48 + 0.64 * drainage.w, age);
    float density = min(1.0, 0.46 + 0.24 * drainage.w + 0.30 * young + 0.17 * feed + 0.10 * front);
    float alpha = neck * density * (0.44 + 0.56 * channel) * edge(d).z;
    float intersection = min(area.z, alpha);
    area.z = min(1.0, max(area.z, alpha) + 0.28 * intersection);
    float join = neck * (1.0 - smoothstep(0.67, 1.22, d));
    float overlap = max(0.0, 0.57 - abs(area.x - d));
    area.x = mix(area.x, min(area.x, d) - overlap * overlap / (4.0 * 0.57), join);
    fresh = mix(fresh, young, join);
    glow = mix(glow, optics.z * (1.0 - smoothstep(0.0, optics.w, age)), join);
    return channel * neck;
}
#endif

#if @liquidPass == 1
// Coordinates belong to the triangles in the contact pose. The cloth can
// fold, turn or leave the view without sliding under a world-space mask.
vec4 movingFilm(vec3 V)
{
    vec2 p = coatingCoords.xy;
    float age = shapeUv.x;
    float wet = shapeUv.y * exposedFilm();
    float seed = -2.0 - optics.w;
    float size = mix(0.25, 1.0, smoothstep(0.0, 0.16, age));
    float gravity = smoothstep(0.04, 0.92, age);
    vec2 q = p / size;
    q.y -= 0.13 * gravity;
    q.x += 0.037 * sin(7.7 * q.y + seed) + 0.031 * sin(9.2 * q.x + 2.4 * q.y);
    float streak = q.x * 21.0 + 0.41 * sin(q.y * 7.0 + seed) + 1.52 * sin(7.5 * q.x + 0.9 * q.y);
    float ribs = 0.5 + 0.5 * sin(streak + seed + 0.35 * sin(q.x * 35.0 - q.y * 2.3));
    float down = smoothstep(0.0, 0.87, q.y) * gravity;
    q.y /= 0.79 + down * (0.25 + 0.45 * ribs * ribs);
    float depth = coatingCoords.z;
    float distance = length(vec3(q, depth * 1.08));
    float border = 1.0 - smoothstep(0.62, 1.04, distance);
    float contact = border * (1.0 - smoothstep(0.28, 0.55, depth));
    float pixel = max(length(dFdx(p)), length(dFdy(p)));
    // Warp the sampling lattice and stagger columns. Small pools slide
    // and collect in the wet channels for the first few seconds.
    float slide = min(age, 3.8);
    vec2 grid = vec2(p.x * 7.8 + .35 * sin(4.0 * p.y + p.x * 3.1), p.y * 6.2) + seed;
    grid.y += 0.87 * sin(floor(grid.x) * 2.47 + seed) + 0.21 * sin(grid.x * 1.71);
    grid.y -= (0.32 + .26 * sin(floor(grid.x) * 3.77)) * slide;
    vec2 cell = floor(grid);
    vec3 hash = fract(vec3(cell.xyx) * vec3(0.1031, 0.11369, 0.13787));
    hash += dot(hash, hash.yzx + 19.19);
    vec3 random = fract((hash.xxy + hash.yxx) * hash.zyx);
    vec2 bulb = fract(grid) - (0.2 + 0.6 * random.xy);
    float radius = 0.045 + 0.126 * random.z * random.z;
    bulb /= radius;
    float bead = (1.0 - smoothstep(0.0, 1.38, dot(bulb, bulb)))
        * smoothstep(0.28, 0.71, random.z) * (1.0 - smoothstep(0.005, 0.022, pixel));
    float pulse = 0.5 + 0.5 * cos(8.7 * p.y - slide * 5.2 + 1.7 * sin(7.0 * p.x) + 0.73 * cos(streak));
    float fade = 1.0 - smoothstep(0.72, 4.2, age);
    float rivulet = pow(ribs, 7.0) * (0.54 + 0.46 * down) * (0.35 + 0.65 * pulse);
    // The impact pushes a broad front down the surface. The remaining
    // mobile layer narrows towards the three drainage locations.
    vec3 lanes = vec3(-0.41, 0.06, 0.43);
    vec3 phase = vec3(3.2, 0.1, 5.1) + seed;
    vec3 run = vec3(0.89, 1.16, 0.98);
    vec3 y = (p.y + .22) / (run + .22);
    vec3 x = p.x - lanes * (0.75 + 0.25 * y)
        + (1.0 - clamp(y, 0.0, 1.0)) * (0.048 * sin(phase + 8.6*y) + 0.023 * cos(phase + 15.0*y));
    vec3 globs = 0.5 + 0.5 * cos(y * 10.1 - slide * vec3(14.1, 11.6, 12.8) + phase);
    vec3 spread = (0.023 + globs * 0.044) * (1.0 - 0.46 * smoothstep(0.1, 1.0, y));
    vec3 sheets = exp(-x*x / (spread*spread))
        * (1.0 - smoothstep(0.95, 1.1, y)) * (0.27 + 0.73 * globs);
    float flow = dot(sheets, vec3(1.0)) * smoothstep(-0.26, 0.18, p.y) * fade;
    float front = 1.0 - smoothstep(0.0, 0.42, abs(q.y - 0.13 - 1.75 * gravity));
    float surface = (0.10 * pulse + 0.22 * rivulet + bead * 0.32 + flow * 0.42 + 0.11 * front) * contact;
    vec2 slope = vec2(dFdx(surface), dFdy(surface)) / max(0.045, pixel * 17.0);
    vec3 N = normalize(viewNormal);
    // At a folded hem, keep the wet sheen on the visible face. The bias
    // used to avoid z-fighting should never expose its reverse side.
    contact *= smoothstep(-0.02, 0.28, dot(N, V));
    if (contact * wet < 0.004)
        discard;
    N = normalize(N - vec3(clamp(slope, vec2(-0.74), vec2(0.74)), 0.0));
    vec3 diffuse, ambient, specular;
    float gloss = optics.x;
    doLighting(gl_FragCoord.xy, viewPos, N, 35.0 + 145.0 * gloss, 1.0, diffuse, ambient, specular);
    vec3 R = reflect(-V,N);
    float facing = clamp(dot(N, V), 0.0, 1.0);
    float sky = smoothstep(-0.12, 0.67, (mat3(osg_ViewMatrixInverse) * R).z);
    float fresnel = 0.028 + 0.42 * pow(1.0 - facing, 4.0);
    float enamel = smoothstep(0.78, 1.0, tint.a);
    vec3 film = mix(wetTint(facing) * 0.32, tint.rgb * 0.95, enamel) * (ambient + diffuse * 0.7);
    vec3 reflection = skyLight(ambient, sky);
    float shine = pow(max(dot(N, normalize(V + normalize(sun.position.xyz))), 0.0), 72.0);
    float glint = min(1.0, 0.31 * bead + 0.35 * rivulet + 0.16 * length(slope) + 0.66 * flow);
    float gleam = 0.10 + 0.13 * pulse + 0.16 * front + 0.25 * sky * sky;
    film += (reflection * (fresnel + gleam * (0.36 + 0.64 * fade) + glint * (0.29 + 0.46 * sky))
        + min(vec3(0.47), specular * (0.32 + 0.58 * glint)) + sun.diffuse.rgb * shine * 0.38) * gloss;
    film += tint.rgb * optics.y + vec3(1.35, 0.39, 0.045) * optics.z;
    float opacity = contact * wet * tint.a * (0.78 + 0.21 * enamel + 0.51 * glint + 0.27 * fresnel);
    return applyFogAtPos(vec4(film, min(1.0, opacity)), viewPos, near, far);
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
    float slope = trail ? runoff.z : drainage.x;
    float grade = trail ? slope : runoff.z;
    float phase = trail ? 0.0 : wetState.w;
    float tip = trail ? footprint.z : 0.0;
    float front = halfLength * mix(1.0, 2.0 * footprint.y - 1.0, tip);
    vec2 uv = vec2(trail ? max(0.0, shapeUv.x - front) * tip * 0.75 : shapeUv.x, shapeUv.y);
    // Round the advancing tip. The static edge is pinned to the wet surface.
    float reach = wetState.z;
    // The projected receiver includes space for a growing pool. Keep the
    // anti-aliased contour and its derivative neighbours, but stop empty
    // fragments before evaluating the two overlapping pools and normals.
    // The largest flat outline is 1.203 radii with at most 36% AA padding.
    vec2 st1 = dFdx(shapeUv), st2 = dFdy(shapeUv);
    vec2 closest = max(vec2(0.0), abs(shapeUv) - abs(st1) - abs(st2));
    if (!trail && drainage.x == 0.0 && course.x <= 0.0 && dot(closest, closest) > 2.73 * reach * reach)
        discard;
    // A measured rivulet and its parent share one transition interval.
    // Outside it only one of the two projections can contribute. Retain
    // a derivative halo where the masks cross.
    bool sampleChannel = false;
    if (course.x > 0.0)
    {
        float margin = 2.0 * fwidth(course.w);
        if (trail ? course.w + margin < channelTransition.x : course.w - margin > channelTransition.y)
            discard;
        // The channel contributes only downstream of the neck.
        sampleChannel = !trail && course.w + margin > neckStart;
    }
    float pooling = 0.0;
    float path = 0.0;
    float fresh = 1.0 - smoothstep(0.08, 0.54 + 0.67 * drainage.w, runoff.y);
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
        stem = mix(stem, channelWidth(path, feed), runoff.z);
        pooling = tip * smoothstep(0.0, 1.0, along) * smoothstep(front - 0.77, front + 0.18, shapeUv.x);
        reach = mix(stem, 0.94, pooling) * mix(wetState.w, 1.0, along);
        uv.y += runoff.z * channelOffset(path);
    }
    float travel = floor(32.0 * max(0.0, footprint.y - 0.45) + 0.5) / 32.0;
    vec3 area = trail ? edge(length(uv) / reach) : pool(uv / reach, phase, drainage.x, travel);
    if (course.x < 0.0 && !trail)
        slope = overLip(area, phase);
    float channel = 0.0;
    if (sampleChannel)
        channel = joinChannel(area, fresh, glow);
    float d = area.x, aa = area.y, coverage = area.z;
    // A draining footprint may retain a thin stain beyond its mobile
    // front. Test the final coverage, including that residue and the
    // channel, before evaluating neighbours and relief.
    if (coverage == 0.0 && aa < 0.25 && d > 1.07 + 3.0 * aa)
        discard;
    if (trail)
    {
        float shoulder = 1.0 - smoothstep(0.07, 1.05, d);
        float density = 0.46 + 0.24 * drainage.w + 0.30 * fresh + 0.17 * feed + 0.10 * pooling;
        coverage *= mix(1.0, clamp(density, 0.27, 1.0) * (0.44 + 0.56 * shoulder), slope);
    }
    float rim = smoothstep(0.87, 1.04, d) * (1.0 - smoothstep(0.045, 0.23, aa));
    if (!trail)
        rim *= (1.0 - smoothstep(1.0, 1.06, d)) * (1.0 - 0.69 * drainage.x * (1.0 - drainage.w));
    // The parent and its joined trail already share the same envelope.
    // As with an older neighbour, only the rim can be influenced here.
    vec4 primary = coverA;
    if (course.x > 0.0 && trail)
        primary.z = -abs(primary.z);
    float covered = coverAlpha(primary, drainage.y, trail && course.x < 0.0, rim);
    covered = max(covered, coverAlpha(coverB, drainage.z, false, rim));
    // With source-over blending, contribute only the missing opacity.
    // Coincident wet footprints produce max(a,b) instead of a+b-a*b.
    float density = opacity * coverage;
    opacity = max(0.0, density - covered) / max(0.0001, 1.0 - covered);
    if (trail)
    {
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
    if (course.x > 0.0)
    {
        float shift = smoothstep(channelTransition.x, channelTransition.y, course.w);
        if (trail)
            opacity *= shift / max(0.0001, 1.0 - opacity * (1.0 - shift));
        else
            opacity *= 1.0 - shift;
    }
    N = normalize(N);
    if (dot(N,V) < 0.0)
        N = -N;
    vec3 plane = N;
    // Derive the local basis from projected coordinates, including slopes.
    vec3 dp1 = dFdx(viewPos), dp2 = dFdy(viewPos);
    float receiverZ = -viewPos.z;
    if (!trail && runoff.x < 0.0)
    {
        // Only a shallow, nearly parallel opaque surface can receive
        // film above the collision plane. Reject verticals, silhouettes
        // and objects standing on the floor, including their depth edges.
        float sceneZ = linearizeDepth(sampleOpaqueDepthTex(gl_FragCoord.xy / screenRes).r, near, far);
        float height = (receiverZ - sceneZ) * dot(plane, V) / max(.05, V.z);
        vec3 surface = viewPos * (sceneZ / receiverZ);
        vec3 face = cross(dFdx(surface), dFdy(surface));
        if (height > 0.0)
        {
            float alignment = abs(dot(face, plane)) * inversesqrt(max(1.e-16, dot(face, face)));
            opacity *= (1.0 - smoothstep(2.48, 2.8, height)) * smoothstep(.76, .86, alignment);
            receiverZ = sceneZ;
        }
    }
    vec3 T = dp1 * st2.y - dp2 * st1.y;
    T -= plane * dot(T, plane);
    T *= inversesqrt(max(1.e-10, dot(T,T))) * sign(st1.x * st2.y - st1.y * st2.x);
    vec3 B = cross(N, T);
    float wave = trail ? 0.5 * sin(path * 1.47) : sin(shapeUv.x * 3.1 + phase) * cos(shapeUv.y * 2.7 - phase);
    float radius = length(uv);
    vec3 radial = (T * uv.x + B * uv.y) / max(radius, 0.001);
    float crest = 0.0;
    float frontHeight = 0.0;
    // The last material arriving at the centre pushes one low swell
    // through the film that has already spread. Vary its travel across
    // the footprint and let the depression behind it flatten with time.
    if (!trail && footprint.y > 0.20 && footprint.z < 0.65 + 0.38 * footprint.y)
    {
        float size = footprint.y;
        float age = footprint.z - (0.045 + 0.058 * size);
        float t = clamp(age / (0.29 + 0.266 * size + 0.21 * drainage.w), 0.0, 1.0);
        float amplitude = smoothstep(0.20, 0.56, size) * (1.0 - 0.90 * drainage.w)
            * smoothstep(0.0, 0.13, t) * (1.0 - smoothstep(0.68, 1.0, t));
        if (amplitude > 0.001)
        {
            float reachOfPulse = t * (1.24 - 0.24 * t);
            float local = mix(radius, d * reach, 0.43);
            float width = min(0.34, 0.072 + 0.07 * size) * (0.79 + 0.43 * t);
            float x = (local - reachOfPulse) * size / width;
            if (abs(x) < 4.0)
            {
                float bend = sin(5.3 * uv.x - 4.8 * uv.y + phase + 1.4 * wave);
                x += 0.41 * bend;
                float positive = exp2(-2.2 * x * x);
                float negative = exp2(-1.65 * (x + 1.27) * (x + 1.27));
                float strength = amplitude * (0.78 + 0.19 * wave + 0.14 * bend)
                    * (1.0 - smoothstep(0.78, 0.99, d));
                frontHeight += strength * (1.65 * positive - 0.54 * negative);
                crest += strength * (1.43 * x * positive - 0.57 * (x + 1.27) * negative);
            }
        }
    }
    if (!trail && travel > 0.0 && reach < 1.0)
    {
        // Continue the collapsing 3D sheet across the actual receiver.
        // The leading ridge and its wake travel WITH the uneven contact
        // line. Both thin out as the front slows down.
        float advance = smoothstep(0.0, 0.48, travel) * (1.0 - smoothstep(0.63, 1.0, reach));
        float behind = (1.0 - d) * reach * footprint.y;
        float wake = 0.0;
        if (behind > 0.0 && behind < 0.85)
        {
            float curl = 0.5 + 0.5 * sin(13.0 * uv.x + 7.0 * uv.y + phase + 1.8 * wave - 5.0 * footprint.z);
            float x = behind / (0.19 + 0.14 * curl);
            float rise = smoothstep(0.0, 0.42, x) * (1.0 - smoothstep(0.42, 1.5, x));
            wake = sin(4.0 * x + 2.2 * wave) * smoothstep(0.5, 1.3, x) * (1.0 - smoothstep(1.3, 2.5, x));
            float strength = advance * (0.18 + 0.82 * curl) * (1.0 - 0.57 * drainage.w);
            frontHeight += strength * (1.85 * rise + 0.16 * wake);
            crest += strength * (0.78 * rise * (1.0 - 1.3 * smoothstep(0.32, 1.02, x)) + 0.14 * wake);
        }
    }
    if (!trail && footprint.w > 0.0)
    {
        float distance = radius * footprint.y;
        float t = footprint.z;
        float slope = sin(68.0 * distance - 20.0 * t + 1.7 * wave)
            + 0.48 * sin(109.0 * distance - 31.0 * t - 0.9 * wave + 2.4 * uv.x);
        float atten = smoothstep(0.0, 0.028, distance) * (1.0 - smoothstep(0.075, 0.34, distance));
        float breakup = 0.64 + 0.34 * sin(uv.y * 8.0 + 1.6 * wave + t * 5.0);
        crest += slope * footprint.w * atten * breakup * (1.0 - smoothstep(0.72, 1.0, d));
    }
    // The projected UV metric gives the current channel width in world units.
    // A spreading pool instead distributes its volume over the wetted area.
    float width = length(dp2 * st1.x - dp1 * st2.x) / max(1.e-10, abs(st1.x * st2.y - st1.y * st2.x));
    float depth = trail ? min(0.42, 0.11 * width * reach) : abs(runoff.x) * min(3.0, 1.0 / (reach * reach));
    float centre = 1.0 - smoothstep(0.32, 1.0, d);
    float thickness = 0.82 + 0.15 * wave;
    if (trail)
        thickness += 0.19 * pooling - 0.12 * (1.0 - pooling) * (0.5 - wave);
    thickness *= 0.38 + 0.62 * centre;
    // The fold profile is used only on a draining surface.
    if (slope > 0.0)
    {
        float envelope = trail ? 1.0 : smoothstep(-0.74, 0.62, uv.x);
        float retained = (0.50 + 0.26 * drainage.w) * (0.53 + 0.47 * envelope);
        float film = mix(retained, 0.88, fresh) + 0.05 * pooling;
        if (!trail)
        {
            // The advancing downhill part of a fan is deeper. A broad fold
            // trails behind it and relaxes as the mobile volume leaves.
            float across = uv.y + 0.057 * sin(4.0 * uv.x + phase);
            float fold = uv.x + 0.23 * across + 0.14 * sin(6.7 * across + phase);
            float bulge = 1.0 - smoothstep(0.0, 0.29, abs(fold - 0.34));
            float acrossBank = across + 0.32 * cos(phase) - 0.095 * sin(5.4 * uv.x + phase);
            float bank = 1.0 - smoothstep(0.0, 0.24, abs(acrossBank));
            float shoulder = uv.x + 0.24 - 0.14 * cos(5.7 * across + phase) + 0.17 * across;
            float back = 1.0 - smoothstep(0.0, 0.28, abs(shoulder));
            float ridge = bulge * (0.18 + 0.15 * fresh) + bank * (0.13 + 0.10 * envelope) + back * 0.18;
            film += ridge * (1.0 - smoothstep(0.46, 0.90, d)) + 0.17 * channel;
        }
        thickness = mix(thickness, film * (0.75 + 0.25 * centre), slope);
    }
    float height = depth * moisture * thickness * (1.0 - smoothstep(0.78, 1.03, d));
    // The usual film relief is very shallow and uses amplified normals.
    // Use the physical slope of the advancing wave without that gain.
    float relief = height + frontHeight * moisture / 7.5;
    height = max(0.0, height + frontHeight * moisture);
    // Reconstruct the slope of that same height field on the actual
    // receiving triangle. The reflected and transmitted rays share a normal.
    vec3 u = cross(dp2, plane), v = cross(plane, dp1);
    float areaScale = dot(dp1, u);
    vec3 grad = (dFdx(relief) * u + dFdy(relief) * v) * sign(areaScale) / max(1.e-10, abs(areaScale));
    if (opacity < 0.002)
        discard;
    float lip = rim * (0.24 + 0.12 * wave) * (1.0 - grade);
    N = normalize(N - grad * min(7.5, 0.38 / max(0.001, length(grad))) * (1.0 - smoothstep(0.71, 0.98, d))
        + radial * ((lip + crest * 0.19) * moisture)
        + (T * wave + B * (0.6 - wave)) * (0.029 * moisture));
    float fresnel = pow(1.0 - max(0.0, dot(N,V)), 4.0);
    vec3 diffuse, ambient, specular;
    float light = unshadowedLightRatio(-viewPos.z);
    doLighting(gl_FragCoord.xy, viewPos, N, mix(8.0, 96.0, optics.x), light, diffuse, ambient, specular);
    // The thin meniscus catches the sky on a small part of the contour.
    // Use world up so that pitching the camera does not rotate the sky.
    vec3 reflected = mat3(osg_ViewMatrixInverse) * reflect(-V, N);
    float sky = smoothstep(-0.15, 0.68, reflected.z);
    vec3 reflection = skyLight(ambient, sky);
    color = bodyTint(moisture, runoff.w) * (ambient + diffuse);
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
        // The middle of a narrow clear stream is rounded even when the
        // height derivatives disappear into a single pixel. Reflect a
        // wider patch of sky on the side turning towards the viewer.
        float flank = 0.4 * dot(V, B) + 0.34 * wave;
        float curved = 1.0 - smoothstep(0.04, 0.61 + aa, abs(uv.y / reach - flank));
        float clear = (1.0 - runoff.w) * (1.0 - min(1.0, glow + optics.y));
        sheen += grade * clear * (0.14 + (0.35 + 0.48 * glimmer) * curved);
    }
    if (slope > 0.0)
    {
        // Approximate a broad sky reflection plus a smaller highlight
        // on the wet folds. The impact frame follows gravity on slopes.
        vec2 tilt = vec2(dot(N, T), dot(N, B));
        float bend = smoothstep(0.010, 0.110, length(tilt));
        vec2 halfSlope = vec2(-0.066, 0.039) + vec2(dot(V, T), dot(V, B)) * vec2(0.022, 0.074);
        vec2 offset = tilt - halfSlope;
        float lobe = 1.0 / (1.0 + dot(offset, offset) * mix(550.0, 1150.0, optics.x));
        float face = (1.0 - smoothstep(0.43, 0.81, d)) * (1.0 - 0.35 * channel);
        float wet = 0.070 + face * (0.084 + 0.168 * bend + lobe * lobe * (0.096 + 0.22 * sky));
        sheen = mix(sheen, trail ? sheen * 0.82 : wet, slope);
    }
    sheen *= 1.0 - (0.57 + 0.22 * slope) * min(glow, 1.0);
    float highlight = trail ? 1.0 : mix(0.25, 1.0, smoothstep(0.012, 0.095, footprint.y));
    color += (min(vec3(1.2 - 0.85 * slope), specular * (1.35 * optics.x)) * highlight
        + reflection * (0.048 + (0.85 * fresnel + sheen) * optics.x)) * moisture;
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
    // Fine spray has many unresolved interfaces. Their white scatter
    // should not amplify the dissolved colour as the drops get smaller.
    vec3 scatter = mix(wetTint(0.2) + vec3(0.17 + 0.37 * haze), tint.rgb, smoothstep(0.78, 1.0, tint.a));
    color = (scatter * (0.9 + 0.3 * mask.g) + mask.g * (1.0 - haze) * optics.x) * illumination;
#else
#if @liquidPass == 1
    if (optics.w < -1.5)
    {
        gl_FragData[0] = movingFilm(V);
        return;
    }
    float coverage = shapeUv.x;
    if (optics.w < -1.125)
    {
        // A falling section of a broad sheet carries its own local
        // coordinates in the same attributes as the moving film. Curl
        // its edge inside the coarse supporting triangles.
        float u = coatingCoords.x, v = coatingCoords.y;
        float bend = sin(coatingCoords.z + 3.8 * v - 2.7 * u);
        float x = u + .075 * bend;
        float y = (v - .56) * 2.25 + .09 * sin(4.5 * u - coatingCoords.z);
        float radius = x * x * (1.51 - .39 * v) + y * y;
        float density = .31 + .56 * v;
        if (optics.w < -1.3)
        {
            // A glancing view sees a thin meniscus. Bend the shading
            // normal across the edge by following the local thickness
            // gradient, without any screen colour or depth samples.
            vec3 dx = dFdx(viewPos), dy = dFdy(viewPos);
            vec3 a = cross(dy, N), b = cross(N, dx);
            vec3 slope = a * dFdx(radius) + b * dFdy(radius);
            slope *= sign(dot(dx, a)) * inversesqrt(max(1.e-16, dot(slope, slope)));
            N += slope * ((1.24 + .31 * bend) * smoothstep(.04, .94, radius));
            density = .67 + .31 * v;
        }
        coverage *= (1.0 - smoothstep(.60, 1., radius)) * (density + .12 * bend);
        if (coverage < .003)
            discard;
    }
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
    float dense = smoothstep(0.78, 1.0, tint.a);
    vec3 scatter = bodyTint(thickness, dense);
    vec3 R = reflect(-V,N);
    // A broad sky reflection and a narrow highlight, with no scene colour copy.
    float elevation = (mat3(osg_ViewMatrixInverse) * R).z;
    float sky = smoothstep(-0.3, 0.5, elevation);
    vec3 reflectLight = skyLight(ambient, sky);
    float shine = pow(max(dot(N, normalize(V + normalize(sun.position.xyz))), 0.0), 12.0 + 210.0 * gloss);
    vec3 glint = min(vec3(1.7), specular * (0.49 + 0.66 * gloss) + sun.diffuse.rgb * (shine * 0.69 * gloss));
    color = scatter * (ambient + diffuse * 0.74 + sun.diffuse.rgb * (0.17 * thickness));
    color = mix(color, reflectLight, min(0.92, fresnel + (0.06 + 0.10 * sky) * gloss)) + glint;
    float sheen = clamp(fresnel + dot(glint, vec3(0.28)), 0.0, 1.0);
#if @liquidPass == 0 || @liquidPass == 1
    vec4 transmitted = throughDrop(V, N, shapeUv.y, fresnel);
    // Refraction changes only where the background comes from.
    transmitted.rgb *= mix(vec3(1.0), tint.rgb, thickness * tint.a * 0.34);
#endif
    // Let the background through the body even without a scene colour
    // sample. Keep highlights, opaque media and emission independently.
    float transmission = (1.0 - fresnel) * (1.0 - opacity * opacity);
#if @liquidPass == 0
    // A pin-sized solar glint can fall between pixels. Keep one broader
    // sky highlight on small, curved drops, tracking world up.
    float top = max(0.0, elevation);
    float lobe = mix(0.86 * top * top * top * top, 0.09 + 0.33 * sky, shapeUv.x);
    color += reflectLight * lobe * gloss * transmission;
#elif @liquidPass == 1
    // A curved sheet reflects a broad patch of sky. Shading the
    // material before applying coverage preserves even opaque pigments
    // all the way to the ragged, feathered edge.
    if (optics.w < -0.5)
        color += reflectLight * (0.25 + 0.37 * sky) * gloss * transmission;
#endif
    float emission = clamp(max(optics.y, optics.z), 0.0, 1.0);
    opacity *= 1.0 - 0.68 * transmission * (1.0 - sheen) * (1.0 - emission);
    opacity *= mix(0.38 + 0.38 * thickness, 1.0, max(opacity * opacity, sheen));
    opacity += (1.0 - opacity) * sheen * min(1.0, tint.a * 2.0);
#endif
#if @liquidPass != 4
    color += tint.rgb * optics.y;
    color += vec3(1.35, 0.39, 0.045) * optics.z;
#endif
    vec4 lit = applyFogAtPos(vec4(color, opacity), viewPos, near, far);
#if @liquidPass == 1
    lit.a *= coverage;
#endif
#if @liquidPass == 0 || @liquidPass == 1
    // Opaque scene pixels already include fog. Preserve unfilled coverage
    // for other transparent geometry and near-plane fades.
    if (transmitted.a > 0.0)
    {
        float alpha = lit.a + (1.0 - lit.a) * transmitted.a;
        lit = vec4((lit.rgb * lit.a + (1.0 - lit.a) * transmitted.rgb) / alpha, alpha);
    }
#endif
#if @liquidPass == 4
    // Measure the narrow dimension of the growing footprint in screen
    // pixels. Thin runoff, distant pools and edge-on surfaces need no taps.
    float pixels = trail ? 0.0 : reach * inversesqrt(max(1.e-10, max(dot(st1, st1), dot(st2, st2))));
    lit = throughFilm(lit, N, plane, V, height, vec2(dp1.z, dp2.z), density, pixels, receiverZ);
    vec4 mirror = filmReflection(V, N, plane, pixels, moisture * optics.x * (1.0 - runoff.w), receiverZ);
    if (mirror.a > 0.0)
    {
        // The reflection replaces part of the light from both the liquid
        // and the transmitted floor. Preserve feathered edges and overlaps.
        float weight = mirror.a * (0.28 + 0.37 * fresnel) * smoothstep(0.0, 0.38, lit.a);
        float alpha = lit.a + weight * (1.0 - lit.a);
        lit = vec4(mix(lit.rgb * lit.a, mirror.rgb, weight) / max(0.001, alpha), alpha);
    }
    lit.a *= exposedFilm();
#endif
    gl_FragData[0] = lit;
}
