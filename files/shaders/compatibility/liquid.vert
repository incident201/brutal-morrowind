#version 120

#include "lib/core/vertex.h.glsl"

// One shared stream layout. Mesh vertices carry the unit sphere or quad;
// the remaining inputs advance per instance (per vertex on the fallback path).
attribute vec4 liquidOffset;
attribute vec4 liquidColor;
attribute vec4 liquidAxis;
attribute vec4 liquidMaterial;
#if @liquidPass == 0
attribute vec4 liquidImpact;
#endif

varying vec4 tint;
varying vec4 optics;
varying vec3 viewPos;
varying vec3 viewNormal;
varying vec2 shapeUv;
#if @liquidPass == 1
varying vec3 coatingCoords;
#endif
#if @liquidPass == 4
#include "shadows_vertex.glsl"
attribute vec4 liquidAgeing;
attribute vec4 liquidCoverA;
attribute vec4 liquidCoverB;
attribute vec4 liquidFilm;
attribute vec4 liquidJoins;
attribute vec4 liquidChannel;
uniform float liquidTime;
uniform float liquidLayer;
varying vec4 wetState;
varying vec4 footprint;
varying vec4 coverA;
varying vec4 coverB;
varying vec4 drainage;
varying vec4 runoff;
varying vec4 course;

float pigmentStrength()
{
    return smoothstep(0.78, 1.0, liquidColor.a);
}

// All vertices of a footprint share these clocks. A covering footprint
// keeps its own birth and last wetting, even when the stream moves away.
vec3 filmState(float age, float layer)
{
    float glow = layer * liquidAgeing.z * (1.0 - smoothstep(0.0, liquidAgeing.y, age));
    float moisture = liquidMaterial.w * (1.0 - smoothstep(0.03, 0.8, age / liquidAgeing.x));
    float fade = 1.0 - smoothstep(0.44, 1.0, age / liquidAgeing.x);
    float coverage = mix(0.53 + 0.21 * moisture, 0.82 + 0.18 * moisture, pigmentStrength());
    float alpha = liquidColor.a * max(fade, glow) * coverage;
    return vec3(moisture, glow, min(1.0, alpha * (1.0 + 0.55 * glow)));
}

float extent(float start, float travel)
{
    // At first contact the falling body is still carrying the volume.
    // Accelerate the edge while it flattens, then let the wave run out
    // of momentum. Small spots retain their short capillary expansion.
    float duration = 0.135 + 0.49 * liquidFilm.z + 0.21 * travel;
    float t = clamp((liquidTime - start) / duration, 0.0, 1.0);
    float thin = 0.23 + 0.77 * smoothstep(0.0, 1.0, t);
    float surge = 0.035 + 0.965 * t * (1.55 - t * (0.10 + 0.45 * t));
    return mix(thin, surge, smoothstep(0.0, 0.55, travel));
}

float coverTravel(float phase)
{
    return floor(abs(phase) / 8.0) / 32.0;
}

float drain(float grade, float start)
{
    return grade * smoothstep(0.0, 0.37 + 1.85 * liquidFilm.z, liquidTime - start);
}

vec4 cover(vec4 sampleData, float start, float layer)
{
    if (sampleData.z == 0.0)
        return vec4(0.0);
    float travel = coverTravel(sampleData.z);
    return vec4(sampleData.xy / extent(start, travel), sampleData.z,
        filmState(max(0.0, liquidTime - sampleData.w), layer).z);
}
#endif

void main()
{
    tint = liquidColor;
    optics = liquidMaterial;
    shapeUv = vec2(0.0);
#if @liquidPass == 0
    // Volume-preserving axial stretch, a broad leading edge and a narrowing tail.
    vec3 n = gl_Vertex.xyz;
    vec3 axis = liquidAxis.xyz;
    vec3 side = normalize(cross(axis, abs(axis.z) < 0.9 ? vec3(0,0,1) : vec3(0,1,0)));
    vec3 up = cross(axis, side);
    float s = abs(liquidAxis.w);
    float phase = optics.w;
    // Corrugations die away as the last of the impacting volume flattens.
    float amount = clamp(abs(s - 1.0), 0.0, 1.0) * smoothstep(0.10, 0.52, s);
    vec3 distorted = n;
    vec3 surface = n;
    // Two shears of the cross-section leave every slice's area intact.
    // Transform its normal by each inverse transpose in the same order.
    // Only the larger volumes can resolve these lobes.
    shapeUv.x = smoothstep(0.65, 2.45, liquidOffset.w);
    shapeUv.y = liquidAxis.w > 0.0 ? liquidOffset.w * min(s, inversesqrt(s)) : 0.0;
    float strength = amount * shapeUv.x;
    if (strength > 0.0)
    {
        float u = 3.65 * n.y + 1.94 * n.z + 0.78 * phase;
        float dx = strength * (0.32 * (n.y * n.y - 0.2) + 0.17 * sin(u));
        float du = strength * 0.17 * cos(u);
        distorted.x += dx;
        surface.y -= surface.x * (strength * 0.64 * n.y + 3.65 * du);
        surface.z -= surface.x * 1.94 * du;
        float v = 3.18 * distorted.x - 2.25 * n.z - 0.61 * phase;
        float dy = strength * (0.21 * (0.2 - distorted.x * distorted.x) + 0.16 * sin(v));
        float dv = strength * 0.16 * cos(v);
        distorted.y += dy;
        surface.x -= surface.y * (3.18 * dv - strength * 0.42 * distorted.x);
        surface.z += surface.y * 2.25 * dv;
    }
    float taper = 0.3 * amount;
    float width = (1.0 + n.z * taper) * inversesqrt(s * (1.0 + 0.2 * taper * taper));
    float wave = 1.0 + 0.145 * sin(phase) * amount;
    vec3 radial = side * (distorted.x * wave) + up * (distorted.y / wave);
    float lean = 0.15 * amount * sin(phase * 0.72);
    vec3 p = radial * width + axis * (n.z * s) + side * (lean * (n.z * n.z - 0.3));
    // Inverse transpose of the local deformation, including the taper and bend.
    vec3 normal = (side * (surface.x / wave) + up * (surface.y * wave)) / width;
    float slope = dot(distorted.xy, surface.xy) * taper / (1.0 + taper * n.z);
    normal += axis * ((surface.z - slope - 2.0 * lean * n.z * dot(side, normal)) / s);
    if (strength > 0.0)
    {
        // Shear the final volume along the flight axis as well. This
        // exposes waves on the face visible from behind a thrown blob.
        float u = 5.3 * dot(side, p) - phase;
        float v = 4.7 * dot(up, p) + 0.87 * phase;
        float h = 0.14 * strength;
        p += axis * (h * sin(u) * cos(v));
        normal -= (h * dot(axis, normal))
            * (side * (5.3 * cos(u) * cos(v)) - up * (4.7 * sin(u) * sin(v)));
    }
    if (liquidImpact.w > 0.0)
    {
        // Continue the same 3D mesh through impact. At first contact each
        // slice has the incident velocity. The bottom comes to rest first
        // and spreads sideways while the top continues down the full stroke.
        float press = liquidImpact.w;
        float h = length(liquidImpact.xyz);
        vec3 plane = liquidImpact.xyz / h;
        float z = dot(p, plane);
        vec3 lateral = p - plane * z;
        float q = max(0.0, 0.5 + 0.5 * z / h);
        float rest = 1.0 - press;
        float k = rest * q / max(0.0001, press + rest * q);
        float low = max(0.0, 1.0 - q);
        float bulge = 1.28 * press * (2.0 - press);
        float spread = 1.0 + bulge * low * low;
        p = lateral * spread + plane * (h * (2.0 * q * k - rest));
        // Inverse transpose of the squeeze and the height-dependent flare.
        float normalZ = dot(normal, plane);
        vec3 across = (normal - plane * normalZ) / spread;
        normalZ += dot(across, lateral) * bulge * low / h;
        normal = across + plane * (normalZ / max(0.012, k * (2.0 - k)));
        shapeUv.y *= rest;
        // The highlight passes to the film instead of stretching across
        // the flattened contact disk as a bright vertical stripe.
        optics.x *= 1.0 - 0.68 * smoothstep(0.39, 0.86, press);
    }
    viewNormal = gl_NormalMatrix * normal;
    vec3 world = liquidOffset.xyz + p * liquidOffset.w;
    viewPos = modelToView(vec4(world, 1.0)).xyz;
#elif @liquidPass == 1 || @liquidPass == 5
    // Shared triangle batch for the sheet and the short liquid necks.
    shapeUv = vec2(liquidOffset.w, liquidAxis.w);
    viewNormal = gl_NormalMatrix * liquidAxis.xyz;
    viewPos = modelToView(gl_Vertex).xyz;
#if @liquidPass == 1
    coatingCoords = liquidOffset.xyz;
    // The film arrives relative to the camera in double precision. Only
    // rotate it, then bias along the sight line to keep the silhouette.
    if (liquidMaterial.w < -1.5)
    {
        viewPos = mat3(gl_ModelViewMatrix) * gl_Vertex.xyz;
        // Cover the rounding error of the separately batched skin in
        // distant cells. Limit the depth bias to 2 mm at any distance.
        viewPos *= 1.0 - min(0.0011, 0.14 / max(1.0, -viewPos.z));
    }
#endif
#elif @liquidPass == 4
    viewNormal = gl_NormalMatrix * liquidAxis.xyz;
    viewPos = modelToView(gl_Vertex).xyz;
    setupShadowCoords(vec4(viewPos, 1.0), normalize(viewNormal));
    shapeUv = liquidOffset.xy;
    float age = max(0.0, liquidTime - liquidOffset.w);
    float layer = liquidLayer < 0.0 ? optics.z : liquidLayer;
    vec3 surface = filmState(age, layer);
    tint.a = surface.z;
    coverA = cover(liquidCoverA, liquidFilm.x, layer);
    coverB = cover(liquidCoverB, liquidFilm.y, layer);
    drainage.y = drain(liquidJoins.z, liquidFilm.x);
    drainage.z = drain(liquidJoins.w, liquidFilm.y);
    drainage.w = smoothstep(0.08, 0.92, liquidFilm.z);
    // Keep material opacity independent of coverage and drying. Only
    // strips use a second clock, so a pool can carry its depth here.
    float startAgeOrDepth = liquidAxis.w > 0.0 ? liquidTime - liquidOffset.z : liquidJoins.y;
    float travel = floor(32.0 * max(0.0, -liquidAxis.w - 0.45) + 0.5) / 32.0;
    runoff = vec4(startAgeOrDepth, age, 1.0 - smoothstep(0.64, 0.98, abs(liquidAxis.z)), pigmentStrength());
    bool tip = liquidAgeing.w >= 0.0;
    float head = liquidChannel.y - liquidChannel.z * max(0.0, liquidChannel.w - liquidTime);
    course = vec4(liquidChannel.x, max(0.0, head), liquidTime - liquidOffset.z,
        liquidAxis.w > 0.0 ? liquidCoverA.x : shapeUv.x);
    if (liquidChannel.x < 0.0)
    {
        float start = liquidAxis.w > 0.0 ? liquidFilm.x : liquidOffset.z;
        // A negative row selects the analytic fall over a lip. Use the
        // same moving radius for the sheet and its cover on the rivulet.
        vec2 uv = liquidAxis.w > 0.0 ? liquidCoverA.xy : shapeUv;
        vec2 along = liquidChannel.yz;
        course = vec4(-0.36 - 0.64 * drain(1.0, start), dot(uv, along) - liquidChannel.w,
            dot(uv, vec2(-along.y, along.x)) / extent(start,
                liquidAxis.w > 0.0 ? coverTravel(liquidCoverA.z) : travel), -liquidChannel.x - 1.0);
    }
    if (liquidAxis.w > 0.0)
    {
        vec3 previous = filmState(max(0.0, liquidTime - liquidOffset.z), layer);
        optics.zw = previous.yz;
        drainage.x = liquidFilm.w;
        wetState = vec4(surface.xy, liquidJoins.x, abs(liquidAgeing.w));
        // Interpolate over the measured travel time of this step. A fixed
        // easing duration makes a slow front pause at every support sample.
        float transit = clamp(liquidOffset.w - liquidOffset.z, 0.008, 0.36);
        footprint = vec4(liquidAxis.w, clamp(age / transit, 0.0, 1.0), tip ? 1.0 : 0.0, liquidJoins.y);
    }
    else
    {
        tint.a *= liquidFilm.w;
        if (liquidChannel.x == 0.0 && liquidChannel.w > 0.0)
        {
            // Pull the old perimeter towards the second impact on the
            // shader clock. No per-frame geometry edits or second layer.
            float t = smoothstep(0.0, 0.14 + 0.36 * liquidFilm.z, age);
            shapeUv.x += (1.0 - t) * liquidChannel.z;
            shapeUv /= mix(liquidChannel.yw, vec2(1.0), t);
        }
        optics.zw = vec2(layer * liquidAgeing.z, liquidAgeing.y);
        drainage.x = drain(liquidJoins.x, liquidOffset.z);
        wetState = vec4(surface.xy, extent(liquidOffset.z, travel), liquidAgeing.w);
        float radius = -liquidAxis.w;
        // Feed the disturbance while drops arrive. Its phase belongs to
        // the pool, so it never restarts at the stream's packet frequency.
        float response = (1.0 - 0.91 * liquidFilm.z) * smoothstep(0.045, 0.14, radius);
        response *= (1.0 - smoothstep(0.04, 0.76, age));
        footprint = vec4(0.0, radius, liquidTime - liquidOffset.z, response);
    }
#elif @liquidPass == 2 || @liquidPass == 3
    // Velocity projected at the particle instead of the centre of the screen.
    viewPos = modelToView(vec4(liquidOffset.xyz, 1.0)).xyz;
    vec3 velocity = mat3(gl_ModelViewMatrix) * liquidAxis.xyz;
    vec2 motion = velocity.xy - viewPos.xy * (velocity.z / min(-0.1, viewPos.z));
    float speed = length(motion);
    vec2 forward = speed < 0.01 ? vec2(0.0, 1.0) : motion / speed;
    vec2 side = vec2(forward.y, -forward.x);
    float stretch = 1.0 + min(5.5, speed * liquidAxis.w);
    vec2 v = gl_Vertex.xy;
    viewPos.xy += (side * v.x + forward * (v.y * stretch)) * liquidOffset.w;
    shapeUv = v;
    viewNormal = vec3(side * v.x + forward * (v.y / stretch), 0.0);
#endif
    // The camera's reverse-Z projection differs from the compatibility matrix.
    gl_Position = viewToClip(vec4(viewPos, 1.0));
#if @liquidPass == 4
    // Keep XY, W and the true surface coordinates. Permit a short
    // depth interval along the view ray for thin floor coverings. The
    // fragment pass checks the actual distance and surface orientation.
    if (liquidAxis.w < 0.0 && liquidJoins.y < 0.0 && gl_Position.w > 0.0)
    {
        float pull = min(.055, 2.85 / max(1., dot(viewNormal, -viewPos)));
        gl_Position.z = viewToClip(vec4(viewPos, 1.0 / (1.0 - pull))).z;
    }
#endif
    gl_ClipVertex = vec4(viewPos, 1.0);
}
