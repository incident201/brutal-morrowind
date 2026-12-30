#version 120

#include "lib/core/vertex.h.glsl"

// One shared stream layout. Mesh vertices carry the unit sphere or quad;
// the remaining inputs advance per instance (per vertex on the fallback path).
attribute vec4 liquidOffset;
attribute vec4 liquidColor;
attribute vec4 liquidAxis;
attribute vec4 liquidMaterial;

varying vec4 tint;
varying vec4 optics;
varying vec3 viewPos;
varying vec3 viewNormal;
varying vec2 shapeUv;
#if @liquidPass == 4
attribute vec4 liquidAgeing;
attribute vec4 liquidCoverA;
attribute vec4 liquidCoverB;
attribute vec4 liquidFilm;
attribute vec4 liquidJoins;
uniform float liquidTime;
uniform float liquidLayer;
varying vec4 wetState;
varying vec4 footprint;
varying vec4 coverA;
varying vec4 coverB;
varying vec4 drainage;

// All vertices of a footprint share these clocks. A covering footprint
// keeps its own birth and last wetting, even when the stream moves away.
vec3 filmState(float age, float layer)
{
    float glow = layer * liquidAgeing.z * (1.0 - smoothstep(0.0, liquidAgeing.y, age));
    float moisture = liquidMaterial.w * (1.0 - smoothstep(0.03, 0.8, age / liquidAgeing.x));
    float fade = 1.0 - smoothstep(0.44, 1.0, age / liquidAgeing.x);
    float alpha = liquidColor.a * max(fade, glow) * (0.53 + 0.21 * moisture);
    return vec3(moisture, glow, min(1.0, alpha * (1.0 + 0.55 * glow)));
}

float extent(float start)
{
    return 0.23 + 0.77 * smoothstep(0.0, 0.135 + 0.49 * liquidFilm.z, liquidTime - start);
}

float drain(float grade, float start)
{
    return grade * smoothstep(0.0, 0.37 + 1.85 * liquidFilm.z, liquidTime - start);
}

vec4 cover(vec4 sampleData, float start, float layer)
{
    if (sampleData.z == 0.0)
        return vec4(0.0);
    return vec4(sampleData.xy / extent(start), sampleData.z,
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
    float s = liquidAxis.w;
    float phase = optics.w;
    float amount = clamp(abs(s - 1.0), 0.0, 1.0);
    float taper = 0.3 * amount;
    float width = (1.0 + n.z * taper) * inversesqrt(s * (1.0 + 0.2 * taper * taper));
    float wave = 1.0 + 0.145 * sin(phase) * amount;
    vec3 radial = side * (n.x * wave) + up * (n.y / wave);
    float lean = 0.15 * amount * sin(phase * 0.72);
    vec3 p = radial * width + axis * (n.z * s) + side * (lean * (n.z * n.z - 0.3));
    // Inverse transpose of the local deformation, including the taper and bend.
    vec3 normal = (side * (n.x / wave) + up * (n.y * wave)) / width;
    float slope = (1.0 - n.z * n.z) * taper / (1.0 + taper * n.z);
    normal += axis * ((n.z - slope - 2.0 * lean * n.z * dot(side, normal)) / s);
    viewNormal = gl_NormalMatrix * normal;
    vec3 world = liquidOffset.xyz + p * liquidOffset.w;
    viewPos = modelToView(vec4(world, 1.0)).xyz;
#elif @liquidPass == 1 || @liquidPass == 5
    // Shared triangle batch for the sheet and the short liquid necks.
    viewNormal = gl_NormalMatrix * liquidAxis.xyz;
    viewPos = modelToView(gl_Vertex).xyz;
#elif @liquidPass == 4
    viewNormal = gl_NormalMatrix * liquidAxis.xyz;
    viewPos = modelToView(gl_Vertex).xyz;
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
    bool tip = liquidAgeing.w >= 0.0;
    if (liquidAxis.w > 0.0)
    {
        vec3 previous = filmState(max(0.0, liquidTime - liquidOffset.z), layer);
        optics.zw = previous.yz;
        drainage.x = liquidFilm.w;
        wetState = vec4(surface.xy, liquidJoins.x, abs(liquidAgeing.w));
        footprint = vec4(liquidAxis.w, smoothstep(0.0, 0.07, age), tip ? 1.0 : 0.0, liquidJoins.y);
    }
    else
    {
        tint.a *= liquidFilm.w;
        drainage.x = drain(liquidJoins.x, liquidOffset.z);
        wetState = vec4(surface.xy, extent(liquidOffset.z), liquidAgeing.w);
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
    gl_ClipVertex = vec4(viewPos, 1.0);
}
