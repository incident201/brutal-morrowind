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
uniform float liquidTime;
uniform float liquidLayer;
varying vec4 wetState;
varying vec4 footprint;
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
    float fromBirth = max(0.0, liquidTime - liquidOffset.z);
    float layer = liquidLayer < 0.0 ? optics.z : liquidLayer;
    float glow = layer * liquidAgeing.z * (1.0 - smoothstep(0.0, liquidAgeing.y, age));
    float viscosity = max(0.0, -liquidAxis.w);
    float growth = smoothstep(0.0, 0.135 + 0.49 * viscosity, fromBirth);
    bool tip = liquidAgeing.w >= 0.0;
    wetState = vec4(age / liquidAgeing.x, glow, growth, tip ? liquidAgeing.w : -liquidAgeing.w - 1.0);
    footprint = vec4(max(liquidAxis.w, 0.0), smoothstep(0.0, 0.07, age), tip ? 1.0 : 0.0, fromBirth);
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
