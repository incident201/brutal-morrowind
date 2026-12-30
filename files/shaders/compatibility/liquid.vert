#version 120

attribute vec4 liquidOffset;
attribute vec4 liquidColor;
varying vec4 tint;
varying vec3 viewPos;
varying vec3 viewNormal;

void main()
{
    vec3 world = liquidOffset.xyz + gl_Vertex.xyz * liquidOffset.w;
    viewPos = (gl_ModelViewMatrix * vec4(world, 1.0)).xyz;
    viewNormal = gl_NormalMatrix * gl_Vertex.xyz;
    tint = liquidColor;
    gl_Position = gl_ProjectionMatrix * vec4(viewPos, 1.0);
}
