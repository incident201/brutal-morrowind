#version 120

uniform vec4 liquidLight;
uniform vec4 liquidAmbient;
uniform vec4 liquidDiffuse;
varying vec4 tint;
varying vec3 viewPos;
varying vec3 viewNormal;

void main()
{
    vec3 N = normalize(viewNormal);
    vec3 V = normalize(-viewPos);
    vec3 L = normalize((gl_ModelViewMatrix * vec4(liquidLight.xyz, 0.0)).xyz);
    float rim = pow(1.0 - clamp(dot(N, V), 0.0, 1.0), 4.0);
    float specular = pow(max(dot(N, normalize(L + V)), 0.0), 56.0);
    vec3 light = liquidAmbient.rgb + liquidDiffuse.rgb * (0.25 + 0.75 * max(0.0, dot(N, L)));
    vec3 surface = tint.rgb * light + (liquidAmbient.rgb + liquidDiffuse.rgb) * rim + liquidDiffuse.rgb * specular * 2.0;
    gl_FragColor = vec4(surface, tint.a * (0.8 + 0.2 * rim));
}
