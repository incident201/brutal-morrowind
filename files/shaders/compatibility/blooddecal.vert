#version 120
#include "lib/core/vertex.h.glsl"
varying vec2 bloodUV;
varying vec3 bloodViewPos;
uniform bool bloodPatchColor;
uniform bool bloodVertexData;
uniform vec2 bloodSplatTime;
varying vec3 bloodParameters;
void main()
{
    gl_Position = modelToClip(gl_Vertex);
    vec4 viewPos = modelToView(gl_Vertex);
    gl_ClipVertex = viewPos;
    bloodViewPos = viewPos.xyz;
    bloodUV = gl_MultiTexCoord0.xy;
    if (bloodVertexData)
    {
        // Signed wash/dry offsets, opacity and rain rate (zero under cover).
        vec4 stamp = gl_MultiTexCoord1;
        vec2 progress = stamp.xy + bloodSplatTime * vec2(stamp.w, 1.0);
        bloodParameters = vec3(smoothstep(0.0, 1.0, progress), stamp.z);
    }
    else
        // The blade and sleeve carry a continuous fade and dryness per patch.
        bloodParameters = bloodPatchColor ? vec3(gl_Color.rg, 1.0) : vec3(0.0, 0.0, 1.0);
}
