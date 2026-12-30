#import "Common/ShaderLib/GLSLCompat.glsllib"

uniform mat4 g_ProjectionMatrixInverse;
uniform mat4 g_ViewMatrixInverse;
uniform vec4 m_Zenith;
uniform vec4 m_Horizon;
uniform vec4 m_Ground;

varying vec2 texCoord;

void main() {
    // Reconstruct a world direction without placing geometry inside the camera frustum.
    vec4 ray = g_ProjectionMatrixInverse * vec4(texCoord * 2.0 - 1.0, -1.0, 1.0);
    float elevation = normalize(mat3(g_ViewMatrixInverse) * ray.xyz).y;
    vec4 pole = elevation > 0.0 ? m_Zenith : m_Ground;
    gl_FragColor = mix(m_Horizon, pole, abs(elevation));
}
