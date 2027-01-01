$input a_position, a_normal, a_texcoord5, a_texcoord0, a_texcoord1, a_texcoord3
$output v_normal, v_texcoord0, v_model

#include <bgfx_shader.sh>
#include "figure_pose.sh"

// vs_globe_model for the same figures (vs_globe_vehicle_posed.sc): shadow maps,
// depth, and the plain lighting.
uniform mat4 u_net_view_proj;

void main()
{
    vec3 position = a_position;
    vec3 normal = a_normal;
    figurePose(a_texcoord0, a_texcoord1, a_texcoord3, position, normal);
    gl_Position = mul(u_net_view_proj, vec4(position, 1.0));
    v_normal = normal;
    v_texcoord0 = a_texcoord5;
    v_model = vec2(position.z, 0.0);
}
