$input a_position, a_normal, a_texcoord5, a_texcoord0, a_texcoord1, a_texcoord3
$output v_normal, v_texcoord0, v_position, v_rest

#include <bgfx_shader.sh>
#include "figure_pose.sh"

// vs_globe_vehicle for a figure whose vertices stay on the graphics card as they
// are at rest. a_texcoord0: joints, a_texcoord1: weights, a_texcoord3: strand.
uniform mat4 u_net_view_proj;
uniform mat4 u_vehicle_part;
uniform mat4 u_vehicle_part_normal;

void main()
{
    vec3 position = a_position;
    vec3 normal = a_normal;
    figurePose(a_texcoord0, a_texcoord1, a_texcoord3, position, normal);
    gl_Position = mul(u_net_view_proj, vec4(position, 1.0));
    v_position = mul(u_vehicle_part, vec4(position, 1.0)).xyz;
    v_normal = mul(u_vehicle_part_normal, vec4(normal, 0.0)).xyz;
    v_texcoord0 = a_texcoord5;
    v_rest = position;
}
