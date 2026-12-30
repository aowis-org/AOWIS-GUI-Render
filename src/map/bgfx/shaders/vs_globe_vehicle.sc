$input a_position, a_normal, a_texcoord5, a_texcoord2
$output v_normal, v_texcoord0, v_position, v_rest

#include <bgfx_shader.sh>

// Vehicles and people (map_bgfx_globe_vehicle_gpu.h), metres in the model's
// own right/forward/up axes. A moving part (wheel, door, spring) has its own
// matrix into those axes, so all lighting happens in one frame.
uniform mat4 u_net_view_proj;       // part to clip space
uniform mat4 u_vehicle_part;        // part to model
uniform mat4 u_vehicle_part_normal; // its inverse transpose

void main()
{
    gl_Position = mul(u_net_view_proj, vec4(a_position, 1.0));
    v_position = mul(u_vehicle_part, vec4(a_position, 1.0)).xyz;
    v_normal = mul(u_vehicle_part_normal, vec4(a_normal, 0.0)).xyz;
    v_texcoord0 = a_texcoord5;
    // Surface detail sticks to the part, also on a turning wheel.
    v_rest = a_position + vec3_splat(a_texcoord2);
}
