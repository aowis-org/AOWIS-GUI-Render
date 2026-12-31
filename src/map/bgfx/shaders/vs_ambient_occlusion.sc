$input a_position
$output v_texcoord0

#include <bgfx_shader.sh>

uniform vec4 u_ao_scene;

// One triangle over the whole target (map_bgfx_ambient_occlusion_gpu.h).
void main()
{
    gl_Position = vec4(a_position, 0.0, 1.0);
    v_texcoord0 = vec2(a_position.x, a_position.y * u_ao_scene.z) * 0.5 + 0.5;
}
