$input a_position, a_normal, a_texcoord0
$output v_texcoord0, v_texcoord1, v_normal, v_light, v_shadow_position

#include <bgfx_shader.sh>
#include "globe_hillshade.sh"

uniform mat4 u_globe_view_proj;
uniform vec4 u_globe_tile;
uniform vec4 u_globe_shadow_heat_rect;
uniform vec4 u_globe_shadow_anchor;

void main()
{
    // Identical geometry and clip transform to the plain/heatmap surface.
    gl_Position = mul(u_globe_view_proj, vec4(a_position, 1.0));
    v_texcoord0 = u_globe_tile.xy + a_texcoord0 * u_globe_tile.zw;
    v_texcoord1 = u_globe_shadow_heat_rect.xy + a_texcoord0 * u_globe_shadow_heat_rect.zw;
    v_normal = globeHillshadeNormal(a_normal);
    v_light = globeHillshadeLight(a_position);
    // Interpolate local metres, not planet-scale ECEF or a depth decal.
    v_shadow_position = a_position - u_globe_shadow_anchor.xyz;
}
