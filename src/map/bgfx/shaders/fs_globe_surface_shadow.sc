$input v_texcoord0, v_texcoord1, v_normal, v_light, v_shadow_position

#include <bgfx_shader.sh>
#include "globe_hillshade.sh"

SAMPLER2D(s_globe_tile, 0);
SAMPLER2D(s_globe_shadow_heatmap, 1);
SAMPLER2D(s_globe_shadow_atlas, 2);
uniform vec4 u_globe_background;
uniform vec4 u_globe_shadow_heat_style;
// Anchor xyz in vertex shader, w = number of casters (0..8).
uniform vec4 u_globe_shadow_anchor;
// Four vec4s per caster, matches MapGlobeVehicleShadowSampling:
// origin/radius, right/near depth, up/far depth, sun.
uniform vec4 u_globe_shadow_casters[32];

void main()
{
    vec3 tile = texture2D(s_globe_tile, v_texcoord0).rgb;
    vec3 rgb = globeHillshade(mix(tile, u_globe_background.rgb, u_globe_background.w), v_normal, v_light);
    float transmission = 1.0;
    for (int i = 0; i < 8; ++i)
    {
        if (float(i) >= u_globe_shadow_anchor.w)
            break;
        int base = i * 4;
        vec4 caster = u_globe_shadow_casters[base];
        vec4 right = u_globe_shadow_casters[base + 1];
        vec4 up = u_globe_shadow_casters[base + 2];
        vec3 sun = u_globe_shadow_casters[base + 3].xyz;
        vec3 relative = v_shadow_position - caster.xyz;
        vec2 p = vec2(dot(relative, right.xyz), dot(relative, up.xyz));
        float depth = dot(relative, sun);
        if (abs(p.x) <= caster.w && abs(p.y) <= caster.w && depth <= right.w && depth >= up.w)
        {
            // 4 columns, 2 rows, same UV orientation as the silhouette bake.
            vec2 cell = vec2(float(i - (i / 4) * 4), float(i / 4));
            vec2 uv = (cell + vec2(0.5, 0.5) + 0.5 * p / caster.w) / vec2(4.0, 2.0);
            transmission *= 1.0 - texture2D(s_globe_shadow_atlas, uv).a;
        }
    }
    rgb *= transmission;
    // Engineering heatmap stays readable and retains its own opacity.
    float opacity = clamp(u_globe_shadow_heat_style.x, 0.0, 1.0);
    if (opacity > 0.0)
    {
        vec4 heat = texture2D(s_globe_shadow_heatmap, v_texcoord1);
        rgb = rgb * (1.0 - heat.a * opacity) + heat.rgb * opacity;
    }
    gl_FragColor = vec4(rgb, 1.0);
}
