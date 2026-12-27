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
// origin/radius, right/near depth, up/far depth, sun/inverse cell resolution.
uniform vec4 u_globe_shadow_casters[32];

// An atlas-cell-clamped, separable 5x5 tent filter. The offsets are in
// light-space UVs, not screen coordinates: no moving noise or stipple.
float filteredShadow(vec2 uv, vec2 cell, float inverseCell, float radiusUv)
{
    vec2 grid = vec2(4.0, 2.0);
    vec2 lo = (cell + vec2_splat(0.5 * inverseCell)) / grid;
    vec2 hi = (cell + vec2_splat(1.0 - 0.5 * inverseCell)) / grid;
    vec2 stride = vec2_splat(0.5 * radiusUv) / grid;
    float sum = 0.0;
    for (int y = -2; y <= 2; ++y)
    {
        float wy = 3.0 - abs(float(y));
        for (int x = -2; x <= 2; ++x)
        {
            float wx = 3.0 - abs(float(x));
            vec2 tap = clamp(uv + vec2(float(x), float(y)) * stride, lo, hi);
            sum += wx * wy * texture2D(s_globe_shadow_atlas, tap).a;
        }
    }
    return sum / 81.0;
}

void main()
{
    vec3 tile = texture2D(s_globe_tile, v_texcoord0).rgb;
    vec3 rgb = globeHillshade(mix(tile, u_globe_background.rgb, u_globe_background.w), v_normal, v_light);
    float transmission = 1.0;
    // Evaluate derivatives before branching; they describe the receiver's
    // pixel footprint in local metres rather than changing the shadow pose.
    vec3 pixelX = dFdx(v_shadow_position);
    vec3 pixelY = dFdy(v_shadow_position);
    for (int i = 0; i < 8; ++i)
    {
        if (float(i) >= u_globe_shadow_anchor.w)
            break;
        int base = i * 4;
        vec4 caster = u_globe_shadow_casters[base];
        vec4 right = u_globe_shadow_casters[base + 1];
        vec4 up = u_globe_shadow_casters[base + 2];
        vec4 sun = u_globe_shadow_casters[base + 3];
        vec3 relative = v_shadow_position - caster.xyz;
        vec2 p = vec2(dot(relative, right.xyz), dot(relative, up.xyz));
        float depth = dot(relative, sun.xyz);
        if (abs(p.x) <= caster.w && abs(p.y) <= caster.w && depth <= right.w && depth >= up.w)
        {
            // 4 columns, 2 rows, same UV orientation as the silhouette bake.
            vec2 cell = vec2(float(i - (i / 4) * 4), float(i / 4));
            vec2 uv = (cell + vec2(0.5, 0.5) + 0.5 * p / caster.w) / vec2(4.0, 2.0);
            float inverseCell = sun.w;
            float metresPerTexel = 2.0 * caster.w * inverseCell;
            float footprint = max(
                length(vec2(dot(pixelX, right.xyz), dot(pixelX, up.xyz))),
                length(vec2(dot(pixelY, right.xyz), dot(pixelY, up.xyz))));
            // Approximate penumbra growth away from the caster. Keep small
            // silhouette details close to it; broaden and anti-alias distant
            // edges. Bounded by the empty padding around each atlas cell.
            float gap = max(right.w - depth, 0.0);
            float penumbra = min(0.22, 0.025 + 0.018 * gap);
            float radiusM = min(0.45, max(penumbra,
                max(1.5 * metresPerTexel, 0.85 * footprint)));
            transmission *= 1.0 - filteredShadow(uv, cell, inverseCell,
                radiusM / (2.0 * caster.w));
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
