$input v_normal, v_texcoord0, v_position, v_rest

#include <bgfx_shader.sh>

// Physically based lighting of vehicles and people: sun with a GGX highlight
// and shadow maps, light and reflections of the sky and the ground, clear
// coat on paint, reflecting glass. Everything is linear light until the tone
// mapping at the end; the map around the models is not tone mapped, so the
// curve leaves ordinary colours alone (Khronos PBR Neutral).
SAMPLER2D(s_net_albedo, 0);
SAMPLER2DSHADOW(s_vehicle_shadow, 1);
SAMPLER2D(s_vehicle_detail, 2); // relief x and y, roughness, share of skin

uniform vec4 u_vehicle_sun;      // xyz: towards the sun, w: number of shadow maps (0..3)
uniform vec4 u_vehicle_up;       // xyz: up, w: size of a shadow texel [m]
uniform vec4 u_vehicle_eye;      // xyz: camera position
uniform vec4 u_vehicle_material; // metallic, roughness, clear coat, 1: baked openness and dust in the UVs
uniform vec4 u_vehicle_emission; // rgb
uniform vec4 u_vehicle_surface;  // 1: has a detail texture, alpha below which nothing is drawn
uniform mat4 u_vehicle_shadow_matrix[3]; // model metres to atlas UV and depth
uniform vec4 u_vehicle_shadow_cell[3];   // smallest and largest UV of the caster's cell

#define PI 3.14159265

vec3 toLinear(vec3 rgb)
{
    return mix(rgb / 12.92, pow((rgb + 0.055) / 1.055, vec3_splat(2.4)),
        step(vec3_splat(0.04045), rgb));
}

vec3 toSrgb(vec3 rgb)
{
    rgb = clamp(rgb, 0.0, 1.0);
    return mix(rgb * 12.92, 1.055 * pow(rgb, vec3_splat(1.0 / 2.4)) - 0.055,
        step(vec3_splat(0.0031308), rgb));
}

vec3 toneMap(vec3 color)
{
    float low = min(color.r, min(color.g, color.b));
    float offset = low < 0.08 ? low - 6.25 * low * low : 0.04;
    color -= vec3_splat(offset);
    float peak = max(color.r, max(color.g, color.b));
    float start = 0.76;
    if (peak < start)
        return color;
    float range = 1.0 - start;
    float compressed = 1.0 - range * range / (peak + range - start);
    color *= compressed / peak;
    float g = 1.0 - 1.0 / (0.15 * (peak - compressed) + 1.0);
    return mix(color, vec3_splat(compressed), g);
}

float hash(vec3 p)
{
    p = fract(p * 0.3183099 + vec3(0.1, 0.2, 0.3));
    p *= 17.0;
    return fract(p.x * p.y * p.z * (p.x + p.y + p.z));
}

float noise(vec3 p)
{
    vec3 i = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    return mix(mix(mix(hash(i), hash(i + vec3(1.0, 0.0, 0.0)), f.x),
                   mix(hash(i + vec3(0.0, 1.0, 0.0)), hash(i + vec3(1.0, 1.0, 0.0)), f.x), f.y),
               mix(mix(hash(i + vec3(0.0, 0.0, 1.0)), hash(i + vec3(1.0, 0.0, 1.0)), f.x),
                   mix(hash(i + vec3(0.0, 1.0, 1.0)), hash(i + vec3(1.0, 1.0, 1.0)), f.x), f.y), f.z);
}

// Light arriving from a direction, blurred by the roughness: pale horizon,
// blue zenith (as fs_globe_sky.sc) and the sunlit ground.
vec3 environment(vec3 direction, float roughness)
{
    float height = dot(direction, u_vehicle_up.xyz);
    float soft = 0.02 + 0.75 * roughness;
    vec3 zenith = mix(vec3(0.20, 0.42, 0.86), vec3(0.42, 0.60, 0.90), roughness);
    vec3 sky = mix(vec3(0.84, 0.93, 1.02), zenith, sqrt(clamp(height, 0.0, 1.0)));
    // Brighter towards the sun.
    float towards = max(dot(direction, u_vehicle_sun.xyz), 0.0);
    sky += vec3(1.0, 0.90, 0.72) * (0.35 * pow(towards, 6.0));
    vec3 ground = vec3(0.56, 0.52, 0.44) * (1.0 - 0.25 * clamp(-height, 0.0, 1.0));
    return mix(ground, sky, smoothstep(-soft, soft, height));
}

float ggx(float n_dot_h, float n_dot_v, float n_dot_l, float roughness)
{
    float a = roughness * roughness;
    float a2 = a * a;
    float d = n_dot_h * n_dot_h * (a2 - 1.0) + 1.0;
    float visibility = 0.5 / max(n_dot_l * sqrt(n_dot_v * n_dot_v * (1.0 - a2) + a2)
        + n_dot_v * sqrt(n_dot_l * n_dot_l * (1.0 - a2) + a2), 1e-5);
    return a2 / (PI * d * d) * visibility;
}

float shadowMap(mat4 to_atlas, vec4 cell, vec3 position)
{
    vec3 p = mul(to_atlas, vec4(position, 1.0)).xyz;
    if (p.x <= cell.x || p.y <= cell.y || p.x >= cell.z || p.y >= cell.w || p.z > 6.0)
        return 1.0;
    // 3x3 taps, each already filtered between four texels by the hardware.
    vec2 stride = vec2(0.25, 0.5) * 0.0014;
    float depth = clamp(p.z, 0.0, 0.9999);
    float lit = 0.0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x)
        {
            vec2 tap = clamp(p.xy + vec2(float(x), float(y)) * stride, cell.xy, cell.zw);
            lit += shadow2D(s_vehicle_shadow, vec3(tap, depth));
        }
    return lit / 9.0;
}

// Relief from a tangent-space normal map. The directions in which the texture
// coordinates grow come from screen derivatives, so meshes carry no tangents.
vec3 relief(vec3 normal, vec2 slope, vec3 position, vec2 uv)
{
    vec3 across = dFdx(position);
    vec3 down = dFdy(position);
    vec2 uv_across = dFdx(uv);
    vec2 uv_down = dFdy(uv);
    vec3 a = cross(down, normal);
    vec3 b = cross(normal, across);
    float side = dot(across, a) < 0.0 ? -1.0 : 1.0;
    vec3 along_u = (a * uv_across.x + b * uv_down.x) * side;
    vec3 along_v = (a * uv_across.y + b * uv_down.y) * side;
    float scale = inversesqrt(max(max(dot(along_u, along_u), dot(along_v, along_v)), 1e-20));
    float straight = sqrt(clamp(1.0 - dot(slope, slope), 0.04, 1.0));
    // The y of the map points up the picture, v down.
    return normalize((along_u * slope.x - along_v * slope.y) * scale + normal * straight);
}

void main()
{
    vec4 albedo = texture2D(s_net_albedo, v_texcoord0);
    vec3 view = normalize(u_vehicle_eye.xyz - v_position);
    // Sheets are drawn from both sides: turn the normal to the visible one.
    vec3 facet = cross(dFdx(v_position), dFdy(v_position));
    facet *= dot(facet, view) < 0.0 ? -1.0 : 1.0;
    vec3 normal = normalize(v_normal);
    normal *= dot(normal, facet) < 0.0 ? -1.0 : 1.0;
    vec3 turn_x = dFdx(v_normal);
    vec3 turn_y = dFdy(v_normal);
    vec4 detail = texture2D(s_vehicle_detail, v_texcoord0);
    if (albedo.a <= max(0.01, u_vehicle_surface.y))
        discard;
    if (u_vehicle_surface.y > 0.0)
        albedo.a = 1.0;
    float photo = u_vehicle_surface.x;
    float skin = photo * detail.a;
    if (photo > 0.5)
        normal = relief(normal, detail.xy * 2.0 - 256.0 / 255.0, v_position, v_texcoord0);

    float baked = u_vehicle_material.w;
    float openness = mix(1.0, clamp(v_texcoord0.x * 1.04, 0.0, 1.0), baked);
    float dust = baked * clamp(v_texcoord0.y, 0.0, 1.0);
    float metallic = u_vehicle_material.x * (1.0 - 0.6 * dust);
    // Never quite even, wherever hands, weather and dust have been.
    float wear = noise(v_rest * 23.0) * 0.6 + noise(v_rest * 91.0) * 0.4 - 0.5;
    float roughness = u_vehicle_material.y * mix(1.0, detail.z, photo);
    wear *= 1.0 - photo;
    roughness = clamp(roughness + 0.30 * dust * (1.0 - roughness) + 0.16 * wear, 0.06, 1.0);
    // Tightly curved edges spread the highlight instead of flickering.
    float curved = min(0.5 * (dot(turn_x, turn_x) + dot(turn_y, turn_y)), 0.18);
    roughness = sqrt(sqrt(clamp(roughness * roughness * roughness * roughness + curved, 0.0, 1.0)));

    vec3 base = toLinear(albedo.rgb);
    vec3 diffuse_color = base * (1.0 - metallic);
    vec3 f0 = mix(vec3_splat(mix(0.04, 0.028, skin)), base, metallic);
    vec3 sun = u_vehicle_sun.xyz;
    vec3 half_vector = normalize(sun + view);
    float n_dot_v = max(abs(dot(normal, view)), 0.02);
    float facing = dot(normal, sun);
    float n_dot_l = max(facing, 0.0);
    float n_dot_h = max(dot(normal, half_vector), 0.0);
    float v_dot_h = max(dot(view, half_vector), 0.0);

    float lit = 1.0;
    if (facing > -0.4 * skin)
    {
        // Step off the surface so it does not shade itself.
        vec3 receiver = v_position + normal * (2.2 * u_vehicle_up.w * (1.4 - n_dot_l)) + sun * (0.8 * u_vehicle_up.w);
        if (u_vehicle_sun.w > 0.5)
            lit *= shadowMap(u_vehicle_shadow_matrix[0], u_vehicle_shadow_cell[0], receiver);
        if (u_vehicle_sun.w > 1.5)
            lit *= shadowMap(u_vehicle_shadow_matrix[1], u_vehicle_shadow_cell[1], receiver);
        if (u_vehicle_sun.w > 2.5)
            lit *= shadowMap(u_vehicle_shadow_matrix[2], u_vehicle_shadow_cell[2], receiver);
    }
    vec3 sunlight = vec3(2.70, 2.48, 2.12) * (n_dot_l * lit);

    // Sun: diffuse and highlight.
    vec3 fresnel = f0 + (vec3_splat(1.0) - f0) * pow(1.0 - v_dot_h, 5.0);
    float highlight = PI * ggx(n_dot_h, n_dot_v, n_dot_l, max(roughness, 0.10));
    vec3 diffuse = diffuse_color * (vec3_splat(1.0) - fresnel) * sunlight;
    if (skin > 0.0)
    {
        // Light travels a little below the skin, red the furthest: it reaches
        // around into the shade instead of ending at a hard line.
        vec3 reach = vec3(0.34, 0.13, 0.07);
        vec3 soft_light = clamp((vec3_splat(facing) + reach) / ((1.0 + reach) * (1.0 + reach)), 0.0, 1.0);
        diffuse = mix(diffuse, diffuse_color * (vec3_splat(1.0) - fresnel) * vec3(2.70, 2.48, 2.12) * soft_light * lit, skin);
    }
    vec3 specular = fresnel * highlight * sunlight;

    // Sky and ground: diffuse light and reflection (Karis' approximation).
    vec3 ambient = mix(vec3(0.86, 0.80, 0.68), vec3(1.18, 1.29, 1.44),
        0.5 + 0.5 * dot(normal, u_vehicle_up.xyz));
    diffuse += diffuse_color * ambient * mix(0.8, 1.0, openness);
    vec4 r = roughness * vec4(-1.0, -0.0275, -0.572, 0.022) + vec4(1.0, 0.0425, 1.04, -0.04);
    float a004 = min(r.x * r.x, exp2(-9.28 * n_dot_v)) * r.x + r.y;
    vec2 ab = vec2(-1.04, 1.04) * a004 + r.zw;
    vec3 mirror = reflect(-view, normal);
    float open_mirror = clamp(pow(n_dot_v + openness, exp2(-16.0 * roughness - 1.0)) - 1.0 + openness, 0.0, 1.0);
    specular += environment(mirror, roughness) * (f0 * ab.x + vec3_splat(ab.y)) * open_mirror;

    // Clear coat: a thin smooth layer that reflects over the paint.
    float coat = u_vehicle_material.z * (1.0 - dust);
    if (coat > 0.0)
    {
        float coat_roughness = clamp(0.10 + 0.10 * (wear + 0.5) + sqrt(curved) * 0.5, 0.1, 1.0);
        float coat_mirror = coat * (0.04 + 0.96 * pow(1.0 - n_dot_v, 5.0));
        float coat_sun = coat * (0.04 + 0.96 * pow(1.0 - v_dot_h, 5.0));
        diffuse *= 1.0 - coat_mirror;
        specular = specular * (1.0 - coat_mirror)
            + environment(mirror, coat_roughness) * (coat_mirror * open_mirror)
            + sunlight * (coat_sun * PI * ggx(n_dot_h, n_dot_v, n_dot_l, coat_roughness));
    }
    vec3 emission = u_vehicle_emission.rgb * 2.0;

    // Glass shows what is behind it, but its reflection covers that.
    float alpha = albedo.a;
    if (alpha < 0.99)
    {
        float cover = clamp(max(specular.r, max(specular.g, specular.b)), 0.0, 1.0);
        alpha = 1.0 - (1.0 - alpha) * (1.0 - cover);
        diffuse *= albedo.a / max(alpha, 0.01);
        specular /= max(alpha, 0.01);
    }
    gl_FragColor = vec4(toSrgb(toneMap(diffuse + specular + emission)), alpha);
}
