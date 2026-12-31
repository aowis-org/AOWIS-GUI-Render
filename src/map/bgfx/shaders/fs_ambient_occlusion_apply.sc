$input v_texcoord0

#include <bgfx_shader.sh>
#include "ambient_occlusion.sh"

SAMPLER2D(s_ao_light, 1);

// Darkens the finished map view (multiplied). Blurs the occlusion over the
// 4 x 4 pixels of its pattern, only between points at about the same distance,
// and writes the depth of what it belongs to: whatever was drawn in front
// since (network, hair, glass) fails that test and stays as it is.
void main()
{
    vec2 texel = 1.0 / u_ao_size.xy;
    float distance = aoDistanceAt(v_texcoord0);
    if (distance > u_ao_projection.w * AO_NOTHING || distance > u_ao_look.w)
        discard;
    // Steps to the neighbours on the same surface, however steeply seen.
    float left = abs(aoDistanceAt(v_texcoord0 - vec2(texel.x, 0.0)) - distance);
    float right = abs(aoDistanceAt(v_texcoord0 + vec2(texel.x, 0.0)) - distance);
    float lower = abs(aoDistanceAt(v_texcoord0 - vec2(0.0, texel.y)) - distance);
    float upper = abs(aoDistanceAt(v_texcoord0 + vec2(0.0, texel.y)) - distance);
    float slope = max(min(left, right), min(lower, upper));

    vec2 corner = floor(v_texcoord0 * u_ao_size.zw - 0.5) - 1.0;
    float same = 0.02 + 0.004 * distance + 4.0 * slope;
    float light = 0.0;
    float weights = 0.0;
    for (int y = 0; y < 4; ++y)
    {
        for (int x = 0; x < 4; ++x)
        {
            vec2 at = (corner + vec2(float(x), float(y)) + 0.5) / u_ao_size.zw;
            vec3 value = texture2DLod(s_ao_light, clamp(at, vec2_splat(0.0), vec2_splat(1.0)), 0.0).xyz;
            float there = (value.y + value.z / 255.0) * u_ao_projection.w;
            float apart = (there - distance) / same;
            float weight = 1.0 / (0.0001 + apart * apart * apart * apart + 0.05);
            light += value.x * weight;
            weights += weight;
        }
    }
    light /= weights;
    gl_FragColor = vec4(vec3_splat(light), 1.0);
    // A little nearer than the surface itself, for every sample of the pixel.
    float shown = max(0.99 * distance - 0.005 - min(1.5 * slope, 0.1 * distance), u_ao_projection.z);
    gl_FragDepth = clamp(u_ao_scene.x + u_ao_scene.y / shown, 0.0, 1.0);
}
