$input v_texcoord0

#include <bgfx_shader.sh>
#include "ambient_occlusion.sh"

// How much of the open sky above each visible point is hidden by what is
// close to it, from the depth alone. r: light left, gb: distance / far.

#define AO_SAMPLES 16

vec3 viewPosition(vec2 uv)
{
    float distance = aoDistanceAt(uv);
    vec2 ndc = vec2(uv.x * 2.0 - 1.0, (uv.y * 2.0 - 1.0) * u_ao_scene.z);
    return vec3(ndc * u_ao_projection.xy * distance, -distance);
}

void main()
{
    vec2 texel = 1.0 / u_ao_size.xy;
    // The middle of a depth pixel: half the size does not hit it by itself.
    vec2 uv = (floor(v_texcoord0 * u_ao_size.xy) + 0.5) * texel;
    vec3 position = viewPosition(uv);
    float distance = -position.z;
    float share = min(distance / u_ao_projection.w, 1.0);
    float high = floor(share * 255.0) / 255.0;
    vec2 packed_share = vec2(high, (share - high) * 255.0);
    if (share > AO_NOTHING || distance > u_ao_look.w)
    {
        gl_FragColor = vec4(1.0, packed_share, 1.0);
        return;
    }

    // The surface's direction from the nearer neighbour on each axis, so
    // that it does not bend at the edge of an object.
    vec3 left = position - viewPosition(uv - vec2(texel.x, 0.0));
    vec3 right = viewPosition(uv + vec2(texel.x, 0.0)) - position;
    vec3 lower = position - viewPosition(uv - vec2(0.0, texel.y));
    vec3 upper = viewPosition(uv + vec2(0.0, texel.y)) - position;
    vec3 across = abs(left.z) < abs(right.z) ? left : right;
    vec3 along = abs(lower.z) < abs(upper.z) ? lower : upper;
    vec3 normal = normalize(cross(across, along));
    if (dot(normal, position) > 0.0)
        normal = -normal;

    // Sixteen turns of the pattern in every 4 x 4 pixels: the blur over just
    // as many pixels (fs_ambient_occlusion_apply.sc) leaves no noise.
    vec2 cell = mod(floor(gl_FragCoord.xy), 4.0);
    float turn = mod(cell.x * 4.0 + cell.y * 9.0, 16.0) / 16.0;

    // Close up the radius would span the whole picture: it shrinks there.
    float height = 2.0 * u_ao_projection.y * distance;
    float radius = min(u_ao_look.x, 0.22 * height);
    vec2 reach = vec2(radius / (2.0 * u_ao_projection.x * distance), radius / height);

    float hidden = 0.0;
    for (int index = 0; index < AO_SAMPLES; ++index)
    {
        float part = (float(index) + 0.35 + 0.6 * turn) / float(AO_SAMPLES);
        float angle = float(index) * 2.399963 + turn * 6.283185;
        vec2 at = uv + vec2(cos(angle), sin(angle)) * reach * part;
        at = (floor(at * u_ao_size.xy) + 0.5) * texel;
        vec3 to = viewPosition(clamp(at, 0.5 * texel, 1.0 - 0.5 * texel)) - position;
        float square = dot(to, to);
        // Not from the ground's own facets and the steps of the depth.
        float rise = dot(to, normal) - 0.004 - 0.0015 * distance;
        float near_enough = clamp(1.0 - square / (radius * radius), 0.0, 1.0);
        hidden += clamp(rise / sqrt(square + 0.0001) - 0.08, 0.0, 1.0) * near_enough;
    }
    float light = clamp(1.0 - u_ao_look.y * hidden / float(AO_SAMPLES), 0.0, 1.0);
    light = mix(light, 1.0, smoothstep(u_ao_look.z, u_ao_look.w, distance));
    gl_FragColor = vec4(light, packed_share, 1.0);
}
