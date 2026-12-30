$input a_position, a_texcoord0, a_texcoord1, a_texcoord2
$output v_line, v_edge

#include <bgfx_shader.sh>

// Positions are relative to the origin of the lines (MapBgfxTerrainLineMesh).
uniform mat4 u_line_view_proj;
// xy: logical viewport, z: size of a physical pixel, both in logical pixels.
// w: 1 on the globe, 0 on the 2D map.
uniform vec4 u_line_viewport;
// x: scale of the widths, y: added to them, in logical pixels.
// z: 1 for the edges below the lines, else 0.
uniform vec4 u_line_style;
// The matrix gives the device's depth range.
// The globe's camera, relative to the origin, and the origin in ECEF metres.
uniform vec4 u_line_eye;
uniform vec4 u_line_origin;

// The ellipsoid's equatorial radius squared over its polar one squared.
#define LINE_POLAR_SCALE 1.0067394967

// On the screen, from one point towards another, in pixels. Also right if one
// of them is behind the camera.
vec2 screenDirection(vec4 from, vec4 to)
{
    vec2 across = (to.xy * from.w - from.xy * to.w) * u_line_viewport.xy * 0.5;
    return across / max(abs(from.w * to.w), 0.000001);
}

// a_texcoord0, a_texcoord1: the points before and after this one, or itself at
// an end. a_texcoord2: signed width, whether it has an edge, height.
void main()
{
    vec4 clip = mul(u_line_view_proj, vec4(a_position, 1.0));
    vec2 before = screenDirection(mul(u_line_view_proj, vec4(a_texcoord0, 1.0)), clip);
    vec2 after = screenDirection(clip, mul(u_line_view_proj, vec4(a_texcoord1, 1.0)));
    float before_length = length(before);
    float after_length = length(after);
    before /= max(before_length, 0.000001);
    after /= max(after_length, 0.000001);
    // Shorter than a pixel says little about the direction.
    vec2 along = before * min(before_length, 1.0) + after * min(after_length, 1.0);
    float along_length = length(along);
    vec2 longer = after_length >= before_length ? after : before;
    along = along_length > 0.001 ? along / along_length : longer;
    // Farther out at a bend, so that the line keeps its width; not at a
    // hairpin, where that would be a spike.
    float reach = 1.0 / max(dot(along, longer), 0.5);
    vec2 normal = vec2(-along.y, along.x);

    float side = sign(a_texcoord2.x);
    float half_width = 0.5 * (abs(a_texcoord2.x) * u_line_style.x + u_line_style.y);
    float shown = abs(side) * mix(1.0, step(0.001, a_texcoord2.y), u_line_style.z);
    // A margin for the antialiased border.
    float extent = side * (half_width + u_line_viewport.z);
    vec2 offset = normal * extent * reach * shown;
    vec2 position = clip.xy + offset * 2.0 / u_line_viewport.xy * clip.w;

    float depth = clip.z;

    // Beyond the horizon the camera is below what is level there.
    float above = 1.0;
    if (u_line_viewport.w > 0.5)
    {
        vec3 up = normalize((u_line_origin.xyz + a_position) * vec3(1.0, 1.0, LINE_POLAR_SCALE));
        vec3 to_eye = u_line_eye.xyz - a_position;
        above = (dot(to_eye, up) + a_texcoord2.z) * 0.001;
        // The depth of a point a little nearer to the eye, or the terrain
        // would swallow the line: MapBgfxGroundDepth::nearerShare().
        float distance = max(length(to_eye), 0.01);
        float sine = max(abs(dot(to_eye, up)) / distance, 0.02);
        float share = min((0.10 + 0.004 * distance) / (sine * distance), 0.07);
        vec4 nearer = mul(u_line_view_proj, vec4(a_position + to_eye * share, 1.0));
        if (clip.w > 0.0 && nearer.w > 0.0)
            depth = nearer.z / nearer.w * clip.w;
    }
    gl_Position = vec4(position, depth, clip.w);
    // Linear on the screen: divided by the interpolated w again.
    v_line = vec4(extent * clip.w, half_width * clip.w, clip.w, above);
    v_edge = mix(1.0, a_texcoord2.y, u_line_style.z) * shown;
}
