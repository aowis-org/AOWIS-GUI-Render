$input v_line, v_edge

#include <bgfx_shader.sh>

uniform vec4 u_line_viewport;
uniform vec4 u_line_color;

// The part of a pixel that the line covers, premultiplied.
void main()
{
    if (v_line.w < 0.0)
        discard;
    float across = v_line.x / v_line.z;
    float half_width = v_line.y / v_line.z;
    float half_pixel = 0.5 * u_line_viewport.z;
    float covered = min(across + half_pixel, half_width) - max(across - half_pixel, -half_width);
    float alpha = u_line_color.a * v_edge * clamp(covered / u_line_viewport.z, 0.0, 1.0);
    if (alpha <= 0.001)
        discard;
    gl_FragColor = vec4(u_line_color.rgb * alpha, alpha);
}
