// Poses a figure's vertices (MapBgfxFigurePosing). The texture holds the rows of
// affine matrices, three texels each: first one per joint, then one per point of the
// middle lines of its fibres, which bends what the joints have carried.
SAMPLER2D(s_figure_pose, 3);
uniform vec4 u_figure_pose; // number of joints, 1: fibres are bent, matrices per row of the texture

vec4 figurePoseRow(float matrix_index, int row)
{
    int number = int(matrix_index + 0.5);
    int across = int(u_figure_pose.z + 0.5);
    int down = number / across;
    return texelFetch(s_figure_pose, ivec2((number - down * across) * 3 + row, down), 0);
}

// strand: where along the middle lines (-1: nowhere), and 1 if there is a point before
// and after the nearest one.
void figurePose(vec4 joints, vec4 weights, vec3 strand, inout vec3 position, inout vec3 normal)
{
    vec4 joint = floor(joints * 255.0 + 0.5);
    vec4 x = figurePoseRow(joint.x, 0) * weights.x + figurePoseRow(joint.y, 0) * weights.y
        + figurePoseRow(joint.z, 0) * weights.z + figurePoseRow(joint.w, 0) * weights.w;
    vec4 y = figurePoseRow(joint.x, 1) * weights.x + figurePoseRow(joint.y, 1) * weights.y
        + figurePoseRow(joint.z, 1) * weights.z + figurePoseRow(joint.w, 1) * weights.w;
    vec4 z = figurePoseRow(joint.x, 2) * weights.x + figurePoseRow(joint.y, 2) * weights.y
        + figurePoseRow(joint.z, 2) * weights.z + figurePoseRow(joint.w, 2) * weights.w;
    vec4 p = vec4(position, 1.0);
    p = vec4(dot(x, p), dot(y, p), dot(z, p), 1.0);
    vec3 n = vec3(dot(x.xyz, normal), dot(y.xyz, normal), dot(z.xyz, normal));
    if (strand.x >= 0.0 && u_figure_pose.y > 0.5)
    {
        // Three neighbouring points share it (quadratic spline), so a strand
        // bends smoothly instead of at its points.
        float nearest = floor(strand.x + 0.5);
        float t = strand.x - nearest;
        vec3 share = vec3(0.5 * (0.5 - t) * (0.5 - t), 0.75 - t * t, 0.5 * (0.5 + t) * (0.5 + t));
        float first = u_figure_pose.x + nearest;
        x = figurePoseRow(first - strand.y, 0) * share.x + figurePoseRow(first, 0) * share.y + figurePoseRow(first + strand.z, 0) * share.z;
        y = figurePoseRow(first - strand.y, 1) * share.x + figurePoseRow(first, 1) * share.y + figurePoseRow(first + strand.z, 1) * share.z;
        z = figurePoseRow(first - strand.y, 2) * share.x + figurePoseRow(first, 2) * share.y + figurePoseRow(first + strand.z, 2) * share.z;
        p = vec4(dot(x, p), dot(y, p), dot(z, p), 1.0);
        n = vec3(dot(x.xyz, n), dot(y.xyz, n), dot(z.xyz, n));
    }
    position = p.xyz;
    normal = n / max(length(n), 1.0e-6);
}
