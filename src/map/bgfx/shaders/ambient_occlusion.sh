// Shared by the ambient occlusion passes (map_bgfx_ambient_occlusion_gpu.h).
#ifndef AOWIS_AMBIENT_OCCLUSION_SH
#define AOWIS_AMBIENT_OCCLUSION_SH

// xy: tangents of half the field of view, z: near, w: far plane [m]
uniform vec4 u_ao_projection;
// xy: size of the depth texture, zw: size of the occlusion texture [pixels]
uniform vec4 u_ao_size;
// x: radius [m], y: strength, z: fading starts, w: faded out [m]
uniform vec4 u_ao_look;
// xy: depth of the map view = x + y / distance, z: 1 where textures start at
// the bottom, -1 where they start at the top
uniform vec4 u_ao_scene;

SAMPLER2D(s_ao_depth, 0);

// Distance along the view direction [m] at a depth of the occlusion's own
// depth pass, which ends at its far plane.
float aoDistance(float depth)
{
    return u_ao_projection.z * u_ao_projection.w
        / (u_ao_projection.w - depth * (u_ao_projection.w - u_ao_projection.z));
}

float aoDistanceAt(vec2 uv)
{
    return aoDistance(texture2DLod(s_ao_depth, uv, 0.0).x);
}

// 1 at far plane: nothing near there.
#define AO_NOTHING 0.99

#endif // AOWIS_AMBIENT_OCCLUSION_SH
