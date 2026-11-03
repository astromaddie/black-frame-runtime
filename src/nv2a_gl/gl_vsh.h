/* gl_vsh.h -- NV2A vertex transform as GLSL (see gl_vsh.c). */
#ifndef NV2A_GL_VSH_H
#define NV2A_GL_VSH_H

#include <stddef.h>
#include <stdint.h>

/* The body of a vertex program, as `void nv2a_program(void)`, from slot
 * `start` to the FINAL instruction. Returns bytes written, -1 on overflow. */
int nv2a_gl_vsh_program(const uint32_t (*prog)[4], uint32_t slots,
                        uint32_t start, char *buf, size_t cap);

/* Nonzero: emit Vulkan GLSL (nv2a_vk). Set once, before the first shader. */
extern int nv2a_shader_vk;
/* Nonzero (Vulkan): the device clamps depth per fragment (depthClamp), so
 * the vertex shader leaves clip z unclamped. Set before the first shader. */
extern int nv2a_shader_depth_clamp;

/* Nonzero (Vulkan, RECOMP_STEREO_PROBE): vertex programs carry the stereo
 * probe's eye transform. The prelude declares a vertex push constant
 * `nv2a_eye` (mat4 m; vec4 mode); each program with a viewport conversion
 * keeps its clip position where the conversion starts, and with mode.x != 0
 * main() replaces the output with m times that position, converted the same
 * way (with mode.y != 0, m takes (x, y, w, 1): the homogeneous 1 of the
 * position assumed rather than recovered from z). Zero (the default) leaves
 * every shader's text as it was.
 * Set once, before the first shader. */
extern int nv2a_shader_stereo;
#define NV2A_EYE_PUSH_BYTES 80
#define NV2A_MULTIVIEW_PUSH_BYTES 128
const char *nv2a_gl_vsh_multiview_prelude(void);
const char *nv2a_gl_vsh_multiview_main(void);

/* What the stereo probe needs to know about a vertex program.
 * capture_pc: the first instruction of the program's conversion of its
 * clip-space position (oPos, R12) to screen space that reads the viewport
 * constants c[58]/c[59] (raw index; D3D's c-38/c-37), or -1 when there is
 * none (screen-space or pass-through programs).
 * rows[0..3]: the constants whose dp4/dph with some vector give oPos.x, .y,
 * .z, .w (the position's projection rows), -1 where none was found. */
typedef struct {
    int capture_pc;
    int screen_offset; /* pixel-space v0.xyz + c[k].xyz, w=c[k].w; -1 if unknown */
    int screen_scale, screen_bias; /* oPos = v0*c[scale]+c[bias], diagnostic semantics */
    int rows[4];
} Nv2aVshStereo;
void nv2a_gl_vsh_stereo_info(const uint32_t (*prog)[4], uint32_t slots, uint32_t start,
                             Nv2aVshStereo *out);

/* Declarations and helpers every vertex shader starts with. */
const char *nv2a_gl_vsh_prelude(void);
/* main() for a vertex-program shader (follows the program body). */
const char *nv2a_gl_vsh_main_program(void);
/* main() for fixed-function / pre-transformed batches (no program body). */
const char *nv2a_gl_vsh_fixed(void);

#endif
