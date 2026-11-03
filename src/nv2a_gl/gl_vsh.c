/*
 * gl_vsh.c -- NV2A vertex microcode to GLSL.
 *
 * The translation mirrors the executor's CPU interpreter (vp_run in
 * nv2a_pb_exec.c) instruction for instruction: the same field decode (the
 * 128-bit layout documented by xemu's vsh.c), the same parallel issue -- MAC
 * and ILU read every source before either writes -- and the same output
 * registers. The two are kept deliberately alike so a picture that differs
 * between the CPU and GPU renderers points at the renderer, not at the
 * decode.
 *
 * All three transform paths end the same way. The shader produces a
 * position in real surface pixels with w still the clip w, and turns that
 * into GL clip space as (screen * w) mapped to NDC. For every path the
 * executor handles, screen*w is linear in the clip-space position, so the
 * GPU's own near-plane clipping is exact -- no CPU clipping is needed.
 *
 * Surface rows are top-first in guest memory and in the framebuffer objects
 * alike (y_ndc = 2y/H - 1), so a surface later sampled as a texture needs no
 * flip; only presentation flips.
 */
#include "gl_vsh.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    char  *p;
    size_t left;
    int    overflow;
} Out;

static void emit(Out *o, const char *fmt, ...)
{
    va_list ap;
    int n;

    if (o->overflow)
        return;
    va_start(ap, fmt);
    n = vsnprintf(o->p, o->left, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= o->left) {
        o->overflow = 1;
        return;
    }
    o->p += n;
    o->left -= (size_t)n;
}

static uint32_t f(const uint32_t *t, int dw, int pos, int bits)
{
    return (t[dw] >> pos) & ((1u << bits) - 1u);
}

static const char *const s_swz = "xyzw";
extern int nv2a_shader_vk;

/* Source A (0), B (1) or C (2) as a GLSL vec4 expression. */
static void src(Out *o, const uint32_t *t, int which, int consts_local)
{
    uint32_t mux, reg, neg, sw;
    char comp[5];

    switch (which) {
    case 0:  mux = f(t, 2, 26, 2); reg = f(t, 2, 28, 4);
             neg = f(t, 1, 8, 1);  sw = f(t, 1, 0, 8);  break;
    case 1:  mux = f(t, 2, 11, 2); reg = f(t, 2, 13, 4);
             neg = f(t, 2, 25, 1); sw = f(t, 2, 17, 8); break;
    default: mux = f(t, 3, 28, 2);
             reg = (f(t, 2, 0, 2) << 2) | f(t, 3, 30, 2);
             neg = f(t, 2, 10, 1); sw = f(t, 2, 2, 8);  break;
    }
    comp[0] = s_swz[(sw >> 6) & 3];
    comp[1] = s_swz[(sw >> 4) & 3];
    comp[2] = s_swz[(sw >> 2) & 3];
    comp[3] = s_swz[sw & 3];
    comp[4] = 0;

    emit(o, "%s", neg ? "-" : "");
    if (mux == 1) {
        if (reg < 12)
            emit(o, "R%u.%s", reg, comp);
        else if (reg == 12)
            emit(o, "oPos.%s", comp);
        else
            emit(o, "vec4(0.0).%s", comp);
    } else if (mux == 2) {
        emit(o, "v%u.%s", f(t, 1, 9, 4), comp);
    } else if (mux == 3) {
        uint32_t ci = f(t, 1, 13, 8);
        const char *arr = consts_local ? "cl" : "c";
        /* Vulkan: one 192-constant set per instance (nv2a_vk instancing). */
        const char *base = nv2a_shader_vk && !consts_local ? "nv2a_ib + " : "";
        if (f(t, 3, 1, 1))
            emit(o, "%s[%sclamp(%u + a0, 0, 191)].%s", arr, base, ci, comp);
        else
            emit(o, "%s[%s%u].%s", arr, base, ci < 192 ? ci : 191, comp);
    } else {
        emit(o, "vec4(0.0).%s", comp);
    }
}

/* ".xz" for mask bits 3=x .. 0=w; empty when nothing is written. */
static void mask_str(uint32_t mask, char out[6])
{
    int i, n = 0;

    out[n++] = '.';
    for (i = 0; i < 4; i++)
        if (mask & (8u >> i))
            out[n++] = s_swz[i];
    out[n] = 0;
}

/* dst.mask = val.mask; */
static void write_masked(Out *o, const char *dst, uint32_t mask, const char *val)
{
    char m[6];

    if (!mask)
        return;
    mask_str(mask, m);
    emit(o, "        %s%s = (%s)%s;\n", dst, m, val, m);
}

static const char *const s_out_names[13] = {
    "oPos", "o1", "o2", "oD0", "oD1", "oFog", "oPts", "oB0", "oB1",
    "oT0", "oT1", "oT2", "oT3",
};

/* RECOMP_STEREO_PROBE (nv2a_vk): is source `which` of the instruction a
 * constant (not a0-relative) in [lo, hi]? Its raw index in *ci. */
static int src_const(const uint32_t *t, int which, uint32_t lo, uint32_t hi, uint32_t *ci)
{
    uint32_t mux = which == 0 ? f(t, 2, 26, 2) : which == 1 ? f(t, 2, 11, 2) : f(t, 3, 28, 2);
    uint32_t c = f(t, 1, 13, 8);
    if (mux != 3 || f(t, 3, 1, 1) || c < lo || c > hi)
        return 0;
    if (ci)
        *ci = c;
    return 1;
}

/* Which of A, B, C the MAC operation reads (bits 0, 1, 2). */
static uint32_t mac_reads(uint32_t mac)
{
    switch (mac) {
    case 0:  return 0;
    case 1:  case 13: return 1;          /* MOV, ARL */
    case 3:  return 5;                   /* ADD: A, C */
    case 4:  return 7;                   /* MAD */
    default: return 3;
    }
}

/* The first instruction of the XDK's viewport conversion that reads the
 * viewport constants c[58]/c[59]. By then oPos holds the whole clip
 * position. (Burnout 3's rule also took the first rcc of oPos.w, but
 * FlatOut 2's grass program takes that rcc when only oPos.w is written:
 * the position's x, y, z arrive in oPos three instructions later.) */
static int starts_viewport_conversion(const uint32_t *t)
{
    uint32_t mac = f(t, 1, 21, 4), ilu = f(t, 1, 25, 3), rd = mac_reads(mac), k;
    for (k = 0; k < 3; k++)
        if ((rd & (1u << k)) && src_const(t, (int)k, 58, 59, NULL))
            return 1;
    return ilu && src_const(t, 2, 58, 59, NULL);
}

/* BLACK's HUD uses oPos.xyz = v0.xyz + c[k].xyz, oPos.w = c[k].w.
 * Recognize the position semantics, not a title/program hash. Reject other
 * position writes and mutable constants so unknown programs stay inline. */
static int screen_offset(const uint32_t (*prog)[4], uint32_t slots, uint32_t start)
{
    uint32_t pc, seen = 0;
    int offset = -1;
    for (pc = start; pc < slots; pc++) {
        const uint32_t *t = prog[pc];
        uint32_t mask = f(t, 3, 12, 4), ci = f(t, 1, 13, 8);
        if ((mask && !f(t, 3, 11, 1)) /* local constant write */
            || (f(t, 3, 20, 4) == 12 && (f(t, 3, 24, 4)
                || (!f(t, 1, 21, 4) && f(t, 1, 25, 3) && f(t, 3, 16, 4)))))
            return -1;
        if (mask && f(t, 3, 3, 8) == 0) {
            uint32_t mac = f(t, 1, 21, 4);
            if (f(t, 3, 2, 1) || f(t, 3, 1, 1) || ci >= 192
                || (offset >= 0 && offset != (int)ci))
                return -1;
            if (mask == 14 && mac == 3 && !(seen & 1)
                && f(t, 2, 26, 2) == 2 && f(t, 1, 9, 4) == 0
                && !f(t, 1, 8, 1) && (f(t, 1, 0, 8) & 0xfc) == 0x18
                && f(t, 3, 28, 2) == 3 && !f(t, 2, 10, 1)
                && (f(t, 2, 2, 8) & 0xfc) == 0x18)
                seen |= 1;
            else if (mask == 1 && mac == 1 && !(seen & 2)
                && f(t, 2, 26, 2) == 3 && !f(t, 1, 8, 1)
                && (f(t, 1, 0, 8) & 3) == 3)
                seen |= 2;
            else
                return -1;
            offset = (int)ci;
        }
        if (f(t, 3, 0, 1))
            return seen == 3 ? offset : -1;
    }
    return -1;
}

/* Recognize the complete affine screen-position program, without assuming
 * what its input z/w mean. The renderer separately gates reprojection on
 * depth testing, blending and an available world camera projection. */
static void screen_affine(const uint32_t (*prog)[4], uint32_t slots, uint32_t start,
                          int *scale, int *bias)
{
    int tmp = -1, sc = -1, bi = -1;
    *scale = *bias = -1;
    for (uint32_t pc = start; pc < slots; pc++) {
        const uint32_t *t = prog[pc];
        uint32_t mac=f(t,1,21,4), mask=f(t,3,12,4), tm=f(t,3,24,4), rd=f(t,3,20,4);
        uint32_t ci=f(t,1,13,8);
        if (f(t,1,25,3) || (mask && !f(t,3,11,1)) || (tm && rd==12)) return;
        if (tm) {
            if (tmp>=0 || tm!=15 || rd>=12 || mac!=2 || ci>=192 || f(t,3,1,1)
                || f(t,2,26,2)!=2 || f(t,1,9,4)!=0 || f(t,1,8,1) || f(t,1,0,8)!=0x1b
                || f(t,2,11,2)!=3 || f(t,2,25,1) || f(t,2,17,8)!=0x1b) return;
            tmp=(int)rd; sc=(int)ci;
        }
        if (mask && f(t,3,3,8)==0) {
            if (bi>=0 || tmp<0 || mask!=15 || mac!=3 || ci>=192 || f(t,3,1,1) || f(t,3,2,1)
                || f(t,2,26,2)!=1 || (int)f(t,2,28,4)!=tmp || f(t,1,8,1) || f(t,1,0,8)!=0x1b
                || f(t,3,28,2)!=3 || f(t,2,10,1) || f(t,2,2,8)!=0x1b) return;
            bi=(int)ci;
        }
        if (f(t,3,0,1)) {
            if (sc>=0 && bi>=0) { *scale=sc; *bias=bi; }
            return;
        }
    }
}

void nv2a_gl_vsh_stereo_info(const uint32_t (*prog)[4], uint32_t slots, uint32_t start,
                             Nv2aVshStereo *out)
{
    uint32_t pc;
    int i;
    out->capture_pc = -1;
    out->screen_offset = screen_offset(prog, slots, start);
    screen_affine(prog, slots, start, &out->screen_scale, &out->screen_bias);
    for (i = 0; i < 4; i++)
        out->rows[i] = -1;
    for (pc = start; pc < slots; pc++) {
        const uint32_t *t = prog[pc];
        uint32_t mac = f(t, 1, 21, 4), mask = 0, ci;
        if (out->capture_pc < 0 && starts_viewport_conversion(t))
            out->capture_pc = (int)pc;
        if (out->capture_pc < 0 && (mac == 6 || mac == 7)) {
            if (f(t, 3, 20, 4) == 12)
                mask = f(t, 3, 24, 4);                   /* temp R12 */
            else if (f(t, 3, 12, 4) && f(t, 3, 11, 1) && f(t, 3, 3, 8) == 0 && !f(t, 3, 2, 1))
                mask = f(t, 3, 12, 4);                   /* output oPos, from the MAC */
            if (mask == 8 || mask == 4 || mask == 2 || mask == 1) {
                int k = mask == 8 ? 0 : mask == 4 ? 1 : mask == 2 ? 2 : 3;
                if (src_const(t, 1, 0, 191, &ci) || src_const(t, 0, 0, 191, &ci))
                    out->rows[k] = (int)ci;
            }
        }
        if (f(t, 3, 0, 1))
            break;
    }
}

int nv2a_shader_stereo;

int nv2a_gl_vsh_program(const uint32_t (*prog)[4], uint32_t slots,
                        uint32_t start, char *buf, size_t cap)
{
    Out o = { buf, cap, 0 };
    uint32_t pc;
    int writes_consts = 0;
    int eye_pc = -1;
    int screen_eye = 0;

    if (nv2a_shader_stereo && nv2a_shader_vk) {
        Nv2aVshStereo st;
        nv2a_gl_vsh_stereo_info(prog, slots, start, &st);
        eye_pc = st.capture_pc;
        screen_eye = eye_pc < 0 && st.screen_scale >= 0 && st.screen_bias >= 0;
    }

    for (pc = start; pc < slots; pc++) {
        const uint32_t *t = prog[pc];
        if (f(t, 3, 12, 4) && !f(t, 3, 11, 1))
            writes_consts = 1;
        if (f(t, 3, 0, 1))
            break;
    }

    emit(&o, "void nv2a_program(void)\n{\n");
    emit(&o, "    int a0 = 0;\n");
    if (writes_consts)
        emit(&o, "    vec4 cl[192];\n    for (int i = 0; i < 192; i++) cl[i] = c[%si];\n",
             nv2a_shader_vk ? "nv2a_ib + " : "");

    for (pc = start; pc < slots; pc++) {
        const uint32_t *t = prog[pc];
        uint32_t mac = f(t, 1, 21, 4), ilu = f(t, 1, 25, 3);
        uint32_t omask = f(t, 3, 12, 4);
        uint32_t rd = f(t, 3, 20, 4);

        if ((int)pc == eye_pc)
            /* stereo: the clip position, kept as the program starts converting
             * it to screen space; main() redoes that conversion for an eye */
            emit(&o, "    nv2a_clipc = oPos; nv2a_cap = true;\n");
        emit(&o, "    { /* %u */\n        vec4 A = ", pc);
        src(&o, t, 0, writes_consts);
        emit(&o, ";\n        vec4 B = ");
        src(&o, t, 1, writes_consts);
        emit(&o, ";\n        vec4 C = ");
        src(&o, t, 2, writes_consts);
        emit(&o, ";\n        vec4 m = vec4(0.0), l = vec4(0.0);\n");

        switch (mac) {
        case 1:  emit(&o, "        m = A;\n"); break;
        case 2:  emit(&o, "        m = A * B;\n"); break;
        case 3:  emit(&o, "        m = A + C;\n"); break;
        case 4:  emit(&o, "        m = A * B + C;\n"); break;
        case 5:  emit(&o, "        m = vec4(dot(A.xyz, B.xyz));\n"); break;
        case 6:  emit(&o, "        m = vec4(dot(A.xyz, B.xyz) + B.w);\n"); break;
        case 7:  emit(&o, "        m = vec4(dot(A, B));\n"); break;
        case 8:  emit(&o, "        m = vec4(1.0, A.y * B.y, A.z, B.w);\n"); break;
        case 9:  emit(&o, "        m = min(A, B);\n"); break;
        case 10: emit(&o, "        m = max(A, B);\n"); break;
        case 11: emit(&o, "        m = vec4(lessThan(A, B));\n"); break;
        case 12: emit(&o, "        m = vec4(greaterThanEqual(A, B));\n"); break;
        default: break;
        }
        switch (ilu) {
        case 1: emit(&o, "        l = C;\n"); break;
        case 2: emit(&o, "        l = vec4(nv2a_rcp(C.x));\n"); break;
        case 3: emit(&o, "        l = vec4(nv2a_rcc(C.x));\n"); break;
        case 4: emit(&o, "        l = vec4(nv2a_rcp(sqrt(abs(C.x))));\n"); break;
        case 5: emit(&o, "        l = nv2a_exp(C.x);\n"); break;
        case 6: emit(&o, "        l = nv2a_log(C.x);\n"); break;
        case 7: emit(&o, "        l = nv2a_lit(C);\n"); break;
        default: break;
        }

        if (mac == 13) {
            emit(&o, "        a0 = int(floor(A.x + 0.001));\n");
        } else if (mac && rd < 13) {
            char dst[8];
            if (rd == 12) snprintf(dst, sizeof dst, "oPos");
            else          snprintf(dst, sizeof dst, "R%u", rd);
            write_masked(&o, dst, f(t, 3, 24, 4), "m");
        }
        if (ilu) {
            uint32_t ld = mac ? 1 : rd;              /* paired ILU -> R1 */
            if (ld < 13) {
                char dst[8];
                if (ld == 12) snprintf(dst, sizeof dst, "oPos");
                else          snprintf(dst, sizeof dst, "R%u", ld);
                write_masked(&o, dst, f(t, 3, 16, 4), "l");
            }
        }
        if (omask) {
            const char *val = f(t, 3, 2, 1) ? "l" : "m";
            uint32_t addr = f(t, 3, 3, 8);
            if (f(t, 3, 11, 1)) {
                if (addr < 13)
                    write_masked(&o, s_out_names[addr], omask, val);
            } else {
                char dst[48];
                if (f(t, 3, 1, 1))
                    snprintf(dst, sizeof dst, "cl[clamp(%u + a0, 0, 191)]", addr);
                else
                    snprintf(dst, sizeof dst, "cl[%u]", addr < 192 ? addr : 191);
                write_masked(&o, dst, omask, val);
            }
        }
        emit(&o, "    }\n");
        if (f(t, 3, 0, 1))                          /* FINAL */
            break;
    }
    if (screen_eye)
        /* These vertices are already projected. Preserve their actual
         * surface depth and undo only the surface viewport here; the
         * recorded draw supplies the game projection inverse per eye. */
        emit(&o, "    float ew = abs(oPos.w) < 1e-6 ? 1e-6 : oPos.w;\n"
                 "    nv2a_clipc = vec4((oPos.x*u_aa.x*u_surf.x-1.0)*ew,\n"
                 "                       (1.0-oPos.y*u_aa.y*u_surf.y)*ew, oPos.z*u_surf.z*ew, ew);\n"
                 "    nv2a_cap = true; nv2a_screen_cap = true;\n");
    emit(&o, "}\n");
    return o.overflow ? -1 : (int)(cap - o.left);
}

/* The NV2A rasterizer takes screen positions as fixed point with a 4-bit
 * fraction, truncated (xemu's roundScreenCoords). Xbox D3D's viewport
 * offset carries a +0.53125 bias, so a clip-space full-screen pass starts at
 * 0.53125 -- 0.5 on the hardware, which covers row and column 0; unsnapped,
 * GL left them out and NFSU2's glow buffer kept a stale edge that its
 * composite added back as a light line at the top and left.
 * Under a render scale k (RECOMP_GL_SCALE) a title pixel is k x k real
 * pixels, and the first real centre of title pixel i sits at i + 0.5/k, not
 * i + 0.5: an edge snapped to 0.5 still missed real row/column 0. u_surf.w =
 * 0.5 - 0.5/k moves positions so that real centre lands on i + 0.5 (0 at
 * k = 1). */
#define NV2A_SNAP_GLSL \
    "vec2 nv2a_snap(vec2 sw, float w) {\n" \
    "    return w > 0.0 ? (trunc(sw / w * 16.0) / 16.0 - u_surf.w) * w : sw;\n" \
    "}\n"
/* Vulkan: the scale may differ per axis (RECOMP_GL_SCALE_X), so y has its
 * own offset, u_snap_y. */
#define NV2A_SNAP_VK_GLSL \
    "vec2 nv2a_snap(vec2 sw, float w) {\n" \
    "    vec2 off = vec2(u_surf.w, u_snap_y);\n" \
    "    return w > 0.0 ? (trunc(sw / w * 16.0) / 16.0 - off) * w : sw;\n" \
    "}\n"

/* Everything around the program body: inputs, the register file, the ILU
 * helpers (same constants as the interpreter), and the three position
 * paths. u_xform selects the path at run time so one program object serves
 * a vertex program under any surface. */
/* Vulkan GLSL (nv2a_vk): the same shader with explicit locations, the
 * uniforms in a std140 block (binding 0) and Vulkan's 0..1 clip depth. */
static const char s_vk_prelude[] =
    "#version 450\n"
    "layout(location = 0) in vec4 v0;\n"
    "layout(location = 1) in vec4 v1;\n"
    "layout(location = 2) in vec4 v2;\n"
    "layout(location = 3) in vec4 v3;\n"
    "layout(location = 4) in vec4 v4;\n"
    "layout(location = 5) in vec4 v5;\n"
    "layout(location = 6) in vec4 v6;\n"
    "layout(location = 7) in vec4 v7;\n"
    "layout(location = 8) in vec4 v8;\n"
    "layout(location = 9) in vec4 v9;\n"
    "layout(location = 10) in vec4 v10;\n"
    "layout(location = 11) in vec4 v11;\n"
    "layout(location = 12) in vec4 v12;\n"
    "layout(location = 13) in vec4 v13;\n"
    "layout(location = 14) in vec4 v14;\n"
    "layout(location = 15) in vec4 v15;\n"
    "layout(std140, set = 0, binding = 0) uniform VsU {\n"
    "    vec4 u_surf;\n"
    "    vec4 u_m[4];\n"
    "    vec4 u_vpoff;\n"
    "    vec2 u_aa;\n"
    "    int u_xform;\n"
    "    float u_snap_y;\n"
    "};\n"
    /* Transform constants, 192 per instance: an instanced draw (nv2a_vk.c)
     * repeats one mesh with each instance's own set. NV2A_VK_INSTANCES. */
    "layout(std140, set = 0, binding = 6) uniform VsC { vec4 c[192 * 16]; };\n"
    "int nv2a_ib;\n"
    "layout(location = 0) out vec4 vD0; layout(location = 1) out vec4 vD1;\n"
    "layout(location = 2) out vec4 vT0; layout(location = 3) out vec4 vT1;\n"
    "layout(location = 4) out vec4 vT2; layout(location = 5) out vec4 vT3;\n"
    "layout(location = 6) out float vFog;\n"
    "vec4 R0, R1, R2, R3, R4, R5, R6, R7, R8, R9, R10, R11;\n"
    "vec4 oPos, o1, o2, oD0, oD1, oFog, oPts, oB0, oB1, oT0, oT1, oT2, oT3;\n"
    "float nv2a_rcp(float x) { return x != 0.0 ? 1.0 / x : 1.884467e+19; }\n"
    "float nv2a_rcc(float x) {\n"
    "    float y = nv2a_rcp(x); float a = clamp(abs(y), 5.42101e-20, 1.884467e+19);\n"
    "    return y < 0.0 ? -a : a;\n"
    "}\n"
    "vec4 nv2a_exp(float x) { float f = floor(x); return vec4(exp2(f), x - f, exp2(x), 1.0); }\n"
    "vec4 nv2a_log(float x) {\n"
    "    float a = abs(x);\n"
    "    if (a == 0.0) return vec4(-1.884467e+19, 1.0, -1.884467e+19, 1.0);\n"
    "    float e = floor(log2(a));\n"
    "    return vec4(e, a / exp2(e), log2(a), 1.0);\n"
    "}\n"
    "vec4 nv2a_lit(vec4 s) {\n"
    "    float lx = max(s.x, 0.0), ly = max(s.y, 0.0), w = clamp(s.w, -127.996, 127.996);\n"
    "    return vec4(1.0, lx, (lx > 0.0 && ly > 0.0) ? exp2(w * log2(ly)) : 0.0, 1.0);\n"
    "}\n"
    NV2A_SNAP_VK_GLSL;

/* Vulkan clip depth. Without depthClamp: z clamped only in front of the eye
 * (w > 0). Behind it (w < 0) the vertex is clipped by x/y anyway and its true
 * z is about w: clamping it to 0 skewed the interpolated depth of triangles
 * crossing the eye plane (walls in hood view turned transparent, objects
 * showed through them). */
static const char s_vk_clip_clamp[] =
    "vec4 nv2a_clip(vec3 sw, float w) {\n"
    "    float z = sw.z * u_surf.z;\n"
    "    sw.xy = nv2a_snap(sw.xy, w);\n"
    "    return vec4(sw.x * u_surf.x - w, sw.y * u_surf.y - w,\n"
    "                w > 0.0 ? clamp(z, 0.0, w) : z, w);\n"
    "}\n";
/* With depthClamp the rasteriser clamps each fragment's depth, as the NV2A
 * does, and z stays linear in clip space. Any clamp per vertex bends the
 * depth plane of a triangle with a vertex near or behind the eye: Carbon's
 * front-end floor (a few huge triangles) came out deeper than the mirrored
 * car under it, and the translucent floor depth-failed over the
 * reflection, which then showed as a solid upside-down car. */
static const char s_vk_clip_free[] =
    "vec4 nv2a_clip(vec3 sw, float w) {\n"
    "    sw.xy = nv2a_snap(sw.xy, w);\n"
    "    return vec4(sw.x * u_surf.x - w, sw.y * u_surf.y - w, sw.z * u_surf.z, w);\n"
    "}\n";

int nv2a_shader_vk;
int nv2a_shader_depth_clamp;

static const char *vsh_prelude_mode(int multiview)
{
    if (nv2a_shader_vk) {
        static char *pre[8];
        /* RECOMP_STEREO_PROBE: the eye block right after #version. */
        static const char eye[] =
            "layout(push_constant) uniform NvEye { mat4 m; vec4 mode; } nv2a_eye;\n"
            "vec4 nv2a_clipc; bool nv2a_cap; bool nv2a_screen_cap;\n";
        static const char mv_eye[] =
            "#extension GL_EXT_multiview : require\n"
            "layout(push_constant) uniform NvEyes { mat4 m[2]; } nv2a_eyes;\n"
            "layout(constant_id = 0) const bool nv2a_eye_h1 = false;\n"
            "vec4 nv2a_clipc; bool nv2a_cap; bool nv2a_screen_cap;\n";
        const char *decl = multiview ? mv_eye : eye;
        int dc = nv2a_shader_depth_clamp != 0;
        int k = dc + (nv2a_shader_stereo ? 2 : 0) + (multiview ? 4 : 0);
        if (!pre[k]) {
            const char *clip = dc ? s_vk_clip_free : s_vk_clip_clamp;
            const char *first = strchr(s_vk_prelude, '\n') + 1;
            size_t a = sizeof s_vk_prelude - 1, c = strlen(clip), v = (size_t)(first - s_vk_prelude);
            size_t e = nv2a_shader_stereo ? strlen(decl) : 0;
            pre[k] = (char *)malloc(a + e + c + 1);
            if (!pre[k])
                return s_vk_prelude;
            memcpy(pre[k], s_vk_prelude, v);
            memcpy(pre[k] + v, decl, e);
            memcpy(pre[k] + v + e, first, a - v);
            memcpy(pre[k] + a + e, clip, c + 1);
        }
        return pre[k];
    }
    return
        "#version 330 core\n"
        "layout(location = 0) in vec4 v0;\n"
        "layout(location = 1) in vec4 v1;\n"
        "layout(location = 2) in vec4 v2;\n"
        "layout(location = 3) in vec4 v3;\n"
        "layout(location = 4) in vec4 v4;\n"
        "layout(location = 5) in vec4 v5;\n"
        "layout(location = 6) in vec4 v6;\n"
        "layout(location = 7) in vec4 v7;\n"
        "layout(location = 8) in vec4 v8;\n"
        "layout(location = 9) in vec4 v9;\n"
        "layout(location = 10) in vec4 v10;\n"
        "layout(location = 11) in vec4 v11;\n"
        "layout(location = 12) in vec4 v12;\n"
        "layout(location = 13) in vec4 v13;\n"
        "layout(location = 14) in vec4 v14;\n"
        "layout(location = 15) in vec4 v15;\n"
        "uniform vec4 c[192];\n"
        "uniform vec4 u_surf;      /* 2/W, 2/H, 1/zmax, scale offset */\n"
        "uniform vec2 u_aa;        /* logical -> real pixels */\n"
        "uniform vec4 u_m[4];      /* fixed-function composite rows */\n"
        "uniform vec4 u_vpoff;     /* fixed-function viewport offset */\n"
        "out vec4 vD0; out vec4 vD1; out vec4 vT0; out vec4 vT1;\n"
        "out vec4 vT2; out vec4 vT3; out float vFog;\n"
        "vec4 R0, R1, R2, R3, R4, R5, R6, R7, R8, R9, R10, R11;\n"
        "vec4 oPos, o1, o2, oD0, oD1, oFog, oPts, oB0, oB1, oT0, oT1, oT2, oT3;\n"
        "float nv2a_rcp(float x) { return x != 0.0 ? 1.0 / x : 1.884467e+19; }\n"
        "float nv2a_rcc(float x) {\n"
        "    float y = nv2a_rcp(x); float a = clamp(abs(y), 5.42101e-20, 1.884467e+19);\n"
        "    return y < 0.0 ? -a : a;\n"
        "}\n"
        "vec4 nv2a_exp(float x) { float f = floor(x); return vec4(exp2(f), x - f, exp2(x), 1.0); }\n"
        "vec4 nv2a_log(float x) {\n"
        "    float a = abs(x);\n"
        "    if (a == 0.0) return vec4(-1.884467e+19, 1.0, -1.884467e+19, 1.0);\n"
        "    float e = floor(log2(a));\n"
        "    return vec4(e, a / exp2(e), log2(a), 1.0);\n"
        "}\n"
        "vec4 nv2a_lit(vec4 s) {\n"
        "    float lx = max(s.x, 0.0), ly = max(s.y, 0.0), w = clamp(s.w, -127.996, 127.996);\n"
        "    return vec4(1.0, lx, (lx > 0.0 && ly > 0.0) ? exp2(w * log2(ly)) : 0.0, 1.0);\n"
        "}\n"
        "/* screen*w (real pixels) and clip w to GL clip space. */\n"
        /* z clamped to the clip volume: the NV2A clamps depth rather than
         * clipping at the near and far planes, and GL_DEPTH_CLAMP alone did
         * not reach every driver -- on Eden NFSU2's loading screen, drawn at
         * z = 1.0, still vanished. */
        NV2A_SNAP_GLSL
        "vec4 nv2a_clip(vec3 sw, float w) {\n"
        "    float z = sw.z * u_surf.z * 2.0 - w;\n"
        "    sw.xy = nv2a_snap(sw.xy, w);\n"
        "    return vec4(sw.x * u_surf.x - w, sw.y * u_surf.y - w,\n"
        "                clamp(z, -abs(w), abs(w)), w);\n"
        "}\n";
}

#define NV2A_VSH_MAIN(set_ib, eye_tail) \
    "void main() {\n" \
    "    R0 = R1 = R2 = R3 = R4 = R5 = R6 = R7 = R8 = R9 = R10 = R11 = vec4(0.0);\n" \
    "    oPos = o1 = o2 = oFog = oPts = vec4(0.0);\n" \
    "    oD0 = oD1 = oB0 = oB1 = vec4(0.0, 0.0, 0.0, 1.0);\n" \
    "    oT0 = oT1 = oT2 = oT3 = vec4(0.0, 0.0, 0.0, 1.0);\n" \
    set_ib \
    "    nv2a_program();\n" \
    eye_tail \
    "    float w = abs(oPos.w) < 1e-6 ? 1e-6 : oPos.w;\n" \
    "    vec3 s = vec3(oPos.xy * u_aa, oPos.z);\n" \
    "    gl_Position = nv2a_clip(s * w, w);\n" \
    "    vD0 = clamp(oD0, 0.0, 1.0); vD1 = clamp(oD1, 0.0, 1.0);\n" \
    "    vT0 = oT0; vT1 = oT1; vT2 = oT2; vT3 = oT3; vFog = oFog.x;\n" \
    "}\n"

const char *nv2a_gl_vsh_prelude(void) { return vsh_prelude_mode(0); }
const char *nv2a_gl_vsh_multiview_prelude(void) { return vsh_prelude_mode(1); }

/* Stereo: an eye's output from the kept clip position, through the
 * program's own conversion (every FlatOut 2 world program's tail is
 * oPos.xyz = oPos.xyz * c[58] * rcc(oPos.w) + c[59], in that order).
 * mode.y != 0: m takes (x, y, w, 1), the position's homogeneous 1 assumed
 * rather than recovered from z. */
#define NV2A_EYE_WRITE \
    "        if (nv2a_screen_cap) {\n" \
    "            vec3 n = E.xyz * nv2a_rcc(E.w);\n" \
    "            oPos.xyz = vec3((n.x+1.0)/(u_surf.x*u_aa.x), (1.0-n.y)/(u_surf.y*u_aa.y), n.z/u_surf.z);\n" \
    "        } else {\n" \
    "            oPos.xyz = (E.xyz * c[nv2a_ib + 58].xyz) * nv2a_rcc(E.w) + c[nv2a_ib + 59].xyz;\n" \
    "        }\n" \
    "        oPos.w = E.w;\n"

#define NV2A_EYE_TAIL \
    "    if (nv2a_eye.mode.x != 0.0 && nv2a_cap) {\n" \
    "        vec4 E = nv2a_eye.m * (nv2a_eye.mode.y != 0.0 ? vec4(nv2a_clipc.xyw, 1.0) : nv2a_clipc);\n" \
    NV2A_EYE_WRITE \
    "    }\n"

const char *nv2a_gl_vsh_main_program(void)
{
    if (nv2a_shader_vk && nv2a_shader_stereo)
        return NV2A_VSH_MAIN("    nv2a_ib = gl_InstanceIndex * 192; nv2a_cap = false; nv2a_screen_cap = false;\n", NV2A_EYE_TAIL);
    if (nv2a_shader_vk)
        return NV2A_VSH_MAIN("    nv2a_ib = gl_InstanceIndex * 192;\n", "");
    return NV2A_VSH_MAIN("", "");
}

/* The multiview variant is used only for perspective world draws. The
 * shared homogeneous-coordinate mode is specialized per pipeline, leaving
 * exactly two matrices (128 bytes) in the push constant block. */
const char *nv2a_gl_vsh_multiview_main(void)
{
    return NV2A_VSH_MAIN("    nv2a_ib = gl_InstanceIndex * 192; nv2a_cap = false; nv2a_screen_cap = false;\n",
        "    if (nv2a_cap) {\n"
        "        vec4 E = nv2a_eyes.m[gl_ViewIndex] * (nv2a_eye_h1 ? vec4(nv2a_clipc.xyw, 1.0) : nv2a_clipc);\n"
        NV2A_EYE_WRITE
        "    }\n");
}

const char *nv2a_gl_vsh_fixed(void)
{
    /* Vulkan: u_xform is a member of the prelude's uniform block. */
    static const char decl[] = "uniform int u_xform;      /* 0 pre-transformed, 1 fixed-function */\n";
    static const char body[] =
        "uniform int u_xform;      /* 0 pre-transformed, 1 fixed-function */\n"
        "void main() {\n"
        "    if (u_xform == 1) {\n"
        "        vec4 clip = vec4(dot(u_m[0], v0), dot(u_m[1], v0),\n"
        "                         dot(u_m[2], v0), dot(u_m[3], v0));\n"
        "        float w = abs(clip.w) < 1e-6 ? 1e-6 : clip.w;\n"
        "        vec3 sw = clip.xyz + u_vpoff.xyz * w;\n"
        "        sw.xy *= u_aa;\n"
        "        gl_Position = nv2a_clip(sw, w);\n"
        "    } else {\n"
        "        float w = (v0.w > 0.0) ? 1.0 / v0.w : 1.0;\n"
        "        gl_Position = nv2a_clip(v0.xyz * w, w);\n"
        "    }\n"
        "    vD0 = clamp(v3, 0.0, 1.0); vD1 = clamp(v4, 0.0, 1.0);\n"
        "    vT0 = v9; vT1 = v10; vT2 = v11; vT3 = v12; vFog = 0.0;\n"
        "}\n";
    return nv2a_shader_vk ? body + sizeof decl - 1 : body;
}
