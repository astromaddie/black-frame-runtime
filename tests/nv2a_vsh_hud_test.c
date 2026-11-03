/* cc -std=c11 -Wall -Wextra -Werror tests/nv2a_vsh_hud_test.c src/nv2a_gl/gl_vsh.c -o /tmp/vsh-hud && /tmp/vsh-hud */
#include "../src/nv2a_gl/gl_vsh.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Construct the observed position semantics, independently of program hashes:
 * ADD oPos.xyz, v0.xyz, c[k].xyz; MOV oPos.w, c[k].w; MOV oD0, v2. */
static void program(uint32_t p[3][4], unsigned k)
{
    memset(p, 0, 3 * 4 * sizeof(uint32_t));
    p[0][1] = (3u << 21) | (k << 13) | 0x1b;
    p[0][2] = (2u << 26) | (0x1bu << 2);
    p[0][3] = (3u << 28) | (14u << 12) | (1u << 11);
    p[1][1] = (1u << 21) | (k << 13) | 0xff;
    p[1][2] = 3u << 26;
    p[1][3] = (1u << 12) | (1u << 11);
    p[2][1] = (1u << 21) | (2u << 9) | 0x1b;
    p[2][2] = 2u << 26;
    p[2][3] = (15u << 12) | (1u << 11) | (3u << 3) | 1;
}
static int offset(uint32_t p[3][4])
{
    Nv2aVshStereo st;
    nv2a_gl_vsh_stereo_info((const uint32_t (*)[4])p, 3, 0, &st);
    assert(st.capture_pc == -1);
    return st.screen_offset;
}
int main(void)
{
    uint32_t p[3][4];
    char glsl[8192];
    nv2a_shader_vk = 1;
    for (unsigned k = 0; k < 192; k += 191) {
        program(p, k);
        assert(offset(p) == (int)k);
    }
    /* The same production translator confirms coordinate and colour writes. */
    assert(nv2a_gl_vsh_program((const uint32_t (*)[4])p, 3, 0, glsl, sizeof glsl) > 0);
    assert(strstr(glsl, "oPos.xyz = (m).xyz"));
    assert(strstr(glsl, "oPos.w = (m).w"));
    assert(strstr(glsl, "oD0.xyzw = (m).xyzw"));
    program(p, 191); p[0][1] ^= 1u << 8; assert(offset(p) == -1); /* negated */
    program(p, 191); p[0][1] ^= 1u << 9; assert(offset(p) == -1); /* other vertex */
    program(p, 191); p[0][1] ^= 1u << 6; assert(offset(p) == -1); /* swizzled x */
    program(p, 191); p[0][3] |= 1u << 1; assert(offset(p) == -1); /* relative */
    program(p, 191); p[1][1] ^= 1u << 13; assert(offset(p) == -1); /* different c */
    program(p, 191); p[1][1] &= ~3u; assert(offset(p) == -1); /* w from x */
    program(p, 191); p[2][3] &= ~(1u << 11); assert(offset(p) == -1); /* const write */
    program(p, 191); p[2][3] &= ~(3u << 3); assert(offset(p) == -1); /* later oPos */
    program(p, 191); p[2][3] |= (12u << 20) | (1u << 24); assert(offset(p) == -1); /* R12 */
    program(p, 191); p[2][1] = 1u << 25;
    p[2][3] = (12u << 20) | (1u << 16) | 1; assert(offset(p) == -1); /* ILU R12 */
    program(p, 191); p[1][3] = 0; assert(offset(p) == -1); /* no complete position */
    program(p, 191); p[2][3] &= ~1u; assert(offset(p) == -1); /* no end */
    {
        /* Observed affine particle position, independent of its hash. */
        uint32_t a[4][4]={{0,0x0020121B,0x0836106C,0x2070F848},
            {0,0x004C401B,0x0836186C,0x2F200FF8},
            {0,0x006C201B,0x2436106C,0x3070F800},
            {0,0x0020061B,0x0836106C,0x2070F819}};
        Nv2aVshStereo st;
        nv2a_gl_vsh_stereo_info(a,4,0,&st);
        assert(st.capture_pc==-1 && st.screen_scale==98 && st.screen_bias==97);
        assert(nv2a_gl_vsh_program(a,4,0,glsl,sizeof glsl)>0);
        assert(strstr(glsl,"m = A * B;") && strstr(glsl,"oPos.xyzw = (m).xyzw;"));
        a[1][1]=(a[1][1]&~(255u<<13))|(120u<<13);
        a[2][1]=(a[2][1]&~(255u<<13))|(121u<<13);
        nv2a_gl_vsh_stereo_info(a,4,0,&st);
        assert(st.screen_scale==120 && st.screen_bias==121);
        a[2][2]^=1u<<10; /* negated bias is not this semantic shape */
        nv2a_gl_vsh_stereo_info(a,4,0,&st);assert(st.screen_scale==-1);
        a[2][2]^=1u<<10;a[2][3]|=1u<<1;
        nv2a_gl_vsh_stereo_info(a,4,0,&st);assert(st.screen_scale==-1);
        a[2][3]&=~(1u<<1);a[3][3]&=~(3u<<3); /* later position overwrite */
        nv2a_gl_vsh_stereo_info(a,4,0,&st);assert(st.screen_scale==-1);
    }
    puts("HUD position semantics: known pixel offset accepted; ambiguous writes remain inline");
    return 0;
}
