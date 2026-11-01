"""SSE compare flags: LAHF after ucomiss, and a comiss consumer after a join."""
import os
import shutil
import subprocess
import tempfile

from tools.recomp import config
from tools.recomp.translator import FunctionTranslator

BASE = 0x10000


def translate(image):
    config._install([config.Section('.text', BASE, len(image), 0, len(image), True)],
                    entry_point=BASE, kernel_thunk_addr=BASE,
                    origin='sse-compare-test')
    db = {BASE: {'start': hex(BASE), 'end': BASE + len(image),
                 '_addr': BASE, 'size': len(image)}}
    return FunctionTranslator(image, db).translate_function(BASE, db[BASE])


def test_lahf_after_ucomiss_loads_the_compare():
    # ucomiss xmm0, xmm1; lahf; test ah, 0x44; jnp +1; nop; ret
    code = translate(bytes.fromhex('0f2ec1' '9f' 'f6c444' '7b01' '90' 'c3'))
    assert 'SET_HI8(eax,' in code, code
    assert '_fca == _fcb' in code, code
    assert 'lahf - load AH' not in code, code


def test_lahf_after_ucomiss_compiles_all_compare_outcomes():
    # Full translated production path: compare, LAHF, TEST AH,44h, JNP.
    image = bytes.fromhex('0f2ec1 9f f6c444 7b02 40 c3 c3')
    code = translate(image)
    source = r"""
#include <math.h>
#include <stdint.h>
#include <stdio.h>
typedef struct { uint32_t r_eax, r_esp; } RecompRegs;
typedef struct { float f[4]; } RecompXmm;
static RecompRegs state;
static RecompXmm xmm0, xmm1;
#define RECOMP_RR_DECL RecompRegs *_rr = &state;
#define RECOMP_PREEMPT() ((void)0)
#define eax g_eax
#define esp g_esp
#define HI8(x) (((uint32_t)(x) >> 8) & 0xFFu)
#define SET_HI8(x, v) ((x) = (((x) & 0xFFFF00FFu) | (((uint32_t)(v) & 0xFFu) << 8)))
#define RECOMP_PARITY8(value) recomp_parity8((uint32_t)(value))
static int recomp_parity8(uint32_t value) {
    value &= 0xFFu;
    value ^= value >> 4;
    value ^= value >> 2;
    value ^= value >> 1;
    return (int)(~value & 1u); /* x86 PF: one for even parity */
}
static uint32_t recomp_leaf_ld_eax(void) { return state.r_eax; }
static uint32_t recomp_leaf_ld_esp(void) { return state.r_esp; }
static void recomp_leaf_st_eax(uint32_t value) { state.r_eax = value; }
static void recomp_leaf_st_esp(uint32_t value) { state.r_esp = value; }
""" + code + r"""
int main(void) {
    static const float lhs[] = {-1.0f, 1.0f, 2.0f, NAN};
    static const float rhs[] = {0.0f, 1.0f, 0.0f, 0.0f};
    static const uint8_t expected_ah[] = {0x03, 0x42, 0x02, 0x47};
    static const uint32_t stale[] = {
        0x00000000u, 0xA5FF1200u, 0x12345678u
    };
    for (unsigned c = 0; c < sizeof(lhs) / sizeof(lhs[0]); ++c) {
        for (unsigned s = 0; s < sizeof(stale) / sizeof(stale[0]); ++s) {
            state.r_eax = stale[s];
            state.r_esp = 0x1000u;
            xmm0.f[0] = lhs[c];
            xmm1.f[0] = rhs[c];
            sub_00010000();
            uint32_t expected = (stale[s] & 0xFFFF00FFu)
                | ((uint32_t)expected_ah[c] << 8);
            if (c != 1) expected++; /* test AH,44h; JNP skips only equal */
            if (state.r_eax != expected) {
                fprintf(stderr, "case=%u stale=%08x got=%08x expected=%08x\n",
                        c, stale[s], state.r_eax, expected);
                return 1;
            }
        }
    }
    puts("OK");
    return 0;
}
"""
    compiler = shutil.which("clang") or shutil.which("gcc")
    assert compiler, "compiled SSE LAHF regression requires clang or gcc"
    with tempfile.TemporaryDirectory(prefix="sse-lahf-") as tmp:
        c_file = os.path.join(tmp, "test.c")
        exe_file = os.path.join(tmp, "test")
        with open(c_file, "w", encoding="utf-8") as output:
            output.write(source)
        result = subprocess.run(
            [compiler, "-std=c11", "-O0", c_file, "-o", exe_file],
            capture_output=True, text=True)
        assert result.returncode == 0, result.stderr[-3000:]
        result = subprocess.run([exe_file], capture_output=True, text=True)
        assert result.returncode == 0 and result.stdout.strip() == "OK", (
            result.stdout + result.stderr)


def test_jb_after_two_comiss_predecessors():
    # test ecx, ecx; jz alt; comiss xmm0, xmm1; jmp join;
    # alt: comiss xmm2, xmm0; join: jb +1; nop; ret
    code = translate(bytes.fromhex('85c9' '7405' '0f2fc1' 'eb03' '0f2fd0'
                                   '7201' '90' 'c3'))
    assert '(_fca < _fcb || (_fca != _fca || _fcb != _fcb))' in code, code
    assert '_flags /* jb' not in code, code
