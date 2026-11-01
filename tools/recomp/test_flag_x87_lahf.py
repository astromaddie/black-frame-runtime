"""Compiled LAHF coverage for x87 compare-to-EFLAGS instructions."""

import os
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))

from tools.recomp import config
from tools.recomp.lifter import _lahf_value
from tools.recomp.translator import FunctionTranslator


BASE = 0x10000


def _translate_visibility_sequence():
    # mov edx,[esp+4]; mov edx,[edx+58h]; shr edx,14h; and edx,1;
    # mov [esp+8],edx; fild [esp+8]; fldz; fxch st(1); fucompi st(1);
    # fstp st(0); lahf; test ah,44h; jnp hidden; inc eax; ret; hidden: ret
    image = bytes.fromhex(
        "8b542404 8b5258 c1ea14 83e201 89542408 db442408 "
        "d9ee d9c9 dfe9 ddd8 9f f6c444 7b02 40 c3 c3")
    config._install(
        [config.Section(".text", BASE, len(image), 0, len(image), True)],
        entry_point=BASE,
        kernel_thunk_addr=BASE,
        origin="x87-lahf-visibility-test",
    )
    func = {"start": hex(BASE), "end": BASE + len(image),
            "_addr": BASE, "size": len(image)}
    return FunctionTranslator(image, {BASE: func}).translate_function(BASE, func)


def _compile_and_run(source):
    compiler = shutil.which("clang") or shutil.which("gcc")
    if not compiler:
        raise AssertionError("compiled x87 LAHF regression requires clang or gcc")
    with tempfile.TemporaryDirectory(prefix="x87-lahf-") as tmp:
        c_file = os.path.join(tmp, "test.c")
        exe_file = os.path.join(tmp, "test")
        with open(c_file, "w", encoding="utf-8") as output:
            output.write(source)
        result = subprocess.run(
            [compiler, "-std=c11", "-O0", c_file, "-o", exe_file],
            capture_output=True, text=True)
        assert result.returncode == 0, result.stderr[-3000:]
        result = subprocess.run([exe_file], capture_output=True, text=True)
        assert result.returncode == 0, result.stdout + result.stderr
        assert result.stdout.strip() == "OK", result.stdout + result.stderr


_C_RUNTIME = r"""
#include <math.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    uint32_t r_eax, r_edx, r_esp;
    double r_fp_stack[8];
    uint32_t r_fp_top;
} RecompRegs;
static RecompRegs state;
static uint32_t stack_arg;
static uint32_t display_flags;
static uint32_t scratch_word;
static uint32_t unmapped_word;
static int g_fp_cmp;

#define RECOMP_RR_DECL RecompRegs *_rr = &state;
#define RECOMP_PREEMPT() ((void)0)
#define eax g_eax
#define edx g_edx
#define esp g_esp
#define HI8(x) (((uint32_t)(x) >> 8) & 0xFFu)
#define SET_HI8(x, v) ((x) = (((x) & 0xFFFF00FFu) | (((uint32_t)(v) & 0xFFu) << 8)))
#define MEM32(addr) (*recomp_mem32((uint32_t)(addr)))
#define SMEM32(addr) ((int32_t)MEM32(addr))
#define RECOMP_PARITY8(value) recomp_parity8((uint32_t)(value))

static uint32_t *recomp_mem32(uint32_t address) {
    if (address == 0x1004u) return &stack_arg;
    if (address == 0x2058u) return &display_flags;
    if (address == 0x1008u) return &scratch_word;
    return &unmapped_word;
}
static int recomp_parity8(uint32_t value) {
    value &= 0xFFu;
    value ^= value >> 4;
    value ^= value >> 2;
    value ^= value >> 1;
    return (int)(~value & 1u); /* x86 PF: one for even parity */
}
static int recomp_fcmp(double a, double b) {
    if (isnan(a) || isnan(b)) return 2;
    return a < b ? -1 : (a > b ? 1 : 0);
}
#define RECOMP_FCMP(a, b) recomp_fcmp((a), (b))

static double *recomp_fp_base(void) { return state.r_fp_stack; }
static uint32_t recomp_fp_top_ld(void) { return state.r_fp_top; }
static void recomp_fp_top_st(uint32_t value) { state.r_fp_top = value; }
static uint32_t recomp_leaf_ld_eax(void) { return state.r_eax; }
static uint32_t recomp_leaf_ld_edx(void) { return state.r_edx; }
static uint32_t recomp_leaf_ld_esp(void) { return state.r_esp; }
static void recomp_leaf_st_eax(uint32_t value) { state.r_eax = value; }
static void recomp_leaf_st_edx(uint32_t value) { state.r_edx = value; }
static void recomp_leaf_st_esp(uint32_t value) { state.r_esp = value; }
"""


def test_visibility_x87_lahf_sequence_compiles_and_branches_correctly():
    lifted = _translate_visibility_sequence()
    source = _C_RUNTIME + lifted + r"""
int main(void) {
    static const uint32_t stale[] = {
        0x00000000u, 0x00001200u, 0xABCDFF00u, 0x12345678u
    };
    static const uint32_t raw_flags[] = {
        0x00000000u, 0x00100000u, 0x00000001u, 0x00080000u, 0x00200000u
    };
    for (unsigned i = 0; i < sizeof(stale) / sizeof(stale[0]); ++i) {
        for (unsigned f = 0; f < sizeof(raw_flags) / sizeof(raw_flags[0]); ++f) {
            display_flags = raw_flags[f];
            uint32_t visible = (display_flags >> 20) & 1u;
            state.r_eax = stale[i];
            state.r_edx = 0;
            state.r_esp = 0x1000u;
            state.r_fp_top = 0;
            stack_arg = 0x2000u;
            scratch_word = 0;
            sub_00010000();
            uint32_t expected = (stale[i] & 0xFFFF00FFu)
                | ((visible == 0 ? 0x42u : 0x02u) << 8);
            if (visible == 1) expected++;
            if (state.r_eax != expected || state.r_fp_top != 0) {
                fprintf(stderr, "visibility=%d stale=%08x got=%08x top=%u\n",
                        visible, stale[i], state.r_eax, state.r_fp_top);
                return 1;
            }
        }
    }
    puts("OK");
    return 0;
}
"""
    _compile_and_run(source)


def test_x87_lahf_compiles_all_compare_outcomes_and_spellings():
    setters = ("fcompi", "fcomip", "fucomi", "fucompi", "fucomip", "fcomi")
    assert _lahf_value("sahf", []) is None  # SAHF is not an x87 compare.

    generated = []
    for setter in setters:
        expression = _lahf_value(setter, [])
        assert expression is not None, setter
        generated.append(
            f"static uint8_t lahf_{setter}(int cmp, uint32_t initial) {{\n"
            f"    uint32_t eax = initial; g_fp_cmp = cmp;\n"
            f"    SET_HI8(eax, {expression}); return (uint8_t)HI8(eax);\n"
            f"}}\n")
    source = _C_RUNTIME + "\n".join(generated) + r"""
typedef uint8_t (*lahf_fn)(int, uint32_t);
int main(void) {
    static lahf_fn const functions[] = {
        lahf_fcompi, lahf_fcomip, lahf_fucomi,
        lahf_fucompi, lahf_fucomip, lahf_fcomi
    };
    static const int compares[] = {-1, 0, 1, 2};
    static const uint8_t expected[] = {0x03, 0x42, 0x02, 0x47};
    static const uint32_t stale[] = {0x00000000u, 0xA5FF1200u, 0x12345678u};
    for (unsigned f = 0; f < sizeof(functions) / sizeof(functions[0]); ++f) {
        for (unsigned c = 0; c < sizeof(compares) / sizeof(compares[0]); ++c) {
            for (unsigned s = 0; s < sizeof(stale) / sizeof(stale[0]); ++s) {
                uint8_t ah = functions[f](compares[c], stale[s]);
                if (ah != expected[c]) {
                    fprintf(stderr, "setter=%u cmp=%d stale=%08x AH=%02x expected=%02x\n",
                            f, compares[c], stale[s], ah, expected[c]);
                    return 1;
                }
                int jnp_taken = !RECOMP_PARITY8(ah & 0x44u);
                if (jnp_taken != (compares[c] == 0)) {
                    fprintf(stderr, "setter=%u cmp=%d JNP=%d\n",
                            f, compares[c], jnp_taken);
                    return 1;
                }
            }
        }
    }
    puts("OK");
    return 0;
}
"""
    _compile_and_run(source)


def _run():
    for name, test in sorted(globals().items()):
        if name.startswith("test_"):
            test()
            print(f"  ok  {name}")
    print("2 checks passed")


if __name__ == "__main__":
    _run()
