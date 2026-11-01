"""Compiled x87 TOP rotation coverage for the camera FPTAN idiom."""

import os
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))

from tools.recomp import config
from tools.recomp.translator import FunctionTranslator


def _translate(base, image):
    config._install(
        [config.Section(".text", base, len(image), 0, len(image), True)],
        entry_point=base,
        kernel_thunk_addr=base,
        origin="x87-stack-rotation-test",
    )
    func = {"start": hex(base), "end": base + len(image),
            "_addr": base, "size": len(image)}
    return FunctionTranslator(image, {base: func}).translate_function(base, func)


def _compile_and_run(source):
    compiler = shutil.which("clang") or shutil.which("gcc")
    if not compiler:
        raise AssertionError("compiled x87 rotation test requires clang or gcc")
    with tempfile.TemporaryDirectory(prefix="x87-stack-rotation-") as tmp:
        c_file = os.path.join(tmp, "test.c")
        exe_file = os.path.join(tmp, "test")
        with open(c_file, "w", encoding="utf-8") as output:
            output.write(source)
        result = subprocess.run(
            [compiler, "-std=c11", "-O0", c_file, "-lm", "-o", exe_file],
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
    uint32_t r_esp;
    double r_fp_stack[8];
    int r_fp_top;
} RecompRegs;
static RecompRegs state;
static float angle_input;
static float tangent_output;
static float unmapped_float;

#define RECOMP_RR_DECL RecompRegs *_rr = &state;
#define RECOMP_PREEMPT() ((void)0)
#define esp g_esp
#define MEMF(address) (*recomp_memf((uint32_t)(address)))

static float *recomp_memf(uint32_t address) {
    if (address == 0x1004u) return &angle_input;
    if (address == 0x1008u) return &tangent_output;
    return &unmapped_float;
}
static double *recomp_fp_base(void) { return state.r_fp_stack; }
static int recomp_fp_top_ld(void) { return state.r_fp_top; }
static void recomp_fp_top_st(int value) { state.r_fp_top = value; }
static uint32_t recomp_leaf_ld_esp(void) { return state.r_esp; }
static void recomp_leaf_st_esp(uint32_t value) { state.r_esp = value; }
"""


CAMERA_IMAGE = bytes.fromhex(
    "d9442404 d9f2 ddc0 d9f7 d95c2408 c3")
ROTATE_UP_IMAGE = bytes.fromhex("d9f7 c3")
ROTATE_DOWN_IMAGE = bytes.fromhex("d9f6 c3")


class X87StackRotationTest(unittest.TestCase):
    def test_camera_fptan_ffree_fincstp_fstp_compiles_and_stores_tangent(self):
        # Mirrors sub_000C3200: fld angle; fptan; ffree st(0); fincstp;
        # fstp result. Starting at TOP=0 exercises the ring wrap on fld.
        code = _translate(0x000C3200, CAMERA_IMAGE)
        source = _C_RUNTIME + code + r"""
int main(void) {
    const float angle = 0.375f;
    const double sentinel = 1234.5;
    angle_input = angle;
    tangent_output = -1.0f;
    state.r_esp = 0x1000u;
    state.r_fp_top = 0; /* FLD wraps to physical slot 7. */
    for (unsigned i = 0; i < 8; ++i) state.r_fp_stack[i] = sentinel + i;

    sub_000C3200();

    float expected = tanf(angle);
    if (fabsf(tangent_output - expected) > 1e-6f) {
        fprintf(stderr, "FSTP stored %.9g, expected tan(%.9g)=%.9g\n",
                tangent_output, angle, expected);
        return 1;
    }
    if (state.r_fp_top != 0) {
        fprintf(stderr, "TOP=%d after balanced camera idiom, expected 0\n",
                state.r_fp_top);
        return 1;
    }
    if (fabs(state.r_fp_stack[7] - expected) > 1e-6
            || state.r_fp_stack[6] != 1.0) {
        fprintf(stderr, "rotated slots are tan=%g one=%g\n",
                state.r_fp_stack[7], state.r_fp_stack[6]);
        return 1;
    }
    for (unsigned i = 0; i < 6; ++i) {
        if (state.r_fp_stack[i] != sentinel + i) {
            fprintf(stderr, "neighbor slot %u changed to %g\n",
                    i, state.r_fp_stack[i]);
            return 1;
        }
    }
    puts("OK");
    return 0;
}
"""
        _compile_and_run(source)

    def test_fincstp_fdecstp_rotate_top_with_wrap_and_preserve_values(self):
        code = "\n".join((
            _translate(0x000C3300, ROTATE_UP_IMAGE),
            _translate(0x000C3310, ROTATE_DOWN_IMAGE),
        ))
        source = _C_RUNTIME + code + r"""
static int slots_unchanged(void) {
    for (unsigned i = 0; i < 8; ++i) {
        if (state.r_fp_stack[i] != 100.25 + i) {
            fprintf(stderr, "physical slot %u moved or changed: %.17g\n",
                    i, state.r_fp_stack[i]);
            return 0;
        }
    }
    return 1;
}
int main(void) {
    state.r_esp = 0x1000u;
    for (unsigned i = 0; i < 8; ++i) state.r_fp_stack[i] = 100.25 + i;

    state.r_fp_top = 7;
    sub_000C3300(); /* FINCSTP wraps 7 -> 0. */
    if (state.r_fp_top != 0 || !slots_unchanged()
            || state.r_fp_stack[state.r_fp_top] != 100.25
            || state.r_fp_stack[(state.r_fp_top + 1) & 7] != 101.25) {
        fprintf(stderr, "FINCSTP wrap failed: TOP=%d\n", state.r_fp_top);
        return 1;
    }

    state.r_fp_top = 0;
    sub_000C3310(); /* FDECSTP wraps 0 -> 7. */
    if (state.r_fp_top != 7 || !slots_unchanged()
            || state.r_fp_stack[state.r_fp_top] != 107.25
            || state.r_fp_stack[(state.r_fp_top + 1) & 7] != 100.25) {
        fprintf(stderr, "FDECSTP wrap failed: TOP=%d\n", state.r_fp_top);
        return 1;
    }

    state.r_fp_top = 2;
    sub_000C3300();
    if (state.r_fp_top != 3 || !slots_unchanged()) {
        fprintf(stderr, "FINCSTP step failed: TOP=%d\n", state.r_fp_top);
        return 1;
    }
    state.r_fp_top = 2;
    sub_000C3310();
    if (state.r_fp_top != 1 || !slots_unchanged()) {
        fprintf(stderr, "FDECSTP step failed: TOP=%d\n", state.r_fp_top);
        return 1;
    }
    puts("OK");
    return 0;
}
"""
        _compile_and_run(source)


if __name__ == "__main__":
    unittest.main()
