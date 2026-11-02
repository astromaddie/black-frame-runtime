"""Unresolved call stubs report their target before normal stack cleanup."""

import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))

from tools.recomp.translator import BatchTranslator


_ROOT = Path(__file__).resolve().parents[2]
_INCLUDE = _ROOT / "include"
_TARGET = 0x00124F2C
_NAME = f"sub_{_TARGET:08X}"
_HARNESS = r"""
#include <stdint.h>
#include <stdio.h>
#include "recomp_funcs.h"

RECOMP_TLS RecompRegs _rr[1];
static uint32_t observed_target;
static uint32_t observed_esp;

#ifdef RECOMP_TRACE_UNRESOLVED_STUBS
void recomp_unresolved_stub_log(uint32_t target_va)
{
    observed_target = target_va;
    observed_esp = g_esp;
}
#endif

int main(void)
{
    g_esp = 0x1000u;
    sub_00124F2C();
    if (g_esp != 0x100Cu) {
        fprintf(stderr, "stack cleanup changed: esp=0x%08X\n", g_esp);
        return 1;
    }
#ifdef RECOMP_TRACE_UNRESOLVED_STUBS
    if (observed_target != 0x00124F2Cu || observed_esp != 0x1000u) {
        fprintf(stderr, "diagnostic got target=0x%08X esp=0x%08X\n",
                observed_target, observed_esp);
        return 2;
    }
#else
    if (observed_target || observed_esp) {
        fprintf(stderr, "diagnostic should be disabled by default\n");
        return 3;
    }
#endif
    puts("OK");
    return 0;
}
"""


def _write_production_stub(output_dir):
    """Run the normal split emitter with one unresolved direct-call target."""
    lifter = SimpleNamespace(
        referenced_calls={_TARGET: _NAME},
        unimplemented={},
    )
    translator = SimpleNamespace(
        owned_function_starts=set(),
        lifter=lifter,
        _stub_ret_bytes=lambda addr: 8 if addr == _TARGET else 0,
    )
    batch = object.__new__(BatchTranslator)
    batch.translator = translator
    stats = batch.translate_batch_split([], output_dir=output_dir)
    assert stats["unresolved_stubs"] == 1, stats
    return Path(output_dir) / "recomp_stubs_unresolved.c"


class UnresolvedStubTraceTest(unittest.TestCase):
    def test_production_emitter_and_default_and_enabled_link_paths(self):
        compiler = shutil.which("clang") or shutil.which("gcc")
        self.assertIsNotNone(compiler, "requires clang or gcc to verify link behavior")

        with tempfile.TemporaryDirectory(prefix="unresolved-stub-trace-") as tmp:
            stub_path = _write_production_stub(tmp)
            generated = stub_path.read_text(encoding="utf-8")
            self.assertIn(
                "RECOMP_UNRESOLVED_STUB_HIT(0x00124F2Cu);", generated)
            self.assertLess(
                generated.index("RECOMP_UNRESOLVED_STUB_HIT"),
                generated.index("g_esp += 12"))

            harness_path = Path(tmp) / "harness.c"
            harness_path.write_text(_HARNESS, encoding="utf-8")
            for trace_enabled in (False, True):
                exe = Path(tmp) / ("trace-on" if trace_enabled else "trace-off")
                command = [compiler, "-std=c11", "-I", tmp, "-I", str(_INCLUDE)]
                if trace_enabled:
                    command.append("-DRECOMP_TRACE_UNRESOLVED_STUBS")
                command += [str(harness_path), str(stub_path), "-o", str(exe)]
                compiled = subprocess.run(
                    command, capture_output=True, text=True)
                self.assertEqual(compiled.returncode, 0, compiled.stderr[-3000:])
                ran = subprocess.run([str(exe)], capture_output=True, text=True)
                self.assertEqual(ran.returncode, 0, ran.stdout + ran.stderr)
                self.assertEqual(ran.stdout.strip(), "OK")


if __name__ == "__main__":
    unittest.main()
