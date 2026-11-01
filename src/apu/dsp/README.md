# MCPX DSP56300 core

This directory vendors the selected C DSP implementation from xemu **v0.8.136**
at commit `fc24584ce88f0915ad7f04775bb7712c2e3f49ee`. The interpreter is the
historical DSP56300 core (`dsp_cpu.c` plus `dsp_emu.c.inc` and
`dsp_dis.c.inc`), with xemu's MCPX DSP runtime, DMA implementation, and GP/EP
MMIO behavior.

The original files retain their per-file license headers. The CPU/runtime
files are GPL-2.0-or-later; the DMA and GP/EP files are LGPL-2.1-or-later.
See the runtime-root `NOTICE`, `LICENSES/GPL-2.0.txt`, and
`LICENSES/LGPL-2.1.txt`.

The local adaptation keeps `apu_state.h` as the authoritative CPU/DMA state
layout, replaces QEMU support calls with the adjacent compatibility shims,
routes every SGE/FIFO transfer through `apu_phys()` page by page, and exposes
GP/EP MMIO through the standalone APU dispatcher. The CPU interpreter and DMA
algorithms remain the pinned upstream implementation.

| Local file | Pinned upstream path | License |
| --- | --- | --- |
| `dsp_cpu.c`, `dsp_cpu.h`, `dsp_cpu_regs.h` | `hw/xbox/mcpx/apu/dsp/` | GPL-2.0-or-later |
| `dsp_emu.c.inc`, `dsp_dis.c.inc` | `hw/xbox/mcpx/apu/dsp/` | GPL-2.0-or-later |
| `dsp.c`, `dsp.h`, `dsp_state.h` | `hw/xbox/mcpx/apu/dsp/` | GPL-2.0-or-later |
| `dsp_dma.c`, `dsp_dma.h`, `dsp_dma_regs.h` | `hw/xbox/mcpx/apu/dsp/` | LGPL-2.1-or-later |
| `gp_ep.c`, `gp_ep.h` | `hw/xbox/mcpx/apu/dsp/` | LGPL-2.1-or-later |

The QEMU headers under `qemu/`, `debug.h`, and `trace.h` are local shims. They
provide only the standalone platform surface required by the selected source;
QEMU's generated trace hooks remain disabled.
