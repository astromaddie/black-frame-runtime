# BLACK Frame native runtime

Initial source is the tracked `xboxrecomp/` tree from
`https://github.com/antoxa2584x/flatout2-sw`, local Frame branch commit
`94a86f0a1b2469fe431fa4740542f1be8fc4990d`.

The native Vulkan renderer, portable generated-code helpers, MMIO rewriting,
and existing OpenXR implementation come from that tree. Original licensing
and attribution files are retained. No retail game files, generated game
function bodies, saves or binaries are included.

BLACK's original Windows runtime remains pinned separately in the parent
project at `third_party/xboxrecomp`. Changes here must preserve provenance
when importing specific fixes from it or other XboxRecomp forks.

## MCPX GP/EP DSP processor

The portable DSP56300 interpreter and GP/EP adapter are imported from the
tracked `xboxrecomp/` tree of `/Users/mads/code/tron2-xboxrecomp` at commit
`f045c279c381c757762beb3b07a97cfb127bc99c`. The DSP integration in that tree
was committed at `fed3ff77988f3efe6d523db880cb477b27fdf9d1`.

The 19 files in `src/apu/dsp/` were imported from that committed module,
including its QEMU compatibility shims, debug/trace headers, and README. The
local changes in that directory add bounded bootstrap/DMA diagnostics and
keep the state declarations aligned. Its CPU/runtime sources derive from xemu
`fc24584ce88f0915ad7f04775bb7712c2e3f49ee`; the donor adapts GP/EP memory
access to this runtime's physical resolver. The processor wrapper and only the
necessary APU state, lifecycle, MMIO, IRQ configuration, and CMake integration
were adapted into this tree. Existing host voice processing and audio mixdown
are retained. No donor audio backend or title-specific mixbin heuristic was
imported.

Per-file license notices remain intact: the DSP CPU/interpreter sources are
GPL-2.0-or-later and the DMA plus GP/EP adapter sources are LGPL-2.1-or-later.
The source module's README records the upstream source files and license split.

## Kelvin semaphore completion

The standalone `src/kernel/nv2a_semaphore.c` implementation follows the RAMHT
lookup, PRAMIN DMA descriptor and inclusive-limit semantics in BLACK's pinned
original runtime (`a40397f9baeceb6970fb3b484d93fe9d49925d91`), specifically
`src/nv2a/kelvin/kelvin.c`, `kelvin_pgraph.c` and `kelvin_render.c`. It adapts
those hardware operations to this runtime's physical mappings and backend
completion callback. Synthetic aperture tests exercise the production helper;
they contain no retail command buffers or game data.
