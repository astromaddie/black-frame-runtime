# BLACK Frame Runtime

The native Xbox runtime behind [black-vr-frame](https://github.com/astromaddie/black-vr-frame), my standalone BLACK (2006) port for the Steam Frame. It's a C runtime for statically recompiled original Xbox games, built for Linux ARM64 with Vulkan and OpenXR.

This isn't a game and you can't run anything from it on its own. black-vr-frame pulls it in as a submodule (`third_party/frame-runtime`) and builds BLACK against it. If you want to play BLACK on a Frame, start there.

## What's in it

- A kernel and hardware layer for recompiled Xbox code: memory, threads, USB gamepad, MMIO
- An NV2A (Xbox GPU) renderer on Vulkan, with an OpenXR path that replays recorded draws once per eye, multiview and gaze foveation
- The MCPX audio processor, with a real DSP56300 core running the game's own audio programs
- Portable helpers for the generated code, such as the x87 stack and flags

No game files, no generated game code and no binaries are in this repo. You build it together with a game's generated sources from your own copy of the disc.

## Where it comes from

It started from the native Xbox runtime in [flatout2-sw](https://github.com/antoxa2584x/flatout2-sw) by antoxa2584x, which is an [XboxRecomp](https://github.com/sp00nznet/xboxrecomp) tree by sp00nz. I changed it for BLACK on the Frame: the DSP, semaphores, x87 fixes, multiview, foveation and the OpenXR pieces. [FRAME_PROVENANCE.md](FRAME_PROVENANCE.md) lists what was imported from where.

The XboxRecomp README is kept as [docs/UPSTREAM_README.md](docs/UPSTREAM_README.md). It describes the Windows toolkit, which is mostly not what this repo builds.

## License

The XboxRecomp code is MIT, see [LICENSE](LICENSE). The files taken from xemu keep their own licenses: the MCPX APU files and `src/apu/dsp/` DMA and GP/EP files are LGPL-2.1-or-later, and the DSP56300 CPU files in `src/apu/dsp/` are GPL-2.0-or-later. A binary that links the GPL files falls under those terms. [NOTICE](NOTICE) has the full list and [LICENSES](LICENSES) has the texts.

This is a personal project. I'm not promising support or releases.
