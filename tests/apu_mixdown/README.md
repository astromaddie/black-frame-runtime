# apu_mixdown

`mcpx_apu_dsp_frame` retains a dry host downmix of all guest-routed bins, even
though the GP/EP processor programs now execute. This test protects that host
fallback: bins 2..31 must reach output with the default all-bin mixdown, and
the explicit two-bin mode must continue to discard them.

Titles route their 3D positional voices — their sound effects — to bins above
1. Measured on Jet Set Radio Future over one 200 s gameplay run:

    [APU-BIN] 2D heard=557466 lost=0
              3D heard=0      lost=377768
              lost by bin: 6,7,8,9,10

Music is on 2D voices and lands in bins 0 and 1, which is why it was always
audible while no effect ever was.

## Running

    cmake -S tests/apu_mixdown -B build/apu-mixdown
    cmake --build build/apu-mixdown
    ctest --test-dir build/apu-mixdown

Two tests, and both matter. `apu_mixdown_all` puts a signal only in bins 6..10
and requires it to reach the frame buffer. `apu_mixdown_two_bins` requires the
same signal to be *lost* with the switch off — without that arm, a mixdown
that ignored its own switch would pass.
