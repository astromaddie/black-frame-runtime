/* mcpx_apu_dsp_frame must mix down every bin the guest routed to, not the
 * first two. See README.md for the measurement that found this.
 *
 * Run with: ctest --test-dir <build>   (two arms; see CMakeLists.txt) */
#include "apu_state.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The bins a title's 3D positional voices actually land in, from JSRF's own
 * V0BIN..V3BIN. 6 and 8 are even (left), 7 and 9 odd (right), so a mixdown
 * that preserves the guest's stereo pairing puts signal on both channels. */
#define EFFECT_BIN_LO 6
#define EFFECT_BIN_HI 10

int main(void)
{
    const char *expect_env = getenv("APU_MIXDOWN_EXPECT");
    const int expect_heard = expect_env ? atoi(expect_env) : 1;

    /* A zeroed monitor state selects MON_AC97, not MON_VP, so the established
     * host mixdown path runs. These cores are unbootstrapped because this test
     * is only about the host output fallback. */
    MCPXAPUState *d = (MCPXAPUState *)calloc(1, sizeof(*d));
    static float mixbins[NUM_MIXBINS][NUM_SAMPLES_PER_FRAME];
    int i, b, nonzero_left = 0, nonzero_right = 0;

    if (!d) { fprintf(stderr, "out of memory\n"); return 2; }

    /* Signal ONLY above bin 1. Bins 0 and 1 stay silent, so anything that
     * arrives can only have come from the wider mixdown. */
    for (b = EFFECT_BIN_LO; b <= EFFECT_BIN_HI; ++b)
        for (i = 0; i < NUM_SAMPLES_PER_FRAME; ++i)
            mixbins[b][i] = 0.5f;

    /* The downmix gains are set up by the DSP init, and the output limiter
     * delays by APU_LIMITER_LOOKAHEAD samples (two frames): run past the
     * delay and read every sub-frame slice the frames wrote. */
    if (!mcpx_apu_dsp_init(d)) {
        fprintf(stderr, "FAIL: DSP core initialization failed\n");
        free(d);
        return 2;
    }
    mcpx_apu_dsp_output_init();
    for (int f = 0; f < 4; ++f) {
        d->ep_frame_div = f;
        mcpx_apu_dsp_frame(d, mixbins);
    }

    for (i = 0; i < 4 * NUM_SAMPLES_PER_FRAME; ++i) {
        if (d->monitor.frame_buf[i][0]) nonzero_left = 1;
        if (d->monitor.frame_buf[i][1]) nonzero_right = 1;
    }

    if (expect_heard) {
        if (!nonzero_left || !nonzero_right) {
            fprintf(stderr,
                    "FAIL: signal in bins %d..%d did not reach the frame "
                    "buffer (left=%d right=%d). Every 3D voice a title plays "
                    "is being discarded.\n",
                    EFFECT_BIN_LO, EFFECT_BIN_HI, nonzero_left, nonzero_right);
            mcpx_apu_dsp_finalize(d);
            free(d);
            return 1;
        }
        puts("PASS: bins above 1 reach the output on both channels.");
    } else {
        /* The negative control. Without it, a mixdown that ignored its own
         * switch would pass the arm above and silently reintroduce nothing. */
        if (nonzero_left || nonzero_right) {
            fprintf(stderr,
                    "FAIL: RECOMP_APU_MIXDOWN_ALL=0 still mixed bins above 1 "
                    "(left=%d right=%d), so the on arm proves nothing.\n",
                    nonzero_left, nonzero_right);
            mcpx_apu_dsp_finalize(d);
            free(d);
            return 1;
        }
        puts("PASS: with the switch off the same signal is discarded, "
             "which is the behaviour this change replaces.");
    }

    mcpx_apu_dsp_finalize(d);
    free(d);
    return 0;
}
