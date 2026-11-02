/* Run: cc -std=c11 -Wall -Wextra -Werror tests/nv2a_vk_foveation_math_test.c -lm -o /tmp/foveation-math && /tmp/foveation-math */
#include "../src/nv2a_vk/nv2a_vk_foveation_math.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    const float tan[2][4] = { {-1.6567f,1.2205f,1.1712f,-1.7357f}, {-1.2019f,1.6745f,1.1770f,-1.7123f} };
    const float direction[5][3] = { {0,0,-1}, {-0.5f,0,-1}, {0.5f,0,-1}, {0,0.5f,-1}, {0,-0.5f,-1} };
    float uv[2], center[2][2], bad[4];
    int e, i;
    for (e = 0; e < 2; e++) {
        assert(nvkxr_gaze_project(direction[0], tan[e], center[e]));
        assert(fabsf(center[e][0] - (e ? .41785f : .57580f)) < .0001f);
        assert(fabsf(center[e][1] - (e ? .40737f : .40290f)) < .0001f);
        for (i = 0; i < 5; i++) {
            int32_t x, y;
            assert(nvkxr_gaze_project(direction[i], tan[e], uv));
            x = nvkxr_density_offset(uv[0], center[e][0], 1728, 8);
            y = nvkxr_density_offset(uv[1], center[e][1], 1728, 8);
            assert(x % 8 == 0 && y % 8 == 0);
            assert(fabsf(x - (uv[0] - center[e][0]) * 1728) <= 4.001f);
            assert(fabsf(y - (uv[1] - center[e][1]) * 1728) <= 4.001f);
            if (!i) assert(x == 0 && y == 0);
            if (i == 1) assert(x < 0 && y == 0);
            if (i == 2) assert(x > 0 && y == 0);
            if (i == 3) assert(x == 0 && y < 0);
            if (i == 4) assert(x == 0 && y > 0);
        }
    }
    assert(center[0][0] > center[1][0] + .15f);
    assert(nvkxr_gaze_project((float[]){100,100,-1}, tan[0], uv) && uv[0] == 1 && uv[1] == 0);
    assert(!nvkxr_gaze_project((float[]){NAN,0,-1}, tan[0], uv));
    assert(!nvkxr_gaze_project((float[]){0,0,1}, tan[0], uv));
    for (i = 0; i < 4; i++) bad[i] = tan[0][i];
    bad[0] = -INFINITY;
    assert(!nvkxr_gaze_project(direction[0], bad, uv));
    assert(nvkxr_density_offset(NAN, .5f, 1728, 8) == 0);
    assert(nvkxr_density_offset(.7f, .5f, 1728, 0) == 0);
    assert(nvkxr_density_offset(2, .5f, 1728, 8) == 864);
    assert(nvkxr_density_offset(-1, .5f, 1728, 8) == -864);
    assert(nvkxr_gaze_snapshot_fresh(1100000000ull, 1000000000ull));
    assert(!nvkxr_gaze_snapshot_fresh(1100000001ull, 1000000000ull));
    assert(!nvkxr_gaze_snapshot_fresh(999999999ull, 1000000000ull));
    assert(!nvkxr_gaze_snapshot_fresh(1, 0));
    assert(nvkxr_gaze_hold_valid(1, 1330000000, 1000000000));
    assert(!nvkxr_gaze_hold_valid(1, 1330000001, 1000000000));
    assert(!nvkxr_gaze_hold_valid(0, 1000000000, 1000000000));
    assert(!nvkxr_gaze_hold_valid(1, 999999999, 1000000000));
    puts("foveation production math: asymmetric eyes, direction signs, 8px offsets, invalid/stale/hold fallback passed");
    return 0;
}
