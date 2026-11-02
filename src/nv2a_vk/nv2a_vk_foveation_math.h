/* Shared, side-effect-free gaze projection and native density-offset math. */
#ifndef NV2A_VK_FOVEATION_MATH_H
#define NV2A_VK_FOVEATION_MATH_H
#include <math.h>
#include <stdint.h>
static inline int nvkxr_gaze_project(const float d[3], const float t[4], float uv[2])
{
    if (!isfinite(t[0]) || !isfinite(t[1]) || !isfinite(t[2]) || !isfinite(t[3])) return 0;
    if (!isfinite(d[0]) || !isfinite(d[1]) || !isfinite(d[2]) || d[2] >= -0.1f
        || !(t[0] < 0 && t[1] > 0 && t[2] > 0 && t[3] < 0)) return 0;
    uv[0] = (d[0] / -d[2] - t[0]) / (t[1] - t[0]);
    uv[1] = (t[2] - d[1] / -d[2]) / (t[2] - t[3]);
    uv[0] = fminf(1.0f, fmaxf(0.0f, uv[0]));
    uv[1] = fminf(1.0f, fmaxf(0.0f, uv[1]));
    return 1;
}
static inline int32_t nvkxr_density_offset(float center, float base, uint32_t extent, uint32_t granularity)
{
    if (!granularity || !extent || !isfinite(center) || !isfinite(base)) return 0;
    center = fminf(1.0f, fmaxf(0.0f, center));
    return (int32_t)lroundf((center - base) * extent / granularity) * (int32_t)granularity;
}
static inline int nvkxr_gaze_hold_valid(int have, int64_t now, int64_t last_good)
{
    return have && last_good > 0 && now >= last_good && now - last_good <= 330000000;
}
static inline int nvkxr_gaze_snapshot_fresh(uint64_t now, uint64_t stamp)
{
    return stamp && now >= stamp && now - stamp <= 100000000ull;
}
#endif
