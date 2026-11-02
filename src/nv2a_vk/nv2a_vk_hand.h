#ifndef NV2A_VK_HAND_H
#define NV2A_VK_HAND_H
#include <stdint.h>

/* Pose relative to the same yaw/position anchor used by the eye renderer.
 * OpenXR axes: right/up/back, metres; quaternions x/y/z/w. No Vulkan types
 * so title-side hooks can consume tracking without owning XR resources. */
typedef struct {
    float aim_pos[3], aim_quat[4], grip_pos[3], grip_quat[4];
    float units_per_metre;
    uint64_t sequence, predicted_time;
    int hand; /* 0 left, 1 right */
    int synthetic; /* explicit test pose; never reported as physical tracking */
    int grip_valid; /* optional grip; aim remains usable without it */
} Nv2aHandSample;

/* Continuous centerline in the eye anchor's OpenXR metre coordinates.
 * Direction marker only: no collision/impact distance is implied. */
typedef struct { float origin[3], direction[3]; } Nv2aHandRay;

/* Zero if disabled, unfocused, invalid/untracked, or stale. */
int nv2a_vk_hand_sample(Nv2aHandSample *sample);
/* Opt-in title: begin once before update/render, then tag each existing guest
 * FLIP_STALL parameter address before publishing its command. Zero from begin
 * means use original title behavior for that entire frame. */
int nv2a_vk_hand_epoch_begin(Nv2aHandSample *sample);
void nv2a_vk_hand_epoch_tag(uint32_t parameter_address);
void nv2a_vk_hand_epoch_tag_ray(uint32_t parameter_address, const Nv2aHandRay *ray);
/* Must succeed before modifying a shot or temporary weapon upload. */
int nv2a_vk_hand_epoch_prepare_ray(const Nv2aHandRay *ray);
#endif
