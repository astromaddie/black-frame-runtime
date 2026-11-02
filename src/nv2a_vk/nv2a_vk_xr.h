/*
 * nv2a_vk_xr.h -- OpenXR on nv2a_vk's own Vulkan device (Linux; the Steam
 * Frame). Built with NV2A_VK_XR (CMake option), turned on at run time by
 * RECOMP_XR=1; without it nothing here runs and the renderer is as before.
 *
 * The runtime makes the Vulkan instance and device (XR_KHR_vulkan_enable2)
 * in nv2a_vk.c's ready(). A headset thread then runs the frame loop on its
 * own (xrWaitFrame paces it, independent of the game's flips): it shows the
 * newest picture the renderer published and otherwise resubmits the last
 * one, with the poses it was drawn for. All queue work, both threads', goes
 * through nv2a_vk_queue_lock().
 *
 * Pictures arrive in three slots (one the headset shows, one ready, one the
 * renderer fills). A slot holds the frame's flat picture and, for a race
 * frame, the two eye images nv2a_vk.c drew by replaying the frame for the
 * views nvkxr_eyes() handed out. Stereo slots go to a projection layer at
 * those views' poses; anything else goes on a flat screen ahead of the
 * player ("cinema", over black eyes).
 *
 * Settings (environment; the Frame launcher's vr-diag file sets them for a
 * run): RECOMP_XR_EYE_SCALE (1: the runtime's recommended eye size),
 * RECOMP_XR_REFRESH (Hz to ask for, 90), RECOMP_XR_WORLD_SCALE (game units
 * per metre, 1), RECOMP_XR_SCREEN_DISTANCE / _WIDTH (metres, 2.2 / 2.6).
 * Unattended checks: RECOMP_XR_FORCE_RENDER=1 (submit layers while the
 * headset is in standby, and use fixed eyes when it has no pose),
 * RECOMP_XR_FAKE_VIEWS=1 (fixed eyes: RECOMP_XR_FAKE_IPD metres, 0.064;
 * 90-degree views; RECOMP_XR_FAKE_YAW degrees, left positive, or a list
 * "0,90,180" stepped every RECOMP_XR_FAKE_YAW_SECONDS, 15),
 * RECOMP_XR_DUMP=<prefix> (every RECOMP_XR_DUMP_SECONDS, 5: the shown
 * picture as <prefix>NNN-L/R/M.bmp or NNN-S.bmp, with the views in the log),
 * RECOMP_XR_TEST_EYES=1 (cinema's background eyes red and blue).
 *
 * The HUD of a stereo slot (premultiplied alpha, solved by nv2a_vk.c from
 * the HUD drawn over black and over white) goes on a panel that follows the
 * head's yaw and pitch, never its roll: RECOMP_XR_HUD_DISTANCE (1.6 m),
 * RECOMP_XR_HUD_ANGLE (degrees wide, 44), RECOMP_XR_HUD_DOWN (degrees the
 * panel sits below the gaze, 0). RECOMP_XR_HUD=0: the HUD stays in the eyes.
 *
 * Controls (while the session has focus, the title's first pad comes from
 * the controllers instead of the host's): the Frame profile first (gamepad
 * one to one: sticks, triggers, ABXY on the right, D-pad on the left,
 * bumpers = Black/White, Menu = Start, View = Back), Index and Touch as
 * fallbacks. View held 1 s: recentre (the game camera's anchor, the cinema
 * screen), with a buzz on both hands; a shorter press is Back. Rumble goes
 * to the controllers' haptics. A system recentre (reference space change)
 * recentres too.
 */
#ifndef NV2A_VK_XR_H
#define NV2A_VK_XR_H

#include <stdint.h>
#include "nv2a_vk_hand.h"
#include <vulkan/vulkan.h>

#define NVKXR_SLOTS 3

typedef struct {
    VkInstance inst;
    VkPhysicalDevice pd;
    VkDevice dev;
    VkQueue queue;
    uint32_t qfam;
} Nv2aVkXrCore;

/* An eye relative to the game camera (the anchor): OpenXR axes (x right,
 * y up, z back), metres; its field of view as tangents (left, right, up,
 * down; left and down negative). */
typedef struct {
    float pos[3], quat[4], tan[4];
    float gaze[2];             /* projected top-down UV, same located-view snapshot */
    int gaze_mode;             /* 0 fixed fallback, 1 tracked, 2 brief blink hold */
} nvkxr_eye;

/* RECOMP_XR=1 asked for it (and, after nvkxr_prepare, the runtime is up). */
int nvkxr_wanted(void);
int nvkxr_hand_sample(Nv2aHandSample *sample);
int nvkxr_hand_epoch_begin(Nv2aHandSample *sample);
void nvkxr_hand_epoch_tag(uint32_t parameter_address);
void nvkxr_hand_epoch_tag_ray(uint32_t parameter_address, const Nv2aHandRay *ray);
int nvkxr_hand_epoch_prepare_ray(const Nv2aHandRay *ray);
int nvkxr_hand_render_ray(Nv2aHandRay *ray);
void nvkxr_hand_epoch_take(uint32_t parameter_address);
/* Before the Vulkan instance: the OpenXR instance and system. 0: no
 * headset, run as without. */
int nvkxr_prepare(void);
VkResult nvkxr_create_instance(const VkInstanceCreateInfo *ci, VkInstance *out);
VkPhysicalDevice nvkxr_physical_device(VkInstance inst);
VkResult nvkxr_create_device(VkPhysicalDevice pd, const VkDeviceCreateInfo *ci, VkDevice *out);
/* The device is up: session, swapchains, headset thread. */
void nvkxr_start(const Nv2aVkXrCore *core);
int nvkxr_presenting(void);

/* The renderer's side, at a flip. nvkxr_back_slot: a slot the headset
 * neither shows nor has queued (-1 when not presenting). nvkxr_eyes: the
 * eyes to draw slot k for, from the newest located views (kept with the
 * slot); 0 when there are none yet. nvkxr_eye_size: the eye images' size.
 * nvkxr_publish: after the frame's commands were submitted, slot k holds
 * the flat picture `flat` (fw x fh) and, when stereo, the eyes `eye`
 * (ew x eh); all B8G8R8A8_UNORM in GENERAL layout, written by work already
 * on the queue. */
int nvkxr_back_slot(void);
int nvkxr_eyes(int k, nvkxr_eye eyes[2], float *scale);
void nvkxr_eye_size(uint32_t *w, uint32_t *h);
/* 1: the HUD goes on its panel (leave it out of the eyes, publish it). */
int nvkxr_hud_panel(void);
void nvkxr_publish(int k, int stereo, VkImage flat, uint32_t fw, uint32_t fh,
                   const VkImage eye[2], uint32_t ew, uint32_t eh,
                   VkImage hud, uint32_t hw, uint32_t hh);

/* nv2a_vk.c: the one queue's lock (every vkQueueSubmit, present and the
 * runtime calls that may use the queue). */
void nv2a_vk_queue_lock(void);
void nv2a_vk_queue_unlock(void);

#endif
