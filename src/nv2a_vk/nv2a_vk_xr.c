/*
 * nv2a_vk_xr.c -- OpenXR on nv2a_vk's Vulkan device. See nv2a_vk_xr.h.
 *
 * Adapted from Burnout 3's (Takedawn) nv2a_vk_xr.c: the same instance and
 * device creation through XR_KHR_vulkan_enable2, the same three-slot handoff
 * and headset thread, sRGB swapchains with the already gamma-encoded picture
 * copied in bit for bit (a copy, not a blit), a projection layer in every
 * frame, "[openxr]" and "[vr-perf]" log lines; the controllers as the
 * title's first pad and the HUD panel, as there.
 */
#include "nv2a_vk_xr.h"
#include "nv2a_vk_foveation_math.h"
#include "nv2a_vk_epoch.h"
#include "nv2a_vk_hand_math.h"
#include "../input/xinput_xbox.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define XR_USE_GRAPHICS_API_VULKAN
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#define FRAME_PROFILE "/interaction_profiles/valve/frame_controller_valve"

typedef struct {
    XrSwapchain handle;
    uint32_t w, h, count;
    XrSwapchainImageVulkan2KHR *images;
} Swapchain;

typedef struct {
    VkImage flat, eye[2], hud;
    uint32_t fw, fh, ew, eh, hw, hh;
    int stereo;
    XrView view[2];             /* the views the eyes were drawn for */
} Slot;

static struct {
    int wanted;                 /* -1 unknown */
    int prepared, started;
    XrInstance instance;
    XrSystemId system;
    XrSession session;
    volatile int running, focused, quit;
    XrSpace local, view;
    int refresh_ext, frame_controller, gaze_ext;
    XrAction gaze_action;
    XrSpace gaze_space;
    int actions_synced, gaze_have;
    float gaze_dir[3], gaze_seen[3];
    XrTime gaze_last_good, gaze_last_update;
    Nv2aVkXrCore core;
    /* the HUD panel */
    Swapchain hud;
    int shown_hud, hud_on;
    float hud_distance, hud_width, hud_down;
    /* controls */
    XrActionSet set;
    XrAction stick_l, stick_r, trigger_l, trigger_r, a, b, x, y, bumper_l, bumper_r, menu, view_button,
             thumb_l, thumb_r, dpad_up, dpad_down, dpad_left, dpad_right, haptic;
    XrPath hand[2];
    XrAction hand_aim, hand_grip;
    XrSpace hand_space[2][2]; /* hand, aim/grip */
    int dominant_hand, latest_hand_valid;
    Nv2aHandSample latest_hand;
    uint64_t hand_sequence;
    pthread_mutex_t pad_lock;
    XBOX_INPUT_STATE pad;
    int pad_valid, rumble_pending;
    WORD rumble[2];
    XrTime view_down;           /* when View went down (0: up) */
    int view_long;              /* this press already recentred */
    XrTime back_until;          /* a short View press: Back until then */
    volatile int recentre;      /* recentre at the next located views */
    Swapchain black[2];         /* the eyes behind the screen */
    Swapchain screen;           /* the flat picture */
    Swapchain st_eye[2];        /* stereo eyes */
    int black_drawn, screen_valid, shown_stereo;
    XrView shown_view[2];
    XrViewConfigurationView config_views[2];
    float distance, width, aspect;
    XrPosef screen_pose;
    int screen_placed;
    /* the handoff */
    pthread_mutex_t slot_lock;
    Slot slot[NVKXR_SLOTS];
    int back, ready, front;
    uint64_t published;
    /* views for the renderer */
    pthread_mutex_t view_lock;
    XrView latest[2];
    int latest_valid, fake_views, force_render;
    float latest_gaze[2][2];
    int latest_gaze_mode;
    uint64_t latest_views_ns;
    XrPosef anchor;
    int anchor_set;
    float world_scale;
    /* fake views */
    float fake_half, fake_yaw[8], fake_step;
    int fake_nyaw;
    uint64_t t_start;
    /* the headset thread's commands */
    VkCommandPool pool;
    VkCommandBuffer cmd;
    VkFence fence;
    int cmd_pending;
    XrTime predicted;
    XrDuration period;
    /* [vr-perf] */
    uint64_t perf_t0, perf_frames, perf_new, perf_stereo, perf_missed, perf_wait_ns, perf_published,
             perf_unrendered;
    /* dumps */
    const char *dump;
    float dump_every;
    uint64_t dump_last;
    int dump_n;
    VkBuffer dump_buf;
    VkDeviceMemory dump_mem;
    VkDeviceSize dump_size;
    void *dump_map;
} s_xr = { .wanted = -1, .slot_lock = PTHREAD_MUTEX_INITIALIZER, .view_lock = PTHREAD_MUTEX_INITIALIZER,
           .pad_lock = PTHREAD_MUTEX_INITIALIZER, .back = -1, .ready = -1, .front = -1 };

/* view_lock protects queue ownership and immutable snapshots. The producer
 * is the guest main thread; the consumer is the PB scanner/render thread. */
typedef struct {
    XrView view[2];
    XrPosef anchor;
    float gaze[2][2], scale;
    int gaze_mode;
    Nv2aHandSample hand;
    Nv2aHandRay ray;
    int ray_valid;
} HandEpoch;
static NvkEpochQueue s_hand_epochs;
static HandEpoch s_hand_epoch[NVK_EPOCH_SLOTS], s_render_epoch;
static _Thread_local int s_hand_producer = -1;
static _Thread_local int s_hand_ray_producer = -1, s_hand_ray_published;
static int s_render_epoch_valid;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static int xr_ok(XrResult r, const char *what)
{
    if (XR_SUCCEEDED(r))
        return 1;
    {
        char msg[XR_MAX_RESULT_STRING_SIZE];
        if (s_xr.instance && XR_SUCCEEDED(xrResultToString(s_xr.instance, r, msg)))
            fprintf(stderr, "[openxr] %s failed: %s\n", what, msg);
        else
            fprintf(stderr, "[openxr] %s failed: %d\n", what, (int)r);
    }
    return 0;
}

static float env_float(const char *name, float fallback)
{
    const char *e = getenv(name);
    return e && *e ? (float)atof(e) : fallback;
}

static PFN_xrVoidFunction xr_fn(const char *name)
{
    PFN_xrVoidFunction f = NULL;
    if (!XR_SUCCEEDED(xrGetInstanceProcAddr(s_xr.instance, name, &f)))
        return NULL;
    return f;
}

/* ── Instance, device, session ────────────────────────────────────────── */

static int has_extension(const XrExtensionProperties *list, uint32_t n, const char *name)
{
    uint32_t i;
    for (i = 0; i < n; i++)
        if (!strcmp(list[i].extensionName, name))
            return 1;
    return 0;
}

int nvkxr_wanted(void)
{
    if (s_xr.wanted < 0) {
        const char *e = getenv("RECOMP_XR");
        s_xr.wanted = e && *e == '1';
    }
    return s_xr.wanted;
}

int nvkxr_prepare(void)
{
    XrInstanceCreateInfo ici = { XR_TYPE_INSTANCE_CREATE_INFO };
    XrSystemGetInfo sgi = { XR_TYPE_SYSTEM_GET_INFO };
    XrExtensionProperties *exts;
    const char *enable[5];
    uint32_t n = 0, count;

    if (s_xr.prepared || !nvkxr_wanted())
        return s_xr.prepared;
    if (!XR_SUCCEEDED(xrEnumerateInstanceExtensionProperties(NULL, 0, &n, NULL)) || !n) {
        fprintf(stderr, "[openxr] no OpenXR runtime; no headset\n");
        s_xr.wanted = 0;
        return 0;
    }
    exts = (XrExtensionProperties *)calloc(n, sizeof *exts);
    for (count = 0; count < n; count++)
        exts[count].type = XR_TYPE_EXTENSION_PROPERTIES;
    xrEnumerateInstanceExtensionProperties(NULL, n, &n, exts);
    if (!has_extension(exts, n, XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME)) {
        fprintf(stderr, "[openxr] the runtime has no %s; no headset\n", XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME);
        free(exts);
        s_xr.wanted = 0;
        return 0;
    }
    count = 0;
    enable[count++] = XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME;
    s_xr.frame_controller = has_extension(exts, n, "XR_VALVE_frame_controller_interaction");
    if (s_xr.frame_controller)
        enable[count++] = "XR_VALVE_frame_controller_interaction";
    s_xr.refresh_ext = has_extension(exts, n, XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME);
    if (s_xr.refresh_ext)
        enable[count++] = XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME;
    {
        const char *f = getenv("RECOMP_XR_FOVEATION");
        s_xr.gaze_ext = f && !strcmp(f, "2")
            && has_extension(exts, n, XR_EXT_EYE_GAZE_INTERACTION_EXTENSION_NAME);
        if (s_xr.gaze_ext)
            enable[count++] = XR_EXT_EYE_GAZE_INTERACTION_EXTENSION_NAME;
    }
    free(exts);

    snprintf(ici.applicationInfo.applicationName, sizeof ici.applicationInfo.applicationName, "FlatOut2VR");
    ici.applicationInfo.applicationVersion = 1;
    snprintf(ici.applicationInfo.engineName, sizeof ici.applicationInfo.engineName, "xboxrecomp");
    ici.applicationInfo.apiVersion = XR_API_VERSION_1_0;
    ici.enabledExtensionCount = count;
    ici.enabledExtensionNames = enable;
    if (!xr_ok(xrCreateInstance(&ici, &s_xr.instance), "xrCreateInstance")) {
        s_xr.wanted = 0;
        return 0;
    }
    sgi.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    if (!xr_ok(xrGetSystem(s_xr.instance, &sgi, &s_xr.system), "xrGetSystem")) {
        xrDestroyInstance(s_xr.instance);
        s_xr.instance = XR_NULL_HANDLE;
        s_xr.wanted = 0;
        return 0;
    }
    {
        PFN_xrGetVulkanGraphicsRequirements2KHR req_fn =
            (PFN_xrGetVulkanGraphicsRequirements2KHR)xr_fn("xrGetVulkanGraphicsRequirements2KHR");
        XrGraphicsRequirementsVulkan2KHR req = { XR_TYPE_GRAPHICS_REQUIREMENTS_VULKAN2_KHR };
        if (req_fn && xr_ok(req_fn(s_xr.instance, s_xr.system, &req), "xrGetVulkanGraphicsRequirements2KHR"))
            fprintf(stderr, "[openxr] Vulkan %u.%u to %u.%u\n",
                    (unsigned)XR_VERSION_MAJOR(req.minApiVersionSupported),
                    (unsigned)XR_VERSION_MINOR(req.minApiVersionSupported),
                    (unsigned)XR_VERSION_MAJOR(req.maxApiVersionSupported),
                    (unsigned)XR_VERSION_MINOR(req.maxApiVersionSupported));
    }
    s_xr.prepared = 1;
    fprintf(stderr, "[openxr] instance ready (refresh extension %s, Frame controller profile %s)\n",
            s_xr.refresh_ext ? "yes" : "no", s_xr.frame_controller ? "yes" : "no");
    return 1;
}

VkResult nvkxr_create_instance(const VkInstanceCreateInfo *ci, VkInstance *out)
{
    PFN_xrCreateVulkanInstanceKHR fn = (PFN_xrCreateVulkanInstanceKHR)xr_fn("xrCreateVulkanInstanceKHR");
    XrVulkanInstanceCreateInfoKHR info = { XR_TYPE_VULKAN_INSTANCE_CREATE_INFO_KHR };
    VkResult vr = VK_ERROR_INITIALIZATION_FAILED;
    if (!fn)
        return vr;
    info.systemId = s_xr.system;
    info.pfnGetInstanceProcAddr = vkGetInstanceProcAddr;
    info.vulkanCreateInfo = ci;
    if (!xr_ok(fn(s_xr.instance, &info, out, &vr), "xrCreateVulkanInstanceKHR"))
        return VK_ERROR_INITIALIZATION_FAILED;
    return vr;
}

VkPhysicalDevice nvkxr_physical_device(VkInstance inst)
{
    PFN_xrGetVulkanGraphicsDevice2KHR fn = (PFN_xrGetVulkanGraphicsDevice2KHR)xr_fn("xrGetVulkanGraphicsDevice2KHR");
    XrVulkanGraphicsDeviceGetInfoKHR info = { XR_TYPE_VULKAN_GRAPHICS_DEVICE_GET_INFO_KHR };
    VkPhysicalDevice pd = VK_NULL_HANDLE;
    if (!fn)
        return VK_NULL_HANDLE;
    info.systemId = s_xr.system;
    info.vulkanInstance = inst;
    if (!xr_ok(fn(s_xr.instance, &info, &pd), "xrGetVulkanGraphicsDevice2KHR"))
        return VK_NULL_HANDLE;
    return pd;
}

VkResult nvkxr_create_device(VkPhysicalDevice pd, const VkDeviceCreateInfo *ci, VkDevice *out)
{
    PFN_xrCreateVulkanDeviceKHR fn = (PFN_xrCreateVulkanDeviceKHR)xr_fn("xrCreateVulkanDeviceKHR");
    XrVulkanDeviceCreateInfoKHR info = { XR_TYPE_VULKAN_DEVICE_CREATE_INFO_KHR };
    VkResult vr = VK_ERROR_INITIALIZATION_FAILED;
    if (!fn)
        return vr;
    info.systemId = s_xr.system;
    info.pfnGetInstanceProcAddr = vkGetInstanceProcAddr;
    info.vulkanPhysicalDevice = pd;
    info.vulkanCreateInfo = ci;
    if (!xr_ok(fn(s_xr.instance, &info, out, &vr), "xrCreateVulkanDeviceKHR"))
        return VK_ERROR_INITIALIZATION_FAILED;
    return vr;
}

static int make_swapchain(Swapchain *sc, uint32_t w, uint32_t h, const char *what)
{
    XrSwapchainCreateInfo info = { XR_TYPE_SWAPCHAIN_CREATE_INFO };
    int64_t formats[64];
    uint32_t n = 0, i;
    int64_t chosen = 0;
    int ok;

    xrEnumerateSwapchainFormats(s_xr.session, 64, &n, formats);
    /* sRGB in the pictures' channel order: the copy into it is bit for bit,
     * and the compositor decodes the game's gamma-encoded bytes once. */
    for (i = 0; i < n && !chosen; i++)
        if (formats[i] == VK_FORMAT_B8G8R8A8_SRGB)
            chosen = formats[i];
    if (!chosen) {
        fprintf(stderr, "[openxr] no B8G8R8A8_SRGB swapchain format (%u offered:", n);
        for (i = 0; i < n; i++)
            fprintf(stderr, " %lld", (long long)formats[i]);
        fprintf(stderr, ")\n");
        return 0;
    }
    info.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
    info.format = chosen;
    info.sampleCount = 1;
    info.width = w;
    info.height = h;
    info.faceCount = 1;
    info.arraySize = 1;
    info.mipCount = 1;
    nv2a_vk_queue_lock();
    ok = xr_ok(xrCreateSwapchain(s_xr.session, &info, &sc->handle), "xrCreateSwapchain");
    nv2a_vk_queue_unlock();
    if (!ok)
        return 0;
    xrEnumerateSwapchainImages(sc->handle, 0, &sc->count, NULL);
    sc->images = (XrSwapchainImageVulkan2KHR *)calloc(sc->count, sizeof *sc->images);
    for (i = 0; i < sc->count; i++)
        sc->images[i].type = XR_TYPE_SWAPCHAIN_IMAGE_VULKAN2_KHR;
    xrEnumerateSwapchainImages(sc->handle, sc->count, &sc->count, (XrSwapchainImageBaseHeader *)sc->images);
    sc->w = w;
    sc->h = h;
    fprintf(stderr, "[openxr] %s swapchain %ux%u, %u images\n", what, w, h, sc->count);
    return 1;
}

static void drop_swapchain(Swapchain *sc)
{
    if (!sc->handle)
        return;
    nv2a_vk_queue_lock();
    xrDestroySwapchain(sc->handle);
    nv2a_vk_queue_unlock();
    free(sc->images);
    memset(sc, 0, sizeof *sc);
}

static void request_refresh_rate(void)
{
    PFN_xrEnumerateDisplayRefreshRatesFB enumerate =
        (PFN_xrEnumerateDisplayRefreshRatesFB)xr_fn("xrEnumerateDisplayRefreshRatesFB");
    PFN_xrRequestDisplayRefreshRateFB request =
        (PFN_xrRequestDisplayRefreshRateFB)xr_fn("xrRequestDisplayRefreshRateFB");
    float rates[16], want = env_float("RECOMP_XR_REFRESH", 120.0f), best = 0.0f;
    uint32_t n = 0, i;

    if (!s_xr.refresh_ext || !enumerate || !request
            || !XR_SUCCEEDED(enumerate(s_xr.session, 16, &n, rates)))
        return;
    fprintf(stderr, "[openxr] refresh rates offered:");
    for (i = 0; i < n; i++) {
        fprintf(stderr, " %.0f", rates[i]);
        if (rates[i] <= want + 0.5f && rates[i] > best)
            best = rates[i];
    }
    fprintf(stderr, " Hz\n");
    if (best > 0.0f && xr_ok(request(s_xr.session, best), "xrRequestDisplayRefreshRateFB"))
        fprintf(stderr, "[openxr] asked for %.0f Hz (RECOMP_XR_REFRESH %.0f)\n", best, want);
    else
        fprintf(stderr, "[openxr] no offered rate at or below %.0f Hz: nothing asked. The rate on the Frame is"
                " SteamVR's per-app setting (steam.app.<appid> preferredRefreshRate); the display period"
                " is in [vr-perf]\n", want);
}

static void poll_events(void)
{
    XrEventDataBuffer ev = { XR_TYPE_EVENT_DATA_BUFFER };

    while (xrPollEvent(s_xr.instance, &ev) == XR_SUCCESS) {
        if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            const XrEventDataSessionStateChanged *sc = (const XrEventDataSessionStateChanged *)&ev;
            fprintf(stderr, "[openxr] session state %d\n", (int)sc->state);
            if (sc->state == XR_SESSION_STATE_READY) {
                XrSessionBeginInfo bi = { XR_TYPE_SESSION_BEGIN_INFO };
                int ok;
                bi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                nv2a_vk_queue_lock();
                ok = xr_ok(xrBeginSession(s_xr.session, &bi), "xrBeginSession");
                nv2a_vk_queue_unlock();
                if (ok) {
                    s_xr.running = 1;
                    request_refresh_rate();
                }
            } else if (sc->state == XR_SESSION_STATE_STOPPING) {
                nv2a_vk_queue_lock();
                xrEndSession(s_xr.session);
                nv2a_vk_queue_unlock();
                s_xr.running = 0;
            } else if (sc->state == XR_SESSION_STATE_EXITING || sc->state == XR_SESSION_STATE_LOSS_PENDING) {
                s_xr.running = 0;
                fprintf(stderr, "[openxr] the runtime ended the session; exiting\n");
                fflush(stderr);
                exit(0);
            }
            s_xr.focused = sc->state == XR_SESSION_STATE_FOCUSED;
            if (!s_xr.focused) {
                pthread_mutex_lock(&s_xr.view_lock);
                s_xr.latest_hand_valid = 0;
                pthread_mutex_unlock(&s_xr.view_lock);
            }
        } else if (ev.type == XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING) {
            fprintf(stderr, "[openxr] reference space change pending: recentre\n");
            s_xr.recentre = 1;
        } else if (ev.type == XR_TYPE_EVENT_DATA_DISPLAY_REFRESH_RATE_CHANGED_FB) {
            const XrEventDataDisplayRefreshRateChangedFB *rc = (const XrEventDataDisplayRefreshRateChangedFB *)&ev;
            fprintf(stderr, "[openxr] refresh rate %.0f -> %.0f Hz\n", rc->fromDisplayRefreshRate,
                    rc->toDisplayRefreshRate);
        }
        ev.type = XR_TYPE_EVENT_DATA_BUFFER;
    }
}

/* The screen straight ahead of where the head points (yaw only), at eye
 * height; without a head pose, straight ahead of the LOCAL origin. */
static void place_screen(XrTime time, int force)
{
    XrSpaceLocation loc = { XR_TYPE_SPACE_LOCATION };
    XrQuaternionf q;
    float yaw;

    if (!s_xr.view || !XR_SUCCEEDED(xrLocateSpace(s_xr.view, s_xr.local, time, &loc))
            || !(loc.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT)
            || !(loc.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT)) {
        if (!force)
            return;
        memset(&loc.pose, 0, sizeof loc.pose);
        loc.pose.orientation.w = 1.0f;
    }
    q = loc.pose.orientation;
    yaw = atan2f(2.0f * (q.w * q.y + q.x * q.z), 1.0f - 2.0f * (q.y * q.y + q.x * q.x));
    s_xr.screen_pose.orientation.x = 0.0f;
    s_xr.screen_pose.orientation.y = sinf(yaw * 0.5f);
    s_xr.screen_pose.orientation.z = 0.0f;
    s_xr.screen_pose.orientation.w = cosf(yaw * 0.5f);
    s_xr.screen_pose.position.x = loc.pose.position.x - sinf(yaw) * s_xr.distance;
    s_xr.screen_pose.position.y = loc.pose.position.y;
    s_xr.screen_pose.position.z = loc.pose.position.z - cosf(yaw) * s_xr.distance;
    s_xr.screen_placed = 1;
}

/* ── The renderer's side ──────────────────────────────────────────────── */

int nvkxr_presenting(void)
{
    return s_xr.started;
}

int nvkxr_back_slot(void)
{
    int k;
    if (!s_xr.started)
        return -1;
    pthread_mutex_lock(&s_xr.slot_lock);
    for (k = 0; k < NVKXR_SLOTS; k++)
        if (k != s_xr.front && k != s_xr.ready)
            break;
    s_xr.back = k;
    pthread_mutex_unlock(&s_xr.slot_lock);
    return k;
}

static void quat_conj_rotate(const XrQuaternionf *q, const float v[3], float out[3])
{
    /* v rotated by conj(q) */
    float x = -q->x, y = -q->y, z = -q->z, w = q->w;
    float tx = 2.0f * (y * v[2] - z * v[1]);
    float ty = 2.0f * (z * v[0] - x * v[2]);
    float tz = 2.0f * (x * v[1] - y * v[0]);
    out[0] = v[0] + w * tx + (y * tz - z * ty);
    out[1] = v[1] + w * ty + (z * tx - x * tz);
    out[2] = v[2] + w * tz + (x * ty - y * tx);
}

/* All gaze ownership stays on the XR thread. Project the head-relative gaze
 * through the very same per-eye poses/FOVs that accompany the rendered frame. */
static int gaze_update(XrTime now, const XrView views[2], float uv[2][2])
{
    XrActionStateGetInfo get = { XR_TYPE_ACTION_STATE_GET_INFO };
    XrActionStatePose state = { XR_TYPE_ACTION_STATE_POSE };
    XrEyeGazeSampleTimeEXT sample = { XR_TYPE_EYE_GAZE_SAMPLE_TIME_EXT };
    XrSpaceLocation loc = { XR_TYPE_SPACE_LOCATION }, head = { XR_TYPE_SPACE_LOCATION };
    const XrSpaceLocationFlags need = XR_SPACE_LOCATION_ORIENTATION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
    int mode = 2, i, e;
    float local[3];
    if (!s_xr.gaze_space || !s_xr.focused || !s_xr.actions_synced) {
        s_xr.gaze_have = 0;
        return 0;
    }
    get.action = s_xr.gaze_action;
    loc.next = &sample;
    if (XR_SUCCEEDED(xrGetActionStatePose(s_xr.session, &get, &state)) && state.isActive
        && XR_SUCCEEDED(xrLocateSpace(s_xr.gaze_space, s_xr.view, now, &loc))
        && (loc.locationFlags & need) == need
        && (!sample.time || (sample.time <= now && now - sample.time <= 100000000))) {
        const XrQuaternionf *q = &loc.pose.orientation;
        float fresh[3] = { -2.f * (q->x * q->z + q->y * q->w),
                          -2.f * (q->y * q->z - q->x * q->w),
                          -(1.f - 2.f * (q->x * q->x + q->y * q->y)) };
        if (isfinite(fresh[0]) && isfinite(fresh[1]) && isfinite(fresh[2]) && fresh[2] < -0.5f) {
            float dt = s_xr.gaze_have ? (float)((now - s_xr.gaze_last_update) * 1e-9) : 0.f;
            float len = 0.f, dot = 0.f, apart, k;
            dt = fminf(0.1f, fmaxf(0.f, dt));
            s_xr.gaze_last_update = now;
            if (!s_xr.gaze_have) {
                memcpy(s_xr.gaze_seen, fresh, sizeof fresh);
                memcpy(s_xr.gaze_dir, fresh, sizeof fresh);
            }
            /* Proven Frame gaze filter: 12 ms smoothing, 1.5 degree leash. */
            k = 1.f - expf(-dt / 0.012f);
            for (i = 0; i < 3; i++) {
                s_xr.gaze_seen[i] += (fresh[i] - s_xr.gaze_seen[i]) * k;
                len += s_xr.gaze_seen[i] * s_xr.gaze_seen[i];
            }
            len = sqrtf(len);
            for (i = 0; i < 3; i++) {
                s_xr.gaze_seen[i] /= len > 1e-6f ? len : 1.f;
                dot += s_xr.gaze_seen[i] * s_xr.gaze_dir[i];
            }
            apart = acosf(fminf(1.f, fmaxf(-1.f, dot))) * 57.29578f;
            if (apart > 1.5f) {
                len = 0.f;
                for (i = 0; i < 3; i++) {
                    s_xr.gaze_dir[i] = s_xr.gaze_seen[i] + (s_xr.gaze_dir[i] - s_xr.gaze_seen[i]) * (1.5f / apart);
                    len += s_xr.gaze_dir[i] * s_xr.gaze_dir[i];
                }
                len = sqrtf(len);
                for (i = 0; i < 3; i++) s_xr.gaze_dir[i] /= len > 1e-6f ? len : 1.f;
            }
            s_xr.gaze_last_good = sample.time ? sample.time : now;
            s_xr.gaze_have = 1;
            mode = 1;
        }
    }
    /* A short blink holds the patch. Stale data, lost focus or inactive
     * tracking for longer than 330 ms returns the generous forward profile. */
    if (!nvkxr_gaze_hold_valid(s_xr.gaze_have, now, s_xr.gaze_last_good)) {
        s_xr.gaze_have = 0;
        return 0;
    }
    if (XR_FAILED(xrLocateSpace(s_xr.view, s_xr.local, now, &head))
        || !(head.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT)) return 0;
    {
        XrQuaternionf inverse = head.pose.orientation;
        inverse.x = -inverse.x; inverse.y = -inverse.y; inverse.z = -inverse.z;
        quat_conj_rotate(&inverse, s_xr.gaze_dir, local);
    }
    for (e = 0; e < 2; e++) {
        float eye[3], tan[4] = { tanf(views[e].fov.angleLeft), tanf(views[e].fov.angleRight),
                                 tanf(views[e].fov.angleUp), tanf(views[e].fov.angleDown) };
        quat_conj_rotate(&views[e].pose.orientation, local, eye);
        if (!nvkxr_gaze_project(eye, tan, uv[e])) return 0;
    }
    return mode;
}

/* Fixed eyes (RECOMP_XR_FAKE_VIEWS, and forced render without a pose): the
 * anchor at the origin, eyes fake_half to either side, 90-degree views,
 * turned left by the current fake yaw. */
static void fake_views(XrView v[2])
{
    float yaw = 0.0f;
    int e;
    if (s_xr.fake_nyaw) {
        uint64_t idx = s_xr.fake_step > 0.0f
                     ? (uint64_t)((double)(now_ns() - s_xr.t_start) / 1e9 / s_xr.fake_step) : 0;
        yaw = s_xr.fake_yaw[idx % (uint64_t)s_xr.fake_nyaw] * 0.01745329f;
    }
    for (e = 0; e < 2; e++) {
        float x = e ? s_xr.fake_half : -s_xr.fake_half;
        memset(&v[e], 0, sizeof v[e]);
        v[e].type = XR_TYPE_VIEW;
        v[e].pose.orientation.y = sinf(yaw * 0.5f);
        v[e].pose.orientation.w = cosf(yaw * 0.5f);
        v[e].pose.position.x = x * cosf(yaw);
        v[e].pose.position.z = -x * sinf(yaw);
        v[e].fov.angleLeft = -0.7853982f;
        v[e].fov.angleRight = 0.7853982f;
        v[e].fov.angleUp = 0.7853982f;
        v[e].fov.angleDown = -0.7853982f;
    }
}

int nvkxr_eyes(int k, nvkxr_eye eyes[2], float *scale)
{
    XrView v[2];
    XrPosef a;
    float gaze[2][2] = { { 0, 0 }, { 0, 0 } };
    int e, gaze_mode = 0;

    if (!s_xr.started || k < 0)
        return 0;
    pthread_mutex_lock(&s_xr.view_lock);
    if (s_render_epoch_valid) {
        memcpy(v, s_render_epoch.view, sizeof v);
        a = s_render_epoch.anchor;
        gaze_mode = s_render_epoch.gaze_mode;
        memcpy(gaze, s_render_epoch.gaze, sizeof gaze);
    } else if (s_xr.latest_valid && !s_xr.fake_views) {
        v[0] = s_xr.latest[0];
        v[1] = s_xr.latest[1];
        a = s_xr.anchor;
        if (nvkxr_gaze_snapshot_fresh(now_ns(), s_xr.latest_views_ns)) {
            gaze_mode = s_xr.latest_gaze_mode;
            memcpy(gaze, s_xr.latest_gaze, sizeof gaze);
        }
    } else if (s_xr.fake_views || s_xr.force_render) {
        fake_views(v);
        memset(&a, 0, sizeof a);
        a.orientation.w = 1.0f;
    } else {
        pthread_mutex_unlock(&s_xr.view_lock);
        return 0;
    }
    pthread_mutex_unlock(&s_xr.view_lock);
    for (e = 0; e < 2; e++) {
        float d[3], q[4];
        XrQuaternionf ca = a.orientation, vq = v[e].pose.orientation;
        s_xr.slot[k].view[e] = v[e];
        d[0] = v[e].pose.position.x - a.position.x;
        d[1] = v[e].pose.position.y - a.position.y;
        d[2] = v[e].pose.position.z - a.position.z;
        quat_conj_rotate(&ca, d, eyes[e].pos);
        /* conj(a) * v */
        q[0] = ca.w * vq.x - ca.x * vq.w - ca.y * vq.z + ca.z * vq.y;
        q[1] = ca.w * vq.y + ca.x * vq.z - ca.y * vq.w - ca.z * vq.x;
        q[2] = ca.w * vq.z - ca.x * vq.y + ca.y * vq.x - ca.z * vq.w;
        q[3] = ca.w * vq.w + ca.x * vq.x + ca.y * vq.y + ca.z * vq.z;
        memcpy(eyes[e].quat, q, sizeof q);
        eyes[e].tan[0] = tanf(v[e].fov.angleLeft);
        eyes[e].tan[1] = tanf(v[e].fov.angleRight);
        eyes[e].tan[2] = tanf(v[e].fov.angleUp);
        eyes[e].tan[3] = tanf(v[e].fov.angleDown);
        memcpy(eyes[e].gaze, gaze[e], sizeof eyes[e].gaze);
        eyes[e].gaze_mode = gaze_mode;
    }
    *scale = s_render_epoch_valid ? s_render_epoch.scale : s_xr.world_scale;
    return 1;
}

int nvkxr_hud_panel(void)
{
    return s_xr.started && s_xr.hud_on;
}

void nvkxr_eye_size(uint32_t *w, uint32_t *h)
{
    static float k = -1.0f;
    static uint32_t pixels;
    if (k < 0.0f) {
        const char *e = getenv("RECOMP_XR_EYE_SIZE");
        k = env_float("RECOMP_XR_EYE_SCALE", 1.0f);
        if (!(k > 0.05f && k <= 2.0f))
            k = 1.0f;
        if (e && *e) {
            char *end;
            unsigned long n = strtoul(e, &end, 10);
            if (end != e && !*end && n >= 256 && n <= 4096) {
                pixels = (uint32_t)n;
                fprintf(stderr, "[openxr] fixed eye target %ux%u\n", pixels, pixels);
            } else {
                fprintf(stderr, "[openxr] invalid RECOMP_XR_EYE_SIZE; using recommended scale\n");
            }
        }
    }
    if (pixels) {
        *w = *h = pixels;
        return;
    }
    *w = (uint32_t)((float)s_xr.config_views[0].recommendedImageRectWidth * k + 0.5f);
    *h = (uint32_t)((float)s_xr.config_views[0].recommendedImageRectHeight * k + 0.5f);
    if (!*w || !*h)
        *w = *h = 1024;
}

void nvkxr_publish(int k, int stereo, VkImage flat, uint32_t fw, uint32_t fh,
                   const VkImage eye[2], uint32_t ew, uint32_t eh,
                   VkImage hud, uint32_t hw, uint32_t hh)
{
    Slot *s;
    if (k < 0 || k >= NVKXR_SLOTS)
        return;
    s = &s_xr.slot[k];
    s->flat = flat; s->fw = fw; s->fh = fh;
    s->stereo = stereo && eye && eye[0] && eye[1];
    if (s->stereo) {
        s->eye[0] = eye[0]; s->eye[1] = eye[1];
        s->ew = ew; s->eh = eh;
    }
    s->hud = s->stereo && s_xr.hud_on ? hud : VK_NULL_HANDLE;
    s->hw = hw; s->hh = hh;
    pthread_mutex_lock(&s_xr.slot_lock);
    s_xr.ready = k;
    s_xr.back = -1;
    s_xr.published++;
    pthread_mutex_unlock(&s_xr.slot_lock);
}

/* ── Controls: the controllers as the title's first pad ───────────────── */

/* xinput's hooks (xbox_input_get_hook): port 0 is the controllers' while the
 * session has focus; otherwise the host pad as before. */
static DWORD pad_get(DWORD port, XBOX_INPUT_STATE *out)
{
    int ok = 0;
    if (port != 0)
        return ERROR_DEVICE_NOT_CONNECTED;
    pthread_mutex_lock(&s_xr.pad_lock);
    if (s_xr.pad_valid) {
        *out = s_xr.pad;
        ok = 1;
    }
    pthread_mutex_unlock(&s_xr.pad_lock);
    return ok ? ERROR_SUCCESS : ERROR_DEVICE_NOT_CONNECTED;
}

static void pad_rumble(DWORD port, const XBOX_VIBRATION *vib)
{
    if (port != 0)
        return;
    pthread_mutex_lock(&s_xr.pad_lock);
    s_xr.rumble[0] = vib->wLeftMotorSpeed;
    s_xr.rumble[1] = vib->wRightMotorSpeed;
    s_xr.rumble_pending = 1;
    pthread_mutex_unlock(&s_xr.pad_lock);
}

static XrAction make_action(const char *name, XrActionType type, int per_hand)
{
    XrActionCreateInfo info = { XR_TYPE_ACTION_CREATE_INFO };
    XrAction action = XR_NULL_HANDLE;
    info.actionType = type;
    snprintf(info.actionName, sizeof info.actionName, "%s", name);
    snprintf(info.localizedActionName, sizeof info.localizedActionName, "%s", name);
    if (per_hand) {
        info.countSubactionPaths = 2;
        info.subactionPaths = s_xr.hand;
    }
    if (!xr_ok(xrCreateAction(s_xr.set, &info, &action), name))
        return XR_NULL_HANDLE;
    return action;
}

typedef struct { XrAction *action; const char *path; } Binding;

static void suggest(const char *profile, const Binding *bindings, int count)
{
    XrActionSuggestedBinding suggested[40];
    XrInteractionProfileSuggestedBinding info = { XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING };
    XrResult r;
    int i, n = 0;
    for (i = 0; i < count && n < 40; i++) {
        if (!*bindings[i].action)
            continue;
        suggested[n].action = *bindings[i].action;
        if (!XR_SUCCEEDED(xrStringToPath(s_xr.instance, bindings[i].path, &suggested[n].binding))) {
            fprintf(stderr, "[openxr] bad binding path %s\n", bindings[i].path);
            continue;
        }
        n++;
    }
    if (!XR_SUCCEEDED(xrStringToPath(s_xr.instance, profile, &info.interactionProfile)))
        return;
    info.countSuggestedBindings = (uint32_t)n;
    info.suggestedBindings = suggested;
    r = xrSuggestInteractionProfileBindings(s_xr.instance, &info);
    if (XR_SUCCEEDED(r))
        fprintf(stderr, "[openxr] %d bindings accepted for %s\n", n, profile);
    else
        xr_ok(r, profile);                  /* logs why it was refused */
}

static void create_actions(void)
{
    XrActionSetCreateInfo set = { XR_TYPE_ACTION_SET_CREATE_INFO };
    XrSessionActionSetsAttachInfo attach = { XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO };

    xrStringToPath(s_xr.instance, "/user/hand/left", &s_xr.hand[0]);
    xrStringToPath(s_xr.instance, "/user/hand/right", &s_xr.hand[1]);
    snprintf(set.actionSetName, sizeof set.actionSetName, "gamepad");
    snprintf(set.localizedActionSetName, sizeof set.localizedActionSetName, "Gamepad");
    if (!xr_ok(xrCreateActionSet(s_xr.instance, &set, &s_xr.set), "xrCreateActionSet"))
        return;
    s_xr.stick_l = make_action("stick_left", XR_ACTION_TYPE_VECTOR2F_INPUT, 0);
    s_xr.stick_r = make_action("stick_right", XR_ACTION_TYPE_VECTOR2F_INPUT, 0);
    s_xr.trigger_l = make_action("trigger_left", XR_ACTION_TYPE_FLOAT_INPUT, 0);
    s_xr.trigger_r = make_action("trigger_right", XR_ACTION_TYPE_FLOAT_INPUT, 0);
    s_xr.a = make_action("a", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.b = make_action("b", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.x = make_action("x", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.y = make_action("y", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.bumper_l = make_action("bumper_left", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.bumper_r = make_action("bumper_right", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.menu = make_action("menu", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.view_button = make_action("view", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.thumb_l = make_action("thumb_left", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.thumb_r = make_action("thumb_right", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.dpad_up = make_action("dpad_up", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.dpad_down = make_action("dpad_down", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.dpad_left = make_action("dpad_left", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.dpad_right = make_action("dpad_right", XR_ACTION_TYPE_BOOLEAN_INPUT, 0);
    s_xr.haptic = make_action("rumble", XR_ACTION_TYPE_VIBRATION_OUTPUT, 1);
    {
        const char *enable = getenv("RECOMP_XR_HAND_POSE");
        const char *aim = getenv("RECOMP_BLACK_HAND_AIM");
        const char *hand = getenv("RECOMP_XR_DOMINANT_HAND");
        s_xr.dominant_hand = hand && !strcmp(hand, "left") ? 0 : 1;
        if ((enable && !strcmp(enable, "1")) || (aim && !strcmp(aim, "1"))) {
            s_xr.hand_aim = make_action("hand_aim", XR_ACTION_TYPE_POSE_INPUT, 1);
            s_xr.hand_grip = make_action("hand_grip", XR_ACTION_TYPE_POSE_INPUT, 1);
        }
    }
    if (s_xr.frame_controller) {
        /* The Frame's gamepad layout, one to one: ABXY all on the right (the
         * profile has no face buttons on the left), D-pad and View on the
         * left, Menu on the right. */
        const Binding frame[] = {
            { &s_xr.hand_aim, "/user/hand/left/input/aim/pose" },
            { &s_xr.hand_aim, "/user/hand/right/input/aim/pose" },
            { &s_xr.hand_grip, "/user/hand/left/input/grip/pose" },
            { &s_xr.hand_grip, "/user/hand/right/input/grip/pose" },
            { &s_xr.stick_l, "/user/hand/left/input/thumbstick" },
            { &s_xr.stick_r, "/user/hand/right/input/thumbstick" },
            { &s_xr.trigger_l, "/user/hand/left/input/trigger/value" },
            { &s_xr.trigger_r, "/user/hand/right/input/trigger/value" },
            { &s_xr.a, "/user/hand/right/input/a/click" },
            { &s_xr.b, "/user/hand/right/input/b/click" },
            { &s_xr.x, "/user/hand/right/input/x/click" },
            { &s_xr.y, "/user/hand/right/input/y/click" },
            { &s_xr.bumper_l, "/user/hand/left/input/bumper/click" },
            { &s_xr.bumper_r, "/user/hand/right/input/bumper/click" },
            { &s_xr.menu, "/user/hand/right/input/menu/click" },
            { &s_xr.view_button, "/user/hand/left/input/view/click" },
            { &s_xr.thumb_l, "/user/hand/left/input/thumbstick/click" },
            { &s_xr.thumb_r, "/user/hand/right/input/thumbstick/click" },
            { &s_xr.dpad_up, "/user/hand/left/input/dpad_up/click" },
            { &s_xr.dpad_down, "/user/hand/left/input/dpad_down/click" },
            { &s_xr.dpad_left, "/user/hand/left/input/dpad_left/click" },
            { &s_xr.dpad_right, "/user/hand/left/input/dpad_right/click" },
            { &s_xr.haptic, "/user/hand/left/output/haptic" },
            { &s_xr.haptic, "/user/hand/right/output/haptic" },
        };
        suggest(FRAME_PROFILE, frame, (int)(sizeof frame / sizeof frame[0]));
    }
    {
        const Binding index[] = {
            { &s_xr.hand_aim, "/user/hand/left/input/aim/pose" },
            { &s_xr.hand_aim, "/user/hand/right/input/aim/pose" },
            { &s_xr.hand_grip, "/user/hand/left/input/grip/pose" },
            { &s_xr.hand_grip, "/user/hand/right/input/grip/pose" },
            { &s_xr.stick_l, "/user/hand/left/input/thumbstick" },
            { &s_xr.stick_r, "/user/hand/right/input/thumbstick" },
            { &s_xr.trigger_l, "/user/hand/left/input/trigger/value" },
            { &s_xr.trigger_r, "/user/hand/right/input/trigger/value" },
            { &s_xr.a, "/user/hand/right/input/a/click" },
            { &s_xr.b, "/user/hand/right/input/b/click" },
            { &s_xr.x, "/user/hand/left/input/a/click" },
            { &s_xr.y, "/user/hand/left/input/b/click" },
            { &s_xr.thumb_l, "/user/hand/left/input/thumbstick/click" },
            { &s_xr.thumb_r, "/user/hand/right/input/thumbstick/click" },
            /* never the System buttons (the runtime's): Menu and View on the
             * trackpads, pressed (force, as a boolean) */
            { &s_xr.menu, "/user/hand/right/input/trackpad/force" },
            { &s_xr.view_button, "/user/hand/left/input/trackpad/force" },
            { &s_xr.haptic, "/user/hand/left/output/haptic" },
            { &s_xr.haptic, "/user/hand/right/output/haptic" },
        };
        const Binding touch[] = {
            { &s_xr.hand_aim, "/user/hand/left/input/aim/pose" },
            { &s_xr.hand_aim, "/user/hand/right/input/aim/pose" },
            { &s_xr.hand_grip, "/user/hand/left/input/grip/pose" },
            { &s_xr.hand_grip, "/user/hand/right/input/grip/pose" },
            { &s_xr.stick_l, "/user/hand/left/input/thumbstick" },
            { &s_xr.stick_r, "/user/hand/right/input/thumbstick" },
            { &s_xr.trigger_l, "/user/hand/left/input/trigger/value" },
            { &s_xr.trigger_r, "/user/hand/right/input/trigger/value" },
            { &s_xr.a, "/user/hand/right/input/a/click" },
            { &s_xr.b, "/user/hand/right/input/b/click" },
            { &s_xr.x, "/user/hand/left/input/x/click" },
            { &s_xr.y, "/user/hand/left/input/y/click" },
            { &s_xr.bumper_l, "/user/hand/left/input/squeeze/value" },
            { &s_xr.bumper_r, "/user/hand/right/input/squeeze/value" },
            { &s_xr.menu, "/user/hand/left/input/menu/click" },
            { &s_xr.thumb_l, "/user/hand/left/input/thumbstick/click" },
            { &s_xr.thumb_r, "/user/hand/right/input/thumbstick/click" },
            { &s_xr.haptic, "/user/hand/left/output/haptic" },
            { &s_xr.haptic, "/user/hand/right/output/haptic" },
        };
        suggest("/interaction_profiles/valve/index_controller", index, (int)(sizeof index / sizeof index[0]));
        suggest("/interaction_profiles/oculus/touch_controller", touch, (int)(sizeof touch / sizeof touch[0]));
    }
    if (s_xr.gaze_ext) {
        XrSystemEyeGazeInteractionPropertiesEXT gp = { XR_TYPE_SYSTEM_EYE_GAZE_INTERACTION_PROPERTIES_EXT };
        XrSystemProperties props = { XR_TYPE_SYSTEM_PROPERTIES };
        props.next = &gp;
        if (XR_SUCCEEDED(xrGetSystemProperties(s_xr.instance, s_xr.system, &props))
            && gp.supportsEyeGazeInteraction) {
            const Binding gaze[] = { { &s_xr.gaze_action, "/user/eyes_ext/input/gaze_ext/pose" } };
            s_xr.gaze_action = make_action("eye_gaze", XR_ACTION_TYPE_POSE_INPUT, 0);
            suggest("/interaction_profiles/ext/eye_gaze_interaction", gaze, 1);
        }
    }
    attach.countActionSets = 1;
    attach.actionSets = &s_xr.set;
    if (xr_ok(xrAttachSessionActionSets(s_xr.session, &attach), "xrAttachSessionActionSets")) {
        xbox_input_get_hook = pad_get;
        xbox_input_set_hook = pad_rumble;
        fprintf(stderr, "[openxr] controls attached: the controllers are pad 1 while focused\n");
        if (s_xr.hand_aim && s_xr.hand_grip) {
            int h, p;
            for (h = 0; h < 2; ++h) for (p = 0; p < 2; ++p) {
                XrActionSpaceCreateInfo space = { XR_TYPE_ACTION_SPACE_CREATE_INFO };
                space.action = p ? s_xr.hand_grip : s_xr.hand_aim;
                space.subactionPath = s_xr.hand[h];
                space.poseInActionSpace.orientation.w = 1.0f;
                xr_ok(xrCreateActionSpace(s_xr.session, &space, &s_xr.hand_space[h][p]), "hand action space");
            }
            fprintf(stderr, "[vr-hand] pose bridge enabled, dominant=%s; title override opt-in\n",
                    s_xr.dominant_hand ? "right" : "left");
        }
        if (s_xr.gaze_action) {
            XrActionSpaceCreateInfo space = { XR_TYPE_ACTION_SPACE_CREATE_INFO };
            space.action = s_xr.gaze_action;
            space.poseInActionSpace.orientation.w = 1.0f;
            if (xr_ok(xrCreateActionSpace(s_xr.session, &space, &s_xr.gaze_space), "gaze action space"))
                fprintf(stderr, "[vr-gaze] EXT eye gaze action ready; invalid/unfocused data uses fixed forward\n");
        }
    }
}

static int get_bool(XrAction action)
{
    XrActionStateGetInfo info = { XR_TYPE_ACTION_STATE_GET_INFO };
    XrActionStateBoolean st = { XR_TYPE_ACTION_STATE_BOOLEAN };
    if (!action)
        return 0;
    info.action = action;
    return XR_SUCCEEDED(xrGetActionStateBoolean(s_xr.session, &info, &st)) && st.isActive && st.currentState;
}

static float get_float(XrAction action)
{
    XrActionStateGetInfo info = { XR_TYPE_ACTION_STATE_GET_INFO };
    XrActionStateFloat st = { XR_TYPE_ACTION_STATE_FLOAT };
    if (!action)
        return 0.0f;
    info.action = action;
    if (!XR_SUCCEEDED(xrGetActionStateFloat(s_xr.session, &info, &st)) || !st.isActive)
        return 0.0f;
    return st.currentState;
}

static XrVector2f get_vec2(XrAction action)
{
    XrActionStateGetInfo info = { XR_TYPE_ACTION_STATE_GET_INFO };
    XrActionStateVector2f st = { XR_TYPE_ACTION_STATE_VECTOR2F };
    XrVector2f zero = { 0.0f, 0.0f };
    if (!action)
        return zero;
    info.action = action;
    if (!XR_SUCCEEDED(xrGetActionStateVector2f(s_xr.session, &info, &st)) || !st.isActive)
        return zero;
    return st.currentState;
}

static SHORT axis(float v)
{
    v = v < -1.0f ? -1.0f : v > 1.0f ? 1.0f : v;
    return (SHORT)(v * 32767.0f);
}

static BYTE analog(float v)
{
    v = v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
    return (BYTE)(v * 255.0f + 0.5f);
}

static void buzz(float amplitude, XrDuration ns)
{
    int h;
    for (h = 0; h < 2 && s_xr.haptic; h++) {
        XrHapticVibration vib = { XR_TYPE_HAPTIC_VIBRATION };
        XrHapticActionInfo info = { XR_TYPE_HAPTIC_ACTION_INFO };
        info.action = s_xr.haptic;
        info.subactionPath = s_xr.hand[h];
        vib.amplitude = amplitude;
        vib.duration = ns;
        vib.frequency = XR_FREQUENCY_UNSPECIFIED;
        xrApplyHapticFeedback(s_xr.session, &info, (const XrHapticBaseHeader *)&vib);
    }
}

/* Once per headset frame: the controllers into the pad, View's short press
 * (Back, 100 ms) and long press (recentre at 1 s), rumble out. */
static void sync_input(XrTime now)
{
    XrActiveActionSet active = { s_xr.set, XR_NULL_PATH };
    XrActionsSyncInfo sync = { XR_TYPE_ACTIONS_SYNC_INFO };
    XBOX_INPUT_STATE pad;
    XrVector2f l, r;
    WORD buttons = 0;
    int view, h;

    s_xr.actions_synced = 0;
    sync.countActiveActionSets = 1;
    sync.activeActionSets = &active;
    if (!s_xr.set || !s_xr.focused || !XR_SUCCEEDED(xrSyncActions(s_xr.session, &sync))) {
        pthread_mutex_lock(&s_xr.pad_lock);
        s_xr.pad_valid = 0;
        pthread_mutex_unlock(&s_xr.pad_lock);
        s_xr.view_down = 0;
        return;
    }
    s_xr.actions_synced = 1;
    memset(&pad, 0, sizeof pad);
    l = get_vec2(s_xr.stick_l);
    r = get_vec2(s_xr.stick_r);
    pad.Gamepad.sThumbLX = axis(l.x);
    pad.Gamepad.sThumbLY = axis(l.y);
    pad.Gamepad.sThumbRX = axis(r.x);
    pad.Gamepad.sThumbRY = axis(r.y);
    pad.Gamepad.bAnalogButtons[XBOX_BUTTON_LTRIGGER] = analog(get_float(s_xr.trigger_l));
    pad.Gamepad.bAnalogButtons[XBOX_BUTTON_RTRIGGER] = analog(get_float(s_xr.trigger_r));
    pad.Gamepad.bAnalogButtons[XBOX_BUTTON_A] = get_bool(s_xr.a) ? 255 : 0;
    pad.Gamepad.bAnalogButtons[XBOX_BUTTON_B] = get_bool(s_xr.b) ? 255 : 0;
    pad.Gamepad.bAnalogButtons[XBOX_BUTTON_X] = get_bool(s_xr.x) ? 255 : 0;
    pad.Gamepad.bAnalogButtons[XBOX_BUTTON_Y] = get_bool(s_xr.y) ? 255 : 0;
    pad.Gamepad.bAnalogButtons[XBOX_BUTTON_BLACK] = get_bool(s_xr.bumper_l) ? 255 : 0;
    pad.Gamepad.bAnalogButtons[XBOX_BUTTON_WHITE] = get_bool(s_xr.bumper_r) ? 255 : 0;
    if (get_bool(s_xr.dpad_up)) buttons |= XBOX_GAMEPAD_DPAD_UP;
    if (get_bool(s_xr.dpad_down)) buttons |= XBOX_GAMEPAD_DPAD_DOWN;
    if (get_bool(s_xr.dpad_left)) buttons |= XBOX_GAMEPAD_DPAD_LEFT;
    if (get_bool(s_xr.dpad_right)) buttons |= XBOX_GAMEPAD_DPAD_RIGHT;
    if (get_bool(s_xr.menu)) buttons |= XBOX_GAMEPAD_START;
    if (get_bool(s_xr.thumb_l)) buttons |= XBOX_GAMEPAD_LEFT_THUMB;
    if (get_bool(s_xr.thumb_r)) buttons |= XBOX_GAMEPAD_RIGHT_THUMB;
    /* View: Back on a short press (sent when it comes up), recentre once it
     * has been held 1 s (no Back then). */
    view = get_bool(s_xr.view_button);
    if (view && !s_xr.view_down) {
        s_xr.view_down = now;
        s_xr.view_long = 0;
    } else if (view && !s_xr.view_long && now - s_xr.view_down >= 1000000000) {
        s_xr.view_long = 1;
        s_xr.recentre = 1;
        buzz(0.6f, 80000000);
        fprintf(stderr, "[openxr] recentre (View held)\n");
    } else if (!view && s_xr.view_down) {
        if (!s_xr.view_long)
            s_xr.back_until = now + 100000000;
        s_xr.view_down = 0;
    }
    if (now < s_xr.back_until)
        buttons |= XBOX_GAMEPAD_BACK;
    pad.Gamepad.wButtons = buttons;

    pthread_mutex_lock(&s_xr.pad_lock);
    s_xr.pad = pad;
    s_xr.pad_valid = 1;
    if (s_xr.rumble_pending && s_xr.haptic) {
        /* the title's two motors: left (low) on the left hand, right on the right */
        for (h = 0; h < 2; h++) {
            XrHapticVibration vib = { XR_TYPE_HAPTIC_VIBRATION };
            XrHapticActionInfo info = { XR_TYPE_HAPTIC_ACTION_INFO };
            float amp = (float)s_xr.rumble[h] / 65535.0f;
            info.action = s_xr.haptic;
            info.subactionPath = s_xr.hand[h];
            if (amp > 0.01f) {
                vib.amplitude = amp;
                vib.duration = 100000000;   /* 100 ms; the title keeps sending it */
                vib.frequency = XR_FREQUENCY_UNSPECIFIED;
                xrApplyHapticFeedback(s_xr.session, &info, (const XrHapticBaseHeader *)&vib);
            } else {
                xrStopHapticFeedback(s_xr.session, &info);
            }
        }
        s_xr.rumble_pending = 0;
    }
    pthread_mutex_unlock(&s_xr.pad_lock);
}

/* ── The headset thread ───────────────────────────────────────────────── */

static int cmd_wait(void)
{
    if (!s_xr.cmd_pending)
        return 1;
    s_xr.cmd_pending = 0;
    return vkWaitForFences(s_xr.core.dev, 1, &s_xr.fence, VK_TRUE, 2000000000ull) == VK_SUCCESS;
}

static int begin_cmd(void)
{
    VkCommandBufferBeginInfo bi = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
    if (!cmd_wait())
        return 0;
    vkResetCommandBuffer(s_xr.cmd, 0);
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    return vkBeginCommandBuffer(s_xr.cmd, &bi) == VK_SUCCESS;
}

/* Submit; with `wait`, wait for it. Without, the swapchain image is released
 * right after: the runtime takes it on the same queue, after the copy
 * (XR_KHR_vulkan_enable2). The next begin_cmd waits for the fence. */
static int submit_cmd(int wait)
{
    VkSubmitInfo si = { VK_STRUCTURE_TYPE_SUBMIT_INFO };
    VkResult r;
    if (vkEndCommandBuffer(s_xr.cmd) != VK_SUCCESS)
        return 0;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &s_xr.cmd;
    vkResetFences(s_xr.core.dev, 1, &s_xr.fence);
    nv2a_vk_queue_lock();
    r = vkQueueSubmit(s_xr.core.queue, 1, &si, s_xr.fence);
    nv2a_vk_queue_unlock();
    if (r != VK_SUCCESS) {
        fprintf(stderr, "[openxr] vkQueueSubmit failed (%d)\n", (int)r);
        return 0;
    }
    s_xr.cmd_pending = 1;
    return wait ? cmd_wait() : 1;
}

static void barrier(VkImage img, VkImageLayout from, VkImageLayout to)
{
    VkImageMemoryBarrier b = { VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
    b.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT;
    b.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
    b.oldLayout = from;
    b.newLayout = to;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = img;
    b.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    b.subresourceRange.levelCount = 1;
    b.subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(s_xr.cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                         0, 0, NULL, 0, NULL, 1, &b);
}

static int acquire(Swapchain *sc, uint32_t *index)
{
    XrSwapchainImageAcquireInfo ai = { XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO };
    XrSwapchainImageWaitInfo wi = { XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO };
    int ok;
    wi.timeout = XR_INFINITE_DURATION;
    nv2a_vk_queue_lock();
    ok = xr_ok(xrAcquireSwapchainImage(sc->handle, &ai, index), "acquire")
         && xr_ok(xrWaitSwapchainImage(sc->handle, &wi), "wait");
    nv2a_vk_queue_unlock();
    return ok;
}

static void release(Swapchain *sc)
{
    XrSwapchainImageReleaseInfo ri = { XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
    nv2a_vk_queue_lock();
    xrReleaseSwapchainImage(sc->handle, &ri);
    nv2a_vk_queue_unlock();
}

/* The cinema's background eyes: black (red and blue with
 * RECOMP_XR_TEST_EYES=1), drawn once; the compositor keeps the last
 * released image. */
static void draw_black(void)
{
    int test = getenv("RECOMP_XR_TEST_EYES") && *getenv("RECOMP_XR_TEST_EYES") == '1';
    int e;
    for (e = 0; e < 2; e++) {
        Swapchain *sc = &s_xr.black[e];
        VkClearColorValue c;
        VkImageSubresourceRange range = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
        uint32_t index;
        VkImage img;
        if (!acquire(sc, &index))
            return;
        img = sc->images[index].image;
        memset(&c, 0, sizeof c);
        c.float32[3] = 1.0f;
        if (test)
            c.float32[e ? 2 : 0] = 1.0f;
        if (begin_cmd()) {
            barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
            vkCmdClearColorImage(s_xr.cmd, img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &c, 1, &range);
            barrier(img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
            submit_cmd(0);
        }
        release(sc);
    }
    s_xr.black_drawn = 1;
}

/* ── Dumps (diagnostics: a read-back with a wait, now and then) ─────── */

static int dump_due(void)
{
    return s_xr.dump && s_xr.dump_n < 200
        && (double)(now_ns() - s_xr.dump_last) >= (double)s_xr.dump_every * 1e9;
}

static int dump_buffer(VkDeviceSize need)
{
    VkBufferCreateInfo bci = { VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO };
    VkMemoryAllocateInfo ai = { VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO };
    VkMemoryRequirements rq;
    VkPhysicalDeviceMemoryProperties mp;
    uint32_t i;
    if (s_xr.dump_buf && s_xr.dump_size >= need)
        return 1;
    if (s_xr.dump_buf) {
        vkDestroyBuffer(s_xr.core.dev, s_xr.dump_buf, NULL);
        vkFreeMemory(s_xr.core.dev, s_xr.dump_mem, NULL);
        s_xr.dump_buf = VK_NULL_HANDLE;
    }
    bci.size = need;
    bci.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    if (vkCreateBuffer(s_xr.core.dev, &bci, NULL, &s_xr.dump_buf) != VK_SUCCESS)
        return 0;
    vkGetBufferMemoryRequirements(s_xr.core.dev, s_xr.dump_buf, &rq);
    vkGetPhysicalDeviceMemoryProperties(s_xr.core.pd, &mp);
    ai.allocationSize = rq.size;
    ai.memoryTypeIndex = UINT32_MAX;
    for (i = 0; i < mp.memoryTypeCount; i++)
        if ((rq.memoryTypeBits & (1u << i)) && (mp.memoryTypes[i].propertyFlags &
            (VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT))
            == (VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT)) {
            ai.memoryTypeIndex = i;
            break;
        }
    if (ai.memoryTypeIndex == UINT32_MAX || vkAllocateMemory(s_xr.core.dev, &ai, NULL, &s_xr.dump_mem) != VK_SUCCESS
        || vkBindBufferMemory(s_xr.core.dev, s_xr.dump_buf, s_xr.dump_mem, 0) != VK_SUCCESS
        || vkMapMemory(s_xr.core.dev, s_xr.dump_mem, 0, need, 0, &s_xr.dump_map) != VK_SUCCESS) {
        vkDestroyBuffer(s_xr.core.dev, s_xr.dump_buf, NULL);
        s_xr.dump_buf = VK_NULL_HANDLE;
        return 0;
    }
    s_xr.dump_size = need;
    return 1;
}

static void dump_copy(VkImage img, uint32_t w, uint32_t h, VkDeviceSize at)
{
    VkBufferImageCopy bc;
    memset(&bc, 0, sizeof bc);
    bc.bufferOffset = at;
    bc.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    bc.imageSubresource.layerCount = 1;
    bc.imageExtent.width = w;
    bc.imageExtent.height = h;
    bc.imageExtent.depth = 1;
    vkCmdCopyImageToBuffer(s_xr.cmd, img, VK_IMAGE_LAYOUT_GENERAL, s_xr.dump_buf, 1, &bc);
}

/* alpha: write the A channel as grey (the HUD's derived alpha). */
static void dump_write_ch(const char *tag, VkDeviceSize at, uint32_t w, uint32_t h, int alpha);
static void dump_write(const char *tag, VkDeviceSize at, uint32_t w, uint32_t h)
{
    dump_write_ch(tag, at, w, h, 0);
}

static void dump_write_ch(const char *tag, VkDeviceSize at, uint32_t w, uint32_t h, int alpha)
{
    char path[512];
    FILE *f;
    uint8_t hdr[54] = { 'B', 'M' };
    uint32_t row = w * 3, pad = (4 - (row & 3)) & 3, size = 54 + (row + pad) * h, y, x;
    const uint8_t *px = (const uint8_t *)s_xr.dump_map + at;
    uint8_t *line = (uint8_t *)malloc(row + 4);
    snprintf(path, sizeof path, "%s%03d-%s.bmp", s_xr.dump, s_xr.dump_n, tag);
    if (!line || !(f = fopen(path, "wb"))) {
        free(line);
        return;
    }
    memcpy(hdr + 2, &size, 4);
    hdr[10] = 54; hdr[14] = 40;
    memcpy(hdr + 18, &w, 4);
    memcpy(hdr + 22, &h, 4);
    hdr[26] = 1; hdr[28] = 24;
    fwrite(hdr, 1, 54, f);
    memset(line, 0, row + 4);
    for (y = h; y-- > 0; ) {                    /* BMP rows bottom first; B8G8R8A8 -> BGR */
        const uint8_t *p = px + (size_t)y * w * 4;
        for (x = 0; x < w; x++) {
            if (alpha)
                line[x * 3] = line[x * 3 + 1] = line[x * 3 + 2] = p[x * 4 + 3];
            else
                memcpy(line + x * 3, p + x * 4, 3);
        }
        fwrite(line, 1, row + pad, f);
    }
    fclose(f);
    free(line);
}

/* ── Showing a slot ───────────────────────────────────────────────────── */

static int show_flat(int k)
{
    Slot *s = &s_xr.slot[k];
    uint32_t index;
    VkImageCopy ic;
    VkImage img;
    int dump = 0, ok = 0;

    if (!s->flat)
        return 0;
    if (dump_due())
        dump = dump_buffer((VkDeviceSize)s->fw * s->fh * 4);
    if (s_xr.screen.handle && (s_xr.screen.w != s->fw || s_xr.screen.h != s->fh))
        drop_swapchain(&s_xr.screen);
    if (!s_xr.screen.handle && !make_swapchain(&s_xr.screen, s->fw, s->fh, "screen"))
        return 0;
    if (!acquire(&s_xr.screen, &index))
        return 0;
    img = s_xr.screen.images[index].image;
    if (begin_cmd()) {
        barrier(s->flat, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
        barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        memset(&ic, 0, sizeof ic);
        ic.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        ic.srcSubresource.layerCount = 1;
        ic.dstSubresource = ic.srcSubresource;
        ic.extent.width = s->fw;
        ic.extent.height = s->fh;
        ic.extent.depth = 1;
        vkCmdCopyImage(s_xr.cmd, s->flat, VK_IMAGE_LAYOUT_GENERAL, img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                       1, &ic);
        if (dump)
            dump_copy(s->flat, s->fw, s->fh, 0);
        barrier(img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
        ok = submit_cmd(dump);
        if (ok && dump) {
            dump_write("S", 0, s->fw, s->fh);
            fprintf(stderr, "[openxr] cinema picture dumped to %s%03d-S.bmp (%ux%u)\n", s_xr.dump,
                    s_xr.dump_n, s->fw, s->fh);
            s_xr.dump_n++;
            s_xr.dump_last = now_ns();
        }
    }
    release(&s_xr.screen);
    s_xr.screen_valid = ok;
    return ok;
}

static int show_stereo(int k)
{
    Slot *s = &s_xr.slot[k];
    uint32_t w = s->ew, h = s->eh, index[2];
    VkDeviceSize eye_bytes = (VkDeviceSize)w * h * 4;
    int e, dump = 0, ok = 0;

    VkDeviceSize flat_bytes = (VkDeviceSize)s->fw * s->fh * 4;
    uint32_t hindex = 0;
    int with_hud = s->hud != VK_NULL_HANDLE;
    if (dump_due())
        dump = dump_buffer(2 * eye_bytes + flat_bytes + (VkDeviceSize)s->hw * s->hh * 4);
    if (with_hud && s_xr.hud.handle && (s_xr.hud.w != s->hw || s_xr.hud.h != s->hh))
        drop_swapchain(&s_xr.hud);
    if (with_hud && !s_xr.hud.handle && !make_swapchain(&s_xr.hud, s->hw, s->hh, "HUD"))
        with_hud = 0;
    if (with_hud && !acquire(&s_xr.hud, &hindex))
        with_hud = 0;
    for (e = 0; e < 2; e++) {
        Swapchain *sc = &s_xr.st_eye[e];
        if (sc->handle && (sc->w != w || sc->h != h))
            drop_swapchain(sc);
        if (!sc->handle && !make_swapchain(sc, w, h, e ? "right eye" : "left eye"))
            return 0;
    }
    if (!acquire(&s_xr.st_eye[0], &index[0])) {
        if (with_hud)
            release(&s_xr.hud);
        return 0;
    }
    if (!acquire(&s_xr.st_eye[1], &index[1])) {
        release(&s_xr.st_eye[0]);
        if (with_hud)
            release(&s_xr.hud);
        return 0;
    }
    if (begin_cmd()) {
        for (e = 0; e < 2; e++) {
            VkImage img = s_xr.st_eye[e].images[index[e]].image;
            VkImageCopy ic;
            barrier(s->eye[e], VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
            barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
            memset(&ic, 0, sizeof ic);
            ic.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
            ic.srcSubresource.layerCount = 1;
            ic.dstSubresource = ic.srcSubresource;
            ic.extent.width = w;
            ic.extent.height = h;
            ic.extent.depth = 1;
            vkCmdCopyImage(s_xr.cmd, s->eye[e], VK_IMAGE_LAYOUT_GENERAL, img,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &ic);
            if (dump)
                dump_copy(s->eye[e], w, h, (VkDeviceSize)e * eye_bytes);
            barrier(img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
        }
        if (dump && s->flat) {
            barrier(s->flat, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
            dump_copy(s->flat, s->fw, s->fh, 2 * eye_bytes);
        }
        if (with_hud) {
            VkImage img = s_xr.hud.images[hindex].image;
            VkImageCopy ic;
            barrier(s->hud, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
            barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
            memset(&ic, 0, sizeof ic);
            ic.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
            ic.srcSubresource.layerCount = 1;
            ic.dstSubresource = ic.srcSubresource;
            ic.extent.width = s->hw;
            ic.extent.height = s->hh;
            ic.extent.depth = 1;
            vkCmdCopyImage(s_xr.cmd, s->hud, VK_IMAGE_LAYOUT_GENERAL, img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                           1, &ic);
            if (dump)
                dump_copy(s->hud, s->hw, s->hh, 2 * eye_bytes + flat_bytes);
            barrier(img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
        }
        ok = submit_cmd(dump);
        if (ok && dump) {
            dump_write("L", 0, w, h);
            dump_write("R", eye_bytes, w, h);
            if (s->flat)
                dump_write("M", 2 * eye_bytes, s->fw, s->fh);
            if (with_hud) {
                dump_write_ch("H", 2 * eye_bytes + flat_bytes, s->hw, s->hh, 0);
                dump_write_ch("A", 2 * eye_bytes + flat_bytes, s->hw, s->hh, 1);
            }
            for (e = 0; e < 2; e++) {
                const XrView *v = &s->view[e];
                fprintf(stderr, "[openxr] eye %c dumped to %s%03d-%c.bmp (%ux%u): at %.4f %.4f %.4f,"
                        " orientation %.4f %.4f %.4f %.4f, tangents l %.4f r %.4f u %.4f d %.4f\n",
                        e ? 'R' : 'L', s_xr.dump, s_xr.dump_n, e ? 'R' : 'L', w, h,
                        v->pose.position.x, v->pose.position.y, v->pose.position.z,
                        v->pose.orientation.x, v->pose.orientation.y, v->pose.orientation.z,
                        v->pose.orientation.w, tanf(v->fov.angleLeft), tanf(v->fov.angleRight),
                        tanf(v->fov.angleUp), tanf(v->fov.angleDown));
            }
            s_xr.dump_n++;
            s_xr.dump_last = now_ns();
        }
    }
    release(&s_xr.st_eye[0]);
    release(&s_xr.st_eye[1]);
    if (with_hud)
        release(&s_xr.hud);
    s_xr.shown_hud = ok && with_hud;
    if (!ok) {
        s_xr.shown_stereo = 0;
        return 0;
    }
    s_xr.shown_view[0] = s->view[0];
    s_xr.shown_view[1] = s->view[1];
    s_xr.shown_stereo = 1;
    return 1;
}

static void perf_frame(XrTime predicted, uint64_t wait_ns)
{
    uint64_t now = now_ns();
    if (s_xr.predicted && s_xr.period && predicted - s_xr.predicted > s_xr.period * 3 / 2)
        s_xr.perf_missed += (uint64_t)((predicted - s_xr.predicted + s_xr.period / 2) / s_xr.period) - 1;
    s_xr.perf_frames++;
    s_xr.perf_wait_ns += wait_ns;
    if (!s_xr.perf_t0)
        s_xr.perf_t0 = now;
    if (now - s_xr.perf_t0 >= 5000000000ull) {
        double sec = (double)(now - s_xr.perf_t0) / 1e9;
        uint64_t pub = __atomic_load_n(&s_xr.published, __ATOMIC_RELAXED);
        fprintf(stderr, "[vr-perf] %.1f fps (display %.1f Hz), %.1f pictures/s from the game, %.1f new"
                        " pictures/s shown (%.1f in stereo), %llu missed (%.1f/s), wait %.2f ms%s%s\n",
                (double)s_xr.perf_frames / sec, s_xr.period ? 1e9 / (double)s_xr.period : 0.0,
                (double)(pub - s_xr.perf_published) / sec, (double)s_xr.perf_new / sec,
                (double)s_xr.perf_stereo / sec, (unsigned long long)s_xr.perf_missed,
                (double)s_xr.perf_missed / sec, (double)s_xr.perf_wait_ns / 1e6 / (double)s_xr.perf_frames,
                s_xr.focused ? "" : " (not focused)",
                s_xr.perf_unrendered ? " (shouldRender false)" : "");
        s_xr.perf_published = pub;
        s_xr.perf_t0 = now;
        s_xr.perf_frames = s_xr.perf_new = s_xr.perf_stereo = s_xr.perf_missed = s_xr.perf_wait_ns = 0;
        s_xr.perf_unrendered = 0;
    }
}

/* Locate both poses at exactly the eye prediction. Inactive, inferred-only,
 * fake or unfocused tracking never becomes a valid title hand sample. */
static void hand_location_trace(const char *reason, const XrBool32 active[2],
        const XrSpaceLocationFlags flags[2], const XrResult result[2])
{
    static int enabled=-1;
    static uint64_t last;
    if (enabled<0) { const char *v=getenv("RECOMP_BLACK_AIM_TRACE");enabled=v && !strcmp(v,"1"); }
    if (!enabled) return;
    uint64_t now=now_ns();
    if (last && now-last<UINT64_C(2000000000)) return;
    last=now;
    XrInteractionProfileState profile={XR_TYPE_INTERACTION_PROFILE_STATE};
    char name[XR_MAX_PATH_LENGTH]="unknown";
    uint32_t length=0;
    if (XR_SUCCEEDED(xrGetCurrentInteractionProfile(s_xr.session,s_xr.hand[s_xr.dominant_hand],&profile)) && profile.interactionProfile)
        xrPathToString(s_xr.instance,profile.interactionProfile,sizeof name,&length,name);
    fprintf(stderr,"[vr-hand-location] reason=%s focused=%d synced=%d hand=%s profile=%s aim-active=%u grip-active=%u aim-flags=0x%llx grip-flags=0x%llx aim-result=%d grip-result=%d\n",
        reason,s_xr.focused,s_xr.actions_synced,s_xr.dominant_hand ? "right":"left",name,
        active[0],active[1],(unsigned long long)flags[0],(unsigned long long)flags[1],result[0],result[1]);
}

/* Aim owns the gun/ray. Grip is optional data and must never veto a fully
 * tracked aim pose. Keep strict aim tracking until actual flag evidence says
 * an inferred-pose policy is needed. */
static int locate_hand(XrTime time, XrPosef pose[2], int *grip_valid)
{
    const XrSpaceLocationFlags need = XR_SPACE_LOCATION_POSITION_VALID_BIT |
        XR_SPACE_LOCATION_ORIENTATION_VALID_BIT | XR_SPACE_LOCATION_POSITION_TRACKED_BIT |
        XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
    int p, h = s_xr.dominant_hand, valid[2]={0,0};
    XrBool32 active[2]={0,0};
    XrSpaceLocationFlags flags[2]={0,0};
    XrResult result[2]={XR_SUCCESS,XR_SUCCESS};
    *grip_valid=0;
    if (!s_xr.actions_synced || !s_xr.focused || s_xr.fake_views) {
        hand_location_trace("not-focused-or-synced",active,flags,result);return 0;
    }
    for (p = 0; p < 2; ++p) {
        XrActionStateGetInfo get = { XR_TYPE_ACTION_STATE_GET_INFO };
        XrActionStatePose state = { XR_TYPE_ACTION_STATE_POSE };
        XrSpaceLocation loc = { XR_TYPE_SPACE_LOCATION };
        if (!s_xr.hand_space[h][p]) continue;
        get.action = p ? s_xr.hand_grip : s_xr.hand_aim;
        get.subactionPath = s_xr.hand[h];
        result[p]=xrGetActionStatePose(s_xr.session, &get, &state);
        active[p]=state.isActive;
        if (XR_FAILED(result[p]) || !state.isActive) continue;
        result[p]=xrLocateSpace(s_xr.hand_space[h][p], s_xr.local, time, &loc);
        flags[p]=loc.locationFlags;
        if (XR_SUCCEEDED(result[p]) && (loc.locationFlags & need)==need) {
            pose[p]=loc.pose;valid[p]=1;
        }
    }
    hand_location_trace(valid[0] ? (valid[1] ? "tracked":"tracked-aim-grip-fallback") :
        (!active[0] ? "aim-inactive":"aim-location-rejected"),active,flags,result);
    if (!valid[0]) return 0;
    *grip_valid=valid[1];
    if (!valid[1]) pose[1]=pose[0];
    return 1;
}

static void publish_hand(const XrPosef pose[2], XrTime time, int valid, int grip_valid)
{
    Nv2aHandSample *sample = &s_xr.latest_hand;
    int p;
    s_xr.latest_hand_valid = 0;
    sample->predicted_time = (uint64_t)time;
    if (!valid) return;
    memset(sample, 0, sizeof *sample);
    for (p = 0; p < 2; ++p) {
        const XrQuaternionf a = s_xr.anchor.orientation, q = pose[p].orientation;
        float ap[3]={s_xr.anchor.position.x,s_xr.anchor.position.y,s_xr.anchor.position.z};
        float aq[4]={a.x,a.y,a.z,a.w}, pq[4]={q.x,q.y,q.z,q.w};
        float pp[3]={pose[p].position.x,pose[p].position.y,pose[p].position.z};
        float *position=p ? sample->grip_pos:sample->aim_pos;
        float *rotation=p ? sample->grip_quat:sample->aim_quat;
        if (!nvk_hand_relative(position,rotation,ap,aq,pp,pq)) return;
    }
    sample->hand = s_xr.dominant_hand;
    sample->grip_valid = grip_valid;
    sample->units_per_metre = s_xr.world_scale;
    sample->sequence = ++s_xr.hand_sequence;
    sample->predicted_time = (uint64_t)time;
    s_xr.latest_hand_valid = 1;
}

int nvkxr_hand_sample(Nv2aHandSample *sample)
{
    int valid;
    if (!sample) return 0;
    pthread_mutex_lock(&s_xr.view_lock);
    valid = s_xr.latest_hand_valid && s_xr.latest_valid && s_xr.anchor_set &&
        nvkxr_gaze_snapshot_fresh(now_ns(), s_xr.latest_views_ns);
    if (valid) *sample = s_xr.latest_hand;
    pthread_mutex_unlock(&s_xr.view_lock);
    return valid;
}

/* Deliberately separate from normal tracking and launcher configuration.
 * Synthetic positions are anchored XR metres; yaw/pitch/roll are degrees.
 * Real located eyes remain in use, making image/ray comparisons meaningful. */
static int hand_test_pose(Nv2aHandSample *sample)
{
    static int mode = -1;
    static float p[6];
    if (mode < 0) {
        const char *e = getenv("RECOMP_XR_HAND_TEST_POSE");
        const char *aim = getenv("RECOMP_BLACK_HAND_AIM");
        char tail;
        mode = 0;
        if (e && aim && !strcmp(aim,"1")) {
            mode = sscanf(e,"%f,%f,%f,%f,%f,%f%c",p,p+1,p+2,p+3,p+4,p+5,&tail)==6 ? 1 : 0;
            for (int i=0;i<6;++i) if (!isfinite(p[i]) || fabsf(p[i])>(i<3 ? 2.f:180.f)) mode=0;
            fprintf(stderr,"[vr-hand] SYNTHETIC TEST POSE %s; excluded from tracked/performance acceptance\n",mode ? "enabled":"invalid/rejected");
        }
    }
    if (!mode) return 0;
    if (!nvk_hand_synthetic(sample,p)) return 0;
    sample->hand=s_xr.dominant_hand;
    sample->units_per_metre=s_xr.world_scale;
    sample->sequence=++s_xr.hand_sequence;
    sample->predicted_time=s_xr.latest_hand.predicted_time;
    sample->synthetic=1;
    return 1;
}

int nvkxr_hand_epoch_begin(Nv2aHandSample *sample)
{
    int valid = 0;
    pthread_mutex_lock(&s_xr.view_lock);
    if (s_hand_producer >= 0) {
        --s_hand_epochs.refs[s_hand_producer];
        s_hand_producer = -1;
    }
    if (s_hand_ray_producer >= 0) {
        --s_hand_epochs.refs[s_hand_ray_producer];
        s_hand_ray_producer = -1;
    }
    s_hand_ray_published = 0;
    Nv2aHandSample pose;
    int synthetic = sample ? hand_test_pose(&pose) : 0;
    if (sample && (s_xr.latest_hand_valid || synthetic) && s_xr.latest_valid && s_xr.anchor_set &&
        !s_xr.fake_views && nvkxr_gaze_snapshot_fresh(now_ns(), s_xr.latest_views_ns)) {
        int k = nvk_epoch_begin(&s_hand_epochs, -1);
        int ray_slot = k >= 0 ? nvk_epoch_begin(&s_hand_epochs, -1) : -1;
        if (k >= 0 && ray_slot < 0) --s_hand_epochs.refs[k];
        if (ray_slot >= 0) {
            HandEpoch *e = &s_hand_epoch[k];
            memcpy(e->view, s_xr.latest, sizeof e->view);
            e->anchor = s_xr.anchor;
            memcpy(e->gaze, s_xr.latest_gaze, sizeof e->gaze);
            e->gaze_mode = s_xr.latest_gaze_mode;
            e->scale = s_xr.world_scale;
            e->hand = synthetic ? pose : s_xr.latest_hand;
            e->ray_valid = 0;
            memset(&e->ray,0,sizeof e->ray);
            s_hand_epoch[ray_slot] = *e;
            *sample = e->hand;
            s_hand_producer = k;
            s_hand_ray_producer = ray_slot;
            valid = 1;
        }
    }
    pthread_mutex_unlock(&s_xr.view_lock);
    return valid;
}

void nvkxr_hand_epoch_tag(uint32_t address)
{
    nvkxr_hand_epoch_tag_ray(address,NULL);
}

int nvkxr_hand_epoch_prepare_ray(const Nv2aHandRay *ray)
{
    if (!ray) return 0;
    float norm=0.f;
    for (int i=0;i<3;++i) {
        if (!isfinite(ray->origin[i]) || !isfinite(ray->direction[i])) return 0;
        norm+=ray->direction[i]*ray->direction[i];
    }
    if (!isfinite(norm) || norm<.99f || norm>1.01f) return 0;
    pthread_mutex_lock(&s_xr.view_lock);
    int ready=s_hand_ray_producer>=0;
    if (ready && s_hand_ray_published &&
        memcmp(&s_hand_epoch[s_hand_ray_producer].ray,ray,sizeof *ray)) {
        /* A prior flip already owns this payload. Reserve a new snapshot
         * before the title changes any subsequent shot/upload. */
        int k=nvk_epoch_begin(&s_hand_epochs,-1);
        if (k<0) ready=0;
        else {
            --s_hand_epochs.refs[s_hand_ray_producer];
            s_hand_ray_producer=k;
            s_hand_epoch[k]=s_hand_epoch[s_hand_producer];
            s_hand_ray_published=0;
        }
    }
    if (ready && !s_hand_ray_published) {
        s_hand_epoch[s_hand_ray_producer].ray=*ray;
        s_hand_epoch[s_hand_ray_producer].ray_valid=1;
    }
    pthread_mutex_unlock(&s_xr.view_lock);
    return ready;
}

void nvkxr_hand_epoch_tag_ray(uint32_t address, const Nv2aHandRay *ray)
{
    pthread_mutex_lock(&s_xr.view_lock);
    int slot = s_hand_producer;
    if (ray && s_hand_ray_producer >= 0) {
        HandEpoch *e=&s_hand_epoch[s_hand_ray_producer];
        if (e->ray_valid && !memcmp(&e->ray,ray,sizeof *ray)) {
            s_hand_ray_published=1;slot=s_hand_ray_producer;
        } else fprintf(stderr,"[vr-hand] unprepared ray tag rejected (title contract)\n");
    }
    if (slot < 0) {
        /* Producer overwrote this packet while tracking was unavailable.
         * Remove any unconsumed association, including physical aliases. */
        (void)nvk_epoch_take(&s_hand_epochs,address);
    } else if (!nvk_epoch_tag(&s_hand_epochs, slot, address))
        fprintf(stderr, "[vr-hand] invalid flip address %08x (pose tag rejected)\n", address);
    pthread_mutex_unlock(&s_xr.view_lock);
}

int nvkxr_hand_render_ray(Nv2aHandRay *ray)
{
    if (!ray || !s_render_epoch_valid || !s_render_epoch.ray_valid) return 0;
    *ray=s_render_epoch.ray;
    return 1;
}

void nvkxr_hand_epoch_take(uint32_t address)
{
    pthread_mutex_lock(&s_xr.view_lock);
    int k = nvk_epoch_take(&s_hand_epochs, address);
    s_render_epoch_valid = k >= 0;
    if (k >= 0) s_render_epoch = s_hand_epoch[k];
    static uint64_t matched, missing;
    if (k>=0) ++matched;
    else if (s_hand_epochs.tags) ++missing;
    if (k>=0 && (matched==1 || matched%300==0))
        fprintf(stderr,"[vr-hand-epoch] matched=%llu untagged=%llu seq=%llu predicted=%llu synthetic=%d\n",
            (unsigned long long)matched,(unsigned long long)missing,
            (unsigned long long)s_render_epoch.hand.sequence,
            (unsigned long long)s_render_epoch.hand.predicted_time,s_render_epoch.hand.synthetic);
    pthread_mutex_unlock(&s_xr.view_lock);
}

static void frame(void)
{
    XrFrameWaitInfo wi = { XR_TYPE_FRAME_WAIT_INFO };
    XrFrameState fs = { XR_TYPE_FRAME_STATE };
    XrFrameBeginInfo bi = { XR_TYPE_FRAME_BEGIN_INFO };
    XrFrameEndInfo ei = { XR_TYPE_FRAME_END_INFO };
    XrViewLocateInfo li = { XR_TYPE_VIEW_LOCATE_INFO };
    XrViewState vs = { XR_TYPE_VIEW_STATE };
    XrCompositionLayerProjection proj = { XR_TYPE_COMPOSITION_LAYER_PROJECTION };
    XrCompositionLayerProjectionView pv[2];
    XrCompositionLayerQuad quad = { XR_TYPE_COMPOSITION_LAYER_QUAD };
    XrCompositionLayerQuad hudq = { XR_TYPE_COMPOSITION_LAYER_QUAD };
    const XrCompositionLayerBaseHeader *layers[3];
    XrView views[2];
    uint64_t t0 = now_ns();
    uint32_t nl = 0, n = 0;
    int k = -1, i, located = 0, render;

    if (!xr_ok(xrWaitFrame(s_xr.session, &wi, &fs), "xrWaitFrame"))
        return;
    perf_frame(fs.predictedDisplayTime, now_ns() - t0);
    s_xr.period = fs.predictedDisplayPeriod;
    s_xr.predicted = fs.predictedDisplayTime;
    nv2a_vk_queue_lock();
    i = xr_ok(xrBeginFrame(s_xr.session, &bi), "xrBeginFrame");
    nv2a_vk_queue_unlock();
    if (!i)
        return;
    render = fs.shouldRender || s_xr.force_render;
    if (!fs.shouldRender)
        s_xr.perf_unrendered++;
    sync_input(fs.predictedDisplayTime);
    if (s_xr.recentre) {
        /* the anchor and the cinema screen from the next located pose */
        s_xr.recentre = 0;
        pthread_mutex_lock(&s_xr.view_lock);
        s_xr.anchor_set = 0;
        s_xr.latest_hand_valid = 0;
        pthread_mutex_unlock(&s_xr.view_lock);
        s_xr.screen_placed = 0;
    }

    if (!s_xr.screen_placed)
        place_screen(fs.predictedDisplayTime, s_xr.force_render || s_xr.fake_views);

    /* The eyes where they will be: this frame's layers, and the renderer's
     * next stereo picture. */
    li.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    li.displayTime = fs.predictedDisplayTime;
    li.space = s_xr.local;
    views[0].type = views[1].type = XR_TYPE_VIEW;
    views[0].next = views[1].next = NULL;
    if (XR_SUCCEEDED(xrLocateViews(s_xr.session, &li, &vs, 2, &n, views)) && n == 2
            && (vs.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT)
            && (vs.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT)) {
        float gaze[2][2] = { { 0 } };
        int gaze_mode = gaze_update(fs.predictedDisplayTime, views, gaze);
        XrPosef hand_pose[2];
        int grip_valid=0;
        int hand_valid = locate_hand(fs.predictedDisplayTime, hand_pose, &grip_valid);
        located = 1;
        pthread_mutex_lock(&s_xr.view_lock);
        if (!s_xr.anchor_set) {
            /* The game camera: between the eyes, facing where they face
             * (yaw only), from the same views the eyes are drawn for. */
            const XrQuaternionf *q = &views[0].pose.orientation;
            float yaw = atan2f(2.0f * (q->w * q->y + q->x * q->z), 1.0f - 2.0f * (q->y * q->y + q->x * q->x));
            s_xr.anchor.orientation.x = 0.0f;
            s_xr.anchor.orientation.y = sinf(yaw * 0.5f);
            s_xr.anchor.orientation.z = 0.0f;
            s_xr.anchor.orientation.w = cosf(yaw * 0.5f);
            s_xr.anchor.position.x = 0.5f * (views[0].pose.position.x + views[1].pose.position.x);
            s_xr.anchor.position.y = 0.5f * (views[0].pose.position.y + views[1].pose.position.y);
            s_xr.anchor.position.z = 0.5f * (views[0].pose.position.z + views[1].pose.position.z);
            s_xr.anchor_set = 1;
            fprintf(stderr, "[openxr] game camera at %.3f %.3f %.3f, yaw %.1f degrees\n",
                    s_xr.anchor.position.x, s_xr.anchor.position.y, s_xr.anchor.position.z, yaw * 57.29578f);
        }
        s_xr.latest[0] = views[0];
        s_xr.latest[1] = views[1];
        s_xr.latest_valid = 1;
        memcpy(s_xr.latest_gaze, gaze, sizeof gaze);
        s_xr.latest_gaze_mode = gaze_mode;
        s_xr.latest_views_ns = now_ns();
        publish_hand(hand_pose, fs.predictedDisplayTime, hand_valid, grip_valid);
        pthread_mutex_unlock(&s_xr.view_lock);
    } else {
        pthread_mutex_lock(&s_xr.view_lock);
        s_xr.latest_hand_valid = 0;
        pthread_mutex_unlock(&s_xr.view_lock);
    }

    /* The newest picture, if the screen has not shown it (also in standby,
     * so the newest is there when it wakes). */
    pthread_mutex_lock(&s_xr.slot_lock);
    if (s_xr.ready >= 0) {
        s_xr.front = s_xr.ready;
        s_xr.ready = -1;
        k = s_xr.front;
    }
    pthread_mutex_unlock(&s_xr.slot_lock);
    if (k >= 0) {
        if (s_xr.slot[k].stereo && show_stereo(k)) {
            s_xr.perf_new++;
            s_xr.perf_stereo++;
        } else if (show_flat(k)) {
            s_xr.perf_new++;
            s_xr.shown_stereo = 0;
        }
    }

    ei.displayTime = fs.predictedDisplayTime;
    ei.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    if (render) {
        int stereo = s_xr.shown_stereo && s_xr.st_eye[0].handle;
        if (!stereo && !s_xr.black_drawn)
            draw_black();
        if (stereo || (s_xr.black_drawn && (located || s_xr.force_render))) {
            XrView fv[2];
            const XrView *base = views;
            if (!stereo && !located) {
                fake_views(fv);
                base = fv;
            }
            for (i = 0; i < 2; i++) {
                const Swapchain *sc = stereo ? &s_xr.st_eye[i] : &s_xr.black[i];
                const XrView *v = stereo ? &s_xr.shown_view[i] : &base[i];
                memset(&pv[i], 0, sizeof pv[i]);
                pv[i].type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
                /* the poses the eyes were drawn for */
                pv[i].pose = v->pose;
                pv[i].fov = v->fov;
                pv[i].subImage.swapchain = sc->handle;
                pv[i].subImage.imageRect.extent.width = (int32_t)sc->w;
                pv[i].subImage.imageRect.extent.height = (int32_t)sc->h;
            }
            proj.space = s_xr.local;
            proj.viewCount = 2;
            proj.views = pv;
            layers[nl++] = (const XrCompositionLayerBaseHeader *)&proj;
        }
        if (stereo && s_xr.shown_hud && s_xr.hud.handle && (located || s_xr.force_render)) {
            /* The HUD panel ahead of the head, following its yaw and pitch,
             * never its roll; hud_down degrees below the gaze. */
            XrView fv[2];
            const XrView *hv = views;
            const XrQuaternionf *q;
            float fx, fy, fz, yaw, pitch, cy, sy, cp, sp, d = s_xr.hud_distance;
            if (!located) {
                fake_views(fv);
                hv = fv;
            }
            q = &hv[0].pose.orientation;
            fx = -2.0f * (q->x * q->z + q->w * q->y);
            fy = -2.0f * (q->y * q->z - q->w * q->x);
            fz = -(1.0f - 2.0f * (q->x * q->x + q->y * q->y));
            yaw = atan2f(-fx, -fz);
            pitch = asinf(fy < -1.0f ? -1.0f : fy > 1.0f ? 1.0f : fy) - s_xr.hud_down * 0.01745329f;
            cy = cosf(yaw * 0.5f); sy = sinf(yaw * 0.5f); cp = cosf(pitch * 0.5f); sp = sinf(pitch * 0.5f);
            hudq.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
            hudq.space = s_xr.local;
            hudq.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
            hudq.subImage.swapchain = s_xr.hud.handle;
            hudq.subImage.imageRect.extent.width = (int32_t)s_xr.hud.w;
            hudq.subImage.imageRect.extent.height = (int32_t)s_xr.hud.h;
            hudq.pose.orientation.x = cy * sp;
            hudq.pose.orientation.y = sy * cp;
            hudq.pose.orientation.z = -sy * sp;
            hudq.pose.orientation.w = cy * cp;
            hudq.pose.position.x = 0.5f * (hv[0].pose.position.x + hv[1].pose.position.x)
                                   - d * sinf(yaw) * cosf(pitch);
            hudq.pose.position.y = 0.5f * (hv[0].pose.position.y + hv[1].pose.position.y) + d * sinf(pitch);
            hudq.pose.position.z = 0.5f * (hv[0].pose.position.z + hv[1].pose.position.z)
                                   - d * cosf(yaw) * cosf(pitch);
            hudq.size.width = s_xr.hud_width;
            hudq.size.height = s_xr.hud_width / s_xr.aspect;
            layers[nl++] = (const XrCompositionLayerBaseHeader *)&hudq;
        }
        if (!stereo && s_xr.screen.handle && s_xr.screen_valid && s_xr.screen_placed) {
            quad.space = s_xr.local;
            quad.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
            quad.subImage.swapchain = s_xr.screen.handle;
            quad.subImage.imageRect.extent.width = (int32_t)s_xr.screen.w;
            quad.subImage.imageRect.extent.height = (int32_t)s_xr.screen.h;
            quad.pose = s_xr.screen_pose;
            quad.size.width = s_xr.width;
            quad.size.height = s_xr.width / s_xr.aspect;
            layers[nl++] = (const XrCompositionLayerBaseHeader *)&quad;
        }
    }
    ei.layerCount = nl;
    ei.layers = nl ? layers : NULL;
    nv2a_vk_queue_lock();
    xr_ok(xrEndFrame(s_xr.session, &ei), "xrEndFrame");
    nv2a_vk_queue_unlock();
}

static void *headset_thread(void *arg)
{
    (void)arg;
    while (!s_xr.quit) {
        poll_events();
        if (!s_xr.running) {
            struct timespec ts = { 0, 10000000 };
            nanosleep(&ts, NULL);
            continue;
        }
        frame();
    }
    return NULL;
}

void nvkxr_start(const Nv2aVkXrCore *core)
{
    XrGraphicsBindingVulkan2KHR binding = { XR_TYPE_GRAPHICS_BINDING_VULKAN2_KHR };
    XrSessionCreateInfo sci = { XR_TYPE_SESSION_CREATE_INFO };
    XrReferenceSpaceCreateInfo rsci = { XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
    VkCommandPoolCreateInfo pci = { VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO };
    VkCommandBufferAllocateInfo cai = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO };
    VkFenceCreateInfo fci = { VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    uint32_t nv = 0, i;
    pthread_t th;

    if (!s_xr.prepared || s_xr.started)
        return;
    s_xr.core = *core;
    binding.instance = core->inst;
    binding.physicalDevice = core->pd;
    binding.device = core->dev;
    binding.queueFamilyIndex = core->qfam;
    binding.queueIndex = 0;
    sci.next = &binding;
    sci.systemId = s_xr.system;
    if (!xr_ok(xrCreateSession(s_xr.instance, &sci, &s_xr.session), "xrCreateSession"))
        return;
    rsci.poseInReferenceSpace.orientation.w = 1.0f;
    rsci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
    if (!xr_ok(xrCreateReferenceSpace(s_xr.session, &rsci, &s_xr.local), "LOCAL space"))
        return;
    rsci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    xr_ok(xrCreateReferenceSpace(s_xr.session, &rsci, &s_xr.view), "VIEW space");
    create_actions();

    for (i = 0; i < 2; i++)
        s_xr.config_views[i].type = XR_TYPE_VIEW_CONFIGURATION_VIEW;
    xrEnumerateViewConfigurationViews(s_xr.instance, s_xr.system, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,
                                      2, &nv, s_xr.config_views);
    for (i = 0; i < 2; i++)
        if (!make_swapchain(&s_xr.black[i], s_xr.config_views[i].recommendedImageRectWidth,
                            s_xr.config_views[i].recommendedImageRectHeight, i ? "right background" : "left background"))
            return;

    pci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    pci.queueFamilyIndex = core->qfam;
    vkCreateCommandPool(core->dev, &pci, NULL, &s_xr.pool);
    cai.commandPool = s_xr.pool;
    cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cai.commandBufferCount = 1;
    vkAllocateCommandBuffers(core->dev, &cai, &s_xr.cmd);
    vkCreateFence(core->dev, &fci, NULL, &s_xr.fence);

    s_xr.dump = getenv("RECOMP_XR_DUMP") && *getenv("RECOMP_XR_DUMP") ? getenv("RECOMP_XR_DUMP") : NULL;
    s_xr.dump_every = env_float("RECOMP_XR_DUMP_SECONDS", 5.0f);
    s_xr.world_scale = env_float("RECOMP_XR_WORLD_SCALE", 1.0f);
    if (!(s_xr.world_scale > 0.0f))
        s_xr.world_scale = 1.0f;
    s_xr.fake_views = getenv("RECOMP_XR_FAKE_VIEWS") && *getenv("RECOMP_XR_FAKE_VIEWS") == '1';
    s_xr.force_render = getenv("RECOMP_XR_FORCE_RENDER") && *getenv("RECOMP_XR_FORCE_RENDER") == '1';
    s_xr.fake_half = 0.5f * env_float("RECOMP_XR_FAKE_IPD", 0.064f);
    s_xr.fake_step = env_float("RECOMP_XR_FAKE_YAW_SECONDS", 15.0f);
    {
        const char *e = getenv("RECOMP_XR_FAKE_YAW");
        while (e && *e && s_xr.fake_nyaw < 8) {
            char *end;
            s_xr.fake_yaw[s_xr.fake_nyaw++] = strtof(e, &end);
            e = *end == ',' ? end + 1 : NULL;
        }
    }
    s_xr.t_start = now_ns();
    s_xr.distance = env_float("RECOMP_XR_SCREEN_DISTANCE", 2.2f);
    s_xr.width = env_float("RECOMP_XR_SCREEN_WIDTH", 2.6f);
    s_xr.aspect = 16.0f / 9.0f;                 /* FlatOut 2 runs widescreen */
    s_xr.hud_on = !(getenv("RECOMP_XR_HUD") && *getenv("RECOMP_XR_HUD") == '0');
    s_xr.hud_distance = env_float("RECOMP_XR_HUD_DISTANCE", 1.6f);
    s_xr.hud_width = 2.0f * s_xr.hud_distance * tanf(0.5f * env_float("RECOMP_XR_HUD_ANGLE", 44.0f) * 0.01745329f);
    s_xr.hud_down = env_float("RECOMP_XR_HUD_DOWN", 0.0f);
    if (pthread_create(&th, NULL, headset_thread, NULL) != 0) {
        fprintf(stderr, "[openxr] the headset thread could not start: no headset\n");
        return;
    }
    pthread_detach(th);
    s_xr.started = 1;
    fprintf(stderr, "[openxr] session made, queue family %u; eyes %ux%u recommended;%s%s%s HUD %s"
            " (%.2f m wide at %.2f m); headset thread started\n", core->qfam,
            s_xr.config_views[0].recommendedImageRectWidth, s_xr.config_views[0].recommendedImageRectHeight,
            s_xr.fake_views ? " fixed eyes;" : "", s_xr.force_render ? " forced render;" : "",
            s_xr.dump ? " dumps;" : "", s_xr.hud_on ? "on a panel" : "in the eyes", s_xr.hud_width,
            s_xr.hud_distance);
}
