/*
 * nv2a_vk.c -- a Vulkan 1.3 renderer for the pushbuffer executor.
 *
 * The same job as nv2a_gl.c, on Vulkan: registered as the executor's back end
 * (nv2a_backend.h, draw_raw), it turns the method shadow into draws. Built
 * instead of nv2a_gl for the Switch's NVK (mesa-switch, linked statically)
 * and, on Linux, any Vulkan driver (lavapipe runs it headless).
 *
 *   surfaces   one image per colour-surface address (B8G8R8A8, rows top-first
 *              like guest memory), depth per zeta address (as nv2a_gl). All
 *              images live in VK_IMAGE_LAYOUT_GENERAL: a surface is drawn
 *              into, sampled and blitted without layout changes, ordered by
 *              memory barriers between rendering passes.
 *   textures   the GL renderer's cache and decoders; uploaded through the
 *              frame's staging ring. DXT stays compressed (BC1/2/3).
 *   shaders    gl_vsh.c / gl_psh.c in their Vulkan dialect, compiled to
 *              SPIR-V at run time by glslang, cached by what generated them.
 *   pipelines  keyed by the shader pair, blend state, colour mask, whether
 *              there is a depth buffer and the topology class; everything
 *              else (depth, stencil, cull, winding, topology, vertex layout,
 *              viewport) is dynamic state.
 *   uniforms   two std140 blocks per draw in the frame ring, textures as
 *              combined image samplers, all through push descriptors.
 *
 * Two frames in flight. Everything runs on the executor's thread.
 *
 * Runtime switches (the GL renderer's names where they mean the same):
 *   RECOMP_GL_DUMP=<prefix>[,every]  write presented frames as BMP
 *   RECOMP_GL_TRACE=1                shader sources on compile errors
 *   RECOMP_GL_SCALE=<k>              render surfaces at k times the title's
 *                                    resolution, fractions allowed (1.5;
 *                                    0.5..4, default 1)
 *   RECOMP_GL_SCALE_X=<k>            horizontal scale, if not the same
 *   RECOMP_VK_SQUARE=0               widescreen without 4/3 more columns on
 *                                    surfaces without horizontal AA
 *   RECOMP_VK_MIPS=0                 sample level 0 only (no mip chains)
 *   RECOMP_VK_ANISO=<n>              anisotropic filtering of mipmapped
 *                                    textures (default 16; 1 = off)
 *   RECOMP_VK_LOD_BIAS=<b>           mip bias of mipmapped textures
 *                                    (default -0.25: a little sharper)
 *   RECOMP_VK_FXAA=0                 present with a plain blit, no FXAA
 *   RECOMP_VK_VALIDATION=1           (Linux) enable the Khronos validation layer
 *   RECOMP_VK_HEADLESS=1             (Linux) no window, no present
 *   RECOMP_STEREO_PROBE=1            VR stage 1: record frames and replay the
 *                                    presented surface for fixed eyes, dumped
 *                                    next to RECOMP_GL_DUMP's frames ("Stereo
 *                                    probe" below; _EVERY, _FROM, _IPD, _BIG,
 *                                    _YAW, _SCALE, _DRAWLOG).
 *   RECOMP_XR_MULTIVIEW=1           two-layer world replay (default off; single-sample)
 *   RECOMP_XR_FOVEATION=1|2         native density map: 1 fixed, 2 gaze-aware multiview
 *                                    (default off; fixed fallback without valid gaze)
 *   RECOMP_XR_FOVEATION_TEST_GAZE=yaw,pitch  synthetic offset diagnostic, degrees
 *   RECOMP_XR_TRACE_SPOIL=1          log the first 12 world-frame spoil causes.
 */
#include "nv2a_vk.h"
#include "nv2a_vk_hand.h"
#include "nv2a_vk_hand_math.h"
#include "../nv2a_gl/gl_psh.h"
#include "../nv2a_gl/gl_vsh.h"
#include "../kernel/nv2a_backend.h"

#if defined(__SWITCH__)
#include <switch.h>
#define VK_USE_PLATFORM_VI_NN 1
#endif
#include <vulkan/vulkan.h>
#include "nv2a_vk_fdm_compat.h"
#include "nv2a_vk_foveation_math.h"
#if !defined(__SWITCH__)
#include <SDL.h>
#include <SDL_vulkan.h>
#endif
#include <glslang/Include/glslang_c_interface.h>
#include <glslang/Public/resource_limits_c.h>
#if defined(NV2A_VK_XR)
#include "nv2a_vk_xr.h"
#else
/* Built without OpenXR: the headset is never there. */
#define NVKXR_SLOTS 3
typedef struct { float pos[3], quat[4], tan[4], gaze[2]; int gaze_mode; } nvkxr_eye;
static int nvkxr_wanted(void) { return 0; }
static int nvkxr_presenting(void) { return 0; }
static int nvkxr_back_slot(void) { return -1; }
static int nvkxr_eyes(int k, nvkxr_eye e[2], float *s) { (void)k; (void)e; (void)s; return 0; }
static void nvkxr_eye_size(uint32_t *w, uint32_t *h) { *w = *h = 1024; }
static int nvkxr_hud_panel(void) { return 0; }
static int nvkxr_hand_render_ray(Nv2aHandRay *ray) { (void)ray;return 0; }
static void nvkxr_publish(int k, int st, VkImage f, uint32_t fw, uint32_t fh, const VkImage *e,
                          uint32_t ew, uint32_t eh, VkImage hud, uint32_t hw, uint32_t hh)
{ (void)k; (void)st; (void)f; (void)fw; (void)fh; (void)e; (void)ew; (void)eh; (void)hud; (void)hw; (void)hh; }
#endif

/* The optional title bridge owns no XR handles and is safe in flat builds. */
int nv2a_vk_hand_sample(Nv2aHandSample *sample)
{
#if defined(NV2A_VK_XR)
    return nvkxr_hand_sample(sample);
#else
    (void)sample;
    return 0;
#endif
}

int nv2a_vk_hand_epoch_begin(Nv2aHandSample *sample)
{
#if defined(NV2A_VK_XR)
    return nvkxr_hand_epoch_begin(sample);
#else
    (void)sample;
    return 0;
#endif
}
void nv2a_vk_hand_epoch_tag(uint32_t address)
{
#if defined(NV2A_VK_XR)
    nvkxr_hand_epoch_tag(address);
#else
    (void)address;
#endif
}
void nv2a_vk_hand_epoch_tag_ray(uint32_t address, const Nv2aHandRay *ray)
{
#if defined(NV2A_VK_XR)
    nvkxr_hand_epoch_tag_ray(address,ray);
#else
    (void)address;(void)ray;
#endif
}
int nv2a_vk_hand_epoch_prepare_ray(const Nv2aHandRay *ray)
{
#if defined(NV2A_VK_XR)
    return nvkxr_hand_epoch_prepare_ray(ray);
#else
    (void)ray;return 0;
#endif
}

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#if !defined(__SWITCH__)
#include <fcntl.h>
#include <unistd.h>
#endif

extern ptrdiff_t xbox_GetMemoryOffset(void);

#define LOGE(...) fprintf(stderr, "  [VK] " __VA_ARGS__)

static int s_state;            /* 0 untried, 1 ready, -1 failed */
static int s_trace;
/* RECOMP_VK_TRACE=<n>: name every step of the first n draws, clears and
 * flips (a crash inside the driver then ends the log at the step). */
static int s_vtrace;
#define VT(...) do { if (s_vtrace > 0) { fprintf(stderr, "  [VKT] " __VA_ARGS__); fflush(stderr); } } while (0)
static uint32_t s_frame;
/* RECOMP_TEX_CHANGES=1: log every cached texture whose guest bytes changed
 * (re-uploaded). Finds textures a title frees while still drawing them. */
static int s_tex_changes = -1;
static int s_drew_any;
static int fxaa_on(void);
static const uint32_t *s_regs;
static const Nv2aRawBatch *s_batch;

/* Hitch accounting, as in nv2a_gl. */
static uint32_t s_hz_progs, s_hz_texs, s_hz_draws;
static uint64_t s_hz_prog_ns, s_hz_tex_ns, s_hz_tex_bytes;
static uint64_t hz_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

/* ── Device ───────────────────────────────────────────────────────── */

static VkInstance       s_inst;
static VkPhysicalDevice s_pd;
static VkDevice         s_dev;
static VkQueue          s_queue;
/* The one queue's lock: the executor's submits and presents and, with a
 * headset (nv2a_vk_xr.c), the headset thread's. */
static pthread_mutex_t  s_queue_mutex = PTHREAD_MUTEX_INITIALIZER;
void nv2a_vk_queue_lock(void) { pthread_mutex_lock(&s_queue_mutex); }
void nv2a_vk_queue_unlock(void) { pthread_mutex_unlock(&s_queue_mutex); }
static uint32_t         s_qfam;
static VkPhysicalDeviceMemoryProperties s_memprops;
static VkDeviceSize     s_ubo_align = 256;
static uint32_t         s_ubo_range = 16384;
static VkFormat         s_depth_fmt = VK_FORMAT_D24_UNORM_S8_UINT;
static int              s_have_bc, s_have_depth_clamp;
/* Immutable renderer-owned map: the XR thread only receives finished eyes.
 * Non-subsampled attachments preserve the existing copies, resolves and FXAA. */
static int s_fdm_enabled, s_fdm_gaze_requested, s_fdm_offset_enabled;
static VkExtent2D s_fdm_offset_granularity;
static VkOffset2D s_fdm_offsets[2], s_pass_fdm_offsets[2];
static uint32_t s_pass_fdm_offset_count;
static PFN_vkCmdEndRendering2EXT p_end_rendering2;
static VkExtent2D s_fdm_texel;
typedef struct {
    VkImage image;
    VkImageView view;
    VkDeviceMemory mem;
    uint32_t width, height;
    float center[2][2];
    int attempted;
} FdmMap;
static FdmMap s_fdm[4]; /* left, right, paired fixed, paired tracked */
static VkImageView s_fdm_view;           /* current replay's immutable map */
static int s_st_fdm_active;
static int s_mv_enabled;
static uint32_t s_st_view_mask;

static PFN_vkCmdPushDescriptorSetKHR  p_push_desc;
static PFN_vkCmdSetVertexInputEXT     p_vertex_input;
static PFN_vkCmdBeginRendering        p_begin_rendering;
static PFN_vkCmdEndRendering          p_end_rendering;
static PFN_vkCmdSetCullMode           p_cull_mode;
static PFN_vkCmdSetFrontFace          p_front_face;
static PFN_vkCmdSetPrimitiveTopology  p_topology;
static PFN_vkCmdSetDepthTestEnable    p_depth_test;
static PFN_vkCmdSetDepthWriteEnable   p_depth_write;
static PFN_vkCmdSetDepthCompareOp     p_depth_op;
static PFN_vkCmdSetStencilTestEnable  p_stencil_test;
static PFN_vkCmdSetStencilOp          p_stencil_op;

/* Presentation. */
static VkSurfaceKHR   s_surface;
static VkSwapchainKHR s_swapchain;
static VkFormat       s_sc_format;
static VkExtent2D     s_sc_extent;
static uint32_t       s_sc_count;
static VkImage        s_sc_images[8];
static VkImageView    s_sc_views[8];
static int            s_headless;
#if !defined(__SWITCH__)
static SDL_Window    *s_win;
#endif

static uint32_t mem_type(uint32_t bits, VkMemoryPropertyFlags want)
{
    uint32_t i;
    for (i = 0; i < s_memprops.memoryTypeCount; i++)
        if ((bits & (1u << i)) && (s_memprops.memoryTypes[i].propertyFlags & want) == want)
            return i;
    return UINT32_MAX;
}

static VkDeviceMemory alloc_mem(VkMemoryRequirements rq, VkMemoryPropertyFlags want)
{
    VkMemoryAllocateInfo ai = { VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO };
    VkDeviceMemory m = VK_NULL_HANDLE;
    ai.allocationSize = rq.size;
    ai.memoryTypeIndex = mem_type(rq.memoryTypeBits, want);
    if (ai.memoryTypeIndex == UINT32_MAX && (want & VK_MEMORY_PROPERTY_HOST_CACHED_BIT))
        ai.memoryTypeIndex = mem_type(rq.memoryTypeBits, want & ~VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
    if (ai.memoryTypeIndex == UINT32_MAX)
        return VK_NULL_HANDLE;
    if (vkAllocateMemory(s_dev, &ai, NULL, &m) != VK_SUCCESS)
        return VK_NULL_HANDLE;
    return m;
}

/* ── Frames in flight ─────────────────────────────────────────────── */

#define VK_FRAMES 2
#define RING_BYTES (48u << 20)

typedef struct {
    VkImage image; VkImageView view; VkDeviceMemory mem; VkPipeline pipe;
} Garbage;

typedef struct {
    VkCommandPool   pool;
    VkCommandBuffer cb;
    VkFence         fence;
    VkSemaphore     acquired, rendered;
    VkBuffer        ring;
    VkDeviceMemory  ring_mem;
    uint8_t        *ring_ptr;
    VkDeviceSize    ring_off;
    int             submitted;
    Garbage        *garbage;
    uint32_t        ngarbage, garbage_cap;
    VkQueryPool     tq;                 /* RECOMP_XR: frame and replay clock spans */
    int             tq_multiview;       /* queries 1..3: paired scene, then composition */
    int             tq_used;            /* 1: frame start written, 2: eyes too */
    int             tq_split_used;      /* q4/q5 and q1: complete guest/flat/HUD spans */
} Frame;
static float    s_ts_period;            /* ns per timestamp tick */
static uint32_t s_ts_bits;
static double   s_gpu_flat_ms, s_gpu_eye_ms[2];
static uint32_t s_gpu_n, s_gpu_mv_n;
static double s_gpu_mv_ms[3];
static uint32_t s_gpu_mv_split_n;
static double s_gpu_mv_split_ms[3];

static Frame  s_fr[VK_FRAMES];
static Frame *s_f;             /* the frame being recorded */
static uint32_t s_fi;
static VkCommandBuffer s_cb;   /* s_f->cb while recording */
static uint32_t s_cb_gen;      /* bumped at every vkBeginCommandBuffer */
static int s_dyn_valid;
static int s_pipe_foreign;      /* a pipeline not from pipe_get is bound */

static void garbage_add_pipe(VkPipeline pipe);
static void garbage_add(VkImage img, VkImageView view, VkDeviceMemory mem)
{
    Frame *f = s_f;
    if (f->ngarbage == f->garbage_cap) {
        f->garbage_cap = f->garbage_cap ? f->garbage_cap * 2 : 64;
        f->garbage = (Garbage *)realloc(f->garbage, f->garbage_cap * sizeof *f->garbage);
    }
    f->garbage[f->ngarbage].image = img;
    f->garbage[f->ngarbage].view = view;
    f->garbage[f->ngarbage].mem = mem;
    f->garbage[f->ngarbage].pipe = VK_NULL_HANDLE;
    f->ngarbage++;
}

static void garbage_add_pipe(VkPipeline pipe)
{
    garbage_add(VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE);
    s_f->garbage[s_f->ngarbage - 1].pipe = pipe;
}

static void garbage_free(Frame *f)
{
    uint32_t i;
    for (i = 0; i < f->ngarbage; i++) {
        if (f->garbage[i].view) vkDestroyImageView(s_dev, f->garbage[i].view, NULL);
        if (f->garbage[i].image) vkDestroyImage(s_dev, f->garbage[i].image, NULL);
        if (f->garbage[i].mem) vkFreeMemory(s_dev, f->garbage[i].mem, NULL);
        if (f->garbage[i].pipe) vkDestroyPipeline(s_dev, f->garbage[i].pipe, NULL);
    }
    f->ngarbage = 0;
}

/* RECOMP_LAT_TRACE: the frame slot whose GPU completion is awaited, -1 none.
 * Polled at flips and draws (a fence query), so "GPU done" is late by at
 * most one draw. */
static int s_lat_slot = -1;

static void lat_poll(void)
{
    if (s_lat_slot >= 0 && vkGetFenceStatus(s_dev, s_fr[s_lat_slot].fence) == VK_SUCCESS) {
        recomp_lat_gpu_done();
        s_lat_slot = -1;
    }
}

static void frame_begin(void)
{
    VkCommandBufferBeginInfo bi = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
    s_f = &s_fr[s_fi];
    if (s_f->submitted) {
        vkWaitForFences(s_dev, 1, &s_f->fence, VK_TRUE, UINT64_MAX);
        if (s_lat_slot == (int)s_fi) {
            recomp_lat_gpu_done();
            s_lat_slot = -1;
        }
        vkResetFences(s_dev, 1, &s_f->fence);
        s_f->submitted = 0;
    }
    garbage_free(s_f);
    s_f->ring_off = 0;
    if (s_f->tq && s_f->tq_used == 2) {
        uint64_t t[6];
        if (vkGetQueryPoolResults(s_dev, s_f->tq, 0, 6, sizeof t, t, 8, VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
            if (s_f->tq_multiview) {
                s_gpu_mv_ms[0] += (double)(t[1] - t[0]) * s_ts_period / 1e6;
                s_gpu_mv_ms[1] += (double)(t[2] - t[1]) * s_ts_period / 1e6;
                s_gpu_mv_ms[2] += (double)(t[3] - t[2]) * s_ts_period / 1e6;
                s_gpu_mv_n++;
                if (s_f->tq_split_used) {
                    s_gpu_mv_split_ms[0] += (double)(t[4] - t[0]) * s_ts_period / 1e6;
                    s_gpu_mv_split_ms[1] += (double)(t[5] - t[4]) * s_ts_period / 1e6;
                    s_gpu_mv_split_ms[2] += (double)(t[1] - t[5]) * s_ts_period / 1e6;
                    s_gpu_mv_split_n++;
                }
            } else {
                s_gpu_flat_ms += (double)(t[1] - t[0]) * s_ts_period / 1e6;
                s_gpu_eye_ms[0] += (double)(t[2] - t[1]) * s_ts_period / 1e6;
                s_gpu_eye_ms[1] += (double)(t[3] - t[2]) * s_ts_period / 1e6;
                s_gpu_n++;
            }
        }
    }
    vkResetCommandPool(s_dev, s_f->pool, 0);
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(s_f->cb, &bi);
    s_cb = s_f->cb;
    s_cb_gen++;
    s_dyn_valid = 0;
    s_f->tq_used = 0;
    s_f->tq_multiview = 0;
    s_f->tq_split_used = 0;
    if (s_f->tq) {
        vkCmdResetQueryPool(s_cb, s_f->tq, 0, 6);
        vkCmdWriteTimestamp(s_cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, s_f->tq, 0);
        s_f->tq_used = 1;
    }
}

enum { ST_FLUSH_RING_FULL, ST_FLUSH_SEMAPHORE_SYNC, ST_FLUSH_READBACK, ST_FLUSH_KINDS };

/* Space in this frame's ring: returns the offset, *ptr the mapping. */
static int flush_frame_wait(unsigned reason);
static VkDeviceSize ring_alloc(VkDeviceSize size, VkDeviceSize align, void **ptr)
{
    VkDeviceSize at = (s_f->ring_off + align - 1) & ~(align - 1);
    if (at + size > RING_BYTES) {
        /* A frame larger than the ring: finish what is recorded, wait for
         * it, and start over in the same ring. Slow, but only in extremes. */
        static int warned;
        if (!warned++)
            LOGE("frame ring (%u MB) full: flushing mid-frame\n", RING_BYTES >> 20);
        if (!flush_frame_wait(ST_FLUSH_RING_FULL)) {
            *ptr = NULL;
            return 0;
        }
        at = 0;
        if (size > RING_BYTES) {
            *ptr = NULL;
            return 0;
        }
    }
    s_f->ring_off = at + size;
    *ptr = s_f->ring_ptr + at;
    return at;
}

/* ── Rendering passes and barriers ────────────────────────────────── */

/* w, h are the surface in the title's pixels (anti-aliasing included) --
 * what the shaders, clip rectangles and texture lookups work in. pw, ph are
 * the image: w, h times the render scale. */
typedef struct {
    uint32_t va, w, h, pw, ph;
    VkImage image; VkImageView view; VkDeviceMemory mem;
    uint32_t used;
    uint32_t aa_sx, aa_sy;
    int dirty;                 /* written since the last barrier */
    uint32_t gen;              /* bumped by every draw and clear into it */
    uint32_t ident;            /* this image's identity (new image, new ident) */
} VkSurf;

typedef struct {
    uint32_t va, pw, ph;
    VkImage image; VkImageView view; VkDeviceMemory mem;
    uint32_t used;
    uint32_t ident;
} VkDepthBuf;

/* The stereo recorder (see "Stereo probe" below): on for RECOMP_STEREO_PROBE=1
 * (s_st_probe: offscreen checks) and for the headset (RECOMP_XR=1, once the
 * runtime is there); 0 off. Decided after nvkxr_prepare (ready()). */
static int s_st_on = -1, s_st_probe;
static int st_on(void)
{
    if (s_st_on < 0) {
        const char *e = getenv("RECOMP_STEREO_PROBE");
        s_st_probe = e && *e == '1';
        s_st_on = s_st_probe || nvkxr_wanted();
    }
    return s_st_on;
}
static uint32_t s_ident_seq;            /* VkSurf / VkDepthBuf identities */
static uint32_t s_flush_seq;            /* flushes that invalidate recorded ring data */
static uint32_t s_flush_count[ST_FLUSH_KINDS];
static void pend_flush(void);

#define VK_MAX_SURF 32
#define VK_MAX_DEPTH 16

/* RECOMP_GL_SCALE, as in nv2a_gl: only the pixels behind a surface grow, so
 * the viewport, clear rectangles, read-backs and the present blit scale and
 * nothing else does. Capped per surface by the device's image limits.
 * Horizontal: s_scale times s_xratio, 1 unless RECOMP_GL_SCALE_X sets the
 * horizontal scale outright (a game option's rescale keeps the ratio).
 * s_square: widescreen shows the title's 640x480 at 16:9, so surfaces
 * without horizontal AA get 4/3 more columns -- square pixels (races: 1.5x
 * -> 1280x720); surfaces with horizontal AA get 4/3 divided by it (the
 * front end's 1280x480, aa 2x1: 1280x720 at 1.5x, not 1920x720 -- the
 * title's horizontal supersampling is dropped).
 * RECOMP_VK_SQUARE=0 off; RECOMP_GL_SCALE_X overrides it. */
static double   s_scale = 1.0, s_scale_x = 1.0, s_xratio = 1.0;
static int      s_square, s_square_env;

/* Picture options set at run time (NFSU2: Options -> Video), read by the
 * renderer: FXAA on/off (at every present), anisotropic level 1..16 (per
 * sampler key, capped by RECOMP_VK_ANISO and the device) and square pixels
 * on/off (at the next flip, like nv2a_vk_scale_pct). The env switches
 * (RECOMP_VK_FXAA=0, RECOMP_VK_SQUARE=0, ...) still force them off. */
volatile int nv2a_vk_fxaa = 1;
volatile int nv2a_vk_aniso = 16;
volatile int nv2a_vk_square = 1;
static uint32_t s_max_size = 4096;

/* Render scale asked for at run time, in percent (a game option: NFSU2's
 * Options -> Video); 0 = none, keep RECOMP_GL_SCALE. Applied at the next
 * flip (rescale_surfaces). */
volatile int nv2a_vk_scale_pct;

/* The stored size of a w x h surface at the current scale, capped per axis
 * by the device's image limits. */
static void stored_size(uint32_t w, uint32_t h, uint32_t aa_sx, uint32_t *pw, uint32_t *ph)
{
    double kx = s_scale_x * (s_square ? 4.0 / 3.0 / (aa_sx > 1 ? aa_sx : 1) : 1.0), ky = s_scale;
    if (w * kx > (double)s_max_size)
        kx = (double)s_max_size / w;
    if (h * ky > (double)s_max_size)
        ky = (double)s_max_size / h;
    *pw = (uint32_t)(w * kx + 0.5); *ph = (uint32_t)(h * ky + 0.5);
    if (!*pw) *pw = 1;
    if (!*ph) *ph = 1;
}

/* v title pixels of a surface l wide, in the p stored pixels behind it. */
static uint32_t to_stored(uint32_t v, uint32_t p, uint32_t l)
{
    return (uint32_t)(((uint64_t)v * p + l / 2) / l);
}
static VkSurf     s_surf[VK_MAX_SURF];
static VkDepthBuf s_depth[VK_MAX_DEPTH];
static VkSurf    *s_last;

static int         s_in_render;
static VkSurf     *s_rt;
static VkDepthBuf *s_rt_depth;

static void barrier_all(void)
{
    VkMemoryBarrier mb = { VK_STRUCTURE_TYPE_MEMORY_BARRIER };
    int i;
    mb.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT;
    mb.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
    vkCmdPipelineBarrier(s_cb, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                         VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 1, &mb, 0, NULL, 0, NULL);
    for (i = 0; i < VK_MAX_SURF; i++)
        s_surf[i].dirty = 0;
}

static void end_rendering(void)
{
    if (s_in_render) {
        if (s_pass_fdm_offset_count) {
            VkRenderPassFragmentDensityMapOffsetEndInfoEXT offsets =
                { VK_STRUCTURE_TYPE_RENDER_PASS_FRAGMENT_DENSITY_MAP_OFFSET_END_INFO_EXT };
            VkRenderingEndInfoEXT end = { VK_STRUCTURE_TYPE_RENDERING_END_INFO_EXT };
            offsets.fragmentDensityOffsetCount = s_pass_fdm_offset_count;
            offsets.pFragmentDensityOffsets = s_pass_fdm_offsets;
            end.pNext = &offsets;
            p_end_rendering2(s_cb, &end);
        } else {
            p_end_rendering(s_cb);
        }
        s_pass_fdm_offset_count = 0;
        s_in_render = 0;
    }
}

static VkRect2D s_sc_cur;               /* scissor set in this pass */

static void set_viewport(uint32_t pw, uint32_t ph)
{
    VkViewport vp = { 0, 0, (float)pw, (float)ph, 0.0f, 1.0f };
    VkRect2D sc = { { 0, 0 }, { pw, ph } };
    vkCmdSetViewport(s_cb, 0, 1, &vp);
    vkCmdSetScissor(s_cb, 0, 1, &sc);
    s_sc_cur = sc;
}

/* SET_SURFACE_CLIP as the scissor, in s's stored pixels. NFSU2's split
 * screen draws each player's world with the clip set to that player's
 * half; the vertex programs place it there but do not stop at the edge.
 * Same as nv2a_gl.c (and xemu). Call inside the pass (begin_rendering
 * resets it to the whole surface). */
static void set_surface_scissor(const uint32_t *r, const VkSurf *s)
{
    uint32_t x0 = (r[0x200 / 4] & 0xFFFF) * s->aa_sx, x1 = x0 + (r[0x200 / 4] >> 16) * s->aa_sx;
    uint32_t y0 = (r[0x204 / 4] & 0xFFFF) * s->aa_sy, y1 = y0 + (r[0x204 / 4] >> 16) * s->aa_sy;
    VkRect2D sc = { { 0, 0 }, { s->pw, s->ph } };

    if (x1 > s->w) x1 = s->w;
    if (y1 > s->h) y1 = s->h;
    if (x1 > x0 && y1 > y0) {
        sc.offset.x = (int32_t)to_stored(x0, s->pw, s->w);
        sc.offset.y = (int32_t)to_stored(y0, s->ph, s->h);
        sc.extent.width = to_stored(x1, s->pw, s->w) - (uint32_t)sc.offset.x;
        sc.extent.height = to_stored(y1, s->ph, s->h) - (uint32_t)sc.offset.y;
    }
    if (memcmp(&sc, &s_sc_cur, sizeof sc)) {
        vkCmdSetScissor(s_cb, 0, 1, &sc);
        s_sc_cur = sc;
    }
}

static void begin_rendering(VkSurf *s, VkDepthBuf *d)
{
    VkRenderingAttachmentInfo ca = { VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO };
    VkRenderingAttachmentInfo da = { VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO };
    VkRenderingInfo ri = { VK_STRUCTURE_TYPE_RENDERING_INFO };

    if (s_in_render && s_rt == s && s_rt_depth == d)
        return;
    end_rendering();
    barrier_all();
    ca.imageView = s->view;
    ca.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    ca.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    ca.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    ri.renderArea.extent.width = s->pw;
    ri.renderArea.extent.height = s->ph;
    if (d) {
        if (d->pw < ri.renderArea.extent.width) ri.renderArea.extent.width = d->pw;
        if (d->ph < ri.renderArea.extent.height) ri.renderArea.extent.height = d->ph;
    }
    ri.layerCount = 1;
    ri.colorAttachmentCount = 1;
    ri.pColorAttachments = &ca;
    if (d) {
        da.imageView = d->view;
        da.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
        da.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        da.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        ri.pDepthAttachment = &da;
        ri.pStencilAttachment = &da;
    }
    p_begin_rendering(s_cb, &ri);
    s_in_render = 1;
    s_rt = s;
    s_rt_depth = d;
    set_viewport(s->pw, s->ph);
}

/* An image in GENERAL layout, from UNDEFINED; recorded outside rendering. */
static void image_to_general(VkImage img, VkImageAspectFlags aspect)
{
    VkImageMemoryBarrier b = { VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
    end_rendering();
    b.srcAccessMask = 0;
    b.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
    b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    b.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = img;
    b.subresourceRange.aspectMask = aspect;
    b.subresourceRange.levelCount = VK_REMAINING_MIP_LEVELS;
    b.subresourceRange.layerCount = VK_REMAINING_ARRAY_LAYERS;
    vkCmdPipelineBarrier(s_cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0, NULL, 0, NULL, 1, &b);
}

/* layers: 1 = a 2D image, 6 = a cube map (cube view); levels: mip levels. */
static int make_image_ml_flags(uint32_t w, uint32_t h, uint32_t layers, uint32_t levels, VkFormat fmt,
                               VkImageUsageFlags usage, VkImageAspectFlags aspect, VkImageCreateFlags flags,
                               VkImage *img, VkImageView *view, VkDeviceMemory *mem)
{
    VkImageCreateInfo ci = { VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO };
    VkImageViewCreateInfo vi = { VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
    VkMemoryRequirements rq;

    ci.imageType = VK_IMAGE_TYPE_2D;
    ci.format = fmt;
    ci.extent.width = w;
    ci.extent.height = h;
    ci.extent.depth = 1;
    ci.mipLevels = levels;
    ci.arrayLayers = layers;
    ci.flags = flags;
    if (layers == 6)
        ci.flags |= VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT;
    ci.samples = VK_SAMPLE_COUNT_1_BIT;
    ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.usage = usage;
    ci.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (vkCreateImage(s_dev, &ci, NULL, img) != VK_SUCCESS)
        return 0;
    vkGetImageMemoryRequirements(s_dev, *img, &rq);
    *mem = alloc_mem(rq, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (!*mem || vkBindImageMemory(s_dev, *img, *mem, 0) != VK_SUCCESS) {
        vkDestroyImage(s_dev, *img, NULL);
        if (*mem) vkFreeMemory(s_dev, *mem, NULL);
        *img = VK_NULL_HANDLE; *mem = VK_NULL_HANDLE;
        return 0;
    }
    vi.image = *img;
    vi.viewType = layers == 6 ? VK_IMAGE_VIEW_TYPE_CUBE
                : layers > 1 ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
    vi.format = fmt;
    vi.subresourceRange.aspectMask = aspect & ~VK_IMAGE_ASPECT_STENCIL_BIT;
    vi.subresourceRange.levelCount = levels;
    vi.subresourceRange.layerCount = layers;
    if (aspect & VK_IMAGE_ASPECT_DEPTH_BIT)
        vi.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT;
    if (vkCreateImageView(s_dev, &vi, NULL, view) != VK_SUCCESS) {
        vkDestroyImage(s_dev, *img, NULL);
        vkFreeMemory(s_dev, *mem, NULL);
        *img = VK_NULL_HANDLE; *mem = VK_NULL_HANDLE;
        return 0;
    }
    image_to_general(*img, aspect);
    return 1;
}

static int make_image_ml(uint32_t w, uint32_t h, uint32_t layers, uint32_t levels, VkFormat fmt,
                         VkImageUsageFlags usage, VkImageAspectFlags aspect,
                         VkImage *img, VkImageView *view, VkDeviceMemory *mem)
{
    return make_image_ml_flags(w, h, layers, levels, fmt, usage, aspect, 0, img, view, mem);
}

static int make_image_n(uint32_t w, uint32_t h, uint32_t layers, VkFormat fmt,
                        VkImageUsageFlags usage, VkImageAspectFlags aspect,
                        VkImage *img, VkImageView *view, VkDeviceMemory *mem)
{
    return make_image_ml(w, h, layers, 1, fmt, usage, aspect, img, view, mem);
}

static int make_image(uint32_t w, uint32_t h, VkFormat fmt, VkImageUsageFlags usage,
                      VkImageAspectFlags aspect, VkImage *img, VkImageView *view,
                      VkDeviceMemory *mem)
{
    return make_image_n(w, h, 1, fmt, usage, aspect, img, view, mem);
}

/* ── Surfaces ─────────────────────────────────────────────────────── */

static VkSurf *surf_find(uint32_t va)
{
    int i;
    for (i = 0; i < VK_MAX_SURF; i++)
        if (s_surf[i].image && s_surf[i].va == va)
            return &s_surf[i];
    return NULL;
}

static void clear_image_color(VkImage img, float r, float g, float b, float a)
{
    VkClearColorValue c = { { r, g, b, a } };
    VkImageSubresourceRange rg = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0,
                                   VK_REMAINING_ARRAY_LAYERS };
    end_rendering();
    vkCmdClearColorImage(s_cb, img, VK_IMAGE_LAYOUT_GENERAL, &c, 1, &rg);
}

static VkSurf *surf_get(uint32_t va, uint32_t w, uint32_t h, uint32_t aa_sx, uint32_t aa_sy)
{
    VkSurf *s = surf_find(va), *victim = NULL;
    int i;

    /* h is the surface clip, not the allocation (NFSU2's split screen clips
     * the back buffer to each player's half): keep the surface while the
     * clip fits, grow it when it does not. Same as nv2a_gl.c. */
    if (s && s->w == w && s->h >= h) {
        s->used = s_frame;
        return s;
    }
    if (s && s->w == w && s->h > h)
        h = s->h;
    if (!s) {
        for (i = 0; i < VK_MAX_SURF; i++) {
            if (!s_surf[i].image) { victim = &s_surf[i]; break; }
            if (!victim || s_surf[i].used < victim->used) victim = &s_surf[i];
        }
        s = victim;
    }
    if (s->image) {
        if (s_rt == s) end_rendering(), s_rt = NULL;
        if (s_last == s) s_last = NULL;
        garbage_add(s->image, s->view, s->mem);
    }
    memset(s, 0, sizeof *s);
    s->va = va; s->w = w; s->h = h; s->used = s_frame;
    s->ident = ++s_ident_seq;
    s->aa_sx = aa_sx; s->aa_sy = aa_sy;
    stored_size(w, h, aa_sx, &s->pw, &s->ph);
    if (!make_image(s->pw, s->ph, VK_FORMAT_B8G8R8A8_UNORM,
                    VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                    VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                    VK_IMAGE_ASPECT_COLOR_BIT, &s->image, &s->view, &s->mem)) {
        LOGE("surface 0x%08X %ux%u: image creation failed\n", va, w, h);
        memset(s, 0, sizeof *s);
        return NULL;
    }
    clear_image_color(s->image, 0, 0, 0, 1);
    if (s_trace)
        LOGE("surface 0x%08X %ux%u (aa %ux%u, stored %ux%u)\n", va, w, h, aa_sx, aa_sy,
             s->pw, s->ph);
    return s;
}

/* A new render scale (nv2a_vk_scale_pct), at a flip, outside rendering:
 * every surface is rebuilt at its new stored size with its pixels scaled
 * over -- render targets the title keeps across frames (glow accumulators,
 * reflection faces, the frame being presented) do not go black -- and the
 * depth buffers are dropped; depth_get makes new ones on the next draw. */
static void rescale_surfaces(double k)
{
    int i, copied = 0;

    s_scale = k;
    s_scale_x = k * s_xratio;
    fprintf(stderr, "  [VK] rendering at %g x %g%s\n", s_scale_x, k,
            s_square ? ", square pixels" : "");
    for (i = 0; i < VK_MAX_SURF; i++) {
        VkSurf *s = &s_surf[i];
        VkImage img; VkImageView view; VkDeviceMemory mem;
        VkImageBlit bl;
        uint32_t pw, ph;
        if (!s->image)
            continue;
        stored_size(s->w, s->h, s->aa_sx, &pw, &ph);
        if (pw == s->pw && ph == s->ph)
            continue;
        if (!make_image(pw, ph, VK_FORMAT_B8G8R8A8_UNORM,
                        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                        VK_IMAGE_ASPECT_COLOR_BIT, &img, &view, &mem)) {
            LOGE("surface 0x%08X %ux%u: image creation failed\n", s->va, pw, ph);
            continue;
        }
        if (!copied) {
            barrier_all();
            copied = 1;
        }
        memset(&bl, 0, sizeof bl);
        bl.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        bl.srcSubresource.layerCount = 1;
        bl.srcOffsets[1].x = (int32_t)s->pw;
        bl.srcOffsets[1].y = (int32_t)s->ph;
        bl.srcOffsets[1].z = 1;
        bl.dstSubresource = bl.srcSubresource;
        bl.dstOffsets[1].x = (int32_t)pw;
        bl.dstOffsets[1].y = (int32_t)ph;
        bl.dstOffsets[1].z = 1;
        vkCmdBlitImage(s_cb, s->image, VK_IMAGE_LAYOUT_GENERAL, img,
                       VK_IMAGE_LAYOUT_GENERAL, 1, &bl, VK_FILTER_LINEAR);
        garbage_add(s->image, s->view, s->mem);
        s->image = img; s->view = view; s->mem = mem;
        s->pw = pw; s->ph = ph;
        s->gen++;                       /* cube maps built from it refill */
        s->ident = ++s_ident_seq;
    }
    for (i = 0; i < VK_MAX_DEPTH; i++)
        if (s_depth[i].image) {
            garbage_add(s_depth[i].image, s_depth[i].view, s_depth[i].mem);
            memset(&s_depth[i], 0, sizeof s_depth[i]);
        }
    if (copied)
        barrier_all();
}

static VkDepthBuf *depth_get(uint32_t va, uint32_t pw, uint32_t ph)
{
    VkDepthBuf *d, *victim = NULL;
    int i;

    for (i = 0; i < VK_MAX_DEPTH; i++) {
        if (s_depth[i].image && s_depth[i].va == va && s_depth[i].pw == pw && s_depth[i].ph == ph) {
            s_depth[i].used = s_frame;
            return &s_depth[i];
        }
        if (!victim || (victim->image && (!s_depth[i].image || s_depth[i].used < victim->used)))
            victim = &s_depth[i];
    }
    d = victim;
    if (d->image) {
        if (s_rt_depth == d) end_rendering(), s_rt = NULL, s_rt_depth = NULL;
        garbage_add(d->image, d->view, d->mem);
    }
    memset(d, 0, sizeof *d);
    d->va = va; d->pw = pw; d->ph = ph; d->used = s_frame;
    d->ident = ++s_ident_seq;
    /* The stereo probe copies depth buffers (their state at frame start). */
    if (!make_image(pw, ph, s_depth_fmt, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                    VK_IMAGE_USAGE_TRANSFER_DST_BIT | (st_on() ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0),
                    VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT,
                    &d->image, &d->view, &d->mem)) {
        LOGE("depth 0x%08X %ux%u: image creation failed\n", va, pw, ph);
        memset(d, 0, sizeof *d);
        return NULL;
    }
    {
        VkClearDepthStencilValue z = { 1.0f, 0 };
        VkImageSubresourceRange rg = { VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, 0, 1, 0, 1 };
        vkCmdClearDepthStencilImage(s_cb, d->image, VK_IMAGE_LAYOUT_GENERAL, &z, 1, &rg);
    }
    if (s_trace)
        LOGE("depth 0x%08X %ux%u\n", va, pw, ph);
    return d;
}

/* The target of a draw or clear: surface (created on first use) and the
 * depth buffer of its zeta address. */
static VkSurf *target(const Nv2aSurface *sf, uint32_t zeta_va, VkDepthBuf **dout)
{
    uint32_t bpp = sf->bytes_per_pixel ? sf->bytes_per_pixel : 4;
    uint32_t w = sf->pitch ? sf->pitch / bpp : sf->width;
    uint32_t h = sf->clip_y + sf->height;   /* the clip need not start at 0 */
    VkSurf *s;

    *dout = NULL;
    if (w < sf->clip_x + sf->width) w = sf->clip_x + sf->width;
    if (!w || !h || !sf->color_va || w > 4096 || h > 4096)
        return NULL;
    if (s_trace) {
        static uint32_t last[6];
        uint32_t cur[6] = { sf->color_va, sf->pitch, sf->clip_x, sf->clip_y, sf->width, sf->height };
        if (memcmp(cur, last, sizeof cur)) {
            memcpy(last, cur, sizeof cur);
            LOGE("target 0x%08X pitch %u bpp %u clip %u,%u %ux%u -> %ux%u\n", sf->color_va,
                 sf->pitch, bpp, sf->clip_x, sf->clip_y, sf->width, sf->height, w, h);
        }
    }
    s = surf_get(sf->color_va, w, h, sf->aa_sx ? sf->aa_sx : 1, sf->aa_sy ? sf->aa_sy : 1);
    if (s && zeta_va)
        *dout = depth_get(zeta_va, s->pw, s->ph);
    if (s)
        s_last = s;
    return s;
}

/* ── Textures ─────────────────────────────────────────────────────── */

typedef struct {
    uint32_t va, color, w, h, pitch, hash, bytes;
    uint32_t face;              /* cube map: bytes per face; 0 = 2D */
    uint32_t levels;            /* mip levels in the image */
    VkImage image; VkImageView view; VkDeviceMemory mem;
    VkFormat fmt;
    uint32_t used, checked;
} VkTex;

/* RECOMP_VK_MIPS=0: level 0 only (the old look). RECOMP_VK_ANISO=<n>:
 * anisotropic filtering of mipmapped textures, 1 = off (default 16, capped
 * by the device). RECOMP_VK_LOD_BIAS: their mip bias. */
static int   s_mips = 1;
static float s_aniso = 16.0f, s_lod_bias = -0.25f;

#define VK_MAX_TEX 1024
#define TEX_BUCKETS 2048
static VkTex    s_tex[VK_MAX_TEX];
static uint16_t s_tex_head[TEX_BUCKETS], s_tex_next[VK_MAX_TEX];
static uint64_t s_tex_bytes;
static uint32_t s_palette_reg, s_palette_va;
static VkImage  s_dummy_img;
static VkImageView s_dummy_view;
static VkDeviceMemory s_dummy_mem;
/* A transparent black cube, for a cube map stage with nothing to sample. */
static VkImage  s_dummy_cube_img;
static VkImageView s_dummy_cube_view;
static VkDeviceMemory s_dummy_cube_mem;

uint64_t nv2a_gl_texture_bytes(void) { return s_tex_bytes; }
uint32_t nv2a_gl_frame_count(void) { return s_frame; }

static uint32_t tex_bucket(uint32_t va, uint32_t color, uint32_t w, uint32_t h)
{
    uint32_t k = va ^ (color << 24) ^ (w << 12) ^ (h << 4);
    k ^= k >> 15; k *= 0x2C1B3C6Du; k ^= k >> 12;
    return k & (TEX_BUCKETS - 1);
}
static void tex_index_add(VkTex *t)
{
    uint32_t b = tex_bucket(t->va, t->color, t->w, t->h);
    uint16_t i = (uint16_t)(t - s_tex);
    s_tex_next[i] = s_tex_head[b];
    s_tex_head[b] = (uint16_t)(i + 1);
}
static void tex_index_del(VkTex *t)
{
    uint16_t *at = &s_tex_head[tex_bucket(t->va, t->color, t->w, t->h)];
    uint16_t i = (uint16_t)(t - s_tex);
    while (*at) {
        if (*at == i + 1) { *at = s_tex_next[i]; return; }
        at = &s_tex_next[*at - 1];
    }
}

static int tex_size_from_format(uint32_t color)
{
    if (color >= 0x0C && color <= 0x0F)
        return 1;
    switch (color) {
    case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15:
    case 0x16: case 0x17: case 0x18: case 0x1B: case 0x1C: case 0x1D:
    case 0x1E: case 0x1F: case 0x20: case 0x24: case 0x25: case 0x26:
    case 0x2E: case 0x2F: case 0x30: case 0x31: case 0x34: case 0x35:
    case 0x36: case 0x37: case 0x40: case 0x41: case 0x43: case 0x44:
    case 0x45: case 0x46:
        return 0;
    default:
        return 1;
    }
}

static uint32_t bytes_hash(uint32_t va, uint32_t bytes)
{
    const uint8_t *mem = (const uint8_t *)xbox_GetMemoryOffset() + va;
    uint32_t h = 2166136261u ^ bytes, step, i;
    if (!bytes)
        return h;
    step = bytes / 256;
    if (step < 4) step = 4;
    step &= ~3u;
    for (i = 0; i + 4 <= bytes; i += step) {
        uint32_t w;
        memcpy(&w, mem + i, 4);
        h = (h ^ w) * 16777619u;
    }
    memcpy(&i, mem + bytes - 4, 4);
    return (h ^ i) * 16777619u;
}

/* Every byte, for linear images. A sampled hash steps bytes/256, which for a
 * power-of-two pitch is a whole number of rows: every sample lands in the same
 * column. Carbon's EA logo movie (512x256 A8R8G8B8, pitch 2048, a ring of
 * three) is black down that column, so its frames were never re-uploaded and
 * the logo cycled through the first three. Linear images are few (movies,
 * CPU-written pictures), so reading all of them once a frame is cheap. */
static uint32_t bytes_hash_full(uint32_t va, uint32_t bytes)
{
    const uint8_t *mem = (const uint8_t *)xbox_GetMemoryOffset() + va;
    uint64_t a = 14695981039346656037ull ^ bytes, b = 1099511628211ull, x, y;
    uint32_t i;

    for (i = 0; i + 16 <= bytes; i += 16) {
        memcpy(&x, mem + i, 8);
        memcpy(&y, mem + i + 8, 8);
        a = (a ^ x) * 1099511628211ull;
        b = (b ^ y) * 1099511628211ull;
    }
    for (; i < bytes; i++)
        a = (a ^ mem[i]) * 1099511628211ull;
    a ^= b * 31u;
    return (uint32_t)(a ^ (a >> 32));
}

static uint32_t tex_bytes(uint32_t color, uint32_t w, uint32_t h, uint32_t pitch)
{
    if (color == 0x0C) return ((w + 3) / 4) * ((h + 3) / 4) * 8;
    if (color == 0x0E || color == 0x0F) return ((w + 3) / 4) * ((h + 3) / 4) * 16;
    if (pitch) return pitch * h;
    return w * h * 4;
}

static uint32_t swizzle_index(uint32_t u, uint32_t v, uint32_t w, uint32_t h)
{
    uint32_t out = 0, bit = 0, mw = w - 1, mh = h - 1, m;
    for (m = 1; mw >= m || mh >= m; m <<= 1) {
        if (mw >= m) { if (u & m) out |= 1u << bit; bit++; }
        if (mh >= m) { if (v & m) out |= 1u << bit; bit++; }
    }
    return out;
}

/* The swizzle splits into an x part and a y part (their bits never share a
 * position), so a whole image needs two small tables instead of a bit loop
 * per texel: index(u, v) = s_swz_x[u] | s_swz_y[v]. */
static uint32_t s_swz_x[4096], s_swz_y[4096], s_swz_w, s_swz_h;

static void swizzle_tables(uint32_t w, uint32_t h)
{
    uint32_t i;
    if (w == s_swz_w && h == s_swz_h)
        return;
    for (i = 0; i < w; i++) s_swz_x[i] = swizzle_index(i, 0, w, h);
    for (i = 0; i < h; i++) s_swz_y[i] = swizzle_index(0, i, w, h);
    s_swz_w = w;
    s_swz_h = h;
}

static int decode_indexed(uint32_t va, uint32_t w, uint32_t h, uint32_t *out)
{
    const uint8_t *mem = (const uint8_t *)xbox_GetMemoryOffset();
    uint32_t entries = 256u >> ((s_palette_reg >> 2) & 3);
    const uint8_t *idx = mem + va;
    uint32_t x, y;
    uint32_t pal[256];
    if (!(s_palette_reg & ~0x3Fu))
        return 0;
    memcpy(pal, mem + s_palette_va, entries * 4);
    for (x = entries; x < 256; x++)
        pal[x] = pal[0];                     /* past the end reads entry 0 */
    swizzle_tables(w, h);
    for (y = 0; y < h; y++) {
        const uint8_t *row = idx + s_swz_y[y];
        uint32_t *o = out + (size_t)y * w;
        for (x = 0; x < w; x++)
            o[x] = pal[row[s_swz_x[x]]];
    }
    return 1;
}

static void tex_free(VkTex *t)
{
    garbage_add(t->image, t->view, t->mem);
    s_tex_bytes -= t->bytes;
    tex_index_del(t);
    memset(t, 0, sizeof *t);
}

static void tex_account(VkTex *t, uint32_t bytes)
{
    static uint64_t budget;
    s_hz_texs++;
    s_hz_tex_bytes += bytes;
    if (!budget) {
        const char *e = getenv("RECOMP_GL_TEX_MB");
        budget = (uint64_t)(e && atoi(e) > 0 ? atoi(e) : 256) << 20;
    }
    s_tex_bytes += (uint64_t)bytes - t->bytes;
    t->bytes = bytes;
    while (s_tex_bytes > budget) {
        VkTex *lru = NULL;
        uint32_t i;
        for (i = 0; i < VK_MAX_TEX; i++) {
            VkTex *c = &s_tex[i];
            if (c->image && c != t && c->used != s_frame && (!lru || c->used < lru->used))
                lru = c;
        }
        if (!lru)
            break;
        tex_free(lru);
    }
}

/* Copy the image's texels, already in the ring at `at` (row length
 * `row_texels`, 0 = tight), into mip level `level` of layer `layer`. */
static void tex_copy_from_ring(VkTex *t, VkDeviceSize at, uint32_t row_texels,
                               uint32_t layer, uint32_t level)
{
    VkBufferImageCopy rg;

    end_rendering();
    if (!level)
        barrier_all();
    memset(&rg, 0, sizeof rg);
    rg.bufferOffset = at;
    rg.bufferRowLength = row_texels;
    rg.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    rg.imageSubresource.mipLevel = level;
    rg.imageSubresource.baseArrayLayer = layer;
    rg.imageSubresource.layerCount = 1;
    rg.imageExtent.width = t->w >> level ? t->w >> level : 1;
    rg.imageExtent.height = t->h >> level ? t->h >> level : 1;
    rg.imageExtent.depth = 1;
    vkCmdCopyBufferToImage(s_cb, s_f->ring, t->image, VK_IMAGE_LAYOUT_GENERAL, 1, &rg);
}

/* Copy `bytes` at `src` (row length `row_texels`, 0 = tight) into the image. */
static void tex_upload(VkTex *t, const void *src, uint32_t bytes, uint32_t row_texels,
                       uint32_t layer, uint32_t level)
{
    void *dst;
    VkDeviceSize at = ring_alloc(bytes, 16, &dst);

    if (!dst)
        return;
    memcpy(dst, src, bytes);
    tex_copy_from_ring(t, at, row_texels, layer, level);
}

/* Mip levels 1.. of every layer from level 0, by GPU blits (decoded
 * textures: building them costs no CPU, unlike decoding the title's). */
static void gen_mips(VkImage img, uint32_t w, uint32_t h, uint32_t levels, uint32_t layers)
{
    VkMemoryBarrier mb = { VK_STRUCTURE_TYPE_MEMORY_BARRIER };
    uint32_t l;

    mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    mb.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
    for (l = 1; l < levels; l++) {
        VkImageBlit bl;
        vkCmdPipelineBarrier(s_cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                             0, 1, &mb, 0, NULL, 0, NULL);
        memset(&bl, 0, sizeof bl);
        bl.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        bl.srcSubresource.mipLevel = l - 1;
        bl.srcSubresource.layerCount = layers;
        bl.srcOffsets[1].x = (int32_t)w;
        bl.srcOffsets[1].y = (int32_t)h;
        bl.srcOffsets[1].z = 1;
        w = w > 1 ? w / 2 : 1;
        h = h > 1 ? h / 2 : 1;
        bl.dstSubresource = bl.srcSubresource;
        bl.dstSubresource.mipLevel = l;
        bl.dstOffsets[1].x = (int32_t)w;
        bl.dstOffsets[1].y = (int32_t)h;
        bl.dstOffsets[1].z = 1;
        vkCmdBlitImage(s_cb, img, VK_IMAGE_LAYOUT_GENERAL, img,
                       VK_IMAGE_LAYOUT_GENERAL, 1, &bl, VK_FILTER_LINEAR);
    }
}

static uint32_t full_levels(uint32_t w, uint32_t h)
{
    uint32_t n = 1;
    while ((w > h ? w : h) >> n) n++;
    return n;
}

/* Cube map faces follow each other, each with its mip chain, padded to 128
 * bytes (xemu's NV2A_CUBEMAP_FACE_ALIGNMENT); +X -X +Y -Y +Z -Z, the same
 * order and texel orientation as Vulkan's cube layers. */
static uint32_t cube_face_bytes(uint32_t color, uint32_t w, uint32_t h, uint32_t levels)
{
    uint32_t n = 0, l;

    if (!levels)
        levels = 1;
    for (l = 0; l < levels; l++) {
        n += tex_bytes(color, w, h, 0);
        w = w > 1 ? w / 2 : 1;
        h = h > 1 ? h / 2 : 1;
    }
    return (n + 127) & ~127u;
}

/* One 2D image (layer 0) or cube face from guest memory at va. */
static void tex_fill(VkTex *t, uint32_t va, uint32_t layer)
{
    const uint8_t *mem = (const uint8_t *)xbox_GetMemoryOffset();
    uint32_t color = t->color, w = t->w, h = t->h, pitch = t->pitch, *px;
    Nv2aTexture nt;
    VkDeviceSize at;
    void *map;

    if (t->fmt != VK_FORMAT_B8G8R8A8_UNORM) {
        /* DXT as it is, with the title's mip levels (they follow level 0). */
        uint32_t l, lw = w, lh = h;
        for (l = 0; l < t->levels; l++) {
            uint32_t n = tex_bytes(color, lw, lh, 0);
            tex_upload(t, mem + va, n, 0, layer, l);
            va += n;
            lw = lw > 1 ? lw / 2 : 1;
            lh = lh > 1 ? lh / 2 : 1;
        }
        return;
    }
    if (color == 0x12 && pitch && !(pitch & 3) && pitch / 4 >= w) {
        /* Linear A8R8G8B8 (movie frames): the bytes are B8G8R8A8 already. */
        tex_upload(t, mem + va, pitch * (h - 1) + w * 4, pitch / 4, layer, 0);
        return;
    }
    /* Everything else is decoded straight into the upload ring. */
    at = ring_alloc(w * h * 4, 16, &map);
    px = (uint32_t *)map;
    if (!px)
        return;
    if (color == 0x06 || color == 0x07) {
        const uint32_t *src = (const uint32_t *)(mem + va);
        uint32_t x, y, fill = color == 0x07 ? 0xFF000000u : 0;
        swizzle_tables(w, h);
        for (y = 0; y < h; y++) {
            const uint32_t *row = src + s_swz_y[y];
            uint32_t *out = px + (size_t)y * w;
            for (x = 0; x < w; x++)
                out[x] = row[s_swz_x[x]] | fill;
        }
    } else {
        int ok;
        memset(&nt, 0, sizeof nt);
        nt.offset = va; nt.width = w; nt.height = h; nt.pitch = pitch; nt.color = color;
        nt.addr_u = nt.addr_v = 1;
        ok = color == 0x0B ? decode_indexed(va, w, h, px)
                           : nv2a_backend_decode_texture(&nt, px);
        if (!ok) {
            uint32_t k;
            for (k = 0; k < w * h; k++)
                px[k] = 0xFFFF00FFu;
            if (s_trace)
                LOGE("texture 0x%08X format 0x%02X not decodable\n", va, color);
        }
    }
    tex_copy_from_ring(t, at, 0, layer, 0);
}

/* face: bytes per cube face (cube_face_bytes), 0 for a 2D texture;
 * levels: mip levels to sample (1 = none). */
static VkImageView tex_get(uint32_t va, uint32_t color, uint32_t w, uint32_t h, uint32_t pitch,
                           uint32_t face, uint32_t levels)
{
    VkTex *t = NULL, *victim = NULL;
    uint32_t i, hash;
    VkFormat fmt = VK_FORMAT_B8G8R8A8_UNORM;
    uint32_t layers = face ? 6 : 1, f, size;

    for (i = s_tex_head[tex_bucket(va, color, w, h)]; i; i = s_tex_next[i - 1]) {
        VkTex *c = &s_tex[i - 1];
        if (c->image && c->va == va && c->color == color && c->w == w && c->h == h
            && c->face == face) {
            t = c;
            break;
        }
    }
    if (t && t->checked == s_frame) {
        t->used = s_frame;
        return t->view;
    }
    hash = pitch ? bytes_hash_full(va, tex_bytes(color, w, h, pitch))
             : bytes_hash(va, face ? face * 6 : tex_bytes(color, w, h, pitch));
    if (color == 0x0B)
        hash ^= bytes_hash(s_palette_va, 1024) * 31u;
    if (t && t->hash == hash) {
        t->used = t->checked = s_frame;
        return t->view;
    }
    if (s_tex_changes < 0) {
        const char *e = getenv("RECOMP_TEX_CHANGES");
        s_tex_changes = e && atoi(e) > 0;
    }
    if (t && s_tex_changes)
        fprintf(stderr, "[tex] frame %u: %08X format %02X %ux%u changed\n",
                s_frame, va, color, w, h);
    if (s_have_bc && color == 0x0C) fmt = VK_FORMAT_BC1_RGBA_UNORM_BLOCK;
    if (s_have_bc && color == 0x0E) fmt = VK_FORMAT_BC2_UNORM_BLOCK;
    if (s_have_bc && color == 0x0F) fmt = VK_FORMAT_BC3_UNORM_BLOCK;
    if (t && (t->fmt != fmt || t->pitch != pitch || t->levels != levels)) {
        tex_free(t);
        t = NULL;
    }
    if (!t) {
        for (i = 0; i < VK_MAX_TEX; i++) {
            VkTex *c = &s_tex[i];
            if (!c->image) { if (!victim || victim->image) victim = c; }
            else if (!victim || (victim->image && c->used < victim->used)) victim = c;
        }
        t = victim;
        if (t->image)
            tex_free(t);
        t->va = va; t->color = color; t->w = w; t->h = h; t->pitch = pitch; t->fmt = fmt;
        t->face = face; t->levels = levels;
        VT("texture %08X fmt %02X %ux%u pitch %u%s\n", va, color, w, h, pitch,
           face ? " cube" : "");
        if (!make_image_ml(w, h, layers, levels, fmt,
                           VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                           VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                           VK_IMAGE_ASPECT_COLOR_BIT, &t->image, &t->view, &t->mem)) {
            memset(t, 0, sizeof *t);
            return face ? s_dummy_cube_view : s_dummy_view;
        }
        tex_index_add(t);
        if (s_trace)
            LOGE("texture 0x%08X format 0x%02X %ux%u pitch %u%s\n", va, color, w, h, pitch,
                 face ? " cube" : "");
    }
    t->hash = hash;
    t->used = t->checked = s_frame;

    for (f = 0; f < layers; f++)
        tex_fill(t, va + f * face, f);
    if (fmt == VK_FORMAT_B8G8R8A8_UNORM && levels > 1)
        gen_mips(t->image, w, h, levels, layers);
    size = fmt != VK_FORMAT_B8G8R8A8_UNORM ? tex_bytes(color, w, h, 0) : w * h * 4;
    if (levels > 1)
        size += size / 3;                   /* the mip chain */
    tex_account(t, size * layers);
    return t->view;
}

/* A cube map whose faces the title renders (race car reflections: six
 * 128x128 targets, one per face, every frame). The faces exist only as
 * surface images, so the cube is assembled from them on the GPU, again
 * whenever a face was drawn into since the last copy. */
typedef struct {
    uint32_t va, w, h, face, size, levels;
    VkImage image; VkImageView view; VkDeviceMemory mem;
    VkSurf  *src[6];
    uint32_t gen[6];
    uint32_t used;
} VkCube;
#define VK_MAX_CUBE 4
static VkCube s_cube[VK_MAX_CUBE];

static VkImageView cube_from_surfaces(uint32_t va, uint32_t w, uint32_t h, uint32_t face,
                                      VkSurf *faces[6])
{
    VkCube *c = NULL;
    uint32_t f, size = 0;
    int i, copied = 0;

    for (f = 0; f < 6; f++)
        if (faces[f] && to_stored(w, faces[f]->pw, faces[f]->w) > size)
            size = to_stored(w, faces[f]->pw, faces[f]->w);
    for (i = 0; i < VK_MAX_CUBE; i++)
        if (s_cube[i].image && s_cube[i].va == va && s_cube[i].w == w && s_cube[i].h == h
            && s_cube[i].face == face && s_cube[i].size == size) {
            c = &s_cube[i];
            break;
        }
    if (!c) {
        for (i = 0; i < VK_MAX_CUBE; i++)
            if (!c || !s_cube[i].image || (c->image && s_cube[i].used < c->used))
                c = &s_cube[i];
        if (c->image)
            garbage_add(c->image, c->view, c->mem);
        memset(c, 0, sizeof *c);
        /* Mipmapped (sampled trilinear, bind_stage): a reflection on a
         * curved or distant body no longer sparkles. */
        c->levels = s_mips ? full_levels(size, size) : 1;
        if (!make_image_ml(size, size, 6, c->levels, VK_FORMAT_B8G8R8A8_UNORM,
                           VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                           VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                           VK_IMAGE_ASPECT_COLOR_BIT, &c->image, &c->view, &c->mem)) {
            memset(c, 0, sizeof *c);
            return s_dummy_cube_view;
        }
        clear_image_color(c->image, 0, 0, 0, 0);
        c->va = va; c->w = w; c->h = h; c->face = face; c->size = size;
        if (s_trace)
            LOGE("cube 0x%08X %ux%u from surfaces (stored %u)\n", va, w, h, size);
    }
    c->used = s_frame;
    for (f = 0; f < 6; f++) {
        VkSurf *sf = faces[f];
        VkImageBlit bl;
        if (!sf || (c->src[f] == sf && c->gen[f] == sf->gen))
            continue;
        if (!copied) {
            end_rendering();
            barrier_all();
            copied = 1;
        }
        memset(&bl, 0, sizeof bl);
        bl.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        bl.srcSubresource.layerCount = 1;
        bl.srcOffsets[1].x = (int32_t)to_stored(w, sf->pw, sf->w);
        bl.srcOffsets[1].y = (int32_t)to_stored(h, sf->ph, sf->h);
        bl.srcOffsets[1].z = 1;
        bl.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        bl.dstSubresource.baseArrayLayer = f;
        bl.dstSubresource.layerCount = 1;
        bl.dstOffsets[1].x = (int32_t)size;
        bl.dstOffsets[1].y = (int32_t)size;
        bl.dstOffsets[1].z = 1;
        vkCmdBlitImage(s_cb, sf->image, VK_IMAGE_LAYOUT_GENERAL, c->image,
                       VK_IMAGE_LAYOUT_GENERAL, 1, &bl, VK_FILTER_LINEAR);
        c->src[f] = sf;
        c->gen[f] = sf->gen;
    }
    if (copied) {
        if (c->levels > 1)
            gen_mips(c->image, size, size, c->levels, 6);
        barrier_all();
    }
    return c->view;
}

/* The copy of a render target a draw into it samples (see vk_draw); one
 * scratch image the size of that surface (sampled with its coordinates),
 * refreshed once per surface write. */
static VkImage s_snap_img;
static VkImageView s_snap_view;
static VkDeviceMemory s_snap_mem;
static uint32_t s_snap_w, s_snap_h, s_snap_va, s_snap_gen, s_snap_cb = ~0u;

static VkImageView self_snapshot(VkSurf *sf)
{
    VkImageCopy cp;
    if (sf->pw != s_snap_w || sf->ph != s_snap_h) {
        uint32_t w = sf->pw, h = sf->ph;
        VkImage img; VkImageView view; VkDeviceMemory mem;
        if (!make_image(w, h, VK_FORMAT_B8G8R8A8_UNORM,
                        VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                        VK_IMAGE_ASPECT_COLOR_BIT, &img, &view, &mem))
            return sf->view;
        if (s_snap_img)
            garbage_add(s_snap_img, s_snap_view, s_snap_mem);
        s_snap_img = img; s_snap_view = view; s_snap_mem = mem;
        s_snap_w = w; s_snap_h = h;
        s_snap_va = 0;
    }
    if (s_snap_va == sf->va && s_snap_gen == sf->gen && s_snap_cb == s_cb_gen)
        return s_snap_view;
    end_rendering();
    barrier_all();
    memset(&cp, 0, sizeof cp);
    cp.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    cp.srcSubresource.layerCount = 1;
    cp.dstSubresource = cp.srcSubresource;
    cp.extent.width = sf->pw;
    cp.extent.height = sf->ph;
    cp.extent.depth = 1;
    vkCmdCopyImage(s_cb, sf->image, VK_IMAGE_LAYOUT_GENERAL, s_snap_img,
                   VK_IMAGE_LAYOUT_GENERAL, 1, &cp);
    barrier_all();
    s_snap_va = sf->va; s_snap_gen = sf->gen; s_snap_cb = s_cb_gen;
    return s_snap_view;
}

/* Samplers: wrap u, wrap v, mag, min, mipmapped. */
typedef struct { uint32_t key; VkSampler s; } SamplerEnt;
static SamplerEnt s_samplers[512];
static int s_nsamplers;

static VkSamplerAddressMode wrap_mode(uint32_t m)
{
    switch (m) {
    case 2:  return VK_SAMPLER_ADDRESS_MODE_MIRRORED_REPEAT;
    case 3:  return VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    case 4:  return VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER;
    case 5:  return VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    default: return VK_SAMPLER_ADDRESS_MODE_REPEAT;
    }
}

static VkSampler sampler_get(uint32_t key)
{
    VkSamplerCreateInfo ci = { VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO };
    int i;
    for (i = 0; i < s_nsamplers; i++)
        if (s_samplers[i].key == key)
            return s_samplers[i].s;
    ci.addressModeU = wrap_mode(key & 0xF);
    ci.addressModeV = wrap_mode((key >> 8) & 0xF);
    ci.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    ci.magFilter = (key & 0x10000) ? VK_FILTER_NEAREST : VK_FILTER_LINEAR;
    ci.minFilter = (key & 0x20000) ? VK_FILTER_NEAREST : VK_FILTER_LINEAR;
    ci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    ci.maxLod = 0.0f;
    if (key & 0x40000) {
        /* The title's mipmapped filters, always trilinear (GPU time only). */
        ci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
        ci.maxLod = VK_LOD_CLAMP_NONE;
        ci.mipLodBias = s_lod_bias;
        if (key >> 20) {
            ci.anisotropyEnable = VK_TRUE;
            ci.maxAnisotropy = (float)(key >> 20);
        }
    }
    ci.borderColor = VK_BORDER_COLOR_FLOAT_TRANSPARENT_BLACK;
    if (s_nsamplers == 512)
        s_nsamplers = 0;                    /* never in practice: 6 x 6 x 8 keys x levels */
    if (vkCreateSampler(s_dev, &ci, NULL, &s_samplers[s_nsamplers].s) != VK_SUCCESS)
        return VK_NULL_HANDLE;
    s_samplers[s_nsamplers].key = key;
    return s_samplers[s_nsamplers++].s;
}

/* A surface kept taller than its clip (surf_get) and sampled as a texture
 * of the clip's size: texcoords cover the w x h texels at the top left, not
 * the whole surface. A texture of the surface's logical or real size keeps
 * the old full-surface mapping (anti-aliased surfaces). */
static void rt_scale(uint32_t w, uint32_t h, uint32_t sw, uint32_t sh,
                     uint32_t aa_sx, uint32_t aa_sy, float scale[2])
{
    uint32_t lw = sw / (aa_sx ? aa_sx : 1), lh = sh / (aa_sy ? aa_sy : 1);

    if (w < lw) scale[0] *= (float)w / (float)lw;
    if (h < lh) scale[1] *= (float)h / (float)lh;
}

/* Car reflections on/off at run time, for a game option (NFSU2: Options ->
 * Video). Read on the executor thread at every cube stage bind. */
volatile int nv2a_vk_cube_maps = 1;

/* Stage i: its image view (a surface or a cached texture), sampler and
 * texcoord scale. Records uploads, so call it outside rendering or accept
 * that it ends the pass. */
static void bind_stage(const uint32_t *regs, int i, float scale[2], VkDescriptorImageInfo *out,
                       VkSurf **sampled)
{
    /* Texture mode CUBE_MAP: the shader declares a samplerCube (gl_psh.c),
     * so the descriptor must be a cube view whatever is bound. */
    int cube = ((regs[0x1E70 / 4] >> (5 * i)) & 0x1F) == 3;
    /* RECOMP_VK_CUBE=0, or the title's option (nv2a_vk_cube_maps): cube
     * stages sample the black dummy (no car reflections, the old look). */
    static int cube_env = -1;
    if (cube_env < 0) {
        const char *e = getenv("RECOMP_VK_CUBE");
        cube_env = !(e && *e == '0');
    }
    int cube_on = cube_env && nv2a_vk_cube_maps;
    uint32_t base = (0x1B00u + (uint32_t)i * 0x40u) / 4;
    uint32_t control0 = regs[base + 3];
    uint32_t format = regs[base + 1];
    uint32_t color = (format >> 8) & 0xFF;
    uint32_t va, w, h, pitch = 0, addr, filter, key, levels = 1, minf;
    int dyn_cube = 0;
    VkSurf *rt;

    scale[0] = scale[1] = 1.0f;
    out->imageView = cube ? s_dummy_cube_view : s_dummy_view;
    out->imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    out->sampler = sampler_get(0);
    *sampled = NULL;
    if (!(control0 & 0x40000000u) || !regs[base])
        return;
    va = s_batch->tex_va[i];
    if (tex_size_from_format(color)) {
        uint32_t most;
        w = 1u << ((format >> 20) & 0xF);
        h = 1u << ((format >> 24) & 0xF);
        /* SET_TEXTURE_FORMAT [19:16]: mip levels, down to 1x1 at most. */
        most = full_levels(w, h);
        levels = (format >> 16) & 0xF;
        if (!levels || !s_mips) levels = 1;
        if (levels > most) levels = most;
    } else {
        uint32_t rect = regs[base + 7];
        w = rect >> 16;
        h = rect & 0xFFFF;
        pitch = regs[base + 4] >> 16;
        if (w) scale[0] = 1.0f / (float)w;
        if (h) scale[1] = 1.0f / (float)h;
    }
    if (!w || !h || w > 4096 || h > 4096)
        return;
    s_palette_reg = regs[base + 8];
    s_palette_va = s_batch->pal_va[i];
    rt = cube ? NULL : surf_find(va);
    if (cube) {
        /* SET_TEXTURE_FORMAT bit 2: CUBEMAP_ENABLE; mip levels in [19:16]. */
        if (cube_on && (format & 4)) {
            uint32_t face = cube_face_bytes(color, w, h, (format >> 16) & 0xF), f;
            VkSurf *faces[6];
            int any = 0;
            for (f = 0; f < 6; f++)
                any |= (faces[f] = surf_find(va + f * face)) != NULL;
            if (any) {
                out->imageView = cube_from_surfaces(va, w, h, face, faces);
                levels = s_mips ? 2 : 1;            /* has a chain: see below */
                dyn_cube = 1;
            } else {
                uint32_t texs = s_hz_texs;
                uint64_t t0 = hz_now();
                out->imageView = tex_get(va, color, w, h, 0, face, levels);
                if (s_hz_texs != texs)
                    s_hz_tex_ns += hz_now() - t0;
            }
        }
    } else if (rt) {
        out->imageView = rt->view;
        *sampled = rt;
        rt_scale(w, h, rt->w, rt->h, rt->aa_sx, rt->aa_sy, scale);
    } else {
        uint32_t texs = s_hz_texs;
        uint64_t t0 = hz_now();
        out->imageView = tex_get(va, color, w, h, pitch, 0, levels);
        if (s_hz_texs != texs)
            s_hz_tex_ns += hz_now() - t0;
    }
    addr = regs[base + 2];
    filter = regs[base + 5];
    key = (addr & 0xF0F);
    minf = (filter >> 16) & 0xFF;
    if (((filter >> 24) & 0xF) == 1) key |= 0x10000;
    if (minf == 1) key |= 0x20000;
    /* MIN 3..6: the *_MIPMAP_* filters. */
    if (levels > 1 && ((minf >= 3 && minf <= 6) || (dyn_cube && minf != 1))) {
        int an = nv2a_vk_aniso;
        key |= 0x40000;
        if (an > (int)s_aniso) an = (int)s_aniso;
        if (an > 1 && !(key & 0x30000))
            key |= (uint32_t)an << 20;          /* bits 20..24: anisotropy */
    }
    out->sampler = sampler_get(key);
}

/* ── Shaders and pipelines ────────────────────────────────────────── */

static VkDescriptorSetLayout s_dsl;
static VkPipelineLayout      s_layout, s_mv_layout;
static VkPipelineCache       s_pcache;

typedef struct {
    uint64_t   vkey;
    Nv2aPshKey pkey;
    VkShaderModule vs, fs, vs_mv;
    uint32_t   used;
    uint32_t   hash;
    int        next;
    Nv2aVshStereo st;           /* RECOMP_STEREO_PROBE: capture point, rows */
} VkProg;

#define VK_MAX_PROG 1024
#define PROG_BUCKETS 1024
static VkProg s_prog[VK_MAX_PROG];
static int s_prog_head[PROG_BUCKETS];
static uint32_t s_prog_made, s_prog_live;

uint32_t nv2a_gl_program_count(void) { return s_prog_live; }
/* The GL renderer's thread statistics; the Vulkan one records on the
 * executor's thread. */
void nv2a_gl_queue_stats(double secs, int *gl_idle_pct, int *exec_wait_pct)
{
    (void)secs;
    if (gl_idle_pct) *gl_idle_pct = 0;
    if (exec_wait_pct) *exec_wait_pct = 0;
}

typedef struct {
    glslang_stage_t stage;
    const char *src;
    uint32_t *words;
    size_t nwords;
    int ok;
} CompileJob;

static void *compile_thread(void *arg)
{
    CompileJob *j = (CompileJob *)arg;
    glslang_input_t in;
    glslang_shader_t *sh;
    glslang_program_t *pr;

    memset(&in, 0, sizeof in);
    in.language = GLSLANG_SOURCE_GLSL;
    in.stage = j->stage;
    in.client = GLSLANG_CLIENT_VULKAN;
    in.client_version = GLSLANG_TARGET_VULKAN_1_1;
    in.target_language = GLSLANG_TARGET_SPV;
    in.target_language_version = GLSLANG_TARGET_SPV_1_3;
    in.code = j->src;
    in.default_version = 450;
    in.default_profile = GLSLANG_NO_PROFILE;
    in.messages = GLSLANG_MSG_DEFAULT_BIT;
    in.resource = glslang_default_resource();
    sh = glslang_shader_create(&in);
    if (!glslang_shader_preprocess(sh, &in) || !glslang_shader_parse(sh, &in)) {
        LOGE("%s shader failed:\n%s\n", j->stage == GLSLANG_STAGE_VERTEX ? "vertex" : "fragment",
             glslang_shader_get_info_log(sh));
        if (s_trace)
            fprintf(stderr, "%s\n", j->src);
        glslang_shader_delete(sh);
        return NULL;
    }
    pr = glslang_program_create();
    glslang_program_add_shader(pr, sh);
    if (!glslang_program_link(pr, GLSLANG_MSG_SPV_RULES_BIT | GLSLANG_MSG_VULKAN_RULES_BIT)) {
        LOGE("link failed: %s\n", glslang_program_get_info_log(pr));
    } else {
        glslang_program_SPIRV_generate(pr, j->stage);
        j->nwords = glslang_program_SPIRV_get_size(pr);
        j->words = (uint32_t *)malloc(j->nwords * 4);
        if (j->words) {
            glslang_program_SPIRV_get(pr, j->words);
            j->ok = 1;
        }
    }
    glslang_program_delete(pr);
    glslang_shader_delete(sh);
    return NULL;
}

/* ── Caches across runs ───────────────────────────────────────────
 *
 * A program compiled at first use stalled a race start for ~1 s (glslang,
 * then NIR and NAK inside NVK: ~50 ms each on the console). Three files, next
 * to the NRO (the current directory on Linux); RECOMP_PROG_CACHE=0 disables
 * them all, =<path> moves the program list:
 *   progcache.bin    what each program was built from -- the GL renderer's
 *                    records, shared (the format does not depend on the back end)
 *   vkspirv.bin      glslang's output by hash of the GLSL source
 *   vkpipes.bin      the pipeline variants seen (program + fixed state)
 *   vkpipecache.bin  the driver's VkPipelineCache (NAK binaries), saved while
 *                    running whenever pipelines were added
 * At start-up every recorded program and pipeline is built before the title
 * draws. */
static int s_prewarming;
static int s_cache_off = -1;

static const char *cache_dir(void)
{
#if defined(__SWITCH__)
    return "sdmc:/switch/fo2x/";
#else
    return "";
#endif
}

static int cache_path(char *out, size_t cap, const char *name)
{
    if (s_cache_off < 0) {
        const char *e = getenv("RECOMP_PROG_CACHE");
        s_cache_off = e && e[0] == '0' && !e[1];
    }
    if (s_cache_off)
        return 0;
    if (!strcmp(name, "progcache.bin")) {
        const char *e = getenv("RECOMP_PROG_CACHE");
        if (e && *e) {
            snprintf(out, cap, "%s", e);
            return 1;
        }
    }
    snprintf(out, cap, "%s%s", cache_dir(), name);
    return 1;
}

#define SPV_MAGIC 0x31565053u                   /* "SPV1" */
typedef struct { uint64_t hash; uint32_t stage, nwords; uint32_t *words; } SpvEnt;
static SpvEnt *s_spv;
static uint32_t s_nspv, s_spv_cap, s_spv_hits;

static uint64_t text_hash(const char *t, uint32_t stage)
{
    uint64_t h = 1469598103934665603ull ^ stage;
    while (*t)
        h = (h ^ (uint8_t)*t++) * 1099511628211ull;
    return h;
}

static void spv_add(uint64_t hash, uint32_t stage, const uint32_t *w, uint32_t n)
{
    if (s_nspv == s_spv_cap) {
        s_spv_cap = s_spv_cap ? s_spv_cap * 2 : 256;
        s_spv = (SpvEnt *)realloc(s_spv, s_spv_cap * sizeof *s_spv);
    }
    s_spv[s_nspv].hash = hash;
    s_spv[s_nspv].stage = stage;
    s_spv[s_nspv].nwords = n;
    s_spv[s_nspv].words = (uint32_t *)malloc((size_t)n * 4);
    memcpy(s_spv[s_nspv].words, w, (size_t)n * 4);
    s_nspv++;
}

static const SpvEnt *spv_find(uint64_t hash, uint32_t stage)
{
    uint32_t i;
    for (i = 0; i < s_nspv; i++)
        if (s_spv[i].hash == hash && s_spv[i].stage == stage)
            return &s_spv[i];
    return NULL;
}

static void spv_load(void)
{
    char path[256];
    FILE *f;
    uint32_t hdr[4];
    if (!cache_path(path, sizeof path, "vkspirv.bin") || !(f = fopen(path, "rb")))
        return;
    while (fread(hdr, sizeof hdr, 1, f) == 1) {
        uint64_t hash;
        uint32_t *w;
        if (hdr[0] != SPV_MAGIC || hdr[3] > (1u << 22))
            break;
        memcpy(&hash, &hdr[1], 8);
        w = (uint32_t *)malloc((size_t)hdr[3] * 8 + 8);
        if (!w || fread(w, 4, hdr[3], f) != hdr[3]) { free(w); break; }
        /* the stage is in the word after the header */
        spv_add(hash, w[0], w + 1, hdr[3] - 1);
        free(w);
    }
    fclose(f);
}

static void spv_append(uint64_t hash, uint32_t stage, const uint32_t *w, uint32_t n)
{
    char path[256];
    FILE *f;
    uint32_t hdr[4];
    if (!cache_path(path, sizeof path, "vkspirv.bin") || !(f = fopen(path, "ab")))
        return;
    hdr[0] = SPV_MAGIC;
    memcpy(&hdr[1], &hash, 8);
    hdr[3] = n + 1;
    fwrite(hdr, sizeof hdr, 1, f);
    fwrite(&stage, 4, 1, f);
    fwrite(w, 4, n, f);
    fclose(f);
}

/* GLSL to a shader module. glslang's parser recurses deeply: it runs on a
 * thread with a 4 MB stack (the executor's is smaller). */
static VkShaderModule compile(glslang_stage_t stage, const char *src)
{
    CompileJob j = { stage, src, NULL, 0, 0 };
    pthread_t t;
    pthread_attr_t at;
    VkShaderModuleCreateInfo ci = { VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO };
    VkShaderModule m = VK_NULL_HANDLE;

    uint64_t hash = text_hash(src, (uint32_t)stage);
    const SpvEnt *hit = spv_find(hash, (uint32_t)stage);

    {   /* RECOMP_VK_GLSL_DUMP=<dir>: every generated shader, <hash>.vs/.fs */
        const char *d = getenv("RECOMP_VK_GLSL_DUMP");
        if (d && *d) {
            char path[512];
            FILE *f;
            snprintf(path, sizeof path, "%s/%016llx.%s", d, (unsigned long long)hash,
                     stage == GLSLANG_STAGE_VERTEX ? "vs" : "fs");
            if ((f = fopen(path, "w")) != NULL) {
                fputs(src, f);
                fclose(f);
            }
        }
    }

    if (hit) {
        s_spv_hits++;
        ci.codeSize = (size_t)hit->nwords * 4;
        ci.pCode = hit->words;
        vkCreateShaderModule(s_dev, &ci, NULL, &m);
        return m;
    }
    VT("compile %s (%u bytes of GLSL)\n", stage == GLSLANG_STAGE_VERTEX ? "vs" : "fs",
       (unsigned)strlen(src));
    pthread_attr_init(&at);
    pthread_attr_setstacksize(&at, 4u << 20);
    if (pthread_create(&t, &at, compile_thread, &j) == 0)
        pthread_join(t, NULL);
    else
        compile_thread(&j);
    pthread_attr_destroy(&at);
    if (!j.ok)
        return VK_NULL_HANDLE;
    ci.codeSize = j.nwords * 4;
    ci.pCode = j.words;
    VT("  SPIR-V %u words -> vkCreateShaderModule\n", (unsigned)j.nwords);
    vkCreateShaderModule(s_dev, &ci, NULL, &m);
    spv_add(hash, (uint32_t)stage, j.words, (uint32_t)j.nwords);
    spv_append(hash, (uint32_t)stage, j.words, (uint32_t)j.nwords);
    free(j.words);
    return m;
}

static uint64_t prog_hash(const Nv2aRawBatch *b)
{
    uint64_t h = 1469598103934665603ull;
    uint32_t pc, k;
    for (pc = b->vp_start; pc < b->vp_slots; pc++) {
        for (k = 0; k < 4; k++)
            h = (h ^ b->vp_program[pc][k]) * 1099511628211ull;
        if (b->vp_program[pc][3] & 1)
            break;
    }
    return h ? h : 1;
}

static uint32_t prog_bucket(uint64_t vkey, const Nv2aPshKey *pk)
{
    const uint32_t *w = (const uint32_t *)pk;
    uint64_t h = vkey ^ 1469598103934665603ull;
    size_t i;
    for (i = 0; i < sizeof *pk / 4; i++)
        h = (h ^ w[i]) * 1099511628211ull;
    return (uint32_t)(h ^ (h >> 32)) & (PROG_BUCKETS - 1);
}

static void pipes_forget_prog(int prog);

/* progcache.bin records: nv2a_gl.c's ProgRec, byte for byte. */
#define PROG_REC_MAGIC 0x4350564Eu              /* "NVPC" */
typedef struct {
    uint32_t   magic, xform, vp_start, slots;
    Nv2aPshKey pk;
    uint32_t   prog[136][4];
} ProgRec;

/* Vertex attributes a program reads as packed CMP normals (type 6, fed as
 * R32_UINT and unpacked in the shader, prog_cmp_glsl). Part of the program's
 * key; stored in a record's xform word above bit 16. Programs only: fixed
 * function converts them (upload_vertices). */
static uint16_t s_prewarm_cmpm;

static uint16_t prog_cmp_mask(const Nv2aRawBatch *b)
{
    uint16_t m = 0;
    uint32_t a;
    if (s_prewarming)
        return s_prewarm_cmpm;
    if (b->xform != 2)
        return 0;
    for (a = 0; a < NV2A_RAW_ATTRS; a++)
        if ((b->attr_direct & (1u << a)) && b->direct[a].type == 6)
            m |= (uint16_t)(1u << a);
    return m;
}

/* The program text with each CMP input read as a uint and unpacked into the
 * vN the program uses: x, y 11-bit and z 10-bit signed, w 1 (as the
 * executor's own fetch_attr). */
static void prog_cmp_glsl(char *src, size_t cap, uint16_t m)
{
    static const char fn[] =
        "vec4 nv2a_cmp(uint u) {\n"
        "    return vec4(float(int(u << 21) >> 21) / 1023.0, float(int(u << 10) >> 21) / 1023.0,\n"
        "                float(int(u) >> 22) / 511.0, 1.0);\n"
        "}\n";
    char from[64], to[96], init[512];
    size_t ni = 0;
    uint32_t a;
    char *at;
    init[0] = 0;
    for (a = 0; a < NV2A_RAW_ATTRS; a++) {
        size_t lf, lt, len;
        if (!(m & (1u << a)))
            continue;
        snprintf(from, sizeof from, "layout(location = %u) in vec4 v%u;\n", a, a);
        snprintf(to, sizeof to, "layout(location = %u) in uint v%u_cmp;\nvec4 v%u;\n", a, a, a);
        if (!(at = strstr(src, from)))
            continue;
        lf = strlen(from); lt = strlen(to); len = strlen(src);
        if (len + lt - lf + 1 > cap)
            return;
        memmove(at + lt, at + lf, len - (size_t)(at - src) - lf + 1);
        memcpy(at, to, lt);
        ni += (size_t)snprintf(init + ni, sizeof init - ni, "    v%u = nv2a_cmp(v%u_cmp);\n", a, a);
    }
    if (!ni || !(at = strstr(src, "void main() {\n")))
        return;
    {
        size_t len = strlen(src), lfn = sizeof fn - 1, head = (size_t)(at - src);
        size_t lm = strlen("void main() {\n");
        if (len + lfn + ni + 1 > cap)
            return;
        /* the helper before main, the unpacking first thing in it */
        memmove(at + lfn + lm + ni, at + lm, len - head - lm + 1);
        memmove(at + lfn, at, lm);
        memcpy(at, fn, lfn);
        memcpy(at + lfn + lm, init, ni);
    }
}

static void prog_rec_fill(ProgRec *rec, const Nv2aRawBatch *b, const Nv2aPshKey *pk)
{
    memset(rec, 0, sizeof *rec);
    rec->magic = PROG_REC_MAGIC;
    rec->xform = (b->xform == 2 ? 2u : 1u) | ((uint32_t)prog_cmp_mask(b) << 16);
    rec->pk = *pk;
    if (rec->xform == 2 && b->vp_program && b->vp_slots <= 136) {
        rec->vp_start = b->vp_start;
        rec->slots = b->vp_slots;
        memcpy(rec->prog, b->vp_program, (size_t)b->vp_slots * 16);
    }
}

static void prog_rec_append(const Nv2aRawBatch *b, const Nv2aPshKey *pk)
{
    char path[256];
    ProgRec rec;
    FILE *f;
    if (s_prewarming || !cache_path(path, sizeof path, "progcache.bin"))
        return;
    prog_rec_fill(&rec, b, pk);
    if ((f = fopen(path, "ab"))) {
        fwrite(&rec, sizeof rec, 1, f);
        fclose(f);
    }
}

/* The batch a record describes (vertex program slots in rec). */
static void prog_rec_batch(const ProgRec *rec, Nv2aRawBatch *bb, uint32_t n)
{
    memset(bb, 0, sizeof *bb);
    bb->xform = rec->xform & 0xFFFFu;
    s_prewarm_cmpm = (uint16_t)(rec->xform >> 16);
    bb->vp_program = (const uint32_t (*)[4])rec->prog;
    bb->vp_slots = rec->slots ? rec->slots : 136;
    bb->vp_start = rec->vp_start;
    bb->vp_prog_gen = 0x80000000u + n;          /* hash it: not an executor version */
}

static VkProg *prog_get(const Nv2aRawBatch *b, const Nv2aPshKey *pk)
{
    static uint32_t last_gen;
    static uint64_t last_vkey;
    static VkProg *last;
    static char vsrc[320 * 1024], fsrc[64 * 1024];
    uint64_t vkey = 0;
    uint32_t bucket;
    VkProg *p, *victim = NULL;
    int i;
    size_t n;

    uint16_t cmpm = prog_cmp_mask(b);

    if (b->xform == 2) {
        if (b->vp_prog_gen != last_gen || !last_vkey) {
            last_vkey = prog_hash(b);
            last_gen = b->vp_prog_gen;
        }
        vkey = last_vkey;
        if (cmpm) {
            vkey ^= (uint64_t)cmpm * 0x9E3779B97F4A7C15ull;
            if (!vkey) vkey = 1;
        }
    }
    if (last && last->vs && last->vkey == vkey && !memcmp(&last->pkey, pk, sizeof *pk)) {
        last->used = s_frame;
        return last;
    }
    bucket = prog_bucket(vkey, pk);
    for (i = s_prog_head[bucket]; i; i = s_prog[i - 1].next) {
        VkProg *c = &s_prog[i - 1];
        if (c->vs && c->vkey == vkey && !memcmp(&c->pkey, pk, sizeof *pk)) {
            c->used = s_frame;
            last = c;
            return c;
        }
    }
    for (i = 0; i < VK_MAX_PROG; i++) {
        VkProg *c = &s_prog[i];
        if (!c->vs) { if (!victim || victim->vs) victim = c; }
        else if (!victim || (victim->vs && c->used < victim->used)) victim = c;
    }
    p = victim;
    last = NULL;
    if (p->vs) {
        int *at = &s_prog_head[p->hash], me = (int)(p - s_prog) + 1;
        while (*at) {
            if (*at == me) { *at = p->next; break; }
            at = &s_prog[*at - 1].next;
        }
        pipes_forget_prog((int)(p - s_prog));
        vkDestroyShaderModule(s_dev, p->vs, NULL);
        vkDestroyShaderModule(s_dev, p->fs, NULL);
        if (p->vs_mv) vkDestroyShaderModule(s_dev, p->vs_mv, NULL);
        s_prog_live--;
    }
    memset(p, 0, sizeof *p);

    n = (size_t)snprintf(vsrc, sizeof vsrc, "%s", nv2a_gl_vsh_prelude());
    if (vkey) {
        int k = nv2a_gl_vsh_program(b->vp_program, b->vp_slots, b->vp_start, vsrc + n, sizeof vsrc - n);
        if (k < 0)
            return NULL;
        n += (size_t)k;
        snprintf(vsrc + n, sizeof vsrc - n, "%s", nv2a_gl_vsh_main_program());
        if (cmpm)
            prog_cmp_glsl(vsrc, sizeof vsrc, cmpm);
    } else {
        snprintf(vsrc + n, sizeof vsrc - n, "%s", nv2a_gl_vsh_fixed());
    }
    if (nv2a_gl_psh(pk, fsrc, sizeof fsrc) < 0)
        return NULL;
    p->vs = compile(GLSLANG_STAGE_VERTEX, vsrc);
    p->fs = compile(GLSLANG_STAGE_FRAGMENT, fsrc);
    if (!p->vs || !p->fs) {
        if (p->vs) vkDestroyShaderModule(s_dev, p->vs, NULL);
        if (p->fs) vkDestroyShaderModule(s_dev, p->fs, NULL);
        memset(p, 0, sizeof *p);
        return NULL;
    }
    if (s_mv_enabled && vkey) {
        n = (size_t)snprintf(vsrc, sizeof vsrc, "%s", nv2a_gl_vsh_multiview_prelude());
        i = nv2a_gl_vsh_program(b->vp_program, b->vp_slots, b->vp_start, vsrc + n, sizeof vsrc - n);
        if (i >= 0) {
            n += (size_t)i;
            snprintf(vsrc + n, sizeof vsrc - n, "%s", nv2a_gl_vsh_multiview_main());
            if (cmpm) prog_cmp_glsl(vsrc, sizeof vsrc, cmpm);
            p->vs_mv = compile(GLSLANG_STAGE_VERTEX, vsrc);
        }
        if (!p->vs_mv) {
            s_mv_enabled = 0;
            fprintf(stderr, "[vr-multiview] shader failed; multipass fallback\n");
        }
    }
    s_prog_live++;
    if ((++s_prog_made % 100) == 0)
        LOGE("%u shader programs compiled (%u live)\n", s_prog_made, s_prog_live);
    p->vkey = vkey;
    p->pkey = *pk;
    p->used = s_frame;
    p->hash = bucket;
    if (vkey)
        nv2a_gl_vsh_stereo_info(b->vp_program, b->vp_slots, b->vp_start, &p->st);
    else
        p->st.screen_scale = p->st.screen_bias = p->st.screen_offset = p->st.capture_pc = p->st.rows[0] = p->st.rows[1] = p->st.rows[2] = p->st.rows[3] = -1;
    if (s_st_probe && vkey)              /* the probe's draw log names programs by vkey: their GLSL file */
        fprintf(stderr, "[stereo] program %08X: vertex shader %016llx.vs (RECOMP_VK_GLSL_DUMP), capture %d,"
                " rows %d %d %d %d\n", (uint32_t)vkey, (unsigned long long)text_hash(vsrc, GLSLANG_STAGE_VERTEX),
                p->st.capture_pc, p->st.rows[0], p->st.rows[1], p->st.rows[2], p->st.rows[3]);
    p->next = s_prog_head[bucket];
    s_prog_head[bucket] = (int)(p - s_prog) + 1;
    last = p;
    prog_rec_append(b, pk);
    return p;
}

typedef struct {
    int      prog;
    uint32_t blend, bsrc, bdst, beq, cmask, depth, topo;
    uint32_t samples;          /* 0/1 single-sampled; 2, 4: the headset's MSAA eyes */
    uint32_t fdm;              /* dynamic rendering has a density map attachment */
    uint32_t mv;               /* 0 ordinary; 1 multiview, 2 multiview h1 mode */
} PipeKey;

typedef struct {
    PipeKey key;
    VkPipeline pipe;
    uint32_t hash;
    int next;
} PipeEnt;

#define VK_MAX_PIPE 4096
#define PIPE_BUCKETS 4096
static PipeEnt s_pipes[VK_MAX_PIPE];
static int s_pipe_head[PIPE_BUCKETS];
static int s_npipes;

static void pipes_forget_prog(int prog)
{
    int i;
    /* Rare (1024 live programs): drop every pipeline using it. */
    for (i = 0; i < s_npipes; i++) {
        PipeEnt *e = &s_pipes[i];
        if (e->pipe && e->key.prog == prog) {
            int *at = &s_pipe_head[e->hash], me = i + 1;
            while (*at) {
                if (*at == me) { *at = e->next; break; }
                at = &s_pipes[*at - 1].next;
            }
            garbage_add_pipe(e->pipe);               /* may still be in flight */
            e->pipe = VK_NULL_HANDLE;
        }
    }
}

static VkBlendFactor blend_factor(uint32_t v)
{
    switch (v) {
    case 0: return VK_BLEND_FACTOR_ZERO;
    case 1: return VK_BLEND_FACTOR_ONE;
    case 0x300: return VK_BLEND_FACTOR_SRC_COLOR;
    case 0x301: return VK_BLEND_FACTOR_ONE_MINUS_SRC_COLOR;
    case 0x302: return VK_BLEND_FACTOR_SRC_ALPHA;
    case 0x303: return VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    case 0x304: return VK_BLEND_FACTOR_DST_ALPHA;
    case 0x305: return VK_BLEND_FACTOR_ONE_MINUS_DST_ALPHA;
    case 0x306: return VK_BLEND_FACTOR_DST_COLOR;
    case 0x307: return VK_BLEND_FACTOR_ONE_MINUS_DST_COLOR;
    case 0x308: return VK_BLEND_FACTOR_SRC_ALPHA_SATURATE;
    case 0x8001: return VK_BLEND_FACTOR_CONSTANT_COLOR;
    case 0x8002: return VK_BLEND_FACTOR_ONE_MINUS_CONSTANT_COLOR;
    case 0x8003: return VK_BLEND_FACTOR_CONSTANT_ALPHA;
    case 0x8004: return VK_BLEND_FACTOR_ONE_MINUS_CONSTANT_ALPHA;
    default: return VK_BLEND_FACTOR_ONE;
    }
}

static VkBlendOp blend_op(uint32_t v)
{
    switch (v) {
    case 0x800A: return VK_BLEND_OP_SUBTRACT;
    case 0x800B: return VK_BLEND_OP_REVERSE_SUBTRACT;
    case 0x8007: return VK_BLEND_OP_MIN;
    case 0x8008: return VK_BLEND_OP_MAX;
    default: return VK_BLEND_OP_ADD;
    }
}

/* vkpipes.bin: the program by what generated it, and the pipeline's own
 * state. */
#define PIPE_REC_MAGIC 0x4C504B56u              /* "VKPL" */
typedef struct {
    uint32_t   magic, pad;
    uint64_t   vkey;
    Nv2aPshKey pk;
    uint32_t   blend, bsrc, bdst, beq, cmask, depth, topo;
} PipeRec;
static uint32_t s_pipes_unsaved;

static void pipe_rec_append(const PipeKey *k)
{
    if (k->samples > 1 || k->fdm || k->mv)
        return;                         /* records describe the frame's own pipelines */
    char path[256];
    PipeRec rec;
    FILE *f;
    if (s_prewarming || !cache_path(path, sizeof path, "vkpipes.bin"))
        return;
    memset(&rec, 0, sizeof rec);
    rec.magic = PIPE_REC_MAGIC;
    rec.vkey = s_prog[k->prog].vkey;
    rec.pk = s_prog[k->prog].pkey;
    rec.blend = k->blend; rec.bsrc = k->bsrc; rec.bdst = k->bdst; rec.beq = k->beq;
    rec.cmask = k->cmask; rec.depth = k->depth; rec.topo = k->topo;
    if ((f = fopen(path, "ab"))) {
        fwrite(&rec, sizeof rec, 1, f);
        fclose(f);
    }
}

static VkPipeline pipe_get(const PipeKey *k)
{
    const uint32_t *w = (const uint32_t *)k;
    uint32_t h = 2166136261u, i;
    int e;
    PipeEnt *pe;
    VkGraphicsPipelineCreateInfo ci = { VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO };
    VkPipelineShaderStageCreateInfo st[2];
    VkPipelineVertexInputStateCreateInfo vi = { VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO };
    VkPipelineInputAssemblyStateCreateInfo ia = { VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO };
    VkPipelineViewportStateCreateInfo vp = { VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO };
    VkPipelineRasterizationStateCreateInfo rs = { VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO };
    VkPipelineMultisampleStateCreateInfo ms = { VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO };
    VkPipelineDepthStencilStateCreateInfo ds = { VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO };
    VkPipelineColorBlendAttachmentState ba;
    VkPipelineColorBlendStateCreateInfo cb = { VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO };
    VkPipelineDynamicStateCreateInfo dy = { VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO };
    VkPipelineRenderingCreateInfo rci = { VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO };
    VkFormat cfmt = VK_FORMAT_B8G8R8A8_UNORM;
    static const VkDynamicState dyn[] = {
        VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR, VK_DYNAMIC_STATE_BLEND_CONSTANTS,
        VK_DYNAMIC_STATE_STENCIL_COMPARE_MASK, VK_DYNAMIC_STATE_STENCIL_WRITE_MASK,
        VK_DYNAMIC_STATE_STENCIL_REFERENCE, VK_DYNAMIC_STATE_CULL_MODE,
        VK_DYNAMIC_STATE_FRONT_FACE, VK_DYNAMIC_STATE_PRIMITIVE_TOPOLOGY,
        VK_DYNAMIC_STATE_DEPTH_TEST_ENABLE, VK_DYNAMIC_STATE_DEPTH_WRITE_ENABLE,
        VK_DYNAMIC_STATE_DEPTH_COMPARE_OP, VK_DYNAMIC_STATE_STENCIL_TEST_ENABLE,
        VK_DYNAMIC_STATE_STENCIL_OP, VK_DYNAMIC_STATE_VERTEX_INPUT_EXT,
    };
    VkPipeline pipe = VK_NULL_HANDLE;
    VkProg *p = &s_prog[k->prog];
    VkBool32 h1 = k->mv == 2;
    VkSpecializationMapEntry sm = { 0, 0, sizeof h1 };
    VkSpecializationInfo spec = { 1, &sm, sizeof h1, &h1 };
    if (k->mv && !p->vs_mv)
        return VK_NULL_HANDLE;

    for (i = 0; i < sizeof *k / 4; i++)
        h = (h ^ w[i]) * 16777619u;
    h &= PIPE_BUCKETS - 1;
    for (e = s_pipe_head[h]; e; e = s_pipes[e - 1].next)
        if (s_pipes[e - 1].pipe && !memcmp(&s_pipes[e - 1].key, k, sizeof *k))
            return s_pipes[e - 1].pipe;

    memset(st, 0, sizeof st);
    st[0].sType = st[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    st[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    st[0].module = k->mv ? p->vs_mv : p->vs;
    if (k->mv) st[0].pSpecializationInfo = &spec;
    st[0].pName = "main";
    st[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    st[1].module = p->fs;
    st[1].pName = "main";
    ia.topology = k->topo == 0 ? VK_PRIMITIVE_TOPOLOGY_POINT_LIST
                : k->topo == 1 ? VK_PRIMITIVE_TOPOLOGY_LINE_LIST
                               : VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    vp.viewportCount = 1;
    vp.scissorCount = 1;
    rs.polygonMode = VK_POLYGON_MODE_FILL;
    rs.lineWidth = 1.0f;
    rs.depthClampEnable = s_have_depth_clamp ? VK_TRUE : VK_FALSE;
    ms.rasterizationSamples = k->samples > 1 ? (VkSampleCountFlagBits)k->samples : VK_SAMPLE_COUNT_1_BIT;
    memset(&ba, 0, sizeof ba);
    ba.blendEnable = k->blend ? VK_TRUE : VK_FALSE;
    ba.srcColorBlendFactor = ba.srcAlphaBlendFactor = blend_factor(k->bsrc);
    ba.dstColorBlendFactor = ba.dstAlphaBlendFactor = blend_factor(k->bdst);
    ba.colorBlendOp = ba.alphaBlendOp = blend_op(k->beq);
    ba.colorWriteMask = k->cmask;
    cb.attachmentCount = 1;
    cb.pAttachments = &ba;
    dy.dynamicStateCount = (uint32_t)(sizeof dyn / sizeof dyn[0]);
    dy.pDynamicStates = dyn;
    rci.viewMask = k->mv ? 3 : 0;
    rci.colorAttachmentCount = 1;
    rci.pColorAttachmentFormats = &cfmt;
    if (k->depth) {
        rci.depthAttachmentFormat = s_depth_fmt;
        rci.stencilAttachmentFormat = s_depth_fmt;
    }
    ci.pNext = &rci;
    if (k->fdm)
        ci.flags |= VK_PIPELINE_CREATE_RENDERING_FRAGMENT_DENSITY_MAP_ATTACHMENT_BIT_EXT;
    ci.stageCount = 2;
    ci.pStages = st;
    ci.pVertexInputState = &vi;
    ci.pInputAssemblyState = &ia;
    ci.pViewportState = &vp;
    ci.pRasterizationState = &rs;
    ci.pMultisampleState = &ms;
    ci.pDepthStencilState = &ds;
    ci.pColorBlendState = &cb;
    ci.pDynamicState = &dy;
    ci.layout = k->mv ? s_mv_layout : s_layout;
    VT("vkCreateGraphicsPipelines prog %d blend %u cmask %X depth %u topo %u\n", k->prog, k->blend,
       k->cmask, k->depth, k->topo);
    if (vkCreateGraphicsPipelines(s_dev, s_pcache, 1, &ci, NULL, &pipe) != VK_SUCCESS) {
        LOGE("pipeline creation failed\n");
        return VK_NULL_HANDLE;
    }
    if (s_npipes == VK_MAX_PIPE) {
        LOGE("pipeline table full\n");
        return pipe;                          /* leaks; never seen in practice */
    }
    pe = &s_pipes[s_npipes];
    pe->key = *k;
    pe->pipe = pipe;
    pe->hash = h;
    pe->next = s_pipe_head[h];
    s_pipe_head[h] = ++s_npipes;
    s_pipes_unsaved++;
    pipe_rec_append(k);
    return pipe;
}

static VkProg *prog_find(uint64_t vkey, const Nv2aPshKey *pk)
{
    int i;
    for (i = s_prog_head[prog_bucket(vkey, pk)]; i; i = s_prog[i - 1].next) {
        VkProg *c = &s_prog[i - 1];
        if (c->vs && c->vkey == vkey && !memcmp(&c->pkey, pk, sizeof *pk))
            return c;
    }
    return NULL;
}

static void *read_file(const char *path, size_t *size)
{
    FILE *f = fopen(path, "rb");
    void *d = NULL;
    long n;
    *size = 0;
    if (!f)
        return NULL;
    if (fseek(f, 0, SEEK_END) == 0 && (n = ftell(f)) > 0 && fseek(f, 0, SEEK_SET) == 0) {
        d = malloc((size_t)n);
        if (d && fread(d, 1, (size_t)n, f) == (size_t)n)
            *size = (size_t)n;
        else { free(d); d = NULL; }
    }
    fclose(f);
    return d;
}

static void pcache_save(void)
{
    char path[256], tmp[272];
    size_t n = 0;
    void *d;
    FILE *f;
    if (!s_pcache || !cache_path(path, sizeof path, "vkpipecache.bin"))
        return;
    if (vkGetPipelineCacheData(s_dev, s_pcache, &n, NULL) != VK_SUCCESS || !n)
        return;
    d = malloc(n);
    if (!d || vkGetPipelineCacheData(s_dev, s_pcache, &n, d) != VK_SUCCESS) { free(d); return; }
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    if ((f = fopen(tmp, "wb"))) {
        int ok = fwrite(d, 1, n, f) == n;
        fclose(f);
        if (ok) {
            remove(path);                  /* FAT: rename does not replace */
            rename(tmp, path);
        }
    }
    free(d);
    s_pipes_unsaved = 0;
}

static void prewarm(void)
{
    char path[256];
    FILE *f;
    uint64_t t0 = hz_now();
    uint32_t nprog = 0, npipe = 0, bad = 0;
    ProgRec rec;
    PipeRec pr;

    spv_load();
    s_prewarming = 1;
    if (cache_path(path, sizeof path, "progcache.bin") && (f = fopen(path, "rb"))) {
        while (fread(&rec, sizeof rec, 1, f) == 1) {
            Nv2aRawBatch bb;
            if (rec.magic != PROG_REC_MAGIC || rec.slots > 136) { bad++; break; }
            prog_rec_batch(&rec, &bb, nprog);
            if (prog_get(&bb, &rec.pk))
                nprog++;
        }
        fclose(f);
    }
    if (cache_path(path, sizeof path, "vkpipes.bin") && (f = fopen(path, "rb"))) {
        while (fread(&pr, sizeof pr, 1, f) == 1) {
            VkProg *p;
            PipeKey k;
            if (pr.magic != PIPE_REC_MAGIC) { bad++; break; }
            if (!(p = prog_find(pr.vkey, &pr.pk)))
                continue;
            memset(&k, 0, sizeof k);
            k.prog = (int)(p - s_prog);
            k.blend = pr.blend; k.bsrc = pr.bsrc; k.bdst = pr.bdst; k.beq = pr.beq;
            k.cmask = pr.cmask; k.depth = pr.depth; k.topo = pr.topo;
            if (pipe_get(&k))
                npipe++;
        }
        fclose(f);
    }
    s_prewarming = 0;
    fprintf(stderr, "  [VK] prewarm: %u programs (%u SPIR-V from cache), %u pipelines in %.0f ms%s\n",
            nprog, s_spv_hits, npipe, (hz_now() - t0) / 1e6, bad ? " (a file ends in a bad record)" : "");
    if (s_pipes_unsaved)
        pcache_save();
}

/* ── Context ──────────────────────────────────────────────────────── */

static int create_swapchain(void)
{
    VkSurfaceCapabilitiesKHR caps;
    VkSurfaceFormatKHR fmts[16];
    VkPresentModeKHR modes[8], mode = VK_PRESENT_MODE_FIFO_KHR;
    uint32_t nf = 16, nm = 8, i;
    VkSwapchainCreateInfoKHR ci = { VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR };

    if (vkGetPhysicalDeviceSurfaceCapabilitiesKHR(s_pd, s_surface, &caps) != VK_SUCCESS)
        return 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(s_pd, s_surface, &nf, fmts);
    vkGetPhysicalDeviceSurfacePresentModesKHR(s_pd, s_surface, &nm, modes);
    s_sc_format = fmts[0].format;
    for (i = 0; i < nf; i++)
        if (fmts[i].format == VK_FORMAT_B8G8R8A8_UNORM || fmts[i].format == VK_FORMAT_R8G8B8A8_UNORM) {
            s_sc_format = fmts[i].format;
            ci.imageColorSpace = fmts[i].colorSpace;
            break;
        }
    /* The game paces itself (vblank emulation): presenting must not block
     * it. Horizon's immediate mode does not tear (nvnflinger composes). */
    for (i = 0; i < nm; i++)
        if (modes[i] == VK_PRESENT_MODE_IMMEDIATE_KHR) mode = modes[i];
    for (i = 0; i < nm && mode == VK_PRESENT_MODE_FIFO_KHR; i++)
        if (modes[i] == VK_PRESENT_MODE_MAILBOX_KHR) mode = modes[i];
    s_sc_extent = caps.currentExtent;
    if (s_sc_extent.width == 0xFFFFFFFFu) {
        s_sc_extent.width = 1280;
        s_sc_extent.height = 720;
    }
    ci.surface = s_surface;
    ci.minImageCount = caps.minImageCount < 3 ? 3 : caps.minImageCount;
    if (caps.maxImageCount && ci.minImageCount > caps.maxImageCount)
        ci.minImageCount = caps.maxImageCount;
    ci.imageFormat = s_sc_format;
    ci.imageExtent = s_sc_extent;
    ci.imageArrayLayers = 1;
    ci.imageUsage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    ci.preTransform = caps.currentTransform;
    ci.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    ci.presentMode = mode;
    ci.clipped = VK_TRUE;
    ci.oldSwapchain = s_swapchain;
    {
        VkSwapchainKHR sc;
        if (vkCreateSwapchainKHR(s_dev, &ci, NULL, &sc) != VK_SUCCESS)
            return 0;
        if (s_swapchain)
            vkDestroySwapchainKHR(s_dev, s_swapchain, NULL);
        s_swapchain = sc;
    }
    for (i = 0; i < 8; i++)
        if (s_sc_views[i]) {
            vkDestroyImageView(s_dev, s_sc_views[i], NULL);
            s_sc_views[i] = VK_NULL_HANDLE;
        }
    s_sc_count = 8;
    vkGetSwapchainImagesKHR(s_dev, s_swapchain, &s_sc_count, s_sc_images);
    for (i = 0; i < s_sc_count; i++) {
        VkImageViewCreateInfo vi = { VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
        vi.image = s_sc_images[i];
        vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
        vi.format = s_sc_format;
        vi.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        vi.subresourceRange.levelCount = 1;
        vi.subresourceRange.layerCount = 1;
        if (vkCreateImageView(s_dev, &vi, NULL, &s_sc_views[i]) != VK_SUCCESS)
            s_sc_views[i] = VK_NULL_HANDLE;     /* that image falls back to the blit */
    }
    fprintf(stderr, "  [VK] swapchain %ux%u, %u images, format %d, present mode %d\n",
            s_sc_extent.width, s_sc_extent.height, s_sc_count, s_sc_format, mode);
    return 1;
}

static int ready(void)
{
    VkApplicationInfo ai = { VK_STRUCTURE_TYPE_APPLICATION_INFO };
    VkInstanceCreateInfo ici = { VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO };
    const char *iext[8];
    uint32_t niext = 0, n, i;
    VkPhysicalDevice pds[8];
    VkPhysicalDeviceProperties pp;
    VkQueueFamilyProperties qf[8];
    float prio = 1.0f;
    VkDeviceQueueCreateInfo qci = { VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO };
    VkDeviceCreateInfo dci = { VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO };
    VkPhysicalDeviceFeatures2 f2 = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2 };
    VkPhysicalDeviceVulkan13Features f13 = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES };
    VkPhysicalDeviceVertexInputDynamicStateFeaturesEXT fvi =
        { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VERTEX_INPUT_DYNAMIC_STATE_FEATURES_EXT };
    VkPhysicalDeviceExtendedDynamicStateFeaturesEXT feds =
        { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTENDED_DYNAMIC_STATE_FEATURES_EXT };
    VkPhysicalDeviceFeatures have;
    VkPhysicalDeviceFragmentDensityMapFeaturesEXT fdm =
        { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_DENSITY_MAP_FEATURES_EXT };
    VkPhysicalDeviceMultiviewFeatures mv = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MULTIVIEW_FEATURES };
    VkPhysicalDeviceFragmentDensityMapOffsetFeaturesEXT offset =
        { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_DENSITY_MAP_OFFSET_FEATURES_EXT };
    const char *dext[6];
    uint32_t nfdm_ext = 0;
    uint32_t ndext = 0;
    const char *layers[1];
    uint32_t nlayers = 0;

    if (s_state)
        return s_state > 0;
    s_state = -1;
    s_trace = getenv("RECOMP_GL_TRACE") != NULL;
    {
        const char *e = getenv("RECOMP_VK_TRACE");
        s_vtrace = e ? atoi(e) : 0;
    }
    nv2a_shader_vk = 1;
    glslang_initialize_process();

    /* RECOMP_XR=1: the OpenXR runtime makes the instance and device below,
     * and the headset takes the pictures (no window). */
    if (nvkxr_wanted()) {
#if defined(NV2A_VK_XR)
        nvkxr_prepare();
#endif
        if (nvkxr_wanted())
            fprintf(stderr, "  [VK] OpenXR: the runtime makes the Vulkan device; no window\n");
    }
    iext[niext++] = VK_KHR_SURFACE_EXTENSION_NAME;
#if defined(__SWITCH__)
    iext[niext++] = VK_NN_VI_SURFACE_EXTENSION_NAME;
#else
    {
        const char *e = getenv("RECOMP_VK_HEADLESS");
        const char *drv = getenv("SDL_VIDEODRIVER");
        s_headless = (e && *e == '1') || (drv && !strcmp(drv, "offscreen")) || nvkxr_wanted();
        if (!s_headless) {
            if (SDL_InitSubSystem(SDL_INIT_VIDEO) != 0) {
                s_headless = 1;
            } else {
                s_win = SDL_CreateWindow("NV2A (Vulkan)", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                         1280, 720, SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE);
                if (!s_win) {
                    s_headless = 1;
                } else {
                    unsigned int ne = 0;
                    const char *names[8];
                    SDL_Vulkan_GetInstanceExtensions(s_win, &ne, NULL);
                    if (ne > 6) ne = 6;
                    SDL_Vulkan_GetInstanceExtensions(s_win, &ne, names);
                    niext = 0;
                    for (i = 0; i < ne; i++)
                        iext[niext++] = names[i];
                }
            }
        }
        if (s_headless)
            niext = 0;
    }
    {
        const char *v = getenv("RECOMP_VK_VALIDATION");
        if (v && *v == '1')
            layers[nlayers++] = "VK_LAYER_KHRONOS_validation";
    }
#endif
    ai.pApplicationName = "nfsu2x";
    ai.pEngineName = "xboxrecomp";
    ai.apiVersion = VK_API_VERSION_1_3;
    ici.pApplicationInfo = &ai;
    ici.enabledExtensionCount = niext;
    ici.ppEnabledExtensionNames = iext;
    ici.enabledLayerCount = nlayers;
    ici.ppEnabledLayerNames = layers;
#if defined(NV2A_VK_XR)
    if (nvkxr_wanted()) {
        if (nvkxr_create_instance(&ici, &s_inst) != VK_SUCCESS) {
            LOGE("xrCreateVulkanInstanceKHR failed\n");
            return 0;
        }
    } else
#endif
    if (vkCreateInstance(&ici, NULL, &s_inst) != VK_SUCCESS) {
        LOGE("vkCreateInstance failed\n");
        return 0;
    }
    n = 8;
    if (vkEnumeratePhysicalDevices(s_inst, &n, pds) != VK_SUCCESS || !n) {
        LOGE("no Vulkan device\n");
        return 0;
    }
    s_pd = pds[0];
#if defined(NV2A_VK_XR)
    if (nvkxr_wanted()) {
        s_pd = nvkxr_physical_device(s_inst);       /* the GPU the headset uses */
        if (!s_pd) {
            LOGE("the OpenXR runtime named no Vulkan device\n");
            return 0;
        }
    }
#endif
    vkGetPhysicalDeviceProperties(s_pd, &pp);
    fprintf(stderr, "  [VK] %s, Vulkan %u.%u.%u\n", pp.deviceName, VK_API_VERSION_MAJOR(pp.apiVersion),
            VK_API_VERSION_MINOR(pp.apiVersion), VK_API_VERSION_PATCH(pp.apiVersion));
    s_ubo_align = pp.limits.minUniformBufferOffsetAlignment;
    s_ubo_range = pp.limits.maxUniformBufferRange;
    {
        const char *e = getenv("RECOMP_GL_SCALE");
        double k = e ? strtod(e, NULL) : 1.0;
        uint32_t m = pp.limits.maxImageDimension2D;
        if (pp.limits.maxFramebufferWidth < m) m = pp.limits.maxFramebufferWidth;
        if (pp.limits.maxFramebufferHeight < m) m = pp.limits.maxFramebufferHeight;
        s_max_size = m ? m : 4096;
        if (!(k > 0.0)) k = 1.0;                    /* unset, 0 or garbage */
        s_scale = k < 0.5 ? 0.5 : k > 4.0 ? 4.0 : k;
        e = getenv("RECOMP_VK_SQUARE");
        s_square_env = xbox_video_widescreen() && !(e && *e == '0');
        e = getenv("RECOMP_GL_SCALE_X");
        k = e ? strtod(e, NULL) : 0.0;
        if (k > 0.0)
            s_square_env = 0;
        s_square = s_square_env && nv2a_vk_square;
        if (k > 0.0)
            s_xratio = (k < 0.5 ? 0.5 : k > 4.0 * 4.0 / 3.0 ? 4.0 * 4.0 / 3.0 : k) / s_scale;
        s_scale_x = s_scale * s_xratio;
        if (s_scale != 1.0 || s_scale_x != 1.0 || s_square)
            fprintf(stderr, "  [VK] rendering at %g x %g (RECOMP_GL_SCALE[_X])%s, surfaces up to %u\n",
                    s_scale_x, s_scale, s_square ? ", square pixels" : "", s_max_size);
    }
    if (s_ubo_align < 16) s_ubo_align = 16;
    vkGetPhysicalDeviceMemoryProperties(s_pd, &s_memprops);
    vkGetPhysicalDeviceFeatures(s_pd, &have);
    s_have_bc = have.textureCompressionBC;
    s_have_depth_clamp = have.depthClamp;
    {
        const char *e = getenv("RECOMP_VK_MIPS");
        s_mips = !(e && *e == '0');
        e = getenv("RECOMP_VK_ANISO");
        if (e)
            s_aniso = (float)atof(e);
        e = getenv("RECOMP_VK_LOD_BIAS");
        if (e)
            s_lod_bias = (float)atof(e);
        if (s_lod_bias < -pp.limits.maxSamplerLodBias) s_lod_bias = -pp.limits.maxSamplerLodBias;
        if (s_lod_bias > pp.limits.maxSamplerLodBias) s_lod_bias = pp.limits.maxSamplerLodBias;
        if (!have.samplerAnisotropy || !s_mips || !(s_aniso > 1.0f))
            s_aniso = 1.0f;
        if (s_aniso > pp.limits.maxSamplerAnisotropy)
            s_aniso = pp.limits.maxSamplerAnisotropy;
    }
    nv2a_shader_depth_clamp = s_have_depth_clamp;
    {
        VkFormatProperties fp;
        vkGetPhysicalDeviceFormatProperties(s_pd, VK_FORMAT_D24_UNORM_S8_UINT, &fp);
        if (!(fp.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT))
            s_depth_fmt = VK_FORMAT_D32_SFLOAT_S8_UINT;
        {
            const char *e = getenv("RECOMP_GL_DXT");
            if (e && *e == '0')
                s_have_bc = 0;
        }
    }

    n = 8;
    vkGetPhysicalDeviceQueueFamilyProperties(s_pd, &n, qf);
    for (s_qfam = 0; s_qfam < n; s_qfam++)
        if (qf[s_qfam].queueFlags & VK_QUEUE_GRAPHICS_BIT)
            break;
    if (s_qfam == n) {
        LOGE("no graphics queue\n");
        return 0;
    }

#if defined(__SWITCH__)
    {
        NWindow *win = nwindowGetDefault();
        VkViSurfaceCreateInfoNN sci = { VK_STRUCTURE_TYPE_VI_SURFACE_CREATE_INFO_NN };
        nwindowSetDimensions(win, 1280, 720);
        sci.window = win;
        if (vkCreateViSurfaceNN(s_inst, &sci, NULL, &s_surface) != VK_SUCCESS) {
            LOGE("vkCreateViSurfaceNN failed\n");
            return 0;
        }
    }
#else
    if (!s_headless && !SDL_Vulkan_CreateSurface(s_win, s_inst, &s_surface)) {
        LOGE("SDL_Vulkan_CreateSurface: %s\n", SDL_GetError());
        s_headless = 1;
    }
#endif

    qci.queueFamilyIndex = s_qfam;
    qci.queueCount = 1;
    qci.pQueuePriorities = &prio;
    f13.dynamicRendering = VK_TRUE;
    fvi.vertexInputDynamicState = VK_TRUE;
    feds.extendedDynamicState = VK_TRUE;
    f13.pNext = &fvi;
    f2.pNext = &f13;
    f2.features.textureCompressionBC = s_have_bc ? VK_TRUE : VK_FALSE;
    f2.features.depthClamp = s_have_depth_clamp ? VK_TRUE : VK_FALSE;
    f2.features.samplerAnisotropy = s_aniso > 1.0f ? VK_TRUE : VK_FALSE;
    if (!s_headless)
        dext[ndext++] = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
    dext[ndext++] = VK_KHR_PUSH_DESCRIPTOR_EXTENSION_NAME;
    dext[ndext++] = VK_EXT_VERTEX_INPUT_DYNAMIC_STATE_EXTENSION_NAME;
    {
        const char *e = getenv("RECOMP_XR_MULTIVIEW");
        if (nvkxr_wanted() && e && !strcmp(e, "1")) {
            VkPhysicalDeviceFeatures2 q = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2 };
            VkPhysicalDeviceMultiviewProperties mp = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MULTIVIEW_PROPERTIES };
            VkPhysicalDeviceProperties2 p = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2 };
            q.pNext = &mv;
            p.pNext = &mp;
            vkGetPhysicalDeviceFeatures2(s_pd, &q);
            vkGetPhysicalDeviceProperties2(s_pd, &p);
            s_mv_enabled = mv.multiview && mp.maxMultiviewViewCount >= 2
                && pp.limits.maxPushConstantsSize >= NV2A_MULTIVIEW_PUSH_BYTES;
            if (s_mv_enabled) {
                mv.multiviewGeometryShader = mv.multiviewTessellationShader = VK_FALSE;
                fvi.pNext = &mv;
            }
            fprintf(stderr, "[vr-multiview] %s; views=%u push constants=%u (needs 128)\n",
                    s_mv_enabled ? "supported" : "unsupported; multipass fallback",
                    mp.maxMultiviewViewCount, pp.limits.maxPushConstantsSize);
        }
    }
    /* Opt in only after checking the extension, features and actual map format.
     * No forced injection layer or OpenXR swapchain profile is involved. */
    {
        const char *e = getenv("RECOMP_XR_FOVEATION");
        if (nvkxr_wanted() && e && (!strcmp(e, "1") || !strcmp(e, "2"))) {
            uint32_t ne = 0, j;
            int ext = 0, offset_ext = 0;
            s_fdm_gaze_requested = !strcmp(e, "2");
            VkExtensionProperties *ep = NULL;
            if (vkEnumerateDeviceExtensionProperties(s_pd, NULL, &ne, NULL) == VK_SUCCESS && ne)
                ep = calloc(ne, sizeof *ep);
            if (ep && vkEnumerateDeviceExtensionProperties(s_pd, NULL, &ne, ep) == VK_SUCCESS)
                for (j = 0; j < ne; j++) {
                    if (!strcmp(ep[j].extensionName, VK_EXT_FRAGMENT_DENSITY_MAP_EXTENSION_NAME)) ext = 1;
                    if (!strcmp(ep[j].extensionName, VK_EXT_FRAGMENT_DENSITY_MAP_OFFSET_EXTENSION_NAME)) offset_ext = 1;
                }
            free(ep);
            if (ext) {
                VkPhysicalDeviceFeatures2 q = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2 };
                VkPhysicalDeviceProperties2 p = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2 };
                VkPhysicalDeviceFragmentDensityMapPropertiesEXT props =
                    { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_DENSITY_MAP_PROPERTIES_EXT };
                VkPhysicalDeviceFragmentDensityMapOffsetPropertiesEXT op =
                    { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_DENSITY_MAP_OFFSET_PROPERTIES_EXT };
                VkFormatProperties fp;
                if (offset_ext && s_fdm_gaze_requested && s_mv_enabled) {
                    fdm.pNext = &offset;
                    props.pNext = &op;
                }
                q.pNext = &fdm;
                p.pNext = &props;
                vkGetPhysicalDeviceFeatures2(s_pd, &q);
                vkGetPhysicalDeviceProperties2(s_pd, &p);
                vkGetPhysicalDeviceFormatProperties(s_pd, VK_FORMAT_R32G32_SFLOAT, &fp);
                s_fdm_texel = props.minFragmentDensityTexelSize;
                s_fdm_enabled = fdm.fragmentDensityMap && fdm.fragmentDensityMapNonSubsampledImages
                    && (fp.optimalTilingFeatures & VK_FORMAT_FEATURE_FRAGMENT_DENSITY_MAP_BIT_EXT)
                    && (fp.optimalTilingFeatures & VK_FORMAT_FEATURE_TRANSFER_DST_BIT)
                    && s_fdm_texel.width && s_fdm_texel.height;
                if (s_fdm_enabled) {
                    fdm.fragmentDensityMapDynamic = VK_FALSE;
                    fdm.pNext = s_mv_enabled ? &mv : NULL;
                    fvi.pNext = &fdm;
                    dext[ndext++] = VK_EXT_FRAGMENT_DENSITY_MAP_EXTENSION_NAME;
                    nfdm_ext++;
                    s_fdm_offset_granularity = op.fragmentDensityOffsetGranularity;
                    s_fdm_offset_enabled = offset.fragmentDensityMapOffset
                        && s_fdm_offset_granularity.width && s_fdm_offset_granularity.height;
                    if (s_fdm_offset_enabled) {
                        offset.pNext = fdm.pNext;
                        fdm.pNext = &offset;
                        dext[ndext++] = VK_EXT_FRAGMENT_DENSITY_MAP_OFFSET_EXTENSION_NAME;
                        nfdm_ext++;
                    }
                }
            }
            fprintf(stderr, "[vr-foveation] %s (native fixed map, non-subsampled R32G32)\n",
                    s_fdm_enabled ? "supported" : "unsupported; full-quality fallback");
        }
    }
    if (s_fdm_enabled)
        fprintf(stderr, "[vr-foveation] %s; native offset granularity %ux%u\n",
                s_fdm_offset_enabled ? "gaze-aware multiview offsets available" : "fixed forward fallback/profile",
                s_fdm_offset_granularity.width, s_fdm_offset_granularity.height);
    dci.pNext = &f2;
    dci.queueCreateInfoCount = 1;
    dci.pQueueCreateInfos = &qci;
    dci.enabledExtensionCount = ndext;
    dci.ppEnabledExtensionNames = dext;
    (void)feds;
    for (;;) {
        VkResult result;
#if defined(NV2A_VK_XR)
        if (nvkxr_wanted())
            result = nvkxr_create_device(s_pd, &dci, &s_dev);
        else
#endif
            result = vkCreateDevice(s_pd, &dci, NULL, &s_dev);
        if (result == VK_SUCCESS)
            break;
        if (s_fdm_enabled) {
            /* An advertised optional feature must not prevent the baseline
             * renderer from starting (for example through a runtime layer). */
            s_fdm_enabled = s_fdm_offset_enabled = 0;
            fvi.pNext = s_mv_enabled ? &mv : NULL;
            ndext -= nfdm_ext;
            dci.enabledExtensionCount = ndext;
            fprintf(stderr, "[vr-foveation] device rejected density map (%d); full-quality fallback\n", result);
            continue;
        }
        if (s_mv_enabled) {
            s_mv_enabled = 0;
            fvi.pNext = NULL;
            fprintf(stderr, "[vr-multiview] device rejected multiview (%d); multipass fallback\n", result);
            continue;
        }
        LOGE("Vulkan device creation failed (%d; needs push descriptors, dynamic vertex input, Vulkan 1.3)\n", result);
        return 0;
    }
    if (s_fdm_offset_enabled) {
        p_end_rendering2 = (PFN_vkCmdEndRendering2EXT)vkGetDeviceProcAddr(s_dev, "vkCmdEndRendering2EXT");
        if (!p_end_rendering2) {
            s_fdm_offset_enabled = 0;
            fprintf(stderr, "[vr-foveation] dynamic-rendering offsets unavailable; fixed forward fallback\n");
        }
    }
    vkGetDeviceQueue(s_dev, s_qfam, 0, &s_queue);
    s_ts_period = pp.limits.timestampPeriod;
    s_ts_bits = qf[s_qfam].timestampValidBits;
#define GET(p, name) p = (void *)vkGetDeviceProcAddr(s_dev, name); if (!p) { LOGE("missing %s\n", name); return 0; }
    GET(p_push_desc, "vkCmdPushDescriptorSetKHR");
    GET(p_vertex_input, "vkCmdSetVertexInputEXT");
    GET(p_begin_rendering, "vkCmdBeginRendering");
    GET(p_end_rendering, "vkCmdEndRendering");
    GET(p_cull_mode, "vkCmdSetCullMode");
    GET(p_front_face, "vkCmdSetFrontFace");
    GET(p_topology, "vkCmdSetPrimitiveTopology");
    GET(p_depth_test, "vkCmdSetDepthTestEnable");
    GET(p_depth_write, "vkCmdSetDepthWriteEnable");
    GET(p_depth_op, "vkCmdSetDepthCompareOp");
    GET(p_stencil_test, "vkCmdSetStencilTestEnable");
    GET(p_stencil_op, "vkCmdSetStencilOp");
#undef GET

    if (!s_headless && !create_swapchain()) {
        LOGE("swapchain creation failed; running headless\n");
        s_headless = 1;
    }

    {
        VkDescriptorSetLayoutBinding b[7];
        VkDescriptorSetLayoutCreateInfo lci = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO };
        VkPipelineLayoutCreateInfo pli = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
        VkPipelineCacheCreateInfo pci = { VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO };
        memset(b, 0, sizeof b);
        for (i = 0; i < 7; i++) {
            b[i].binding = i;
            b[i].descriptorCount = 1;
            b[i].descriptorType = i < 2 || i == 6 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                                                  : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            b[i].stageFlags = i == 0 || i == 6 ? VK_SHADER_STAGE_VERTEX_BIT
                                               : VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        lci.flags = VK_DESCRIPTOR_SET_LAYOUT_CREATE_PUSH_DESCRIPTOR_BIT_KHR;
        lci.bindingCount = 7;
        lci.pBindings = b;
        if (vkCreateDescriptorSetLayout(s_dev, &lci, NULL, &s_dsl) != VK_SUCCESS)
            return 0;
        pli.setLayoutCount = 1;
        pli.pSetLayouts = &s_dsl;
        {
            /* RECOMP_STEREO_PROBE: the eye block (gl_vsh.c nv2a_eye). */
            static const VkPushConstantRange eye = { VK_SHADER_STAGE_VERTEX_BIT, 0, NV2A_EYE_PUSH_BYTES };
            if (st_on()) {
                nv2a_shader_stereo = 1;
                pli.pushConstantRangeCount = 1;
                pli.pPushConstantRanges = &eye;
            }
        }
        if (vkCreatePipelineLayout(s_dev, &pli, NULL, &s_layout) != VK_SUCCESS)
            return 0;
        if (s_mv_enabled) {
            VkPushConstantRange eyes = { VK_SHADER_STAGE_VERTEX_BIT, 0, NV2A_MULTIVIEW_PUSH_BYTES };
            pli.pushConstantRangeCount = 1;
            pli.pPushConstantRanges = &eyes;
            if (vkCreatePipelineLayout(s_dev, &pli, NULL, &s_mv_layout) != VK_SUCCESS) {
                s_mv_enabled = 0;
                fprintf(stderr, "[vr-multiview] layout failed; multipass fallback\n");
            }
        }
        {
            char path[256];
            size_t n = 0;
            void *d = cache_path(path, sizeof path, "vkpipecache.bin") ? read_file(path, &n) : NULL;
            pci.initialDataSize = n;
            pci.pInitialData = d;
            if (vkCreatePipelineCache(s_dev, &pci, NULL, &s_pcache) != VK_SUCCESS) {
                pci.initialDataSize = 0;       /* another driver's or a damaged file */
                pci.pInitialData = NULL;
                vkCreatePipelineCache(s_dev, &pci, NULL, &s_pcache);
            }
            if (n)
                fprintf(stderr, "  [VK] pipeline cache: %u KB from %s\n", (unsigned)(n >> 10), path);
            free(d);
        }
    }

    for (i = 0; i < VK_FRAMES; i++) {
        Frame *f = &s_fr[i];
        VkCommandPoolCreateInfo cpi = { VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO };
        VkCommandBufferAllocateInfo cai = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO };
        VkFenceCreateInfo fci = { VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
        VkSemaphoreCreateInfo sci = { VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO };
        VkBufferCreateInfo bci = { VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO };
        VkMemoryRequirements rq;
        cpi.queueFamilyIndex = s_qfam;
        vkCreateCommandPool(s_dev, &cpi, NULL, &f->pool);
        cai.commandPool = f->pool;
        cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cai.commandBufferCount = 1;
        vkAllocateCommandBuffers(s_dev, &cai, &f->cb);
        vkCreateFence(s_dev, &fci, NULL, &f->fence);
        vkCreateSemaphore(s_dev, &sci, NULL, &f->acquired);
        vkCreateSemaphore(s_dev, &sci, NULL, &f->rendered);
        bci.size = RING_BYTES;
        bci.usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT |
                    VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                    VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        if (vkCreateBuffer(s_dev, &bci, NULL, &f->ring) != VK_SUCCESS)
            return 0;
        vkGetBufferMemoryRequirements(s_dev, f->ring, &rq);
        f->ring_mem = alloc_mem(rq, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        if (!f->ring_mem || vkBindBufferMemory(s_dev, f->ring, f->ring_mem, 0) != VK_SUCCESS ||
            vkMapMemory(s_dev, f->ring_mem, 0, RING_BYTES, 0, (void **)&f->ring_ptr) != VK_SUCCESS) {
            LOGE("frame ring allocation failed\n");
            return 0;
        }
    }
    s_fi = 0;
    frame_begin();
    if (!make_image(1, 1, VK_FORMAT_B8G8R8A8_UNORM,
                    VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                    VK_IMAGE_ASPECT_COLOR_BIT, &s_dummy_img, &s_dummy_view, &s_dummy_mem))
        return 0;
    clear_image_color(s_dummy_img, 0, 0, 0, 0);
    if (!make_image_n(1, 1, 6, VK_FORMAT_B8G8R8A8_UNORM,
                      VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                      VK_IMAGE_ASPECT_COLOR_BIT, &s_dummy_cube_img, &s_dummy_cube_view,
                      &s_dummy_cube_mem))
        return 0;
    clear_image_color(s_dummy_cube_img, 0, 0, 0, 0);
    s_state = 1;
    fprintf(stderr, "  [VK] ready%s: BC %s, depth %s, depth clamp %s, UBO align %u,"
            " mips %s (bias %g), aniso %gx, FXAA %s\n",
            s_headless ? " (headless)" : "", s_have_bc ? "yes" : "no",
            s_depth_fmt == VK_FORMAT_D24_UNORM_S8_UINT ? "D24S8" : "D32S8",
            s_have_depth_clamp ? "yes" : "no", (unsigned)s_ubo_align,
            s_mips ? "yes" : "no", s_lod_bias, s_aniso, fxaa_on() ? "on" : "off");
#if defined(NV2A_VK_XR)
    if (nvkxr_wanted()) {
        Nv2aVkXrCore core = { s_inst, s_pd, s_dev, s_queue, s_qfam };
        nvkxr_start(&core);
        if (s_ts_bits) {
            VkQueryPoolCreateInfo qpi = { VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO };
            qpi.queryType = VK_QUERY_TYPE_TIMESTAMP;
            qpi.queryCount = 6;
            for (i = 0; i < VK_FRAMES; i++)
                if (vkCreateQueryPool(s_dev, &qpi, NULL, &s_fr[i].tq) != VK_SUCCESS)
                    s_fr[i].tq = VK_NULL_HANDLE;
        }
    }
#endif
    prewarm();
    return 1;
}

/* Submit recorded work and wait, then keep recording in the same frame. */
static int flush_frame_wait(unsigned reason)
{
    int preserve_recorded_data = reason == ST_FLUSH_SEMAPHORE_SYNC;
    VkSubmitInfo si = { VK_STRUCTURE_TYPE_SUBMIT_INFO };
    VkCommandBufferBeginInfo bi = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
    VkResult result;

    end_rendering();
    s_rt = NULL;
    result = vkEndCommandBuffer(s_cb);
    if (result != VK_SUCCESS) {
        LOGE("semaphore/frame flush: vkEndCommandBuffer failed (%d)\n", (int)result);
        s_state = -1;
        return 0;
    }
    si.commandBufferCount = 1;
    si.pCommandBuffers = &s_cb;
    nv2a_vk_queue_lock();
    result = vkQueueSubmit(s_queue, 1, &si, s_f->fence);
    nv2a_vk_queue_unlock();
    if (result != VK_SUCCESS) {
        LOGE("semaphore/frame flush: vkQueueSubmit failed (%d)\n", (int)result);
        s_state = -1;
        return 0; /* Never wait on a fence for a submission that failed. */
    }
    result = vkWaitForFences(s_dev, 1, &s_f->fence, VK_TRUE, UINT64_MAX);
    if (result != VK_SUCCESS) {
        LOGE("semaphore/frame flush: vkWaitForFences failed (%d)\n", (int)result);
        s_state = -1;
        return 0;
    }
    result = vkResetFences(s_dev, 1, &s_f->fence);
    if (result != VK_SUCCESS) {
        LOGE("semaphore/frame flush: vkResetFences failed (%d)\n", (int)result);
        s_state = -1;
        return 0;
    }
    /* A guest semaphore release needs completed GPU work, not recycled CPU
     * uploads. Stereo replay still refers to those ring offsets and to any
     * deferred resources recorded earlier in this frame. Keep both alive;
     * ring exhaustion and explicit readback still use the existing reset. */
    if (!preserve_recorded_data) {
        garbage_free(s_f);
        s_f->ring_off = 0;
    }
    result = vkResetCommandPool(s_dev, s_f->pool, 0);
    if (result != VK_SUCCESS) {
        LOGE("semaphore/frame flush: vkResetCommandPool failed (%d)\n", (int)result);
        s_state = -1;
        return 0;
    }
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    result = vkBeginCommandBuffer(s_cb, &bi);
    if (result != VK_SUCCESS) {
        LOGE("semaphore/frame flush: vkBeginCommandBuffer failed (%d)\n", (int)result);
        s_state = -1;
        return 0;
    }
    s_cb_gen++;
    s_dyn_valid = 0;
    if (!preserve_recorded_data)
        s_flush_seq++;
    if (reason < ST_FLUSH_KINDS)
        s_flush_count[reason]++;
    return 1;
}

/* Publish guest completion only after all prior recorded Vulkan work has
 * completed. Re-record into the same frame slot for subsequent methods. */
static int vk_semaphore_sync(void)
{
    if (s_state == 0)
        return 1; /* Renderer has not recorded any work yet. */
    if (s_state < 0 || !s_f || s_cb == VK_NULL_HANDLE)
        return 0;
    pend_flush();
    if (s_state < 0)
        return 0;
    return flush_frame_wait(ST_FLUSH_SEMAPHORE_SYNC);
}

/* ── Render state ─────────────────────────────────────────────────── */

static float byte_f(uint32_t v, int shift) { return (float)((v >> shift) & 0xFF) / 255.0f; }
static void argb_vec4(uint32_t v, float out[4])
{
    out[0] = byte_f(v, 16); out[1] = byte_f(v, 8);
    out[2] = byte_f(v, 0);  out[3] = byte_f(v, 24);
}

static VkCompareOp cmp_op(uint32_t v, uint32_t dflt)
{
    if (!v) v = dflt;
    if (v < 0x200 || v > 0x207) v = dflt;
    return (VkCompareOp)(v - 0x200);
}

static VkStencilOp stencil_op(uint32_t v)
{
    switch (v) {
    case 0x1E01: return VK_STENCIL_OP_REPLACE;
    case 0x1E02: return VK_STENCIL_OP_INCREMENT_AND_CLAMP;
    case 0x1E03: return VK_STENCIL_OP_DECREMENT_AND_CLAMP;
    case 0x150A: return VK_STENCIL_OP_INVERT;
    case 0x8507: return VK_STENCIL_OP_INCREMENT_AND_WRAP;
    case 0x8508: return VK_STENCIL_OP_DECREMENT_AND_WRAP;
    default: return VK_STENCIL_OP_KEEP;         /* KEEP, and 0 (never set) */
    }
}

/* Dynamic state for a draw, set only when it changed. */
typedef struct {
    uint32_t cull, cullmode, front, topo;
    uint32_t dtest, dwrite, dop;
    uint32_t stest, sfail, szfail, spass, sop, smask, swrite, sref;
    uint32_t bcolor;
} DynState;
static DynState s_dyn;
static void dyn_apply(const DynState *dp);

static void apply_dynamic(const uint32_t *r, int has_depth, VkPrimitiveTopology topo)
{
    DynState d;
    memset(&d, 0, sizeof d);
    d.cull = r[0x308 / 4] != 0;
    d.cullmode = r[0x39C / 4];
    d.front = r[0x3A0 / 4];
    d.topo = (uint32_t)topo;
    d.dtest = has_depth && r[0x30C / 4];
    d.dwrite = has_depth && r[0x35C / 4];
    d.dop = r[0x354 / 4];
    d.stest = has_depth && r[0x32C / 4];
    if (d.stest) {
        d.sfail = r[0x370 / 4]; d.szfail = r[0x374 / 4]; d.spass = r[0x378 / 4];
        d.sop = r[0x364 / 4]; d.smask = r[0x36C / 4] & 0xFF; d.swrite = r[0x360 / 4] & 0xFF;
        d.sref = r[0x368 / 4] & 0xFF;
    }
    d.bcolor = r[0x34C / 4];
    dyn_apply(&d);
}

/* Dynamic state d, set where it differs from what is set (all of it when
 * s_dyn_valid is 0). */
static void dyn_apply(const DynState *dp)
{
    DynState d = *dp;
    if (s_dyn_valid && !memcmp(&d, &s_dyn, sizeof d))
        return;
    if (!s_dyn_valid || d.cull != s_dyn.cull || d.cullmode != s_dyn.cullmode) {
        VkCullModeFlags cm = VK_CULL_MODE_NONE;
        if (d.cull)
            cm = d.cullmode == 0x404 ? VK_CULL_MODE_FRONT_BIT
               : d.cullmode == 0x408 ? VK_CULL_MODE_FRONT_AND_BACK : VK_CULL_MODE_BACK_BIT;
        p_cull_mode(s_cb, cm);
    }
    if (!s_dyn_valid || d.front != s_dyn.front)
        /* NV2A winding is as seen on screen, rows top-first -- Vulkan's
         * framebuffer orientation, so CW is CW. nv2a_gl swaps because its
         * window y runs the other way. Swapped here too, every culled draw
         * (29 a frame in the main menu: headlight glass, grille) lost its
         * front faces and kept its back ones. */
        p_front_face(s_cb, d.front == 0x901 ? VK_FRONT_FACE_COUNTER_CLOCKWISE : VK_FRONT_FACE_CLOCKWISE);
    if (!s_dyn_valid || d.topo != s_dyn.topo)
        p_topology(s_cb, (VkPrimitiveTopology)d.topo);
    if (!s_dyn_valid || d.dtest != s_dyn.dtest) p_depth_test(s_cb, d.dtest);
    if (!s_dyn_valid || d.dwrite != s_dyn.dwrite) p_depth_write(s_cb, d.dwrite);
    if (!s_dyn_valid || d.dop != s_dyn.dop) p_depth_op(s_cb, cmp_op(d.dop, 0x203));
    if (!s_dyn_valid || d.stest != s_dyn.stest) p_stencil_test(s_cb, d.stest);
    if (!s_dyn_valid || memcmp(&d.sfail, &s_dyn.sfail, 7 * sizeof(uint32_t))) {
        p_stencil_op(s_cb, VK_STENCIL_FACE_FRONT_AND_BACK, stencil_op(d.sfail), stencil_op(d.spass),
                     stencil_op(d.szfail), cmp_op(d.sop, 0x207));
        vkCmdSetStencilCompareMask(s_cb, VK_STENCIL_FACE_FRONT_AND_BACK, d.smask);
        vkCmdSetStencilWriteMask(s_cb, VK_STENCIL_FACE_FRONT_AND_BACK, d.swrite);
        vkCmdSetStencilReference(s_cb, VK_STENCIL_FACE_FRONT_AND_BACK, d.sref);
    }
    if (!s_dyn_valid || d.bcolor != s_dyn.bcolor) {
        float bc[4];
        argb_vec4(d.bcolor, bc);
        vkCmdSetBlendConstants(s_cb, bc);
    }
    s_dyn = d;
    s_dyn_valid = 1;
}

static void psh_key(const uint32_t *r, Nv2aPshKey *k)
{
    int i;
    memset(k, 0, sizeof *k);
    for (i = 0; i < 8; i++) {
        k->color_icw[i] = r[0xAC0 / 4 + i];
        k->color_ocw[i] = r[0x1E40 / 4 + i];
        k->alpha_icw[i] = r[0x260 / 4 + i];
        k->alpha_ocw[i] = r[0xAA0 / 4 + i];
    }
    k->control = r[0x1E60 / 4];
    k->final0 = r[0x288 / 4];
    k->final1 = r[0x28C / 4];
    k->shader_program = r[0x1E70 / 4];
    k->other_input = r[0x1E78 / 4];
}

static uint32_t zmax_of(const uint32_t *r)
{
    return (((r[0x208 / 4] >> 4) & 0xF) == 1) ? 0xFFFFu : 0xFFFFFFu;
}

/* NV097 primitive -> Vulkan topology and (possibly rewritten) indices. */
static uint32_t *s_prim_idx;
static size_t    s_prim_cap;

static int prim_indices(const Nv2aRawBatch *b, const uint32_t **idx, uint32_t *n,
                        VkPrimitiveTopology *topo, uint32_t *cls)
{
    uint32_t i, m = 0;
    *idx = b->indices;
    *n = b->index_count;
    switch (b->prim) {
    case 1: *topo = VK_PRIMITIVE_TOPOLOGY_POINT_LIST; *cls = 0; return 1;
    case 2: *topo = VK_PRIMITIVE_TOPOLOGY_LINE_LIST; *cls = 1; return 1;
    case 4: *topo = VK_PRIMITIVE_TOPOLOGY_LINE_STRIP; *cls = 1; return 1;
    case 5: *topo = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST; *cls = 2; return 1;
    case 6: case 9: *topo = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP; *cls = 2; return 1;
    case 7: case 10: *topo = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN; *cls = 2; return 1;
    case 3:                                      /* LINE_LOOP: strip + first */
    case 8: {                                    /* QUADS -> triangles */
        size_t need = b->prim == 3 ? (size_t)b->index_count + 1 : (size_t)b->index_count / 4 * 6;
        if (need > s_prim_cap) {
            free(s_prim_idx);
            s_prim_cap = need + 1024;
            s_prim_idx = (uint32_t *)malloc(s_prim_cap * 4);
        }
        if (!s_prim_idx) { *n = 0; return 0; }
        if (b->prim == 3) {
            if (!b->index_count) { *n = 0; return 0; }
            memcpy(s_prim_idx, b->indices, (size_t)b->index_count * 4);
            s_prim_idx[b->index_count] = b->indices[0];
            m = b->index_count + 1;
            *topo = VK_PRIMITIVE_TOPOLOGY_LINE_STRIP; *cls = 1;
        } else {
            for (i = 0; i + 3 < b->index_count; i += 4) {
                const uint32_t *q = b->indices + i;
                s_prim_idx[m++] = q[0]; s_prim_idx[m++] = q[1]; s_prim_idx[m++] = q[2];
                s_prim_idx[m++] = q[0]; s_prim_idx[m++] = q[2]; s_prim_idx[m++] = q[3];
            }
            *topo = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST; *cls = 2;
        }
        *idx = s_prim_idx;
        *n = m;
        return 1;
    }
    default:
        *n = 0;
        return 0;
    }
}

/* ── Vertices ─────────────────────────────────────────────────────── */

typedef struct { const uint8_t *lo, *hi; VkDeviceSize at; } VRun;

static uint32_t elem_bytes(uint32_t type, uint32_t size)
{
    switch (type) {
    case 0: return 4;
    case 2: return 4 * size;
    case 4: return size;
    case 6: return 4;
    default: return 2 * size;
    }
}

static uint32_t vertex_runs(const Nv2aRawBatch *b, uint16_t direct, VRun *run, int *of_run)
{
    uint32_t nv = b->vertex_count, nrun = 0, a, i;
    for (a = 0; a < NV2A_RAW_ATTRS; a++) {
        const uint8_t *lo, *hi;
        if (!(direct & (1u << a)))
            continue;
        lo = (const uint8_t *)((uintptr_t)b->direct[a].ptr & ~(uintptr_t)3);
        hi = b->direct[a].ptr + (size_t)(nv - 1) * b->direct[a].stride
           + elem_bytes(b->direct[a].type, b->direct[a].size);
        for (i = 0; i < nrun; i++)
            if (lo <= run[i].hi && run[i].lo <= hi)
                break;
        if (i == nrun) {
            run[nrun].lo = lo;
            run[nrun].hi = hi;
            nrun++;
        } else {
            if (lo < run[i].lo) run[i].lo = lo;
            if (hi > run[i].hi) run[i].hi = hi;
        }
        of_run[a] = (int)i;
    }
    for (i = 0; i + 1 < nrun; ) {
        uint32_t j;
        for (j = i + 1; j < nrun; j++)
            if (run[j].lo <= run[i].hi && run[i].lo <= run[j].hi)
                break;
        if (j == nrun) { i++; continue; }
        if (run[j].lo < run[i].lo) run[i].lo = run[j].lo;
        if (run[j].hi > run[i].hi) run[i].hi = run[j].hi;
        for (a = 0; a < NV2A_RAW_ATTRS; a++) {
            if (!(direct & (1u << a)))
                continue;
            if (of_run[a] == (int)j) of_run[a] = (int)i;
            else if (of_run[a] == (int)(nrun - 1)) of_run[a] = (int)j;
        }
        run[j] = run[nrun - 1];
        nrun--;
    }
    return nrun;
}

/* The Vulkan vertex format of a direct attribute, or UNDEFINED when the
 * device cannot fetch it (then it is converted to float4 here). */
static VkFormat s_vfmt_cache[8][5];
static int      s_vfmt_known[8][5];

static VkFormat vertex_format(uint32_t type, uint32_t size)
{
    static const VkFormat f_float[5] = { 0, VK_FORMAT_R32_SFLOAT, VK_FORMAT_R32G32_SFLOAT,
                                         VK_FORMAT_R32G32B32_SFLOAT, VK_FORMAT_R32G32B32A32_SFLOAT };
    static const VkFormat f_snorm16[5] = { 0, VK_FORMAT_R16_SNORM, VK_FORMAT_R16G16_SNORM,
                                           VK_FORMAT_R16G16B16_SNORM, VK_FORMAT_R16G16B16A16_SNORM };
    static const VkFormat f_unorm8[5] = { 0, VK_FORMAT_R8_UNORM, VK_FORMAT_R8G8_UNORM,
                                          VK_FORMAT_R8G8B8_UNORM, VK_FORMAT_R8G8B8A8_UNORM };
    static const VkFormat f_sscaled16[5] = { 0, VK_FORMAT_R16_SSCALED, VK_FORMAT_R16G16_SSCALED,
                                             VK_FORMAT_R16G16B16_SSCALED, VK_FORMAT_R16G16B16A16_SSCALED };
    VkFormat f;
    if (size < 1 || size > 4 || type > 7)
        return VK_FORMAT_UNDEFINED;
    if (s_vfmt_known[type][size])
        return s_vfmt_cache[type][size];
    switch (type) {
    case 0: f = VK_FORMAT_B8G8R8A8_UNORM; break;
    case 1: f = f_snorm16[size]; break;
    case 2: f = f_float[size]; break;
    case 4: f = f_unorm8[size]; break;
    case 5: f = f_sscaled16[size]; break;
    case 6: f = size == 1 ? VK_FORMAT_R32_UINT : VK_FORMAT_UNDEFINED; break;   /* CMP */
    default: f = VK_FORMAT_UNDEFINED; break;
    }
    if (f != VK_FORMAT_UNDEFINED) {
        VkFormatProperties fp;
        vkGetPhysicalDeviceFormatProperties(s_pd, f, &fp);
        if (!(fp.bufferFeatures & VK_FORMAT_FEATURE_VERTEX_BUFFER_BIT)) {
            if (s_trace)
                LOGE("vertex format %d (type %u size %u) not supported: converted\n", f, type, size);
            f = VK_FORMAT_UNDEFINED;
        }
    }
    s_vfmt_known[type][size] = 1;
    s_vfmt_cache[type][size] = f;
    return f;
}

/* One attribute of vertex v, as the NV2A reads it, into float4. */
static void attr_to_float4(const Nv2aRawBatch *b, uint32_t a, uint32_t v, float out[4])
{
    const uint8_t *p = b->direct[a].ptr + (size_t)v * b->direct[a].stride;
    uint32_t size = b->direct[a].size, c;
    out[0] = out[1] = out[2] = 0.0f;
    out[3] = 1.0f;
    switch (b->direct[a].type) {
    case 0:                                          /* D3DCOLOR: B,G,R,A */
        out[0] = p[2] / 255.0f; out[1] = p[1] / 255.0f; out[2] = p[0] / 255.0f; out[3] = p[3] / 255.0f;
        break;
    case 1:
        for (c = 0; c < size && c < 4; c++) {
            int16_t s; memcpy(&s, p + 2 * c, 2);
            out[c] = s / 32767.0f < -1.0f ? -1.0f : s / 32767.0f;
        }
        break;
    case 2:
        for (c = 0; c < size && c < 4; c++) memcpy(&out[c], p + 4 * c, 4);
        break;
    case 4:
        for (c = 0; c < size && c < 4; c++) out[c] = p[c] / 255.0f;
        break;
    case 6: {                                        /* CMP: 11:11:10 normal */
        int32_t v;
        memcpy(&v, p, 4);
        out[0] = (float)((int32_t)((uint32_t)v << 21) >> 21) / 1023.0f;
        out[1] = (float)((int32_t)((uint32_t)v << 10) >> 21) / 1023.0f;
        out[2] = (float)(v >> 22) / 511.0f;
        break;
    }
    default:
        for (c = 0; c < size && c < 4; c++) { int16_t s; memcpy(&s, p + 2 * c, 2); out[c] = (float)s; }
        break;
    }
}

/* ── Stereo probe: recording (RECOMP_STEREO_PROBE=1) ─────────────────
 *
 * Stage 1 of the VR port, offscreen and without OpenXR: one frame in every
 * RECOMP_STEREO_EVERY (default: the RECOMP_GL_DUMP interval) is recorded as
 * it is drawn -- every clear and draw with its pipeline, dynamic state,
 * vertex input, ring offsets and descriptor values, all of which stay valid
 * until the frame's slot is reused -- and at its flip the draws into the
 * presented surface are drawn again into eye images of their own (colour,
 * depth, a self-read snapshot) with an eye matrix on world draws (see
 * "Stereo probe: replay"). With the probe off nothing here runs and the
 * shaders' text is as before. Recorded instances share one eye transform. */
typedef struct {
    uint8_t  kind;                      /* ST_EV_* */
    uint8_t  xform, world, self;        /* world: 1 own, 2 borrowed, 3 screen depth; self: stages */
    uint8_t  hud, aim_dot;              /* tiny head-fixed dot replaced by hand marker */
    float    box[4];                    /* a 2D draw's NDC box (x0 y0 x1 y1), when known */
    VkSurf  *s; uint32_t s_ident, s_va;
    VkDepthBuf *d; uint32_t d_ident, d_va;
    /* draws */
    VkPipeline pipe;
    PipeKey key;                        /* its pipeline's key (a multisampled twin, st_replay) */
    DynState dyn;
    VkRect2D sc;
    VkVertexInputBindingDescription2EXT bind[NV2A_RAW_ATTRS];
    VkVertexInputAttributeDescription2EXT attr[NV2A_RAW_ATTRS];
    VkDeviceSize voff[NV2A_RAW_ATTRS];
    VkDeviceSize ioff; VkIndexType itype; uint32_t n;
    uint32_t inst;                      /* instances (an instanced run; 0: dropped) */
    VkDescriptorBufferInfo ub[3];
    VkDescriptorImageInfo img[4];
    VkSurf  *src[4]; uint32_t src_gen[4], src_ident[4];
    float    proj[6];                   /* sx sy ox oy Q Z0 (world draws) */
    float    vp[4];                     /* c[58].xy, c[59].xy */
    int      cap_pc, rows[4], screen_offset;
    uint16_t trace_present, trace_direct;
    float trace_offset[4];
    uint32_t vkey, prim, vcount, blend, bsrc, bdst, dtest, dwrite, cmask, tex_va[4];
    /* clears */
    VkClearAttachment ca[2]; uint32_t nca; VkRect2D rect; uint32_t mask; float cc[4];
} StEv;
enum { ST_EV_DRAW, ST_EV_CLEAR, ST_EV_MCLEAR };
static StEv    *s_st_ev;
static uint32_t s_st_n, s_st_cap;
static int      s_st_rec;               /* this frame is recorded */
static int      s_st_touch;             /* ...and its surfaces' start kept (probe frames) */
static const char *s_st_bad;            /* why it cannot be replayed */
static uint32_t s_st_flush0, s_st_flush_count0[ST_FLUSH_KINDS];
static uint32_t s_st_stamp;             /* bumped per recorded frame */
static float    s_st_last_proj[6];      /* the frame's last world draw's projection */
static int      s_st_have_proj;
static uint32_t s_st_screen_draws;
/* upload_vertices' vertex input and buffers, for the draw being recorded */
static VkVertexInputBindingDescription2EXT s_st_bind[NV2A_RAW_ATTRS];
static VkVertexInputAttributeDescription2EXT s_st_attr[NV2A_RAW_ATTRS];
static VkDeviceSize s_st_voff[NV2A_RAW_ATTRS];

static StEv *st_new(uint8_t kind, VkSurf *s, VkDepthBuf *d)
{
    StEv *e;
    if (s_st_n == s_st_cap) {
        uint32_t cap = s_st_cap ? s_st_cap * 2 : 1024;
        StEv *n = (StEv *)realloc(s_st_ev, (size_t)cap * sizeof *n);
        if (!n) {
            s_st_bad = "out of memory";
            return NULL;
        }
        s_st_ev = n;
        s_st_cap = cap;
    }
    e = &s_st_ev[s_st_n++];
    memset(e, 0, sizeof *e);
    e->kind = kind;
    e->s = s; e->s_ident = s->ident; e->s_va = s->va;
    e->d = d;
    if (d) { e->d_ident = d->ident; e->d_va = d->va; }
    return e;
}

/* What a surface or depth buffer held when the recorded frame first touched
 * it: the eyes start from that, as the frame did. */
typedef struct {
    uint32_t va, ident, stamp, pw, ph;
    int depth;
    VkImage img; VkImageView view; VkDeviceMemory mem;
} StStart;
#define ST_MAX_START 16
static StStart s_st_start[ST_MAX_START];

static StStart *st_start_find(uint32_t ident, int depth)
{
    int i;
    for (i = 0; i < ST_MAX_START; i++)
        if (s_st_start[i].stamp == s_st_stamp && s_st_start[i].ident == ident
            && s_st_start[i].depth == depth)
            return &s_st_start[i];
    return NULL;
}

static void st_copy_image_layer(VkImage src, uint32_t src_layer, VkImage dst, uint32_t dst_layer,
                                uint32_t w, uint32_t h, int depth)
{
    VkImageCopy cp[2];
    uint32_t n = 1;
    end_rendering();
    barrier_all();
    memset(cp, 0, sizeof cp);
    cp[0].srcSubresource.aspectMask = depth ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
    cp[0].srcSubresource.layerCount = 1;
    cp[0].dstSubresource = cp[0].srcSubresource;
    cp[0].srcSubresource.baseArrayLayer = src_layer;
    cp[0].dstSubresource.baseArrayLayer = dst_layer;
    cp[0].extent.width = w;
    cp[0].extent.height = h;
    cp[0].extent.depth = 1;
    if (depth) {
        cp[1] = cp[0];
        cp[1].srcSubresource.aspectMask = cp[1].dstSubresource.aspectMask = VK_IMAGE_ASPECT_STENCIL_BIT;
        n = 2;
    }
    vkCmdCopyImage(s_cb, src, VK_IMAGE_LAYOUT_GENERAL, dst, VK_IMAGE_LAYOUT_GENERAL, n, cp);
    barrier_all();
}

static void st_copy_image(VkImage src, VkImage dst, uint32_t w, uint32_t h, int depth)
{
    st_copy_image_layer(src, 0, dst, 0, w, h, depth);
}

static void st_start_take(uint32_t va, uint32_t ident, VkImage src, uint32_t pw, uint32_t ph, int depth)
{
    StStart *t = NULL;
    int i;
    for (i = 0; i < ST_MAX_START && !t; i++)
        if (s_st_start[i].stamp != s_st_stamp && s_st_start[i].img && s_st_start[i].depth == depth
            && s_st_start[i].pw == pw && s_st_start[i].ph == ph)
            t = &s_st_start[i];
    for (i = 0; i < ST_MAX_START && !t; i++)
        if (s_st_start[i].stamp != s_st_stamp)
            t = &s_st_start[i];
    if (!t) {
        s_st_bad = "too many surfaces to keep their start";
        return;
    }
    if (t->img && (t->pw != pw || t->ph != ph || t->depth != depth)) {
        garbage_add(t->img, t->view, t->mem);
        t->img = VK_NULL_HANDLE;
    }
    if (!t->img) {
        int ok = depth
            ? make_image(pw, ph, s_depth_fmt, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                         VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                         VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, &t->img, &t->view, &t->mem)
            : make_image(pw, ph, VK_FORMAT_B8G8R8A8_UNORM,   /* SAMPLED: make_image makes a view */
                         VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT
                         | VK_IMAGE_USAGE_SAMPLED_BIT,
                         VK_IMAGE_ASPECT_COLOR_BIT, &t->img, &t->view, &t->mem);
        if (!ok) {
            memset(t, 0, sizeof *t);
            s_st_bad = "start image creation failed";
            return;
        }
    }
    t->va = va; t->ident = ident; t->stamp = s_st_stamp; t->pw = pw; t->ph = ph; t->depth = depth;
    st_copy_image(src, t->img, pw, ph, depth);
}

/* Before the recorded frame's first clear or draw into s (and d). */
static void st_touch(VkSurf *s, VkDepthBuf *d)
{
    if (s && s->pw >= 128 && !st_start_find(s->ident, 0))
        st_start_take(s->va, s->ident, s->image, s->pw, s->ph, 0);
    if (d && d->pw >= 128 && !st_start_find(d->ident, 1))
        st_start_take(d->va, d->ident, d->image, d->pw, d->ph, 1);
}

/* The camera's projection from a program's position rows: the projection
 * times a rigid (possibly uniformly scaled) transform -- a world-view-
 * projection or view-projection matrix. out: sx, sy (clip x, y per unit of
 * view x, y over z), ox, oy (asymmetry), Q, Z0 (clip z = Q z + Z0, clip w =
 * view z). 0: no perspective projection (orthographic: no w row), -1: rows
 * that are not a projection of a rigid transform (non-uniform scale,
 * shear). As Burnout 3's camera_projection (xboxrecomp-takedawn). */
static int st_camera_projection(const float (*c)[4], const int rows[4], float out[6])
{
    const float *rx = c[rows[0]], *ry = c[rows[1]], *rz = c[rows[2]], *rw = c[rows[3]];
    float ww = rw[0] * rw[0] + rw[1] * rw[1] + rw[2] * rw[2], n, ox, oy, q, ex[3], ey[3], ez[3];
    float sx, sy, z0;
    int i;

    if (!(ww > 1e-12f))
        return 0;
    n = sqrtf(ww);
    ox = (rx[0] * rw[0] + rx[1] * rw[1] + rx[2] * rw[2]) / ww;
    oy = (ry[0] * rw[0] + ry[1] * rw[1] + ry[2] * rw[2]) / ww;
    q = (rz[0] * rw[0] + rz[1] * rw[1] + rz[2] * rw[2]) / ww;
    for (i = 0; i < 3; i++) {
        ex[i] = rx[i] - ox * rw[i];
        ey[i] = ry[i] - oy * rw[i];
        ez[i] = rz[i] - q * rw[i];
    }
    if (sqrtf(ez[0] * ez[0] + ez[1] * ez[1] + ez[2] * ez[2]) > 1e-3f * n)
        return -1;
    sx = sqrtf(ex[0] * ex[0] + ex[1] * ex[1] + ex[2] * ex[2]) / n;
    sy = sqrtf(ey[0] * ey[0] + ey[1] * ey[1] + ey[2] * ey[2]) / n;
    if (sx < 1e-4f || sy < 1e-4f)
        return -1;
    if (fabsf(ex[0] * ey[0] + ex[1] * ey[1] + ex[2] * ey[2]) > 0.02f * sx * sy * ww)
        return -1;
    z0 = rz[3] - q * rw[3];
    if (!(fabsf(z0) > 1e-9f))
        return -1;
    out[0] = sx; out[1] = sy; out[2] = ox; out[3] = oy; out[4] = q; out[5] = z0;
    return 1;
}

/* A 2D draw's box in NDC (-1..1, y down as on the surface), from its
 * position attribute (v0): through the program's position rows (an
 * orthographic program) or, pretransformed/pixel-offset, as surface pixels.
 * Only complete, finite bounds may classify a HUD draw. 0: unknown. */
static int st_box(const Nv2aRawBatch *b, const int rows[4], int pixel_offset, const VkSurf *s, float box[4])
{
    uint32_t v, n = b->vertex_count < 4096 ? b->vertex_count : 4096;
    if (!(b->attr_present & 1) || !n || b->vertex_count > 4096)
        return 0;
    box[0] = box[1] = 1e30f;
    box[2] = box[3] = -1e30f;
    for (v = 0; v < n; v++) {
        float p[4], x, y;
        if (b->attr_direct & 1)
            attr_to_float4(b, 0, v, p);
        else
            memcpy(p, b->attrs + (size_t)v * NV2A_RAW_ATTRS * 4, sizeof p);
        if (b->xform == 2 && pixel_offset >= 0) {
            const float *c = b->vp_consts[pixel_offset];
            /* Match NV2A_VSH_MAIN's small-w clamp. Pixel coordinates are
             * already post-divide; BLACK's HUD deliberately supplies w=0. */
            float w = fabsf(c[3]) < 1e-6f ? 1e-6f : c[3];
            if (!isfinite(w) || !(w > 0.0f))
                return 0;
            x = (p[0] + c[0]) / (float)s->w * 2.0f - 1.0f;
            y = (p[1] + c[1]) / (float)s->h * 2.0f - 1.0f;
        } else if (b->xform == 2) {
            const float (*c)[4] = b->vp_consts;
            float cx = c[rows[0]][0] * p[0] + c[rows[0]][1] * p[1] + c[rows[0]][2] * p[2] + c[rows[0]][3] * p[3];
            float cy = c[rows[1]][0] * p[0] + c[rows[1]][1] * p[1] + c[rows[1]][2] * p[2] + c[rows[1]][3] * p[3];
            float cw = c[rows[3]][0] * p[0] + c[rows[3]][1] * p[1] + c[rows[3]][2] * p[2] + c[rows[3]][3] * p[3];
            if (!(fabsf(cw) > 1e-6f))
                return 0;
            x = cx / cw;
            y = -cy / cw;                       /* D3D clip y up -> surface rows down */
        } else {
            x = p[0] / (float)s->w * 2.0f - 1.0f;
            y = p[1] / (float)s->h * 2.0f - 1.0f;
        }
        if (!isfinite(x) || !isfinite(y)) return 0;
        if (x < box[0]) box[0] = x;
        if (y < box[1]) box[1] = y;
        if (x > box[2]) box[2] = x;
        if (y > box[3]) box[3] = y;
    }
    return 1;
}

static int st_screen_reproject(const Nv2aVshStereo *st, uint32_t xform,
                               int depth_test, int blend, int have_projection)
{
    return xform == 2 && st->capture_pc < 0 && st->screen_scale >= 0
        && st->screen_bias >= 0 && depth_test && blend && have_projection;
}

static void st_rec_draw(const Nv2aRawBatch *b, VkSurf *s, VkDepthBuf *d, const VkProg *p,
                        VkPipeline pipe, const PipeKey *key, const VkDescriptorBufferInfo ub[3],
                        const VkDescriptorImageInfo img[4], VkSurf *const sampled[4],
                        VkDeviceSize ioff, VkIndexType itype, uint32_t n)
{
    const uint32_t *r = b->regs;
    StEv *e = st_new(ST_EV_DRAW, s, d);
    int k;
    if (!e)
        return;
    e->xform = (uint8_t)b->xform;
    e->pipe = pipe;
    e->key = *key;
    e->dyn = s_dyn;
    e->sc = s_sc_cur;
    memcpy(e->bind, s_st_bind, sizeof e->bind);
    memcpy(e->attr, s_st_attr, sizeof e->attr);
    memcpy(e->voff, s_st_voff, sizeof e->voff);
    e->ioff = ioff; e->itype = itype; e->n = n;
    e->inst = 1;
    memcpy(e->ub, ub, sizeof e->ub);
    for (k = 0; k < 4; k++) {
        e->img[k] = img[k];
        e->src[k] = sampled[k];
        if (sampled[k]) {
            e->src_gen[k] = sampled[k]->gen;
            e->src_ident[k] = sampled[k]->ident;
            if (sampled[k] == s)
                e->self |= (uint8_t)(1u << k);
        }
        e->tex_va[k] = b->tex_va[k];
    }
    e->vkey = (uint32_t)p->vkey;
    e->cap_pc = p->st.capture_pc;
    e->screen_offset = p->st.screen_offset;
    /* Only read the extra raw-batch diagnostic fields when requested. */
    {
        static int trace = -1;
        if (trace < 0) {
            const char *value = getenv("RECOMP_XR_HUD_TRACE");
            trace = value && *value == '1';
        }
        if (trace) {
            e->trace_present = b->attr_present;
            e->trace_direct = b->attr_direct;
            if (b->vp_consts)
                memcpy(e->trace_offset, b->vp_consts[191], sizeof e->trace_offset);
        }
    }
    memcpy(e->rows, p->st.rows, sizeof e->rows);
    e->prim = b->prim;
    e->vcount = b->vertex_count;
    e->blend = r[0x304 / 4]; e->bsrc = r[0x344 / 4]; e->bdst = r[0x348 / 4];
    e->dtest = d && r[0x30C / 4]; e->dwrite = d && r[0x35C / 4];
    e->cmask = r[0x358 / 4];
    /* Read-only evidence for already-projected, depth-tested effects. No
     * hash-based classification, guest writes or renderer overrides. */
    {
        static int trace = -1;
        static uint32_t next, shown;
        if (trace < 0) {
            const char *value = getenv("RECOMP_XR_EFFECT_TRACE");
            trace = value && *value == '1';
        }
        if (trace && shown < 32 && s_frame >= next && e->dtest && e->blend && s_st_have_proj
            && p->st.screen_scale >= 0 && p->st.screen_bias >= 0 && b->vp_consts
            && (b->attr_present & 1) && b->vertex_count) {
            const float *sc = b->vp_consts[p->st.screen_scale], *bi = b->vp_consts[p->st.screen_bias];
            next = s_frame + 300; shown++;
            fprintf(stderr, "[vr-effect] frame=%u prog=%08X surface=%ux%u vertices=%u scale-c=%d bias-c=%d"
                    " scale=(%.9g,%.9g,%.9g,%.9g) bias=(%.9g,%.9g,%.9g,%.9g) projection=(%.9g,%.9g,%.9g,%.9g,%.9g,%.9g)\n",
                    s_frame,e->vkey,s->w,s->h,b->vertex_count,p->st.screen_scale,p->st.screen_bias,
                    sc[0],sc[1],sc[2],sc[3],bi[0],bi[1],bi[2],bi[3],
                    s_st_last_proj[0],s_st_last_proj[1],s_st_last_proj[2],s_st_last_proj[3],s_st_last_proj[4],s_st_last_proj[5]);
            for (uint32_t v=0;v<b->vertex_count && v<4;v++) {
                float a[4];
                if (b->attr_direct & 1) attr_to_float4(b,0,v,a);
                else memcpy(a,b->attrs+(size_t)v*NV2A_RAW_ATTRS*4,sizeof a);
                fprintf(stderr,"[vr-effect] v%u=(%.9g,%.9g,%.9g,%.9g) screen=(%.9g,%.9g,%.9g,%.9g)\n",
                        v,a[0],a[1],a[2],a[3],a[0]*sc[0]+bi[0],a[1]*sc[1]+bi[1],a[2]*sc[2]+bi[2],a[3]*sc[3]+bi[3]);
            }
        }
    }
    if (b->xform == 2 && b->vp_consts) {
        e->vp[0] = b->vp_consts[58][0]; e->vp[1] = b->vp_consts[58][1];
        e->vp[2] = b->vp_consts[59][0]; e->vp[3] = b->vp_consts[59][1];
    }
    e->box[0] = e->box[1] = e->box[2] = e->box[3] = 0.0f;
    if ((b->xform == 2 && e->cap_pc >= 0 && e->rows[0] >= 0 && e->rows[1] >= 0 && e->rows[3] >= 0
         && b->vp_consts && b->vp_consts[e->rows[3]][0] == 0.0f && b->vp_consts[e->rows[3]][1] == 0.0f
         && b->vp_consts[e->rows[3]][2] == 0.0f)
        || (b->xform == 2 && b->vp_consts && e->screen_offset >= 0)
        || b->xform == 0)
        if (!st_box(b, e->rows, e->screen_offset, s, e->box))
            memset(e->box, 0, sizeof e->box);          /* 2D: its extent (fades cover it all) */
    if (b->xform == 2 && e->cap_pc >= 0) {
        int got = -1;
        if (e->rows[0] >= 0 && e->rows[1] >= 0 && e->rows[2] >= 0 && e->rows[3] >= 0)
            got = st_camera_projection(b->vp_consts, e->rows, e->proj);
        if (got > 0) {
            e->world = 1;
            memcpy(s_st_last_proj, e->proj, sizeof e->proj);
            s_st_have_proj = 1;
        } else if (got < 0 && e->rows[3] >= 0 && s_st_have_proj) {
            /* position rows that are not a rigid projection (a scaled or
             * sheared world matrix): the camera's, as the last world draw of
             * this frame had it. Programs without rows are left alone (a
             * clip-space full-screen pass must not move). */
            e->world = 2;
            memcpy(e->proj, s_st_last_proj, sizeof e->proj);
        }
    }
    if (st_screen_reproject(&p->st,b->xform,e->dtest,e->blend,s_st_have_proj)) {
        /* CPU-projected particles still carry surface depth. Their shader
         * now reconstructs clip coordinates from the actual final pixels;
         * use the same camera inverse as the world they depth-test against.
         * HUD and non-depth-tested full-screen composites stay unchanged. */
        e->world = 3;
        s_st_screen_draws++;
        memcpy(e->proj, s_st_last_proj, sizeof e->proj);
        e->vp[0] = 1.0f; e->vp[1] = -1.0f; /* pixel path handles viewport itself */
        static uint32_t reported;
        if (!reported++)
            fprintf(stderr,"[vr-effect] reprojecting depth-tested affine screen particles; program=%08X\n",e->vkey);
    }
}

static void st_rec_clear(VkSurf *s, VkDepthBuf *d, const VkClearAttachment *ca, uint32_t nca,
                         const VkRect2D *rect)
{
    StEv *e = st_new(ST_EV_CLEAR, s, d);
    if (!e)
        return;
    memcpy(e->ca, ca, sizeof e->ca);
    e->nca = nca;
    e->rect = *rect;
}

static void st_rec_mclear(VkSurf *s, VkDepthBuf *d, uint32_t mask, const float c[4], const VkRect2D *rect)
{
    StEv *e = st_new(ST_EV_MCLEAR, s, d);
    if (!e)
        return;
    e->mask = mask;
    memcpy(e->cc, c, sizeof e->cc);
    e->rect = *rect;
}

static int upload_vertices(const Nv2aRawBatch *b)
{
    VRun run[NV2A_RAW_ATTRS];
    int of_run[NV2A_RAW_ATTRS];
    uint32_t slot[NV2A_RAW_ATTRS], np = 0, nrun, a, i, v;
    uint32_t nv = b->vertex_count;
    uint16_t direct = 0, conv, cdirect = 0;
    VkDeviceSize bytes = 0, pack_at, const_at, at;
    VkFormat fmt[NV2A_RAW_ATTRS];
    uint8_t *dst;
    VkVertexInputBindingDescription2EXT bind[NV2A_RAW_ATTRS];
    VkVertexInputAttributeDescription2EXT attr[NV2A_RAW_ATTRS];
    VkBuffer bufs[NV2A_RAW_ATTRS];
    VkDeviceSize offs[NV2A_RAW_ATTRS];
    void *map;

    if (!nv)
        return 0;
    for (a = 0; a < NV2A_RAW_ATTRS; a++) {
        fmt[a] = VK_FORMAT_UNDEFINED;
        if (!(b->attr_direct & (1u << a)))
            continue;
        fmt[a] = b->direct[a].type == 6 && b->xform != 2 ? VK_FORMAT_UNDEFINED
               : vertex_format(b->direct[a].type, b->direct[a].size);
        if (fmt[a] != VK_FORMAT_UNDEFINED)
            direct |= (uint16_t)(1u << a);
        else
            cdirect |= (uint16_t)(1u << a);          /* direct data, converted here */
    }
    conv = b->attr_present & (uint16_t)~direct;
    nrun = vertex_runs(b, direct, run, of_run);
    for (i = 0; i < nrun; i++) {
        run[i].at = bytes;
        bytes += ((VkDeviceSize)(run[i].hi - run[i].lo) + 15) & ~(VkDeviceSize)15;
    }
    for (a = 0; a < NV2A_RAW_ATTRS; a++)
        if (conv & (1u << a))
            slot[np++] = a;
    pack_at = bytes;
    bytes += (VkDeviceSize)nv * np * 16;
    const_at = bytes;
    bytes += NV2A_RAW_ATTRS * 16;
    at = ring_alloc(bytes, 16, &map);
    dst = (uint8_t *)map;
    if (!dst)
        return 0;
    for (i = 0; i < nrun; i++)
        memcpy(dst + run[i].at, run[i].lo, (size_t)(run[i].hi - run[i].lo));
    if (np) {
        float *out = (float *)(dst + pack_at);
        for (v = 0; v < nv; v++)
            for (i = 0; i < np; i++) {
                float *o = out + ((size_t)v * np + i) * 4;
                if (cdirect & (1u << slot[i]))
                    attr_to_float4(b, slot[i], v, o);
                else
                    memcpy(o, b->attrs + ((size_t)v * NV2A_RAW_ATTRS + slot[i]) * 4, 16);
            }
    }
    memcpy(dst + const_at, b->attr_const, NV2A_RAW_ATTRS * 16);

    for (a = 0; a < NV2A_RAW_ATTRS; a++) {
        memset(&bind[a], 0, sizeof bind[a]);
        memset(&attr[a], 0, sizeof attr[a]);
        bind[a].sType = VK_STRUCTURE_TYPE_VERTEX_INPUT_BINDING_DESCRIPTION_2_EXT;
        bind[a].binding = a;
        bind[a].inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
        bind[a].divisor = 1;
        attr[a].sType = VK_STRUCTURE_TYPE_VERTEX_INPUT_ATTRIBUTE_DESCRIPTION_2_EXT;
        attr[a].location = a;
        attr[a].binding = a;
        bufs[a] = s_f->ring;
        if (direct & (1u << a)) {
            bind[a].stride = b->direct[a].stride;
            attr[a].format = fmt[a];
            offs[a] = at + run[of_run[a]].at + (VkDeviceSize)(b->direct[a].ptr - run[of_run[a]].lo);
        } else if (conv & (1u << a)) {
            for (i = 0; i < np && slot[i] != a; i++) { }
            bind[a].stride = np * 16;
            attr[a].format = VK_FORMAT_R32G32B32A32_SFLOAT;
            offs[a] = at + pack_at + i * 16;
        } else {
            /* Absent: the title's SET_VERTEX_DATA* value, stride 0. */
            bind[a].stride = 0;
            attr[a].format = VK_FORMAT_R32G32B32A32_SFLOAT;
            offs[a] = at + const_at + a * 16;
        }
    }
    if (s_st_rec) {                             /* stereo probe: kept for the replay */
        memcpy(s_st_bind, bind, sizeof bind);
        memcpy(s_st_attr, attr, sizeof attr);
        memcpy(s_st_voff, offs, sizeof offs);
    }
    {
        /* Vertex input is dynamic state: re-send it only when it changed
         * (or the command buffer is new) -- consecutive draws of a mesh type
         * repeat it, and NVK re-validates all 16 bindings each time. */
        static VkVertexInputBindingDescription2EXT last_bind[NV2A_RAW_ATTRS];
        static VkVertexInputAttributeDescription2EXT last_attr[NV2A_RAW_ATTRS];
        static uint32_t last_gen;
        if (last_gen != s_cb_gen || memcmp(bind, last_bind, sizeof bind)
            || memcmp(attr, last_attr, sizeof attr)) {
            p_vertex_input(s_cb, NV2A_RAW_ATTRS, bind, NV2A_RAW_ATTRS, attr);
            memcpy(last_bind, bind, sizeof bind);
            memcpy(last_attr, attr, sizeof attr);
            last_gen = s_cb_gen;
        }
    }
    /* Eight at a time: Mesa's common entry point copies the arrays through
     * STACK_ARRAY, which mallocs above 8 elements (~3.6% of the executor
     * on the console in malloc/free). */
    vkCmdBindVertexBuffers(s_cb, 0, NV2A_RAW_ATTRS / 2, bufs, offs);
    vkCmdBindVertexBuffers(s_cb, NV2A_RAW_ATTRS / 2, NV2A_RAW_ATTRS - NV2A_RAW_ATTRS / 2,
                           bufs + NV2A_RAW_ATTRS / 2, offs + NV2A_RAW_ATTRS / 2);
    return 1;
}

/* ── Back end entry points ────────────────────────────────────────── */

/* std140 blocks (gl_vsh.c / gl_psh.c, Vulkan dialect). */
typedef struct {
    float surf[4];
    float m[16];
    float vpoff[4];
    float aa[2];
    int32_t xform;
    float snap_y;              /* nv2a_snap's offset for y; surf[3] is x's */
} VsBlock;

typedef struct {
    float tscale[4][4];          /* vec2 array: 16-byte elements */
    float c0[8][4], c1[8][4];
    float fc0[4], fc1[4];
    float fog[4];
    int32_t afunc;
    float aref;
    float pad[2];
    float fogp[4];               /* nv2a_fog_params */
} FsBlock;

/* ── Instancing ───────────────────────────────────────────────────────
 *
 * A quarter of a race frame's draws repeat the previous draw with only the
 * transform constants changed (NFSU2's drag start line: ~480 of ~1870) --
 * the same mesh at another matrix. Such a run becomes one instanced draw:
 * the first draw is recorded up to its vkCmdDrawIndexed, which is held
 * back (s_pend); every repeat only appends its 192 constants right behind
 * the previous set in the ring (binding 6, which the vertex shader indexes
 * by gl_InstanceIndex * 192); anything else -- another draw, a clear, a
 * flip -- first issues the held draw with the instance count. Instances
 * are drawn in order, so blending and depth come out as separate draws.
 *
 * "Repeat" means: no register changed since the held draw except the
 * constant and program upload windows and the per-draw methods (executor
 * dirty blocks, compared to a copy), the same program, vertex pointers,
 * formats and count, the same indices, absent-attribute values and
 * texture addresses, and no semaphore release or trap in between
 * (vtx_epoch: vertex bytes the title could have rewritten). Only vertex
 * programs (xform 2) whose attributes are all uploaded as stored.
 * RECOMP_VK_INSTANCE=0 turns it off. */
#define VK_INST_MAX   16                    /* gl_vsh.c: c[192 * 16] */
#define VK_CONST_SIZE (192 * 16)

extern uint8_t *nv2a_pb_reg_dirty(void);
static uint32_t s_regs_seen[0x2000 / 4];    /* registers as of the last draw */

/* Did a register a draw depends on change since the last draw? */
static int s_inst_why_on;
static uint32_t s_reg_why[0x800];
static int regs_changed(const uint32_t *r)
{
    uint8_t *dirty = nv2a_pb_reg_dirty();
    uint32_t blk, w;
    int changed = 0;

    for (blk = 0; blk < 0x2000 / 64; blk++) {
        if (!dirty[blk])
            continue;
        dirty[blk] = 0;
        if (blk >= 0xB00 / 64 && blk < 0xC00 / 64)
            continue;                           /* program / constant uploads */
        for (w = blk * 16; w < blk * 16 + 16; w++) {
            uint32_t m = w * 4;
            if (r[w] == s_regs_seen[w])
                continue;
            s_regs_seen[w] = r[w];
            if (m == 0x0100 || m == 0x17FC || (m >= 0x1800 && m < 0x1820)
             || m == 0x1D6C || m == 0x1D70 || m == 0x1E9C || m == 0x1EA4)
                continue;                       /* NOP, BEGIN_END, draw data, semaphore, load slots */
            if (s_inst_why_on)                  /* RECOMP_DRAW_STATS: which register */
                s_reg_why[w & 0x7FF]++;
            changed = 1;
        }
    }
    return changed;
}

static struct {
    int          on;                        /* a draw is held */
    uint32_t     n, count, max;             /* index count, instances so far, room */
    VkDeviceSize cat;                       /* first instance's constants */
    uint32_t     cb_gen;
    uint32_t     prim, vertex_count, index_count;
    uint16_t     attr_present, attr_direct;
    uint32_t     vp_prog_gen, attr_const_gen, vtx_epoch, color_va, zeta_va;
    uint32_t     tex_va[4], pal_va[4];
    float        aa_sx, aa_sy;
    Nv2aSurface  surface;
    struct { const uint8_t *ptr; uint32_t type, size, stride; } direct[NV2A_RAW_ATTRS];
    uint32_t    *idx;
    size_t       idx_cap;
    int          ev;                        /* its recorded event (stereo), -1 none */
} s_pend = { .ev = -1 };
static int s_inst_on = -1, s_inst_alt;
static uint32_t s_inst_why[9];          /* 0 appended or held, 1 regs, 2 full, 3 cb, 4 shape, 5 tex, 6 gen, 7 vertices, 8 other */
static uint32_t s_st_draws, s_st_calls, s_st_inst;
static uint32_t s_st_instance_splits;

static void pend_flush(void)
{
    if (!s_pend.on)
        return;
    s_pend.on = 0;
    if (s_pend.ev >= 0) {
        /* the recorded draw is the whole run (0 when dropped below) */
        if ((uint32_t)s_pend.ev < s_st_n)
            s_st_ev[s_pend.ev].inst = s_pend.cb_gen == s_cb_gen && s_in_render ? s_pend.count : 0;
        s_pend.ev = -1;
    }
    if (s_pend.cb_gen != s_cb_gen)
        return;                                 /* cannot happen: flushes go first */
    /* A held draw belongs to the pass it was set up in. Recorded after that
     * pass ended it is invalid Vulkan: lavapipe let it through, Turnip
     * (Adreno 750) faulted inside vkCmdDrawIndexed. Callers flush before
     * ending a pass; this only keeps a missed one from reaching the driver. */
    if (!s_in_render) {
        static int warned;
        if (!warned++)
            fprintf(stderr, "  [VK] held instanced draw dropped: its pass had already ended\n");
        return;
    }
    vkCmdDrawIndexed(s_cb, s_pend.n, s_pend.count, 0, 0, 0);
    s_st_calls++;
}

static int pend_matches(const Nv2aRawBatch *b)
{
    uint32_t a;
    if (b->xform != 2 || b->prim != s_pend.prim || b->vertex_count != s_pend.vertex_count
     || b->index_count != s_pend.index_count || b->attr_present != s_pend.attr_present
     || b->attr_direct != s_pend.attr_direct || b->vp_prog_gen != s_pend.vp_prog_gen
     || b->attr_const_gen != s_pend.attr_const_gen || b->vtx_epoch != s_pend.vtx_epoch
     || b->color_va != s_pend.color_va || b->zeta_va != s_pend.zeta_va
     || b->aa_sx != s_pend.aa_sx || b->aa_sy != s_pend.aa_sy
     || memcmp(b->tex_va, s_pend.tex_va, sizeof s_pend.tex_va)
     || memcmp(b->pal_va, s_pend.pal_va, sizeof s_pend.pal_va)
     || memcmp(&b->surface, &s_pend.surface, sizeof s_pend.surface))
        return 0;
    for (a = 0; a < NV2A_RAW_ATTRS; a++)
        if ((b->attr_direct & (1u << a))
         && (b->direct[a].ptr != s_pend.direct[a].ptr || b->direct[a].type != s_pend.direct[a].type
          || b->direct[a].size != s_pend.direct[a].size || b->direct[a].stride != s_pend.direct[a].stride))
            return 0;
    return !memcmp(b->indices, s_pend.idx, (size_t)b->index_count * 4);
}

/* Can b be held as the first instance of a run? */
static int pend_eligible(const Nv2aRawBatch *b)
{
    uint32_t a;
    if (!s_inst_on || b->xform != 2 || (b->attr_present & ~b->attr_direct))
        return 0;
    for (a = 0; a < NV2A_RAW_ATTRS; a++)
        if ((b->attr_direct & (1u << a))
         && vertex_format(b->direct[a].type, b->direct[a].size) == VK_FORMAT_UNDEFINED)
            return 0;
    return 1;
}

/* A recorded instance run has one eye transform and one world/HUD
 * classification. Constant-only changes can also change the projection,
 * viewport or switch this same program to orthographic output. Those must
 * become separate events, even though the flat shader can instance them.
 * Keep ordinary translated instances when their recovered projection is
 * exactly the same; an uncertain decomposition is conservatively split. */
static int st_instance_projection_matches(const StEv *e, const Nv2aRawBatch *b)
{
    float proj[6];
    int world = 0, got = -1;
    if (!b->vp_consts || b->xform != 2)
        return 0;
    if (e->vp[0] != b->vp_consts[58][0] || e->vp[1] != b->vp_consts[58][1]
        || e->vp[2] != b->vp_consts[59][0] || e->vp[3] != b->vp_consts[59][1])
        return 0;
    if (e->cap_pc >= 0) {
        if (e->rows[0] >= 0 && e->rows[1] >= 0 && e->rows[2] >= 0 && e->rows[3] >= 0)
            got = st_camera_projection(b->vp_consts, e->rows, proj);
        if (got > 0) world = 1;
        else if (got < 0 && e->rows[3] >= 0 && s_st_have_proj) {
            world = 2;
            memcpy(proj, s_st_last_proj, sizeof proj);
        }
    }
    /* Plain draws also share the first event's HUD bounds. Without an
     * instance-specific bounds record, keep those draws separate. */
    return world && world == e->world && !memcmp(proj, e->proj, sizeof proj);
}

static void pend_hold(const Nv2aRawBatch *b, uint32_t n, VkDeviceSize cat, uint32_t max)
{
    uint32_t a;
    s_pend.on = 1;
    s_pend.n = n;
    s_pend.count = 1;
    s_pend.max = max;
    s_pend.cat = cat;
    s_pend.cb_gen = s_cb_gen;
    s_pend.prim = b->prim;
    s_pend.vertex_count = b->vertex_count;
    s_pend.index_count = b->index_count;
    s_pend.attr_present = b->attr_present;
    s_pend.attr_direct = b->attr_direct;
    s_pend.vp_prog_gen = b->vp_prog_gen;
    s_pend.attr_const_gen = b->attr_const_gen;
    s_pend.vtx_epoch = b->vtx_epoch;
    s_pend.color_va = b->color_va;
    s_pend.zeta_va = b->zeta_va;
    s_pend.aa_sx = b->aa_sx;
    s_pend.aa_sy = b->aa_sy;
    s_pend.surface = b->surface;
    memcpy(s_pend.tex_va, b->tex_va, sizeof s_pend.tex_va);
    memcpy(s_pend.pal_va, b->pal_va, sizeof s_pend.pal_va);
    for (a = 0; a < NV2A_RAW_ATTRS; a++) {
        s_pend.direct[a].ptr = b->direct[a].ptr;
        s_pend.direct[a].type = b->direct[a].type;
        s_pend.direct[a].size = b->direct[a].size;
        s_pend.direct[a].stride = b->direct[a].stride;
    }
    if (b->index_count > s_pend.idx_cap) {
        free(s_pend.idx);
        s_pend.idx_cap = b->index_count + 1024;
        s_pend.idx = (uint32_t *)malloc(s_pend.idx_cap * 4);
        if (!s_pend.idx) {
            s_pend.idx_cap = 0;
            s_pend.on = 0;
            vkCmdDrawIndexed(s_cb, n, 1, 0, 0, 0);
            s_st_calls++;
            return;
        }
    }
    memcpy(s_pend.idx, b->indices, (size_t)b->index_count * 4);
}

/* One more instance of the held draw, when b is one; 0: draw it normally. */
static int pend_append(const Nv2aRawBatch *b, int changed)
{
    VkDeviceSize at;
    void *map;

    if (!s_pend.on)
        return 0;
    if (s_inst_why_on) {            /* RECOMP_DRAW_STATS: why a draw was not appended */
        uint32_t a, why = 0;
        if (changed) why = 1;
        else if (s_pend.count >= s_pend.max) why = 2;
        else if (s_pend.cb_gen != s_cb_gen) why = 3;
        else if (b->vertex_count != s_pend.vertex_count || b->index_count != s_pend.index_count
                 || b->prim != s_pend.prim) why = 4;
        else if (memcmp(b->tex_va, s_pend.tex_va, sizeof s_pend.tex_va)) why = 5;
        else if (b->vp_prog_gen != s_pend.vp_prog_gen || b->attr_const_gen != s_pend.attr_const_gen
                 || b->vtx_epoch != s_pend.vtx_epoch) why = 6;
        else {
            for (a = 0; a < NV2A_RAW_ATTRS; a++)
                if ((b->attr_direct & (1u << a)) && b->direct[a].ptr != s_pend.direct[a].ptr)
                    why = 7;
            if (!why && !pend_matches(b)) why = 8;
        }
        s_inst_why[why]++;
    }
    if (changed || s_pend.count >= s_pend.max || s_pend.cb_gen != s_cb_gen || !pend_matches(b))
        return 0;
    if (s_st_rec && (s_pend.ev < 0 || (uint32_t)s_pend.ev >= s_st_n
        || !st_instance_projection_matches(&s_st_ev[s_pend.ev], b))) {
        s_st_instance_splits++;
        return 0;
    }
    at = (s_f->ring_off + s_ubo_align - 1) & ~(s_ubo_align - 1);
    if (at != s_pend.cat + (VkDeviceSize)s_pend.count * VK_CONST_SIZE
     || at + VK_CONST_SIZE > RING_BYTES)
        return 0;
    at = ring_alloc(VK_CONST_SIZE, s_ubo_align, &map);
    if (!map)
        return 0;
    memcpy(map, b->vp_consts, VK_CONST_SIZE);
    s_pend.count++;
    s_st_inst++;
    return 1;
}

static void vk_draw_raw(const Nv2aRawBatch *b)
{
    VkSurf *s, *sampled[4];
    VkDepthBuf *d;
    VkProg *p;
    Nv2aPshKey pk;
    const uint32_t *r = b->regs;
    const uint32_t *idx;
    uint32_t n, i, cls;
    VkPrimitiveTopology topo;
    VkDescriptorImageInfo img[4];
    float tscale[4][2];
    PipeKey key;
    VkPipeline pipe;
    VkDescriptorBufferInfo ub[3];
    VkWriteDescriptorSet wr[7];
    uint32_t inst_room = 0;
    void *map;
    {
        /* RECOMP_VK_SKIP_BLEND=<hex dfactor>: drop blended draws with that
         * destination factor (bring-up: which pass makes a colour). */
        static int skip = -2;
        if (skip == -2) {
            const char *e = getenv("RECOMP_VK_SKIP_BLEND");
            skip = e && *e ? (int)strtol(e, NULL, 16) : -1;
        }
        if (skip >= 0 && r[0x304 / 4] && r[0x348 / 4] == (uint32_t)skip)
            return;
    }
    static VkPipeline cur_pipe;
    static uint32_t cur_pipe_gen;

    if (!ready())
        return;
    s_regs = r;
    s_batch = b;
    if (s_lat_slot >= 0)
        lat_poll();
    if (s_inst_on < 0) {
        const char *e = getenv("RECOMP_VK_INSTANCE");
        s_inst_on = !(e && *e == '0') && s_ubo_range >= VK_CONST_SIZE
                 && VK_CONST_SIZE % s_ubo_align == 0;
        if (s_inst_on && e && *e == '2')
            s_inst_alt = 1;                     /* debug: every other frame */
        fprintf(stderr, "  [VK] instancing %s (uniform range %u, alignment %u)\n",
                s_inst_on ? "on" : "off", s_ubo_range, (unsigned)s_ubo_align);
    }
    s_st_draws++;
    {
        int changed = regs_changed(r);
        if (pend_append(b, changed))
            return;
    }
    pend_flush();
    if (!prim_indices(b, &idx, &n, &topo, &cls) || !n)
        return;
    VT("draw: prim %u idx %u verts %u attrs %04X direct %04X xform %u surf %08X zeta %08X\n", b->prim, n,
       b->vertex_count, b->attr_present, b->attr_direct, b->xform, b->surface.color_va, b->zeta_va);
    s = target(&b->surface, b->zeta_va, &d);
    if (!s)
        return;
    if (s_st_touch)
        st_touch(s, d);
    s_drew_any = 1;
    psh_key(r, &pk);
    {
        uint32_t made = s_prog_made;
        uint64_t t0 = hz_now();
        p = prog_get(b, &pk);
        if (s_prog_made != made) {
            s_hz_progs += s_prog_made - made;
            s_hz_prog_ns += hz_now() - t0;
        }
    }
    if (!p)
        return;
    s_hz_draws++;

    /* Textures first: uploads end the rendering pass. */
    for (i = 0; i < 4; i++)
        bind_stage(r, (int)i, tscale[i], &img[i], &sampled[i]);
    /* A stage that samples the surface being drawn into (FlatOut 2's bloom
     * composite reads the scene while it overwrites it) is a feedback loop
     * in Vulkan: the GPU reads texels other fragments of the same draw are
     * writing, and the result moved with the tiles -- a wavy shimmer over
     * every bright car body. The NV2A reads what was there before the draw,
     * so it samples a copy of that. */
    for (i = 0; i < 4; i++)
        if (sampled[i] && sampled[i] == s)
            img[i].imageView = self_snapshot(s);
    for (i = 0; i < 4; i++)
        if (sampled[i] && sampled[i]->dirty && sampled[i] != s) {
            end_rendering();                 /* next begin_rendering barriers */
            break;
        }

    memset(&key, 0, sizeof key);
    key.prog = (int)(p - s_prog);
    if (r[0x304 / 4]) {
        key.blend = 1; key.bsrc = r[0x344 / 4]; key.bdst = r[0x348 / 4]; key.beq = r[0x350 / 4];
    }
    {
        uint32_t cm = r[0x358 / 4], m = 0;
        if (cm & 0x00010000u) m |= VK_COLOR_COMPONENT_R_BIT;
        if (cm & 0x00000100u) m |= VK_COLOR_COMPONENT_G_BIT;
        if (cm & 0x00000001u) m |= VK_COLOR_COMPONENT_B_BIT;
        if (cm & 0x01000000u) m |= VK_COLOR_COMPONENT_A_BIT;
        key.cmask = m;
    }
    key.depth = d != NULL;
    key.topo = cls;
    pipe = pipe_get(&key);
    if (!pipe)
        return;

    {
        /* Everything this draw puts in the ring, reserved now: a flush
         * later in the draw would reuse the ring under its own uniforms. */
        VkDeviceSize need = 2 * 4096 + sizeof(VsBlock) + sizeof(FsBlock) + VK_CONST_SIZE + (VkDeviceSize)n * 4
                          + NV2A_RAW_ATTRS * 16 + 16 * 16;
        uint32_t a;
        for (a = 0; a < NV2A_RAW_ATTRS; a++)
            if (b->attr_present & (1u << a)) {
                uint32_t st = (b->attr_direct & (1u << a)) ? b->direct[a].stride : 0;
                need += (VkDeviceSize)b->vertex_count * (st > 16 ? st : 16) + 16;
            }
        if (s_f->ring_off + need > RING_BYTES) {
            void *tmp;
            if (need > RING_BYTES) return;
            ring_alloc(RING_BYTES, 16, &tmp);       /* forces the flush */
            s_f->ring_off = 0;
        }
    }
    begin_rendering(s, d);
    s->dirty = 1;
    s->gen++;
    if (pipe != cur_pipe || cur_pipe_gen != s_cb_gen || s_pipe_foreign) {
        vkCmdBindPipeline(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
        cur_pipe = pipe;
        cur_pipe_gen = s_cb_gen;
        s_pipe_foreign = 0;
    }
    apply_dynamic(r, d != NULL, topo);
    set_surface_scissor(r, s);

    /* Uniforms. */
    {
        VsBlock *vb;
        FsBlock *fb;
        VkDeviceSize vat = ring_alloc(sizeof(VsBlock), s_ubo_align, &map);
        vb = (VsBlock *)map;
        if (!vb) return;
        vb->surf[0] = 2.0f / (float)s->w;
        vb->surf[1] = 2.0f / (float)s->h;
        vb->surf[2] = 1.0f / (float)zmax_of(r);
        vb->surf[3] = 0.5f - 0.5f * (float)s->w / (float)s->pw; /* see nv2a_snap */
        vb->snap_y = 0.5f - 0.5f * (float)s->h / (float)s->ph;
        memcpy(vb->m, b->composite, sizeof vb->m);
        memcpy(vb->vpoff, b->vp_offset, sizeof vb->vpoff);
        vb->aa[0] = b->aa_sx > 0 ? b->aa_sx : 1.0f;
        vb->aa[1] = b->aa_sy > 0 ? b->aa_sy : 1.0f;
        vb->xform = b->xform == 1 ? 1 : 0;
        ub[0].buffer = s_f->ring;
        ub[0].offset = vat;
        ub[0].range = sizeof(VsBlock);

        {
            VkDeviceSize fat = ring_alloc(sizeof(FsBlock), s_ubo_align, &map);
            fb = (FsBlock *)map;
            if (!fb) return;
            memset(fb, 0, sizeof *fb);
            for (i = 0; i < 4; i++) {
                fb->tscale[i][0] = tscale[i][0];
                fb->tscale[i][1] = tscale[i][1];
            }
            for (i = 0; i < 8; i++) {
                argb_vec4(r[0xA60 / 4 + i], fb->c0[i]);
                argb_vec4(r[0xA80 / 4 + i], fb->c1[i]);
            }
            argb_vec4(r[0x1E20 / 4], fb->fc0);
            argb_vec4(r[0x1E24 / 4], fb->fc1);
            {
                uint32_t fc = r[0x2A8 / 4];
                fb->fog[0] = byte_f(fc, 0); fb->fog[1] = byte_f(fc, 8);
                fb->fog[2] = byte_f(fc, 16); fb->fog[3] = byte_f(fc, 24);
            }
            fb->afunc = r[0x300 / 4] ? (int32_t)r[0x33C / 4] : 0x207;
            fb->aref = (float)(r[0x340 / 4] & 0xFF);
            nv2a_fog_params(r, b->xform, fb->fogp);
            ub[1].buffer = s_f->ring;
            ub[1].offset = fat;
            ub[1].range = sizeof(FsBlock);
        }
    }
    if (!upload_vertices(b))
        return;
    VkDeviceSize iat;
    VkIndexType itype;
    {
        if (b->vertex_count <= 65536) {
            uint16_t *o;
            iat = ring_alloc((VkDeviceSize)n * 2, 4, &map);
            o = (uint16_t *)map;
            if (!o) return;
            for (i = 0; i < n; i++)
                o[i] = (uint16_t)idx[i];
            itype = VK_INDEX_TYPE_UINT16;
            vkCmdBindIndexBuffer(s_cb, s_f->ring, iat, itype);
        } else {
            iat = ring_alloc((VkDeviceSize)n * 4, 4, &map);
            if (!map) return;
            memcpy(map, idx, (size_t)n * 4);
            itype = VK_INDEX_TYPE_UINT32;
            vkCmdBindIndexBuffer(s_cb, s_f->ring, iat, itype);
        }
    }
    {
        /* Constants last: repeats append theirs right behind (pend_append). */
        VkDeviceSize cat = ring_alloc(VK_CONST_SIZE, s_ubo_align, &map), range;
        if (!map) return;
        memcpy(map, b->vp_consts, VK_CONST_SIZE);
        range = (VkDeviceSize)VK_CONST_SIZE * VK_INST_MAX;
        if (range > s_ubo_range) range = s_ubo_range;
        if (cat + range > RING_BYTES) range = RING_BYTES - cat;
        range = range / VK_CONST_SIZE * VK_CONST_SIZE;
        inst_room = (uint32_t)(range / VK_CONST_SIZE);
        ub[2].buffer = s_f->ring;
        ub[2].offset = cat;
        ub[2].range = range;
    }
    memset(wr, 0, sizeof wr);
    for (i = 0; i < 7; i++) {
        wr[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        wr[i].dstBinding = i;
        wr[i].descriptorCount = 1;
        if (i < 2 || i == 6) {
            wr[i].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
            wr[i].pBufferInfo = &ub[i == 6 ? 2 : i];
        } else {
            wr[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            wr[i].pImageInfo = &img[i - 2];
        }
    }
    p_push_desc(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, s_layout, 0, 7, wr);
    if (s_st_on > 0) {
        /* Stereo probe: the frame's own draws with the eye transform off. */
        static const float flat[NV2A_EYE_PUSH_BYTES / 4];
        vkCmdPushConstants(s_cb, s_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, NV2A_EYE_PUSH_BYTES, flat);
        if (s_st_rec)
            st_rec_draw(b, s, d, p, pipe, &key, ub, img, sampled, iat, itype, n);
    }

    VT("  vkCmdDrawIndexed %u\n", n);
    /* The constants were the ring's last allocation, so a repeat's set
     * lands right behind them (pend_append). */
    if (pend_eligible(b) && inst_room > 1) {
        pend_hold(b, n, ub[2].offset, inst_room);
        if (s_pend.on && s_st_rec && s_st_n)
            s_pend.ev = (int)(s_st_n - 1);      /* recorded just above */
    } else {
        vkCmdDrawIndexed(s_cb, n, 1, 0, 0, 0);
        s_st_calls++;
    }
    if (s_vtrace > 0)
        s_vtrace--;
}

/* A clear of some colour channels only. vkCmdClearAttachments has no write
 * mask, so this draws one triangle over the rect with the channels as the
 * pipeline's colour write mask. Burnout 3 clears its reflection cube faces
 * with A alone (0x83): the alpha is a highlight mask that only the light
 * fittings write, and without the clear it stayed 1 over every wall. */
static VkPipelineLayout s_clr_layout;
static VkShaderModule s_clr_vs, s_clr_fs;
static VkPipeline s_clr_pipe[16][2][3];         /* [write mask][depth attached][1, 2, 4 samples] */

static VkPipeline clear_pipe_ms(uint32_t vkmask, int depth, uint32_t samples);
static VkPipeline clear_pipe(uint32_t vkmask, int depth)
{
    return clear_pipe_ms(vkmask, depth, 1);
}

static VkPipeline clear_pipe_ms(uint32_t vkmask, int depth, uint32_t samples)
{
    VkGraphicsPipelineCreateInfo ci = { VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO };
    VkPipelineShaderStageCreateInfo st[2];
    VkPipelineVertexInputStateCreateInfo vi = { VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO };
    VkPipelineInputAssemblyStateCreateInfo ia = { VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO };
    VkPipelineViewportStateCreateInfo vp = { VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO };
    VkPipelineRasterizationStateCreateInfo rs = { VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO };
    VkPipelineMultisampleStateCreateInfo ms = { VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO };
    VkPipelineDepthStencilStateCreateInfo ds = { VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO };
    VkPipelineColorBlendAttachmentState ba;
    VkPipelineColorBlendStateCreateInfo cb = { VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO };
    VkPipelineDynamicStateCreateInfo dy = { VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO };
    VkPipelineRenderingCreateInfo rci = { VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO };
    VkFormat cfmt = VK_FORMAT_B8G8R8A8_UNORM;
    static const VkDynamicState dyn[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    VkPipeline *pp = &s_clr_pipe[vkmask & 15][depth != 0][samples >= 4 ? 2 : samples == 2 ? 1 : 0];

    if (*pp)
        return *pp;
    if (!s_clr_layout) {
        VkPushConstantRange pc = { VK_SHADER_STAGE_FRAGMENT_BIT, 0, 16 };
        VkPipelineLayoutCreateInfo pli = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
        pli.pushConstantRangeCount = 1;
        pli.pPushConstantRanges = &pc;
        if (vkCreatePipelineLayout(s_dev, &pli, NULL, &s_clr_layout) != VK_SUCCESS)
            return VK_NULL_HANDLE;
        s_clr_vs = compile(GLSLANG_STAGE_VERTEX,
            "#version 450\n"
            "void main() {\n"
            "    vec2 p = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);\n"
            "    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);\n"
            "}\n");
        s_clr_fs = compile(GLSLANG_STAGE_FRAGMENT,
            "#version 450\n"
            "layout(push_constant) uniform P { vec4 c; };\n"
            "layout(location = 0) out vec4 o;\n"
            "void main() { o = c; }\n");
    }
    if (!s_clr_vs || !s_clr_fs)
        return VK_NULL_HANDLE;
    memset(st, 0, sizeof st);
    st[0].sType = st[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    st[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    st[0].module = s_clr_vs;
    st[0].pName = "main";
    st[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    st[1].module = s_clr_fs;
    st[1].pName = "main";
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    vp.viewportCount = 1;
    vp.scissorCount = 1;
    rs.polygonMode = VK_POLYGON_MODE_FILL;
    rs.cullMode = VK_CULL_MODE_NONE;
    rs.lineWidth = 1.0f;
    ms.rasterizationSamples = samples >= 4 ? VK_SAMPLE_COUNT_4_BIT : samples == 2 ? VK_SAMPLE_COUNT_2_BIT
                                                                 : VK_SAMPLE_COUNT_1_BIT;
    memset(&ba, 0, sizeof ba);
    ba.colorWriteMask = vkmask & 15;
    cb.attachmentCount = 1;
    cb.pAttachments = &ba;
    dy.dynamicStateCount = (uint32_t)(sizeof dyn / sizeof dyn[0]);
    dy.pDynamicStates = dyn;
    rci.colorAttachmentCount = 1;
    rci.pColorAttachmentFormats = &cfmt;
    if (depth) {
        rci.depthAttachmentFormat = s_depth_fmt;
        rci.stencilAttachmentFormat = s_depth_fmt;
    }
    ci.pNext = &rci;
    ci.stageCount = 2;
    ci.pStages = st;
    ci.pVertexInputState = &vi;
    ci.pInputAssemblyState = &ia;
    ci.pViewportState = &vp;
    ci.pRasterizationState = &rs;
    ci.pMultisampleState = &ms;
    ci.pDepthStencilState = &ds;
    ci.pColorBlendState = &cb;
    ci.pDynamicState = &dy;
    ci.layout = s_clr_layout;
    if (vkCreateGraphicsPipelines(s_dev, s_pcache, 1, &ci, NULL, pp) != VK_SUCCESS) {
        LOGE("clear pipeline creation failed\n");
        *pp = VK_NULL_HANDLE;
    }
    return *pp;
}

static void vk_clear(const Nv2aSurface *sf, const Nv2aRenderState *rs,
                     uint32_t flags, uint32_t argb, uint32_t zstencil)
{
    VkSurf *s;
    VkDepthBuf *d;
    VkClearAttachment ca[2];
    VkClearRect rect;
    uint32_t nca = 0;

    if (!ready())
        return;
    pend_flush();
    s = target(sf, rs ? rs->zeta_va : 0, &d);
    if (!s)
        return;
    if (s_st_touch)
        st_touch(s, d);
    memset(&rect, 0, sizeof rect);
    rect.layerCount = 1;
    rect.rect.extent.width = s->pw;
    rect.rect.extent.height = s->ph;
    if (s_regs) {
        uint32_t hz = s_regs[0x1D98 / 4], vt = s_regs[0x1D9C / 4];
        uint32_t x0 = (hz & 0xFFFF) * s->aa_sx, x1 = ((hz >> 16) + 1) * s->aa_sx;
        uint32_t y0 = (vt & 0xFFFF) * s->aa_sy, y1 = ((vt >> 16) + 1) * s->aa_sy;
        if (x1 > s->w) x1 = s->w;
        if (y1 > s->h) y1 = s->h;
        if (x1 > x0 && y1 > y0) {
            uint32_t px0 = to_stored(x0, s->pw, s->w), py0 = to_stored(y0, s->ph, s->h);
            rect.rect.offset.x = (int32_t)px0;
            rect.rect.offset.y = (int32_t)py0;
            rect.rect.extent.width = to_stored(x1, s->pw, s->w) - px0;
            rect.rect.extent.height = to_stored(y1, s->ph, s->h) - py0;
        }
    }
    if (d && rect.rect.extent.width > d->pw - (uint32_t)rect.rect.offset.x)
        rect.rect.extent.width = d->pw - (uint32_t)rect.rect.offset.x;
    if (d && rect.rect.extent.height > d->ph - (uint32_t)rect.rect.offset.y)
        rect.rect.extent.height = d->ph - (uint32_t)rect.rect.offset.y;
    memset(ca, 0, sizeof ca);
    if ((flags & 0xF0) == 0xF0) {
        /* The clear value is in the surface's own format (as xemu reads
         * it): a R5G6B5 target's white is 0xFFFF. Taken as A8R8G8B8 that is
         * A=0 R=0 G=B=255 -- FlatOut 2 clears its car-shadow target white,
         * multiplies the ground by it, and every shadow came out teal. */
        uint32_t cf = s_regs ? s_regs[0x0208 / 4] & 0xF : 0;
        if (cf == 3) {                                  /* R5G6B5 */
            uint32_t r5 = (argb >> 11) & 0x1F, g6 = (argb >> 5) & 0x3F, b5 = argb & 0x1F;
            argb = 0xFF000000u | ((r5 << 3 | r5 >> 2) << 16) | ((g6 << 2 | g6 >> 4) << 8)
                 | (b5 << 3 | b5 >> 2);
        } else if (cf == 1 || cf == 2) {                /* X1R5G5B5 */
            uint32_t r5 = (argb >> 10) & 0x1F, g5 = (argb >> 5) & 0x1F, b5 = argb & 0x1F;
            argb = 0xFF000000u | ((r5 << 3 | r5 >> 2) << 16) | ((g5 << 3 | g5 >> 2) << 8)
                 | (b5 << 3 | b5 >> 2);
        }
        ca[nca].aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        ca[nca].colorAttachment = 0;
        argb_vec4(argb, ca[nca].clearValue.color.float32);
        nca++;
    }
    if (d && (flags & 0x3)) {
        uint32_t zmax = s_regs ? zmax_of(s_regs) : 0xFFFFFFu;
        uint32_t z = zmax == 0xFFFFu ? (zstencil & 0xFFFF) : (zstencil >> 8);
        ca[nca].aspectMask = ((flags & 1) ? VK_IMAGE_ASPECT_DEPTH_BIT : 0) |
                             ((flags & 2) ? VK_IMAGE_ASPECT_STENCIL_BIT : 0);
        ca[nca].clearValue.depthStencil.depth = (float)((double)z / (double)zmax);
        ca[nca].clearValue.depthStencil.stencil = zstencil & 0xFF;
        nca++;
    }
    if ((flags & 0xF0) && (flags & 0xF0) != 0xF0) {
        /* CLEAR_SURFACE R 0x10, G 0x20, B 0x40, A 0x80: the same order as
         * VkColorComponentFlags. */
        VkPipeline cp = clear_pipe((flags >> 4) & 0xF, d != NULL);
        if (cp) {
            float c[4];
            argb_vec4(argb, c);
            begin_rendering(s, d);
            vkCmdBindPipeline(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, cp);
            vkCmdSetScissor(s_cb, 0, 1, &rect.rect);
            s_sc_cur = rect.rect;
            vkCmdPushConstants(s_cb, s_clr_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, 16, c);
            vkCmdDraw(s_cb, 3, 1, 0, 0);
            if (s_st_rec)
                st_rec_mclear(s, d, (flags >> 4) & 0xF, c, &rect.rect);
            s_pipe_foreign = 1;                 /* the next draw rebinds its own */
            s_dyn_valid = 0;                    /* and resets its dynamic state */
            s_cb_gen++;                         /* incl. vertex input (cached per gen) */
            s->dirty = 1;
            s->gen++;
        }
    }
    if (!nca)
        return;
    VT("clear %08X %ux%u flags %X rect %d,%d %ux%u depth %p\n", s->va, s->pw, s->ph, flags,
       rect.rect.offset.x, rect.rect.offset.y, rect.rect.extent.width, rect.rect.extent.height, (void *)d);
    begin_rendering(s, d);
    vkCmdClearAttachments(s_cb, nca, ca, 1, &rect);
    if (s_st_rec)
        st_rec_clear(s, d, ca, nca, &rect.rect);
    VT("  cleared\n");
    s->dirty = 1;
    s->gen++;
}

static int s_dump_alpha;                /* dump_bmp writes the alpha channel as grey */
static void dump_bmp(const char *path, const uint8_t *bgra, uint32_t w, uint32_t h)
{
    FILE *f = fopen(path, "wb");
    uint8_t hdr[54] = { 'B', 'M' };
    uint32_t row = w * 3, pad = (4 - (row & 3)) & 3, size = 54 + (row + pad) * h, y, x;
    if (!f)
        return;
    memcpy(hdr + 2, &size, 4);
    hdr[10] = 54; hdr[14] = 40;
    memcpy(hdr + 18, &w, 4);
    memcpy(hdr + 22, &h, 4);
    hdr[26] = 1; hdr[28] = 24;
    fwrite(hdr, 1, 54, f);
    for (y = h; y-- > 0; ) {
        const uint8_t *p = bgra + (size_t)y * w * 4;
        for (x = 0; x < w; x++) {
            if (s_dump_alpha) {
                uint8_t g[3] = { p[x * 4 + 3], p[x * 4 + 3], p[x * 4 + 3] };
                fwrite(g, 1, 3, f);
            } else {
                fwrite(p + x * 4, 1, 3, f);
            }
        }
        fwrite("\0\0\0", 1, pad, f);
    }
    fclose(f);
}

/* RECOMP_GL_DUMP: read the surface back (waits for the GPU). */
static void dump_surface(VkSurf *s, const char *path)
{
    VkBufferCreateInfo bci = { VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO };
    VkBuffer buf;
    VkDeviceMemory mem;
    VkMemoryRequirements rq;
    VkBufferImageCopy rg;
    void *ptr;

    bci.size = (VkDeviceSize)s->pw * s->ph * 4;
    bci.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    if (vkCreateBuffer(s_dev, &bci, NULL, &buf) != VK_SUCCESS)
        return;
    vkGetBufferMemoryRequirements(s_dev, buf, &rq);
    mem = alloc_mem(rq, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    if (!mem) { vkDestroyBuffer(s_dev, buf, NULL); return; }
    vkBindBufferMemory(s_dev, buf, mem, 0);
    end_rendering();
    barrier_all();
    memset(&rg, 0, sizeof rg);
    rg.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    rg.imageSubresource.layerCount = 1;
    rg.imageExtent.width = s->pw;
    rg.imageExtent.height = s->ph;
    rg.imageExtent.depth = 1;
    vkCmdCopyImageToBuffer(s_cb, s->image, VK_IMAGE_LAYOUT_GENERAL, buf, 1, &rg);
    if (!flush_frame_wait(ST_FLUSH_READBACK)) {
        vkDestroyBuffer(s_dev, buf, NULL);
        vkFreeMemory(s_dev, mem, NULL);
        return;
    }
    if (vkMapMemory(s_dev, mem, 0, bci.size, 0, &ptr) == VK_SUCCESS) {
        dump_bmp(path, (const uint8_t *)ptr, s->pw, s->ph);
        /* RECOMP_VK_DUMP_RAW=1: also <path>.raw, the stored BGRA bytes with
         * alpha (the BMP drops it). */
        if (getenv("RECOMP_VK_DUMP_RAW")) {
            char rp[300];
            FILE *f;
            snprintf(rp, sizeof rp, "%s.raw", path);
            if ((f = fopen(rp, "wb")) != NULL) {
                fwrite(ptr, 4, (size_t)s->pw * s->ph, f);
                fclose(f);
            }
        }
        vkUnmapMemory(s_dev, mem);
    }
    vkDestroyBuffer(s_dev, buf, NULL);
    vkFreeMemory(s_dev, mem, NULL);
}

/* ── Present pass (FXAA) ──────────────────────────────────────────────
 * RECOMP_VK_FXAA=0: the presented surface is blitted to the swapchain as
 * before. Otherwise one full-screen draw scales it with FXAA 3.11 (quality
 * preset, 8 search steps) worked out in the surface's texels: a fixed GPU
 * cost per frame, no draws or CPU work added. */
static int s_fxaa = -1;
static VkDescriptorSetLayout s_pp_dsl;
static VkPipelineLayout      s_pp_layout;
static VkSampler             s_pp_sampler;
static struct { VkFormat fmt; VkPipeline pipe; } s_pp[2];

static const char s_pp_vs[] =
    "#version 450\n"
    "void main() {\n"
    "    vec2 p = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);\n"
    "    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);\n"
    "}\n";

static const char s_pp_fs[] =
    "#version 450\n"
    "layout(set = 0, binding = 0) uniform sampler2D src;\n"
    "layout(push_constant) uniform P { vec4 rect; vec4 rcp; } pc;\n"
    "layout(location = 0) out vec4 o;\n"
    "float L(vec3 c) { return dot(c, vec3(0.299, 0.587, 0.114)); }\n"
    "float Lat(vec2 uv) { return L(textureLod(src, uv, 0.0).rgb); }\n"
    "#define LO(x, y) L(textureLodOffset(src, uv, 0.0, ivec2(x, y)).rgb)\n"
    "const float Q[8] = float[](1.0, 1.0, 1.0, 1.5, 2.0, 2.0, 4.0, 8.0);\n"
    "void main() {\n"
    "    vec2 uv = (gl_FragCoord.xy - pc.rect.xy) / pc.rect.zw;\n"
    "    vec2 r = pc.rcp.xy;\n"
    "    vec4 cM = textureLod(src, uv, 0.0);\n"
    "    float lM = L(cM.rgb), lD = LO(0, 1), lU = LO(0, -1), lL = LO(-1, 0), lR = LO(1, 0);\n"
    "    float mx = max(lM, max(max(lD, lU), max(lL, lR)));\n"
    "    float mn = min(lM, min(min(lD, lU), min(lL, lR)));\n"
    "    float range = mx - mn;\n"
    "    if (range < max(0.0312, mx * 0.125)) { o = vec4(cM.rgb, 1.0); return; }\n"
    "    float lDL = LO(-1, 1), lUR = LO(1, -1), lUL = LO(-1, -1), lDR = LO(1, 1);\n"
    "    float lDU = lD + lU, lLR = lL + lR;\n"
    "    float lLc = lDL + lUL, lDc = lDL + lDR, lRc = lDR + lUR, lUc = lUR + lUL;\n"
    "    float eH = abs(-2.0 * lL + lLc) + abs(-2.0 * lM + lDU) * 2.0 + abs(-2.0 * lR + lRc);\n"
    "    float eV = abs(-2.0 * lU + lUc) + abs(-2.0 * lM + lLR) * 2.0 + abs(-2.0 * lD + lDc);\n"
    "    bool hor = eH >= eV;\n"
    "    float l1 = hor ? lU : lL, l2 = hor ? lD : lR;\n"
    "    float g1 = l1 - lM, g2 = l2 - lM;\n"
    "    bool steep1 = abs(g1) >= abs(g2);\n"
    "    float gs = 0.25 * max(abs(g1), abs(g2));\n"
    "    float step = hor ? r.y : r.x, avg;\n"
    "    if (steep1) { step = -step; avg = 0.5 * (l1 + lM); } else avg = 0.5 * (l2 + lM);\n"
    "    vec2 cur = uv;\n"
    "    if (hor) cur.y += step * 0.5; else cur.x += step * 0.5;\n"
    "    vec2 off = hor ? vec2(r.x, 0.0) : vec2(0.0, r.y);\n"
    "    vec2 uv1 = cur - off, uv2 = cur + off;\n"
    "    float e1 = Lat(uv1) - avg, e2 = Lat(uv2) - avg;\n"
    "    bool r1 = abs(e1) >= gs, r2 = abs(e2) >= gs;\n"
    "    if (!r1) uv1 -= off;\n"
    "    if (!r2) uv2 += off;\n"
    "    for (int i = 2; i < 8 && !(r1 && r2); i++) {\n"
    "        if (!r1) e1 = Lat(uv1) - avg;\n"
    "        if (!r2) e2 = Lat(uv2) - avg;\n"
    "        r1 = abs(e1) >= gs; r2 = abs(e2) >= gs;\n"
    "        if (!r1) uv1 -= off * Q[i];\n"
    "        if (!r2) uv2 += off * Q[i];\n"
    "    }\n"
    "    float d1 = hor ? uv.x - uv1.x : uv.y - uv1.y;\n"
    "    float d2 = hor ? uv2.x - uv.x : uv2.y - uv.y;\n"
    "    bool dir1 = d1 < d2;\n"
    "    float px = -min(d1, d2) / (d1 + d2) + 0.5;\n"
    "    bool ok = ((dir1 ? e1 : e2) < 0.0) != (lM < avg);\n"
    "    float fin = ok ? px : 0.0;\n"
    "    float la = (1.0 / 12.0) * (2.0 * (lDU + lLR) + lLc + lRc);\n"
    "    float s1 = clamp(abs(la - lM) / range, 0.0, 1.0);\n"
    "    float s2 = (-2.0 * s1 + 3.0) * s1 * s1;\n"
    "    fin = max(fin, s2 * s2 * 0.75);\n"
    "    if (hor) uv.y += fin * step; else uv.x += fin * step;\n"
    "    o = vec4(textureLod(src, uv, 0.0).rgb, 1.0);\n"
    "}\n";

static int fxaa_on(void)
{
    if (s_fxaa < 0) {
        const char *e = getenv("RECOMP_VK_FXAA");
        s_fxaa = !(e && *e == '0');
    }
    return s_fxaa && nv2a_vk_fxaa;
}

static VkPipeline pp_pipe(VkFormat fmt)
{
    VkGraphicsPipelineCreateInfo ci = { VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO };
    VkPipelineShaderStageCreateInfo st[2];
    VkPipelineVertexInputStateCreateInfo vi = { VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO };
    VkPipelineInputAssemblyStateCreateInfo ia = { VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO };
    VkPipelineViewportStateCreateInfo vp = { VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO };
    VkPipelineRasterizationStateCreateInfo rs = { VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO };
    VkPipelineMultisampleStateCreateInfo ms = { VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO };
    VkPipelineColorBlendAttachmentState ba;
    VkPipelineColorBlendStateCreateInfo cb = { VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO };
    VkPipelineDynamicStateCreateInfo dy = { VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO };
    VkPipelineRenderingCreateInfo rci = { VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO };
    static const VkDynamicState dyn[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    VkShaderModule vs, fs;
    VkPipeline pipe = VK_NULL_HANDLE;
    int i;

    for (i = 0; i < 2; i++)
        if (s_pp[i].pipe && s_pp[i].fmt == fmt)
            return s_pp[i].pipe;
    if (!s_pp_layout) {
        VkDescriptorSetLayoutBinding b = { 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
                                           VK_SHADER_STAGE_FRAGMENT_BIT, NULL };
        VkDescriptorSetLayoutCreateInfo lci = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO };
        VkPushConstantRange pr = { VK_SHADER_STAGE_FRAGMENT_BIT, 0, 32 };
        VkPipelineLayoutCreateInfo pli = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
        VkSamplerCreateInfo sci = { VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO };
        lci.flags = VK_DESCRIPTOR_SET_LAYOUT_CREATE_PUSH_DESCRIPTOR_BIT_KHR;
        lci.bindingCount = 1;
        lci.pBindings = &b;
        if (vkCreateDescriptorSetLayout(s_dev, &lci, NULL, &s_pp_dsl) != VK_SUCCESS)
            return VK_NULL_HANDLE;
        pli.setLayoutCount = 1;
        pli.pSetLayouts = &s_pp_dsl;
        pli.pushConstantRangeCount = 1;
        pli.pPushConstantRanges = &pr;
        if (vkCreatePipelineLayout(s_dev, &pli, NULL, &s_pp_layout) != VK_SUCCESS)
            return VK_NULL_HANDLE;
        sci.magFilter = sci.minFilter = VK_FILTER_LINEAR;
        sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        if (vkCreateSampler(s_dev, &sci, NULL, &s_pp_sampler) != VK_SUCCESS)
            return VK_NULL_HANDLE;
    }
    vs = compile(GLSLANG_STAGE_VERTEX, s_pp_vs);
    fs = compile(GLSLANG_STAGE_FRAGMENT, s_pp_fs);
    if (vs && fs) {
        memset(st, 0, sizeof st);
        st[0].sType = st[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        st[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        st[0].module = vs;
        st[0].pName = "main";
        st[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        st[1].module = fs;
        st[1].pName = "main";
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        vp.viewportCount = vp.scissorCount = 1;
        rs.polygonMode = VK_POLYGON_MODE_FILL;
        rs.lineWidth = 1.0f;
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        memset(&ba, 0, sizeof ba);
        ba.colorWriteMask = 0xF;
        cb.attachmentCount = 1;
        cb.pAttachments = &ba;
        dy.dynamicStateCount = 2;
        dy.pDynamicStates = dyn;
        rci.colorAttachmentCount = 1;
        rci.pColorAttachmentFormats = &fmt;
        ci.pNext = &rci;
        ci.stageCount = 2;
        ci.pStages = st;
        ci.pVertexInputState = &vi;
        ci.pInputAssemblyState = &ia;
        ci.pViewportState = &vp;
        ci.pRasterizationState = &rs;
        ci.pMultisampleState = &ms;
        ci.pColorBlendState = &cb;
        ci.pDynamicState = &dy;
        ci.layout = s_pp_layout;
        if (vkCreateGraphicsPipelines(s_dev, s_pcache, 1, &ci, NULL, &pipe) != VK_SUCCESS)
            pipe = VK_NULL_HANDLE;
    }
    if (vs) vkDestroyShaderModule(s_dev, vs, NULL);
    if (fs) vkDestroyShaderModule(s_dev, fs, NULL);
    if (!pipe) {
        LOGE("FXAA pipeline failed; presenting with a blit\n");
        s_fxaa = 0;
        return VK_NULL_HANDLE;
    }
    i = s_pp[0].pipe ? 1 : 0;
    if (s_pp[i].pipe)
        vkDestroyPipeline(s_dev, s_pp[i].pipe, NULL);   /* a third format: never in practice */
    s_pp[i].fmt = fmt;
    s_pp[i].pipe = pipe;
    return pipe;
}

/* Surface s, FXAA'd and scaled into the rectangle (dx, dy, dw, dh) of dst
 * (cleared to black around it), left in layout `final`. Recorded outside
 * rendering; 0 = not recorded (use the blit). */
static int present_fxaa(VkSurf *s, VkImage dst, VkImageView dview, VkFormat fmt, VkExtent2D ext,
                        int dx, int dy, int dw, int dh, VkImageLayout final,
                        VkPipelineStageFlags final_stage)
{
    VkPipeline pipe = pp_pipe(fmt);
    VkImageMemoryBarrier b = { VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
    VkRenderingAttachmentInfo ca = { VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO };
    VkRenderingInfo ri = { VK_STRUCTURE_TYPE_RENDERING_INFO };
    VkViewport vp = { (float)dx, (float)dy, (float)dw, (float)dh, 0.0f, 1.0f };
    VkRect2D sc = { { dx, dy }, { (uint32_t)dw, (uint32_t)dh } };
    VkDescriptorImageInfo ii;
    VkWriteDescriptorSet wr = { VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET };
    float pc[8];

    if (!pipe || !dview)
        return 0;
    end_rendering();
    b.srcAccessMask = 0;
    b.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    b.newLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = dst;
    b.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    b.subresourceRange.levelCount = 1;
    b.subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(s_cb, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                         VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, 0, 0, NULL, 0, NULL, 1, &b);
    ca.imageView = dview;
    ca.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    ca.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    ca.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    ca.clearValue.color.float32[3] = 1.0f;
    ri.renderArea.extent = ext;
    ri.layerCount = 1;
    ri.colorAttachmentCount = 1;
    ri.pColorAttachments = &ca;
    p_begin_rendering(s_cb, &ri);
    vkCmdBindPipeline(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    vkCmdSetViewport(s_cb, 0, 1, &vp);
    vkCmdSetScissor(s_cb, 0, 1, &sc);
    ii.sampler = s_pp_sampler;
    ii.imageView = s->view;
    ii.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    wr.dstBinding = 0;
    wr.descriptorCount = 1;
    wr.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    wr.pImageInfo = &ii;
    p_push_desc(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, s_pp_layout, 0, 1, &wr);
    pc[0] = (float)dx; pc[1] = (float)dy; pc[2] = (float)dw; pc[3] = (float)dh;
    pc[4] = 1.0f / (float)s->pw; pc[5] = 1.0f / (float)s->ph; pc[6] = pc[7] = 0.0f;
    vkCmdPushConstants(s_cb, s_pp_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof pc, pc);
    vkCmdDraw(s_cb, 3, 1, 0, 0);
    p_end_rendering(s_cb);
    b.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    b.dstAccessMask = final == VK_IMAGE_LAYOUT_GENERAL ? VK_ACCESS_MEMORY_READ_BIT : 0;
    b.oldLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    b.newLayout = final;
    vkCmdPipelineBarrier(s_cb, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, final_stage,
                         0, 0, NULL, 0, NULL, 1, &b);
    s_dyn_valid = 0;
    return 1;
}

/* RECOMP_GL_DUMP while headless: the FXAA'd frame too, at the surface's
 * size (<prefix>NNNNN_fxaa.bmp), to check the pass without a window. */
static void dump_fxaa(VkSurf *s, const char *path)
{
    static VkSurf t;
    if (t.image && (t.pw != s->pw || t.ph != s->ph)) {
        garbage_add(t.image, t.view, t.mem);
        memset(&t, 0, sizeof t);
    }
    if (!t.image) {
        t.pw = s->pw; t.ph = s->ph;
        if (!make_image(t.pw, t.ph, VK_FORMAT_B8G8R8A8_UNORM,
                        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                        VK_IMAGE_ASPECT_COLOR_BIT, &t.image, &t.view, &t.mem)) {
            memset(&t, 0, sizeof t);
            return;
        }
    }
    {
        VkExtent2D ext = { t.pw, t.ph };
        if (present_fxaa(s, t.image, t.view, VK_FORMAT_B8G8R8A8_UNORM, ext, 0, 0,
                         (int)t.pw, (int)t.ph, VK_IMAGE_LAYOUT_GENERAL,
                         VK_PIPELINE_STAGE_ALL_COMMANDS_BIT))
            dump_surface(&t, path);
    }
}

static uint64_t s_guest_flip_ns;          /* last flip the title made (overlay below) */
static int s_overlay_flip;                 /* vk_flip called for the overlay */
static int s_burst;                        /* RECOMP_VK_DUMP_BURST frames left */

/* The host's per-frame hook (switch_saltynx.c: the frame rate for SaltyNX
 * overlays), with the rendered picture's size. Weak and undefined
 * elsewhere: the call is skipped. */
extern void nv2a_host_frame_presented(uint32_t width, uint32_t height) __attribute__((weak));

/* ── Stereo probe: replay ─────────────────────────────────────────────
 *
 * At the flip of a recorded frame the clears and draws into the presented
 * surface (P) are drawn again, in order, into eye images of P's size:
 *   colour   starts as P was when the frame first touched it
 *   depth    one per depth buffer P's draws use, from its frame-start copy
 *   self     a draw that samples P (the bloom composite) samples a copy of
 *            the eye image made just before it, not the flat snapshot
 *   world    a vertex program with a viewport conversion and a perspective
 *            projection in its position rows: oPos = eye.m * oPos before the
 *            conversion, eye.m = P_eye * V_eye<-game * inverse(P_game), P_eye
 *            the draw's own projection (the game's field of view)
 *   others   as recorded (screen-space 2D, the HUD, full-screen passes)
 * Other surfaces are sampled as the frame left them (stage 1: no target
 * graph; a draw whose source changed after it was recorded counts as stale).
 * Fixed eyes, one replay each (RECOMP_STEREO_IPD metres, default 0.064;
 * RECOMP_STEREO_BIG, default 0.64, for a visible check; RECOMP_STEREO_YAW
 * degrees, default 10; RECOMP_STEREO_SCALE game units per metre, default 1):
 *   I  identity matrix (must equal the flat frame)
 *   Z  the computed matrix with no offset and no turn (numerically ~I)
 *   L, R      eyes at -/+ IPD/2;   Lb, Rb  at -/+ BIG/2
 *   YL, YR    the centre eye turned left / right by YAW
 * dumped as <RECOMP_GL_DUMP prefix>NNNNN_st<variant>.bmp next to the flat
 * NNNNN.bmp of the same frame. "[stereo]" log lines carry the inventory. */
typedef struct { VkImage img; VkImageView view; VkDeviceMemory mem; uint32_t pw, ph, samples; } StImg;
typedef struct {
    const char *name;
    int identity; float ex_m; float yaw;     /* the probe's fixed eyes */
    int xr; nvkxr_eye xe; float scale;       /* an OpenXR eye (or the probe's at eye size) */
    int fdm_eye;                             /* renderer-owned left/right density map */
    int z_h;                                 /* the probe's XLz/XRz: h from z for every draw */
} StEye;
#define ST_VARIANTS 8
static StImg    s_st_col[ST_VARIANTS], s_st_dep[2], s_st_snap;
static uint32_t s_st_dep_ident[2];
static VkImageView s_st_pass_c, s_st_pass_d;
static int s_st_pass_fdm;
static uint32_t s_st_pass_view_mask;
static float    s_st_ipd = 0.064f, s_st_big = 0.64f, s_st_yaw = 10.0f, s_st_scale = 1.0f;
static uint32_t s_st_every, s_st_from, s_st_drawlog = 2;
static uint64_t s_st_frames, s_st_spoilt;

/* A multisampled colour or depth image (the headset's MSAA eyes), GENERAL. */
static int make_image_s(uint32_t w, uint32_t h, VkFormat fmt, VkImageUsageFlags usage, VkImageAspectFlags aspect,
                        uint32_t samples, VkImage *img, VkImageView *view, VkDeviceMemory *mem)
{
    VkImageCreateInfo ci = { VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO };
    VkImageViewCreateInfo vi = { VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
    VkMemoryRequirements rq;
    ci.imageType = VK_IMAGE_TYPE_2D;
    ci.format = fmt;
    ci.extent.width = w;
    ci.extent.height = h;
    ci.extent.depth = 1;
    ci.mipLevels = 1;
    ci.arrayLayers = 1;
    ci.samples = (VkSampleCountFlagBits)samples;
    ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.usage = usage;
    if (vkCreateImage(s_dev, &ci, NULL, img) != VK_SUCCESS)
        return 0;
    vkGetImageMemoryRequirements(s_dev, *img, &rq);
    *mem = alloc_mem(rq, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (!*mem || vkBindImageMemory(s_dev, *img, *mem, 0) != VK_SUCCESS) {
        vkDestroyImage(s_dev, *img, NULL);
        if (*mem) vkFreeMemory(s_dev, *mem, NULL);
        *img = VK_NULL_HANDLE; *mem = VK_NULL_HANDLE;
        return 0;
    }
    vi.image = *img;
    vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vi.format = fmt;
    vi.subresourceRange.aspectMask = (aspect & VK_IMAGE_ASPECT_DEPTH_BIT)
                                   ? VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT : aspect;
    vi.subresourceRange.levelCount = 1;
    vi.subresourceRange.layerCount = 1;
    if (vkCreateImageView(s_dev, &vi, NULL, view) != VK_SUCCESS) {
        vkDestroyImage(s_dev, *img, NULL);
        vkFreeMemory(s_dev, *mem, NULL);
        *img = VK_NULL_HANDLE; *mem = VK_NULL_HANDLE;
        return 0;
    }
    image_to_general(*img, aspect);
    return 1;
}

static int st_img_s(StImg *im, uint32_t w, uint32_t h, int kind, uint32_t samples);
static int st_img(StImg *im, uint32_t w, uint32_t h, int kind)   /* 0 colour, 1 depth, 2 snapshot */
{
    return st_img_s(im, w, h, kind, 1);
}

static int st_img_s(StImg *im, uint32_t w, uint32_t h, int kind, uint32_t samples)
{
    int ok;
    if (samples < 1)
        samples = 1;
    if (im->img && im->pw == w && im->ph == h && im->samples == samples)
        return 1;
    if (im->img)
        garbage_add(im->img, im->view, im->mem);
    memset(im, 0, sizeof *im);
    if (samples > 1)
        ok = kind == 1
            ? make_image_s(w, h, s_depth_fmt, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                           VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, samples, &im->img, &im->view, &im->mem)
            : make_image_s(w, h, VK_FORMAT_B8G8R8A8_UNORM, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                           VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                           VK_IMAGE_ASPECT_COLOR_BIT, samples, &im->img, &im->view, &im->mem);
    else if (kind == 1)
        ok = make_image(w, h, s_depth_fmt, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                        VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                        VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, &im->img, &im->view, &im->mem);
    else
        ok = make_image(w, h, VK_FORMAT_B8G8R8A8_UNORM,
                        kind == 2 ? VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT
                                  : VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                                    VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                        VK_IMAGE_ASPECT_COLOR_BIT, &im->img, &im->view, &im->mem);
    if (!ok) {
        memset(im, 0, sizeof *im);
        return 0;
    }
    im->pw = w; im->ph = h; im->samples = samples;
    return 1;
}

/* A private two-layer replay target. Only all owns the image/memory; each
 * eye owns its 2D view. Finals remain the existing independent XR slot images. */
typedef struct { StImg all, eye[2]; } StPair;
static StPair s_mv_color, s_mv_depth[2];
static uint32_t s_mv_frames, s_mv_world_draws, s_mv_eye_draws;
static int s_mv_announced;

static void st_pair_discard(StPair *p)
{
    uint32_t e;
    for (e = 0; e < 2; e++)
        if (p->eye[e].view)
            garbage_add(VK_NULL_HANDLE, p->eye[e].view, VK_NULL_HANDLE);
    if (p->all.img)
        garbage_add(p->all.img, p->all.view, p->all.mem);
    memset(p, 0, sizeof *p);
}

static int st_pair_image(StPair *p, uint32_t w, uint32_t h, int depth)
{
    uint32_t e;
    VkFormat fmt = depth ? s_depth_fmt : VK_FORMAT_B8G8R8A8_UNORM;
    VkImageAspectFlags aspect = depth ? VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT
                                      : VK_IMAGE_ASPECT_COLOR_BIT;
    VkImageUsageFlags usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT
        | (depth ? VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT
                 : VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT);
    VkImageFormatProperties props;
    VkImageCreateFlags flags = s_fdm_offset_enabled ? VK_IMAGE_CREATE_FRAGMENT_DENSITY_MAP_OFFSET_BIT_EXT : 0;
    if (p->all.img && p->all.pw == w && p->all.ph == h)
        return 1;
retry:
    if (vkGetPhysicalDeviceImageFormatProperties(s_pd, fmt, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
                                                 usage, flags, &props) != VK_SUCCESS || props.maxArrayLayers < 2)
        goto optional_failed;
    st_pair_discard(p);
    if (!make_image_ml_flags(w, h, 2, 1, fmt, usage, aspect, flags, &p->all.img, &p->all.view, &p->all.mem))
        goto optional_failed;
    p->all.pw = w; p->all.ph = h; p->all.samples = 1;
    for (e = 0; e < 2; e++) {
        VkImageViewCreateInfo vi = { VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
        vi.image = p->all.img;
        vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
        vi.format = fmt;
        vi.subresourceRange = (VkImageSubresourceRange){ aspect, 0, 1, e, 1 };
        p->eye[e] = p->all;
        p->eye[e].mem = VK_NULL_HANDLE;
        p->eye[e].view = VK_NULL_HANDLE;
        if (vkCreateImageView(s_dev, &vi, NULL, &p->eye[e].view) != VK_SUCCESS) {
            st_pair_discard(p);
            return 0;
        }
    }
    return 1;
optional_failed:
    if (flags) {
        s_fdm_offset_enabled = 0;
        flags = 0;
        fprintf(stderr, "[vr-foveation] offset attachment unavailable; fixed multiview fallback\n");
        goto retry;
    }
    return 0;
}

static void st_pair_start(StPair *p, StStart *t, int depth)
{
    if (t && t->pw == p->all.pw && t->ph == p->all.ph) {
        uint32_t e;
        for (e = 0; e < 2; e++)
            st_copy_image_layer(t->img, 0, p->all.img, e, p->all.pw, p->all.ph, depth);
    } else if (depth) {
        VkClearDepthStencilValue z = { 1.0f, 0 };
        VkImageSubresourceRange rg = { VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, 0, 1, 0, 2 };
        end_rendering();
        barrier_all();
        vkCmdClearDepthStencilImage(s_cb, p->all.img, VK_IMAGE_LAYOUT_GENERAL, &z, 1, &rg);
        barrier_all();
    } else {
        clear_image_color(p->all.img, 0, 0, 0, 1);
        barrier_all();
    }
}

/* Static maps must be ready before recording the first rendering command
 * (fragmentDensityMapDynamic is false on Frame). Upload on a separate command
 * buffer and wait for its fence once, without submitting/resetting the guest's
 * recorded frame, ring, or deferred resources. The map then stays immutable. */
static int fdm_prepare_maps(uint32_t w, uint32_t h, const StEye *eyes, uint32_t layers, int tight)
{
    FdmMap *map = &s_fdm[layers == 2 ? 2 + tight : eyes->fdm_eye != 0];
    const float inner = tight ? 0.25f : 0.55f, middle_radius = tight ? 0.65f : 0.90f;
    float center[2][2];
    uint32_t layer;
    VkImageCreateInfo ici = { VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO };
    VkImageViewCreateInfo vi = { VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO };
    VkBufferCreateInfo bci = { VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO };
    VkCommandPoolCreateInfo pci = { VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO };
    VkCommandBufferAllocateInfo cai = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO };
    VkCommandBufferBeginInfo bi = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
    VkFenceCreateInfo fci = { VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    VkSubmitInfo si = { VK_STRUCTURE_TYPE_SUBMIT_INFO };
    VkImageMemoryBarrier bar = { VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
    VkBufferImageCopy copy = { 0 };
    VkMemoryRequirements rq;
    VkBuffer staging = VK_NULL_HANDLE;
    VkDeviceMemory staging_mem = VK_NULL_HANDLE;
    VkCommandPool pool = VK_NULL_HANDLE;
    VkCommandBuffer cb;
    VkFence fence = VK_NULL_HANDLE;
    float *pixels;
    uint32_t mw, mh, x, y, full = 0, middle = 0, outer = 0;
    int ok = 0;
    VkResult result;

    if (!s_fdm_enabled)
        return 0;
    for (layer = 0; layer < layers; layer++) {
        const float *tan = eyes[layer].xe.tan;
        if (!(tan[0] < 0 && tan[1] > 0 && tan[2] > 0 && tan[3] < 0)) return 0;
        center[layer][0] = -tan[0] / (tan[1] - tan[0]);
        center[layer][1] = tan[2] / (tan[2] - tan[3]); /* top-down stored rows */
    }
    if (map->attempted) {
        /* Runtime FOVs vary slightly between frames. A forward center within
         * half a density texel uses the same quantized map. Larger changes or
         * a new extent fall back; never rewrite an in-flight immutable map. */
        if (!map->view || map->width != w || map->height != h) return 0;
        for (layer = 0; layer < layers; layer++)
            if (fabsf(map->center[layer][0] - center[layer][0]) > 0.5f * s_fdm_texel.width / w
                || fabsf(map->center[layer][1] - center[layer][1]) > 0.5f * s_fdm_texel.height / h)
                return 0;
        s_fdm_view = map->view;
        return 1;
    }
    map->attempted = 1;
    mw = (w + s_fdm_texel.width - 1) / s_fdm_texel.width;
    mh = (h + s_fdm_texel.height - 1) / s_fdm_texel.height;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = VK_FORMAT_R32G32_SFLOAT;
    ici.extent = (VkExtent3D){ mw, mh, 1 };
    ici.mipLevels = 1;
    ici.arrayLayers = layers;
    if (layers == 2 && s_fdm_offset_enabled)
        ici.flags = VK_IMAGE_CREATE_FRAGMENT_DENSITY_MAP_OFFSET_BIT_EXT;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_FRAGMENT_DENSITY_MAP_BIT_EXT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    if (vkCreateImage(s_dev, &ici, NULL, &map->image) != VK_SUCCESS) goto done;
    vkGetImageMemoryRequirements(s_dev, map->image, &rq);
    map->mem = alloc_mem(rq, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (!map->mem || vkBindImageMemory(s_dev, map->image, map->mem, 0) != VK_SUCCESS) goto done;
    vi.image = map->image;
    vi.viewType = layers == 2 ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
    vi.format = ici.format;
    vi.subresourceRange = (VkImageSubresourceRange){ VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, layers };
    if (vkCreateImageView(s_dev, &vi, NULL, &map->view) != VK_SUCCESS) goto done;
    bci.size = (VkDeviceSize)mw * mh * layers * 2 * sizeof(float);
    bci.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    if (vkCreateBuffer(s_dev, &bci, NULL, &staging) != VK_SUCCESS) goto done;
    vkGetBufferMemoryRequirements(s_dev, staging, &rq);
    staging_mem = alloc_mem(rq, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    if (!staging_mem || vkBindBufferMemory(s_dev, staging, staging_mem, 0) != VK_SUCCESS) goto done;
    if (vkMapMemory(s_dev, staging_mem, 0, bci.size, 0, (void **)&pixels) != VK_SUCCESS) goto done;
    for (layer = 0; layer < layers; layer++) {
      for (y = 0; y < mh; y++) {
        for (x = 0; x < mw; x++) {
            /* Radius is relative to half the eye width/height. Keep a generous
             * central disc full density, then 2x2 and 4x4 requested fragments.
             * The driver may choose finer fragments; the eye stays full size. */
            float dx = 2.0f * (((float)x + 0.5f) / mw - center[layer][0]);
            float dy = 2.0f * (((float)y + 0.5f) / mh - center[layer][1]);
            float r2 = dx * dx + dy * dy;
            float density;
            if (r2 <= inner * inner) density = 1.0f, full++;
            else if (r2 <= middle_radius * middle_radius) density = 0.5f, middle++;
            else density = 0.25f, outer++;
            pixels[2 * ((layer * mh + y) * mw + x)] = pixels[2 * ((layer * mh + y) * mw + x) + 1] = density;
        }
      }
    }
    vkUnmapMemory(s_dev, staging_mem);
    pci.queueFamilyIndex = s_qfam;
    pci.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
    if (vkCreateCommandPool(s_dev, &pci, NULL, &pool) != VK_SUCCESS) goto done;
    cai.commandPool = pool;
    cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cai.commandBufferCount = 1;
    if (vkAllocateCommandBuffers(s_dev, &cai, &cb) != VK_SUCCESS) goto done;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    if (vkBeginCommandBuffer(cb, &bi) != VK_SUCCESS) goto done;
    bar.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    bar.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    bar.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    bar.srcQueueFamilyIndex = bar.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    bar.image = map->image;
    bar.subresourceRange = vi.subresourceRange;
    vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         0, 0, NULL, 0, NULL, 1, &bar);
    copy.imageSubresource = (VkImageSubresourceLayers){ VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, layers };
    copy.imageExtent = ici.extent;
    vkCmdCopyBufferToImage(cb, staging, map->image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
    bar.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    bar.dstAccessMask = VK_ACCESS_FRAGMENT_DENSITY_MAP_READ_BIT_EXT;
    bar.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    bar.newLayout = VK_IMAGE_LAYOUT_FRAGMENT_DENSITY_MAP_OPTIMAL_EXT;
    vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_DENSITY_PROCESS_BIT_EXT,
                         0, 0, NULL, 0, NULL, 1, &bar);
    if (vkEndCommandBuffer(cb) != VK_SUCCESS) goto done;
    if (vkCreateFence(s_dev, &fci, NULL, &fence) != VK_SUCCESS) goto done;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cb;
    nv2a_vk_queue_lock();
    result = vkQueueSubmit(s_queue, 1, &si, fence);
    nv2a_vk_queue_unlock();
    if (result != VK_SUCCESS || vkWaitForFences(s_dev, 1, &fence, VK_TRUE, UINT64_MAX) != VK_SUCCESS) goto done;
    map->width = w;
    map->height = h;
    memcpy(map->center, center, layers * sizeof center[0]);
    s_fdm_view = map->view;
    ok = 1;
    fprintf(stderr, "[vr-foveation] active: %u layers, eye %ux%u, map %ux%u R32G32;"
            " texels full=%u half=%u quarter=%u; radii %.2f/%.2f (%s)\n",
            layers, w, h, mw, mh, full, middle, outer, inner, middle_radius, tight ? "gaze" : "fixed fallback");
    for (layer = 0; layer < layers; layer++)
        fprintf(stderr, "[vr-foveation] layer %u fixed forward center %.4f,%.4f\n",
                layer, center[layer][0], center[layer][1]);
done:
    if (fence) vkDestroyFence(s_dev, fence, NULL);
    if (pool) vkDestroyCommandPool(s_dev, pool, NULL);
    if (staging) vkDestroyBuffer(s_dev, staging, NULL);
    if (staging_mem) vkFreeMemory(s_dev, staging_mem, NULL);
    if (!ok) {
        if (map->view) vkDestroyImageView(s_dev, map->view, NULL);
        if (map->image) vkDestroyImage(s_dev, map->image, NULL);
        if (map->mem) vkFreeMemory(s_dev, map->mem, NULL);
        map->view = VK_NULL_HANDLE;
        map->image = VK_NULL_HANDLE;
        map->mem = VK_NULL_HANDLE;
        s_fdm_enabled = 0;
        fprintf(stderr, "[vr-foveation] map initialization failed; full-quality fallback\n");
    }
    return ok;
}

static int fdm_prepare(uint32_t w, uint32_t h, const StEye *eye)
{
    return fdm_prepare_maps(w, h, eye, 1, 0);
}

static void st_begin(StImg *c, StImg *d)
{
    VkRenderingAttachmentInfo ca = { VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO };
    VkRenderingAttachmentInfo da = { VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO };
    VkRenderingInfo ri = { VK_STRUCTURE_TYPE_RENDERING_INFO };
    VkRenderingFragmentDensityMapAttachmentInfoEXT fdm =
        { VK_STRUCTURE_TYPE_RENDERING_FRAGMENT_DENSITY_MAP_ATTACHMENT_INFO_EXT };
    VkImageView dv = d ? d->view : VK_NULL_HANDLE;

    if (s_in_render && !s_rt && s_st_pass_c == c->view && s_st_pass_d == dv
        && s_st_pass_fdm == s_st_fdm_active && s_st_pass_view_mask == s_st_view_mask)
        return;
    end_rendering();
    barrier_all();
    ca.imageView = c->view;
    ca.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    ca.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    ca.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    ri.viewMask = s_st_view_mask;
    ri.renderArea.extent.width = c->pw;
    ri.renderArea.extent.height = c->ph;
    ri.layerCount = 1;
    ri.colorAttachmentCount = 1;
    ri.pColorAttachments = &ca;
    if (d) {
        if (d->pw < ri.renderArea.extent.width) ri.renderArea.extent.width = d->pw;
        if (d->ph < ri.renderArea.extent.height) ri.renderArea.extent.height = d->ph;
        da.imageView = d->view;
        da.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
        da.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        da.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        ri.pDepthAttachment = &da;
        ri.pStencilAttachment = &da;
    }
    if (s_st_fdm_active) {
        fdm.imageView = s_fdm_view;
        fdm.imageLayout = VK_IMAGE_LAYOUT_FRAGMENT_DENSITY_MAP_OPTIMAL_EXT;
        ri.pNext = &fdm;
    }
    s_pass_fdm_offset_count = s_st_fdm_active && s_st_view_mask == 3 && s_fdm_offset_enabled ? 2 : 0;
    if (s_pass_fdm_offset_count)
        memcpy(s_pass_fdm_offsets, s_fdm_offsets, sizeof s_pass_fdm_offsets);
    p_begin_rendering(s_cb, &ri);
    s_in_render = 1;
    s_rt = NULL;
    s_rt_depth = NULL;
    s_st_pass_view_mask = s_st_view_mask;
    s_st_pass_fdm = s_st_fdm_active;
    s_st_pass_c = c->view;
    s_st_pass_d = dv;
    set_viewport(c->pw, c->ph);
}

/* Row-major 4x4 product out = a * b. */
static void st_mul(const float a[4][4], const float b[4][4], float out[4][4])
{
    float r[4][4];
    int i, j, k;
    for (i = 0; i < 4; i++)
        for (j = 0; j < 4; j++) {
            float sum = 0.0f;
            for (k = 0; k < 4; k++)
                sum += a[i][k] * b[k][j];
            r[i][j] = sum;
        }
    memcpy(out, r, sizeof r);
}

/* eye.m (column-major, as GLSL reads a mat4) for a draw with projection pj
 * (st_camera_projection) whose clip x grows to the screen's right when sgnx
 * is 1 (c[58].x > 0) and to its left when -1. View space: x along clip x, y
 * along clip y, z ahead (= clip w), h the homogeneous 1. The eye sits
 * ex_m metres to the right of the game camera (in game units by
 * RECOMP_STEREO_SCALE), turned left by yaw degrees, with the draw's own
 * projection. */
/* eye.m for an OpenXR eye: game clip -> game view (the camera projection
 * pj, x right, y up, z ahead, game units) -> the anchor's space (OpenXR axes,
 * metres: 1/scale per game unit, z back) -> the eye's (its pose relative to
 * the anchor) -> the eye's clip space through its field of view (tangents
 * l, r, u, d), keeping the draw's own depth mapping (Q, Z0) in game units.
 * Column-major. Needs clip x to the screen's right and y up (c[-38].x > 0,
 * .y < 0: FlatOut 2's). */
static void st_xr_matrix(const StEye *e, const float pj[6], int h1, float out[16])
{
    const float sx = pj[0], sy = pj[1], ox = pj[2], oy = pj[3], q = pj[4], z0 = pj[5], s = e->scale;
    const float x = e->xe.quat[0], y = e->xe.quat[1], z = e->xe.quat[2], w = e->xe.quat[3];
    const float *pos = e->xe.pos;
    const float l = e->xe.tan[0], r = e->xe.tan[1], u = e->xe.tan[2], d = e->xe.tan[3];
    float R[3][3] = {                     /* eye -> anchor rotation */
        { 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w) },
        { 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w) },
        { 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y) },
    };
    float g[4][4] = {                     /* game view <- game clip */
        { 1.0f / sx, 0, 0, -ox / sx },
        { 0, 1.0f / sy, 0, -oy / sy },
        { 0, 0, 0, 1.0f },
        { 0, 0, 1.0f / z0, -q / z0 },
    };
    float g1[4][4] = {                    /* game view <- (x, y, w, 1): h1 */
        { 1.0f / sx, 0, -ox / sx, 0 },
        { 0, 1.0f / sy, -oy / sy, 0 },
        { 0, 0, 1.0f, 0 },
        { 0, 0, 0, 1.0f },
    };
    float a[4][4] = {                     /* anchor (OpenXR, metres) <- game view */
        { 1.0f / s, 0, 0, 0 }, { 0, 1.0f / s, 0, 0 }, { 0, 0, -1.0f / s, 0 }, { 0, 0, 0, 1.0f },
    };
    float ev[4][4], b[4][4] = {           /* eye view (game units, z ahead) <- eye (OpenXR) */
        { s, 0, 0, 0 }, { 0, s, 0, 0 }, { 0, 0, -s, 0 }, { 0, 0, 0, 1.0f },
    };
    float p[4][4] = {                     /* eye clip <- eye view */
        { 2.0f / (r - l), 0, -(r + l) / (r - l), 0 },
        { 0, 2.0f / (u - d), -(u + d) / (u - d), 0 },
        { 0, 0, q, z0 },
        { 0, 0, 1.0f, 0 },
    };
    float m[4][4];
    int i, j;
    for (i = 0; i < 3; i++) {             /* eye <- anchor: R^T (p - pos) */
        for (j = 0; j < 3; j++)
            ev[i][j] = R[j][i];
        ev[i][3] = -(R[0][i] * pos[0] + R[1][i] * pos[1] + R[2][i] * pos[2]);
        ev[3][i] = 0.0f;
    }
    ev[3][3] = 1.0f;
    st_mul(a, h1 ? g1 : g, m);
    st_mul(ev, m, m);
    st_mul(b, m, m);
    st_mul(p, m, m);
    for (i = 0; i < 4; i++)
        for (j = 0; j < 4; j++)
            out[j * 4 + i] = m[i][j];
}

static void st_eye_matrix(const StEye *e, const float pj[6], float sgnx, int h1, float out[16])
{
    if (e->xr) {
        st_xr_matrix(e, pj, h1, out);
        return;
    }
    {
    const float sx = pj[0], sy = pj[1], ox = pj[2], oy = pj[3], q = pj[4], z0 = pj[5];
    float th = e->yaw * 3.14159265f / 180.0f, c = cosf(th), s = sinf(th);
    float ex = e->ex_m * s_st_scale;
    float g[4][4] = {                    /* game view <- game clip */
        { 1.0f / sx, 0, 0, -ox / sx },
        { 0, 1.0f / sy, 0, -oy / sy },
        { 0, 0, 0, 1.0f },
        { 0, 0, 1.0f / z0, -q / z0 },
    };
    float g1[4][4] = {                   /* game view <- (x, y, w, 1): h1 */
        { 1.0f / sx, 0, -ox / sx, 0 },
        { 0, 1.0f / sy, -oy / sy, 0 },
        { 0, 0, 1.0f, 0 },
        { 0, 0, 0, 1.0f },
    };
    float v[4][4] = {                    /* eye view <- game view */
        { c, 0, sgnx * s, -sgnx * ex },
        { 0, 1.0f, 0, 0 },
        { -sgnx * s, 0, c, 0 },
        { 0, 0, 0, 1.0f },
    };
    float p[4][4] = {                    /* eye clip <- eye view */
        { sx, 0, ox, 0 },
        { 0, sy, oy, 0 },
        { 0, 0, q, z0 },
        { 0, 0, 1.0f, 0 },
    };
    float m[4][4];
    int i, j;
    if (e->identity) {
        memset(out, 0, 16 * sizeof *out);
        out[0] = out[5] = out[10] = out[15] = 1.0f;
        return;
    }
    st_mul(v, h1 ? g1 : g, m);
    st_mul(p, m, m);
    for (i = 0; i < 4; i++)
        for (j = 0; j < 4; j++)
            out[j * 4 + i] = m[i][j];
    }
}

typedef struct { uint32_t draws, world, borrowed, clears, self, stale, nostart, skipped; } StStats;

static int s_st_depth_nostart;          /* HUD-only replays: depth cleared, no start copy */
static uint32_t s_st_cur_samples = 1;   /* the replay target's sample count */
/* RECOMP_STEREO_H1=1: borrowed draws (rows not all found, the grass
 * billboards) take their position's homogeneous 1 as 1 rather than from z
 * (default 0: from z, as every other draw; the probe's XLz/XRz always from z). */
static int s_st_h1 = 0;
/* RECOMP_XR_MSAA=0|2|4: the headset's eye replays multisampled (resolved
 * into the eye images); the probe's and the HUD's stay single-sampled.
 * Default 0: on the Frame (Turnip) 4x cost 10-12 ms an eye and 2x about 7,
 * and neither held 120 Hz. RECOMP_XR_FXAA=1 (default, without MSAA): the
 * eyes are drawn into a scratch image and FXAA'd into the eye images. */
static uint32_t s_st_msaa;
static int      s_st_fxaa = 1;
static StImg    s_st_msc;               /* the multisampled colour target, both eyes in turn */
static StImg *st_eye_depth(const StEv *e, StImg *col, StStats *st)
{
    int i;
    for (i = 0; i < 2; i++)
        if (s_st_dep_ident[i] == e->d_ident)
            return &s_st_dep[i];
    for (i = 0; i < 2; i++)
        if (!s_st_dep_ident[i]) {
            StStart *t = s_st_depth_nostart || s_st_cur_samples > 1 ? NULL : st_start_find(e->d_ident, 1);
            if (!st_img_s(&s_st_dep[i], col->pw, col->ph, 1, s_st_cur_samples))
                return NULL;
            if (t && t->pw == col->pw && t->ph == col->ph) {
                st_copy_image(t->img, s_st_dep[i].img, col->pw, col->ph, 1);
            } else {
                VkClearDepthStencilValue z = { 1.0f, 0 };
                VkImageSubresourceRange rg = { VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, 0, 1, 0, 1 };
                end_rendering();
                barrier_all();
                vkCmdClearDepthStencilImage(s_cb, s_st_dep[i].img, VK_IMAGE_LAYOUT_GENERAL, &z, 1, &rg);
                barrier_all();
                st->nostart++;
            }
            s_st_dep_ident[i] = e->d_ident;
            return &s_st_dep[i];
        }
    return NULL;
}

/* A rectangle of P's stored pixels in an eye image of another size. */
static VkRect2D st_rect(const VkRect2D *r, const VkSurf *P, const StImg *col)
{
    VkRect2D o;
    if (col->pw == P->pw && col->ph == P->ph)
        return *r;
    o.offset.x = (int32_t)to_stored((uint32_t)r->offset.x, col->pw, P->pw);
    o.offset.y = (int32_t)to_stored((uint32_t)r->offset.y, col->ph, P->ph);
    o.extent.width = to_stored((uint32_t)r->offset.x + r->extent.width, col->pw, P->pw) - (uint32_t)o.offset.x;
    o.extent.height = to_stored((uint32_t)r->offset.y + r->extent.height, col->ph, P->ph) - (uint32_t)o.offset.y;
    return o;
}

/* Multisampled src resolved into the single-sampled dst (same size). */
static void st_resolve(const StImg *src, VkImage dst)
{
    VkImageResolve r;
    end_rendering();
    barrier_all();
    memset(&r, 0, sizeof r);
    r.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    r.srcSubresource.layerCount = 1;
    r.dstSubresource = r.srcSubresource;
    r.extent.width = src->pw;
    r.extent.height = src->ph;
    r.extent.depth = 1;
    vkCmdResolveImage(s_cb, src->img, VK_IMAGE_LAYOUT_GENERAL, dst, VK_IMAGE_LAYOUT_GENERAL, 1, &r);
    barrier_all();
}

/* All texture, geometry and dynamic-state binding remains shared with the
 * ordinary replay. mv_pipe selects the two-matrix world-only shader; layer
 * identifies the source slice for an ordinary eye's self-read snapshot. */
static int st_draw_event(const StEv *e, VkSurf *P, StImg *col, StImg *dep,
                         const StEye *eye, StStats *st, uint32_t ns, uint32_t layer,
                         VkPipeline mv_pipe, int *foveated)
{
    if (e->aim_dot) return 1;
    uint32_t k;
    VkDescriptorImageInfo img[4];
    VkWriteDescriptorSet wr[7];
    VkBuffer bufs[NV2A_RAW_ATTRS];
    float pc[NV2A_MULTIVIEW_PUSH_BYTES / 4];
    VkPipelineLayout layout = mv_pipe ? s_mv_layout : s_layout;
    if (!e->inst) {
        st->skipped++;
        return 0;
    }
    memcpy(img, e->img, sizeof img);
    for (k = 0; k < 4; k++)
        if (e->src[k] && !(e->self & (1u << k))
            && (e->src[k]->ident != e->src_ident[k] || e->src[k]->gen != e->src_gen[k])) {
            st->stale++;
            break;
        }
    if (e->self) {
        if (!st_img(&s_st_snap, col->pw, col->ph, 2)) { st->skipped++; return 0; }
        if (ns > 1)
            st_resolve(col, s_st_snap.img);  /* the post pass reads the resolved picture */
        else
            st_copy_image_layer(col->img, layer, s_st_snap.img, 0, col->pw, col->ph, 0);
        for (k = 0; k < 4; k++)
            if (e->self & (1u << k))
                img[k].imageView = s_st_snap.view;
        st->self++;
    }
    {
        VkPipeline draw_pipe = mv_pipe ? mv_pipe : e->pipe;
        if (!mv_pipe && (ns > 1 || s_st_fdm_active)) {
            PipeKey mk = e->key;
            mk.samples = ns;
            mk.fdm = s_st_fdm_active;
            draw_pipe = pipe_get(&mk);
            if (!draw_pipe && s_st_fdm_active) {
                /* Optional foveation must not drop geometry. Keep the
                 * current sample count, but stop using density maps
                 * for this and subsequent draws/frames. */
                s_st_fdm_active = *foveated = s_fdm_enabled = 0;
                mk.fdm = 0;
                draw_pipe = ns > 1 ? pipe_get(&mk) : e->pipe;
                fprintf(stderr, "[vr-foveation] pipeline failed; full-quality fallback\n");
            }
            if (!draw_pipe) { st->skipped++; return 0; }
        }
        /* Choose the attachment only after pipeline selection; a
         * fallback must use the full-rate rendering scope as well. */
        st_begin(col, dep);
        vkCmdBindPipeline(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, draw_pipe);
    }
    s_dyn_valid = 0;
    dyn_apply(&e->dyn);
    s_sc_cur = st_rect(&e->sc, P, col);
    vkCmdSetScissor(s_cb, 0, 1, &s_sc_cur);
    p_vertex_input(s_cb, NV2A_RAW_ATTRS, e->bind, NV2A_RAW_ATTRS, e->attr);
    for (k = 0; k < NV2A_RAW_ATTRS; k++)
        bufs[k] = s_f->ring;
    vkCmdBindVertexBuffers(s_cb, 0, NV2A_RAW_ATTRS / 2, bufs, e->voff);
    vkCmdBindVertexBuffers(s_cb, NV2A_RAW_ATTRS / 2, NV2A_RAW_ATTRS - NV2A_RAW_ATTRS / 2,
                           bufs + NV2A_RAW_ATTRS / 2, e->voff + NV2A_RAW_ATTRS / 2);
    vkCmdBindIndexBuffer(s_cb, s_f->ring, e->ioff, e->itype);
    memset(wr, 0, sizeof wr);
    for (k = 0; k < 7; k++) {
        wr[k].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        wr[k].dstBinding = k;
        wr[k].descriptorCount = 1;
        if (k < 2 || k == 6) {
            wr[k].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
            wr[k].pBufferInfo = &e->ub[k == 6 ? 2 : k];
        } else {
            wr[k].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            wr[k].pImageInfo = &img[k - 2];
        }
    }
    p_push_desc(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 7, wr);
    memset(pc, 0, sizeof pc);
    if (e->world && (!eye->xr || (e->vp[0] > 0.0f && e->vp[1] < 0.0f))) {
        int h1 = e->world == 2 && s_st_h1 && !eye->identity && !eye->z_h;
        st_eye_matrix(eye, e->proj, e->vp[0] < 0.0f ? -1.0f : 1.0f, h1, pc);
        if (mv_pipe)
            st_eye_matrix(eye + 1, e->proj, e->vp[0] < 0.0f ? -1.0f : 1.0f, h1, pc + 16);
        else {
            pc[16] = 1.0f;
            pc[17] = h1 ? 1.0f : 0.0f;
        }
        if (e->world == 2) st->borrowed++; else st->world++;
    }
    vkCmdPushConstants(s_cb, layout, VK_SHADER_STAGE_VERTEX_BIT, 0,
                       mv_pipe ? NV2A_MULTIVIEW_PUSH_BYTES : NV2A_EYE_PUSH_BYTES, pc);
    vkCmdDrawIndexed(s_cb, e->n, e->inst, 0, 0, 0);
    st->draws++;
    return 1;
}

/* mode: ST_ALL every event; ST_NOHUD without the HUD (st_hud_mark); ST_HUD
 * only the HUD's draws, over `init` (a colour), depth cleared. */
enum { ST_ALL, ST_NOHUD, ST_HUD };
static void st_replay(VkSurf *P, StImg *out, const StEye *eye, StStats *st, int mode, const float *init)
{
    uint32_t i, ns = eye && eye->xr && mode != ST_HUD && s_st_msaa > 1 ? s_st_msaa : 1;
    StImg *col = out;
    StStart *t;
    int foveated;
    memset(st, 0, sizeof *st);
    if (ns > 1) {
        if (st_img_s(&s_st_msc, out->pw, out->ph, 0, ns))
            col = &s_st_msc;                /* drawn multisampled, resolved into out at the end */
        else
            ns = 1;
    }
    foveated = eye && eye->xr && mode != ST_HUD
        && fdm_prepare(out->pw, out->ph, eye);
    s_st_fdm_active = 0;
    s_st_cur_samples = ns;
    s_st_dep_ident[0] = s_st_dep_ident[1] = 0;
    s_st_depth_nostart = mode == ST_HUD;
    t = init || ns > 1 ? NULL : st_start_find(P->ident, 0);
    if (init) {
        clear_image_color(col->img, init[0], init[1], init[2], init[3]);
        barrier_all();
    } else if (t && t->pw == col->pw && t->ph == col->ph) {
        st_copy_image(t->img, col->img, col->pw, col->ph, 0);
    } else {
        clear_image_color(col->img, 0, 0, 0, 1);
        barrier_all();
        st->nostart++;
    }
    for (i = 0; i < s_st_n; i++) {
        const StEv *e = &s_st_ev[i];
        StImg *dep = NULL;
        if (e->s != P || e->s_ident != P->ident)
            continue;
        if ((mode == ST_NOHUD && e->hud) || (mode == ST_HUD && !e->hud))
            continue;
        /* Only perspective world draws use coarse fragments. Screen-space
         * composition, text/HUD and clears keep their full-rate pipelines. */
        s_st_fdm_active = foveated && e->kind == ST_EV_DRAW && e->world && !e->hud
            && e->vp[0] > 0.0f && e->vp[1] < 0.0f;
        if (e->d && !(dep = st_eye_depth(e, col, st))) {
            st->skipped++;
            continue;
        }
        if (e->kind == ST_EV_CLEAR) {
            VkClearRect cr;
            memset(&cr, 0, sizeof cr);
            cr.rect = st_rect(&e->rect, P, col);
            cr.layerCount = 1;
            st_begin(col, dep);
            vkCmdClearAttachments(s_cb, e->nca, e->ca, 1, &cr);
            st->clears++;
        } else if (e->kind == ST_EV_MCLEAR) {
            VkPipeline cp = clear_pipe_ms(e->mask, e->d != NULL, ns);
            if (!cp) { st->skipped++; continue; }
            st_begin(col, dep);
            vkCmdBindPipeline(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, cp);
            {
                VkRect2D sr = st_rect(&e->rect, P, col);
                vkCmdSetScissor(s_cb, 0, 1, &sr);
            }
            vkCmdPushConstants(s_cb, s_clr_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, 16, e->cc);
            vkCmdDraw(s_cb, 3, 1, 0, 0);
            st->clears++;
        } else {
            st_draw_event(e, P, col, dep, eye, st, ns, 0, VK_NULL_HANDLE, &foveated);
        }
    }
    end_rendering();
    barrier_all();
    if (col != out)
        st_resolve(col, out->img);
    s_st_cur_samples = 1;
    s_st_fdm_active = 0;
}

static int st_mv_world(const StEv *e)
{
    return e->kind == ST_EV_DRAW && e->inst && e->world && !e->hud && !e->self
        && e->vp[0] > 0.0f && e->vp[1] < 0.0f;
}

static VkPipeline st_mv_pipeline(const StEv *e, int foveated)
{
    PipeKey k = e->key;
    k.samples = 1;
    k.fdm = foveated;
    k.mv = e->world == 2 && s_st_h1 ? 2 : 1;
    return pipe_get(&k);
}

static StPair *st_pair_depth(const StEv *e, uint32_t w, uint32_t h, uint32_t ident[2])
{
    uint32_t j;
    if (!e->d) return NULL;
    for (j = 0; j < 2 && ident[j] && ident[j] != e->d_ident; j++) { }
    if (j == 2) return NULL;
    if (!ident[j]) {
        if (!st_pair_image(&s_mv_depth[j], w, h, 1)) return NULL;
        st_pair_start(&s_mv_depth[j], st_start_find(e->d_ident, 1), 1);
        ident[j] = e->d_ident;
    }
    return &s_mv_depth[j];
}

/* One event traversal, preserving order in both eyes. Perspective world
 * draws run once with viewMask=3. Self-reads and screen-space draws retain
 * their ordinary shaders and per-eye 2D views, so no sampler changes occur. */
static int st_replay_pair(VkSurf *P, uint32_t w, uint32_t h, const StEye eyes[2], int mode)
{
    uint32_t i, j, layer, depth_ident[2] = { 0, 0 };
    uint32_t worlds = 0, eye_draws = 0;
    StStats st = { 0 };
    int foveated = 0;
    if (!s_mv_enabled)
        return 0;
    if (s_st_msaa > 1) {
        s_mv_enabled = 0;
        fprintf(stderr, "[vr-multiview] MSAA uses multipass fallback\n");
        return 0;
    }
    /* Allocate every paired attachment before selecting an offset profile:
     * unsupported optional image flags can then fall back without changing
     * the map or offsets halfway through a recorded frame. */
    if (!st_pair_image(&s_mv_color, w, h, 0)) goto fail;
    for (i = 0; i < s_st_n; i++) {
        const StEv *e = &s_st_ev[i];
        if (e->s != P || e->s_ident != P->ident || !e->d || (mode == ST_NOHUD && e->hud)) continue;
        for (j = 0; j < 2 && depth_ident[j] && depth_ident[j] != e->d_ident; j++) { }
        if (j == 2 || !st_pair_image(&s_mv_depth[j], w, h, 1)) goto fail;
        depth_ident[j] = e->d_ident;
    }
    memset(depth_ident, 0, sizeof depth_ident);
    if (s_fdm_enabled) {
        static uint64_t counts[4], frames;
        static int diagnostic_checked, diagnostic;
        static float diagnostic_dir[3];
        int gaze_mode = s_fdm_gaze_requested && s_fdm_offset_enabled
            && eyes[0].xe.gaze_mode && eyes[1].xe.gaze_mode ? eyes[0].xe.gaze_mode : 0;
        float uv[2][2];
        if (!diagnostic_checked) {
            const char *env = getenv("RECOMP_XR_FOVEATION_TEST_GAZE");
            float yaw, pitch;
            char tail;
            diagnostic_checked = 1;
            if (env && s_fdm_gaze_requested && s_fdm_offset_enabled
                && sscanf(env, "%f,%f%c", &yaw, &pitch, &tail) == 2
                && isfinite(yaw) && isfinite(pitch) && fabsf(yaw) <= 45.f && fabsf(pitch) <= 45.f) {
                diagnostic = 1;
                yaw *= 0.0174532925f; pitch *= 0.0174532925f;
                diagnostic_dir[0] = sinf(yaw) * cosf(pitch);
                diagnostic_dir[1] = sinf(pitch);
                diagnostic_dir[2] = -cosf(yaw) * cosf(pitch);
                fprintf(stderr, "[vr-gaze] SYNTHETIC diagnostic direction %s degrees; not tracked gaze\n", env);
            } else if (env) fprintf(stderr, "[vr-gaze] synthetic diagnostic rejected (requires offsets and yaw,pitch within +/-45 degrees)\n");
        }
        for (layer = 0; layer < 2; layer++) {
            memcpy(uv[layer], eyes[layer].xe.gaze, sizeof uv[layer]);
            if (diagnostic && s_fdm_offset_enabled && nvkxr_gaze_project(diagnostic_dir, eyes[layer].xe.tan, uv[layer])) gaze_mode = 3;
        }
        foveated = fdm_prepare_maps(w, h, eyes, 2, gaze_mode != 0);
        memset(s_fdm_offsets, 0, sizeof s_fdm_offsets);
        if (foveated && gaze_mode) {
            const FdmMap *map = &s_fdm[3];
            for (layer = 0; layer < 2; layer++) {
                s_fdm_offsets[layer].x = nvkxr_density_offset(uv[layer][0], map->center[layer][0], w, s_fdm_offset_granularity.width);
                s_fdm_offsets[layer].y = nvkxr_density_offset(uv[layer][1], map->center[layer][1], h, s_fdm_offset_granularity.height);
            }
        }
        counts[gaze_mode]++;
        if (!(frames++ % 300))
            fprintf(stderr, "[vr-offset] active=%d mode=%s frames fixed=%llu tracked=%llu held=%llu synthetic=%llu; L=(%d,%d) R=(%d,%d) pixels\n",
                    foveated, gaze_mode == 3 ? "synthetic" : gaze_mode == 2 ? "held" : gaze_mode == 1 ? "tracked" : "fixed",
                    (unsigned long long)counts[0], (unsigned long long)counts[1], (unsigned long long)counts[2], (unsigned long long)counts[3],
                    s_fdm_offsets[0].x, s_fdm_offsets[0].y, s_fdm_offsets[1].x, s_fdm_offsets[1].y);
    }
    /* Resolve optional pipelines before producing any eye contents. An FDM
     * pipeline failure retries full-quality multiview; only an ordinary MV
     * failure returns to the existing multipass replay. */
preflight:
    for (i = 0; i < s_st_n; i++) {
        const StEv *e = &s_st_ev[i];
        if (e->s == P && e->s_ident == P->ident && st_mv_world(e) && !st_mv_pipeline(e, foveated)) {
            if (!foveated) goto fail;
            foveated = s_fdm_enabled = 0;
            fprintf(stderr, "[vr-foveation] paired pipeline failed; full-quality multiview fallback\n");
            goto preflight;
        }
    }
    s_st_fdm_active = 0;
    s_st_view_mask = 0;
    st_pair_start(&s_mv_color, st_start_find(P->ident, 0), 0);
    for (i = 0; i < s_st_n; ) {
        const StEv *e = &s_st_ev[i];
        StPair *dep;
        uint32_t end;
        if (e->s != P || e->s_ident != P->ident || (mode == ST_NOHUD && e->hud)) {
            i++;
            continue;
        }
        if (st_mv_world(e)) {
            VkPipeline pipe = st_mv_pipeline(e, foveated);
            dep = st_pair_depth(e, w, h, depth_ident);
            if (!pipe || (e->d && !dep)) goto fail;
            s_st_view_mask = 3;
            s_st_fdm_active = foveated;
            if (!st_draw_event(e, P, &s_mv_color.all, dep ? &dep->all : NULL,
                               eyes, &st, 1, 0, pipe, &foveated)) goto fail;
            worlds++;
            i++;
            continue;
        }
        /* Replay a contiguous non-world run per eye, not alternating views
         * after each HUD draw. Each eye sees the original event order without
         * adding a render-pass boundary for every text/screen-space primitive. */
        for (end = i + 1; end < s_st_n; end++) {
            const StEv *next = &s_st_ev[end];
            if (next->s == P && next->s_ident == P->ident && st_mv_world(next)) break;
        }
        s_st_view_mask = 0;
        s_st_fdm_active = 0;
        for (layer = 0; layer < 2; layer++) {
            for (j = i; j < end; j++) {
                StImg *col = &s_mv_color.eye[layer], *d;
                e = &s_st_ev[j];
                if (e->s != P || e->s_ident != P->ident || (mode == ST_NOHUD && e->hud)) continue;
                dep = st_pair_depth(e, w, h, depth_ident);
                if (e->d && !dep) goto fail;
                d = dep ? &dep->eye[layer] : NULL;
                if (e->kind == ST_EV_CLEAR) {
                    VkClearRect cr = { 0 };
                    cr.rect = st_rect(&e->rect, P, col);
                    cr.layerCount = 1;
                    st_begin(col, d);
                    vkCmdClearAttachments(s_cb, e->nca, e->ca, 1, &cr);
                } else if (e->kind == ST_EV_MCLEAR) {
                    VkPipeline pipe = clear_pipe_ms(e->mask, e->d != NULL, 1);
                    VkRect2D sr = st_rect(&e->rect, P, col);
                    if (!pipe) goto fail;
                    st_begin(col, d);
                    vkCmdBindPipeline(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
                    vkCmdSetScissor(s_cb, 0, 1, &sr);
                    vkCmdPushConstants(s_cb, s_clr_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, 16, e->cc);
                    vkCmdDraw(s_cb, 3, 1, 0, 0);
                } else if (e->inst) {
                    if (!st_draw_event(e, P, col, d, eyes + layer, &st, 1, layer,
                                       VK_NULL_HANDLE, &foveated)) goto fail;
                    eye_draws++;
                }
            }
        }
        i = end;
    }
    end_rendering();
    barrier_all();
    s_st_view_mask = 0;
    s_st_fdm_active = 0;
    if (!s_mv_announced) {
        s_mv_announced = 1;
        fprintf(stderr, "[vr-multiview] active: %ux%u x2 layers; %u paired world draws, %u single-eye draws\n",
                w, h, worlds, eye_draws);
    }
    s_mv_frames++;
    s_mv_world_draws += worlds;
    s_mv_eye_draws += eye_draws;
    return 1;
fail:
    end_rendering();
    barrier_all();
    s_st_view_mask = 0;
    s_st_fdm_active = 0;
    s_mv_enabled = 0;
    fprintf(stderr, "[vr-multiview] replay resources/pipeline failed; multipass fallback\n");
    return 0;
}

/* The inventory of the recorded frame, by target. */
static void st_inventory(VkSurf *P, int drawlog)
{
    struct { uint32_t ident, va, w, h, pw, ph, draws, x[3], world, borrowed, nocap, nocam, ortho,
             clears, mclears, self, other, zeta[2]; } t[32];
    struct { float p[6]; uint32_t n; } pj[8];
    uint32_t nt = 0, npj = 0, i, j, k;
    memset(t, 0, sizeof t);
    memset(pj, 0, sizeof pj);
    for (i = 0; i < s_st_n; i++) {
        const StEv *e = &s_st_ev[i];
        for (j = 0; j < nt && t[j].ident != e->s_ident; j++) { }
        if (j == nt) {
            if (nt == 32) continue;
            nt++;
            t[j].ident = e->s_ident; t[j].va = e->s_va;
            if (e->s->ident == e->s_ident) {
                t[j].w = e->s->w; t[j].h = e->s->h; t[j].pw = e->s->pw; t[j].ph = e->s->ph;
            }
        }
        if (e->d && e->d_va != t[j].zeta[0] && e->d_va != t[j].zeta[1])
            t[j].zeta[t[j].zeta[0] ? 1 : 0] = e->d_va;
        if (e->kind == ST_EV_CLEAR) { t[j].clears++; continue; }
        if (e->kind == ST_EV_MCLEAR) { t[j].mclears++; continue; }
        t[j].draws++;
        t[j].x[e->xform < 3 ? e->xform : 0]++;
        if (e->world == 1) t[j].world++;
        else if (e->world == 2) t[j].borrowed++;
        else if (e->xform == 2 && e->cap_pc < 0) t[j].nocap++;
        else if (e->xform == 2 && e->rows[3] >= 0) t[j].ortho++;
        else if (e->xform == 2) t[j].nocam++;
        if (e->self) t[j].self++;
        for (k = 0; k < 4; k++)
            if (e->src[k] && e->src[k] != e->s) { t[j].other++; break; }
        if (e->world == 1) {
            for (k = 0; k < npj; k++)
                if (fabsf(pj[k].p[0] - e->proj[0]) < 1e-3f && fabsf(pj[k].p[1] - e->proj[1]) < 1e-3f
                    && fabsf(pj[k].p[4] - e->proj[4]) < 1e-4f * fabsf(pj[k].p[4]) + 1e-6f
                    && fabsf(pj[k].p[5] - e->proj[5]) < 1e-3f * fabsf(pj[k].p[5]) + 1e-6f)
                    break;
            if (k == npj && npj < 8) memcpy(pj[npj++].p, e->proj, sizeof pj[0].p);
            if (k < 8) pj[k].n++;
        }
    }
    for (j = 0; j < nt; j++)
        fprintf(stderr, "[stereo]   target %08X %ux%u (stored %ux%u)%s: draws %u (pretransformed %u,"
                " fixed-function %u, program %u), world %u + borrowed %u, program without viewport"
                " conversion %u, orthographic %u, no camera rows %u; clears %u + masked %u;"
                " self-reads %u; sample another surface %u; depth %08X %08X\n",
                t[j].va, t[j].w, t[j].h, t[j].pw, t[j].ph, t[j].ident == P->ident ? " PRESENTED" : "",
                t[j].draws, t[j].x[0], t[j].x[1], t[j].x[2], t[j].world, t[j].borrowed, t[j].nocap,
                t[j].ortho, t[j].nocam, t[j].clears, t[j].mclears, t[j].self, t[j].other,
                t[j].zeta[0], t[j].zeta[1]);
    for (k = 0; k < npj; k++)
        fprintf(stderr, "[stereo]   projection x%u: sx %.5f sy %.5f ox %.5f oy %.5f Q %.7f Z0 %.6f"
                " (horizontal FOV %.1f deg, vertical %.1f; near %.4f far %.1f)\n", pj[k].n,
                pj[k].p[0], pj[k].p[1], pj[k].p[2], pj[k].p[3], pj[k].p[4], pj[k].p[5],
                2.0 * atan(1.0 / pj[k].p[0]) * 180.0 / 3.14159265, 2.0 * atan(1.0 / pj[k].p[1]) * 180.0 / 3.14159265,
                -pj[k].p[5] / pj[k].p[4], pj[k].p[4] != 1.0f ? -pj[k].p[5] / (pj[k].p[4] - 1.0f) : 0.0f);
    if (!drawlog)
        return;
    for (i = 0; i < s_st_n; i++) {
        const StEv *e = &s_st_ev[i];
        if (e->kind != ST_EV_DRAW) {
            fprintf(stderr, "[stereo] ev %4u %08X %s rect %d,%d %ux%u%s\n", i, e->s_va,
                    e->kind == ST_EV_CLEAR ? "clear" : "masked-clear", e->rect.offset.x, e->rect.offset.y,
                    e->rect.extent.width, e->rect.extent.height,
                    e->kind == ST_EV_CLEAR ? (e->nca == 2 || (e->ca[0].aspectMask & VK_IMAGE_ASPECT_DEPTH_BIT)
                                              ? " (+depth)" : "") : "");
            continue;
        }
        fprintf(stderr, "[stereo] ev %4u %08X z %08X x%u %s prog %08X cap %d rows %d %d %d %d prim %u n %u"
                " v %u blend %u %X/%X ztest %u zwrite %u cmask %08X tex %08X %08X %08X %08X src%s%s%s%s%s",
                i, e->s_va, e->d_va, e->xform,
                e->world == 1 ? "WORLD" : e->world == 2 ? "BORROW" : "plain", e->vkey, e->cap_pc,
                e->rows[0], e->rows[1], e->rows[2], e->rows[3], e->prim, e->n, e->vcount, e->blend,
                e->bsrc, e->bdst, e->dtest, e->dwrite, e->cmask, e->tex_va[0], e->tex_va[1],
                e->tex_va[2], e->tex_va[3], e->src[0] ? " 0" : "", e->src[1] ? " 1" : "",
                e->src[2] ? " 2" : "", e->src[3] ? " 3" : "", e->self ? " SELF" : "");
        if (e->world)
            fprintf(stderr, " proj %.4f %.4f %.4f %.4f %.6f %.5f vp %.1f %.1f %.2f %.2f",
                    e->proj[0], e->proj[1], e->proj[2], e->proj[3], e->proj[4], e->proj[5],
                    e->vp[0], e->vp[1], e->vp[2], e->vp[3]);
        fprintf(stderr, "\n");
    }
}

/* The camera's projection for the frame: per-draw rows are the projection
 * times the object's matrix, and FlatOut 2 scales some objects unevenly
 * (terrain and road batches through c[32..35]: their decompositions come
 * out with sy 1.35..1.79 and oy -0.17..0.07 where the camera has 1.4917 and
 * 0). The camera is the largest cluster of the presented surface's world
 * draws (sx, sy, ox, oy within 1e-3); every world draw then gets the
 * camera's sx, sy, ox, oy and keeps its own Q, Z0 (depth range: the sky has
 * its own far plane), which an uneven object scale does not change. */
static void st_camera(VkSurf *P, int log)
{
    struct { float p[4]; uint32_t n; } c[16];
    uint32_t nc = 0, i, k, best = 0, total = 0, moved = 0;
    for (i = 0; i < s_st_n; i++) {
        const StEv *e = &s_st_ev[i];
        if (e->s != P || e->world != 1)
            continue;
        total++;
        for (k = 0; k < nc; k++)
            if (fabsf(c[k].p[0] - e->proj[0]) < 1e-3f && fabsf(c[k].p[1] - e->proj[1]) < 1e-3f
                && fabsf(c[k].p[2] - e->proj[2]) < 1e-3f && fabsf(c[k].p[3] - e->proj[3]) < 1e-3f)
                break;
        if (k == nc) {
            if (nc == 16) continue;
            memcpy(c[nc].p, e->proj, sizeof c[nc].p);
            c[nc++].n = 0;
        }
        c[k].n++;
    }
    if (!nc)
        return;
    for (k = 1; k < nc; k++)
        if (c[k].n > c[best].n)
            best = k;
    for (i = 0; i < s_st_n; i++) {
        StEv *e = &s_st_ev[i];
        if (e->s != P || !e->world)
            continue;
        if (fabsf(e->proj[1] - c[best].p[1]) > 1e-3f || fabsf(e->proj[3] - c[best].p[3]) > 1e-3f
            || fabsf(e->proj[0] - c[best].p[0]) > 1e-3f || fabsf(e->proj[2] - c[best].p[2]) > 1e-3f)
            moved++;
        memcpy(e->proj, c[best].p, sizeof c[best].p);
    }
    if (log)
        fprintf(stderr, "[stereo]   camera: sx %.5f sy %.5f ox %.5f oy %.5f from %u of %u world draws"
            " (%u clusters); %u draws took it instead of their own rows' sx/sy/ox/oy\n",
            c[best].p[0], c[best].p[1], c[best].p[2], c[best].p[3], c[best].n, total, nc, moved);
}

/* ── The HUD (stage 4) ─────────────────────────────────────────────────
 * FlatOut 2's HUD is the 2D draws into the presented surface after its last
 * composite (the last draw that reads the surface itself or another
 * picture-sized target: the bloom composite). 2D: orthographic position rows
 * or pretransformed, including BLACK's pixel-space offset program. A draw whose box covers the whole screen (a fade, a
 * flash) stays in the eyes. The HUD is drawn once over black and once over
 * white and solved for alpha (Burnout 3's: a = 1 - mean(W - B), colour B,
 * premultiplied), for a panel of its own. */
static uint32_t s_hud_n, s_hud_fades, s_hud_comp;

static void st_hud_mark(VkSurf *P)
{
    uint32_t i, k, comp = UINT32_MAX;
    int hand_active=0;
#ifdef NV2A_VK_XR
    Nv2aHandRay hand_ray;
    hand_active=nvkxr_hand_render_ray(&hand_ray);
#endif
    s_hud_n = s_hud_fades = 0;
    s_hud_comp = UINT32_MAX;
    for (i=0;i<s_st_n;++i) s_st_ev[i].hud=s_st_ev[i].aim_dot=0;
    for (i = 0; i < s_st_n; i++) {
        const StEv *e = &s_st_ev[i];
        if (e->s != P || e->kind != ST_EV_DRAW)
            continue;
        if (e->self)
            comp = i;
        for (k = 0; k < 4; k++)
            if (e->src[k] && e->src[k] != P && e->src[k]->w >= P->w / 8)
                comp = i;
    }
    s_hud_comp = comp;
    if (comp == UINT32_MAX)
        return;
    for (i = comp + 1; i < s_st_n; i++) {
        StEv *e = &s_st_ev[i];
        int flat2d, known, full;
        if (e->s != P || e->kind != ST_EV_DRAW || e->world)
            continue;
        flat2d = e->xform == 0 || (e->xform == 2
            && ((e->cap_pc >= 0 && e->rows[3] >= 0) || e->screen_offset >= 0));
        known = e->box[0] != 0.0f || e->box[1] != 0.0f || e->box[2] != 0.0f || e->box[3] != 0.0f;
        full = known && e->box[0] <= -0.97f && e->box[1] <= -0.97f && e->box[2] >= 0.97f && e->box[3] >= 0.97f;
        if (flat2d && known && !full) {
            e->hud = 1;
            e->aim_dot = hand_active && nvk_hand_center_dot(e->box,e->vcount);
            s_hud_n++;
        } else if (full) {
            s_hud_fades++;
        }
    }
}

static VkDescriptorSetLayout s_hs_dsl;
static VkPipelineLayout      s_hs_layout;
static VkPipeline            s_hs_pipe;
static VkSampler             s_hs_sampler;

static VkPipeline hud_solve_pipe(void)
{
    static const char fs_src[] =
        "#version 450\n"
        "layout(set = 0, binding = 0) uniform sampler2D ob;\n"
        "layout(set = 0, binding = 1) uniform sampler2D ow;\n"
        "layout(location = 0) out vec4 o;\n"
        "void main() {\n"
        "    ivec2 p = ivec2(gl_FragCoord.xy);\n"
        "    vec3 b = texelFetch(ob, p, 0).rgb, w = texelFetch(ow, p, 0).rgb;\n"
        "    float a = clamp(1.0 - dot(w - b, vec3(1.0 / 3.0)), 0.0, 1.0);\n"
        "    o = vec4(min(b, vec3(a)), a);\n"           /* premultiplied: colour <= alpha */
        "}\n";
    VkGraphicsPipelineCreateInfo ci = { VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO };
    VkPipelineShaderStageCreateInfo st[2];
    VkPipelineVertexInputStateCreateInfo vi = { VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO };
    VkPipelineInputAssemblyStateCreateInfo ia = { VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO };
    VkPipelineViewportStateCreateInfo vp = { VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO };
    VkPipelineRasterizationStateCreateInfo rs = { VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO };
    VkPipelineMultisampleStateCreateInfo ms = { VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO };
    VkPipelineColorBlendAttachmentState ba;
    VkPipelineColorBlendStateCreateInfo cb = { VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO };
    VkPipelineDynamicStateCreateInfo dy = { VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO };
    VkPipelineRenderingCreateInfo rci = { VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO };
    static const VkDynamicState dyn[] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    VkFormat fmt = VK_FORMAT_B8G8R8A8_UNORM;
    VkShaderModule vs, fs;

    if (s_hs_pipe)
        return s_hs_pipe;
    if (!s_hs_layout) {
        VkDescriptorSetLayoutBinding b[2];
        VkDescriptorSetLayoutCreateInfo lci = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO };
        VkPipelineLayoutCreateInfo pli = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
        VkSamplerCreateInfo sci = { VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO };
        int i;
        memset(b, 0, sizeof b);
        for (i = 0; i < 2; i++) {
            b[i].binding = (uint32_t)i;
            b[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            b[i].descriptorCount = 1;
            b[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        lci.flags = VK_DESCRIPTOR_SET_LAYOUT_CREATE_PUSH_DESCRIPTOR_BIT_KHR;
        lci.bindingCount = 2;
        lci.pBindings = b;
        if (vkCreateDescriptorSetLayout(s_dev, &lci, NULL, &s_hs_dsl) != VK_SUCCESS)
            return VK_NULL_HANDLE;
        pli.setLayoutCount = 1;
        pli.pSetLayouts = &s_hs_dsl;
        if (vkCreatePipelineLayout(s_dev, &pli, NULL, &s_hs_layout) != VK_SUCCESS)
            return VK_NULL_HANDLE;
        sci.magFilter = sci.minFilter = VK_FILTER_NEAREST;
        sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        if (vkCreateSampler(s_dev, &sci, NULL, &s_hs_sampler) != VK_SUCCESS)
            return VK_NULL_HANDLE;
    }
    vs = compile(GLSLANG_STAGE_VERTEX, s_pp_vs);
    fs = compile(GLSLANG_STAGE_FRAGMENT, fs_src);
    if (vs && fs) {
        memset(st, 0, sizeof st);
        st[0].sType = st[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        st[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        st[0].module = vs;
        st[0].pName = "main";
        st[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        st[1].module = fs;
        st[1].pName = "main";
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        vp.viewportCount = vp.scissorCount = 1;
        rs.polygonMode = VK_POLYGON_MODE_FILL;
        rs.lineWidth = 1.0f;
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        memset(&ba, 0, sizeof ba);
        ba.colorWriteMask = 0xF;
        cb.attachmentCount = 1;
        cb.pAttachments = &ba;
        dy.dynamicStateCount = 2;
        dy.pDynamicStates = dyn;
        rci.colorAttachmentCount = 1;
        rci.pColorAttachmentFormats = &fmt;
        ci.pNext = &rci;
        ci.stageCount = 2;
        ci.pStages = st;
        ci.pVertexInputState = &vi;
        ci.pInputAssemblyState = &ia;
        ci.pViewportState = &vp;
        ci.pRasterizationState = &rs;
        ci.pMultisampleState = &ms;
        ci.pColorBlendState = &cb;
        ci.pDynamicState = &dy;
        ci.layout = s_hs_layout;
        if (vkCreateGraphicsPipelines(s_dev, s_pcache, 1, &ci, NULL, &s_hs_pipe) != VK_SUCCESS)
            s_hs_pipe = VK_NULL_HANDLE;
    }
    if (vs) vkDestroyShaderModule(s_dev, vs, NULL);
    if (fs) vkDestroyShaderModule(s_dev, fs, NULL);
    if (!s_hs_pipe)
        LOGE("HUD solve pipeline failed: the HUD stays in the eyes\n");
    return s_hs_pipe;
}

static StImg s_hud_b, s_hud_w;          /* the HUD over black, over white (P's size) */

/* The HUD of the recorded frame into out (P's size, premultiplied alpha). */
static int st_hud(VkSurf *P, StImg *out)
{
    static const float black[4] = { 0, 0, 0, 0 }, white[4] = { 1, 1, 1, 1 };
    VkRenderingAttachmentInfo ca = { VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO };
    VkRenderingInfo ri = { VK_STRUCTURE_TYPE_RENDERING_INFO };
    VkDescriptorImageInfo ii[2];
    VkWriteDescriptorSet wr[2];
    StEye flat;
    StStats st;
    VkPipeline pipe = hud_solve_pipe();
    int i;

    if (!pipe || !s_hud_n || !st_img(&s_hud_b, P->pw, P->ph, 0) || !st_img(&s_hud_w, P->pw, P->ph, 0)
        || !st_img(out, P->pw, P->ph, 0))
        return 0;
    memset(&flat, 0, sizeof flat);
    flat.identity = 1;
    st_replay(P, &s_hud_b, &flat, &st, ST_HUD, black);
    st_replay(P, &s_hud_w, &flat, &st, ST_HUD, white);
    end_rendering();
    barrier_all();
    ca.imageView = out->view;
    ca.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    ca.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    ca.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    ri.renderArea.extent.width = out->pw;
    ri.renderArea.extent.height = out->ph;
    ri.layerCount = 1;
    ri.colorAttachmentCount = 1;
    ri.pColorAttachments = &ca;
    p_begin_rendering(s_cb, &ri);
    s_in_render = 1;
    s_rt = NULL;
    s_st_pass_c = VK_NULL_HANDLE;
    set_viewport(out->pw, out->ph);
    vkCmdBindPipeline(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    memset(wr, 0, sizeof wr);
    for (i = 0; i < 2; i++) {
        ii[i].sampler = s_hs_sampler;
        ii[i].imageView = i ? s_hud_w.view : s_hud_b.view;
        ii[i].imageLayout = VK_IMAGE_LAYOUT_GENERAL;
        wr[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        wr[i].dstBinding = (uint32_t)i;
        wr[i].descriptorCount = 1;
        wr[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        wr[i].pImageInfo = &ii[i];
    }
    p_push_desc(s_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, s_hs_layout, 0, 2, wr);
    vkCmdDraw(s_cb, 3, 1, 0, 0);
    end_rendering();
    barrier_all();
    s_pipe_foreign = 1;
    s_dyn_valid = 0;
    return 1;
}

/* ── The headset (RECOMP_XR=1) ────────────────────────────────────────
 * Every frame is recorded. At its flip the presented surface is copied to
 * the back slot's flat picture; a race frame (at least ST_XR_WORLD world
 * draws into it, nothing spoilt) is also replayed for both eyes, at the
 * runtime's eye size, for the newest located views (nvkxr_eyes). The slot is
 * published after the frame's submit. Everything else is cinema. */
/* FXAA from one eye-size image into another (the present pass's shader). */
static int st_fxaa(const StImg *src, StImg *dst)
{
    VkSurf tmp;
    VkExtent2D ext;
    int ok;
    memset(&tmp, 0, sizeof tmp);
    tmp.image = src->img;
    tmp.view = src->view;
    tmp.pw = tmp.w = src->pw;
    tmp.ph = tmp.h = src->ph;
    ext.width = dst->pw;
    ext.height = dst->ph;
    end_rendering();
    barrier_all();
    ok = present_fxaa(&tmp, dst->img, dst->view, VK_FORMAT_B8G8R8A8_UNORM, ext, 0, 0, (int)dst->pw, (int)dst->ph,
                      VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT);
    barrier_all();
    s_pipe_foreign = 1;
    return ok;
}

#define ST_XR_WORLD 50
static StImg    s_xs_flat[NVKXR_SLOTS], s_xs_eye[NVKXR_SLOTS][2], s_xs_hud[NVKXR_SLOTS], s_xs_raw;
static int      s_xr_pub = -1, s_xr_pub_stereo, s_xr_pub_hud;
static uint32_t s_xr_stereo, s_xr_cinema, s_xr_spoilt, s_xr_noviews;
static double   s_xr_cpu_ms;
static int      s_xr_spoil_trace = -1;
static unsigned s_xr_spoil_trace_count;

static int st_xr_spoil_trace_on(void)
{
    if (s_xr_spoil_trace < 0) {
        const char *e = getenv("RECOMP_XR_TRACE_SPOIL");
        s_xr_spoil_trace = e && *e && *e != '0';
    }
    return s_xr_spoil_trace;
}

/* Tiny direction dot in the final eye image. The render area is bounded to
 * its dark rim; no full-eye fragment pass or depth/collision claim. */
static void st_hand_marker(StImg *eye, const float ndc[2])
{
    int x=(int)lroundf((ndc[0]+1.f)*.5f*eye->pw);
    int y=(int)lroundf((ndc[1]+1.f)*.5f*eye->ph);
    int inner=(int)lroundf(eye->pw*.001f), outer;
    if (inner<1) inner=1;
    outer=inner+1;
    if (x-outer<0 || y-outer<0 || x+outer>=(int)eye->pw || y+outer>=(int)eye->ph) return;
    VkRenderingAttachmentInfo ca={VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    VkRenderingInfo ri={VK_STRUCTURE_TYPE_RENDERING_INFO};
    VkClearAttachment clear={0};
    VkClearRect rect={0};
    rect.rect.offset.x=x-outer;rect.rect.offset.y=y-outer;
    rect.rect.extent.width=rect.rect.extent.height=(uint32_t)(2*outer+1);
    rect.layerCount=1;
    ca.imageView=eye->view;ca.imageLayout=VK_IMAGE_LAYOUT_GENERAL;
    ca.loadOp=VK_ATTACHMENT_LOAD_OP_LOAD;ca.storeOp=VK_ATTACHMENT_STORE_OP_STORE;
    ri.renderArea=rect.rect;ri.layerCount=1;ri.colorAttachmentCount=1;ri.pColorAttachments=&ca;
    end_rendering();barrier_all();
    p_begin_rendering(s_cb,&ri);s_in_render=1;s_rt=NULL;s_st_pass_c=VK_NULL_HANDLE;
    clear.aspectMask=VK_IMAGE_ASPECT_COLOR_BIT;clear.clearValue.color.float32[3]=1.f;
    vkCmdClearAttachments(s_cb,1,&clear,1,&rect);
    rect.rect.offset.x=x-inner;rect.rect.offset.y=y-inner;
    rect.rect.extent.width=rect.rect.extent.height=(uint32_t)(2*inner+1);
    for (int c=0;c<3;++c) clear.clearValue.color.float32[c]=1.f;
    vkCmdClearAttachments(s_cb,1,&clear,1,&rect);
    end_rendering();barrier_all();
}

static void st_xr_flip(VkSurf *P, int race)
{
    int k = nvkxr_back_slot(), e;
    nvkxr_eye xe[2];
    float scale;
    uint32_t w, h;
    uint64_t t0 = hz_now();
    Nv2aHandRay hand_ray;
    float hand_ndc[2][2];
    int hand_marker=0;

    if (k < 0 || !P || !s_drew_any)
        return;
    if (s_f->tq)
        vkCmdWriteTimestamp(s_cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, s_f->tq, 4);
    if (!st_img(&s_xs_flat[k], P->pw, P->ph, 0))
        return;
    st_copy_image(P->image, s_xs_flat[k].img, P->pw, P->ph, 0);
    if (s_f->tq)
        vkCmdWriteTimestamp(s_cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, s_f->tq, 5);
    s_xr_pub = k;
    s_xr_pub_stereo = 0;
    if (race && !nvkxr_eyes(k, xe, &scale))
        s_xr_noviews++, race = 0;
    if (race) {
        nvkxr_eye_size(&w, &h);
        for (e = 0; e < 2; e++)
            if (!st_img(&s_xs_eye[k][e], w, h, 0))
                race = 0;
        if (nvkxr_hand_render_ray(&hand_ray)) {
            hand_marker=nvk_hand_project(hand_ndc[0],&hand_ray,xe[0].pos,xe[0].quat,xe[0].tan) &&
                nvk_hand_project(hand_ndc[1],&hand_ray,xe[1].pos,xe[1].quat,xe[1].tan);
        }
    }
    s_xr_pub_hud = 0;
    if (race) st_hud_mark(P);
    if (race && nvkxr_hud_panel()) {
        static int last_panel = -1;
        static int trace = -1;
        static unsigned trace_frames;
        if (trace < 0) {
            const char *value = getenv("RECOMP_XR_HUD_TRACE");
            trace = value && *value == '1';
        }
        s_xr_pub_hud = st_hud(P, &s_xs_hud[k]);
        if (trace && last_panel != s_xr_pub_hud) {
            fprintf(stderr, "[vr-hud] actual route=%s marked=%u full-screen-kept=%u composite=%d events=%u\n",
                    s_xr_pub_hud ? "panel" : "inline-fallback", s_hud_n, s_hud_fades,
                    s_hud_comp == UINT32_MAX ? -1 : (int)s_hud_comp, s_st_n);
            last_panel = s_xr_pub_hud;
        }
        if (trace && trace_frames < 1) {
            unsigned shown = 0;
            trace_frames++;
            for (uint32_t j = 0; j < s_st_n && shown < 80; j++) {
                const StEv *ev = &s_st_ev[j];
                if (ev->s != P || ev->kind != ST_EV_DRAW || ev->world) continue;
                fprintf(stderr, "[vr-hud-draw] frame=%u ev=%u xform=%u cap=%d rows=%d,%d,%d,%d box=%.3f,%.3f,%.3f,%.3f self=%u src=%u,%u,%u,%u marked=%u prog=%08X blend=%u %X/%X z=%u/%u pixel-offset=%d attrs=%X/%X vertices=%u c191=%.6g,%.6g,%.6g,%.6g\n",
                    s_frame, j, ev->xform, ev->cap_pc, ev->rows[0], ev->rows[1], ev->rows[2], ev->rows[3],
                    ev->box[0], ev->box[1], ev->box[2], ev->box[3], ev->self,
                    ev->src[0] ? ev->src[0]->w : 0, ev->src[1] ? ev->src[1]->w : 0,
                    ev->src[2] ? ev->src[2]->w : 0, ev->src[3] ? ev->src[3]->w : 0,
                    ev->hud, ev->vkey, ev->blend, ev->bsrc, ev->bdst, ev->dtest, ev->dwrite,
                    ev->screen_offset, ev->trace_present, ev->trace_direct, ev->vcount,
                    ev->trace_offset[0], ev->trace_offset[1], ev->trace_offset[2], ev->trace_offset[3]);
                shown++;
            }
        }
        if (!s_xr_pub_hud)
            for (e = 0; e < (int)s_st_n; e++)
                s_st_ev[e].hud = 0;         /* no panel: the HUD stays in the eyes */
    }
    if (race) {
        if (s_f->tq)
            vkCmdWriteTimestamp(s_cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, s_f->tq, 1);
        if (s_f->tq)
            s_f->tq_split_used = 1;
        {
            StEye eyes[2];
            int paired;
            memset(eyes, 0, sizeof eyes);
            for (e = 0; e < 2; e++) {
                eyes[e].xr = 1;
                eyes[e].fdm_eye = e;
                eyes[e].xe = xe[e];
                eyes[e].scale = scale;
            }
            paired = st_replay_pair(P, w, h, eyes, s_xr_pub_hud ? ST_NOHUD : ST_ALL);
            s_f->tq_multiview = paired;
            if (paired && s_f->tq)
                vkCmdWriteTimestamp(s_cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, s_f->tq, 2);
            for (e = 0; e < 2; e++) {
                StStats st;
                if (paired) {
                    if (!s_st_fxaa || !st_fxaa(&s_mv_color.eye[e], &s_xs_eye[k][e]))
                        st_copy_image_layer(s_mv_color.all.img, e, s_xs_eye[k][e].img, 0, w, h, 0);
                } else if (s_st_fxaa && s_st_msaa <= 1 && st_img(&s_xs_raw, w, h, 0)) {
                    st_replay(P, &s_xs_raw, &eyes[e], &st, s_xr_pub_hud ? ST_NOHUD : ST_ALL, NULL);
                    if (!st_fxaa(&s_xs_raw, &s_xs_eye[k][e]))
                        st_copy_image(s_xs_raw.img, s_xs_eye[k][e].img, w, h, 0);
                } else {
                    st_replay(P, &s_xs_eye[k][e], &eyes[e], &st, s_xr_pub_hud ? ST_NOHUD : ST_ALL, NULL);
                }
                if (hand_marker) st_hand_marker(&s_xs_eye[k][e],hand_ndc[e]);
                if (s_f->tq && (!paired || e == 1))
                    vkCmdWriteTimestamp(s_cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, s_f->tq, paired ? 3 : 2 + e);
            }
        }
        if (s_f->tq)
            s_f->tq_used = 2;
        s_xr_pub_stereo = 1;
        s_xr_stereo++;
        if (nvkxr_hand_render_ray(&hand_ray)) {
            static unsigned hand_frames;
            if (++hand_frames==1 || hand_frames%300==0) {
                unsigned removed=0;
                for (uint32_t j=0;j<s_st_n;++j) removed+=s_st_ev[j].aim_dot!=0;
                fprintf(stderr,"[vr-hand-marker] direction-depth=20m visible=%d removed-center-draws=%u ray=(%.5g,%.5g,%.5g)+(%.5g,%.5g,%.5g)\n",
                    hand_marker,removed,(double)hand_ray.origin[0],(double)hand_ray.origin[1],(double)hand_ray.origin[2],
                    (double)hand_ray.direction[0],(double)hand_ray.direction[1],(double)hand_ray.direction[2]);
            }
        }
        s_dyn_valid = 0;
        s_pipe_foreign = 1;
        s_cb_gen++;
    } else {
        s_xr_cinema++;
    }
    s_xr_cpu_ms += (double)(hz_now() - t0) / 1e6;
}

/* After the frame's submit: hand the slot over. */
static void st_xr_publish(void)
{
    int k = s_xr_pub;
    VkImage ei[2];
    if (k < 0)
        return;
    s_xr_pub = -1;
    ei[0] = s_xs_eye[k][0].img;
    ei[1] = s_xs_eye[k][1].img;
    nvkxr_publish(k, s_xr_pub_stereo, s_xs_flat[k].img, s_xs_flat[k].pw, s_xs_flat[k].ph, ei,
                  s_xs_eye[k][0].pw, s_xs_eye[k][0].ph, s_xr_pub_hud ? s_xs_hud[k].img : VK_NULL_HANDLE,
                  s_xs_hud[k].pw, s_xs_hud[k].ph);
}

/* Every 300 flips with the headset: how the frames went, and GPU time. */
static void st_xr_log(void)
{
    static uint32_t flush_log_count0[ST_FLUSH_KINDS];
    uint32_t n = s_xr_stereo + s_xr_cinema + s_xr_spoilt;
    uint32_t ring_flushes, sync_flushes, readback_flushes;
    if (!nvkxr_presenting() || n < 300)
        return;
    ring_flushes = s_flush_count[ST_FLUSH_RING_FULL] - flush_log_count0[ST_FLUSH_RING_FULL];
    sync_flushes = s_flush_count[ST_FLUSH_SEMAPHORE_SYNC] - flush_log_count0[ST_FLUSH_SEMAPHORE_SYNC];
    readback_flushes = s_flush_count[ST_FLUSH_READBACK] - flush_log_count0[ST_FLUSH_READBACK];
    fprintf(stderr, "[vr-gpu] frames: %u stereo, %u cinema, %u spoilt, %u without views; replay CPU %.2f ms"
            " a frame; GPU per stereo frame (%u measured): game %.2f ms, left eye %.2f ms, right eye %.2f ms\n",
            s_xr_stereo, s_xr_cinema, s_xr_spoilt, s_xr_noviews,
            s_xr_cpu_ms / (double)(s_xr_stereo + s_xr_cinema ? s_xr_stereo + s_xr_cinema : 1), s_gpu_n,
            s_gpu_n ? s_gpu_flat_ms / s_gpu_n : 0.0, s_gpu_n ? s_gpu_eye_ms[0] / s_gpu_n : 0.0,
            s_gpu_n ? s_gpu_eye_ms[1] / s_gpu_n : 0.0);
    if (s_mv_frames || s_gpu_mv_n) {
        fprintf(stderr, "[vr-gpu-multiview] %u paired frames, world submissions %.1f, single-eye submissions %.1f;"
                " GPU (%u measured): game %.2f ms, paired replay %.2f ms, both-eye composition %.2f ms\n",
                s_mv_frames, s_mv_frames ? (double)s_mv_world_draws / s_mv_frames : 0.0,
                s_mv_frames ? (double)s_mv_eye_draws / s_mv_frames : 0.0, s_gpu_mv_n,
                s_gpu_mv_n ? s_gpu_mv_ms[0] / s_gpu_mv_n : 0.0,
                s_gpu_mv_n ? s_gpu_mv_ms[1] / s_gpu_mv_n : 0.0,
                s_gpu_mv_n ? s_gpu_mv_ms[2] / s_gpu_mv_n : 0.0);
        fprintf(stderr, "[vr-clock-multiview] %u complete paired stereo frames: guest %.2f ms, flat copy %.2f ms, HUD prepass %.2f ms (clock spans, not GPU busy time)\n",
                s_gpu_mv_split_n,
                s_gpu_mv_split_n ? s_gpu_mv_split_ms[0] / s_gpu_mv_split_n : 0.0,
                s_gpu_mv_split_n ? s_gpu_mv_split_ms[1] / s_gpu_mv_split_n : 0.0,
                s_gpu_mv_split_n ? s_gpu_mv_split_ms[2] / s_gpu_mv_split_n : 0.0);
        s_mv_frames = s_mv_world_draws = s_mv_eye_draws = s_gpu_mv_n = 0;
        memset(s_gpu_mv_ms, 0, sizeof s_gpu_mv_ms);
        s_gpu_mv_split_n = 0;
        memset(s_gpu_mv_split_ms, 0, sizeof s_gpu_mv_split_ms);
    }
    fprintf(stderr, "[vr-flush] %u logged frames: semaphore-sync %u (%.3f/frame), ring-full %u, readback %u\n",
            n, sync_flushes, (double)sync_flushes / n, ring_flushes, readback_flushes);
    memcpy(flush_log_count0, s_flush_count, sizeof flush_log_count0);
    s_xr_stereo = s_xr_cinema = s_xr_spoilt = s_xr_noviews = 0;
    s_xr_cpu_ms = 0.0;
    s_gpu_n = 0;
    s_gpu_flat_ms = s_gpu_eye_ms[0] = s_gpu_eye_ms[1] = 0.0;
}

/* The probe's eyes at a headset-like size (RECOMP_STEREO_EYE=<pixels>): the
 * OpenXR path's matrix and scaled replay, checked offscreen. Fixed eyes with
 * 90-degree views: XL/XR 64 mm apart, X45/X90/X135 the centre eye turned
 * that many degrees left. With them the HUD is solved on its own (H, A). */
#define ST_XVARIANTS 7
static StImg    s_st_xcol[ST_XVARIANTS], s_st_hudimg, s_st_nohud, s_st_xfx;
static uint32_t s_st_xsize;
static int      s_st_hudprobe;          /* this probe frame has a solved HUD (dumped H, A) */

/* RECOMP_SCAN_FLOATS=<a>,<b>[,<gap>] (diagnostic, probe frames): guest RAM
 * (the first 64 MB of user VA and the 64 MB physical window at 0x80000000)
 * searched for float a with float b `gap` floats after it (default 5: a
 * matrix's _11 and _22), read through /proc/self/mem so unmapped pages only
 * fail the read. Hits print with the 16 floats from the first. */
static void st_scan(void)
{
#if !defined(__SWITCH__)
    static int on = -1, fd = -1;
    static float fa, fb;
    static int gap = 5;
    uint32_t bases[2] = { 0x00010000u, 0x80000000u }, ends[2] = { 0x04000000u, 0x84000000u };
    static float buf[16384 + 32];
    int r, hits = 0;
    if (on < 0) {
        const char *e = getenv("RECOMP_SCAN_FLOATS");
        on = e && sscanf(e, "%f,%f,%d", &fa, &fb, &gap) >= 2;
        if (on)
            fd = open("/proc/self/mem", O_RDONLY);
        if (fd < 0)
            on = 0;
    }
    if (!on)
        return;
    for (r = 0; r < 2; r++) {
        uint32_t va;
        for (va = bases[r]; va < ends[r]; va += 65536) {
            ssize_t got = pread(fd, buf, 65536 + 128, (off_t)((uintptr_t)xbox_GetMemoryOffset() + va));
            int i, n;
            if (got < 128)
                continue;
            n = (int)(got / 4) - 32;
            for (i = 0; i < n && i < 16384; i++)
                if (fabsf(buf[i] - fa) < 2e-4f * fabsf(fa) && fabsf(buf[i + gap] - fb) < 2e-4f * fabsf(fb)) {
                    int k;
                    if (hits++ >= 24)
                        break;
                    fprintf(stderr, "[scan] frame %u %08X:", s_frame, va + (uint32_t)i * 4);
                    for (k = 0; k < 16; k++)
                        fprintf(stderr, " %.5g", buf[i + k]);
                    fprintf(stderr, "\n");
                }
        }
    }
    fprintf(stderr, "[scan] frame %u: %d hits for %g ... %g (+%d)\n", s_frame, hits, fa, fb, gap);
#endif
}

/* At the flip of a recorded frame: probe inventory and replays, headset eyes. */
static void st_flip(VkSurf *P, const char *prefix)
{
    static const char *const names[ST_VARIANTS] = { "I", "Z", "L", "R", "Lb", "Rb", "YL", "YR" };
    static const char *const xnames[ST_XVARIANTS] = { "XL", "XR", "X45", "X90", "X135", "XLz", "XRz" };
    StEye eyes[ST_VARIANTS], xeyes[ST_XVARIANTS];
    StStats st[ST_VARIANTS], xst[ST_XVARIANTS];
    static int logged;
    uint32_t v, i, worlds = 0;
    uint32_t ring_flushes = s_flush_count[ST_FLUSH_RING_FULL] - s_st_flush_count0[ST_FLUSH_RING_FULL];
    uint32_t sync_flushes = s_flush_count[ST_FLUSH_SEMAPHORE_SYNC] - s_st_flush_count0[ST_FLUSH_SEMAPHORE_SYNC];
    uint32_t readback_flushes = s_flush_count[ST_FLUSH_READBACK] - s_st_flush_count0[ST_FLUSH_READBACK];
    const char *bad = s_st_bad;
    int probe = s_st_touch;

    s_st_rec = 0;
    s_st_touch = 0;
    s_st_frames++;
    if (!bad && s_flush_seq != s_st_flush0) {
        if (readback_flushes)
            bad = "read-back reset the frame ring mid-frame";
        else if (ring_flushes)
            bad = "frame ring filled and reset mid-frame";
        else
            bad = "the frame ring was reset mid-frame";
    }
    if (!bad && s_overlay_flip)
        bad = "a movie overlay frame";
    if (!bad && !P)
        bad = "nothing presented";
    if (P)
        for (i = 0; i < s_st_n; i++)
            if (s_st_ev[i].s == P && s_st_ev[i].s_ident == P->ident && s_st_ev[i].world)
                worlds++;
    if (bad && nvkxr_presenting() && !s_overlay_flip && P && worlds >= ST_XR_WORLD
            && st_xr_spoil_trace_on()
            && s_xr_spoil_trace_count < 12) {
        const char *cause = s_st_bad ? "recorder" : s_flush_seq != s_st_flush0 ? "ring-reset"
                          : s_overlay_flip ? "overlay" : !P ? "no-present" : "other";
        fprintf(stderr,
                "[vr-spoil] frame=%u cause=%s reason=%s event-bad=%s flushes=%u"
                " (ring-full=%u semaphore-sync=%u readback=%u) events=%u worlds=%u"
                " surface=%08X %ux%u overlay=%u executor=%08X\n",
                s_frame, cause, bad, s_st_bad ? s_st_bad : "none",
                s_flush_seq - s_st_flush0, ring_flushes, sync_flushes, readback_flushes,
                s_st_n, worlds, P ? P->va : 0, P ? P->w : 0, P ? P->h : 0,
                s_overlay_flip, nv2a_pb_flip_va);
        s_xr_spoil_trace_count++;
    }
    if (probe) {
        st_scan();
        fprintf(stderr, "[stereo] frame %u: presented %08X, executor flip %08X, %ux%u stored %ux%u;"
                " %u events, %u world draws into it%s%s\n", s_frame, P ? P->va : 0, nv2a_pb_flip_va,
                P ? P->w : 0, P ? P->h : 0, P ? P->pw : 0, P ? P->ph : 0, s_st_n, worlds,
                bad ? "; not replayed: " : "", bad ? bad : "");
        if (P)
            st_inventory(P, worlds >= 20 && logged < (int)s_st_drawlog);
        if (worlds >= 20)
            logged++;
    }
    if (bad) {
        s_st_spoilt++;
        if (nvkxr_presenting()) {
            if (!s_overlay_flip && P && worlds >= ST_XR_WORLD)
                s_xr_spoilt++;                  /* the headset keeps the last picture */
            else
                st_xr_flip(P, 0);
        }
        return;
    }
    st_camera(P, probe);
    /* The headset's eyes first: the probe's dumps below reset the ring. */
    if (nvkxr_presenting())
        st_xr_flip(P, worlds >= ST_XR_WORLD);
    if (!probe)
        return;
    for (v = 0; v < ST_VARIANTS; v++) {
        memset(&eyes[v], 0, sizeof eyes[v]);
        eyes[v].name = names[v];
    }
    eyes[0].identity = 1;
    eyes[2].ex_m = -0.5f * s_st_ipd; eyes[3].ex_m = 0.5f * s_st_ipd;
    eyes[4].ex_m = -0.5f * s_st_big; eyes[5].ex_m = 0.5f * s_st_big;
    eyes[6].yaw = s_st_yaw; eyes[7].yaw = -s_st_yaw;
    for (v = 0; v < ST_VARIANTS; v++) {
        if (!st_img(&s_st_col[v], P->pw, P->ph, 0)) {
            fprintf(stderr, "[stereo] eye image creation failed\n");
            return;
        }
        st_replay(P, &s_st_col[v], &eyes[v], &st[v], ST_ALL, NULL);
    }
    s_st_hudprobe = 0;
    if (s_st_xsize) {
        /* the headset-size eyes go without the HUD, which is solved on its own */
        st_hud_mark(P);
        s_st_hudprobe = st_hud(P, &s_st_hudimg);
        if (s_st_hudprobe && st_img(&s_st_nohud, P->pw, P->ph, 0)) {
            /* the frame without its HUD (N): N under the solved HUD must give the frame */
            StEye flat;
            StStats nst;
            memset(&flat, 0, sizeof flat);
            flat.identity = 1;
            st_replay(P, &s_st_nohud, &flat, &nst, ST_NOHUD, NULL);
        }
        fprintf(stderr, "[stereo]   HUD: %u draws after the composite on the panel, %u full-screen kept in"
                " the eyes%s\n", s_hud_n, s_hud_fades, s_st_hudprobe ? "" : " (no HUD image)");
    }
    for (v = 0; s_st_xsize && v < ST_XVARIANTS; v++) {
        memset(&xeyes[v], 0, sizeof xeyes[v]);
        xeyes[v].name = xnames[v];
        xeyes[v].xr = 1;
        xeyes[v].scale = s_st_scale;
        xeyes[v].xe.quat[3] = 1.0f;
        xeyes[v].xe.tan[0] = -1.0f; xeyes[v].xe.tan[1] = 1.0f;
        xeyes[v].xe.tan[2] = 1.0f; xeyes[v].xe.tan[3] = -1.0f;
        if (v < 2 || v >= 5) {
            xeyes[v].xe.pos[0] = (v == 1 || v == 6) ? 0.5f * s_st_ipd : -0.5f * s_st_ipd;
            xeyes[v].z_h = v >= 5;
        } else {
            float yaw = 45.0f * (float)(v - 1) * 3.14159265f / 180.0f;   /* 45, 90, 135 degrees left, about y */
            xeyes[v].xe.quat[1] = sinf(0.5f * yaw);
            xeyes[v].xe.quat[3] = cosf(0.5f * yaw);
        }
        if (!st_img(&s_st_xcol[v], s_st_xsize, s_st_xsize, 0))
            return;
        st_replay(P, &s_st_xcol[v], &xeyes[v], &xst[v], s_st_hudprobe ? ST_NOHUD : ST_ALL, NULL);
    }
    {   /* XLf: XL through the eyes' FXAA, for a same-frame comparison */
        int fx = s_st_xsize && st_img(&s_st_xfx, s_st_xsize, s_st_xsize, 0) && st_fxaa(&s_st_xcol[0], &s_st_xfx);
        if (!fx)
            memset(&s_st_xfx.pw, 0, sizeof s_st_xfx.pw);
    }
    s_dyn_valid = 0;
    s_pipe_foreign = 1;
    s_cb_gen++;                         /* vertex input and snapshot caches */
    for (v = 0; v < ST_VARIANTS; v++)
        fprintf(stderr, "[stereo]   eye %-2s: %u draws (world %u, borrowed %u), %u clears, %u self-read"
                " copies, %u stale sources, %u without a start copy, %u skipped\n", names[v],
                st[v].draws, st[v].world, st[v].borrowed, st[v].clears, st[v].self, st[v].stale,
                st[v].nostart, st[v].skipped);
    for (v = 0; s_st_xsize && v < ST_XVARIANTS; v++)
        fprintf(stderr, "[stereo]   eye %-3s (%ux%u, 90 degrees): %u draws (world %u, borrowed %u), %u self-read"
                " copies, %u skipped\n", xnames[v], s_st_xsize, s_st_xsize, xst[v].draws, xst[v].world,
                xst[v].borrowed, xst[v].self, xst[v].skipped);
    for (v = 0; v < ST_VARIANTS + (s_st_xsize ? ST_XVARIANTS : 0); v++) {
        char path[320];
        VkSurf tmp;
        StImg *im = v < ST_VARIANTS ? &s_st_col[v] : &s_st_xcol[v - ST_VARIANTS];
        memset(&tmp, 0, sizeof tmp);
        tmp.image = im->img;
        tmp.pw = im->pw;
        tmp.ph = im->ph;
        snprintf(path, sizeof path, "%s%05u_st%s.bmp", prefix, s_frame,
                 v < ST_VARIANTS ? names[v] : xnames[v - ST_VARIANTS]);
        dump_surface(&tmp, path);
    }
    if (s_st_xsize && s_st_xfx.img && s_st_xfx.pw) {
        char path[320];
        VkSurf tmp;
        memset(&tmp, 0, sizeof tmp);
        tmp.image = s_st_xfx.img;
        tmp.pw = s_st_xfx.pw;
        tmp.ph = s_st_xfx.ph;
        snprintf(path, sizeof path, "%s%05u_stXLf.bmp", prefix, s_frame);
        dump_surface(&tmp, path);
    }
    if (s_st_hudprobe) {
        char path[320];
        VkSurf tmp;
        memset(&tmp, 0, sizeof tmp);
        tmp.image = s_st_hudimg.img;
        tmp.pw = s_st_hudimg.pw;
        tmp.ph = s_st_hudimg.ph;
        snprintf(path, sizeof path, "%s%05u_stH.bmp", prefix, s_frame);
        dump_surface(&tmp, path);
        snprintf(path, sizeof path, "%s%05u_stA.bmp", prefix, s_frame);
        s_dump_alpha = 1;
        dump_surface(&tmp, path);
        s_dump_alpha = 0;
        tmp.image = s_st_nohud.img;
        snprintf(path, sizeof path, "%s%05u_stN.bmp", prefix, s_frame);
        dump_surface(&tmp, path);
    }
}

/* After a flip: arm the next frame's recording -- every frame for the
 * headset, probe frames (with their surfaces' start) for the probe. */
static void st_arm(int dump_every)
{
    int probe;
    if (!s_st_every) {
        const char *e;
        s_st_every = (e = getenv("RECOMP_STEREO_EVERY")) && atoi(e) > 0 ? (uint32_t)atoi(e)
                   : dump_every > 0 ? (uint32_t)dump_every : 600;
        if ((e = getenv("RECOMP_STEREO_FROM"))) s_st_from = (uint32_t)atoi(e);
        if ((e = getenv("RECOMP_STEREO_IPD"))) s_st_ipd = (float)atof(e);
        if ((e = getenv("RECOMP_STEREO_BIG"))) s_st_big = (float)atof(e);
        if ((e = getenv("RECOMP_STEREO_YAW"))) s_st_yaw = (float)atof(e);
        if ((e = getenv("RECOMP_STEREO_SCALE")) && atof(e) > 0.0) s_st_scale = (float)atof(e);
        if ((e = getenv("RECOMP_STEREO_DRAWLOG"))) s_st_drawlog = (uint32_t)atoi(e);
        if ((e = getenv("RECOMP_STEREO_EYE")) && atoi(e) >= 64 && atoi(e) <= 4096) s_st_xsize = (uint32_t)atoi(e);
        if ((e = getenv("RECOMP_STEREO_H1"))) s_st_h1 = *e != '0';
        s_st_msaa = (e = getenv("RECOMP_XR_MSAA")) && *e ? (uint32_t)atoi(e) : 0;
        if ((e = getenv("RECOMP_XR_FXAA"))) s_st_fxaa = *e != '0';
        if (s_st_msaa != 2 && s_st_msaa != 4)
            s_st_msaa = 1;
        {
            VkPhysicalDeviceProperties pp;
            vkGetPhysicalDeviceProperties(s_pd, &pp);
            while (s_st_msaa > 1 && (!(pp.limits.framebufferColorSampleCounts & s_st_msaa)
                                     || !(pp.limits.framebufferDepthSampleCounts & s_st_msaa)))
                s_st_msaa /= 2;
        }
        if (nvkxr_presenting())
            fprintf(stderr, "[stereo] headset eyes: MSAA %ux (RECOMP_XR_MSAA), FXAA %s (RECOMP_XR_FXAA)\n",
                    s_st_msaa, s_st_fxaa && s_st_msaa <= 1 ? "on" : "off");
        if (s_st_probe)
            fprintf(stderr, "[stereo] probe on: every %u frames from %u, IPD %.3f m (big %.2f), yaw %.1f deg,"
                    " %.2f game units per metre, headset-size eyes %u\n", s_st_every, s_st_from, s_st_ipd,
                    s_st_big, s_st_yaw, s_st_scale, s_st_xsize);
    }
    probe = s_st_probe && (s_frame + 1) % s_st_every == 0 && s_frame + 1 >= s_st_from;
    if (probe || nvkxr_presenting()) {
        s_st_rec = 1;
        s_st_touch = probe;
        s_st_n = 0;
        s_st_bad = NULL;
        s_st_stamp++;
        s_st_have_proj = 0;
        s_st_flush0 = s_flush_seq;
        memcpy(s_st_flush_count0, s_flush_count, sizeof s_st_flush_count0);
    }
}

static void vk_flip(void)
{
    static int dump_every = -1;
    static char dump_prefix[256];
    VkSurf *s = s_last;
    uint32_t idx = 0;
    int have_image = 0;
    VkSubmitInfo si = { VK_STRUCTURE_TYPE_SUBMIT_INFO };
    VkPipelineStageFlags ws = VK_PIPELINE_STAGE_TRANSFER_BIT |
                              VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;

    if (!ready())
        return;
#if defined(NV2A_VK_XR)
    if (!s_overlay_flip) {
        extern _Thread_local uint32_t nv2a_pb_method_address;
        nvkxr_hand_epoch_take(nv2a_pb_method_address);
    }
#endif
    if (!s_overlay_flip)
        s_guest_flip_ns = hz_now();
    pend_flush();
    s_frame++;
    if (s_inst_alt)
        s_inst_on = s_frame & 1;
    {
        static int st = -1;
        static uint32_t st_frame;
        if (st < 0) {
            const char *e = getenv("RECOMP_DRAW_STATS");
            st = e && *e == '1';
            s_inst_why_on = st;
        }
        if (st && s_frame - st_frame >= 300) {
            fprintf(stderr, "[vk] per frame: %u draws -> %u draw calls (%u instances appended)\n",
                    s_st_draws / (s_frame - st_frame), s_st_calls / (s_frame - st_frame),
                    s_st_inst / (s_frame - st_frame));
            fprintf(stderr, "[vr-instance] %u frames: %u constant-only draws split for stereo projection/classification\n",
                    s_frame - st_frame, s_st_instance_splits);
            s_st_instance_splits = 0;
            fprintf(stderr,"[vr-effect] %u frames: %u depth-tested screen particle draws reprojected\n",
                    s_frame - st_frame,s_st_screen_draws);
            s_st_screen_draws=0;
            {
                uint32_t k, nf = s_frame - st_frame;
                fprintf(stderr, "[vk] not appended per frame: regs %u, full %u, cb %u, shape %u,"
                        " textures %u, program/epoch %u, vertices %u, other %u\n",
                        s_inst_why[1] / nf, s_inst_why[2] / nf, s_inst_why[3] / nf, s_inst_why[4] / nf,
                        s_inst_why[5] / nf, s_inst_why[6] / nf, s_inst_why[7] / nf, s_inst_why[8] / nf);
                for (k = 0; k < 9; k++) s_inst_why[k] = 0;
                {
                    uint32_t best[6] = {0}, w2, j;
                    for (w2 = 0; w2 < 0x800; w2++)
                        for (j = 0; j < 6; j++)
                            if (!best[j] || s_reg_why[w2] > s_reg_why[best[j]]) {
                                memmove(best + j + 1, best + j, (5 - j) * sizeof best[0]);
                                best[j] = w2;
                                break;
                            }
                    fprintf(stderr, "[vk] registers that broke a run:");
                    for (j = 0; j < 6; j++)
                        if (s_reg_why[best[j]])
                            fprintf(stderr, " %04X x%u", best[j] * 4, s_reg_why[best[j]] / nf);
                    fprintf(stderr, "\n");
                    memset(s_reg_why, 0, sizeof s_reg_why);
                }
            }
            s_st_draws = s_st_calls = s_st_inst = 0;
            st_frame = s_frame;
        }
    }
    {
        static uint64_t last_ns, window_ns;
        static int lines;
        uint64_t now = hz_now();
        if (last_ns) {
            uint64_t dt = now - last_ns;
            if (now - window_ns > 10000000000ull) { window_ns = now; lines = 0; }
            if (dt > 50000000ull && lines++ < 30)
                fprintf(stderr, "[hitch] frame %u: %.0f ms -- %u programs compiled (%.0f ms),"
                        " %u textures %.1f MB (%.0f ms), %u draws\n", s_frame, dt / 1e6,
                        s_hz_progs, s_hz_prog_ns / 1e6, s_hz_texs,
                        s_hz_tex_bytes / 1048576.0, s_hz_tex_ns / 1e6, s_hz_draws);
        }
        last_ns = now;
        s_hz_progs = s_hz_texs = s_hz_draws = 0;
        s_hz_prog_ns = s_hz_tex_ns = s_hz_tex_bytes = 0;
    }
    {
        static int on = -1;
        static uint32_t last_frame;
        static struct timespec last;
        struct timespec now;
        if (on < 0) {
            const char *e = getenv("RECOMP_FPS_LOG");
            on = e && *e == '1';
            clock_gettime(CLOCK_MONOTONIC, &last);
        }
        if (on) {
            double dt;
            clock_gettime(CLOCK_MONOTONIC, &now);
            dt = (double)(now.tv_sec - last.tv_sec) + (now.tv_nsec - last.tv_nsec) / 1e9;
            if (dt >= 10.0) {
                extern void xbox_vblank_report(double, char *, size_t);
                char vb[128];
                xbox_vblank_report(dt, vb, sizeof vb);
                fprintf(stderr, "[fps] %.1f fps (frame %u), %s\n",
                        (s_frame - last_frame) / dt, s_frame, vb);
                last_frame = s_frame;
                last = now;
            }
        }
    }
    if (dump_every < 0) {
        const char *dd = getenv("RECOMP_GL_DUMP");
        dump_every = 0;
        if (dd && *dd) {
            const char *comma = strchr(dd, ',');
            size_t nn = comma ? (size_t)(comma - dd) : strlen(dd);
            if (nn >= sizeof dump_prefix) nn = sizeof dump_prefix - 1;
            memcpy(dump_prefix, dd, nn);
            dump_prefix[nn] = 0;
            dump_every = comma ? atoi(comma + 1) : 60;
            if (dump_every <= 0) dump_every = 60;
        }
    }
    end_rendering();
    s_rt = NULL;
    s_rt_depth = NULL;
    if (s_st_rec)                       /* stereo: before any read-back resets the ring */
        st_flip(s, dump_every ? dump_prefix : "st");
    else if (nvkxr_presenting())
        st_xr_flip(s, 0);               /* not recorded (a movie overlay flip): cinema */
    {
        int pct = nv2a_vk_scale_pct;
        double k = pct < 50 ? 0.0 : pct > 400 ? 4.0 : pct / 100.0;
        int sq = s_square_env && nv2a_vk_square;
        if (!(k > 0.0))
            k = s_scale;
        if (k != s_scale || sq != s_square) {
            s_square = sq;
            rescale_surfaces(k);
        }
    }
    {   /* RECOMP_VK_DUMP_BURST=<flag file>: once it exists, it is removed and
         * the next 30 frames are all dumped (flicker between frames). */
        static const char *burst_flag;
        static int burst_init;
        if (!burst_init) {
            burst_init = 1;
            burst_flag = getenv("RECOMP_VK_DUMP_BURST");
        }
        if (burst_flag && dump_every && !s_burst && remove(burst_flag) == 0)
            s_burst = 30;
    }
    if (s && s_drew_any && dump_every && ((s_burst > 0 && s_burst--) || (s_frame % (uint32_t)dump_every) == 0
                                          || (s_inst_alt && s_frame % (uint32_t)dump_every == 1))) {
        char path[320];
        snprintf(path, sizeof path, "%s%05u.bmp", dump_prefix, s_frame);
        dump_surface(s, path);
        if (s_headless && fxaa_on()) {
            snprintf(path, sizeof path, "%s%05u_fxaa.bmp", dump_prefix, s_frame);
            barrier_all();
            dump_fxaa(s, path);
        }
        {
            /* RECOMP_VK_DUMP_SURF=<hex va>[,<hex va>...]: those surfaces too,
             * as <prefix>NNNNN_s.bmp, _s1.bmp, ... (off-screen targets: the
             * scene a title composites, the faces of a reflection cube). */
            static int init, n_extra;
            static uint32_t extra[8];
            VkSurf *x;
            int k;
            if (!init) {
                const char *e = getenv("RECOMP_VK_DUMP_SURF");
                char *end;
                init = 1;
                while (e && *e && n_extra < 8) {
                    extra[n_extra++] = (uint32_t)strtoul(e, &end, 16);
                    e = *end == ',' ? end + 1 : NULL;
                }
            }
            for (k = 0; k < n_extra; k++) {
                if (!extra[k] || (x = surf_find(extra[k])) == NULL)
                    continue;
                if (k)
                    snprintf(path, sizeof path, "%s%05u_s%d.bmp", dump_prefix, s_frame, k);
                else
                    snprintf(path, sizeof path, "%s%05u_s.bmp", dump_prefix, s_frame);
                dump_surface(x, path);
            }
        }
    }
    barrier_all();

    VT("flip %u: surface %08X drew %d, acquiring\n", s_frame, s ? s->va : 0, s_drew_any);
    if (!s_headless) {
        VkResult rr = vkAcquireNextImageKHR(s_dev, s_swapchain, UINT64_MAX, s_f->acquired,
                                            VK_NULL_HANDLE, &idx);
        if (rr == VK_ERROR_OUT_OF_DATE_KHR) {
            nv2a_vk_queue_lock(); vkDeviceWaitIdle(s_dev); nv2a_vk_queue_unlock();
            create_swapchain();
        } else if (rr == VK_SUCCESS || rr == VK_SUBOPTIMAL_KHR) {
            VkImage dst = s_sc_images[idx];
            VT("flip %u: acquired image %u\n", s_frame, idx);
            VkImageMemoryBarrier b = { VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER };
            VkImageSubresourceRange rg = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 };
            VkClearColorValue black = { { 0, 0, 0, 1 } };
            int dw = 0, dh = 0, dx = 0, dy = 0;
            have_image = 1;
            if (s && s_drew_any) {
                /* The logical aspect (16:9 for a widescreen title),
                 * letterboxed. Rows are top-first on both sides. */
                float lw = (float)s->w / (float)s->aa_sx, lh = (float)s->h / (float)s->aa_sy;
                float ww = (float)s_sc_extent.width, wh = (float)s_sc_extent.height, scale;
                if (xbox_video_widescreen() && lw < lh * 1.5f)
                    lw = lh * 16.0f / 9.0f;
                scale = ww / lw < wh / lh ? ww / lw : wh / lh;
                dw = (int)(lw * scale); dh = (int)(lh * scale);
                dx = ((int)ww - dw) / 2; dy = ((int)wh - dh) / 2;
            }
            if (dw > 0 && dh > 0 && fxaa_on()
                && present_fxaa(s, dst, s_sc_views[idx], s_sc_format, s_sc_extent, dx, dy, dw, dh,
                                VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                                VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT))
                goto presented;
            b.srcAccessMask = 0;
            b.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            b.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.image = dst;
            b.subresourceRange = rg;
            vkCmdPipelineBarrier(s_cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 0, 0, NULL, 0, NULL, 1, &b);
            vkCmdClearColorImage(s_cb, dst, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &black, 1, &rg);
            if (dw > 0 && dh > 0) {
                VkImageBlit bl;
                VkMemoryBarrier mb = { VK_STRUCTURE_TYPE_MEMORY_BARRIER };
                mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
                mb.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
                vkCmdPipelineBarrier(s_cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                     0, 1, &mb, 0, NULL, 0, NULL);
                memset(&bl, 0, sizeof bl);
                bl.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
                bl.srcSubresource.layerCount = 1;
                bl.srcOffsets[1].x = (int32_t)s->pw;
                bl.srcOffsets[1].y = (int32_t)s->ph;
                bl.srcOffsets[1].z = 1;
                bl.dstSubresource = bl.srcSubresource;
                bl.dstOffsets[0].x = dx;
                bl.dstOffsets[0].y = dy;
                bl.dstOffsets[1].x = dx + dw;
                bl.dstOffsets[1].y = dy + dh;
                bl.dstOffsets[1].z = 1;
                vkCmdBlitImage(s_cb, s->image, VK_IMAGE_LAYOUT_GENERAL, dst,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &bl, VK_FILTER_LINEAR);
            }
            b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            b.dstAccessMask = 0;
            b.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            b.newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
            vkCmdPipelineBarrier(s_cb, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, 0, NULL, 0, NULL, 1, &b);
        presented:;
        }
    }
    VT("flip %u: submit (image %d)\n", s_frame, have_image);
    vkEndCommandBuffer(s_cb);
    si.commandBufferCount = 1;
    si.pCommandBuffers = &s_cb;
    if (have_image) {
        si.waitSemaphoreCount = 1;
        si.pWaitSemaphores = &s_f->acquired;
        si.pWaitDstStageMask = &ws;
        si.signalSemaphoreCount = 1;
        si.pSignalSemaphores = &s_f->rendered;
    }
    nv2a_vk_queue_lock();
    if (vkQueueSubmit(s_queue, 1, &si, s_f->fence) != VK_SUCCESS)
        LOGE("vkQueueSubmit failed\n");
    nv2a_vk_queue_unlock();
    st_xr_publish();
    st_xr_log();
    s_f->submitted = 1;
    if (recomp_lat_on()) {
        lat_poll();
        if (recomp_lat_flip())
            s_lat_slot = (int)s_fi;
    }
    if (have_image) {
        VkPresentInfoKHR pi = { VK_STRUCTURE_TYPE_PRESENT_INFO_KHR };
        VkResult pr;
        pi.waitSemaphoreCount = 1;
        pi.pWaitSemaphores = &s_f->rendered;
        pi.swapchainCount = 1;
        pi.pSwapchains = &s_swapchain;
        pi.pImageIndices = &idx;
        VT("flip %u: vkQueuePresentKHR\n", s_frame);
        nv2a_vk_queue_lock();
        pr = vkQueuePresentKHR(s_queue, &pi);
        nv2a_vk_queue_unlock();
        if (nv2a_host_frame_presented)
            nv2a_host_frame_presented(s && s_drew_any ? s->pw : 0, s && s_drew_any ? s->ph : 0);
        if (pr == VK_ERROR_OUT_OF_DATE_KHR || pr == VK_SUBOPTIMAL_KHR) {
            nv2a_vk_queue_lock(); vkDeviceWaitIdle(s_dev); nv2a_vk_queue_unlock();
            create_swapchain();
        }
    }
    {
        static uint64_t last_save;
        uint64_t now = hz_now();
        if (s_pipes_unsaved && now - last_save > 20000000000ull) {
            last_save = now;
            pcache_save();
        }
    }
    VT("flip %u: presented, waiting for frame slot\n", s_frame);
    s_fi = (s_fi + 1) % VK_FRAMES;
    frame_begin();
    if (s_st_on > 0 && !s_overlay_flip)
        st_arm(dump_every);
    VT("flip %u: next frame recording\n", s_frame);
    s_dyn_valid = 0;
#if !defined(__SWITCH__)
    if (s_win) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) { }
    }
#endif
}


/* ── PVIDEO overlay: movies the title shows without drawing ──────────
 *
 * D3D's UpdateOverlay points the NV2A's video overlay at a YUY2 surface
 * (PVIDEO buffer 0: base + offset, pitch in FORMAT, source step DS_DX/DT_DY
 * in 1/2^20 pixels, destination POINT_OUT/SIZE_OUT on the 640x480 screen,
 * colour key in FORMAT bit 20 / COLOR_KEY) and sets PVIDEO_BUFFER bit 0; the
 * scan-out shows it until PVIDEO_STOP. FlatOut 2 plays its intro movies (XMV)
 * this way and flips nothing meanwhile, so they were black with sound.
 *
 * Called from the executor's thread (nv2a_ack_thread), where every other
 * call into this back end comes from. While the overlay is on and the title
 * has not flipped for 100 ms, the overlay frame is converted (BT.601) into a
 * surface of its own and presented through vk_flip, at most once per 16 ms.
 * A title that keeps flipping over an overlay (colour-keyed) is not handled. */
#define OVL_SURF_VA 0xFE0F0000u

void nv2a_vk_overlay_tick(void)
{
    static uint64_t last_ns;
    static uint8_t *px;
    static size_t px_cap;
    const uint8_t *mem;
    const volatile uint32_t *pv;
    uint32_t src, pitch, ox, oy, ow, oh, dsdx, dtdy, s0, x, y;
    uint64_t now;
    VkSurf *sf;
    VkDeviceSize at;
    void *dst;
    VkBufferImageCopy rg;

    if (s_state <= 0)
        return;
    mem = (const uint8_t *)xbox_GetMemoryOffset();
    pv = (const volatile uint32_t *)(mem + 0xFD008000u);
    if (!(pv[0x700 / 4] & 1u))
        return;
    now = hz_now();
    if (now - s_guest_flip_ns < 100000000ull || now - last_ns < 16000000ull)
        return;
    src   = (pv[0x900 / 4] + pv[0x920 / 4]) & 0x07FFFFFFu;
    {
        /* Only a new frame is converted: UpdateOverlay points buffer 0 at
         * the next surface for each movie frame. The same offset again is
         * the frame already on screen (or, during a load after a movie
         * whose overlay was never stopped, a stale one): converting it at
         * 60 Hz was 10% of this thread on the console. */
        static uint32_t last_src, last_vb;
        uint32_t vb = pv[0x928 / 4] ^ pv[0x950 / 4];
        if (src == last_src && vb == last_vb)
            return;
        last_src = src;
        last_vb = vb;
    }
    last_ns = now;

    pitch = pv[0x958 / 4] & 0x1FFFu;
    ox = pv[0x948 / 4] & 0xFFFFu; oy = pv[0x948 / 4] >> 16;
    ow = pv[0x950 / 4] & 0xFFFFu; oh = pv[0x950 / 4] >> 16;
    dsdx = pv[0x938 / 4]; dtdy = pv[0x940 / 4];
    s0 = (pv[0x930 / 4] & 0xFFFFu) >> 4;           /* 12.4: the 64-byte alignment */
    if (!pitch || !ow || !oh || ow > 4096 || oh > 4096)
        return;

    sf = surf_get(OVL_SURF_VA, 640, 480, 1, 1);
    if (!sf)
        return;
    if (px_cap < (size_t)sf->pw * sf->ph * 4) {
        free(px);
        px_cap = (size_t)sf->pw * sf->ph * 4;
        px = malloc(px_cap);
        if (!px) { px_cap = 0; return; }
    }
    for (y = 0; y < sf->ph; y++) {
        uint32_t sy = (uint32_t)((uint64_t)y * 480 / sf->ph);
        uint32_t *row = (uint32_t *)(px + (size_t)y * sf->pw * 4);
        const uint8_t *line = NULL;
        if (sy >= oy && sy < oy + oh) {
            uint32_t ty = (uint32_t)(((uint64_t)(sy - oy) * dtdy) >> 20);
            line = mem + 0x80000000u + src + (size_t)ty * pitch;
        }
        for (x = 0; x < sf->pw; x++) {
            uint32_t sx = (uint32_t)((uint64_t)x * 640 / sf->pw), tx;
            const uint8_t *q;
            int Y, U, V, r, g, b;
            if (!line || sx < ox || sx >= ox + ow) { row[x] = 0xFF000000u; continue; }
            tx = s0 + (uint32_t)(((uint64_t)(sx - ox) * dsdx) >> 20);
            if (tx * 2 + 4 > pitch) tx = pitch / 2 - 2;
            q = line + (tx & ~1u) * 2;                  /* Y0 U Y1 V */
            Y = (tx & 1) ? q[2] : q[0];
            U = q[1] - 128; V = q[3] - 128;
            Y = (Y - 16) * 298;
            r = (Y + 409 * V + 128) >> 8;
            g = (Y - 100 * U - 208 * V + 128) >> 8;
            b = (Y + 516 * U + 128) >> 8;
            r = r < 0 ? 0 : r > 255 ? 255 : r;
            g = g < 0 ? 0 : g > 255 ? 255 : g;
            b = b < 0 ? 0 : b > 255 ? 255 : b;
            row[x] = 0xFF000000u | (uint32_t)r << 16 | (uint32_t)g << 8 | (uint32_t)b;
        }
    }
    /* The title's last held draw goes into its own pass, before this
     * frame's copy ends it. */
    pend_flush();
    end_rendering();
    barrier_all();
    at = ring_alloc((VkDeviceSize)sf->pw * sf->ph * 4, 16, &dst);
    if (!dst)
        return;
    memcpy(dst, px, (size_t)sf->pw * sf->ph * 4);
    memset(&rg, 0, sizeof rg);
    rg.bufferOffset = at;
    rg.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    rg.imageSubresource.layerCount = 1;
    rg.imageExtent.width = sf->pw;
    rg.imageExtent.height = sf->ph;
    rg.imageExtent.depth = 1;
    vkCmdCopyBufferToImage(s_cb, s_f->ring, sf->image, VK_IMAGE_LAYOUT_GENERAL, 1, &rg);
    sf->dirty = 1;
    s_last = sf;
    s_drew_any = 1;
    s_overlay_flip = 1;
    vk_flip();
    s_overlay_flip = 0;
}

static void vk_draw(const Nv2aSurface *s, const Nv2aBatch *b)
{
    (void)s; (void)b;                        /* draw_raw handles every batch */
}

static Nv2aBackend s_backend = {
    vk_clear,
    vk_draw,
    vk_flip,
    vk_draw_raw,
    NV2A_BACKEND_RAW_DIRECT | NV2A_BACKEND_RAW_CMP,
    vk_semaphore_sync,
};

void nv2a_vk_install(void)
{
    extern void (*g_nv2a_overlay_tick)(void);
    const char *probe = getenv("RECOMP_STEREO_PROBE");
    if (nvkxr_wanted() || (probe && *probe == '1')) {
        s_backend.flags |= NV2A_BACKEND_RAW_REPROJECT;
        fprintf(stderr, "[vr-cull] retaining off-guest-frustum batches for per-eye GPU clipping\n");
    } else {
        s_backend.flags &= ~NV2A_BACKEND_RAW_REPROJECT;
    }
    g_nv2a_overlay_tick = nv2a_vk_overlay_tick;
    nv2a_backend_register(&s_backend);
    fprintf(stderr, "[BOOT] NV2A Vulkan renderer registered\n");
}
