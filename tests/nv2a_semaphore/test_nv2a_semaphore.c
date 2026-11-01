/* Production Kelvin semaphore decoder with synthetic PFIFO/RAMHT/PRAMIN. */
#include "nv2a_semaphore.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define APERTURE_BYTES       0x00800000u
#define PFIFO_BASE           0x00002000u
#define PFIFO_RAMHT          0x00000210u
#define PFIFO_PUSH1          0x00001204u
#define PRAMIN               0x00700000u
#define CONTIG_BASE          0x80000000u
#define TEST_HANDLE          0x00000123u
#define TEST_CHID            1u
#define TEST_INSTANCE        0x00000400u
#define TEST_RAMHT_BASE      0x00001000u
#define TEST_RAMHT_INDEX     ((TEST_HANDLE ^ (TEST_CHID << 7)) & 0x7ffu)
#define TEST_RAMHT_ENTRY     (TEST_RAMHT_BASE + TEST_RAMHT_INDEX * 8u)
#define TEST_CONTIG_PHYS     0x00234000u
#define TEST_LOW_PHYS        0x00123000u
#define TEST_EDGE_PHYS       0x03FFF000u
#define TEST_CONTIG_BYTES    64u
#define TEST_LOW_BYTES       64u
#define TEST_EDGE_BYTES      0x1000u

typedef struct {
    uint8_t *aperture;
    size_t aperture_size;
    uint8_t contiguous[TEST_CONTIG_BYTES];
    uint8_t low_ram[TEST_LOW_BYTES];
    uint8_t edge_ram[TEST_EDGE_BYTES];
    uint32_t contiguous_lo, contiguous_hi;
    uint32_t last_guest_va;
    volatile uint8_t *last_destination;
    uint32_t expected_before_sync;
    uint32_t observed_before_sync;
    unsigned sync_calls, guest_pointer_calls, physical_checks;
    int sync_ok, unaligned_host_pointer;
} Fixture;

static int fail(const char *message)
{
    fprintf(stderr, "FAIL: %s\n", message);
    return 1;
}

#define CHECK(condition, message) \
    do { if (!(condition)) return fail(message); } while (0)

static void store_le32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static uint32_t load_le32(const volatile uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void fixture_init(Fixture *f)
{
    memset(f, 0, sizeof(*f));
    f->aperture = (uint8_t *)calloc(1, APERTURE_BYTES);
    f->aperture_size = APERTURE_BYTES;
    f->contiguous_lo = TEST_CONTIG_PHYS;
    f->contiguous_hi = TEST_CONTIG_PHYS + TEST_CONTIG_BYTES;
    f->sync_ok = 1;
    memset(f->contiguous, 0xA5, sizeof(f->contiguous));
    memset(f->low_ram, 0x5A, sizeof(f->low_ram));
    memset(f->edge_ram, 0x3C, sizeof(f->edge_ram));
}

static void fixture_destroy(Fixture *f)
{
    free(f->aperture);
    f->aperture = NULL;
}

static void aperture_write(Fixture *f, uint32_t offset, uint32_t value)
{
    store_le32(f->aperture + offset, value);
}

static void pramin_write(Fixture *f, uint32_t offset, uint32_t value)
{
    aperture_write(f, PRAMIN + offset, value);
}

static volatile uint8_t *guest_pointer(void *opaque, uint32_t va, size_t bytes)
{
    Fixture *f = (Fixture *)opaque;
    uint64_t end = (uint64_t)va + bytes;
    uint32_t contig_va = CONTIG_BASE + TEST_CONTIG_PHYS;

    f->guest_pointer_calls++;
    f->last_guest_va = va;
    if (va >= contig_va && end <= (uint64_t)contig_va + TEST_CONTIG_BYTES) {
        f->last_destination = f->contiguous + (va - contig_va);
        if (f->unaligned_host_pointer)
            f->last_destination++;
        return f->last_destination;
    }
    if (va >= TEST_LOW_PHYS && end <= (uint64_t)TEST_LOW_PHYS + TEST_LOW_BYTES) {
        f->last_destination = f->low_ram + (va - TEST_LOW_PHYS);
        if (f->unaligned_host_pointer)
            f->last_destination++;
        return f->last_destination;
    }
    if (va >= TEST_EDGE_PHYS && end <= (uint64_t)TEST_EDGE_PHYS + TEST_EDGE_BYTES) {
        f->last_destination = f->edge_ram + (va - TEST_EDGE_PHYS);
        if (f->unaligned_host_pointer)
            f->last_destination++;
        return f->last_destination;
    }
    return NULL;
}

static int physical_is_contiguous(void *opaque, uint32_t physical)
{
    Fixture *f = (Fixture *)opaque;
    f->physical_checks++;
    return physical >= f->contiguous_lo && physical < f->contiguous_hi;
}

static int sync_before_release(void *opaque)
{
    Fixture *f = (Fixture *)opaque;
    f->sync_calls++;
    if (f->last_destination)
        f->observed_before_sync = load_le32(f->last_destination);
    return f->sync_ok;
}

static Nv2aSemaphoreBus bus_for(Fixture *f)
{
    Nv2aSemaphoreBus bus = {
        .opaque = f,
        .aperture = f->aperture,
        .aperture_size = f->aperture_size,
        .guest_pointer = guest_pointer,
        .physical_is_contiguous = physical_is_contiguous,
        .sync_before_release = sync_before_release,
    };
    return bus;
}

static void install_ramht(Fixture *f, uint32_t context)
{
    /* 4 KiB RAMHT at PRAMIN 0x1000; one channel (CHID 1). */
    aperture_write(f, PFIFO_BASE + PFIFO_RAMHT, 0x10u);
    aperture_write(f, PFIFO_BASE + PFIFO_PUSH1, TEST_CHID);
    pramin_write(f, TEST_RAMHT_ENTRY, TEST_HANDLE);
    pramin_write(f, TEST_RAMHT_ENTRY + 4, context);
}

static void install_dma_descriptor(Fixture *f, uint32_t flags,
                                   uint32_t limit, uint32_t frame)
{
    pramin_write(f, TEST_INSTANCE, flags);
    pramin_write(f, TEST_INSTANCE + 4, limit);
    pramin_write(f, TEST_INSTANCE + 8, frame);
}

static int setup_bound_context(Fixture *f, Nv2aSemaphoreState *state,
                               Nv2aSemaphoreBus *bus,
                               uint32_t flags, uint32_t limit,
                               uint32_t frame, uint32_t offset)
{
    fixture_init(f);
    if (!f->aperture)
        return fail("allocating synthetic aperture");
    install_ramht(f, 0x80000000u | (TEST_INSTANCE >> 4));
    install_dma_descriptor(f, flags, limit, frame);
    memset(state, 0, sizeof(*state));
    *bus = bus_for(f);
    if (!nv2a_semaphore_method(state, bus,
                               0,
                               NV2A_SEMAPHORE_METHOD_CONTEXT_DMA,
                               TEST_HANDLE, NULL) ||
        !nv2a_semaphore_method(state, bus,
                               0,
                               NV2A_SEMAPHORE_METHOD_OFFSET,
                               offset, NULL))
        return fail("binding semaphore context and offset");
    return 0;
}

static int test_contiguous_release(void)
{
    Fixture f;
    Nv2aSemaphoreState state;
    Nv2aSemaphoreBus bus;
    int written = 0;
    uint32_t target_offset = 0x0Du;
    uint32_t target_physical_offset = 0x10u;
    uint32_t before = 0x11223344u;

    /* NV_DMA_ADJUST contributes the low address bits after the frame mask. */
    if (setup_bound_context(&f, &state, &bus, 0x00300000u,
                            target_offset + 3,
                            TEST_CONTIG_PHYS, target_offset))
        return 1;
    store_le32(f.contiguous + target_physical_offset - 4, 0xC001C0DEu);
    store_le32(f.contiguous + target_physical_offset, before);
    store_le32(f.contiguous + target_physical_offset + 4, 0xDEC0AD01u);
    f.expected_before_sync = before;

    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0xA1B2C3D4u, &written),
          "release method not recognized");
    CHECK(written, "contiguous DMA semaphore release was dropped");
    CHECK(f.last_guest_va == CONTIG_BASE + TEST_CONTIG_PHYS + target_physical_offset,
          "contiguous physical address did not resolve to the alias window");
    CHECK(f.sync_calls == 1 && f.observed_before_sync == f.expected_before_sync,
          "guest semaphore became visible before backend completion");
    CHECK(load_le32(f.contiguous + target_physical_offset) == 0xA1B2C3D4u,
          "contiguous semaphore value was not written little-endian");
    CHECK(load_le32(f.contiguous + target_physical_offset - 4) == 0xC001C0DEu &&
          load_le32(f.contiguous + target_physical_offset + 4) == 0xDEC0AD01u,
          "contiguous semaphore write changed neighboring words");
    fixture_destroy(&f);
    return 0;
}

static int test_low_ram_release(void)
{
    Fixture f;
    Nv2aSemaphoreState state;
    Nv2aSemaphoreBus bus;
    int written = 0;
    uint32_t target_offset = 8u;

    if (setup_bound_context(&f, &state, &bus, 0, target_offset + 3,
                            TEST_LOW_PHYS, target_offset))
        return 1;
    store_le32(f.low_ram + target_offset - 4, 0x55667788u);
    store_le32(f.low_ram + target_offset, 0x09080706u);
    store_le32(f.low_ram + target_offset + 4, 0x88776655u);
    f.expected_before_sync = 0x09080706u;

    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0x10203040u, &written),
          "low-RAM release method not recognized");
    CHECK(written, "low-RAM DMA semaphore release was dropped");
    CHECK(f.last_guest_va == TEST_LOW_PHYS + target_offset,
          "low-RAM physical address did not remain in the direct mapping");
    CHECK(f.sync_calls == 1 && f.observed_before_sync == f.expected_before_sync,
          "low-RAM semaphore write preceded completion");
    CHECK(load_le32(f.low_ram + target_offset) == 0x10203040u,
          "low-RAM semaphore value was not written");
    CHECK(load_le32(f.low_ram + target_offset - 4) == 0x55667788u &&
          load_le32(f.low_ram + target_offset + 4) == 0x88776655u,
          "low-RAM semaphore write changed neighboring words");
    fixture_destroy(&f);
    return 0;
}

static int test_dma_bounds_and_invalid_descriptors(void)
{
    Fixture f;
    Nv2aSemaphoreState state;
    Nv2aSemaphoreBus bus;
    int written = 0;

    fixture_init(&f);
    CHECK(f.aperture != NULL, "allocating reset-state fixture");
    bus = bus_for(&f);
    memset(&state, 0, sizeof(state)); /* GPU reset: no semaphore object bound. */
    store_le32(f.low_ram + 8, 0x13579BDFu);
    written = 0;
    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 1u, &written),
          "unbound release method not recognized");
    CHECK(!written && f.sync_calls == 0 &&
          load_le32(f.low_ram + 8) == 0x13579BDFu,
          "reset semaphore state wrote through an unbound DMA context");
    fixture_destroy(&f);

    if (setup_bound_context(&f, &state, &bus, 0, 0x12u,
                            TEST_CONTIG_PHYS, 0x10u))
        return 1;
    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0xFFFFFFFFu, &written),
          "out-of-limit release method not recognized");
    CHECK(!written && f.sync_calls == 0,
          "offset beyond DMA object's inclusive limit wrote a guest word");
    CHECK(load_le32(f.contiguous + 0x10u) == 0xA5A5A5A5u,
          "out-of-limit release mutated contiguous memory");
    fixture_destroy(&f);

    if (setup_bound_context(&f, &state, &bus, 0, 0x1003u,
                            0x03FFF000u, 0x1000u))
        return 1;
    written = 0;
    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 7u, &written),
          "out-of-physical-range release method not recognized");
    CHECK(!written && f.physical_checks == 0 &&
          f.guest_pointer_calls == 0 && f.sync_calls == 0,
          "physical DMA range past 64 MiB was accepted");
    fixture_destroy(&f);

    if (setup_bound_context(&f, &state, &bus, 0, UINT32_MAX,
                            TEST_CONTIG_PHYS, UINT32_MAX - 1u))
        return 1;
    written = 0;
    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 8u, &written),
          "overflowing offset release method not recognized");
    CHECK(!written && f.sync_calls == 0,
          "wrapped offset passed the DMA object limit check");
    fixture_destroy(&f);

    if (setup_bound_context(&f, &state, &bus, 0, 0x20u,
                            TEST_CONTIG_PHYS, 0x10u))
        return 1;
    pramin_write(&f, TEST_RAMHT_ENTRY + 4,
                 TEST_INSTANCE >> 4); /* Missing NV_RAMHT_STATUS. */
    written = 0;
    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 9u, &written),
          "unbound-object release method not recognized");
    CHECK(!written && f.sync_calls == 0,
          "RAMHT descriptor without valid status wrote guest memory");
    fixture_destroy(&f);

    if (setup_bound_context(&f, &state, &bus, 0, 0x20u,
                            TEST_CONTIG_PHYS, 0x10u))
        return 1;
    bus.aperture_size = PRAMIN + TEST_RAMHT_ENTRY; /* table entry truncated */
    written = 0;
    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 10u, &written),
          "truncated-PRAMIN release method not recognized");
    CHECK(!written && f.sync_calls == 0,
          "PRAMIN read outside the mapped aperture wrote guest memory");
    fixture_destroy(&f);

    return 0;
}

static int test_physical_upper_boundary_negative_control(void)
{
    Fixture f;
    Nv2aSemaphoreState state;
    Nv2aSemaphoreBus bus;
    int written = 0;

    if (setup_bound_context(&f, &state, &bus, 0, 0x0FFFu,
                            TEST_EDGE_PHYS, 0x0FFCu))
        return 1;
    store_le32(f.edge_ram + 0x0FF8u, 0xABCDEF01u);
    store_le32(f.edge_ram + 0x0FFCu, 0x12345678u);
    f.expected_before_sync = 0x12345678u;

    CHECK(nv2a_semaphore_method(&state, &bus, 0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0x89ABCDEFu, &written),
          "in-range upper-bound release method not recognized");
    CHECK(written && f.last_guest_va == 0x03FFFFFCu,
          "last valid DWORD below the 64 MiB limit was not resolved");
    CHECK(f.physical_checks == 2 && f.guest_pointer_calls == 1 &&
          f.sync_calls == 1,
          "valid upper-bound address did not reach mapping and completion");
    CHECK(f.observed_before_sync == f.expected_before_sync &&
          load_le32(f.edge_ram + 0x0FFCu) == 0x89ABCDEFu &&
          load_le32(f.edge_ram + 0x0FF8u) == 0xABCDEF01u,
          "upper-bound release ordering or neighboring word was incorrect");
    fixture_destroy(&f);
    return 0;
}

static int test_foreign_subchannels_are_ignored(void)
{
    Fixture f;
    Nv2aSemaphoreState state = {
        .context_dma_handle = 0x55u,
        .offset = 0x24u,
        .override_guest_va = TEST_LOW_PHYS + 8u,
        .context_bound = 1,
    };
    Nv2aSemaphoreState original = state;
    Nv2aSemaphoreBus bus;
    int written = 1;

    fixture_init(&f);
    CHECK(f.aperture != NULL, "allocating foreign-channel fixture");
    bus = bus_for(&f);
    store_le32(f.low_ram + 8, 0x0BADF00Du);

    CHECK(!nv2a_semaphore_method(&state, &bus, 2,
              NV2A_SEMAPHORE_METHOD_CONTEXT_DMA, 0x123u, &written) && !written,
          "foreign-channel CONTEXT_DMA was accepted");
    CHECK(!nv2a_semaphore_method(&state, &bus, 3,
              NV2A_SEMAPHORE_METHOD_OFFSET, 0x40u, &written) && !written,
          "foreign-channel OFFSET was accepted");
    CHECK(!nv2a_semaphore_method(&state, &bus, 1,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0xFFFFFFFFu, &written) && !written,
          "foreign-channel RELEASE was accepted");
    CHECK(state.context_dma_handle == original.context_dma_handle &&
          state.offset == original.offset &&
          state.override_guest_va == original.override_guest_va &&
          state.context_bound == original.context_bound,
          "foreign-channel method changed Kelvin semaphore state");
    CHECK(f.guest_pointer_calls == 0 && f.physical_checks == 0 &&
          f.sync_calls == 0 && load_le32(f.low_ram + 8) == 0x0BADF00Du,
          "foreign-channel release touched guest memory or backend");
    fixture_destroy(&f);
    return 0;
}

static int test_unaligned_destinations_are_rejected(void)
{
    Fixture f;
    Nv2aSemaphoreState state = {0};
    Nv2aSemaphoreBus bus;
    int written = 0;
    uint8_t original[TEST_LOW_BYTES];

    fixture_init(&f);
    CHECK(f.aperture != NULL, "allocating unaligned guest-VA fixture");
    bus = bus_for(&f);
    state.override_guest_va = TEST_LOW_PHYS + 21u;
    memcpy(original, f.low_ram, sizeof(original));
    CHECK(nv2a_semaphore_method(&state, &bus, 0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0xAABBCCDDu, &written),
          "unaligned guest-VA release method not recognized");
    CHECK(!written && f.guest_pointer_calls == 1 && f.sync_calls == 0 &&
          memcmp(original, f.low_ram, sizeof(original)) == 0,
          "unaligned guest VA wrote memory or called completion");
    fixture_destroy(&f);

    fixture_init(&f);
    CHECK(f.aperture != NULL, "allocating unaligned host-pointer fixture");
    bus = bus_for(&f);
    state = (Nv2aSemaphoreState){0};
    state.override_guest_va = TEST_LOW_PHYS + 20u;
    f.unaligned_host_pointer = 1;
    memcpy(original, f.low_ram, sizeof(original));
    CHECK(nv2a_semaphore_method(&state, &bus, 0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0x11223344u, &written),
          "unaligned host-pointer release method not recognized");
    CHECK(!written && f.guest_pointer_calls == 1 && f.sync_calls == 0 &&
          memcmp(original, f.low_ram, sizeof(original)) == 0,
          "unaligned host pointer wrote memory or called completion");
    fixture_destroy(&f);

    if (setup_bound_context(&f, &state, &bus, 0x00300000u, 0x13u,
                            TEST_CONTIG_PHYS, 0x10u))
        return 1;
    uint8_t original_contiguous[TEST_CONTIG_BYTES];
    memcpy(original_contiguous, f.contiguous, sizeof(original_contiguous));
    CHECK(nv2a_semaphore_method(&state, &bus, 0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0x55667788u, &written),
          "unaligned DMA-VA release method not recognized");
    CHECK(!written && f.guest_pointer_calls == 1 && f.sync_calls == 0 &&
          (f.last_guest_va & 3u) != 0 &&
          memcmp(original_contiguous, f.contiguous, sizeof(original_contiguous)) == 0,
          "unaligned DMA guest VA wrote memory or called completion");
    fixture_destroy(&f);

    if (setup_bound_context(&f, &state, &bus, 0, 0x0Bu,
                            TEST_LOW_PHYS, 8u))
        return 1;
    f.unaligned_host_pointer = 1;
    uint8_t original_low[TEST_LOW_BYTES];
    memcpy(original_low, f.low_ram, sizeof(original_low));
    CHECK(nv2a_semaphore_method(&state, &bus, 0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0x99AABBCCu, &written),
          "unaligned DMA-host release method not recognized");
    CHECK(!written && f.guest_pointer_calls == 1 && f.sync_calls == 0 &&
          (f.last_guest_va & 3u) == 0 &&
          memcmp(original_low, f.low_ram, sizeof(original_low)) == 0,
          "unaligned DMA host pointer wrote memory or called completion");
    fixture_destroy(&f);
    return 0;
}

static int test_sync_failure_does_not_publish(void)
{
    Fixture f;
    Nv2aSemaphoreState state;
    Nv2aSemaphoreBus bus;
    int written = 0;

    if (setup_bound_context(&f, &state, &bus, 0, 0x0Bu,
                            TEST_LOW_PHYS, 8u))
        return 1;
    store_le32(f.low_ram + 8, 0x55667788u);
    f.expected_before_sync = 0x55667788u;
    f.sync_ok = 0;

    CHECK(nv2a_semaphore_method(&state, &bus, 0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0xCAFEBABEu, &written),
          "sync-failure release method not recognized");
    CHECK(!written && f.sync_calls == 1 &&
          f.observed_before_sync == f.expected_before_sync &&
          load_le32(f.low_ram + 8) == f.expected_before_sync,
          "failed backend synchronization published the guest semaphore");
    fixture_destroy(&f);
    return 0;
}

static int test_null_sync_is_synchronous_success(void)
{
    Fixture f;
    Nv2aSemaphoreState state = {0};
    Nv2aSemaphoreBus bus;
    int written = 0;

    fixture_init(&f);
    CHECK(f.aperture != NULL, "allocating software-sync fixture");
    bus = bus_for(&f);
    bus.sync_before_release = NULL;
    state.override_guest_va = TEST_LOW_PHYS + 20u;
    store_le32(f.low_ram + 20u, 0x01234567u);
    CHECK(nv2a_semaphore_method(&state, &bus, 0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0x76543210u, &written),
          "synchronous release method not recognized");
    CHECK(written && f.sync_calls == 0 &&
          load_le32(f.low_ram + 20u) == 0x76543210u,
          "null synchronous backend callback failed to publish");
    fixture_destroy(&f);
    return 0;
}

static int test_mixed_physical_range_rejected(void)
{
    Fixture f;
    uint32_t guest_va = 0;

    fixture_init(&f);
    CHECK(nv2a_semaphore_physical_to_guest_va(
              f.contiguous_hi - 2, 4, physical_is_contiguous, &f,
              &guest_va) == 0,
          "range crossing low-RAM/contiguous mapping boundary was accepted");
    CHECK(nv2a_semaphore_physical_to_guest_va(
              0x03FFFFFEu, 4, physical_is_contiguous, &f, &guest_va) == 0,
          "physical range crossing the 64 MiB bus boundary was accepted");
    fixture_destroy(&f);
    return 0;
}

static int test_legacy_override_preserved(void)
{
    Fixture f;
    Nv2aSemaphoreState state = {0};
    Nv2aSemaphoreBus bus;
    int written = 0;
    uint32_t target_offset = 20u;

    fixture_init(&f);
    CHECK(f.aperture != NULL, "allocating legacy override fixture");
    bus = bus_for(&f);
    state.override_guest_va = TEST_LOW_PHYS + target_offset;
    store_le32(f.low_ram + target_offset, 0xDEADBEEFu);
    f.expected_before_sync = 0xDEADBEEFu;
    CHECK(nv2a_semaphore_method(&state, &bus,
              0,
              NV2A_SEMAPHORE_METHOD_RELEASE, 0x76543210u, &written),
          "legacy target release method not recognized");
    CHECK(written && f.last_guest_va == TEST_LOW_PHYS + target_offset,
          "explicit target did not retain its direct guest-VA behavior");
    CHECK(f.sync_calls == 1 && f.observed_before_sync == 0xDEADBEEFu,
          "legacy target bypassed backend completion");
    CHECK(load_le32(f.low_ram + target_offset) == 0x76543210u,
          "legacy target was not written");
    fixture_destroy(&f);
    return 0;
}

int main(void)
{
    if (test_contiguous_release() || test_low_ram_release() ||
        test_dma_bounds_and_invalid_descriptors() ||
        test_physical_upper_boundary_negative_control() ||
        test_foreign_subchannels_are_ignored() ||
        test_unaligned_destinations_are_rejected() ||
        test_sync_failure_does_not_publish() ||
        test_null_sync_is_synchronous_success() ||
        test_mixed_physical_range_rejected() ||
        test_legacy_override_preserved())
        return 1;
    puts("PASS: Kelvin semaphore DMA release, mapping, bounds, and ordering");
    return 0;
}
