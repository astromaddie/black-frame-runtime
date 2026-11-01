#include "nv2a_semaphore.h"

/* NV2A aperture offsets and fields, matching xemu's Kelvin RAMHT and
 * kelvin_dma_va implementation used by the original BLACK runtime. */
#define NV2A_PFIFO_BASE                 0x00002000u
#define NV2A_PFIFO_RAMHT                0x00000210u
#define NV2A_PFIFO_RAMHT_BASE_ADDRESS   0x000001F0u
#define NV2A_PFIFO_RAMHT_SIZE           0x00030000u
#define NV2A_PFIFO_PUSH1                0x00001204u
#define NV2A_PFIFO_PUSH1_CHID           0x0000001Fu
#define NV2A_PRAMIN                     0x00700000u
#define NV2A_PRAMIN_SIZE                0x00100000u
#define NV_DMA_ADJUST                   0xFFF00000u
#define NV_DMA_ADDRESS                  0xFFFFF000u
#define NV_RAMHT_INSTANCE               0x0000FFFFu
#define NV_RAMHT_STATUS                 0x80000000u
#define XBOX_PHYS_SIZE                  0x04000000u
#define XBOX_CONTIG_BASE                0x80000000u
#define SEMAPHORE_BYTES                 4u

static uint32_t read_le32(const volatile uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void write_le32(volatile uint8_t *p, uint32_t value)
{
#if defined(__BYTE_ORDER__) && defined(__ORDER_BIG_ENDIAN__) && \
    __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    value = ((value & 0x000000FFu) << 24)
          | ((value & 0x0000FF00u) << 8)
          | ((value & 0x00FF0000u) >> 8)
          | ((value & 0xFF000000u) >> 24);
#endif
    /* The device releases one DWORD atomically after prior GPU work retires. */
    *(volatile uint32_t *)(void *)p = value;
}

static int aperture_read32(const Nv2aSemaphoreBus *bus, uint32_t offset,
                           uint32_t *value)
{
    if (!bus || !bus->aperture || !value ||
        (uint64_t)offset + sizeof(uint32_t) > bus->aperture_size)
        return 0;
    *value = read_le32(bus->aperture + offset);
    return 1;
}

static int pramin_read32(const Nv2aSemaphoreBus *bus, uint32_t offset,
                         uint32_t *value)
{
    if ((uint64_t)offset + sizeof(uint32_t) > NV2A_PRAMIN_SIZE)
        return 0;
    return aperture_read32(bus, NV2A_PRAMIN + offset, value);
}

static int ramht_lookup(const Nv2aSemaphoreBus *bus, uint32_t handle,
                        uint32_t *instance)
{
    uint32_t ramht, push1, entry_handle, entry_context;
    uint32_t size_exp, table_size, table_base, chid, hash = 0, h;
    unsigned int bits, entry_count;
    uint64_t entry_offset;

    if (!aperture_read32(bus, NV2A_PFIFO_BASE + NV2A_PFIFO_RAMHT, &ramht) ||
        !aperture_read32(bus, NV2A_PFIFO_BASE + NV2A_PFIFO_PUSH1, &push1))
        return 0;

    size_exp = (ramht & NV2A_PFIFO_RAMHT_SIZE) >> 16;
    table_size = 1u << (size_exp + 12);
    table_base = ((ramht & NV2A_PFIFO_RAMHT_BASE_ADDRESS) >> 4) << 12;
    chid = push1 & NV2A_PFIFO_PUSH1_CHID;
    bits = size_exp + 11;
    if (bits < 4 || bits >= 32)
        return 0;
    entry_count = table_size / 8;

    for (h = handle; h; h >>= bits)
        hash ^= h & ((1u << bits) - 1u);
    hash ^= chid << (bits - 4);
    if (hash >= entry_count)
        return 0;

    entry_offset = (uint64_t)table_base + (uint64_t)hash * 8;
    if (entry_offset + 8 > NV2A_PRAMIN_SIZE ||
        !pramin_read32(bus, (uint32_t)entry_offset, &entry_handle) ||
        !pramin_read32(bus, (uint32_t)entry_offset + 4, &entry_context) ||
        entry_handle != handle || !(entry_context & NV_RAMHT_STATUS))
        return 0;

    *instance = (entry_context & NV_RAMHT_INSTANCE) << 4;
    return 1;
}

int nv2a_semaphore_physical_to_guest_va(
    uint32_t physical, size_t bytes,
    int (*physical_is_contiguous)(void *opaque, uint32_t physical),
    void *opaque, uint32_t *guest_va)
{
    int first, last;
    uint64_t end;

    if (!bytes || !guest_va || !physical_is_contiguous)
        return 0;
    end = (uint64_t)physical + bytes;
    if (end > XBOX_PHYS_SIZE)
        return 0;

    first = physical_is_contiguous(opaque, physical);
    last = physical_is_contiguous(opaque, (uint32_t)(end - 1));
    if (first != last)
        return 0;
    *guest_va = first ? XBOX_CONTIG_BASE + physical : physical;
    return 1;
}

static int dma_semaphore_guest_va(const Nv2aSemaphoreBus *bus,
                                 uint32_t context_handle, uint32_t offset,
                                 uint32_t *guest_va)
{
    uint32_t instance, flags, limit, frame;
    uint64_t base, physical;

    if (!ramht_lookup(bus, context_handle, &instance) ||
        !pramin_read32(bus, instance, &flags) ||
        !pramin_read32(bus, instance + 4, &limit) ||
        !pramin_read32(bus, instance + 8, &frame))
        return 0;

    /* NV097 semaphore offsets are inclusive in the DMA object limit. This
     * is the same `offset + bytes - 1 <= limit` rule as kelvin_dma_va(). */
    if ((uint64_t)offset + SEMAPHORE_BYTES - 1 > limit)
        return 0;

    base = (frame & NV_DMA_ADDRESS) | ((flags & NV_DMA_ADJUST) >> 20);
    physical = base + offset;
    if (physical + SEMAPHORE_BYTES > XBOX_PHYS_SIZE)
        return 0;
    return nv2a_semaphore_physical_to_guest_va(
        (uint32_t)physical, SEMAPHORE_BYTES,
        bus->physical_is_contiguous, bus->opaque, guest_va);
}

int nv2a_semaphore_method(Nv2aSemaphoreState *state,
                          const Nv2aSemaphoreBus *bus,
                          uint32_t subchannel, uint32_t method,
                          uint32_t parameter,
                          int *release_written)
{
    uint32_t guest_va;
    volatile uint8_t *destination;

    if (release_written)
        *release_written = 0;
    /* The current executor models the Kelvin class on subchannel zero.
     * Identical method numbers on other bound objects are not Kelvin state. */
    if (!state || subchannel != 0)
        return 0;

    switch (method) {
    case NV2A_SEMAPHORE_METHOD_CONTEXT_DMA:
        state->context_dma_handle = parameter;
        state->context_bound = 1;
        return 1;
    case NV2A_SEMAPHORE_METHOD_OFFSET:
        state->offset = parameter;
        return 1;
    case NV2A_SEMAPHORE_METHOD_RELEASE:
        break;
    default:
        return 0;
    }

    if (!bus || !bus->guest_pointer)
        return 1;

    /* Preserve the existing explicit title hook: it is already a guest VA,
     * and intentionally bypasses the DMA object's offset. */
    if (state->override_guest_va) {
        guest_va = state->override_guest_va;
        destination = bus->guest_pointer(bus->opaque, guest_va,
                                        SEMAPHORE_BYTES);
    } else {
        if (!state->context_bound ||
            !dma_semaphore_guest_va(bus, state->context_dma_handle,
                                    state->offset, &guest_va))
            return 1;
        destination = bus->guest_pointer(bus->opaque, guest_va,
                                        SEMAPHORE_BYTES);
    }
    if (!destination)
        return 1;
    if ((guest_va & (sizeof(uint32_t) - 1u)) != 0 ||
        ((uintptr_t)destination & (sizeof(uint32_t) - 1u)) != 0)
        return 1;

    /* A native backend must drain earlier draws before the CPU-visible
     * semaphore write lets the guest recycle memory or advance its fence. */
    if (bus->sync_before_release &&
        !bus->sync_before_release(bus->opaque))
        return 1;
    write_le32(destination, parameter);
    if (release_written)
        *release_written = 1;
    return 1;
}
