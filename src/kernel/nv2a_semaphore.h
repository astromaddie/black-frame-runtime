/* Kelvin DMA semaphore release decoding. */
#ifndef NV2A_SEMAPHORE_H
#define NV2A_SEMAPHORE_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t context_dma_handle;
    uint32_t offset;
    uint32_t override_guest_va;
    int context_bound;
} Nv2aSemaphoreState;

typedef struct {
    void *opaque;
    volatile const uint8_t *aperture; /* Starts at the NV2A aperture VA. */
    size_t aperture_size;
    volatile uint8_t *(*guest_pointer)(void *opaque, uint32_t guest_va,
                                       size_t bytes);
    int (*physical_is_contiguous)(void *opaque, uint32_t physical);
    int (*sync_before_release)(void *opaque);
} Nv2aSemaphoreBus;

enum {
    NV2A_SEMAPHORE_METHOD_CONTEXT_DMA = 0x01A4,
    NV2A_SEMAPHORE_METHOD_OFFSET = 0x1D6C,
    NV2A_SEMAPHORE_METHOD_RELEASE = 0x1D70,
};

/* The current executor treats only subchannel zero as Kelvin. Return 1 when
 * such a semaphore method was recognized, 0 otherwise. `release_written` is
 * set only after a valid aligned destination and successful synchronization. */
int nv2a_semaphore_method(Nv2aSemaphoreState *state,
                          const Nv2aSemaphoreBus *bus,
                          uint32_t subchannel, uint32_t method,
                          uint32_t parameter,
                          int *release_written);

/* Convert a physical DMA range to the guest VA used by this runtime. The
 * contiguous alias is used only when the whole range belongs to that arena;
 * mixed mappings are rejected. */
int nv2a_semaphore_physical_to_guest_va(
    uint32_t physical, size_t bytes,
    int (*physical_is_contiguous)(void *opaque, uint32_t physical),
    void *opaque, uint32_t *guest_va);

#endif
