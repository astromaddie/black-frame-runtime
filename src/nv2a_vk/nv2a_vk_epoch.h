#ifndef NV2A_VK_EPOCH_H
#define NV2A_VK_EPOCH_H
#include <stdint.h>
#include <stdlib.h>

/* One byte per guest RAM word: no tag allocation can fail after title code
 * has used a pose. Slot 0 in the map means untagged. Caller serializes access.
 * Snapshot payloads are held separately and immutable while refs > 0. */
#define NVK_EPOCH_SLOTS 255
#define NVK_EPOCH_WORDS (64u * 1024u * 1024u / 4u)
typedef struct {
    uint8_t *tags;
    uint32_t refs[NVK_EPOCH_SLOTS];
} NvkEpochQueue;

static inline int nvk_epoch_key(uint32_t address, uint32_t *word)
{
    uint32_t physical = address & 0x0fffffffu;
    if ((physical & 3u) || physical >= 64u * 1024u * 1024u) return 0;
    *word = physical / 4u;
    return 1;
}

/* Reserve the producer reference before returning a usable hand pose. */
static inline int nvk_epoch_begin(NvkEpochQueue *q, int previous)
{
    if (previous >= 0 && previous < NVK_EPOCH_SLOTS && q->refs[previous])
        --q->refs[previous];
    if (!q->tags) q->tags = calloc(NVK_EPOCH_WORDS, 1);
    if (!q->tags) return -1;
    for (int i = 0; i < NVK_EPOCH_SLOTS; ++i)
        if (!q->refs[i]) { q->refs[i] = 1; return i; }
    return -1;
}

static inline int nvk_epoch_tag(NvkEpochQueue *q, int slot, uint32_t address)
{
    uint32_t word;
    if (!q->tags || slot < 0 || slot >= NVK_EPOCH_SLOTS || !q->refs[slot] ||
        !nvk_epoch_key(address, &word)) return 0;
    /* Rewriting the same not-yet-consumed word replaces its association just
     * as it replaces the command. Repeated tags cannot leak references. */
    unsigned old = q->tags[word];
    if (old) --q->refs[old - 1];
    q->tags[word] = (uint8_t)(slot + 1);
    ++q->refs[slot];
    return 1;
}

/* Caller copies the payload while still holding its lock, before reusing the
 * returned slot. The consumed word is cleared, so wrapping PBs do not reuse it. */
static inline int nvk_epoch_take(NvkEpochQueue *q, uint32_t address)
{
    uint32_t word;
    if (!q->tags || !nvk_epoch_key(address, &word)) return -1;
    unsigned value = q->tags[word];
    if (!value) return -1;
    q->tags[word] = 0;
    --q->refs[value - 1];
    return (int)value - 1;
}
#endif
