/*
 * QEMU MCPX Audio Processing Unit implementation
 *
 * Copyright (c) 2012 espes
 * Copyright (c) 2018-2019 Jannik Vogel
 * Copyright (c) 2019-2025 Matt Borgerson
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this library; if not, see <http://www.gnu.org/licenses/>.
 */

#include "../apu_state.h"
#include "../fpconv.h"
#include "dsp.h"
#include "dsp_cpu.h"
#include "dsp_dma.h"
#include "dsp_dma_regs.h"

#include <limits.h>
#include <stdlib.h>
#include <string.h>

/* Physical MCPX addresses are 26 bits. 0x04000000 is the runtime's tag for
 * physical addresses backed by low guest VA; untagged addresses use the
 * existing contiguous-arena resolver in apu_phys(). */
#define APU_PHYS_SIZE 0x04000000u
#define APU_PHYS_MASK 0x03ffffffu
#define APU_LOWVA_TAG 0x04000000u
#define APU_MAX_SGE_ENTRIES (APU_PHYS_SIZE / TARGET_PAGE_SIZE)
#define DSP_CYCLES_PER_SLICE 1000

static const int16_t ep_silence[256][2] = { { 0 } };

static void dma_set_error(MCPXAPUState *d, bool ep)
{
    DSPState *dsp = ep ? d->ep.dsp : d->gp.dsp;
    if (dsp) {
        dsp->dma.error = true;
        dsp->dma.control &= ~DMA_CONTROL_RUNNING;
        dsp->dma.control |= DMA_CONTROL_STOPPED;
    }
}

/* Keep a bounded error summary in the existing debug root so a failed DSP
 * bootstrap or DMA is visible without logging on every frame. */
static void record_dsp_error(DSPState *dsp, bool bootstrap)
{
    struct McpxApuDebugDsp *debug = dsp->is_gp ? &g_dbg.gp : &g_dbg.ep;
    if (bootstrap) {
        debug->bootstrap_failures++;
    } else {
        debug->dma_failures++;
    }
    debug->last_error_pc = dsp->core.pc;
    debug->last_error_next_block = dsp->dma.next_block;
    dsp->dma.error_reported = true;
}

/* Copy a bus-physical range through the same resolver used by the VP. Split
 * at guest-page boundaries so every physical page independently chooses its
 * low-RAM or contiguous-window mapping. */
static bool apu_copy_phys(uint32_t address, uint8_t *buffer, size_t len,
                          bool write_guest)
{
    uint32_t tag = address & APU_LOWVA_TAG;
    uint32_t phys = address & APU_PHYS_MASK;

    if (!g_apu_ram_ptr || (address & 0xf8000000u) != 0 ||
        len > (size_t)(APU_PHYS_SIZE - phys) || (!buffer && len)) {
        return false;
    }

    while (len) {
        size_t page_left = TARGET_PAGE_SIZE - (phys & (TARGET_PAGE_SIZE - 1));
        size_t chunk = len < page_left ? len : page_left;
        uint8_t *guest = apu_phys(tag | phys);
        if (write_guest) {
            memcpy(guest, buffer, chunk);
        } else {
            memcpy(buffer, guest, chunk);
        }
        phys += (uint32_t)chunk;
        buffer += chunk;
        len -= chunk;
    }
    return true;
}

static bool phys_read_le32(uint32_t address, uint32_t *value)
{
    uint8_t bytes[4];
    if (!apu_copy_phys(address, bytes, sizeof(bytes), false)) {
        return false;
    }
    *value = (uint32_t)bytes[0] |
             ((uint32_t)bytes[1] << 8) |
             ((uint32_t)bytes[2] << 16) |
             ((uint32_t)bytes[3] << 24);
    return true;
}

static bool scatter_gather_rw(MCPXAPUState *d, bool ep, uint32_t sge_base,
                              unsigned int max_sge, uint8_t *buffer,
                              uint32_t offset, size_t len, bool write_guest)
{
    uint32_t page_entry = offset / TARGET_PAGE_SIZE;
    uint32_t page_offset = offset % TARGET_PAGE_SIZE;

    if (max_sge >= APU_MAX_SGE_ENTRIES) {
        dma_set_error(d, ep);
        return false;
    }

    while (len) {
        uint64_t sge_addr = (uint64_t)sge_base + (uint64_t)page_entry * 8;
        uint32_t page_phys;
        size_t chunk = TARGET_PAGE_SIZE - page_offset;
        uint64_t transfer_phys;

        if (page_entry > max_sge || sge_addr > UINT32_MAX ||
            !phys_read_le32((uint32_t)sge_addr, &page_phys) ||
            (uint64_t)page_phys + page_offset > UINT32_MAX) {
            dma_set_error(d, ep);
            return false;
        }

        transfer_phys = (uint64_t)page_phys + page_offset;
        if (chunk > len) {
            chunk = len;
        }
        if (transfer_phys + chunk > (uint64_t)UINT32_MAX + 1 ||
            !apu_copy_phys((uint32_t)transfer_phys, buffer, chunk,
                           write_guest)) {
            dma_set_error(d, ep);
            return false;
        }

        buffer += chunk;
        len -= chunk;
        page_entry++;
        page_offset = 0;
    }

    return true;
}

static bool gp_scratch_rw(void *opaque, uint8_t *buffer, uint32_t addr,
                          size_t len, bool dir)
{
    MCPXAPUState *d = opaque;
    return scatter_gather_rw(d, false, d->regs[NV_PAPU_GPSADDR],
                             d->regs[NV_PAPU_GPSMAXSGE], buffer, addr, len,
                             dir);
}

static bool ep_scratch_rw(void *opaque, uint8_t *buffer, uint32_t addr,
                          size_t len, bool dir)
{
    MCPXAPUState *d = opaque;
    return scatter_gather_rw(d, true, d->regs[NV_PAPU_EPSADDR],
                             d->regs[NV_PAPU_EPSMAXSGE], buffer, addr, len,
                             dir);
}

static bool circular_scatter_gather_rw(MCPXAPUState *d, bool ep,
                                       uint32_t sge_base,
                                       unsigned int max_sge, uint8_t *buffer,
                                       uint32_t base, uint32_t end,
                                       uint32_t *current, size_t len,
                                       bool write_guest)
{
    uint32_t cur = *current;
    if (end <= base || cur >= end) {
        dma_set_error(d, ep);
        return false;
    }
    if (cur < base) {
        cur = base;
    }

    while (len) {
        size_t chunk = end - cur;
        if (chunk > len) {
            chunk = len;
        }
        if (!scatter_gather_rw(d, ep, sge_base, max_sge, buffer, cur, chunk,
                               write_guest)) {
            return false;
        }
        buffer += chunk;
        len -= chunk;
        cur += (uint32_t)chunk;
        if (cur == end) {
            cur = base;
        }
    }

    *current = cur;
    return true;
}

static bool gp_fifo_rw(void *opaque, uint8_t *buffer, unsigned int index,
                       size_t len, bool dir)
{
    MCPXAPUState *d = opaque;
    uint32_t base, end, cur, sge_base, max_sge;
    hwaddr cur_reg;

    if (dir) {
        if (index >= GP_OUTPUT_FIFO_COUNT) {
            dma_set_error(d, false);
            return false;
        }
        base = GET_MASK(d->regs[NV_PAPU_GPOFBASE0 + 0x10 * index],
                        NV_PAPU_GPOFBASE0_VALUE);
        end = GET_MASK(d->regs[NV_PAPU_GPOFEND0 + 0x10 * index],
                       NV_PAPU_GPOFEND0_VALUE);
        cur_reg = NV_PAPU_GPOFCUR0 + 0x10 * index;
    } else {
        if (index >= GP_INPUT_FIFO_COUNT) {
            dma_set_error(d, false);
            return false;
        }
        base = GET_MASK(d->regs[NV_PAPU_GPIFBASE0 + 0x10 * index],
                        NV_PAPU_GPOFBASE0_VALUE);
        end = GET_MASK(d->regs[NV_PAPU_GPIFEND0 + 0x10 * index],
                       NV_PAPU_GPOFEND0_VALUE);
        cur_reg = NV_PAPU_GPIFCUR0 + 0x10 * index;
    }
    cur = GET_MASK(d->regs[cur_reg], NV_PAPU_GPOFCUR0_VALUE);
    sge_base = d->regs[NV_PAPU_GPFADDR];
    max_sge = d->regs[NV_PAPU_GPFMAXSGE];

    if (!circular_scatter_gather_rw(d, false, sge_base, max_sge, buffer,
                                    base, end, &cur, len, dir)) {
        return false;
    }
    SET_MASK(d->regs[cur_reg], NV_PAPU_GPOFCUR0_VALUE, cur);
    return true;
}

static bool ep_sink_samples(MCPXAPUState *d, uint8_t *buffer, size_t len)
{
    if (d->monitor.point == MCPX_APU_DEBUG_MON_AC97) {
        return false;
    }
    if (d->monitor.point == MCPX_APU_DEBUG_MON_EP ||
        d->monitor.point == MCPX_APU_DEBUG_MON_GP_OR_EP) {
        if (len != sizeof(d->monitor.frame_buf)) {
            return false;
        }
        memcpy(d->monitor.frame_buf, buffer, len);
    }
    return true;
}

static bool ep_fifo_rw(void *opaque, uint8_t *buffer, unsigned int index,
                       size_t len, bool dir)
{
    MCPXAPUState *d = opaque;
    uint32_t base, end, cur, sge_base, max_sge;
    hwaddr cur_reg;

    if (dir) {
        if (index >= EP_OUTPUT_FIFO_COUNT) {
            dma_set_error(d, true);
            return false;
        }
        base = GET_MASK(d->regs[NV_PAPU_EPOFBASE0 + 0x10 * index],
                        NV_PAPU_GPOFBASE0_VALUE);
        end = GET_MASK(d->regs[NV_PAPU_EPOFEND0 + 0x10 * index],
                       NV_PAPU_GPOFEND0_VALUE);
        cur_reg = NV_PAPU_EPOFCUR0 + 0x10 * index;
    } else {
        if (index >= EP_INPUT_FIFO_COUNT) {
            dma_set_error(d, true);
            return false;
        }
        base = GET_MASK(d->regs[NV_PAPU_EPIFBASE0 + 0x10 * index],
                        NV_PAPU_GPOFBASE0_VALUE);
        end = GET_MASK(d->regs[NV_PAPU_EPIFEND0 + 0x10 * index],
                       NV_PAPU_GPOFEND0_VALUE);
        cur_reg = NV_PAPU_EPIFCUR0 + 0x10 * index;
    }
    cur = GET_MASK(d->regs[cur_reg], NV_PAPU_GPOFCUR0_VALUE);
    sge_base = d->regs[NV_PAPU_EPFADDR];
    max_sge = d->regs[NV_PAPU_EPFMAXSGE];

    if (dir && index == 0 && ep_sink_samples(d, buffer, len)) {
        if (len > sizeof(ep_silence)) {
            dma_set_error(d, true);
            return false;
        }
        buffer = (uint8_t *)ep_silence;
    }

    if (end > base && cur >= end) {
        cur = base + (cur - base) % (end - base);
    }
    if (!circular_scatter_gather_rw(d, true, sge_base, max_sge, buffer,
                                    base, end, &cur, len, dir)) {
        return false;
    }
    SET_MASK(d->regs[cur_reg], NV_PAPU_GPOFCUR0_VALUE, cur);
    return true;
}

static void processor_reset_write(DSPState *dsp, uint32_t old_value,
                                  uint32_t value)
{
    uint32_t enable = NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST;
    if ((value & enable) != enable) {
        dsp_reset(dsp);
    } else if ((old_value & enable) != enable) {
        if (!dsp_bootstrap(dsp)) {
            record_dsp_error(dsp, true);
        }
    }
}

static bool in_range(hwaddr addr, hwaddr start, hwaddr bytes)
{
    return addr >= start && addr - start < bytes;
}

static void run_dsp_frame(MCPXAPUState *d, DSPState *dsp)
{
    if (qatomic_read(&d->exiting)) {
        return;
    }

    dsp_start_frame(dsp);
    dsp->core.is_idle = false;
    dsp->core.cycle_count = 0;

    while (!dsp->core.is_idle && !qatomic_read(&d->exiting)) {
        dsp_run(dsp, DSP_CYCLES_PER_SLICE);
        if (dsp->dma.error && !dsp->dma.error_reported) {
            record_dsp_error(dsp, false);
        }
    }
}

static uint64_t processor_read(MCPXAPUState *d, bool ep, hwaddr addr,
                               unsigned int size)
{
    DSPState *dsp = ep ? d->ep.dsp : d->gp.dsp;
    uint32_t *regs = ep ? d->ep.regs : d->gp.regs;
    uint64_t value = 0;

    if (!dsp || size != 4 || (addr & 3) || addr >= 0x10000) {
        return 0;
    }

    if (ep) {
        if (in_range(addr, NV_PAPU_EPXMEM, 0xC00 * 4)) {
            value = dsp_read_memory(dsp, 'X', (addr - NV_PAPU_EPXMEM) / 4);
        } else if (in_range(addr, NV_PAPU_EPYMEM, 0x100 * 4)) {
            value = dsp_read_memory(dsp, 'Y', (addr - NV_PAPU_EPYMEM) / 4);
        } else if (in_range(addr, NV_PAPU_EPPMEM, 0x1000 * 4)) {
            value = dsp_read_memory(dsp, 'P', (addr - NV_PAPU_EPPMEM) / 4);
        } else {
            value = regs[addr];
        }
    } else {
        if (in_range(addr, NV_PAPU_GPXMEM, 0x1000 * 4)) {
            value = dsp_read_memory(dsp, 'X', (addr - NV_PAPU_GPXMEM) / 4);
        } else if (in_range(addr, NV_PAPU_GPMIXBUF, 0x400 * 4)) {
            value = dsp_read_memory(dsp, 'X',
                                    GP_DSP_MIXBUF_BASE +
                                    (addr - NV_PAPU_GPMIXBUF) / 4);
        } else if (in_range(addr, NV_PAPU_GPYMEM, 0x800 * 4)) {
            value = dsp_read_memory(dsp, 'Y', (addr - NV_PAPU_GPYMEM) / 4);
        } else if (in_range(addr, NV_PAPU_GPPMEM, 0x1000 * 4)) {
            value = dsp_read_memory(dsp, 'P', (addr - NV_PAPU_GPPMEM) / 4);
        } else {
            value = regs[addr];
        }
    }
    return value;
}

static void processor_write(MCPXAPUState *d, bool ep, hwaddr addr,
                            uint64_t value, unsigned int size)
{
    DSPState *dsp = ep ? d->ep.dsp : d->gp.dsp;
    uint32_t *regs = ep ? d->ep.regs : d->gp.regs;

    if (!dsp || size != 4 || (addr & 3) || addr >= 0x10000) {
        return;
    }

    if (ep) {
        if (in_range(addr, NV_PAPU_EPXMEM, 0xC00 * 4)) {
            dsp_write_memory(dsp, 'X', (addr - NV_PAPU_EPXMEM) / 4,
                             (uint32_t)value);
        } else if (in_range(addr, NV_PAPU_EPYMEM, 0x100 * 4)) {
            dsp_write_memory(dsp, 'Y', (addr - NV_PAPU_EPYMEM) / 4,
                             (uint32_t)value);
        } else if (in_range(addr, NV_PAPU_EPPMEM, 0x1000 * 4)) {
            dsp_write_memory(dsp, 'P', (addr - NV_PAPU_EPPMEM) / 4,
                             (uint32_t)value);
        } else if (addr == NV_PAPU_EPRST) {
            processor_reset_write(dsp, regs[NV_PAPU_EPRST], (uint32_t)value);
            regs[NV_PAPU_EPRST] = (uint32_t)value;
            d->ep_frame_div = 0;
        } else {
            regs[addr] = (uint32_t)value;
        }
    } else {
        if (in_range(addr, NV_PAPU_GPXMEM, 0x1000 * 4)) {
            dsp_write_memory(dsp, 'X', (addr - NV_PAPU_GPXMEM) / 4,
                             (uint32_t)value);
        } else if (in_range(addr, NV_PAPU_GPMIXBUF, 0x400 * 4)) {
            dsp_write_memory(dsp, 'X',
                             GP_DSP_MIXBUF_BASE +
                             (addr - NV_PAPU_GPMIXBUF) / 4,
                             (uint32_t)value);
        } else if (in_range(addr, NV_PAPU_GPYMEM, 0x800 * 4)) {
            dsp_write_memory(dsp, 'Y', (addr - NV_PAPU_GPYMEM) / 4,
                             (uint32_t)value);
        } else if (in_range(addr, NV_PAPU_GPPMEM, 0x1000 * 4)) {
            dsp_write_memory(dsp, 'P', (addr - NV_PAPU_GPPMEM) / 4,
                             (uint32_t)value);
        } else if (addr == NV_PAPU_GPRST) {
            processor_reset_write(dsp, regs[NV_PAPU_GPRST], (uint32_t)value);
            regs[NV_PAPU_GPRST] = (uint32_t)value;
        } else {
            regs[addr] = (uint32_t)value;
        }
    }
}

bool mcpx_apu_dsp_init(MCPXAPUState *d)
{
    d->gp.dsp = dsp_init(d, gp_scratch_rw, gp_fifo_rw);
    if (!d->gp.dsp) {
        fprintf(stderr, "[APU] Failed to initialize GP DSP core\n");
        return false;
    }
    d->gp.dsp->is_gp = true;
    d->gp.dsp->core.is_gp = true;
    for (int i = 0; i < DSP_PRAM_SIZE; i++) {
        d->gp.dsp->core.pram[i] = 0x00cacaca;
    }
    memset(d->gp.dsp->core.pram_opcache, 0,
           sizeof(d->gp.dsp->core.pram_opcache));

    d->ep.dsp = dsp_init(d, ep_scratch_rw, ep_fifo_rw);
    if (!d->ep.dsp) {
        fprintf(stderr, "[APU] Failed to initialize EP DSP core\n");
        dsp_destroy(d->gp.dsp);
        d->gp.dsp = NULL;
        return false;
    }
    d->ep.dsp->is_gp = false;
    d->ep.dsp->core.is_gp = false;
    for (int i = 0; i < DSP_PRAM_SIZE; i++) {
        d->ep.dsp->core.pram[i] = 0x00cacaca;
    }
    for (int i = 0; i < DSP_XRAM_SIZE; i++) {
        d->ep.dsp->core.xram[i] = 0x00cacaca;
    }
    for (int i = 0; i < DSP_YRAM_SIZE; i++) {
        d->ep.dsp->core.yram[i] = 0x00cacaca;
    }
    memset(d->ep.dsp->core.pram_opcache, 0,
           sizeof(d->ep.dsp->core.pram_opcache));

    d->gp.realtime = true;
    d->ep.realtime = true;
    return true;
}

void mcpx_apu_dsp_finalize(MCPXAPUState *d)
{
    if (!d) {
        return;
    }
    dsp_destroy(d->gp.dsp);
    dsp_destroy(d->ep.dsp);
    d->gp.dsp = NULL;
    d->ep.dsp = NULL;
}

void mcpx_apu_dsp_reset(MCPXAPUState *d)
{
    if (!d) {
        return;
    }
    memset(d->gp.regs, 0, sizeof(d->gp.regs));
    memset(d->ep.regs, 0, sizeof(d->ep.regs));
    if (d->gp.dsp) {
        dsp_reset(d->gp.dsp);
        memset(d->gp.dsp->core.pram_opcache, 0,
               sizeof(d->gp.dsp->core.pram_opcache));
    }
    if (d->ep.dsp) {
        dsp_reset(d->ep.dsp);
        memset(d->ep.dsp->core.pram_opcache, 0,
               sizeof(d->ep.dsp->core.pram_opcache));
    }
    d->ep_frame_div = 0;
}

uint64_t mcpx_apu_dsp_mmio_read(MCPXAPUState *d, bool ep, hwaddr addr,
                                unsigned int size)
{
    uint64_t value;
    if (!d) {
        return 0;
    }
    qemu_mutex_lock(&d->lock);
    value = processor_read(d, ep, addr, size);
    qemu_mutex_unlock(&d->lock);
    return value;
}

void mcpx_apu_dsp_mmio_write(MCPXAPUState *d, bool ep, hwaddr addr,
                             uint64_t value, unsigned int size)
{
    if (!d) {
        return;
    }
    qemu_mutex_lock(&d->lock);
    processor_write(d, ep, addr, value, size);
    qemu_mutex_unlock(&d->lock);
}

void mcpx_apu_dsp_execute_frame(
    MCPXAPUState *d,
    float mixbins[NUM_MIXBINS][NUM_SAMPLES_PER_FRAME])
{
    bool gp_enabled, ep_enabled;

    if (!d || !d->gp.dsp || !d->ep.dsp) {
        return;
    }

    /* VP output feeds the GP's X-space mixbuffer on every active APU frame,
     * even when host audio output is disabled. */
    for (int mixbin = 0; mixbin < NUM_MIXBINS; mixbin++) {
        uint32_t base = GP_DSP_MIXBUF_BASE + mixbin * NUM_SAMPLES_PER_FRAME;
        for (int sample = 0; sample < NUM_SAMPLES_PER_FRAME; sample++) {
            dsp_write_memory(d->gp.dsp, 'X', base + sample,
                             float_to_24b(mixbins[mixbin][sample]));
        }
    }

    gp_enabled = (d->gp.regs[NV_PAPU_GPRST] &
                  (NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST)) ==
                 (NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST);
    ep_enabled = (d->ep.regs[NV_PAPU_EPRST] &
                  (NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST)) ==
                 (NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST);

    if (gp_enabled && d->gp.dsp->bootstrapped) {
        run_dsp_frame(d, d->gp.dsp);
        g_dbg.gp.cycles = d->gp.dsp->core.cycle_count;
    }

    if (ep_enabled && d->ep.dsp->bootstrapped && d->ep_frame_div % 8 == 0) {
        run_dsp_frame(d, d->ep.dsp);
        g_dbg.ep.cycles = d->ep.dsp->core.cycle_count;
    }
}
