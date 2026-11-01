/* Production-path DSP56300 bootstrap, frame, MMIO, DMA and physical mapping. */
#define _GNU_SOURCE
#include "apu.h"
#include "apu_state.h"
#include "dsp/dsp_dma_regs.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

#define TEST_CONTIG_BASE 0x80000000u
#define TEST_PHYS_SIZE   0x04000000u
#define TEST_MAP_SIZE    ((size_t)TEST_CONTIG_BASE + TEST_PHYS_SIZE)
#define TEST_SGE_GP      0x1000u
#define TEST_SGE_EP      0x1800u
#define TEST_GP_PRAM0    0x2000u
#define TEST_GP_PRAM1    0x3000u
#define TEST_EP_PRAM0    0xa000u
#define TEST_EP_PRAM1    0xb000u
#define TEST_DMA_VALUE   0x00123456u
#define TEST_DSP_DELAY_NOPS 510u

static uint8_t *s_ram;

extern void xbox_ContiguousSetPhysicalRange(uint32_t lo, uint32_t hi);
extern void xbox_set_irq_line(uint32_t vector, int level);
extern uint32_t xbox_irq_lines(void);

static void fail(const char *message)
{
    fprintf(stderr, "FAIL: %s\n", message);
    exit(1);
}

static void check(bool condition, const char *message)
{
    if (!condition) {
        fail(message);
    }
}

static void store_le32_phys(uint32_t address, uint32_t value)
{
    uint8_t *p = apu_phys(address);
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static uint32_t raw_le32(uint32_t physical, bool contiguous_window)
{
    uint32_t value;
    const uint8_t *p = s_ram + (contiguous_window ? TEST_CONTIG_BASE : 0) +
                       physical;
    memcpy(&value, p, sizeof(value));
    return value;
}

static void raw_store_le32(uint32_t physical, bool contiguous_window,
                           uint32_t value)
{
    uint8_t *p = s_ram + (contiguous_window ? TEST_CONTIG_BASE : 0) +
                 physical;
    memcpy(p, &value, sizeof(value));
}

static uint32_t movep_imm_x(uint32_t peripheral)
{
    /* xemu's decoded form: movep #xxxxxx,x:pp; mode 0x34 is immediate. */
    return 0x00080000u | (1u << 15) | (1u << 14) |
           (0x34u << 8) | (1u << 7) | (peripheral & 0x3fu);
}

static void write_gp_mmio(MCPXAPUState *d, uint32_t offset, uint32_t value)
{
    mcpx_apu_mmio_write(d, 0x30000u + offset, value, 4);
}

static uint32_t read_gp_mmio(MCPXAPUState *d, uint32_t offset)
{
    return (uint32_t)mcpx_apu_mmio_read(d, 0x30000u + offset, 4);
}

static void write_ep_mmio(MCPXAPUState *d, uint32_t offset, uint32_t value)
{
    mcpx_apu_mmio_write(d, 0x50000u + offset, value, 4);
}

static uint32_t read_ep_mmio(MCPXAPUState *d, uint32_t offset)
{
    return (uint32_t)mcpx_apu_mmio_read(d, 0x50000u + offset, 4);
}

static void run_one_frame(MCPXAPUState *d,
                          float mixbins[NUM_MIXBINS][NUM_SAMPLES_PER_FRAME])
{
    qemu_mutex_lock(&d->lock);
    mcpx_apu_dsp_frame(d, mixbins);
    qemu_mutex_unlock(&d->lock);
}

static void write_gp_boot_program(uint32_t output_address,
                                  size_t delay_nops)
{
    const uint32_t program[] = {
        movep_imm_x(0x15), 0x00000100, /* DMA start block */
        movep_imm_x(0x14), 0x00000100, /* DMA next block */
        movep_imm_x(0x16), 0x00000001, /* run DMA */
        movep_imm_x(0x04), 0x00000001, /* signal command completion */
    };

    store_le32_phys(TEST_SGE_GP + 0, TEST_GP_PRAM0);
    store_le32_phys(TEST_SGE_GP + 8, TEST_GP_PRAM1);
    store_le32_phys(TEST_SGE_GP + 16, output_address);
    for (size_t i = 0; i < delay_nops; i++) {
        store_le32_phys(TEST_GP_PRAM0 + (uint32_t)i * 4, 0);
    }
    for (size_t i = 0; i < sizeof(program) / sizeof(program[0]); i++) {
        store_le32_phys(TEST_GP_PRAM0 + (uint32_t)(delay_nops + i) * 4,
                        program[i]);
    }
}

static void write_ep_boot_program(size_t delay_nops)
{
    const uint32_t program[] = {
        movep_imm_x(0x04), 0x00000001, /* signal a completed EP frame */
    };

    store_le32_phys(TEST_SGE_EP + 0, TEST_EP_PRAM0);
    store_le32_phys(TEST_SGE_EP + 8, TEST_EP_PRAM1);
    for (size_t i = 0; i < delay_nops; i++) {
        store_le32_phys(TEST_EP_PRAM0 + (uint32_t)i * 4, 0);
    }
    for (size_t i = 0; i < sizeof(program) / sizeof(program[0]); i++) {
        store_le32_phys(TEST_EP_PRAM0 + (uint32_t)(delay_nops + i) * 4,
                        program[i]);
    }
}

static void check_mmio_roundtrip(MCPXAPUState *d)
{
    write_gp_mmio( d, 0x340 * 4, 0x00102030);
    check(read_gp_mmio(d, 0x340 * 4) == 0x00102030,
          "GP X-memory MMIO did not round-trip");
    write_gp_mmio(d, NV_PAPU_GPMIXBUF + 7 * 4, 0x000abcde);
    check(read_gp_mmio(d, NV_PAPU_GPMIXBUF + 7 * 4) == 0x000abcde,
          "GP mixbuffer MMIO did not round-trip");
    write_gp_mmio(d, NV_PAPU_GPYMEM + 12 * 4, 0x00012345);
    check(read_gp_mmio(d, NV_PAPU_GPYMEM + 12 * 4) == 0x00012345,
          "GP Y-memory MMIO did not round-trip");
    write_gp_mmio(d, NV_PAPU_GPPMEM + 0x900 * 4, 0x00054321);
    check(read_gp_mmio(d, NV_PAPU_GPPMEM + 0x900 * 4) == 0x00054321,
          "GP P-memory MMIO did not round-trip");

    write_ep_mmio(d, 0x400 * 4, 0x000fedcb);
    check(read_ep_mmio(d, 0x400 * 4) == 0x000fedcb,
          "EP X-memory MMIO did not round-trip");
    write_ep_mmio(d, NV_PAPU_EPYMEM + 12 * 4, 0x0006789a);
    check(read_ep_mmio(d, NV_PAPU_EPYMEM + 12 * 4) == 0x0006789a,
          "EP Y-memory MMIO did not round-trip");
    write_ep_mmio(d, NV_PAPU_EPPMEM + 0x900 * 4, 0x00098765);
    check(read_ep_mmio(d, NV_PAPU_EPPMEM + 0x900 * 4) == 0x00098765,
          "EP P-memory MMIO did not round-trip");
}

static void configure_gp_dma(MCPXAPUState *d, uint32_t output_address,
                             size_t delay_nops)
{
    mcpx_apu_mmio_write(d, NV_PAPU_GPSADDR, TEST_SGE_GP, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_GPSMAXSGE, 2, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_GPFADDR, TEST_SGE_GP, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_GPFMAXSGE, 2, 4);
    write_gp_boot_program(output_address, delay_nops);

    /* DMA descriptor: transfer one 24-bit X word to scratch page 2. */
    write_gp_mmio( d, 0x100 * 4, NODE_POINTER_EOL);
    write_gp_mmio( d, 0x101 * 4,
                   NODE_CONTROL_DIRECTION | (0xfu << 5) | (2u << 10));
    write_gp_mmio( d, 0x102 * 4, 1);
    write_gp_mmio( d, 0x103 * 4, 0x200);
    write_gp_mmio( d, 0x104 * 4, 0);
    write_gp_mmio( d, 0x105 * 4, 0x2000);
    write_gp_mmio( d, 0x106 * 4, 0x0fff);
    write_gp_mmio( d, 0x200 * 4, TEST_DMA_VALUE);

    write_gp_mmio(d, NV_PAPU_GPRST, NV_PAPU_GPRST_GPRST);
    check(read_gp_mmio(d, NV_PAPU_GPRST) == NV_PAPU_GPRST_GPRST,
          "GP reset register did not retain reset state");
    write_gp_mmio(d, NV_PAPU_GPRST,
                  NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST);
    check(read_gp_mmio(d, NV_PAPU_GPRST) ==
              (NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST),
          "GP reset register did not release the DSP core");
    check(d->gp.dsp->core.pram[delay_nops] == movep_imm_x(0x15) &&
              d->gp.dsp->core.pram[delay_nops + 1] == 0x100,
          "GP bootstrap did not load the programmed SGE image");
}

static void configure_ep(MCPXAPUState *d, size_t delay_nops)
{
    mcpx_apu_mmio_write(d, NV_PAPU_EPSADDR, TEST_SGE_EP, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_EPSMAXSGE, 1, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_EPFADDR, TEST_SGE_EP, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_EPFMAXSGE, 1, 4);
    write_ep_boot_program(delay_nops);

    write_ep_mmio(d, NV_PAPU_EPRST, NV_PAPU_GPRST_GPRST);
    check(read_ep_mmio(d, NV_PAPU_EPRST) == NV_PAPU_GPRST_GPRST,
          "EP reset register did not retain reset state");
    write_ep_mmio(d, NV_PAPU_EPRST,
                  NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST);
    check(read_ep_mmio(d, NV_PAPU_EPRST) ==
              (NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST),
          "EP reset register did not release the DSP core");
    check(d->ep.dsp->core.pram[delay_nops] == movep_imm_x(0x04) &&
              d->ep.dsp->core.pram[delay_nops + 1] == 1,
          "EP bootstrap did not load the programmed SGE image");
}

static void run_dma_case(uint32_t output_address, uint32_t range_lo,
                         uint32_t range_hi, bool expect_contiguous)
{
    const uint32_t physical = output_address & 0x03ffffffu;
    const uint32_t sentinel = 0xa5a55a5au;
    const uint32_t untouched = 0x5aa5a55au;
    MCPXAPUState *d;
    float mixbins[NUM_MIXBINS][NUM_SAMPLES_PER_FRAME] = { { 0 } };

    xbox_ContiguousSetPhysicalRange(range_lo, range_hi);
    raw_store_le32(physical, false, sentinel);
    raw_store_le32(physical, true, untouched);

    d = mcpx_apu_init_standalone(s_ram);
    check(d != NULL, "APU initialization failed");
    check(d->gp.dsp != NULL && d->ep.dsp != NULL,
          "GP/EP DSP core initialization failed");

    check_mmio_roundtrip(d);
    configure_ep(d, TEST_DSP_DELAY_NOPS);
    configure_gp_dma(d, output_address, TEST_DSP_DELAY_NOPS);

    /* Same production frame helper the APU thread calls from se_frame(). */
    run_one_frame(d, mixbins);

    check(raw_le32(physical, expect_contiguous) == TEST_DMA_VALUE,
          "DSP DMA did not write the selected guest physical view");
    check(raw_le32(physical, !expect_contiguous) ==
              (expect_contiguous ? sentinel : untouched),
          "DSP DMA changed the wrong physical alias");
    check(d->gp.dsp->core.pc == TEST_DSP_DELAY_NOPS + 8 &&
              d->gp.dsp->core.is_idle &&
              d->gp.dsp->core.cycle_count > 500 &&
              d->gp.dsp->save_cycles > 0,
          "GP DSP program did not execute through the completion peripheral");
    check(d->gp.dsp->dma.eol && !d->gp.dsp->dma.error,
          "GP DMA did not complete its end-of-list descriptor");
    check(d->ep.dsp->core.is_idle &&
              d->ep.dsp->core.pc == TEST_DSP_DELAY_NOPS + 2 &&
              d->ep.dsp->core.cycle_count > 500 &&
              d->ep.dsp->save_cycles > 0,
          "EP DSP program did not execute on its frame boundary");

    mcpx_apu_shutdown(d);
    xbox_ContiguousSetPhysicalRange(0, 0);
}

static void run_invalid_dma_case(void)
{
    const uint32_t output_address = 0x00009000u;
    const uint32_t sentinel = 0xa5a55a5au;
    const uint32_t xram_sentinel = 0x00654321u;
    const uint32_t count = 1025;
    MCPXAPUState *d;
    float mixbins[NUM_MIXBINS][NUM_SAMPLES_PER_FRAME] = { { 0 } };
    uint32_t dma_failures_before = g_dbg.gp.dma_failures;

    raw_store_le32(output_address, false, sentinel);
    d = mcpx_apu_init_standalone(s_ram);
    check(d != NULL, "APU initialization failed for invalid DMA test");

    mcpx_apu_mmio_write(d, NV_PAPU_GPSADDR, TEST_SGE_GP, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_GPSMAXSGE, 1, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_GPFADDR, TEST_SGE_EP, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_GPFMAXSGE, 0, 4);
    write_gp_boot_program(output_address, 0);
    store_le32_phys(TEST_SGE_EP, output_address);

    /* The first descriptor reads 4100 bytes from a one-page SGE mapping.
     * The next descriptor would write to a valid FIFO SGE if DMA continued. */
    write_gp_mmio(d, 0x100 * 4, 0x120);
    write_gp_mmio(d, 0x101 * 4, (0xfu << 5) | (2u << 10));
    write_gp_mmio(d, 0x102 * 4, count);
    write_gp_mmio(d, 0x103 * 4, 0x500);
    write_gp_mmio(d, 0x104 * 4, 0);
    write_gp_mmio(d, 0x105 * 4, 0);
    write_gp_mmio(d, 0x106 * 4, 0x1fff);

    write_gp_mmio(d, 0x120 * 4, NODE_POINTER_EOL);
    write_gp_mmio(d, 0x121 * 4,
                  NODE_CONTROL_DIRECTION | (2u << 10));
    write_gp_mmio(d, 0x122 * 4, 1);
    write_gp_mmio(d, 0x123 * 4, 0x300);
    write_gp_mmio(d, 0x124 * 4, 0);
    write_gp_mmio(d, 0x125 * 4, 0);
    write_gp_mmio(d, 0x126 * 4, 3);
    write_gp_mmio(d, NV_PAPU_GPOFBASE0, 0);
    write_gp_mmio(d, NV_PAPU_GPOFEND0, 4);
    write_gp_mmio(d, NV_PAPU_GPOFCUR0, 0);

    for (uint32_t i = 0; i < count; i++) {
        d->gp.dsp->core.xram[0x500 + i] = xram_sentinel;
    }
    d->gp.dsp->core.xram[0x300] = TEST_DMA_VALUE;

    write_gp_mmio(d, NV_PAPU_GPRST, NV_PAPU_GPRST_GPRST);
    write_gp_mmio(d, NV_PAPU_GPRST,
                  NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST);
    check(d->gp.dsp->bootstrapped,
          "valid SGE image did not bootstrap before DMA failure test");

    /* Permit bootstrap's two pages, then constrain the data transfer to one. */
    mcpx_apu_mmio_write(d, NV_PAPU_GPSMAXSGE, 0, 4);
    run_one_frame(d, mixbins);

    check(d->gp.dsp->dma.error &&
              (d->gp.dsp->dma.control & DMA_CONTROL_STOPPED) &&
              !(d->gp.dsp->dma.control & DMA_CONTROL_RUNNING),
          "invalid inbound SGE did not stop DMA and preserve its error");
    check(d->gp.dsp->dma.next_block == 0x120,
          "invalid inbound SGE advanced DMA beyond the next descriptor");
    check(!d->gp.dsp->dma.eol,
          "invalid inbound SGE reached an end-of-list descriptor");
    check(g_dbg.gp.dma_failures == dma_failures_before + 1 &&
              g_dbg.gp.last_error_next_block == 0x120,
          "invalid DMA was not recorded once in the debug root");
    check(d->gp.dsp->core.xram[0x500] == xram_sentinel &&
              d->gp.dsp->core.xram[0x500 + count - 1] == xram_sentinel,
          "failed inbound DMA consumed partial or stale staging data");
    check(raw_le32(output_address, false) == sentinel,
          "DMA executed the later FIFO descriptor after an SGE failure");

    mcpx_apu_shutdown(d);
}

static void run_invalid_bootstrap_case(void)
{
    const uint32_t output_address = 0x00009000u;
    const uint32_t sentinel = 0x5aa5a55au;
    const uint32_t stale_opcode = movep_imm_x(0x04);
    MCPXAPUState *d;
    float mixbins[NUM_MIXBINS][NUM_SAMPLES_PER_FRAME] = { { 0 } };
    uint32_t bootstrap_failures_before = g_dbg.gp.bootstrap_failures;

    raw_store_le32(output_address, false, sentinel);
    d = mcpx_apu_init_standalone(s_ram);
    check(d != NULL, "APU initialization failed for invalid bootstrap test");

    mcpx_apu_mmio_write(d, NV_PAPU_GPSADDR, TEST_SGE_GP, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_GPSMAXSGE, 0, 4);
    store_le32_phys(TEST_SGE_GP, TEST_GP_PRAM0);
    store_le32_phys(TEST_SGE_GP + 8, TEST_GP_PRAM1);
    store_le32_phys(TEST_GP_PRAM0, movep_imm_x(0x04));
    store_le32_phys(TEST_GP_PRAM0 + 4, 1);

    /* A pre-existing, harmless P image must remain unmodified when bootstrap
     * reads page zero but fails before the second required SGE page. */
    d->gp.dsp->core.pram[0] = stale_opcode;
    d->gp.dsp->core.pram[1] = 0;
    d->gp.dsp->core.pram[2] = movep_imm_x(0x04);
    d->gp.dsp->core.pram[3] = 1;

    write_gp_mmio(d, NV_PAPU_GPRST, NV_PAPU_GPRST_GPRST);
    write_gp_mmio(d, NV_PAPU_GPRST,
                  NV_PAPU_GPRST_GPRST | NV_PAPU_GPRST_GPDSPRST);

    check(!d->gp.dsp->bootstrapped && d->gp.dsp->dma.error &&
              d->gp.dsp->core.is_idle &&
              d->gp.dsp->core.pram[0] == stale_opcode &&
              d->gp.dsp->core.pram[1] == 0,
          "failed bootstrap committed a partial or stale program image");
    check(g_dbg.gp.bootstrap_failures == bootstrap_failures_before + 1,
          "failed bootstrap was not recorded in the debug root");

    run_one_frame(d, mixbins);
    check(d->gp.dsp->core.pc == 0 &&
              d->gp.dsp->core.cycle_count == 0 &&
              d->gp.dsp->core.is_idle &&
              !d->gp.dsp->bootstrapped,
          "DSP executed a partial or stale program after bootstrap failure");
    check(raw_le32(output_address, false) == sentinel,
          "failed bootstrap modified guest memory");

    mcpx_apu_shutdown(d);
}

static void run_irq_vector_case(uint32_t expected_vector, bool use_default)
{
    const uint32_t active_bit = 1u << expected_vector;
    MCPXAPUState *d;
    uint32_t lines;

    xbox_set_irq_line(5, 0);
    xbox_set_irq_line(6, 0);
    d = use_default ? mcpx_apu_init_standalone(s_ram) :
                      mcpx_apu_init_standalone_with_irq_vector(s_ram,
                                                               expected_vector);
    check(d != NULL, "APU initialization failed for IRQ vector test");
    check(d->irq_vector == expected_vector,
          "APU instance did not retain its selected IRQ vector");
    qemu_mutex_lock(&d->lock);
    mcpx_apu_dsp_reset(d);
    check(d->irq_vector == expected_vector,
          "DSP reset changed the APU instance's selected IRQ vector");

    mcpx_apu_mmio_write(d, NV_PAPU_IEN,
                        NV_PAPU_ISTS_GINTSTS | NV_PAPU_ISTS_FETINTSTS, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_FECTL,
                        NV_PAPU_FECTL_FEMETHMODE_TRAPPED, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_ISTS, 0, 4);
    lines = xbox_irq_lines();
    check((lines & active_bit) != 0 && (lines & ~active_bit) == 0,
          "APU interrupt assertion used the wrong kernel vector");

    mcpx_apu_mmio_write(d, NV_PAPU_IEN, 0, 4);
    mcpx_apu_mmio_write(d, NV_PAPU_ISTS, 0, 4);
    check((xbox_irq_lines() & active_bit) == 0,
          "APU interrupt deassertion left its selected vector active");
    qemu_mutex_unlock(&d->lock);

    mcpx_apu_shutdown(d);
}

int main(void)
{
    int flags = MAP_PRIVATE | MAP_ANONYMOUS;
    void *mapping;

#ifdef MAP_NORESERVE
    flags |= MAP_NORESERVE;
#endif
    setenv("RECOMP_AUDIO", "0", 1);
    mapping = mmap(NULL, TEST_MAP_SIZE, PROT_READ | PROT_WRITE, flags, -1, 0);
    if (mapping == MAP_FAILED) {
        perror("mmap guest RAM");
        return 2;
    }
    s_ram = mapping;

    check(mcpx_apu_init_standalone_with_irq_vector(s_ram, 32) == NULL,
          "out-of-range APU IRQ vector was accepted");

    run_dma_case(0x00005000u, 0x00005000u, 0x00006000u, true);
    run_dma_case(0x00007000u, 0x00005000u, 0x00006000u, false);
    run_dma_case(0x04005000u, 0x00005000u, 0x00006000u, false);
    run_invalid_dma_case();
    run_invalid_bootstrap_case();
    run_irq_vector_case(5, true);
    run_irq_vector_case(6, false);

    munmap(mapping, TEST_MAP_SIZE);
    puts("PASS: DSP bootstrap, GP/EP MMIO, instruction/DMA completion, reset, lifecycle, physical aliases, diagnostics, and IRQ vectors");
    return 0;
}
