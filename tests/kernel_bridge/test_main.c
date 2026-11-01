/*
 * The kernel bridge.
 *
 * A title does not call the kernel by name. Its indirect calls land on a
 * thunk table that xbox_kernel_bridge_init() has rewritten to synthetic VAs,
 * and kernel_thunk_dispatch turns each of those into a bridge_* function.
 * That is the path the runtime actually executes, and it is easy to leave
 * untested: bridge_* functions are static and read guest CPU state rather
 * than taking arguments, so they cannot be called directly.
 *
 * They are reachable all the same. recomp_lookup_kernel is not static: given
 * a buffer standing in for guest memory it selects the slot and hands back
 * the dispatcher. tests/kernel_directory uses the same seam for the directory
 * ABI; this one covers kernel memory ordinals.
 *
 * Checked here with ordinal 173, MmGetPhysicalAddress, which had two
 * implementations that disagreed -- the bridge translating through the
 * contiguous window and xbox_MmGetPhysicalAddress returning its argument
 * unchanged. The bridge now calls the latter, and that delegation is what
 * these checks pin: asserting only on xbox_MmGetPhysicalAddress leaves a
 * bridge that stops delegating entirely green.
 */
/* kernel.h brings the NT type vocabulary: <windows.h> on Windows, the
 * shim in platform/xbox_winnt.h elsewhere. Nothing below is
 * platform-specific. */
#include "kernel.h"
#include "xbox_memory_layout.h"   /* RECOMP_TLS */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Provided by the generated title; a regression harness has no title, and a
 * static archive resolves only what gets pulled in. Nothing here calls a
 * guest function. */
typedef void (*recomp_func_t)(void);
recomp_func_t recomp_lookup(uint32_t xbox_va);
recomp_func_t recomp_lookup(uint32_t xbox_va) { (void)xbox_va; return NULL; }
recomp_func_t recomp_lookup_manual(uint32_t xbox_va);
recomp_func_t recomp_lookup_manual(uint32_t xbox_va) { (void)xbox_va; return NULL; }

/* The seam, plus the guest CPU state the dispatcher reads and writes. */
extern recomp_func_t recomp_lookup_kernel(uint32_t xbox_va);
extern ptrdiff_t g_xbox_mem_offset;

static int failures;

static void check(int ok, const char *what, const char *detail)
{
    printf("  %-58s %s", what, ok ? "PASS" : "FAIL");
    if (!ok && detail) printf(" -- %s", detail);
    putchar('\n');
    if (!ok) failures++;
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);

    const uint32_t THUNK_VA = 0x10000, STACK_VA = 0x20000;
    struct lookbehind_case {
        uint32_t distance;
        uint32_t value;
        const char *name;
    };
    const struct lookbehind_case valid_lookbehind[] = {
        { 1, 0x80000034u, "ordinal 52" },
        { 3, 0x80000033u, "ordinal 51" },
        { 4, 0x80000005u, "ordinal 5" },
        { 14, 0x8000016Eu, "ordinal 366" },
        { 15, 0x80000176u, "ordinal 374" },
        { 16, 0x8000017Au, "ordinal 378" },
    };
    const struct lookbehind_case invalid_lookbehind[] = {
        { 5, 0x80000000u, "ordinal 0" },
        { 6, 0x8000016Fu, "null ordinal 367" },
        { 7, 0x80000175u, "null ordinal 373" },
        { 8, 0x8000017Bu, "ordinal 379" },
        /* These five marker-shaped dwords are from BLACK's XPP tail code.
         * Their high bit is x86 instruction/data, not a kernel import. */
        { 9, 0xD0E5E880u, "BLACK XPP code word 0xD0E5E880" },
        { 10, 0xFFFFF490u, "BLACK XPP code word 0xFFFFF490" },
        { 11, 0xE8CD8B57u, "BLACK XPP code word 0xE8CD8B57" },
        { 12, 0xFFFFC331u, "BLACK XPP code word 0xFFFFC331" },
        { 13, 0xE8530028u, "BLACK XPP code word 0xE8530028" },
    };
    unsigned short ordinal_remap[381] = { 0 };
    size_t n;

    uint8_t *mem = VirtualAlloc(NULL, 16 * 1024 * 1024,
                                MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
    check(mem != NULL, "guest memory stand-in allocated", NULL);
    if (!mem) {
        printf("\n%d failure(s); the rest needs guest memory.\n", failures);
        return 1;
    }
    g_xbox_mem_offset = (ptrdiff_t)mem;

    /* One import, in the form an XBE stores it: 0x80000000 | ordinal. */
    *(uint32_t *)(mem + THUNK_VA) = 0x80000000u | 173u;
    /* Synthetic XPP tail: keep real look-behind exports, including the
     * valid upper MmDbg ordinals, while leaving code-shaped dwords and
     * the kernel's null ordinal range untouched. */
    *(uint32_t *)(mem + THUNK_VA - 2 * 4) = 0; /* separator between runs */
    for (n = 0; n < sizeof(valid_lookbehind) / sizeof(valid_lookbehind[0]); n++)
        *(uint32_t *)(mem + THUNK_VA - valid_lookbehind[n].distance * 4)
            = valid_lookbehind[n].value;
    for (n = 0; n < sizeof(invalid_lookbehind) / sizeof(invalid_lookbehind[0]); n++)
        *(uint32_t *)(mem + THUNK_VA - invalid_lookbehind[n].distance * 4)
            = invalid_lookbehind[n].value;

    xbox_kernel_set_thunk_address(THUNK_VA, 1);
    xbox_kernel_bridge_init();

    for (n = 0; n < sizeof(valid_lookbehind) / sizeof(valid_lookbehind[0]); n++) {
        uint32_t va = THUNK_VA - valid_lookbehind[n].distance * 4;
        uint32_t patched = *(uint32_t *)(mem + va);
        char detail[160];
        snprintf(detail, sizeof detail,
                 "%s was not rewritten (value 0x%08X)",
                 valid_lookbehind[n].name, patched);
        check(patched != valid_lookbehind[n].value,
              "valid look-behind ordinal is patched", detail);
        snprintf(detail, sizeof detail,
                 "%s did not receive a synthetic dispatcher (0x%08X)",
                 valid_lookbehind[n].name, patched);
        check(recomp_lookup_kernel(patched) != NULL,
              "valid look-behind ordinal dispatches", detail);
    }

    check(*(uint32_t *)(mem + THUNK_VA - 2 * 4) == 0,
          "look-behind NULL separator is preserved", NULL);
    for (n = 0; n < sizeof(invalid_lookbehind) / sizeof(invalid_lookbehind[0]); n++) {
        uint32_t va = THUNK_VA - invalid_lookbehind[n].distance * 4;
        uint32_t unchanged = *(uint32_t *)(mem + va);
        char detail[160];
        snprintf(detail, sizeof detail,
                 "%s changed to 0x%08X", invalid_lookbehind[n].name, unchanged);
        check(unchanged == invalid_lookbehind[n].value,
              "invalid look-behind word is not patched", detail);
        check(recomp_lookup_kernel(unchanged) == NULL,
              "invalid look-behind word is not a synthetic thunk",
              invalid_lookbehind[n].name);
    }

    /* bridge_init rewrites the entry in place to a synthetic VA. */
    recomp_func_t fn = recomp_lookup_kernel(*(uint32_t *)(mem + THUNK_VA));
    check(fn != NULL, "ordinal 173 resolves to a bridge entry point",
          "the thunk entry was not rewritten to a synthetic VA");

    if (fn) {
        /* stdcall: the guest pushed a return address, then the argument. */
        uint32_t *sp = (uint32_t *)(mem + STACK_VA);
        sp[0] = 0xBEEF0001u;          /* guest return address */
        sp[1] = 0x80001000u;          /* inside the contiguous window */
        g_esp = STACK_VA;
        g_eax = 0xDEADBEEFu;
        fn();

        char detail[128];
        snprintf(detail, sizeof detail,
                 "bridge returned 0x%08X, expected 0x00001000", g_eax);
        check(g_eax == 0x00001000u,
              "ordinal 173 translates through the contiguous window", detail);

        /* And the argument must come off the guest stack. A wrong
         * stdcall_args_for_ordinal entry corrupts the caller's frame away
         * from the call, with nothing naming the ordinal. */
        snprintf(detail, sizeof detail, "esp is 0x%08X, expected 0x%08X",
                 g_esp, STACK_VA + 8);
        check(g_esp == STACK_VA + 8,
              "ordinal 173 pops its stdcall argument", detail);
    }

    /* Re-run the production scanner with a sparse per-title map. Unmapped
     * values retain identity; these cases prove remapping happens before
     * export-domain validation in the look-behind scan. */
    *(uint32_t *)(mem + 0x12000) = 0x80000000u | 173u;
    *(uint32_t *)(mem + 0x12000 - 4) = 0x80000000u | 379u;
    *(uint32_t *)(mem + 0x12000 - 8) = 0x80000000u | 5u;
    *(uint32_t *)(mem + 0x12000 - 12) = 0x80000000u | 380u;
    ordinal_remap[379] = 52; /* out-of-domain raw ordinal -> valid export */
    ordinal_remap[5] = 367;  /* valid raw ordinal -> null export slot */
    xbox_kernel_set_thunk_address(0x12000, 1);
    xbox_kernel_set_ordinal_remap(ordinal_remap,
                                  (int)(sizeof ordinal_remap / sizeof ordinal_remap[0]));
    xbox_kernel_bridge_init();

    {
        uint32_t remapped_valid = *(uint32_t *)(mem + 0x12000 - 4);
        check(remapped_valid != (0x80000000u | 379u),
              "remapped out-of-domain ordinal is patched", NULL);
        check(recomp_lookup_kernel(remapped_valid) != NULL,
              "remapped out-of-domain ordinal dispatches", NULL);
        check(*(uint32_t *)(mem + 0x12000 - 8) == (0x80000000u | 5u),
              "remapped valid ordinal to null remains untouched", NULL);
        check(*(uint32_t *)(mem + 0x12000 - 12) == (0x80000000u | 380u),
              "unmapped ordinal above export range remains untouched", NULL);
    }

    VirtualFree(mem, 0, MEM_RELEASE);
    printf("\n%d failure(s)\n", failures);
    return failures ? 1 : 0;
}
