#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compile the real handoff implementation against deterministic MMIO/clock fixtures."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="xhci-handoff-") as directory:
    work = Path(directory)
    (work / "types.h").write_text("#include <stdint.h>\ntypedef uint8_t u8; typedef uint32_t u32; typedef int32_t s32;\n")
    (work / "errors.h").write_text("#define EINVAL 1\n#define ENODEV 4\n#define ETIMEDOUT 3\n")
    (work / "iomem.h").write_text('''#include <types.h>
u32 mmio_read32(const volatile void *p);
u8 mmio_read8(const volatile void *p);
void mmio_write32(u32 v, volatile void *p);
void mmio_write8(u8 v, volatile void *p);
''')
    (work / "timing.h").write_text('''#include <types.h>
struct clock;
u32 get_time(const struct clock *clock);
static inline int time_deadline_passed(u32 now, u32 deadline) { return (s32)(deadline - now) < 0; }
''')
    (work / "test.c").write_text(r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <xhci/xhci-handoff.h>
#include <errors.h>
#define xhci_bios_handoff(base, size) xhci_bios_handoff(NULL, base, size)
static u8 memory[256];
static u32 now, last_control;
static unsigned writes, polls, release_after;
static int requested, gone;
static void put(unsigned off, u32 v) {
    for (unsigned i = 0; i < 4; ++i) memory[off + i] = (u8)(v >> (8 * i));
}
static unsigned offset(const volatile void *p, unsigned size) {
    uintptr_t off = (uintptr_t)p - (uintptr_t)memory;
    assert(off <= sizeof(memory) - size);
    return (unsigned)off;
}
u32 mmio_read32(const volatile void *p) {
    unsigned off = offset(p, 4);
    if (off == 64 && requested) {
        if (gone) return UINT32_MAX;
        if (++polls >= release_after) memory[66] &= (u8)~1U;
    }
    u32 v = 0;
    for (unsigned i = 0; i < 4; ++i) v |= (u32)memory[off + i] << (8 * i);
    return v;
}
u8 mmio_read8(const volatile void *p) { return memory[offset(p, 1)]; }
void mmio_write8(u8 v, volatile void *p) {
    unsigned off = offset(p, 1);
    assert(off == 67 && (v & 1));
    assert((v & 254) == (memory[off] & 254));
    memory[off] = v; requested = 1; ++writes;
}
void mmio_write32(u32 v, volatile void *p) {
    assert(offset(p, 4) == 68);
    assert(!(memory[66] & 1) && (memory[67] & 1));
    last_control = v; ++writes;
}
u32 get_time(const struct clock *clock) { (void)clock; now += 100000; return now; }
static void reset(void) {
    memset(memory, 0, sizeof(memory));
    now = writes = polls = requested = gone = last_control = 0;
    release_after = 3;
    put(16, 16U << 16);
    put(64, 0xa4010001); /* BIOS-owned; preserve OS semaphore byte's reserved bits. */
    put(68, 0xe00fffff); /* All defined SMI enables, RW1C, RO shadows and RsvdP. */
}
int main(void) {
    reset(); assert(!xhci_bios_handoff(memory, sizeof(memory)));
    assert(writes == 2 && polls == 3 && memory[67] == 0xa5);
    assert(last_control == 0xe00e1feeU); /* Preserve reserved/status; all enables clear. */
    /* Repeat with OS ownership already held. */
    writes = polls = 0; assert(!xhci_bios_handoff(memory, sizeof(memory))); assert(writes == 2);
    /* Firmware idle still requires OS semaphore assertion. */
    reset(); memory[66] = 0; assert(!xhci_bios_handoff(memory, sizeof(memory))); assert(requested);
    reset(); release_after = 100; assert(xhci_bios_handoff(memory, sizeof(memory)) == -ETIMEDOUT);
    assert(writes == 1 && (memory[66] & 1));
    reset(); now = UINT32_MAX - 500000; release_after = 100;
    assert(xhci_bios_handoff(memory, sizeof(memory)) == -ETIMEDOUT && writes == 1);
    reset(); gone = 1; assert(xhci_bios_handoff(memory, sizeof(memory)) == -ENODEV && writes == 1);
    reset(); put(16, UINT32_MAX); assert(xhci_bios_handoff(memory, sizeof(memory)) == -ENODEV && !writes);
    reset(); put(16, 0); assert(!xhci_bios_handoff(memory, sizeof(memory)) && !writes);
    reset(); put(64, 2); assert(!xhci_bios_handoff(memory, sizeof(memory)) && !writes);
    reset(); put(16, 8U << 16); put(32, 0x802);
    assert(!xhci_bios_handoff(memory, sizeof(memory)) && writes == 2);
    reset(); put(16, 1U << 16); assert(xhci_bios_handoff(memory, sizeof(memory)) == -EINVAL && !writes);
    reset(); put(16, 64U << 16); assert(xhci_bios_handoff(memory, sizeof(memory)) == -EINVAL && !writes);
    reset(); assert(xhci_bios_handoff(memory, 68) == -EINVAL && !writes);
    reset(); put(64, 0xff02); assert(xhci_bios_handoff(memory, sizeof(memory)) == -EINVAL && !writes);
    reset(); assert(xhci_bios_handoff(memory, 19) == -EINVAL && !writes);
    assert(xhci_bios_handoff(NULL, 256) == -EINVAL);
    puts("xHCI firmware handoff tests passed");
}
''')
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined,address",
                    "-I" + str(work), "-I" + str(root / "xhci.device/include"),
                    str(root / "xhci.device/src/xhci/xhci-handoff.c"), str(work / "test.c"),
                    "-o", str(work / "test")], check=True)
    subprocess.run([str(work / "test")], check=True)
