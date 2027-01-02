/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * registers.h - included before each of the driver's sources in LogicDma: a
 * write to a register goes to the model of the controller (xhc.c), which acts
 * on it. A read needs no such help: the model keeps its registers in memory.
 * It changes none of them while the driver waits for one, so one look is
 * enough, and a wait in vain ends at once.
 */
#ifndef XHCI_LOGIC_REGISTERS_H
#define XHCI_LOGIC_REGISTERS_H

#include <iomem.h>

#include "xhc.h"

#undef mmio_write32
#define mmio_write32(value, address) xhc_write32((value), (volatile __le32 *)(address))
#undef mmio_write8
#define mmio_write8(value, address) xhc_write8((value), (volatile UBYTE *)(address))

static inline u32 xhc_look(const struct clock *clock, volatile u32 *address, u32 mask, u32 want, u32 timeout_us)
{
    (void)clock;
    (void)mask;
    (void)want;
    (void)timeout_us;
    return mmio_read32(address);
}
#define mmio_poll_timeout xhc_look

#endif /* XHCI_LOGIC_REGISTERS_H */
