/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * registers.h - included before each of the driver's sources in LogicDma: a
 * write to a register goes to the model of the controller (xhc.c), which acts
 * on it. A read needs no such help: the model keeps its registers in memory.
 */
#ifndef XHCI_LOGIC_REGISTERS_H
#define XHCI_LOGIC_REGISTERS_H

#include <iomem.h>

#include "xhc.h"

#undef mmio_write32
#define mmio_write32(value, address) xhc_write32((value), (volatile __le32 *)(address))

#endif /* XHCI_LOGIC_REGISTERS_H */
