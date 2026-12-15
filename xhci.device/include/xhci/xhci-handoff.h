/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef XHCI_HANDOFF_H
#define XHCI_HANDOFF_H

#include <types.h>

/* PCI BAR mapping and extent come from the public PCI library. */
s32 xhci_bios_handoff(volatile u8 *base, u32 size);

#endif
