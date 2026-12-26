// SPDX-License-Identifier: GPL-2.0-only
#ifndef _XHCI_RP1_H
#define _XHCI_RP1_H

#include <exec/types.h>
#include <types.h>

struct ExecBase;
struct XHCIUnit;
struct xhci_hccr;
struct xhci_hcor;
struct dt_dma_window;

/*
 * The USB controllers of a Pi 5: the RP1, its I/O chip, holds two.  Everything about
 * them comes from the device tree, through the calls of devicetree.resource 2.0.  An
 * Emu68 without those calls, or whose tree has no 68k addresses, has none for us.
 *
 * emu68-xhci-driver-context and -legacy have the same rp1.c and rp1.h: change both.
 */

/* How many of the RP1's controllers a driver may use, 0 on any other machine.  They are
 * the first units; the PCI controllers follow. */
LONG rp1_xhci_count(struct ExecBase *SysBase);

/*
 * Find and claim controller @index, below rp1_xhci_count().  They count by the address of
 * their registers.  @unit gets the claim and the interrupt, the other arguments the
 * controller's registers and the RAM it reaches.  0, or -1; the claim is the caller's to
 * release in either case.
 */
s32 unit_init_rp1_xhci(struct XHCIUnit *unit, LONG index, struct xhci_hccr **hccr, struct xhci_hcor **hcor,
					   struct dt_dma_window *window);

#endif /* _XHCI_RP1_H */
