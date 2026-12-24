// SPDX-License-Identifier: GPL-2.0-only
#ifndef _XHCI_DWC3_H
#define _XHCI_DWC3_H

#include <exec/types.h>

/*
 * The dwc3 is the USB core Synopsys sells to chip makers; the RP1 has two.  Its
 * host side is an xHCI controller, and behind the xHCI registers it has registers
 * of its own that say how the core works.  The chip maker's choices for them are
 * properties of the core's device tree node.
 */

/*
 * Set up a core as its node asks.  @regs is the start of its registers, where the
 * xHCI ones start too.  Call it before the xHCI controller is started: a reset of
 * that controller keeps these settings.  A core of another generation, which has
 * other registers, is left alone.
 */
void dwc3_apply_settings(APTR DeviceTreeBase, APTR node, UBYTE *regs);

#endif /* _XHCI_DWC3_H */
