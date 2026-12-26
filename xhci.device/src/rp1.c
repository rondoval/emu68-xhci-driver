// SPDX-License-Identifier: GPL-2.0-only
/*
 * rp1.c - the two xHCI controllers in the RP1, the I/O chip of a Pi 5 (rp1.h).
 *
 * Each is a Synopsys dwc3 with a node of its own below the RP1's in the device tree:
 *
 *     "reg"         its registers, at a 68k address once the buses above are walked
 *     "interrupts"  <line type> at the RP1, which is an interrupt controller itself;
 *                   interrupt.library's module for the RP1 knows how a line gets to the CPU
 *     "dma-ranges"  of the buses above: where the controller sees the Pi's RAM
 */
#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/devicetree_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#include <proto/devicetree.h>
#endif

#include <exec/libraries.h>

#include <debug.h>
#include <device.h>
#include <devtree.h>
#include <dma_mem.h>
#include <iomem.h>
#include <types.h>

#include <xhci/xhci.h>
#include <dwc3.h>
#include <rp1.h>

#define RP1_XHCI_COMPATIBLE "snps,dwc3"
#define RP1_XHCI_CONTROLLERS 2
#define DEVICETREE_CALLS_VERSION 2 /* devicetree.resource has the calls used here from this version on */

/* The names the controllers are claimed by, which the xhci.device of the first Emu68 for the
 * Pi 5 uses too: it and this driver never run the same one. */
static const char *const claimNames[RP1_XHCI_CONTROLLERS] = {"bcm2712-xhci-0", "bcm2712-xhci-1"};

/* A controller in the device tree */
struct rp1_xhci
{
	APTR node;
	UBYTE *registers;
};

/**
 * rp1_open_devicetree() - Open devicetree.resource, if it has the calls used here.
 * @SysBase: exec
 *
 * Return: the resource, or NULL.
 */
static APTR rp1_open_devicetree(struct ExecBase *SysBase)
{
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");

	if (DeviceTreeBase == NULL || ((const struct Library *)DeviceTreeBase)->lib_Version < DEVICETREE_CALLS_VERSION)
		return NULL;
	return DeviceTreeBase;
}

/**
 * rp1_find_controllers() - Find the controllers a driver may use.
 * @DeviceTreeBase: devicetree.resource, version 2
 * @found:          gets them, by ascending address of their registers
 *
 * The resource finds nodes in no particular order, and the units must not change places.
 *
 * Return: how many there are.
 */
static LONG rp1_find_controllers(APTR DeviceTreeBase, struct rp1_xhci found[RP1_XHCI_CONTROLLERS])
{
	LONG count = 0;
	APTR node = NULL;

	while (count < RP1_XHCI_CONTROLLERS &&
		   (node = DT_FindKeyByCompatible(node, (CONST_STRPTR)RP1_XHCI_COMPATIBLE)) != NULL)
	{
		APTR registers = NULL;
		if (DT_GetRegAddress(node, 0, &registers, NULL) != DTERR_OK)
			continue; /* not one the 68k reaches */

		LONG place = count++;
		for (; place > 0 && found[place - 1].registers > (UBYTE *)registers; place--)
			found[place] = found[place - 1];
		found[place] = (struct rp1_xhci){.node = node, .registers = registers};
	}
	return count;
}

/* Described in rp1.h */
LONG rp1_xhci_count(struct ExecBase *SysBase)
{
	struct rp1_xhci found[RP1_XHCI_CONTROLLERS];
	APTR DeviceTreeBase = rp1_open_devicetree(SysBase);

	return DeviceTreeBase != NULL ? rp1_find_controllers(DeviceTreeBase, found) : 0;
}

/**
 * rp1_find_window() - Find the RAM a controller reaches, and at which addresses.
 * @DeviceTreeBase: devicetree.resource, version 2
 * @node:           the controller's node
 * @ram:            the RAM there is
 * @highest:        the highest address the controller can use
 * @window:         gets the RAM it reaches
 *
 * The RP1 has the Pi's RAM twice: at offset 0x10_00000000, its address on the PCIe link to the
 * RP1, and once more at offset 0.  The first is what Linux uses and what this driver was tested
 * with.  The resource gives the ranges in no particular order, so the highest offset is taken.
 *
 * Return: FALSE if it reaches none of the RAM.
 */
static BOOL rp1_find_window(APTR DeviceTreeBase, APTR node, const struct dma_mem_ctx *ram, bus_addr_t highest,
							struct dt_dma_window *window)
{
	struct DTDMARange range;
	BOOL found = FALSE;

	for (ULONG index = 0; DT_GetDMARange(node, index, &range) == DTERR_OK; index++)
	{
		const struct dt_dma_window candidate = {
			.start = range.start,
			.end = range.end,
			.offset = ((u64)range.offsetHigh << 32) | range.offsetLow,
		};
		struct dma_mem_ctx reached = *ram; /* dma_mem_limit() leaves what lies in the window */

		if ((!found || candidate.offset > window->offset) && dma_mem_limit(&reached, &candidate, highest))
		{
			*window = candidate;
			found = TRUE;
		}
	}
	return found;
}

/**
 * rp1_find_interrupt() - Find a controller's interrupt.
 * @unit:           the unit; gets the interrupt's line
 * @DeviceTreeBase: devicetree.resource, version 2
 * @node:           the controller's node
 *
 * Only interrupt.library has the RP1's lines: on an Emu68 with gic400.library alone there
 * is none.
 *
 * Return: 0, or -1.
 */
static s32 rp1_find_interrupt(struct XHCIUnit *unit, APTR DeviceTreeBase, APTR node)
{
	struct DTInterrupt found;

	if (xhci_open_interrupts(unit->device) != 0)
		return -1;
	if (unit->device->interrupts.interruptBase == NULL)
	{
		Kprintf("[rp1-xhci] %s: no %s %ld: this Emu68 is too old for the USB ports of a Pi 5\n", __func__,
				INTERRUPTNAME, (LONG)INTERRUPT_VERSION);
		return -1;
	}
	if (DT_GetKeyInterrupt(node, 0, &found) != DTERR_OK)
	{
		Kprintf("[rp1-xhci] %s: %s has no interrupt\n", __func__, DT_GetKeyName(node));
		return -1;
	}

	/* The resource's answer, in the form emu68-common's helpers take */
	const struct dt_interrupt interrupt = {
		.controller = found.controller, .specifier = (const __be32 *)found.specifier, .cells = found.cells};
	const LONG error = int_line_resolve(&unit->device->interrupts, DeviceTreeBase, &interrupt, &unit->irq_line);
	if (error != INTERR_OK)
	{
		Kprintf("[rp1-xhci] %s: interrupt.library does not know the interrupt of %s: error %ld\n", __func__,
				DT_GetKeyName(node), error);
		return -1;
	}
	return 0;
}

/* Described in rp1.h */
s32 unit_init_rp1_xhci(struct XHCIUnit *unit, LONG index, struct xhci_hccr **hccr, struct xhci_hcor **hcor,
					   struct dt_dma_window *window)
{
	struct ExecBase *SysBase = unit->sysBase;
	struct rp1_xhci found[RP1_XHCI_CONTROLLERS];
	APTR DeviceTreeBase = rp1_open_devicetree(SysBase);

	if (DeviceTreeBase == NULL || index >= rp1_find_controllers(DeviceTreeBase, found))
		return -1;

	APTR node = found[index].node;
	if (!hw_claim_take(SysBase, &unit->onboard_claim, (CONST_STRPTR)claimNames[index]))
	{
		Kprintf("[rp1-xhci] %s: %s is in use by another driver\n", __func__, claimNames[index]);
		return -1;
	}
	if (rp1_find_interrupt(unit, DeviceTreeBase, node) != 0)
		return -1;

	*hccr = (struct xhci_hccr *)found[index].registers;
	*hcor = (struct xhci_hcor *)(found[index].registers + HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));

	struct dma_mem_ctx ram;
	dma_mem_init(&ram, SysBase);
	if (!rp1_find_window(DeviceTreeBase, node, &ram, xhci_highest_bus_addr(*hccr), window))
	{
		Kprintf("[rp1-xhci] %s: %s reaches none of the RAM\n", __func__, DT_GetKeyName(node));
		return -1;
	}

	dwc3_apply_settings(DeviceTreeBase, node, found[index].registers);

	Kprintf("[rp1-xhci] %s: %s: hccr %lx hcor %lx interrupt %lu, DMA %08lx..%08lx at offset %08lx_%08lx\n", __func__,
			DT_GetKeyName(node), *hccr, *hcor, unit->irq_line.number, window->start, window->end,
			(ULONG)u64_hi32(window->offset), (ULONG)u64_lo32(window->offset));
	return 0;
}
