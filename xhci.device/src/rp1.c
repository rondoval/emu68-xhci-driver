// SPDX-License-Identifier: GPL-2.0-only
/*
 * rp1.c - the two xHCI controllers in the RP1, the I/O chip of a Pi 5 (rp1.h).
 *
 * Each is a Synopsys dwc3 with a node of its own below the RP1's in the device tree:
 *
 *     "reg"         its registers, at a 68k address once the buses above are walked
 *     "interrupts"  <line type> at the RP1, which is an interrupt controller itself;
 *                   interrupt.library's module for the RP1 knows how a line gets to the CPU.
 *                   An Emu68 without that library says it in a node of its own, see below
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

#include <bits.h>
#include <byteorder.h>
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
 * rp1_find_controllers() - Find the controllers a driver may use.
 * @DeviceTreeBase: devicetree.resource
 * @found:          gets them, by ascending address of their registers
 *
 * The nodes come in no particular order, and the units must not change places.
 *
 * Return: how many there are.
 */
static LONG rp1_find_controllers(APTR DeviceTreeBase, struct rp1_xhci found[RP1_XHCI_CONTROLLERS])
{
	LONG count = 0;
	APTR node = NULL;

	while (count < RP1_XHCI_CONTROLLERS &&
		   (node = CDT_FindKeyByCompatible(DeviceTreeBase, node, (CONST_STRPTR)RP1_XHCI_COMPATIBLE, DT_STATUS_OKAY)) != NULL)
	{
		UBYTE *registers = CDT_GetRegAddress(DeviceTreeBase, node, 0);
		if (registers == NULL)
			continue; /* not one the 68k reaches */

		LONG place = count++;
		for (; place > 0 && found[place - 1].registers > registers; place--)
			found[place] = found[place - 1];
		found[place] = (struct rp1_xhci){.node = node, .registers = registers};
	}
	return count;
}

/* Described in rp1.h */
LONG rp1_xhci_count(struct ExecBase *SysBase)
{
	struct rp1_xhci found[RP1_XHCI_CONTROLLERS];
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");

	return DeviceTreeBase != NULL ? rp1_find_controllers(DeviceTreeBase, found) : 0;
}

/**
 * rp1_find_window() - Find the RAM a controller reaches, and at which addresses.
 * @DeviceTreeBase: devicetree.resource
 * @node:           the controller's node
 * @ram:            the RAM there is
 * @highest:        the highest address the controller can use
 * @window:         gets the RAM it reaches
 *
 * The RP1 has the Pi's RAM twice: at offset 0x10_00000000, its address on the PCIe link to the
 * RP1, and once more at offset 0.  The first is what Linux uses and what this driver was tested
 * with.  The windows come in no particular order, so the highest offset is taken.
 *
 * Return: FALSE if it reaches none of the RAM.
 */
static BOOL rp1_find_window(APTR DeviceTreeBase, APTR node, const struct dma_mem_ctx *ram, bus_addr_t highest,
							struct dt_dma_window *window)
{
	struct dt_dma_window candidate;
	BOOL found = FALSE;

	for (ULONG index = 0; CDT_GetDMARange(DeviceTreeBase, node, index, &candidate); index++)
	{
		struct dma_mem_ctx reached = *ram; /* dma_mem_limit() leaves what lies in the window */

		if ((!found || candidate.offset > window->offset) && dma_mem_limit(&reached, &candidate, highest))
		{
			*window = candidate;
			found = TRUE;
		}
	}
	return found;
}

/* ---- The interrupt without interrupt.library ---- */

/*
 * Emu68 26.0 has gic400.library alone, which knows the GIC's interrupts but not the RP1's lines.
 * Emu68 connects each line of the RP1 to an interrupt of the GIC of its own, and says in a
 * node which ones the two controllers have:
 *
 *     /emu68/bcm2712-xhci
 *         "reg"       <address size> of each controller's registers, at their 68k address
 *         "gic-irqs"  the number of each one's interrupt at the GIC, in the same order
 *
 * It sets their lines up so that the RP1 sends one interrupt and then waits for an acknowledge.
 * That is for a line that rings on a level.  These ring on an edge, as the device tree says, and
 * this driver does not acknowledge: rp1_free_line() switches that mode off, as
 * interrupt.library's module for the RP1 does.
 */
#define RP1_LEGACY_NODE "/emu68/bcm2712-xhci"
#define RP1_LEGACY_REG_CELLS 2U /* <address size> */

/* The RP1's interrupt block: where it is among the RP1's peripherals, and its registers, one
 * for each line.  It has two more copies of them: a 1 written to the first sets a bit and
 * leaves the others, a 1 written to the second clears it.  Linux: drivers/mfd/rp1.c */
#define RP1_INTC_BLOCK 0x108000UL
#define RP1_INTC_BYTES 0x1000UL
#define RP1_INTC_LINES 64U
#define RP1_INTC_LINE(line) (0x008UL + 4UL * (line))
#define RP1_INTC_SET 0x800UL
#define RP1_INTC_CLEAR 0xC00UL
#define RP1_LINE_ENABLE BIT(0)	   /* the line sends its interrupts to the GIC */
#define RP1_LINE_ACK BIT(2)		   /* the acknowledge */
#define RP1_LINE_ACK_ENABLE BIT(3) /* after an interrupt, wait for it */

/* The RP1's interrupt specifier in the device tree: <line type> */
#define RP1_SPECIFIER_CELLS 2U
#define RP1_TYPE_EDGE_RISING 1U

#define RP1_ADDRESS_CELLS_DEFAULT 2U /* the Devicetree Specification's, without "#address-cells" */

/**
 * rp1_find_gic_number() - Find a controller's interrupt at the GIC.
 * @DeviceTreeBase: devicetree.resource
 * @registers:      the controller's registers
 * @number:         gets the interrupt's number
 *
 * Return: FALSE if Emu68 does not say.
 */
static BOOL rp1_find_gic_number(APTR DeviceTreeBase, const UBYTE *registers, ULONG *number)
{
	APTR key = DT_OpenKey((CONST_STRPTR)RP1_LEGACY_NODE);
	if (key == NULL)
		return FALSE;

	APTR reg = DT_FindProperty(key, (CONST_STRPTR) "reg");
	APTR irqs = DT_FindProperty(key, (CONST_STRPTR) "gic-irqs");
	BOOL found = FALSE;

	if (reg != NULL && irqs != NULL)
	{
		const __be32 *blocks = DT_GetPropValue(reg);
		const __be32 *numbers = DT_GetPropValue(irqs);
		const ULONG block_count = DT_GetPropLen(reg) / (RP1_LEGACY_REG_CELLS * sizeof(__be32));
		const ULONG number_count = DT_GetPropLen(irqs) / sizeof(__be32);

		for (ULONG i = 0; i < block_count && i < number_count && !found; i++)
		{
			found = be32(blocks[i * RP1_LEGACY_REG_CELLS]) == (ULONG)registers;
			if (found)
				*number = be32(numbers[i]);
		}
	}
	DT_CloseKey(key);
	return found;
}

/**
 * rp1_free_line() - Let a line of the RP1 send each of its interrupts, with no acknowledge.
 * @DeviceTreeBase: devicetree.resource
 * @interrupt:      the line, from the device tree
 *
 * The controller's own interrupts are still off here, so nothing rings before the server is there.
 *
 * Return: FALSE if it is no line of the RP1's that rings on an edge, or the 68k does not reach
 * the RP1's interrupt block.
 */
static BOOL rp1_free_line(APTR DeviceTreeBase, const struct dt_interrupt *interrupt)
{
	if (interrupt->cells != RP1_SPECIFIER_CELLS || be32(interrupt->specifier[1]) != RP1_TYPE_EDGE_RISING)
		return FALSE;

	/* The block has no node.  Its place counts from the start of the RP1's peripherals, which is
	 * the first address in the "ranges" of the RP1's node */
	APTR rp1 = interrupt->controller;
	APTR ranges = DT_FindProperty(rp1, (CONST_STRPTR) "ranges");
	const u32 cells = CDT_GetPropULONG(DeviceTreeBase, rp1, "#address-cells", RP1_ADDRESS_CELLS_DEFAULT);
	const u32 line = be32(interrupt->specifier[0]);
	if (ranges == NULL || DT_GetPropLen(ranges) < cells * sizeof(__be32) || line >= RP1_INTC_LINES)
		return FALSE;

	const u64 peripherals = CDT_ReadCells(DT_GetPropValue(ranges), cells);
	UBYTE *block = CDT_GetBusAddress(DeviceTreeBase, rp1, peripherals + RP1_INTC_BLOCK, RP1_INTC_BYTES);
	if (block == NULL)
		return FALSE;

	mmio_write32(RP1_LINE_ACK_ENABLE, block + RP1_INTC_CLEAR + RP1_INTC_LINE(line));
	/* The acknowledge is for an interrupt that an earlier driver left without one */
	mmio_write32(RP1_LINE_ACK | RP1_LINE_ENABLE, block + RP1_INTC_SET + RP1_INTC_LINE(line));
	return TRUE;
}

/* ---- The interrupt ---- */

/**
 * rp1_find_interrupt() - Find a controller's interrupt.
 * @unit:           the unit; gets the interrupt's line
 * @DeviceTreeBase: devicetree.resource
 * @controller:     the controller
 *
 * interrupt.library has the RP1's lines.  gic400.library, on an Emu68 without the other, has
 * the GIC's interrupt that a line is connected to.
 *
 * Return: 0, or -1.
 */
static s32 rp1_find_interrupt(struct XHCIUnit *unit, APTR DeviceTreeBase, const struct rp1_xhci *controller)
{
	struct dt_interrupt interrupt;

	if (xhci_open_interrupts(unit->device) != 0)
		return -1;
	if (!CDT_GetInterrupt(DeviceTreeBase, controller->node, 0, &interrupt))
	{
		Kprintf("[rp1-xhci] %s: %s has no interrupt\n", __func__, DT_GetKeyName(controller->node));
		return -1;
	}

	if (unit->device->interrupts.interruptBase == NULL)
	{
		if (!rp1_find_gic_number(DeviceTreeBase, controller->registers, &unit->irq_line.number) ||
			!rp1_free_line(DeviceTreeBase, &interrupt))
		{
			Kprintf("[rp1-xhci] %s: no %s %ld, and Emu68 does not give the GIC's interrupt of %s\n", __func__,
					INTERRUPTNAME, (LONG)INTERRUPT_VERSION, DT_GetKeyName(controller->node));
			return -1;
		}
		unit->irq_line.flags = INTF_EDGE;
		return 0;
	}

	const LONG error = int_line_resolve(&unit->device->interrupts, DeviceTreeBase, &interrupt, &unit->irq_line);
	if (error != INTERR_OK)
	{
		Kprintf("[rp1-xhci] %s: interrupt.library does not know the interrupt of %s: error %ld\n", __func__,
				DT_GetKeyName(controller->node), error);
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
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");

	if (DeviceTreeBase == NULL || index >= rp1_find_controllers(DeviceTreeBase, found))
		return -1;

	APTR node = found[index].node;
	if (!hw_claim_take(SysBase, &unit->onboard_claim, (CONST_STRPTR)claimNames[index]))
	{
		Kprintf("[rp1-xhci] %s: %s is in use by another driver\n", __func__, claimNames[index]);
		return -1;
	}
	if (rp1_find_interrupt(unit, DeviceTreeBase, &found[index]) != 0)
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
