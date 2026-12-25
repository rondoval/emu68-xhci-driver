// SPDX-License-Identifier: GPL-2.0-only
#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/pcie_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#define PCIE_BASE_NAME pcielibBase
#include <proto/pcie.h>
#endif

#include <exec/execbase.h>
#include <exec/types.h>
#include <errors.h>
#include <iomem.h>
#include <timing.h>
#include <types.h>

#include <debug.h>
#include <device.h>
#include <minlist.h>

#define __NOLIBBASE__
#include <devtree.h>

#include <libraries/pci_constants.h>
#include <libraries/openpci.h>
#include <libraries/pcie.h> /* PRM_DMAOffset, PRM_DMAWindow */
#include <libraries/pcitags.h>
#include <utility/tagitem.h>
#include <xhci/xhci.h>
#include <xhci/xhci-direct.h>
#include <dwc3.h>
#include <config.h>

/* The BCM2711's own controller, on the OTG port */
#define ONBOARD_XHCI_COMPATIBLE "generic-xhci"

/**
 * unit_init_onboard_xhci() - Find and claim the BCM2711's own controller.
 * @unit:   the unit; gets the claim and the interrupt
 * @hccr:   gets the capability registers
 * @hcor:   gets the operational registers
 * @window: gets the RAM the controller reaches, and at which addresses
 *
 * Return: 0, or -1.  The claim is the caller's to release in either case.
 */
static s32 unit_init_onboard_xhci(struct XHCIUnit *unit,
								  struct xhci_hccr **hccr,
								  struct xhci_hcor **hcor,
								  struct dt_dma_window *window)
{
	struct ExecBase *SysBase = unit->sysBase;
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");
	if (DeviceTreeBase == NULL)
	{
		Kprintf("[bcm-xhci] %s: Failed to open devicetree.resource\n", __func__);
		return -1;
	}

	/* Not one that is disabled, or reserved for something else */
	APTR key = DT_FindCompatible(DeviceTreeBase, NULL, (CONST_STRPTR)ONBOARD_XHCI_COMPATIBLE, DT_STATUS_OKAY);
	if (key == NULL)
	{
		Kprintf("[bcm-xhci] %s: no %s that a driver may take\n", __func__, ONBOARD_XHCI_COMPATIBLE);
		return -1;
	}

	/* another driver for this controller (xhci-legacy.device, or this one
	 * loaded twice) may run it: claimed by the node's name */
	if (!hw_claim_take(SysBase, &unit->onboard_claim, DT_GetKeyName(key)))
	{
		Kprintf("[bcm-xhci] %s: %s is in use by another driver\n", __func__, DT_GetKeyName(key));
		return -1;
	}

	*hccr = (struct xhci_hccr *)DT_GetBaseAddressVirtual(DeviceTreeBase, key, 0);
	if (*hccr == NULL)
	{
		Kprintf("[bcm-xhci] %s: Failed to get base address\n", __func__);
		return -1;
	}

	s32 irq = DT_GetInterrupt(DeviceTreeBase, key, 0);
	if (irq < 0)
	{
		Kprintf("[bcm-xhci] %s: Failed to get interrupt number\n", __func__);
		return -1;
	}
	unit->irq_line = (u32)irq;

	struct dma_mem_ctx ram;
	dma_mem_init(&ram, SysBase);
	if (!dma_mem_find_window(&ram, DeviceTreeBase, key, xhci_highest_bus_addr(*hccr), window))
	{
		Kprintf("[bcm-xhci] %s: the controller reaches none of the RAM\n", __func__);
		return -1;
	}

	*hcor = (struct xhci_hcor *)((uintptr_t)*hccr + HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));
	Kprintf("[bcm-xhci] %s: %s: hccr %lx hcor %lx irq %lu, DMA %08lx..%08lx at offset %08lx_%08lx\n",
			__func__, DT_GetKeyName(key), *hccr, *hcor, (ULONG)unit->irq_line, window->start, window->end,
			(ULONG)u64_hi32(window->offset), (ULONG)u64_lo32(window->offset));
	return 0;
}

/*
 * The Pi 5's I/O chip, the RP1, holds two xHCI controllers.  Emu68 lists them in
 * this node: "reg" has <68k address, size> for each, "gic-irqs" the GIC
 * interrupt of each, and "dma-hi" the high half of the addresses at which both
 * reach the Pi's RAM.
 */
#define EMU68_RP1_XHCI_NODE "/emu68/bcm2712-xhci"
#define EMU68_RP1_XHCI_REG_CELLS 2

/* The span Emu68 maps the RP1's peripherals into, from their start:
 * <CPU address (two cells)> <68k address> <size> */
#define EMU68_MMIO_NODE "/emu68/bcm2712-mmio"
#define EMU68_MMIO_RP1 "rp1"
#define EMU68_MMIO_CELLS 4

/* The RP1 sends its interrupt n as PCIe message n, which reaches the GIC as
 * interrupt RP1_GIC_IRQ_BASE + n.  A register for each says how it is sent. */
#define RP1_IRQ_CONFIG(n) (0x108008UL + 4UL * (n))
#define RP1_IRQ_BLOCK_END 0x109000UL /* of the registers and their set and clear copies */
#define RP1_NUM_IRQS 61UL
#define RP1_GIC_IRQ_BASE 160UL

/**
 * rp1_xhci_count() - How many of the RP1's controllers there are.
 *
 * They are the first units; the PCI controllers follow.
 *
 * Return: the count, 0 on a machine without an RP1.
 */
static LONG rp1_xhci_count(struct ExecBase *SysBase)
{
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");
	if (DeviceTreeBase == NULL)
		return 0;

	APTR key = DT_OpenKey((CONST_STRPTR)EMU68_RP1_XHCI_NODE);
	if (key == NULL)
		return 0;

	APTR reg = DT_FindProperty(key, (CONST_STRPTR) "reg");
	LONG count = reg ? (LONG)(DT_GetPropLen(reg) / (EMU68_RP1_XHCI_REG_CELLS * sizeof(__be32))) : 0;
	DT_CloseKey(key);
	return count;
}

/**
 * rp1_xhci_node() - The device tree node of one of the RP1's controllers.
 * @rp1_irq: the RP1's number of the controller's interrupt, which tells the two apart
 *
 * Return: the node, NULL if there is none.
 */
static APTR rp1_xhci_node(APTR DeviceTreeBase, u32 rp1_irq)
{
	APTR node = NULL;
	while ((node = DT_FindCompatible(DeviceTreeBase, node, (CONST_STRPTR) "snps,dwc3", DT_STATUS_OKAY)) != NULL)
	{
		struct dt_interrupt interrupt;
		if (DT_ResolveInterrupt(DeviceTreeBase, node, 0, &interrupt) && be32(interrupt.specifier[0]) == rp1_irq)
			break;
	}
	return node;
}

/**
 * unit_init_rp1_xhci() - Find and claim one of the RP1's controllers.
 * @unit:       the unit; gets the claim, the interrupt and its RP1 register
 * @index:      which controller, below rp1_xhci_count()
 * @hccr:       gets the capability registers
 * @hcor:       gets the operational registers
 * @dma_offset: gets what the controller adds to an address in RAM
 *
 * Return: 0, or -1.
 */
static s32 unit_init_rp1_xhci(struct XHCIUnit *unit, LONG index,
							  struct xhci_hccr **hccr,
							  struct xhci_hcor **hcor,
							  bus_addr_t *dma_offset)
{
	struct ExecBase *SysBase = unit->sysBase;
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");
	if (DeviceTreeBase == NULL)
		return -1;

	APTR key = DT_OpenKey((CONST_STRPTR)EMU68_RP1_XHCI_NODE);
	APTR reg = DT_FindProperty(key, (CONST_STRPTR) "reg");
	APTR irqs = DT_FindProperty(key, (CONST_STRPTR) "gic-irqs");
	APTR dma_hi = DT_FindProperty(key, (CONST_STRPTR) "dma-hi");
	DT_CloseKey(key);
	APTR mmio = DT_OpenKey((CONST_STRPTR)EMU68_MMIO_NODE);
	APTR rp1 = mmio ? DT_FindProperty(mmio, (CONST_STRPTR)EMU68_MMIO_RP1) : NULL;
	if (mmio)
		DT_CloseKey(mmio);

	if (irqs == NULL || DT_GetPropLen(irqs) < ((ULONG)index + 1) * sizeof(__be32) ||
		dma_hi == NULL || DT_GetPropLen(dma_hi) != sizeof(__be32) ||
		rp1 == NULL || DT_GetPropLen(rp1) != EMU68_MMIO_CELLS * sizeof(__be32))
	{
		Kprintf("[rp1-xhci] %s: Emu68 gives no interrupt, DMA address or RP1 registers for controller %ld\n", __func__, index);
		return -1;
	}

	const u32 irq = be32(((const __be32 *)DT_GetPropValue(irqs))[index]);
	const __be32 *span = DT_GetPropValue(rp1);
	const u32 rp1_irq = irq - RP1_GIC_IRQ_BASE;
	if (irq < RP1_GIC_IRQ_BASE || rp1_irq >= RP1_NUM_IRQS || be32(span[3]) < RP1_IRQ_BLOCK_END)
	{
		Kprintf("[rp1-xhci] %s: interrupt %lu is not one of the RP1's\n", __func__, (ULONG)irq);
		return -1;
	}

	/* The names the Pi 5 beta's own xhci.device claims them by */
	CONST_STRPTR name = (CONST_STRPTR)(index == 0 ? "bcm2712-xhci-0" : "bcm2712-xhci-1");
	if (!hw_claim_take(SysBase, &unit->onboard_claim, name))
	{
		Kprintf("[rp1-xhci] %s: %s is in use by another driver\n", __func__, name);
		return -1;
	}

	unit->irq_line = irq;
	*dma_offset = (bus_addr_t)be32(*(const __be32 *)DT_GetPropValue(dma_hi)) << 32;
	unit->rp1_irq_config = (UBYTE *)be32(span[2]) + RP1_IRQ_CONFIG(rp1_irq);
	*hccr = (struct xhci_hccr *)be32(((const __be32 *)DT_GetPropValue(reg))[index * EMU68_RP1_XHCI_REG_CELLS]);
	*hcor = (struct xhci_hcor *)((uintptr_t)*hccr + HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));

	APTR node = rp1_xhci_node(DeviceTreeBase, rp1_irq);
	if (node != NULL)
		dwc3_apply_settings(DeviceTreeBase, node, (UBYTE *)*hccr);
	else
		Kprintf("[rp1-xhci] %s: no device tree node for controller %ld, its settings stay as they are\n", __func__, index);

	Kprintf("[rp1-xhci] %s: controller %ld: hccr %lx hcor %lx irq %lu irq_config %lx dma offset %08lx_%08lx\n",
			__func__, index, *hccr, *hcor, (ULONG)irq, unit->rp1_irq_config,
			(ULONG)u64_hi32(*dma_offset), (ULONG)u64_lo32(*dma_offset));
	return 0;
}

static BOOL pcie_xhci_is_supported(struct Library *pcielibBase, struct pci_dev *pd)
{
#ifndef DEBUG
	(void)pcielibBase; /* only used by the debug PCI-config reads below */
#endif
	Kprintf("[xhci] %s: Device Info:\n", __func__);
	Kprintf("[xhci] %s:   Vendor:Device = 0x%04lx:%04lx\n", __func__,
			(ULONG)pd->vendor, (ULONG)pd->device);

	/* Check if device is responding */
	if (pd->vendor == 0xFFFFU && pd->device == 0xFFFFU)
	{
		Kprintf("[xhci] %s: Device not responding to config space reads!\n", __func__);
		return FALSE;
	}

#ifdef DEBUG
	UBYTE revision = pci_read_config_byte(PCI_REVISION_ID, pd);
	UBYTE prog_if = pci_read_config_byte(PCI_CLASS_PROG, pd);
	UBYTE subclass = pci_read_config_byte((UBYTE)PCI_CLASS_DEVICE, pd);
	UBYTE baseclass = pci_read_config_byte((UBYTE)(PCI_CLASS_DEVICE + 1), pd);
	ULONG mcu_firmware = pci_read_config_long((UBYTE)0x50, pd);

	Kprintf("[xhci] %s:   Class = %02lx:%02lx:%02lx (revision %02lx)\n",
			__func__, (ULONG)baseclass, (ULONG)subclass, (ULONG)prog_if, (ULONG)revision);
	Kprintf("[xhci] %s:   MCU Firmware Version: 0x%08lx\n", __func__, mcu_firmware);
#endif

	return TRUE;
}

#define PCI_VENDOR_ID_VIA 0x1106
#define PCI_DEVICE_ID_VIA_VL805 0x3483

/**
 * xhci_detect_quirks() - Set the quirks of a unit's controller.
 * @unit: the unit; its controller is set already
 * @ctrl: the controller; its pci_dev is set already
 */
static void xhci_detect_quirks(const struct XHCIUnit *unit, struct xhci_ctrl *ctrl)
{
	struct Library *pcielibBase = unit->device->pcieBase;
	struct pci_dev *pd = ctrl->pci_dev;

	switch (unit->controller)
	{
	case XHCI_RP1:
		ctrl->quirks |= XHCI_QUIRK_ERSTBA_HI_FIRST;
		Kprintf("[xhci] %s: RP1 controller quirks enabled (0x%lx)\n", __func__, (ULONG)ctrl->quirks);
		break;
	case XHCI_BCM2711:
		/* Linux applies only system-PM quirks here, but the USB2 port goes deaf
		 * to attach and detach once software disables it (measured on a CM4), so
		 * port disables are ignored. */
		ctrl->quirks |= XHCI_QUIRK_BROKEN_PORT_PED;
		Kprintf("[xhci] %s: onboard controller quirks enabled (0x%lx)\n", __func__, (ULONG)ctrl->quirks);
		break;
	case XHCI_PCI:
		/* By PCI identity, as the VL805 entries in Linux xhci_pci_quirks */
		if (pd->vendor == PCI_VENDOR_ID_VIA && pd->device == PCI_DEVICE_ID_VIA_VL805)
		{
			ctrl->quirks |= XHCI_QUIRK_TRB_OVERFETCH | XHCI_QUIRK_SS_BULK_OUT;
			ctrl->vl805_fw_version = pci_read_config_long((UBYTE)0x50, pd);
			Kprintf("[xhci] %s: VL805 quirks enabled (0x%lx), fw 0x%08lx\n",
					__func__, (ULONG)ctrl->quirks, (ULONG)ctrl->vl805_fw_version);
		}
		break;
	}
}

/*
 * Map BAR, get register pointers, learn which RAM the controller reaches and
 * enable bus mastering
 */
static s32 pcie_xhci_init(struct Library *pcielibBase, struct pci_dev *pd,
						  struct xhci_hccr **hccr, struct xhci_hcor **hcor,
						  struct dt_dma_window *window)
{
	*hccr = (struct xhci_hccr *)pd->base_address[0];
	if (!*hccr)
	{
		Kprintf("[xhci] %s: BAR0 not mapped\n", __func__);
		return -EIO;
	}
	KprintfT("[xhci] %s: init mapped hccr %lx\n", __func__, *hccr);

	*hcor = (struct xhci_hcor *)((uintptr_t)*hccr +
								 HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));

	KprintfT("[xhci] %s: init hccr %lx and hcor %lx hc_length %lu\n",
			__func__, *hccr, *hcor, (ULONG)HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));

	/* A pcie.library that does not know the tags leaves the window as it is */
	GetBoardAttrs(pd, PRM_DMAOffset, (ULONG)&window->offset, PRM_DMAWindow, (ULONG)&window->start, TAG_DONE);

	pci_set_master(pd);
	return 0;
}

/* @index: which of the PCI xHCI controllers, from 0 */
static s32 unit_init_pcie_xhci(LONG index, struct pci_dev **ret_pci_dev,
							   struct xhci_hccr **ret_hccr,
							   struct xhci_hcor **ret_hcor,
							   struct dt_dma_window *window,
							   struct XHCIDevice *device)
{
	/* Lazily open the PCI library on first PCIe unit access */
	if (xhci_open_pcie_library(device) != 0)
	{
		Kprintf("[xhci] %s: No PCI library available for PCI controller %ld\n", __func__, index);
		return UHIOERR_BADPARAMS;
	}

	struct Library *pcielibBase = device->pcieBase;

	/* pcie.library handles bus init + VL805 firmware reload on first open */
	struct pci_dev *pd = NULL;
	for (LONG i = 0; i <= index; i++)
	{
		pd = pci_find_class(0x0C0330, pd);
		if (!pd)
			break;
	}
	if (!pd)
	{
		Kprintf("[xhci] %s: Failed to find XHCI PCI device %ld\n", __func__, index);
		return UHIOERR_BADPARAMS;
	}

	if (!pcie_xhci_is_supported(pcielibBase, pd))
	{
		Kprintf("[xhci] %s: Unsupported XHCI controller\n", __func__);
		return UHIOERR_BADPARAMS;
	}

	/* The owner is a Node that lives as long as the claim and names the
	 * driver: the device base, not the task that happened to open the unit */
	if (!SetBoardAttrs(pd, PRM_BoardOwner, (ULONG)&device->device.dd_Library.lib_Node, TAG_DONE))
	{
		Kprintf("[xhci] %s: PCI device already owned by another driver\n", __func__);
		return UHIOERR_BADPARAMS;
	}

	s32 result = pcie_xhci_init(pcielibBase, pd, ret_hccr, ret_hcor, window);
	if (result != 0)
	{
		Kprintf("[xhci] %s: Failed to initialize XHCI PCI device: %ld\n", __func__, result);
		SetBoardAttrs(pd, PRM_BoardOwner, 0UL, TAG_DONE);
		return result;
	}

	*ret_pci_dev = pd;
	return 0;
}

static s32 unit_attach_xhci(struct XHCIUnit *unit, struct pci_dev *pci_dev,
							struct xhci_hccr *hccr, struct xhci_hcor *hcor,
							const struct dt_dma_window *window)
{
	struct ExecBase *SysBase = unit->sysBase;
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");
	struct clock clock;
	if (DeviceTreeBase == NULL || !DT_GetClock(DeviceTreeBase, &clock))
	{
		Kprintf("[xhci] %s: no clock in the device tree\n", __func__);
		return UHIOERR_HOSTERROR;
	}

	struct xhci_ctrl *xhci_ctrl = AllocMem(sizeof(struct xhci_ctrl), MEMF_CLEAR | MEMF_PUBLIC);
	if (!xhci_ctrl)
	{
		Kprintf("[xhci] %s: Failed to allocate memory for xhci_ctrl\n", __func__);
		return UHIOERR_OUTOFMEMORY;
	}

	xhci_ctrl->sysBase = unit->sysBase;
	xhci_ctrl->clock = clock;
	xhci_ctrl->utilityBase = unit->device->utilityBase;
	xhci_ctrl->pci_dev = pci_dev;
	xhci_detect_quirks(unit, xhci_ctrl);

	s32 result = xhci_register(xhci_ctrl, hccr, hcor, window);
	if (result)
	{
		Kprintf("[xhci] %s: xhci_register failed: %ld\n", __func__, result);
		goto err_free_ctrl;
	}

	unit->xhci_ctrl = xhci_ctrl;

	result = UnitTaskStart(unit);
	if (result != UHIOERR_NO_ERROR)
	{
		Kprintf("[xhci] %s: Failed to start unit task: %ld\n", __func__, result);
		goto err_deregister;
	}

	result = xhci_int_enable(unit);
	if (result < 0)
	{
		Kprintf("[xhci] %s: Failed to enable interrupts (%ld)\n", __func__, (LONG)result);
		goto err_stop_task;
	}

	return UHIOERR_NO_ERROR;

err_stop_task:
	/* As UnitClose() does: the task first, since its tick works on the
	 * controller freed below; then the interrupt (gic400.library and
	 * pcie.library refuse to remove a server they do not hold). */
	UnitTaskStop(unit);
	xhci_int_shutdown(unit);
err_deregister:
	xhci_deregister(xhci_ctrl);
	unit->xhci_ctrl = NULL;
err_free_ctrl:
	FreeMem(xhci_ctrl, sizeof(*xhci_ctrl));
	return result;
}

/**
 * unit_release_controller() - Let other drivers have the unit's controller.
 * @unit:    the unit
 * @pci_dev: its PCI board, NULL for the onboard controller or before the
 *           board was claimed
 *
 * The controller must be stopped: another driver may start it at once.
 */
static void unit_release_controller(struct XHCIUnit *unit, struct pci_dev *pci_dev)
{
	struct ExecBase *SysBase = unit->sysBase;
	struct Library *pcielibBase = unit->device->pcieBase;
	if (pcielibBase && pci_dev)
		SetBoardAttrs(pci_dev, PRM_BoardOwner, 0UL, TAG_DONE);
	hw_claim_release(SysBase, &unit->onboard_claim);
}

s32 UnitOpen(struct XHCIUnit *unit, LONG unitNumber)
{
	struct ExecBase *SysBase = unit->sysBase;
	/* openLib enforces exclusive access; a unit arrives here only unopened. */
	KprintfT("[xhci] %s: Opening unit %ld\n", __func__, unitNumber);
	unit->unit.unit_OpenCnt = 1;
	unit->unitNumber = unitNumber;

	unit->memoryPool = CreatePool(MEMF_FAST | MEMF_PUBLIC, 16384, 8192);
	if (unit->memoryPool == NULL)
	{
		Kprintf("[xhci] %s: Failed to create memory pool\n", __func__);
		return UHIOERR_OUTOFMEMORY;
	}

	struct xhci_hccr *hccr;
	struct xhci_hcor *hcor;
	struct pci_dev *pci_dev = NULL;
	struct dt_dma_window window = DT_DMA_WINDOW_ALL; /* the RAM the controller reaches */
	/* The controllers on the board come first: the RP1's two on a Pi 5, else
	 * the BCM2711's one.  The PCI ones follow. */
	const LONG rp1_count = rp1_xhci_count(SysBase);
	const LONG onboard_count = rp1_count > 0 ? rp1_count : 1;
	s32 result;
	if (unitNumber < 0 || unitNumber >= onboard_count)
	{
		unit->controller = XHCI_PCI;
		result = unit_init_pcie_xhci(unitNumber - onboard_count, &pci_dev, &hccr, &hcor, &window, unit->device);
	}
	else if (rp1_count > 0)
	{
		unit->controller = XHCI_RP1;
		result = unit_init_rp1_xhci(unit, unitNumber, &hccr, &hcor, &window.offset);
	}
	else
	{
		unit->controller = XHCI_BCM2711;
		result = unit_init_onboard_xhci(unit, &hccr, &hcor, &window);
	}
	if (result != UHIOERR_NO_ERROR)
		goto err_release;

	result = unit_attach_xhci(unit, pci_dev, hccr, hcor, &window);
	if (result != UHIOERR_NO_ERROR)
		goto err_release;

	return UHIOERR_NO_ERROR;

err_release:
	unit_release_controller(unit, pci_dev);
	DeletePool(unit->memoryPool);
	unit->memoryPool = NULL;
	return result;
}

s32 UnitClose(struct XHCIUnit *unit)
{
	struct ExecBase *SysBase = unit->sysBase;
	Kprintf("[xhci] %s: Closing unit %ld\n", __func__, unit->unitNumber);

	unit->unit.unit_OpenCnt--;
	if (unit->unit.unit_OpenCnt == 0)
	{
		Kprintf("[xhci] %s: Last opener closed, cleaning up unit\n", __func__);
		/* Taken now: xhci_deregister() clears the controller, pci_dev with it,
		 * and the board would stay owned, refusing the next open. */
		struct xhci_ctrl *ctrl = unit->xhci_ctrl;
		struct pci_dev *pci_dev = ctrl->pci_dev;
		UnitTaskStop(unit);
		xhci_direct_detach(unit); /* no direct call may land in a dying controller */
		xhci_int_shutdown(unit);
		xhci_deregister(ctrl);
		/* The reset handlers walk the units until close_device() takes this
		 * one off the list: they must not find the controller once it is
		 * freed.  A handler interrupts this task, so it sees the controller
		 * whole or not at all. */
		unit->xhci_ctrl = NULL;
		unit_release_controller(unit, pci_dev);
		FreeMem(ctrl, sizeof(*ctrl));
		DeletePool(unit->memoryPool);
		unit->memoryPool = NULL;
	}

	return unit->unit.unit_OpenCnt;
}
