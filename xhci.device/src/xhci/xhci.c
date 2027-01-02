// SPDX-License-Identifier: GPL-2.0-only
/*
 * USB HOST XHCI Controller stack
 *
 * Based on xHCI host controller driver in linux-kernel
 * by Sarah Sharp.
 *
 * Copyright (C) 2008 Intel Corp.
 * Author: Sarah Sharp
 *
 * Copyright (C) 2013 Samsung Electronics Co.Ltd
 * Authors: Vivek Gautam <gautam.vivek@samsung.com>
 *	    Vikas Sajjan <vikas.sajjan@samsung.com>
 */

/**
 * This file gives the xhci stack for usb3.0 looking into
 * xhci specification Rev1.0 (5/21/10).
 * The quirk devices support hasn't been given yet.
 */

#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <exec/memory.h>

#include <debug.h>
#include <errors.h>
#include <memory.h>
#include <bits.h>
#include <devtree.h> /* struct dt_dma_window */
#include <timing.h>
#include <minlist.h>

#include <config.h>
#include <xhci/xhci.h>
#include <xhci/xhci-xfer.h>
#include <xhci/xhci-td.h>
#include <xhci/xhci-root-hub.h>
#include <xhci/xhci-udev.h>
#include <xhci/xhci-ring.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#define CACHELINE_SIZE 64
#define XHCI_EXT_CAPS_SEARCH_DONE ((u32)~0U)

/* [xhci] perf slot names — rodata; order matches enum XhciProfSlot. */
static const char *const xhci_perf_names[XP_SLOT_COUNT] = {
	[XP_SUBMIT_MAP] = "submit_map",
	[XP_SUBMIT_EMIT] = "submit_emit",
	[XP_EVT_DRAIN] = "evt_drain",
	[XP_EVT_HOOK] = "evt_hook",
	[XP_IRQ_TO_TASK] = "irq_to_task",
	[XP_DMA_SPLIT] = "dma_split",
	[XP_LINK_CUT] = "link_cut",
	[XP_LINK_PIECE] = "link_piece",
	[XP_XFER_EVENT] = "xfer_event",
	[XP_RT_DONE] = "rt_done",
	[XP_RT_SCHED] = "rt_sched",
	[XP_RT_OUT_REQ] = "rt_out_req",
	[XP_RT_SUBMIT] = "rt_submit",
};

/* rt_out_req's histogram bounds, µs: the hook alone, then a mix pass in it */
static const u32 xhci_rt_req_hist_bounds[XHCI_RT_REQ_HIST_BOUNDS] = {
	1, 2, 3, 5, 8, 12, 20, 40, 80, 160, 320, 640,
};

static u32 xhci_get_page_size(struct xhci_ctrl *ctrl)
{
	if (!ctrl || !ctrl->hcor)
		return 0;

	u32 page_bits = mmio_read32(&ctrl->hcor->or_pagesize) & 0xffffU;
	for (u32 shift = 0; shift < 16; ++shift)
	{
		if ((page_bits & 0x1U) != 0)
			return (u32)1U << (shift + 12U);
		page_bits >>= 1;
	}

	return 0;
}

/**
 * Set up the scratchpad buffer array and scratchpad buffers
 *
 * @ctrl	host controller data structure
 * Return:	-ENOMEM if buffer allocation fails, 0 on success
 */
static s32 xhci_scratchpad_alloc(struct xhci_ctrl *ctrl)
{
	struct ExecBase *SysBase = ctrl->sysBase;
	struct xhci_hccr *hccr = ctrl->hccr;

	u32 num_sp = HCS_MAX_SCRATCHPAD(mmio_read32(&hccr->cr_hcsparams2));
	if (!num_sp)
		return 0;

	struct xhci_scratchpad *scratchpad = pool_zalloc(ctrl->metaPool, sizeof(struct xhci_scratchpad));
	if (!scratchpad)
		goto fail_sp;
	ctrl->scratchpad = scratchpad;

	scratchpad->sp_array = xhci_malloc_page_bounded(ctrl, num_sp * sizeof(__le64), XHCI_ALIGNMENT);
	if (!scratchpad->sp_array)
		goto fail_sp2;

	ctrl->dcbaa->dev_context_ptrs[0] = le64(xhci_bus_addr(ctrl, scratchpad->sp_array));
	cache_pre_dma(&ctrl->dcbaa->dev_context_ptrs[0], sizeof(ctrl->dcbaa->dev_context_ptrs[0]), DMA_ReadFromRAM);

	const u32 page_size = ctrl->page_size;
	void *buf = dma_zalloc(ctrl->dmaPool, page_size, num_sp * page_size);
	if (!buf)
		goto fail_sp3;
	/* MUST stay clean+invalidate (flags 0): scratchpad pages are xHC-owned
	 * scratch — the controller writes them; this is their pre-arm. */
	cache_pre_dma(buf, num_sp * page_size, 0);

	scratchpad->scratchpad = buf;
	for (u32 i = 0; i < num_sp; i++)
	{
		scratchpad->sp_array[i] = le64(xhci_bus_addr(ctrl, buf));
		buf += page_size;
	}

	cache_pre_dma(scratchpad->sp_array, sizeof(__le64) * num_sp, DMA_ReadFromRAM);
	return 0;

fail_sp3:
	dma_free(ctrl->dmaPool, scratchpad->sp_array);

fail_sp2:
	pool_free(ctrl->metaPool, scratchpad);
	ctrl->scratchpad = NULL;

fail_sp:
	return -ENOMEM;
}

/**
 * Free the scratchpad buffer array and scratchpad buffers
 *
 * @ctrl	host controller data structure
 * Return:	none
 */
static void xhci_scratchpad_free(struct xhci_ctrl *ctrl)
{
	struct ExecBase *SysBase = ctrl->sysBase;
	if (!ctrl->scratchpad)
		return;

	ctrl->dcbaa->dev_context_ptrs[0] = 0;

	dma_free(ctrl->dmaPool, ctrl->scratchpad->scratchpad);
	dma_free(ctrl->dmaPool, ctrl->scratchpad->sp_array);
	pool_free(ctrl->metaPool, ctrl->scratchpad);
	ctrl->scratchpad = NULL;
}

/**
 * Allocates the necessary data structures
 * for XHCI host controller
 *
 * @param ctrl	Host controller data structure
 * @param hccr	pointer to HOST Controller Control Registers
 * @param hcor	pointer to HOST Controller Operational Registers
 * Return: 0 if successful else -1 on failure
 */
static s32 xhci_mem_init(struct xhci_ctrl *ctrl, struct xhci_hccr *hccr,
						 struct xhci_hcor *hcor)
{
	uint32_t val;

	/* DCBAA initialization */
	ctrl->dcbaa = xhci_malloc_page_bounded(ctrl, sizeof(struct xhci_device_context_array), XHCI_ALIGNMENT);
	if (ctrl->dcbaa == NULL)
	{
		Kprintf("unable to allocate DCBA\n");
		return -ENOMEM;
	}

	/* Set the pointer in DCBAA register */
	xhci_writeq(&hcor->or_dcbaap, xhci_bus_addr(ctrl, ctrl->dcbaa));

	/* Command ring control pointer register initialization.  This and the
	 * allocations below leak nothing on failure: xhci_register's err_pool
	 * unwind deletes the DMA and meta pools wholesale. */
	ctrl->cmd_ring = xhci_ring_alloc(ctrl, 1, TRUE, FALSE, 0, 0);
	if (!ctrl->cmd_ring)
	{
		Kprintf("unable to allocate command ring\n");
		return -ENOMEM;
	}

	/* Set the address in the Command Ring Control register */
	const bus_addr_t cmd_deq = xhci_ring_get_new_dequeue_ptr(ctrl, ctrl->cmd_ring);
	const u32 crcr = mmio_read32(&hcor->or_crcr);
	xhci_writeq(&hcor->or_crcr, (cmd_deq & ~(bus_addr_t)CMD_RING_ADDR_MASK) |
									(crcr & (CMD_RING_ADDR_MASK | 1)));

	/* write the address of db register */
	val = mmio_read32(&hccr->cr_dboff);
	val &= DBOFF_MASK;
	ctrl->dba = (struct xhci_doorbell_array *)((char *)hccr + val);

	/* write the address of runtime register */
	val = mmio_read32(&hccr->cr_rtsoff);
	val &= RTSOFF_MASK;
	ctrl->run_regs = (struct xhci_run_regs *)((char *)hccr + val);

	/* writting the address of ir_set structure */
	ctrl->ir_set = &ctrl->run_regs->ir_set[0];
	const u32 erst_max = HCS_ERST_MAX(mmio_read32(&hccr->cr_hcsparams2));

	const u32 event_ring_segs = (XHCI_INITIAL_SEGS_PER_EVENT_RING <= erst_max)
									? XHCI_INITIAL_SEGS_PER_EVENT_RING
									: erst_max;
	if (event_ring_segs != XHCI_INITIAL_SEGS_PER_EVENT_RING)
	{
		Kprintf("clamping ERST entries from %lu to controller max %lu\n",
				(ULONG)XHCI_INITIAL_SEGS_PER_EVENT_RING,
				(ULONG)event_ring_segs);
	}
	ctrl->erst.erst_size = erst_max;
	ctrl->erst.num_entries = event_ring_segs;

	/* The xHCI spec puts no boundary on the Event Ring Segment Table, but the
	 * VL805 fetches the whole table with one PCIe read, and PCIe forbids a
	 * request that crosses a 4 KB boundary: the root port drops it as a
	 * malformed TLP, the VL805 never learns where its event ring is and posts
	 * no event at all, not even the first command's completion.  Aligned to
	 * its own size, the table never crosses a page. */
	const u32 erst_bytes = sizeof(struct xhci_erst_entry) * event_ring_segs;
	ctrl->erst.entries = xhci_malloc_page_bounded(ctrl, erst_bytes, XHCI_ALIGNMENT);
	if (!ctrl->erst.entries)
	{
		Kprintf("unable to allocate ERST entries\n");
		return -ENOMEM;
	}

	/* Event ring does not maintain link TRB */
	ctrl->event_ring = xhci_ring_alloc(ctrl, event_ring_segs, FALSE, TRUE, 0, 0);
	if (!ctrl->event_ring)
	{
		Kprintf("unable to allocate event ring\n");
		return -ENOMEM;
	}

	xhci_ring_setup_erst(ctrl);

	/* set up the scratchpad buffer array and scratchpad buffers */
	if (xhci_scratchpad_alloc(ctrl) < 0)
		return -ENOMEM;

	/*
	 * Just Zero'ing this register completely,
	 * or some spurious Device Notification Events
	 * might screw things here.
	 */
	mmio_write32(0x0, &hcor->or_dnctrl);

	return 0;
}

/**
 * frees all the memory allocated
 *
 * @param ptr	pointer to "xhci_ctrl" to be cleaned up
 * Return: none
 */
static void xhci_cleanup(struct xhci_ctrl *ctrl)
{
	xhci_ring_free(ctrl, ctrl->event_ring);
	xhci_ring_free(ctrl, ctrl->cmd_ring);
	xhci_scratchpad_free(ctrl);
	dma_free(ctrl->dmaPool, ctrl->erst.entries);
	dma_free(ctrl->dmaPool, ctrl->dcbaa);
}

/* Register handshake over mmio_poll_timeout: 0 on match, -ENODEV when the
 * device reads as gone, -ETIMEDOUT otherwise. */
static s32 handshake(const struct clock *clock, volatile u32 *ptr, u32 mask, u32 done, u32 usec)
{
	u32 result = mmio_poll_timeout(clock, ptr, mask, done, usec);
	if ((result & mask) == done)
		return 0;
	return (result == 0xffffffffU) ? -ENODEV : -ETIMEDOUT;
}

/**
 * Set the run bit and wait for the host to be running.
 *
 * @param clock	the clock (timing.h)
 * @param hcor	pointer to host controller operation registers
 * Return: status of the Handshake
 */
static s32 xhci_start(const struct clock *clock, struct xhci_hcor *hcor)
{
	Kprintf("Starting the controller\n");
	u32 temp = mmio_read32(&hcor->or_usbcmd);
	temp |= (CMD_RUN);
	mmio_write32(temp, &hcor->or_usbcmd);

	/*
	 * Wait for the HCHalted Status bit to be 0 to indicate the host is
	 * running.
	 */
	s32 ret = handshake(clock, &hcor->or_usbsts, STS_HALT, 0, XHCI_MAX_HALT_USEC);
	if (ret)
		Kprintf("Host took too long to start, waited %lu microseconds.\n", XHCI_MAX_HALT_USEC);
	return ret;
}

/**
 * Halt the XHCI Controller: clear Run/Stop and wait for HCHalted.  A halted
 * HC processes no TRBs and writes no events or MSIs — all DMA stops.
 *
 * @param clock	the clock
 * @param hcor	pointer to host controller operation registers
 * Return: 0 when halted, < 0 on handshake timeout
 */
static s32 xhci_halt(const struct clock *clock, struct xhci_hcor *hcor)
{
	KprintfT("// Halt the HC: %lx\n", hcor);
	u32 state = mmio_read32(&hcor->or_usbsts) & STS_HALT;
	if (!state)
	{
		u32 cmd = mmio_read32(&hcor->or_usbcmd);
		cmd &= ~CMD_RUN;
		mmio_write32(cmd, &hcor->or_usbcmd);
	}

	return handshake(clock, &hcor->or_usbsts, STS_HALT, STS_HALT, XHCI_MAX_HALT_USEC);
}

/*
 * xhci_reset_quiesce - stop all controller DMA without touching driver state.
 *
 * The pre-reset quiesce (reset_guard): the machine is about to reset and the
 * HC must stop writing into RAM the next OS session reuses.
 */
void xhci_reset_quiesce(struct xhci_ctrl *ctrl)
{
	if (xhci_halt(&ctrl->clock, ctrl->hcor) != 0)
		Kprintf("xhci: HC did not halt for reset quiesce\n");
}

/**
 * Halts and resets the XHCI Controller
 *
 * @param clock	the clock
 * @param hcor	pointer to host controller operation registers
 * Return: -EBUSY if XHCI Controller is not halted else status of handshake
 */
s32 xhci_reset(const struct clock *clock, struct xhci_hcor *hcor)
{
	u32 cmd;

	s32 ret = xhci_halt(clock, hcor);
	if (ret)
	{
		Kprintf("Host not halted after %lu microseconds.\n", XHCI_MAX_HALT_USEC);
		return -EBUSY;
	}

	KprintfT("// Reset the HC\n");
	cmd = mmio_read32(&hcor->or_usbcmd);
	cmd |= CMD_RESET_USB;
	mmio_write32(cmd, &hcor->or_usbcmd);

	ret = handshake(clock, &hcor->or_usbcmd, CMD_RESET_USB, 0, XHCI_MAX_RESET_USEC);
	if (ret)
		return ret;

	/*
	 * xHCI cannot write to any doorbells or operational registers other
	 * than status until the "Controller Not Ready" flag is cleared.
	 */
	return handshake(clock, &hcor->or_usbsts, STS_CNR, 0, XHCI_MAX_RESET_USEC);
}

/**
 * find_next_capability - Find the next XHCI extended capability
 * @ctrl: Pointer to the XHCI controller structure
 * @cap_id: The capability ID to search for
 * @init_offset: Pointer to the offset of the next capability to check;
 *               on input, 0 starts from the beginning, non-zero continues
 *               from a previous search; on output, contains the offset of
 *               the next capability in the chain, or
 *               XHCI_EXT_CAPS_SEARCH_DONE when search is exhausted
 *
 * Description:
 * Searches through the extended capability list in the XHCI host controller
 * to find the next capability matching the specified ID. The function supports
 * iterative searching through the capability chain by maintaining the offset
 * position between calls.
 *
 * Return:
 * On success, returns a pointer to the capability structure at the found offset.
 * If the capability is not found or next_offset is NULL, returns NULL.
 * The next_offset output parameter is updated with the offset of the next
 * capability in the chain for continued searching.
 */
u32 *xhci_find_next_capability(struct xhci_ctrl *ctrl, u32 cap_id, u32 *init_offset)
{
	if (init_offset == NULL || *init_offset == XHCI_EXT_CAPS_SEARCH_DONE)
		return NULL;

	struct xhci_hccr *hccr = ctrl->hccr;
	u32 hccParams = mmio_read32(&hccr->cr_hccparams1);
	if (hccParams == 0xffffffffU) /* the controller is gone, and so is its list */
	{
		*init_offset = XHCI_EXT_CAPS_SEARCH_DONE;
		return NULL;
	}

	u32 current_offset = (*init_offset != 0) ? *init_offset : HCC_EXT_CAPS(hccParams) << 2;
	while (current_offset != XHCI_EXT_CAPS_SEARCH_DONE)
	{
		u32 *current = (u32 *)((u8 *)hccr + current_offset);
		u32 ext_cap = mmio_read32(current);

		u32 next_offset = current_offset + (XHCI_EXT_CAPS_NEXT(ext_cap) << 2);
		if (next_offset == current_offset)
			next_offset = XHCI_EXT_CAPS_SEARCH_DONE; /* That was the last capability */

		if (XHCI_EXT_CAPS_ID(ext_cap) == cap_id)
		{
			*init_offset = next_offset;
			return current;
		}

		current_offset = next_offset;
	}

	*init_offset = XHCI_EXT_CAPS_SEARCH_DONE;
	return NULL;
}

struct xhci_protocol_caps xhci_get_protocol_caps(u32 *base_address)
{
	struct xhci_protocol_caps caps = {0};
	u32 cap00 = mmio_read32(base_address + 0);
	u32 cap08 = mmio_read32(base_address + 2);
	u32 cap0c = mmio_read32(base_address + 3);

	caps.minor_revision = XHCI_PROTOCOL_CAP_MINOR_REV(cap00);
	caps.major_revision = XHCI_PROTOCOL_CAP_MAJOR_REV(cap00);
	caps.port_offset = XHCI_PROTOCOL_CAP_PORT_OFFSET(cap08);
	caps.port_count = XHCI_PROTOCOL_CAP_PORT_COUNT(cap08);
	if (caps.major_revision >= 0x3)
	{
		caps.usb3_lsecc = XHCI_PROTOCOL_CAP_USB3_LSECC(cap08);
		caps.max_hub_depth = XHCI_PROTOCOL_CAP_USB3_MHD(cap08);
	}
	else
	{
		caps.usb2_hs_only = XHCI_PROTOCOL_CAP_USB2_HSO(cap08);
		caps.usb2_integrated_hub = XHCI_PROTOCOL_CAP_USB2_IHI(cap08);
		caps.usb2_hw_lpm = XHCI_PROTOCOL_CAP_USB2_HLC(cap08);
		caps.usb2_besl_lpm = XHCI_PROTOCOL_CAP_USB2_BLC(cap08);
		caps.max_hub_depth = XHCI_PROTOCOL_CAP_USB2_MHD(cap08);
	}
	caps.protocol_speed_id_count = XHCI_PROTOCOL_CAP_SPEED_ID_COUNT(cap08);
	caps.protocol_slot_type = (u8)(caps.protocol_slot_type | XHCI_PROTOCOL_CAP_SLOT_TYPE(cap0c));

	return caps;
}

#ifdef DEBUG
static void xhci_dump_caps(struct xhci_ctrl *ctrl)
{
	struct xhci_hccr *hccr = ctrl->hccr;
	u32 reg = mmio_read32(&hccr->cr_hccparams1);
	if (HCC_64BIT_ADDR(reg))
		Kprintf("Host controller supports 64-bit addressing\n");
	if (HCC_BANDWIDTH_NEG(reg))
		Kprintf("Host controller supports bandwidth negotiation\n");
	if (HCC_64BYTE_CONTEXT(reg))
		Kprintf("Host controller supports 64-byte context structures\n");
	if (HCC_LIGHT_RESET(reg))
		Kprintf("Host controller supports Light HC Reset Capability\n");
	if (HCC_LTC(reg))
		Kprintf("Host controller supports latency tolerance messaging\n");
	if (HCC_NSS(reg))
		Kprintf("Host controller does not support secondary Stream ID\n");
	if (HCC_PAE(reg))
		Kprintf("Host controller supports Parse All Event Data\n");
	if (HCC_SPC(reg))
		Kprintf("Host controller supports Stopped - Short Packet Capability\n");
	if (HCC_SEC(reg))
		Kprintf("Host controller supports Stopped EDTLA Capability\n");
	if (HCC_CFC(reg))
		Kprintf("Host controller supports Contiguous Frame ID Capability\n");
	Kprintf("Host controller supports %lu streams\n", (ULONG)HCC_MAX_PSA_SIZE(reg));


	reg = mmio_read32(&hccr->cr_hccparams2);
	if (HCC_U3C(reg))
		Kprintf("Host controller supports U3 Entry Capability\n");
	if (HCC_CMC(reg))
		Kprintf("Host controller supports Configure Endpoint Command Max Exit Latency Too Large Capability\n");
	if (HCC_FSC(reg))
		Kprintf("Host controller supports Force Save Context Capability\n");
	if (HCC_CTC(reg))
		Kprintf("Host controller supports Compliance Transition Capability\n");
	if (HCC_LEC(reg))
		Kprintf("Host controller supports Large ESIT Payload Capability\n");
	if (HCC_CIC(reg))
		Kprintf("Host controller supports Configuration Information Capability\n");
	if (HCC_ETC(reg))
		Kprintf("Host controller supports Extended TBC Capability\n");
	if (HCC_ETC_TSC(reg))
		Kprintf("Host controller supports Extended TBC TRB Status Capability\n");
	if (HCC_GSC(reg))
		Kprintf("Host controller supports Get/Set Extended Property Capability\n");
	if (HCC_VTC(reg))
		Kprintf("Host controller supports Virtualization Based Trusted I/O Capability\n");
}
#endif /* DEBUG (xhci_dump_caps) */

static s32 xhci_lowlevel_init(struct xhci_ctrl *ctrl)
{
	struct xhci_hccr *hccr = ctrl->hccr;
	struct xhci_hcor *hcor = ctrl->hcor;

	/* Decode the controller page size once; every page-bounded allocation
	 * below relies on it. */
	ctrl->page_size = xhci_get_page_size(ctrl);
	if (ctrl->page_size == 0)
	{
		Kprintf("invalid controller page size\n");
		return -ENODEV;
	}

	/*
	 * Program the Number of Device Slots Enabled field in the CONFIG
	 * register with the max value of slots the HC can handle.
	 */
	u32 val = (mmio_read32(&hccr->cr_hcsparams1) & HCS_SLOTS_MASK);
	u32 val2 = mmio_read32(&hcor->or_config);
	val |= (val2 & ~HCS_SLOTS_MASK);
	mmio_write32(val, &hcor->or_config);

	/* initializing xhci data structures */
	if (xhci_mem_init(ctrl, hccr, hcor) < 0)
		return -ENOMEM;

	/* The root-hub udev is anchored by the emulation object only (it has no
	 * hardware slot and never appears in the slot map). */
	struct usb_device *rh_udev = xhci_udev_alloc_root(ctrl);
	ctrl->root_hub = rh_udev ? xhci_roothub_create(rh_udev) : NULL;
	if (!ctrl->root_hub)
		return -ENOMEM;

	if (xhci_start(&ctrl->clock, hcor))
	{
		xhci_reset(&ctrl->clock, hcor);
		return -ENODEV;
	}

	/* Zero'ing IRQ control register and IRQ pending register */
	mmio_write32(IRQ_INTERVAL & ER_IRQ_INTERVAL_MASK, &ctrl->ir_set->irq_control);
	mmio_write32(0x0, &ctrl->ir_set->irq_pending);

	u32 reg = HC_VERSION(mmio_read32(&hccr->cr_capbase));
	Kprintf("USB XHCI %lx.%02lx\n", reg >> 8, reg & 0xff);
	ctrl->hci_version = reg & 0xffffU;

	u32 hccp1 = mmio_read32(&hccr->cr_hccparams1);
	ctrl->cfc_supported = HCC_CFC(hccp1) ? TRUE : FALSE;
	ctrl->ltc_supported = HCC_LTC(hccp1) ? TRUE : FALSE;
	u32 hccp2 = mmio_read32(&hccr->cr_hccparams2);
	ctrl->cmc_supported = HCC_CMC(hccp2) ? TRUE : FALSE;
	if (ctrl->cmc_supported)
	{
		u32 cmd = mmio_read32(&hcor->or_usbcmd);
		cmd |= CMD_CME;
		mmio_write32(cmd, &hcor->or_usbcmd);
	}

	u32 hcsp3 = mmio_read32(&hccr->cr_hcsparams3);
	ctrl->u1_host_exit_lat = HCS_U1_LATENCY(hcsp3);
	ctrl->u2_host_exit_lat = (u16)HCS_U2_LATENCY(hcsp3);

#ifdef DEBUG
	xhci_dump_caps(ctrl);
#endif

	return 0;
}

/* Return: xhci_reset()'s status, -EBUSY when the controller still runs */
static s32 xhci_lowlevel_stop(struct xhci_ctrl *ctrl)
{
	s32 ret = xhci_reset(&ctrl->clock, ctrl->hcor);

	KprintfT("// Disabling event ring interrupts\n");
	u32 temp = mmio_read32(&ctrl->hcor->or_usbsts);
	mmio_write32(temp & ~STS_EINT, &ctrl->hcor->or_usbsts);
	temp = mmio_read32(&ctrl->ir_set->irq_pending);
	mmio_write32(ER_IRQ_DISABLE(temp), &ctrl->ir_set->irq_pending);

	xhci_roothub_destroy(ctrl->root_hub);
	ctrl->root_hub = NULL;
	return ret;
}

/* The uniform slab caches (fixed compile-time size/capacity, DMA_ALIGN_MIN
 * alignment), created in table order and destroyed in reverse.  td_slab
 * (element type private to xhci-td.c) and seg_slab (quirk-dependent size)
 * are set up separately. */
struct xhci_slab_spec
{
	u16 ctrl_offset; /* offsetof the slab_cache within struct xhci_ctrl */
	BOOL dma;		 /* slots come from the DMA pool (else CPU-only metaPool) */
	u32 size;
	u32 align;		 /* of each slot: slots follow each other at size */
	u32 capacity;
};

static const struct xhci_slab_spec xhci_slab_specs[] = {
	{offsetof(struct xhci_ctrl, xfer_slab), FALSE, sizeof(struct xhci_xfer), DMA_ALIGN_MIN, 64},
	{offsetof(struct xhci_ctrl, trb_addr_slab), FALSE, XHCI_TD_SMALL_TRBS * sizeof(union xhci_trb *), DMA_ALIGN_MIN, 256},
	{offsetof(struct xhci_ctrl, bounce_small), TRUE, XHCI_BOUNCE_SMALL_SIZE, DMA_ALIGN_MIN, XHCI_BOUNCE_SMALL_CAP},
	{offsetof(struct xhci_ctrl, bounce_med), TRUE, XHCI_BOUNCE_MED_SIZE, DMA_ALIGN_MIN, XHCI_BOUNCE_MED_CAP},
	{offsetof(struct xhci_ctrl, bounce_large), TRUE, XHCI_BOUNCE_LARGE_SIZE, DMA_ALIGN_MIN, XHCI_BOUNCE_LARGE_CAP},
	/* self-aligned: a link piece is one TRB and may not cross 64 KB */
	{offsetof(struct xhci_ctrl, bounce_link), TRUE, XHCI_LINK_SLOT_SIZE, XHCI_LINK_SLOT_SIZE, XHCI_BOUNCE_LINK_CAP},
};

static inline struct slab_cache *slab_for_spec(struct xhci_ctrl *ctrl, const struct xhci_slab_spec *spec)
{
	return (struct slab_cache *)((u8 *)ctrl + spec->ctrl_offset);
}

/**
 * xhci_find_dma_ram() - Take the DMA offset, and find the RAM the controller reaches.
 * @ctrl: the controller; dma_offset and dma_ctx are filled in
 * @hccr: its capability registers
 * @window: the RAM its bus lets it reach
 *
 * All the controller reads or writes comes from dmaPool or passed
 * dma_addr_reachable(), and both go by dma_ctx: this is the one place that
 * keeps other RAM from it.  With no device tree there is none.
 *
 * Return: 0; -EINVAL for an offset that xhci_bus_addr() cannot work with, or
 * -ENOMEM when the controller reaches no RAM.
 */
static s32 xhci_find_dma_ram(struct xhci_ctrl *ctrl, const struct xhci_hccr *hccr, const struct dt_dma_window *window)
{
	if (window->offset & (TRB_MAX_BUFF_SIZE - 1))
	{
		Kprintf("the DMA offset %lx_%08lx is no multiple of 64 KB\n", (ULONG)u64_hi32(window->offset),
				(ULONG)u64_lo32(window->offset));
		return -EINVAL;
	}
	ctrl->dma_offset = window->offset;

	dma_mem_init(&ctrl->dma_ctx, ctrl->sysBase);
	return dma_mem_limit(&ctrl->dma_ctx, window, xhci_highest_bus_addr(hccr)) ? 0 : -ENOMEM;
}

/**
 * xhci_take_from_firmware() - Take a controller over from a PC's firmware (xHCI 1.2b 4.22.1, 7.1).
 * @ctrl: the controller, on PCI; its registers and clock are set already
 *
 * The firmware (BIOS) may still run the controller, so that a USB keyboard works
 * before an operating system does.  It learns of the controller's events by System
 * Management Interrupts (SMIs), behind the operating system's back.  It is asked
 * to stop, then its SMIs are switched off.  The specification does not say what
 * follows when it does not stop: it is taken for broken and the controller is used
 * anyway, as Linux does, or the PC would have no USB.
 *
 * A controller that no firmware runs is taken at once.  One without the capability
 * has nothing to hand over.
 */
static void xhci_take_from_firmware(struct xhci_ctrl *ctrl)
{
	u32 next = 0;
	u32 *support = xhci_find_next_capability(ctrl, XHCI_EXT_CAPS_LEGACY, &next);
	if (support == NULL)
		return;

	/* One byte: the firmware may write its own semaphore, the byte before, at any time */
	u8 *os_owned = (u8 *)support + XHCI_HC_OS_OWNED_BYTE;
	mmio_write8((u8)(mmio_read8(os_owned) | XHCI_HC_OS_OWNED_BIT), os_owned);

	if (handshake(&ctrl->clock, support, XHCI_HC_BIOS_OWNED | XHCI_HC_OS_OWNED, XHCI_HC_OS_OWNED,
				  XHCI_MAX_HANDOFF_USEC))
	{
		u32 owners = mmio_read32(support);
		Kprintf("the firmware keeps the controller (%08lx), taking it\n", owners);
		mmio_write32((owners & ~XHCI_HC_BIOS_OWNED) | XHCI_HC_OS_OWNED, support);
	}

	u32 *control = support + XHCI_LEGACY_CONTROL_OFFSET / sizeof(u32);
	mmio_write32((mmio_read32(control) & XHCI_LEGACY_DISABLE_SMI) | XHCI_LEGACY_SMI_EVENTS, control);
}

s32 xhci_register(struct xhci_ctrl *ctrl, struct xhci_hccr *hccr, struct xhci_hcor *hcor,
				  const struct dt_dma_window *window)
{
	struct ExecBase *SysBase = ctrl->sysBase;
	KprintfT("ctrl=%lx, hccr=%lx, hcor=%lx\n", ctrl, hccr, hcor);

	InitSemaphore(&ctrl->xfer_lock);

	/* ctrl arrives MEMF_CLEAR, so the slot arrays start zeroed. */
	ctrl->perf = (struct perf){&ctrl->clock, "xhci", xhci_perf_names, ctrl->perfSlots, XP_SLOT_COUNT};
	ctrl->rtReqHist = (struct perf_hist){"xhci", "rt_out_req_us", xhci_rt_req_hist_bounds,
										 ctrl->rtReqHistBuckets, XHCI_RT_REQ_HIST_BOUNDS};
	ctrl->prof_countdown = XHCI_PROF_SAMPLE_STRIDE;
	lock_prof_init(&ctrl->lockProf, &ctrl->clock, "xhci");

	ctrl->hccr = hccr;
	ctrl->hcor = hcor;
	if (ctrl->pci_dev)
		xhci_take_from_firmware(ctrl);

	s32 ret = xhci_reset(&ctrl->clock, hcor);
	if (ret)
		goto err;

	ret = xhci_find_dma_ram(ctrl, hccr, window);
	if (ret)
		goto err;

	/* DMA buffers (rings, DCBAA, contexts, scratchpad, bounce slabs) come from the RAM the
	 * controller reaches.  CPU-only metadata uses a separate ordinary Exec pool. */
	ctrl->dmaPool = dma_pool_create(&ctrl->dma_ctx);
	ctrl->metaPool = CreatePool(MEMF_FAST | MEMF_PUBLIC, 16384, 8192);
	if (ctrl->dmaPool == NULL || ctrl->metaPool == NULL)
	{
		ret = -ENOMEM;
		goto err_pool;
	}
	KprintfT("memory pools created: dma=%lx meta=%lx\n", (ULONG)ctrl->dmaPool, (ULONG)ctrl->metaPool);

	xhci_td_slab_init(ctrl);
	for (u32 i = 0; i < sizeof(xhci_slab_specs) / sizeof(xhci_slab_specs[0]); ++i)
	{
		const struct xhci_slab_spec *spec = &xhci_slab_specs[i];
		slab_cache_init(slab_for_spec(ctrl, spec), SysBase, ctrl->metaPool,
						spec->dma ? ctrl->dmaPool : NULL,
						spec->size, spec->align, spec->capacity);
	}

	/* Ring segments: one slab, slot = obj_align = seg_size (a power of two), so every
	 * slot is self-aligned and never crosses a 64 KB page boundary.  quirks are set
	 * before xhci_register, so the size is known here. */
	u32 seg_size = (ctrl->quirks & XHCI_QUIRK_TRB_OVERFETCH) ? 2U * SEGMENT_SIZE : SEGMENT_SIZE;
	slab_cache_init(&ctrl->seg_slab, SysBase, ctrl->metaPool, ctrl->dmaPool, seg_size, seg_size, 8);

	_NewMinList(&ctrl->pending_commands);

	/* Cached once: the context accessors consult this on every slot/ep access */
	ctrl->ctx_size = (u16)CTX_SIZE(mmio_read32(&hccr->cr_hccparams1));
	ret = xhci_lowlevel_init(ctrl);
	if (ret)
		goto err_pool;

	return 0;

err_pool:
	dma_pool_delete(ctrl->dmaPool);
	ctrl->dmaPool = NULL;
	if (ctrl->metaPool)
	{
		DeletePool(ctrl->metaPool);
		ctrl->metaPool = NULL;
	}

err:
	Kprintf("failed, ret=%ld\n", ret);
	return ret;
}

void xhci_deregister(struct xhci_ctrl *ctrl)
{
	struct ExecBase *SysBase = ctrl->sysBase;
	if (xhci_lowlevel_stop(ctrl) == -EBUSY)
	{
		/* The controller still reads its rings and contexts and writes events:
		 * they must stay as they are, so this memory is given up. */
		Kprintf("controller still running, its memory is not freed\n");
		memset(ctrl, 0, sizeof(struct xhci_ctrl));
		return;
	}
	xhci_cleanup(ctrl);

	slab_cache_destroy(&ctrl->seg_slab);
	for (u32 i = sizeof(xhci_slab_specs) / sizeof(xhci_slab_specs[0]); i-- > 0;)
		slab_cache_destroy(slab_for_spec(ctrl, &xhci_slab_specs[i]));
	xhci_td_slab_destroy(ctrl);

	if (ctrl->dmaPool)
	{
		dma_pool_delete(ctrl->dmaPool);
		ctrl->dmaPool = NULL;
	}
	if (ctrl->metaPool)
	{
		DeletePool(ctrl->metaPool);
		ctrl->metaPool = NULL;
	}

	memset(ctrl, 0, sizeof(struct xhci_ctrl));
}

void xhci_sleep_unlocked(struct xhci_ctrl *ctrl, u32 milliseconds)
{
	struct ExecBase *SysBase = ctrl->sysBase;
	if (milliseconds == 0 || !ctrl->sleep_timer.req)
		return;

	lock_prof_release(&ctrl->lockProf, &ctrl->xfer_lock);
	drv_timer_sleep_ms(&ctrl->sleep_timer, milliseconds);
	lock_prof_obtain(&ctrl->lockProf, &ctrl->xfer_lock);
}
