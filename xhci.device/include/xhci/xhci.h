/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * USB HOST XHCI Controller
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

#ifndef HOST_XHCI_H_
#define HOST_XHCI_H_

#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#else
#define __NOLIBBASE__
#include <proto/exec.h>
#endif

#include <exec/semaphores.h>

#include <bits.h>
#include <cache_ops.h>
#include <iomem.h>
#include <memory.h>
#include <perf.h>
#include <slab.h>
#include <timing.h>
#include <dma_mem.h>
#include <drv_timer.h>
#include <devices/usbhcd_context.h>

struct usb_device;

struct pci_dev;

union xhci_trb;

#define XHCI_ALIGNMENT 64
/* Generic timeout for XHCI events */
#define XHCI_TIMEOUT 5000
/* An HC must halt within 16 ms (xHCI 1.2b 5.4.1.1), but the VL805 was seen to
 * take 17 ms */
#define XHCI_MAX_HALT_USEC (32 * 1000)

#define XHCI_MAX_RESET_USEC (250 * 1000)

/* A PC's firmware gets this long to give a controller up: the wait should not
 * exceed 1 s (xHCI 1.2b 4.22.1) */
#define XHCI_MAX_HANDOFF_USEC (1000 * 1000)

#include <xhci/xhci-regs.h>

/* USB3 LPM exit-latency timing constants (USB 3.1 Appendix C, all ns) */
#define USB_TP_TRANSMISSION_DELAY 40
#define USB_PING_RESPONSE_TIME 400
/* USB2 hardware LPM defaults */
#define XHCI_L1_TIMEOUT 512 /* us; programmed into PORTHLPMC in 256us units */
#define XHCI_DEFAULT_BESL 4

/**
 * struct xhci_device_context_array
 * @dev_context_ptr	array of 64-bit DMA addresses for device contexts
 */
struct xhci_device_context_array
{
	/* 64-bit device addresses; we only write 32-bit addresses */
	__le64 dev_context_ptrs[MAX_HC_SLOTS];
};

/*
 * TRBS_PER_SEGMENT must be a multiple of 4,
 * since the command ring is 64-byte aligned.
 * It must also be greater than 16.
 */
#define TRBS_PER_SEGMENT 256
/* Allow two commands + a link TRB, along with any reserved command TRBs */
#define MAX_RSVD_CMD_TRBS (TRBS_PER_SEGMENT - 3)
#define SEGMENT_SIZE (TRBS_PER_SEGMENT * 16)
/* SEGMENT_SHIFT should be log2(SEGMENT_SIZE).
 * Change this if you change TRBS_PER_SEGMENT!
 */
#define SEGMENT_SHIFT 12
/* TRB buffer pointers can't cross 64KB boundaries */
#define TRB_MAX_BUFF_SHIFT 16
#define TRB_MAX_BUFF_SIZE (1 << TRB_MAX_BUFF_SHIFT)

struct xhci_erst_entry
{
	/* 64-bit event ring segment address */
	__le64 seg_addr;
	__le32 seg_size;
	/* Set to zero */
	__le32 rsvd;
};

struct xhci_erst
{
	struct xhci_erst_entry *entries;
	u32 num_entries;
	/* Num entries the ERST can contain */
	u32 erst_size;
};

struct xhci_scratchpad
{
	void *scratchpad;
	__le64 *sp_array;
};

/* Poll every 60 seconds */
#define POLL_TIMEOUT 60
/* Stop endpoint command timeout (secs) for URB cancellation watchdog timer */
#define XHCI_STOP_EP_CMD_TIMEOUT 5
/* XXX: Make these module parameters */

#define CTX_SIZE(_hcc) (HCC_64BYTE_CONTEXT(_hcc) ? 64 : 32)

/* Controller quirks: set once at probe from the PCI identity, or for the
 * onboard BCM2711 controller (no PCI identity), checked as a bitmask.  Only
 * bits with an implementation behind them are defined. */
#define XHCI_QUIRK_TRB_OVERFETCH   BIT(0) /* VL805: HC prefetches past segment end; pad ring segment allocations */
#define XHCI_QUIRK_SS_BULK_OUT     BIT(1) /* VL805: SS bulk OUT bursts corrupt for mass-storage behind a hub */
/* Onboard BCM2711: a USB2 port disabled through PORTSC.PED no longer detects
 * attach or detach until its power is cycled, so port disables are ignored
 * (Linux XHCI_BROKEN_PORT_PED). */
#define XHCI_QUIRK_BROKEN_PORT_PED BIT(2)
/* RP1 (a Synopsys dwc3): writing ERSTBA's low half makes it read the event ring
 * segment table, so the high half has to be there first (Linux
 * XHCI_WRITE_64_HI_LO, set for every dwc3) */
#define XHCI_QUIRK_ERSTBA_HI_FIRST BIT(3)

/* Perf slots (emu68-common <perf.h>), reported as [xhci] every ~2 s from the
 * unit-task tick (XHCI_PROF_REPORT_TICKS).  Order must match
 * xhci_perf_names[] in xhci.c.  xfer_lock wait/hold rides the lock_prof
 * instance alongside. */
enum XhciProfSlot
{
	XP_SUBMIT_MAP,  /* DMA map: reachability test, bounce alloc+copy, payload clean */
	XP_SUBMIT_EMIT, /* ring reserve + TRB emission + TD bookkeeping + giveback */
	XP_EVT_DRAIN,   /* whole xhci_process_event_trb drain */
	XP_EVT_HOOK,    /* done-hook CallHookPkt (the stack's completion work) */
	XP_IRQ_TO_TASK, /* ISR signal -> unit-task pickup (IMOD + scheduling) */
	XP_DMA_SPLIT,   /* an IN mapped as a split (count: the time is the decision's) */
	XP_LINK_CUT,    /* a TRB before a Link TRB shortened to a packet boundary */
	XP_LINK_PIECE, /* a TRB before a Link TRB sent through a link slot */
	/* Sampled (one transfer event in XHCI_PROF_SAMPLE_STRIDE): the RT-ISO
	 * path, which runs once per packet.  Each one nests in the one above it. */
	XP_XFER_EVENT,  /* one transfer event's whole handling */
	XP_RT_DONE,     /* an RT-ISO done hook (OUT), or both IN hooks and the copy between */
	XP_RT_SCHED,    /* the RT-ISO refill pass after the event */
	XP_RT_OUT_REQ,  /* the OUT request hook (a class's mix pass may run inside it) */
	XP_RT_SUBMIT,   /* xhci_submit_rt_td(): map, reserve, emit, track, doorbell */
	XP_SLOT_COUNT
};

/* Bounds of the OUT request hook's histogram, in µs */
#define XHCI_RT_REQ_HIST_BOUNDS 12

struct xhci_ctrl
{
	struct ExecBase *sysBase; /* cached: $4 is an Amiga-bus read on PiStorm */
	struct clock clock; /* from the device tree at attach: what every wait, deadline and timing reads (timing.h) */
	struct xhci_hccr *hccr; /* R/O registers, not need for volatile */
	struct xhci_hcor *hcor;
	struct xhci_doorbell_array *dba;
	struct xhci_run_regs *run_regs;
	struct xhci_device_context_array *dcbaa __attribute__((aligned(DMA_ALIGN_MIN)));
	struct xhci_ring *event_ring;
	struct xhci_ring *cmd_ring;
	struct xhci_intr_reg *ir_set;
	struct xhci_erst erst;
	struct xhci_scratchpad *scratchpad;
	struct xhci_root_hub *root_hub;
	u16 hci_version;
	u16 ctx_size;		  /* CTX_SIZE(HCCPARAMS1) cached at register: 32 or 64 bytes */
	u32 quirks;			  /* XHCI_QUIRK_* bitmask, set at probe */
	bus_addr_t dma_offset;	  /* what the controller adds to an address in RAM: xhci_bus_addr() */
	u32 vl805_fw_version; /* VL805 MCU firmware version (PCI cfg 0x50); 0 for other controllers */
	BOOL cfc_supported;	  /* HCC_CFC: per-TRB Frame ID is reliable */
	BOOL cmc_supported;	  /* HCC_CMC: controller enforces MEL on ConfigEP/EvalCtx */
	BOOL ltc_supported;	  /* HCC_LTC: controller consumes device LTM packets */
	u8 u1_host_exit_lat;  /* HCSPARAMS3 bits 7:0: root hub U1->U0 latency (us) */
	u16 u2_host_exit_lat; /* HCSPARAMS3 bits 31:16: root hub U2->U0 latency (us) */
	u32 page_size;		  /* PAGESIZE register decoded to bytes; cached at init */

	struct dma_mem_ctx dma_ctx; /* the Emu68 RAM the controller reaches; backs dmaPool */
	struct dma_pool *dmaPool;	/* region-restricted DMA pool (Emu68 RAM) for DMA buffers */
	APTR metaPool;				/* ordinary Exec pool for CPU-only metadata */
#define XHCI_TD_SMALL_TRBS 36	   /* trb_addr_slab covers up to this many TRBs
                                    * (a 2 MiB split TD = 35 data TRBs, 36 with a
                                    * link alignment, stays off the Exec pool) */
#define XHCI_BOUNCE_SMALL_SIZE 256 /* covers RT ISO 192 + tiny ctrl/desc */
#define XHCI_BOUNCE_SMALL_CAP 256
#define XHCI_BOUNCE_MED_SIZE (32 * 1024) /* misaligned INs too short to split, non-bulk ones, unreachable buffers */
#define XHCI_BOUNCE_MED_CAP 8
#define XHCI_LINK_SLOT_SIZE 1024 /* a link-piece slot: the largest bulk/interrupt max packet;
                                 * self-aligned, so it never crosses 64 KB */
#define XHCI_BOUNCE_LINK_CAP 8
#define XHCI_BOUNCE_LARGE_SIZE (2 * 1024 * 1024) /* mass storage 2MB transfers */
#define XHCI_BOUNCE_LARGE_CAP 1					 /* only unreachable (Chip RAM) and non-bulk
                                                  * misaligned INs bounce whole this big */
	struct slab_cache td_slab;					 /* one struct xhci_td per slot */
	struct slab_cache xfer_slab;				 /* one struct xhci_xfer per slot (direct + internal xfers) */
	struct slab_cache trb_addr_slab;			 /* XHCI_TD_SMALL_TRBS * sizeof(union xhci_trb *) per slot */
	struct slab_cache seg_slab;					 /* one ring segment (seg_size bytes, self-aligned) per slot */
	struct slab_cache bounce_small;				 /* XHCI_BOUNCE_SMALL_SIZE bytes per slot */
	struct slab_cache bounce_med;				 /* XHCI_BOUNCE_MED_SIZE bytes per slot */
	struct slab_cache bounce_large;				 /* XHCI_BOUNCE_LARGE_SIZE bytes per slot */
	struct slab_cache bounce_link;				 /* XHCI_LINK_SLOT_SIZE bytes per slot: a span's link piece */
	struct Library *utilityBase;
	struct pci_dev *pci_dev;
	struct usb_device *devices_by_slot_id[MAX_HC_SLOTS];

	struct MinList pending_commands; /* list of pending commands */
	BOOL cmd_abort_pending;			 /* TRUE while CA bit is asserted; doorbell suppressed */
	u32 cmd_abort_deadline_us;		 /* while cmd_abort_pending: when the ring is taken as stopped */

	/* Transfer-plane lock: the unit task holds it around each of its work
	 * blocks (event processing, command dispatch, timeout scans) and the
	 * caller-context direct entries (xhci_direct_submit/ctrl_submit/abort)
	 * hold it around theirs, so every ring/TD/pool touch is serialized.
	 * Exec semaphores nest within one task, so lock-held paths may call each
	 * other freely. */
	struct SignalSemaphore xfer_lock;

	/* Bumped at every bulk TD submitted (xhci_submit_td) and every bulk
	 * request completed (xhci_xfer_complete), under xfer_lock.  After
	 * Ctrl-Amiga-Amiga the unit task halts the controller once it stops
	 * moving: storage is bulk, while HID polling (interrupt) and audio or
	 * video (isochronous) never go quiet.  A bulk IN left pending for good,
	 * a network adapter's receive, counts only when it completes. */
	u32 bulk_activity;

	/* IMAN with IP/IE masked out, captured once at interrupt start: the ISR
	 * and the rearm write constants instead of read-modify-write over PCIe
	 * (IMAN's reserved bits are RsvdP; IP is W1C). */
	u32 iman_base;

	/* The unit task's persistent sleep timer for the root-hub port waits
	 * (xhci_sleep_unlocked).  MsgPorts are task-bound, so the unit task alone
	 * opens and closes it — every port handler runs on the unit task.  req ==
	 * NULL (timer.device unavailable) degrades the waits to hot polls. */
	struct drv_timer sleep_timer;

	/* The direct transfer path (xhci-direct.c): the stack's completion hook
	 * from NSCMD_USB_ATTACH and the per-create token generation counter. */
	struct Hook *stack_done_hook;
	APTR stack_done_obj;
	u32 token_gen_counter;

	/* Perf instance (emu68-common <perf.h>): probes write under PROFILE;
	 * storage is unconditional so all tiers share one struct layout.  The
	 * unit-task tick reports both instances every ~2 s. */
	struct perf_counter perfSlots[XP_SLOT_COUNT];
	struct perf perf;
	struct lock_prof lockProf; /* xfer_lock wait/hold (outermost only) */
	u32 profTicks;             /* tick divider for the report cadence */
	u32 irq_t0;                /* ISR timestamp feeding XP_IRQ_TO_TASK */
	u32 prof_countdown;        /* transfer events until the next sampled one */
	BOOL prof_sample;          /* TRUE while a sampled transfer event is handled */
	u32 rtReqHistBuckets[XHCI_RT_REQ_HIST_BOUNDS + 1];
	struct perf_hist rtReqHist; /* the sampled OUT request hooks' times */
};

/**
 * xhci_bus_addr() - Where the controller finds something in RAM.
 * @ctrl: the controller
 * @ptr: the 68k's pointer to it
 *
 * A controller sees the RAM dma_offset higher than the 68k does: 0x10_00000000 at
 * the RP1, 0 on every other machine today.  The offset is a multiple of 64 KB
 * (xhci_register() refuses another), so alignment and the 64 KB limits of TRBs
 * are the same on both sides, and flags can be ORed into the low bits.
 */
static inline bus_addr_t xhci_bus_addr(const struct xhci_ctrl *ctrl, const volatile void *ptr)
{
	return ctrl->dma_offset + (uintptr_t)ptr;
}

/**
 * xhci_ram_ptr() - The 68k's pointer for an address the controller gave, in an event or a context.
 * @ctrl: the controller
 * @bus_addr: the controller's address, without flags
 */
static inline void *xhci_ram_ptr(const struct xhci_ctrl *ctrl, bus_addr_t bus_addr)
{
	return (void *)(uintptr_t)u64_lo32(bus_addr - ctrl->dma_offset);
}

/* DMA cache maintenance comes straight from emu68-common's cache_ops.h
 * (cache_pre_dma / cache_post_dma / DMAF_NoSync), included above. */

/* The TRBs of one TD, in ring order. */
struct xhci_trb_list
{
	union xhci_trb **trb; /* array of cap entries, the first count of them used */
	u32 count;			  /* TRBs written */
	u32 cap;			  /* entries allocated; a TD can write fewer (align_at_link()) */
};

/**
 * xhci_trb_list_alloc() - Make an empty TRB list.
 * @ctrl: the controller
 * @trbs: the list
 * @cap: TRBs it has to hold
 *
 * The array comes from a slab for small TDs, the common case, and from metaPool
 * otherwise.
 *
 * Return: FALSE when no memory is left.
 */
static inline BOOL xhci_trb_list_alloc(struct xhci_ctrl *ctrl, struct xhci_trb_list *trbs, u32 cap)
{
	struct ExecBase *SysBase = ctrl->sysBase;
	trbs->count = 0;
	trbs->cap = cap;
	if (likely(cap <= XHCI_TD_SMALL_TRBS))
		trbs->trb = slab_alloc(&ctrl->trb_addr_slab);
	else
		trbs->trb = pool_alloc(ctrl->metaPool, cap * sizeof(union xhci_trb *));
	return trbs->trb != NULL;
}

/* Free a list's array; its cap says where that came from. */
static inline void xhci_trb_list_free(struct xhci_ctrl *ctrl, const struct xhci_trb_list *trbs)
{
	struct ExecBase *SysBase = ctrl->sysBase;
	if (likely(trbs->cap <= XHCI_TD_SMALL_TRBS))
		slab_free(&ctrl->trb_addr_slab, trbs->trb);
	else
		pool_free(ctrl->metaPool, trbs->trb);
}

/* Add the TRB just written to the ring. */
static inline void xhci_trb_list_add(struct xhci_trb_list *trbs, union xhci_trb *trb)
{
	trbs->trb[trbs->count++] = trb;
}

static inline void *xhci_malloc_page_bounded(struct xhci_ctrl *ctrl, u32 size, u32 align)
{
	/* A block aligned to round_up_pow2(size) cannot cross any power-of-two boundary
	 * >= size (it nests inside one self-aligned slot, and that slot divides the coarser
	 * boundary), so rounding the alignment up to cover the size makes the buffer never
	 * cross the controller PAGESIZE boundary.  align must be a power of two (callers pass
	 * XHCI_ALIGNMENT); size <= page_size for every caller. */
	struct ExecBase *SysBase = ctrl->sysBase;
	u32 eff = round_up_pow2_u32(size);
	if (eff < align)
		eff = align;

	void *ptr = dma_zalloc(ctrl->dmaPool, eff, size);
	if (ptr)
		cache_pre_dma(ptr, size, 0);
	return ptr;
}

u32 *xhci_find_next_capability(struct xhci_ctrl *ctrl, u32 cap_id, u32 *init_offset);
struct xhci_protocol_caps xhci_get_protocol_caps(u32 *base_address);

/**
 * xhci_deregister() - Unregister an XHCI controller
 *
 * @dev:	Controller device
 * Return: 0 if registered, -ve on error
 */
void xhci_deregister(struct xhci_ctrl *ctrl);

/**
 * xhci_register() - Register a new XHCI controller
 *
 * @ctrl:	the controller
 * @hccr:	its capability registers
 * @hcor:	its operational registers
 * @window:	the RAM its bus lets it reach, and at which offset
 * Return: 0 if registered, -ve on error
 */
s32 xhci_register(struct xhci_ctrl *ctrl, struct xhci_hccr *hccr,
				  struct xhci_hcor *hcor, const struct dt_dma_window *window);

/**
 * xhci_highest_bus_addr() - Tell which addresses a controller can use.
 * @hccr: its capability registers
 *
 * Without the 64-bit capability a controller ignores the high half of every
 * address it is given (xHCI 1.2 5.3.6, AC64).
 *
 * Return: the highest of them.
 */
static inline bus_addr_t xhci_highest_bus_addr(const struct xhci_hccr *hccr)
{
	return HCC_64BIT_ADDR(mmio_read32(&hccr->cr_hccparams1)) ? DMA_BUS_64BIT : DMA_BUS_32BIT;
}

/**
 * xhci_reset_quiesce() - halt the HC so all DMA stops (pre-reset quiesce)
 *
 * @ctrl:	Controller
 */
void xhci_reset_quiesce(struct xhci_ctrl *ctrl);

/**
 * xhci_reset() - halt and reset the HC, and wait until it is ready again
 *
 * @clock:	the clock (timing.h)
 * @hcor:	the controller's operational registers
 *
 * Busy-waits, for about 0.5 s at most.
 * Return: 0, -EBUSY when it does not halt, else the failed wait's error.
 */
s32 xhci_reset(const struct clock *clock, struct xhci_hcor *hcor);

/* Sleep on the unit task's persistent sleep timer with the transfer-plane
 * lock RELEASED.  Unit task only, holding xfer_lock exactly once (the port
 * handlers and the lifecycle ops).  Direct submits and aborts proceed during
 * the wait, so whatever the caller read from the hardware before is read
 * again after.  Nothing the unit task does itself can happen meanwhile: no
 * event is processed, so no transfer of any device ends, and no device comes
 * or goes.  That is for the short waits of a port's suspend and resume only:
 * a port reset takes too long and is not waited for.  (The timer is
 * task-bound, which is why the unit task owns it - see ctrl->sleep_timer;
 * without one the wait degrades to no wait.) */
void xhci_sleep_unlocked(struct xhci_ctrl *ctrl, u32 milliseconds);

#endif /* HOST_XHCI_H_ */
