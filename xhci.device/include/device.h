// SPDX-License-Identifier: GPL-2.0-only
#ifndef _XHCI_DEVICE_H
#define _XHCI_DEVICE_H

#if defined(__INTELLISENSE__)
#define asm(x)
#define __attribute__(x)
#endif

#include <exec/devices.h>
#include <exec/types.h>
#include <exec/semaphores.h>
#include <exec/interrupts.h>

#include <reset_guard.h>
#include <devtree.h>
#include <hw_claim.h>
#include <intline.h>

#include <types.h>
#include <exec/io.h>

#define LIB_MIN_VERSION 39 /* we use memory pools */

/* Below pcie.library (-41), which we OpenLibrary() from our resident init, and
 * above the Neptune ROM set (-45 and below) that psdAddHardware()es us.  Negative
 * because the Emu68 module window - devicetree.resource and friends, which live in
 * Emu68's own Z3 board ROM - only opens at `romboot` (-40); see pcie_private.h.
 * Only matters in a Kickstart ROM: RamLib ignores this field for a DEVS: copy. */
#define DEVICE_PRIORITY (-42)

#define COMMAND_PROCESSED 1
#define COMMAND_SCHEDULED 0

/* Driver-private command: a root-hub transfer the direct path defers to the
 * unit task (struct xhci_rh_submit_msg, xhci-direct.h). */
#define CMD_INTERNAL_RH_SUBMIT (CMD_NONSTD + 0x100)

struct XHCIDevice;

/* Where a unit's controller is */
enum xhci_controller
{
	XHCI_BCM2711, /* on board: the OTG port of a Pi 4 or CM4 */
	XHCI_RP1,     /* on board: one of the two in the RP1, a Pi 5's I/O chip */
	XHCI_PCI,     /* on PCI(e): a Pi 4's VL805, a USB card */
};

struct XHCIUnit
{
	struct Unit unit;
	struct ExecBase *sysBase; /* the device's, copied at unit creation */
	APTR memoryPool;
	struct XHCIDevice *device;

	/* config */
	LONG unitNumber;
	enum xhci_controller controller;

	/* state */
	struct Task *task;
	struct xhci_ctrl *xhci_ctrl;

	/* Ctrl-Amiga-Amiga drain (xhci_reset_warn_tick, unit task only) */
	UBYTE reset_phase;      /* enum xhci_reset_phase */
	UWORD reset_ticks;      /* unit-task ticks since the warning was seen */
	UWORD reset_idle_ticks; /* consecutive ticks with no bulk activity */
	u32 reset_activity;     /* xhci_ctrl->bulk_activity at the previous tick */
	/* An onboard unit's hold on its controller against other drivers for it
	 * (a PCI controller's is its board's PRM_BoardOwner) */
	struct hw_claim onboard_claim;

	struct Interrupt irq_isr;
	struct int_line irq_line; /* XHCI_BCM2711, XHCI_RP1: the controller's line at the device's interrupt library (intline.h) */
	BYTE irq_signal;
	BOOL msi_enabled; /* MSI or MSI-X: the runtime gate is the vector mask, not IMAN.IE */
	char vendor_str[5];
	char device_str[5];
};

struct XHCIDevice
{
	struct Device device;
	ULONG segList;
	struct ExecBase *sysBase; /* cached: $4 is an Amiga-bus read on PiStorm */
	struct Library *utilityBase;
	struct int_service interrupts; /* intline.h: interrupt.library, or gic400.library where there is none. Not open until the first unit of a controller that is no PCI board opens */
	struct Library *pcieBase;    /* NULL until first PCIe unit opens */
	struct reset_guard resetGuard; /* pre-reset DMA quiesce hooks */
	struct SignalSemaphore openLock; /* held through each open and close, whose waits break Exec's Forbid(); expunge only tries it */
	volatile UBYTE resetWarned;        /* Ctrl-Amiga-Amiga seen: the unit tasks drain, then halt */
	volatile UWORD resetPendingUnits;  /* units still to halt; the last one reports done */

	struct MinList units;
};

/* Ctrl-Amiga-Amiga drain of one unit (XHCIUnit.reset_phase). */
enum xhci_reset_phase
{
	XHCI_RESET_NONE,     /* no warning seen */
	XHCI_RESET_DRAINING, /* serving the filesystems' last bulk transfers */
	XHCI_RESET_HALTED,   /* controller halted, done reported */
};

/* device.c: one unit has halted after the warning; the last one reports done. */
void xhci_device_reset_unit_done(struct XHCIDevice *base);

void beginIO(struct IORequest *io asm("a1"), struct XHCIDevice *base asm("a6"));
LONG abortIO(struct IORequest *io asm("a1"), struct XHCIDevice *base asm("a6"));

/* Lazy-open pcie.library (v3+) on first PCIe unit access */
s32 xhci_open_pcie_library(struct XHCIDevice *base);

/* Lazy-open the library that serves interrupts (intline.h) on first access to a unit of a
 * controller that is no PCI board: a board's interrupt is pcie.library's */
s32 xhci_open_interrupts(struct XHCIDevice *base);

/* Unit interface */
s32 UnitTaskStart(struct XHCIUnit *unit);
void UnitTaskStop(struct XHCIUnit *unit);

s32 UnitOpen(struct XHCIUnit *unit, LONG unitNumber);
s32 UnitClose(struct XHCIUnit *unit);
void UnitResetPci(struct XHCIUnit *unit);

void ProcessCommand(struct IORequest *io);

s32 xhci_int_enable(struct XHCIUnit *unit);
void xhci_int_shutdown(struct XHCIUnit *unit);
void xhci_int_rearm(struct XHCIUnit *unit);

#endif