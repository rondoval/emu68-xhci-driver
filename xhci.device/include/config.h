/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef XHCI_DEVICE_CONFIG_H
#define XHCI_DEVICE_CONFIG_H

#ifndef DEVICE_NAME
#define DEVICE_NAME "xhci-legacy.device"
#endif

#ifndef DEVICE_IDSTRING
#define DEVICE_IDSTRING "xhci USB 2.0/3.0 Host Controller Driver"
#endif

#ifndef DEVICE_VERSION
#define DEVICE_VERSION 1
#endif

#ifndef DEVICE_REVISION
#define DEVICE_REVISION 1
#endif

#ifndef DEVICE_USE_MSI
#define DEVICE_USE_MSI TRUE
#endif

/* Prefer MSI-X when the device and controller support it (falls back to MSI
 * then INTx).  Set FALSE to forbid MSI-X for this driver. */
#ifndef DEVICE_USE_MSIX
#define DEVICE_USE_MSIX TRUE
#endif

#define STACK_SIZE 65535
#define UNIT_TASK_PRIORITY 30
#define UNIT_TASK_POLL_DELAY_MS 100

/* Ctrl-Amiga-Amiga (deferred reset_guard path, xhci_reset_warn_tick): after the
 * warning, filesystems on USB drives still flush through us; a controller is
 * halted once no bulk request has arrived or been replied for this long, or this
 * long after the warning at the latest.  The keyboard resets the machine 10 s
 * after the warning whatever happens. */
#define XHCI_RESET_IDLE_MS 500
#define XHCI_RESET_DEADLINE_MS 7000
/* Command ring timeout: 5 seconds */
#define CMD_TIMEOUT_MS 5000
/* Stop Endpoint and Disable Slot wait for the transaction in progress, Address
 * Device for the SET_ADDRESS it sends.  Behind a hub's transaction translator
 * (TT) that has locked up, neither ever ends: when the command has been the
 * executing one for this long, the translator is reset (xhci_udev_reset_tt).
 * The first two normally take well below 1 ms, and a device has 50 ms for
 * SET_ADDRESS (USB 2.0 9.2.6.3). */
#define TT_RESET_AFTER_MS 200
/* After a Command Abort the xHC reports the ring stopped; a controller that
 * has not within this long is taken as stopped anyway, so the aborted command
 * and those queued behind it are not left unanswered (Linux waits 2 s too). */
#define CMD_ABORT_TIMEOUT_MS 2000
/* How long a request of the driver's own on EP0 may take. */
#define INTERNAL_REQUEST_TIMEOUT_MS 1000
/* The same for a device behind a TT.  That such a request gets no answer is how
 * a locked-up TT shows, and until the TT is reset every transfer of the other
 * devices behind it fails: their class drivers give up after some 20 failures
 * in a row, about 1.2 s.  A device has 50 ms to answer (USB 2.0 9.2.6.4). */
#define INTERNAL_REQUEST_TT_TIMEOUT_MS 250
/* The first request to a device the controller has just addressed (Address
 * Device without BSR: a USB 3 device) waits this long (xhci_udev_settle_ep0()).
 * USB 3.2 9.2.6.3 requires no recovery interval after SET_ADDRESS and USB 2.0
 * 9.2.6.3 allows 2 ms, but some devices need longer. */
#define SET_ADDRESS_SETTLE_MS 10

/* Target RT ISO IN scheduling horizon in ms */
#define RT_ISO_IN_TARGET_FRAMES 16
#define XHCI_INITIAL_SEGMENTS_PER_RING 2 // At least two: xhci_ring_td_fits() keeps a TD out of the segment it starts in
#define XHCI_SEGMENTS_PER_RING 4
#define XHCI_MAX_SEGMENTS_PER_RING 64 // Hard ceiling for dynamic transfer ring growth

/* Event ring sizing: fixed at startup */
#define XHCI_INITIAL_SEGS_PER_EVENT_RING 8

/* Minimum interval between interrupts (in 250ns intervals).  The interval
 * between interrupts will be longer if there are no events on the event ring.
 * Default is 4000 (1 ms). */
#define IRQ_INTERVAL 4000

#endif