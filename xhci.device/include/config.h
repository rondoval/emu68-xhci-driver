/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef XHCI_DEVICE_CONFIG_H
#define XHCI_DEVICE_CONFIG_H

#ifndef DEVICE_NAME
#define DEVICE_NAME "xhci.device"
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
 * halted once no bulk transfer has started or finished for this long, or this
 * long after the warning at the latest.  The keyboard resets the machine 10 s
 * after the warning whatever happens. */
#define XHCI_RESET_IDLE_MS 500
#define XHCI_RESET_DEADLINE_MS 7000
/* Command ring timeout: 5 seconds */
#define CMD_TIMEOUT_MS 5000
/* A Stop Endpoint waits for the transaction in progress.  Behind a hub's
 * transaction translator (TT) that has locked up, that transaction never ends:
 * when the stop has been the executing command for this long, the translator
 * is reset (xhci_udev_reset_tt).  A stop normally takes well below 1 ms. */
#define STOP_EP_TT_RESET_MS 200
/* After a Command Abort the xHC reports the ring stopped; a controller that
 * has not within this long is taken as stopped anyway, so the aborted command
 * and those queued behind it are not left unanswered (Linux waits 2 s too). */
#define CMD_ABORT_TIMEOUT_MS 2000

/* Target RT ISO IN scheduling horizon in ms */
#define RT_ISO_IN_TARGET_FRAMES 16
#define XHCI_INITIAL_SEGMENTS_PER_RING 2
#define XHCI_SEGMENTS_PER_RING 4
#define XHCI_MAX_SEGMENTS_PER_RING 64 // Hard ceiling for dynamic transfer ring growth

/* Event ring sizing: fixed at startup */
#define XHCI_INITIAL_SEGS_PER_EVENT_RING 8

/* Minimum interval between interrupts (IMOD, in 250 ns units).  The interval
 * between interrupts is longer when the event ring is idle.  160 = 40 us,
 * matching Linux's default interrupt moderation. */
#define IRQ_INTERVAL 160

/* Perf report cadence: unit-task ticks per [xhci] perf_report (~2 s). */
#define XHCI_PROF_REPORT_TICKS 20
/* PROFILE tier: one transfer event in this many is timed, with the RT-ISO
   stages inside it; a prime, so the sample never locks onto a stream's
   periodic work (a mix pass every 160 packets) */
#define XHCI_PROF_SAMPLE_STRIDE 31

#endif