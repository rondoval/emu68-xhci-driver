/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * TD construction layer (xhci-submit.c): TRB emission for control/bulk/
 * interrupt/iso TDs, ring-room policy and the doorbell/giveback protocol.
 * Sits above the pure ring/segment mechanics (xhci-ring.h) and the DMA
 * mapping (xhci-dma.h), and below the endpoint state machine
 * (xhci-endpoint.h), which owns every submit-policy decision —
 * xhci_ep_submit() is the only caller of xhci_submit_td().
 *
 * Every function here requires ctrl->xfer_lock held; the lock sites are the
 * unit-task work blocks and the direct entries (xhci-direct.c).
 */

#ifndef __XHCI_SUBMIT_H
#define __XHCI_SUBMIT_H

#include <exec/types.h>
#include <xhci/xhci-xfer.h>
#include <xhci/xhci-dma.h>

struct xhci_ctrl;
struct usb_device;
struct ep_context;
struct xhci_ring;
struct xhci_rt_td_desc;

/* xhci_submit_td outcome.  NO_ROOM leaves the io fully intact (its DMA
 * mapping included — the map is idempotent) so the endpoint can park it on
 * the pending queue; FAILED sets io->error and *err and has released the
 * mapping. */
enum xhci_submit_status
{
	XHCI_SUBMIT_OK = 0,
	XHCI_SUBMIT_NO_ROOM,
	XHCI_SUBMIT_FAILED,
};

/* Build and hand over one TD on ep_ring: map the payload, emit the TRBs,
 * register the TD (xhci_ep_set_receiving) and give the first TRB back with
 * the doorbell.  Policy (state gate, ring selection, queue-on-busy) lives in
 * the caller, xhci_ep_submit(). */
enum xhci_submit_status xhci_submit_td(struct usb_device *udev, struct ep_context *ep_ctx,
                                       struct xhci_ring *ep_ring, struct xhci_xfer *io,
                                       s8 *err);

/* RT ISO TD: no request object - the TD itself carries the payload.
 * An IN buffer belongs to the endpoint's staging slab (freed on
 * completion/teardown).  desc->signal says what its completion produces
 * (enum xhci_rt_signal).  defer_doorbell: the TD is handed over with the
 * run it opens or joins, by xhci_submit_giveback() at the run's end;
 * otherwise at once, with a doorbell.  Rides the endpoint's default ring -
 * RT-ISO endpoints never have streams. */
s8 xhci_submit_rt_td(struct usb_device *udev, struct ep_context *ep_ctx,
                     APTR buffer, u32 length, const struct xhci_rt_td_desc *desc, BOOL defer_doorbell);

/* Can a TD of needed_trbs TRBs go on the endpoint's DEFAULT ring now (room by
 * position, xhci_ring_td_fits())?  RT-ISO backpressure. */
BOOL xhci_submit_has_room(struct ep_context *ep_ctx, u32 needed_trbs);

/* Ring the deferred-giveback doorbell closing an RT-ISO scheduling run.
 * Default ring only: deferred doorbells are RT-ISO-only, and RT-ISO
 * endpoints never have streams. */
void xhci_submit_giveback(struct usb_device *udev, struct ep_context *ep_ctx);

/* Ring the doorbell for one transfer ring without touching its contents: the
 * controller (re)starts working on what is queued there.  The ring knows its
 * endpoint and, on a stream endpoint, its stream. */
void xhci_submit_ring_doorbell(struct usb_device *udev, struct xhci_ring *ring);

#endif /* __XHCI_SUBMIT_H */
