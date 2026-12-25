/* SPDX-License-Identifier: GPL-2.0-only */

#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/utility_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#define UTILITY_BASE_NAME ep_ctx->udev->controller->utilityBase
#include <proto/utility.h>
#endif

#include <exec/errors.h>

#include <memory.h>
#include <debug.h>
#include <config.h>
#include <minlist.h>

#include <xhci/xhci-endpoint.h>
#include <xhci/xhci-commands.h>
#include <xhci/xhci-td.h>
#include <xhci/xhci-udev.h>
#include <xhci/xhci.h>
#include <xhci/xhci-ring.h>
#include <xhci/xhci-context.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci-endpoint] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci-endpoint] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

struct ep_context
{
    struct usb_device *udev; /* back reference to device */
    struct ExecBase *sysBase; /* udev->sysBase, copied at create */
    u8 ep_index;             /* Endpoint context index (0-30) */
    enum ep_state state;     /* Current endpoint state */
    u32 max_packet_size;     /* Cached max packet size for this endpoint */
    u8 max_burst;            /* bMaxBurst (zero-based: 0 = 1 packet/burst) */

    IOReqList pending_reqs;             /* list of pending requests */
    TransferDescriptorList *active_tds; /* list of in-flight TDs */

    struct xhci_ring *ring; /* ring for this endpoint */

    IOReqList stop_abort_reqs;
    BOOL stop_process_timeouts;

    /* Driver-initiated STALL recovery already sent CLEAR_FEATURE(HALT) to the
     * device; the next stack-issued clear-halt is a duplicate and is answered
     * without a wire request (consumed by xhci_ep_consume_halt_synced). */
    BOOL halt_cleared_internally;

    /* CLEARING_TT: the CLEAR_TT_BUFFER requests the hub has yet to answer. */
    u8 tt_clears;

    /* xHCI EP Context Interval decoded to microframes-per-ESIT; set for every
     * endpoint at context creation (needed before RT hooks register). */
    u16 rt_uframes_per_esit;

    /* RT ISO streaming state - allocated when isochronous hooks are
     * registered; non-iso endpoints don't carry it. */
    struct rt_iso_state *rt;
};

/* Per-endpoint RT ISO streaming state (CMD_REGISTER_ISOCHRONOUS_HOOKS .. 
 * CMD_UNREGISTER_ISOCHRONOUS_HOOKS lifetime). */
struct rt_iso_state
{
    struct USBRealtimeHooks *hooks;     /* class-provided request/done hooks */
    struct USBIORequest *stop_pending;  /* STOPRTISO to reply once the pipe fully stopped */

    u16 direction; /* DIRECTION_IN / DIRECTION_OUT of the streaming endpoint */

    /* Frame tracking.  Microframe-resolution to satisfy ESIT rules:
     *  - ESIT >= 1ms: Frame ID begins on ESIT boundary (xHCI 4.11.2.5).
     *  - ESIT  < 1ms: all TDs in the same frame share a Frame ID.
     * next_uframe is the microframe offset for the next TD, mod 16384
     * (Frame ID is bits 13:3, an 11-bit field); advance by rt_uframes_per_esit. */
    u16 next_uframe;

    /* Cache the last RT ISO buffer so hooks can omit repeating it */
    APTR last_buffer;
    u32 last_filled;

    /* Inflight accounting */
    u32 inflight_tds_target; /* target number of inflight TDs based on scheduling horizon */
    u32 inflight_bytes;

    u32 ist; /* IST decoded to microframes, cached at RT ISO start */

    /* IN staging slab: created in xhci_ep_rt_iso_start, object size =
     * max_packet_size, capacity = inflight_tds_target.  Destroyed in
     * xhci_ep_set_rt_stopped and as a safety net on endpoint teardown. */
    struct slab_cache in_staging_slab;
    BOOL in_staging_active;
};

static void xhci_ep_clear_stop_processing(struct ep_context *ep_ctx);

/* Sole writer of ep_ctx->state - keeps every transition observable in one place. */
static void xhci_ep_transition(struct ep_context *ep_ctx, enum ep_state new_state)
{
    if (ep_ctx->state != new_state)
    {
        KprintfT("EP %lu state %lu -> %lu\n", (ULONG)ep_ctx->ep_index,
                 (ULONG)ep_ctx->state, (ULONG)new_state);
    }
    ep_ctx->state = new_state;
}

static void xhci_ep_destroy_rt_staging_slab(struct ep_context *ep_ctx)
{
    if (!ep_ctx->rt || !ep_ctx->rt->in_staging_active)
        return;
    slab_cache_destroy(&ep_ctx->rt->in_staging_slab);
    ep_ctx->rt->in_staging_active = FALSE;
}

BOOL xhci_ep_create_context(struct usb_device *udev, u8 ep_index, u32 max_packet_size, u8 max_burst)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct ep_context *ep_ctx = pool_zalloc(udev->controller->metaPool, sizeof(struct ep_context));
    if (!ep_ctx)
    {
        Kprintf("Failed to allocate ep_context for EP %ld\n", ep_index);
        return FALSE;
    }
    ep_ctx->udev = udev;
    ep_ctx->sysBase = udev->sysBase;
    ep_ctx->ep_index = ep_index;
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_IDLE);
    ep_ctx->max_packet_size = max_packet_size;
    ep_ctx->max_burst = max_burst;
    _NewMinList(&ep_ctx->pending_reqs);
    _NewMinList(&ep_ctx->stop_abort_reqs);
    ep_ctx->active_tds = xhci_td_create_list(udev->controller, ep_ctx);
    ep_ctx->ring = xhci_ring_alloc(udev->controller, XHCI_INITIAL_SEGMENTS_PER_RING, /*link_trbs*/ TRUE, /*is_event_ring*/ FALSE, ep_index, max_packet_size);
    if (!ep_ctx->active_tds || !ep_ctx->ring)
    {
        Kprintf("Failed to create resources for EP %ld\n", ep_index);
        if (ep_ctx->active_tds)
            xhci_td_destroy_list(ep_ctx->active_tds, ERR_ALLOC_ERROR);
        if (ep_ctx->ring)
            xhci_ring_free(udev->controller, ep_ctx->ring);
        pool_free(udev->controller->metaPool, ep_ctx);
        return FALSE;
    }

    xhci_ep_clear_stop_processing(ep_ctx);

    udev->ep_context[ep_index] = ep_ctx;
    return TRUE;
}

/**
 * xhci_ep_free_context() - Free one endpoint context and its ring.
 * @ep_ctx: the context; the controller must no longer use its ring
 * @reply_code: the answer for requests still queued or in flight on it
 */
void xhci_ep_free_context(struct ep_context *ep_ctx, s8 reply_code)
{
    struct usb_device *udev = ep_ctx->udev;
    struct ExecBase *SysBase = udev->sysBase;

    KprintfT("tearing down addr %lu EP %lu context, state %lu\n", (ULONG)udev->virtual_address, (ULONG)ep_ctx->ep_index, (ULONG)ep_ctx->state);
    struct MinNode *node;
    while ((node = RemHeadMinList(&ep_ctx->pending_reqs)) != NULL)
    {
        struct USBIORequest *req = (struct USBIORequest *)node;
        xhci_udev_io_reply_failed(udev->controller, req, reply_code);
    }

    xhci_td_destroy_list(ep_ctx->active_tds, reply_code);

    if (ep_ctx->rt)
    {
        if (ep_ctx->rt->stop_pending)
            xhci_udev_io_reply_failed(udev->controller, ep_ctx->rt->stop_pending, reply_code);
        xhci_ep_destroy_rt_staging_slab(ep_ctx);
        pool_free(udev->controller->metaPool, ep_ctx->rt);
        ep_ctx->rt = NULL;
    }

    xhci_ep_clear_stop_processing(ep_ctx);
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_IDLE);

    if (ep_ctx->ring)
        xhci_ring_free(udev->controller, ep_ctx->ring);

    pool_free(udev->controller->metaPool, ep_ctx);
}

void xhci_ep_destroy_contexts(struct usb_device *udev, s8 reply_code)
{
    for (int i = 0; i < USB_MAX_ENDPOINT_CONTEXTS; ++i)
    {
        struct ep_context *ep_ctx = udev->ep_context[i];
        if (ep_ctx)
        {
            xhci_ep_free_context(ep_ctx, reply_code);
            udev->ep_context[i] = NULL;
        }
    }
}

struct ep_context *xhci_ep_get_context_for_index(struct usb_device *udev, u8 ep_index)
{
    if (ep_index >= USB_MAX_ENDPOINT_CONTEXTS)
    {
        Kprintf("Invalid endpoint index %lu\n", (ULONG)ep_index);
        return NULL;
    }

    return udev->ep_context[ep_index];
}

void xhci_ep_set_max_packet_size(struct ep_context *ep_ctx, u32 max_packet_size)
{
    if (!ep_ctx || !ep_ctx->ring)
        return;

    xhci_ring_set_max_packet_size(ep_ctx->ring, max_packet_size);
    ep_ctx->max_packet_size = max_packet_size;
}

u32 xhci_ep_get_max_packet_size(struct ep_context *ep_ctx)
{
    return ep_ctx->max_packet_size;
}

u8 xhci_ep_get_max_burst(struct ep_context *ep_ctx)
{
    return ep_ctx->max_burst;
}

/*
 * endpoint - endpoint number (0-15)
 * ep_index - endpoint context index (0-30)
 * DCI - context index (1-31)
 * endpoint = DCI >> 1
 * DCI = ep_index + 1
 */

/* The endpoint is unusable until a recovery cycle (Set TR Deq -> set_idle) or
 * reconfiguration: fail everything in flight *and* queued so nothing
 * accumulates silently - new submissions are rejected by enqueue_td_internal
 * while in this state. */
void xhci_ep_set_failed(struct ep_context *ep_ctx)
{
    Kprintf("EP %lu state %lu -> FAILED\n", (ULONG)ep_ctx->ep_index, (ULONG)ep_ctx->state);
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_FAILED);
    xhci_ep_clear_stop_processing(ep_ctx);
    xhci_td_fail_all(ep_ctx->active_tds, ERR_HCI_ERROR);
    xhci_ep_flush(ep_ctx, ERR_HCI_ERROR);

    /* an iso stream is dead with the endpoint: nobody else answers its STOP */
    struct USBIORequest *stop_req = ep_ctx->rt ? ep_ctx->rt->stop_pending : NULL;
    if (stop_req)
    {
        ep_ctx->rt->stop_pending = NULL;
        xhci_udev_io_reply_failed(ep_ctx->udev->controller, stop_req, ERR_HCI_ERROR);
    }
}

void xhci_ep_enqueue(struct ep_context *ep_ctx, struct USBIORequest *io)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    if (io->driver_private_flags & REQ_ENQUEUED)
        AddHeadMinList(&ep_ctx->pending_reqs, (struct MinNode *)io);
    else
    {
        io->driver_private_flags |= REQ_ENQUEUED;
        AddTailMinList(&ep_ctx->pending_reqs, (struct MinNode *)io);
    }

    KprintfT("Ring busy, queued request cmd=%lu ep=%lu\n",
             (ULONG)io->req.io_Command,
             (ULONG)(io->endpoint & 0x0F));
}

/**
 * xhci_ep_dequeue() - Take a request off the endpoint's queue.
 * @ep_ctx: the endpoint, or NULL
 * @io: the request
 *
 * Return: TRUE when @io was on the queue; it is off it now.
 */
BOOL xhci_ep_dequeue(struct ep_context *ep_ctx, struct USBIORequest *io)
{
    if (!ep_ctx)
        return FALSE;
    struct ExecBase *SysBase = ep_ctx->sysBase;

    for (struct MinNode *node = ep_ctx->pending_reqs.mlh_Head; node->mln_Succ; node = node->mln_Succ)
    {
        if (node == (struct MinNode *)io)
        {
            Remove(&io->req.io_Message.mn_Node);
            return TRUE;
        }
    }
    return FALSE;
}

static void xhci_ep_schedule_next(struct ep_context *ep_ctx)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    struct MinNode *node;
    while ((node = RemHeadMinList(&ep_ctx->pending_reqs)))
    {
        struct USBIORequest *req = (struct USBIORequest *)node;

        KprintfT("starting queued request cmd=%lu ep=%lu\n",
                 (ULONG)req->req.io_Command,
                 (ULONG)(req->endpoint & 0x0F));

        s8 err;
        if (req->driver_private_flags & REQ_INTERNAL)
            err = xhci_udev_send_ctrl(ep_ctx->udev, req);
        else
            err = xhci_udev_send(req);
        if (err != ERR_NO_ERROR)
        {
            req->req.io_Error = err;
            xhci_udev_io_reply_failed(ep_ctx->udev->controller, req, err);
            continue;
        }

        /* If the request was deferred (ring full or ep busy), stop and wait for a
         * completion to free ring space. xhci_ep_set_idle() will re-enter here. */
        if ((struct MinNode *)req == ep_ctx->pending_reqs.mlh_Head)
            break;

        /* If the endpoint went idle immediately (e.g. zero-length or error), keep draining */
        if (xhci_ep_get_state(ep_ctx) == USB_DEV_EP_STATE_FAILED)
            return;
    }
}

/**
 * xhci_ep_set_idle() - A transfer or a recovery has ended: let the endpoint go on.
 * @ep_ctx: the endpoint
 *
 * After an abort or a timeout the controller has the endpoint stopped, and
 * goes on with the TDs left on the ring only when its doorbell rings
 * (xHCI 4.6.9).  Then the requests that wait on the endpoint's queue are sent.
 */
void xhci_ep_set_idle(struct ep_context *ep_ctx)
{
    if (xhci_td_is_empty(ep_ctx->active_tds))
        xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_IDLE);
    else if (ep_ctx->state == USB_DEV_EP_STATE_ABORTING)
    {
        xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RECEIVING);
        xhci_ring_kick_ep(ep_ctx->udev, ep_ctx->ep_index);
    }

    if (ep_ctx->pending_reqs.mlh_Head != (struct MinNode *)&ep_ctx->pending_reqs.mlh_Tail)
        xhci_ep_schedule_next(ep_ctx);
}

/**
 * xhci_ep_td_untracked() - Give up on a TD there is no memory to track.
 * @ep_ctx: the endpoint; it has failed, for the TD's TRBs are on its ring
 * @trbs: the TD's TRB list; freed
 * @trb_count: its entries
 */
static void xhci_ep_td_untracked(struct ep_context *ep_ctx, union xhci_trb **trbs, u32 trb_count)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    struct xhci_ctrl *ctrl = ep_ctx->udev->controller;

    Kprintf("Failed to add TD to active list\n");
    if (trb_count <= XHCI_TD_SMALL_TRBS)
        slab_free(&ctrl->trb_addr_slab, trbs);
    else
        pool_free(ctrl->metaPool, trbs);
    xhci_ep_set_failed(ep_ctx);
}

/**
 * xhci_ep_set_receiving() - Track the TD just written for a request.
 * @ep_ctx: the endpoint
 * @req: the request
 * @trbs: each TRB written; taken over
 * @timeout_ms: how long the TD may take, 0 for any time
 * @trb_count: entries of @trbs, at least one
 *
 * Return: FALSE when no memory is left: the endpoint has failed, and @req, with
 * its mapping, is still the caller's.
 */
BOOL xhci_ep_set_receiving(struct ep_context *ep_ctx, struct USBIORequest *req, union xhci_trb **trbs, u32 timeout_ms, u32 trb_count)
{
    if (!xhci_td_add(ep_ctx->active_tds, req, timeout_ms, trbs, trb_count))
    {
        xhci_ep_td_untracked(ep_ctx, trbs, trb_count);
        return FALSE;
    }

    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RECEIVING);
    return TRUE;
}

/* RT ISO submission: the TD owns the mapped span; the endpoint stays in
 * RT_ISO_RUNNING.  FALSE as of xhci_ep_set_receiving(). */
BOOL xhci_ep_set_receiving_rt(struct ep_context *ep_ctx, const struct xhci_dma_span *span,
                              u16 frame, u16 dir, BOOL staging, union xhci_trb **trbs, u32 trb_count)
{
    if (!xhci_td_add_rt(ep_ctx->active_tds, span, frame, dir, staging, trbs, trb_count))
    {
        xhci_ep_td_untracked(ep_ctx, trbs, trb_count);
        return FALSE;
    }

    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RT_ISO_RUNNING);
    return TRUE;
}

/**
 * xhci_ep_set_settling() - Hold new requests on EP0 of a device just addressed.
 * @ep_ctx: EP0
 *
 * They wait on its queue until xhci_ep_set_idle() (xhci_udev_settle_poll()).
 */
void xhci_ep_set_settling(struct ep_context *ep_ctx)
{
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_SETTLING);
}

/**
 * xhci_ep_go_on() - A recovery is over: let the endpoint go on, and what waited for it.
 * @ep_ctx: the endpoint; the controller has it stopped, with nothing left to change on its ring
 */
void xhci_ep_go_on(struct ep_context *ep_ctx)
{
    xhci_ep_set_idle(ep_ctx);

    /* A BOS/hub pre-fetch on EP0 may have STALLed or timed out mid-enumeration,
     * deferring the device's SET_CONFIGURATION until EP0 was recovered.  Both
     * the STALL (handle_reset_ep) and timeout (handle_stop_ring) recovery paths
     * end here, so this is the one safe point to resume a deferred
     * configuration. */
    if (ep_ctx->ep_index == 0)
        xhci_udev_op_advance(ep_ctx->udev, UDEV_OP_EVENT_EP0_RECOVERED);
}

/**
 * xhci_ep_set_clearing_tt() - Hold the endpoint until the hub has forgotten its failed transfer.
 * @ep_ctx: the endpoint, recovered from a halt otherwise
 * @requests: how many CLEAR_TT_BUFFER are about to go to the hub
 *
 * The transaction translator (TT) of a hub carries the transfers of a low or
 * full speed device, and keeps one that failed in a buffer.  Nothing may go to
 * the endpoint before that is cleared (xHCI 4.6.8): the hub would answer it
 * with what became of the old one.  New requests wait on the endpoint's queue
 * until each of the hub's answers has been reported (xhci_ep_tt_cleared()).
 */
void xhci_ep_set_clearing_tt(struct ep_context *ep_ctx, u8 requests)
{
    ep_ctx->tt_clears = requests;
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_CLEARING_TT);
}

/**
 * xhci_ep_tt_cleared() - A CLEAR_TT_BUFFER sent for the endpoint has ended.
 * @ep_ctx: the endpoint; it goes on after the last one
 *
 * Whether the hub did it, refused, or did not answer in time makes no
 * difference: there is nothing else to wait for.
 */
void xhci_ep_tt_cleared(struct ep_context *ep_ctx)
{
    if (ep_ctx->state != USB_DEV_EP_STATE_CLEARING_TT || --ep_ctx->tt_clears != 0)
        return;

    xhci_ep_go_on(ep_ctx);
}

void xhci_ep_set_resetting(struct ep_context *ep_ctx)
{
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RESETTING);

    /* Fail and free any in-flight TDs so callers get a reply before reset.
     * These are collateral of the recovery, not timeouts - ERR_TIMEOUT here
     * would feed Poseidon's dead-device counter +3 per request. */
    xhci_td_fail_all(ep_ctx->active_tds, IOERR_ABORTED);
}

void xhci_ep_set_aborting(struct ep_context *ep_ctx)
{
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_ABORTING);
}

static BOOL xhci_ep_has_stop_abort_requests(struct ep_context *ep_ctx)
{
    return ep_ctx->stop_abort_reqs.mlh_Head != (struct MinNode *)&ep_ctx->stop_abort_reqs.mlh_Tail;
}

static BOOL xhci_ep_append_stop_abort_request(struct ep_context *ep_ctx, struct USBIORequest *abort_req)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    IOReqNode *node = pool_alloc(ep_ctx->udev->controller->metaPool, sizeof(*node));
    if (!node)
        return FALSE;

    node->req = abort_req;
    AddTailMinList(&ep_ctx->stop_abort_reqs, (struct MinNode *)node);
    return TRUE;
}

static void xhci_ep_clear_stop_processing(struct ep_context *ep_ctx)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    struct MinNode *node;
    while ((node = RemHeadMinList(&ep_ctx->stop_abort_reqs)) != NULL)
        pool_free(ep_ctx->udev->controller->metaPool, node);

    ep_ctx->stop_process_timeouts = FALSE;
}

static void xhci_ep_prepare_stop_processing(struct ep_context *ep_ctx, struct USBIORequest *abort_req, BOOL process_timeouts)
{
    enum ep_state state = xhci_ep_get_state(ep_ctx);
    if (state != USB_DEV_EP_STATE_RECEIVING &&
        state != USB_DEV_EP_STATE_ABORTING)
        return;

    if (abort_req)
    {
        if (abort_req->req.io_Command == CMD_REQUEST_ISOCHRONOUS ||
            abort_req->req.io_Command == CMD_REGISTER_ISOCHRONOUS_HOOKS)
            return;

        if (!xhci_td_has_request(ep_ctx->active_tds, abort_req))
            return;

        if (!xhci_ep_append_stop_abort_request(ep_ctx, abort_req))
            return;
    }

    ep_ctx->stop_process_timeouts |= process_timeouts;

    if (ep_ctx->state != USB_DEV_EP_STATE_ABORTING)
    {
        xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_ABORTING);
        xhci_stop_ring(ep_ctx->udev, ep_ctx->ep_index);
    }
}

void xhci_ep_request_abort(struct ep_context *ep_ctx, struct USBIORequest *abort_req)
{
    if (!ep_ctx || !abort_req)
        return;

    xhci_ep_prepare_stop_processing(ep_ctx, abort_req, FALSE);
}

void xhci_ep_request_timeout_recovery(struct ep_context *ep_ctx)
{
    if (!ep_ctx)
        return;

    xhci_ep_prepare_stop_processing(ep_ctx, NULL, TRUE);
}

void xhci_ep_request_stop(struct ep_context *ep_ctx)
{
    if (!ep_ctx)
        return;

    enum ep_state state = xhci_ep_get_state(ep_ctx);
    if (state == USB_DEV_EP_STATE_ABORTING)
        return;

    if (state != USB_DEV_EP_STATE_RECEIVING &&
        state != USB_DEV_EP_STATE_RT_ISO_RUNNING &&
        state != USB_DEV_EP_STATE_RT_ISO_STOPPING)
        return;

    KprintfT("EP %lu state %lu -> ABORTING (stop requested)\n", (ULONG)ep_ctx->ep_index, (ULONG)state);
    xhci_ep_set_aborting(ep_ctx);
    xhci_stop_ring(ep_ctx->udev, ep_ctx->ep_index);
}

/* Stop the endpoint's ring ahead of a port suspend (U3).  Unlike abort/reset
 * flows the queued TDs stay on the ring untouched; xhci_ep_resume() restarts
 * them after the port returns to U0.  Returns TRUE if a Stop Endpoint command
 * was issued (the caller counts outstanding completions).  Endpoints already
 * in a recovery or RT ISO state are left alone. */
BOOL xhci_ep_request_suspend(struct ep_context *ep_ctx)
{
    if (!ep_ctx)
        return FALSE;

    switch (ep_ctx->state)
    {
    case USB_DEV_EP_STATE_IDLE:
    case USB_DEV_EP_STATE_RECEIVING:
        xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_SUSPENDED);
        xhci_stop_ring(ep_ctx->udev, ep_ctx->ep_index);
        return TRUE;
    default:
        return FALSE;
    }
}

/* Restart an endpoint after port resume: restore the pre-suspend state, kick
 * the doorbell if TDs are still queued, and drain any requests deferred while
 * suspended. */
void xhci_ep_resume(struct ep_context *ep_ctx)
{
    if (!ep_ctx || ep_ctx->state != USB_DEV_EP_STATE_SUSPENDED)
        return;

    if (xhci_td_is_empty(ep_ctx->active_tds))
        xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_IDLE);
    else
    {
        xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RECEIVING);
        xhci_ring_kick_ep(ep_ctx->udev, ep_ctx->ep_index);
    }

    xhci_ep_schedule_next(ep_ctx);
}

/**
 * xhci_ep_set_dropping() - The controller is about to lose the endpoint.
 * @ep_ctx: the endpoint
 *
 * A Configure Endpoint that drops it, or the Disable Slot of a device that
 * went away, is in flight or queued next.  New requests wait on the endpoint's
 * queue, what is on its ring stays there, and its own commands lead to no
 * further one: it would reach the controller behind the command that takes the
 * endpoint away, and after a Disable Slot its completion would find the device
 * freed.
 */
void xhci_ep_set_dropping(struct ep_context *ep_ctx)
{
    xhci_ep_clear_stop_processing(ep_ctx);
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_DROPPING);
}

/**
 * xhci_ep_request_drop() - Get the endpoint stopped for the command that drops it.
 * @ep_ctx: the endpoint
 *
 * A Configure Endpoint may only drop an endpoint that is Stopped, or Running
 * with nothing to do (xHCI 4.6.6).  The caller queues it right after this
 * call: the controller executes commands in ring order (xHCI 3.3), so a
 * command queued here, or in flight already, has stopped the endpoint by then
 * and nobody waits for it.
 */
void xhci_ep_request_drop(struct ep_context *ep_ctx)
{
    const enum ep_state state = ep_ctx->state;

    /* stopped for a port suspend: it stays so until the port resumes */
    if (state == USB_DEV_EP_STATE_SUSPENDED)
        return;

    const u32 hw_state = xhci_read_hw_ep_state(ep_ctx->udev, ep_ctx->ep_index);
    if (state == USB_DEV_EP_STATE_FAILED && (hw_state == EP_STATE_HALTED || hw_state == EP_STATE_ERROR))
        xhci_reset_ep(ep_ctx->udev, ep_ctx->ep_index); /* no Stop Endpoint gets it out of these */
    else if (state != USB_DEV_EP_STATE_ABORTING && state != USB_DEV_EP_STATE_RESETTING)
        xhci_stop_ring(ep_ctx->udev, ep_ctx->ep_index);

    xhci_ep_set_dropping(ep_ctx);
}

/**
 * xhci_ep_drop_failed() - The command that was to drop the endpoint failed.
 * @ep_ctx: the endpoint; one that was not being dropped is left alone
 *
 * The controller still has the endpoint, stopped.  What was in flight is
 * answered with IOERR_ABORTED: some of it may have completed meanwhile
 * without anybody looking.  The endpoint goes on with its queue once its ring
 * has been moved past that (handle_set_deq()).  On a device that went away
 * meanwhile nothing goes on: its Disable Slot is queued.
 */
void xhci_ep_drop_failed(struct ep_context *ep_ctx)
{
    struct usb_device *udev = ep_ctx->udev;
    if (ep_ctx->state != USB_DEV_EP_STATE_DROPPING || xhci_udev_going_away(udev))
        return;

    const u8 ep_index = ep_ctx->ep_index;

    xhci_ep_set_aborting(ep_ctx);
    xhci_td_fail_all(ep_ctx->active_tds, IOERR_ABORTED);

    /* it halted before the stop reached it: Set TR Dequeue is refused until a
     * Reset Endpoint has been there */
    if (xhci_read_hw_ep_state(udev, ep_index) == EP_STATE_HALTED)
        xhci_reset_ep(udev, ep_index);
    else
        xhci_set_deq_pointer(udev, ep_index, xhci_ring_get_new_dequeue_ptr(udev->controller, ep_ctx->ring));
}

/**
 * xhci_ep_process_stop() - Carry out the aborts and timeouts a stopped endpoint has waiting.
 * @ep_ctx: the endpoint.
 * @deq_ptr: set to where its ring has to be re-armed, 0 when the controller
 *	goes on by itself (xhci_td_retire()).
 *
 * Return: FALSE when it had none: it was stopped for something else.
 */
BOOL xhci_ep_process_stop(struct ep_context *ep_ctx, bus_addr_t *deq_ptr)
{
    *deq_ptr = 0;

    if (!xhci_ep_has_stop_abort_requests(ep_ctx) && !ep_ctx->stop_process_timeouts)
        return FALSE;

    const bus_addr_t stopped_deq_ptr = xhci_get_endpoint_deq_ptr(ep_ctx->udev, ep_ctx->ep_index);

    *deq_ptr = xhci_td_retire(ep_ctx->active_tds, ep_ctx->ring, &ep_ctx->stop_abort_reqs,
                              xhci_ram_ptr(ep_ctx->udev->controller, stopped_deq_ptr & ~(bus_addr_t)EP_CTX_CYCLE_MASK));

    xhci_ep_clear_stop_processing(ep_ctx);
    return TRUE;
}

enum ep_state xhci_ep_get_state(struct ep_context *ep_ctx)
{
    return ep_ctx->state;
}

u8 xhci_ep_get_ep_index(struct ep_context *ep_ctx)
{
    return ep_ctx->ep_index;
}

/**
 * xhci_ep_is_quiet() - Tell whether the endpoint has nothing to do.
 * @ep_ctx: the endpoint
 *
 * Return: TRUE when nothing is on its ring or its queue, and no recovery is
 * under way.
 */
BOOL xhci_ep_is_quiet(struct ep_context *ep_ctx)
{
    return ep_ctx->state == USB_DEV_EP_STATE_IDLE && xhci_td_is_empty(ep_ctx->active_tds) &&
           ep_ctx->pending_reqs.mlh_Head == (struct MinNode *)&ep_ctx->pending_reqs.mlh_Tail;
}

BOOL xhci_ep_is_expired(struct ep_context *ep_ctx)
{
    TransferDescriptorList *td_list = ep_ctx->active_tds;

    if (!td_list)
        return FALSE;

    return xhci_td_is_expired(td_list);
}

struct xhci_ring *xhci_ep_get_ring(struct ep_context *ep_ctx)
{
    return ep_ctx->ring;
}

BOOL xhci_ep_complete_by_trb(struct ep_context *ep_ctx, const union xhci_trb *trb,
                             u32 residue, BOOL short_packet,
                             struct xhci_td_completion *out, BOOL *deferred)
{
    *deferred = FALSE;

    if (!ep_ctx->active_tds)
        return FALSE;

    return xhci_td_complete_by_trb(ep_ctx->active_tds, trb, residue, short_packet,
                                   out, deferred);
}

/* First TRB of the oldest TD on the endpoint's ring (xhci_td_oldest_trb()). */
const union xhci_trb *xhci_ep_get_oldest_trb(struct ep_context *ep_ctx)
{
    return xhci_td_oldest_trb(ep_ctx->active_tds);
}

inline static u32 xhci_ep_get_active_td_count(struct ep_context *ep_ctx)
{
    return xhci_td_get_queued_td_count(ep_ctx->active_tds);
}

void xhci_ep_flush(struct ep_context *ep_ctx, s8 reply_code)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    struct MinNode *node;
    while ((node = RemHeadMinList(&ep_ctx->pending_reqs)) != NULL)
    {
        struct USBIORequest *req = (struct USBIORequest *)node;
        xhci_udev_io_reply_failed(ep_ctx->udev->controller, req, reply_code);
    }
}

void xhci_ep_mark_halt_synced(struct ep_context *ep_ctx)
{
    if (ep_ctx)
        ep_ctx->halt_cleared_internally = TRUE;
}

BOOL xhci_ep_consume_halt_synced(struct ep_context *ep_ctx)
{
    if (!ep_ctx || !ep_ctx->halt_cleared_internally)
        return FALSE;
    ep_ctx->halt_cleared_internally = FALSE;
    return TRUE;
}

/*
 * RT ISO functions
 */
void xhci_ep_set_rt_interval(struct ep_context *ep_ctx, u8 interval)
{
    /* xHCI EP Context Interval is log2 of microframes-per-ESIT. */
    ep_ctx->rt_uframes_per_esit = (u16)(1U << interval);
}

#define RT_ISO_SCHED_OFFSET_UFRAMES 32U
#define RT_ISO_FRAME_MASK 0x7ffU /* Frame ID modulus: 2048 frames */
#define RT_ISO_UF_MASK 0x3fffU   /* microframe modulus: 2048 frames * 8 = 16384 */
#define RT_UFRAME_TO_FRAME(uf) (((uf) >> 3) & RT_ISO_FRAME_MASK)

/* Earliest microframe HW can accept, rounded UP to the next ESIT boundary. */
static u16 xhci_rt_iso_min_uf(struct ep_context *ep_ctx)
{
    u32 mfindex = mmio_read32(&ep_ctx->udev->controller->run_regs->microframe_index);
    u32 raw = mfindex + ep_ctx->rt->ist + RT_ISO_SCHED_OFFSET_UFRAMES;
    u32 ivf_mask = (u32)ep_ctx->rt_uframes_per_esit - 1U;
    return (u16)(((raw + ivf_mask) & ~ivf_mask) & RT_ISO_UF_MASK);
}

/* If rt_next_uframe has fallen behind the HW window, advance it by whole
 * ESITs to the next valid slot >= min. Updates rt_next_uframe in place
 * so the caller's post-submit advance keeps the stream contiguous.
 * Returns the 11-bit Frame ID for the resulting microframe. */
static u16 xhci_rt_iso_clamp_frame(struct ep_context *ep_ctx)
{
    u16 uf = ep_ctx->rt->next_uframe;
    u16 min_uf = xhci_rt_iso_min_uf(ep_ctx);
    /* 14-bit signed delta to handle wraparound. */
    u16 raw_delta = (u16)(min_uf - uf) & RT_ISO_UF_MASK;
    s32 delta = (raw_delta >= 0x2000U) ? ((s32)raw_delta - 0x4000) : (s32)raw_delta;

    if (delta > 0)
    {
        u32 ivf_mask = (u32)ep_ctx->rt_uframes_per_esit - 1U;
        u32 advance = ((u32)delta + ivf_mask) & ~ivf_mask;
        uf = (u16)((uf + advance) & RT_ISO_UF_MASK);
        ep_ctx->rt->next_uframe = uf;
    }
    return RT_UFRAME_TO_FRAME(uf);
}

inline static void xhci_ep_rt_iso_update_counters(struct ep_context *ep_ctx, u32 length)
{
    /* Maintain RT ISO inflight counters. */
    if (ep_ctx->rt->inflight_bytes >= length)
        ep_ctx->rt->inflight_bytes -= length;
}

inline static void xhci_ep_rt_iso_zero_counters(struct ep_context *ep_ctx)
{
    ep_ctx->rt->inflight_bytes = 0;
}

/* Free a staging buffer that was allocated from this endpoint's iso_in_staging_slab.
 * Falls back to pool_free if the slab is no longer active (edge-case teardown guard). */
void xhci_ep_free_rt_iso_buffer(struct ep_context *ep_ctx, APTR data_buffer)
{
    if (!data_buffer)
        return;
    if (ep_ctx && ep_ctx->rt && ep_ctx->rt->in_staging_active)
        slab_free(&ep_ctx->rt->in_staging_slab, data_buffer);
}

static void xhci_ep_set_rt_stopped(struct ep_context *ep_ctx)
{
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RT_ISO_STOPPED);
    if (ep_ctx->rt)
    {
        ep_ctx->rt->stop_pending = NULL;
        ep_ctx->rt->last_buffer = NULL;
        ep_ctx->rt->last_filled = 0;
        xhci_ep_rt_iso_zero_counters(ep_ctx);
    }
    xhci_ep_destroy_rt_staging_slab(ep_ctx);
}

s8 xhci_ep_rt_iso_add_handler(struct ep_context *ep_ctx, struct USBIORequest *req)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    if (!req || !ep_ctx)
        return FALSE;

    if (ep_ctx->state != USB_DEV_EP_STATE_IDLE)
    {
        /* can only enable RT ISO if EP is idle */
        Kprintf("EP not idle. Current state: %lu\n", (ULONG)ep_ctx->state);
        return ERR_HCI_ERROR;
    }

    if (!ep_ctx->rt)
    {
        ep_ctx->rt = pool_zalloc(ep_ctx->udev->controller->metaPool, sizeof(struct rt_iso_state));
        if (!ep_ctx->rt)
        {
            Kprintf("Failed to allocate RT ISO state\n");
            return ERR_ALLOC_ERROR;
        }
    }

    xhci_ep_set_rt_stopped(ep_ctx);

    ep_ctx->rt->hooks = (struct USBRealtimeHooks *)req->data_buffer;
    ep_ctx->rt->direction = req->direction;

#ifdef TRACE
    struct USBRealtimeHooks *rt = (struct USBRealtimeHooks *)req->data_buffer;
    if (req->direction == DIRECTION_IN)
    {
        KprintfT("Added ISO handler: EP %lu in req hook: %lx, in done hook: %lx, prefetch: %lu\n", (ULONG)ep_ctx->ep_index, (ULONG)rt->input_request_hook, (ULONG)rt->input_done_hook, (ULONG)rt->max_output_prefetch);
    }
    else
    {
        KprintfT("Added ISO handler: EP %lu out req hook: %lx, out done hook: %lx, prefetch: %lu\n", (ULONG)ep_ctx->ep_index, (ULONG)rt->output_request_hook, (ULONG)rt->output_done_hook, (ULONG)rt->max_output_prefetch);
    }
#endif
    return ERR_NO_ERROR;
}

s8 xhci_ep_rt_iso_rem_handler(struct ep_context *ep_ctx, struct USBIORequest *req)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    if (!req || !ep_ctx)
    {
        Kprintf("Invalid parameters to remove RT ISO handler\n");
        return ERR_BAD_PARAMETERS;
    }

    if (!ep_ctx->rt || req->data_buffer != ep_ctx->rt->hooks)
    {
        Kprintf("Mismatched RT ISO handler removal request\n");
        return ERR_BAD_PARAMETERS;
    }

    /* Refused only while a TD or a STOP may still need the hooks: the client
     * frees them after this call whatever the answer.  So an endpoint that
     * failed, or is about to be dropped, lets go of them too. */
    if (ep_ctx->state == USB_DEV_EP_STATE_RT_ISO_RUNNING || ep_ctx->rt->stop_pending ||
        !xhci_td_is_empty(ep_ctx->active_tds))
    {
        Kprintf("RT ISO stream not stopped. Current state: %lu\n", (ULONG)ep_ctx->state);
        return ERR_HCI_ERROR;
    }

    xhci_ep_destroy_rt_staging_slab(ep_ctx);
    pool_free(ep_ctx->udev->controller->metaPool, ep_ctx->rt);
    ep_ctx->rt = NULL;
    if (ep_ctx->state == USB_DEV_EP_STATE_RT_ISO_STOPPED)
        xhci_ep_set_idle(ep_ctx);
    KprintfT("Successfully removed ISO handler\n");
    return ERR_NO_ERROR;
}

void xhci_ep_rt_iso_in(struct ep_context *ep_ctx, APTR buffer, u32 length, u32 act_len, u16 rt_frame)
{
    /* An interval that brought nothing gives the class nothing */
    if (act_len == 0)
    {
        xhci_ep_rt_iso_update_counters(ep_ctx, length);
        return;
    }

    /* Pull a destination buffer from the class, copy staged DMA into it, then signal completion. */
    struct USBBufferRequest rt_buffer_req;
    rt_buffer_req.frame = rt_frame;
    rt_buffer_req.flags = 0;
    rt_buffer_req.length = act_len;
    rt_buffer_req.data = NULL;

    CallHookPkt(ep_ctx->rt->hooks->input_request_hook, ep_ctx->rt->hooks, &rt_buffer_req);

    if (rt_buffer_req.data)
    {
        u32 copy_len = act_len < rt_buffer_req.length ? act_len : rt_buffer_req.length;
        memcpy(rt_buffer_req.data, buffer, copy_len);
        rt_buffer_req.length = copy_len;

        CallHookPkt(ep_ctx->rt->hooks->input_done_hook, ep_ctx->rt->hooks, &rt_buffer_req);
    }

    xhci_ep_rt_iso_update_counters(ep_ctx, length);
}

void xhci_ep_rt_iso_out(struct ep_context *ep_ctx, APTR buffer, u32 length, u32 act_len, u16 rt_frame)
{
    (void)buffer;

    if (ep_ctx->rt->hooks->output_done_hook)
    {
        /* OUT path: completion hook only. OutReqHook is before transfer. */
        struct USBBufferRequest rt_buffer_req;
        rt_buffer_req.data = buffer;
        rt_buffer_req.frame = rt_frame;
        rt_buffer_req.length = act_len;
        rt_buffer_req.flags = 0;
        CallHookPkt(ep_ctx->rt->hooks->output_done_hook, ep_ctx->rt->hooks, &rt_buffer_req);
    }

    xhci_ep_rt_iso_update_counters(ep_ctx, length);
}

/**
 * rt_queue_empty_out() - Send an interval the class had nothing for.
 * @ep_ctx: the OUT stream's endpoint.
 * @frame: the interval's frame.
 *
 * A request hook that gives no span gives an empty interval: it goes out as
 * a zero-length packet, as other hosts send it (AROS's pcixhci, denebusb),
 * so the stream keeps its timing and the done hook hears of the interval.
 * The pass ends with it: asking again at once would get the same answer.
 * Its completion asks the class again, as every TD's does: with nothing else
 * in flight nothing else would, and the stream stayed silent until the next
 * START.  A class that keeps answering empty costs an interrupt an interval.
 */
static void rt_queue_empty_out(struct ep_context *ep_ctx, u16 frame)
{
    s8 ret = xhci_ring_enqueue_rt_td(ep_ctx->udev, ep_ctx->ep_index, NULL, 0, frame, DIRECTION_OUT, FALSE,
                                     TRUE /* RT ISO defers doorbell to per-run giveback */);
    if (ret != ERR_NO_ERROR)
    {
        Kprintf("RT ISO empty TD failed %ld\n", (LONG)ret);
        return;
    }
    ep_ctx->rt->next_uframe = (u16)(((u32)ep_ctx->rt->next_uframe + ep_ctx->rt_uframes_per_esit) & RT_ISO_UF_MASK);
}

static void xhci_ep_schedule_rt_iso_out(struct ep_context *ep_ctx)
{
    u32 prefetch_bytes = ep_ctx->rt->hooks->max_output_prefetch;
    struct xhci_ctrl *ctrl = ep_ctx->udev->controller;

    while (ep_ctx->rt->inflight_bytes < prefetch_bytes)
    {
        /* Don't enqueue if the ring can't fit one more TRB+spare; try to grow first */
        if (!xhci_ring_has_room(ep_ctx, 2))
        {
            if (!xhci_ring_grow(ctrl, xhci_ep_get_ring(ep_ctx), XHCI_SEGMENTS_PER_RING) ||
                !xhci_ring_has_room(ep_ctx, 2))
                break;
        }

        /* CFC controllers pin Frame ID to a slot; without CFC the HW chooses
         * via SIA, but we still hand the user hook a monotonic frame counter. */
        u16 frame = ctrl->cfc_supported
                        ? xhci_rt_iso_clamp_frame(ep_ctx)
                        : RT_UFRAME_TO_FRAME(ep_ctx->rt->next_uframe);

        struct USBBufferRequest rt_buffer_req;
        rt_buffer_req.length = prefetch_bytes;
        rt_buffer_req.data = ep_ctx->rt->last_buffer;
        rt_buffer_req.flags = 0;
        rt_buffer_req.frame = frame; /* monotonic frame counter to avoid jumps */

        KprintfT("RT ISO OUT sched frame=%lu len=%lu inflight_bytes=%lu inflight_tds=%lu\n",
                 (ULONG)frame,
                 (ULONG)rt_buffer_req.length,
                 (ULONG)ep_ctx->rt->inflight_bytes,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx));

        CallHookPkt(ep_ctx->rt->hooks->output_request_hook, ep_ctx->rt->hooks, &rt_buffer_req);

        if (!rt_buffer_req.data || rt_buffer_req.length == 0)
        {
            KprintfT("RT ISO hook provided no buffer/length\n");
            rt_queue_empty_out(ep_ctx, frame);
            break;
        }

        u32 offset = 0;
        if (rt_buffer_req.data == ep_ctx->rt->last_buffer)
        {
            offset = ep_ctx->rt->last_filled;
        }
        else
        {
            ep_ctx->rt->last_buffer = rt_buffer_req.data;
        }
        ep_ctx->rt->last_filled = offset + rt_buffer_req.length;

        u32 length = rt_buffer_req.length;
        s8 ret = xhci_ring_enqueue_rt_td(ep_ctx->udev, ep_ctx->ep_index,
                                         (APTR)((u8 *)rt_buffer_req.data + offset), length,
                                         frame, DIRECTION_OUT, FALSE,
                                         TRUE /* RT ISO defers doorbell to per-run giveback */);
        if (ret != ERR_NO_ERROR)
        {
            Kprintf("RT ISO submit failed %ld\n", (LONG)ret);
            break;
        }

        ep_ctx->rt->next_uframe = (u16)(((u32)ep_ctx->rt->next_uframe + ep_ctx->rt_uframes_per_esit) & RT_ISO_UF_MASK);
        ep_ctx->rt->inflight_bytes += length;
        KprintfT("RT ISO OUT queued frame=%lu len=%lu inflight_bytes=%lu inflight_tds=%lu\n",
                 (ULONG)frame,
                 (ULONG)length,
                 (ULONG)ep_ctx->rt->inflight_bytes,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx));
    }

    xhci_ring_giveback(ep_ctx->udev, ep_ctx);
}

static void xhci_ep_schedule_rt_iso_in(struct ep_context *ep_ctx)
{
    struct xhci_ctrl *ctrl = ep_ctx->udev->controller;

    u32 inflight = xhci_ep_get_active_td_count(ep_ctx);
    while (inflight < ep_ctx->rt->inflight_tds_target)
    {
        /* Same backpressure rule as the OUT path: bail before alloc if no room. */
        if (!xhci_ring_has_room(ep_ctx, 2))
        {
            if (!xhci_ring_grow(ctrl, xhci_ep_get_ring(ep_ctx), XHCI_SEGMENTS_PER_RING) ||
                !xhci_ring_has_room(ep_ctx, 2))
                break;
        }

        u16 frame = ctrl->cfc_supported
                        ? xhci_rt_iso_clamp_frame(ep_ctx)
                        : RT_UFRAME_TO_FRAME(ep_ctx->rt->next_uframe);
        const u32 packet_size = ep_ctx->max_packet_size;

        APTR staging = slab_alloc(&ep_ctx->rt->in_staging_slab);
        if (!staging)
        {
            Kprintf("Failed to alloc RT ISO staging buffer\n");
            break;
        }

        KprintfT("RT ISO IN sched frame=%lu maxpkt=%lu inflight_bytes=%lu inflight_tds=%lu\n",
                 (ULONG)frame,
                 (ULONG)packet_size,
                 (ULONG)ep_ctx->rt->inflight_bytes,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx));

        s8 ret = xhci_ring_enqueue_rt_td(ep_ctx->udev, ep_ctx->ep_index,
                                         staging, packet_size, frame, DIRECTION_IN,
                                         TRUE /* staging buffer, freed on completion */,
                                         TRUE /* RT ISO defers doorbell to per-run giveback */);
        if (ret != ERR_NO_ERROR)
        {
            slab_free(&ep_ctx->rt->in_staging_slab, staging);
            Kprintf("RT ISO submit failed %ld\n", (LONG)ret);
            break;
        }
        ++inflight;

        ep_ctx->rt->next_uframe = (u16)(((u32)ep_ctx->rt->next_uframe + ep_ctx->rt_uframes_per_esit) & RT_ISO_UF_MASK);
        ep_ctx->rt->inflight_bytes += packet_size;
        KprintfT("RT ISO IN queued frame=%lu len=%lu inflight_bytes=%lu inflight_tds=%lu\n",
                 (ULONG)frame,
                 (ULONG)packet_size,
                 (ULONG)ep_ctx->rt->inflight_bytes,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx));
    }

    xhci_ring_giveback(ep_ctx->udev, ep_ctx);
}

/**
 * xhci_ep_rt_iso_stopped() - A stream with nothing left in flight has stopped.
 * @ep_ctx: the stream's endpoint.
 *
 * Nothing of the run is kept for the next START: the IN staging slab goes (a
 * START builds its own, and one built over it would leak it), and so do the
 * OUT pipeline's byte count and the span a class was filling, which TDs
 * dropped on the way out would leave behind.  Then the client's STOP is
 * answered.
 */
static void xhci_ep_rt_iso_stopped(struct ep_context *ep_ctx)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    struct USBIORequest *stop_req = ep_ctx->rt ? ep_ctx->rt->stop_pending : NULL;

    xhci_ep_set_rt_stopped(ep_ctx);
    if (!stop_req)
        return;

    stop_req->req.io_Error = ERR_NO_ERROR;
    ReplyMsg((struct Message *)stop_req);
}

/**
 * xhci_ep_rt_iso_ring_empty() - A stopping stream's ring ran empty.
 * @ep_ctx: the stream's endpoint, in RT_ISO_STOPPING.
 *
 * The controller reports the ring empty (Ring Underrun or Overrun, xHCI
 * 4.10.3.1).  With nothing left on the list the stop is done.  A TD that is
 * left owes an event, and it is one of two kinds: queued after the ring ran
 * empty, with this event already on its way, so the controller serves it now;
 * or missed without an event (xHCI 4.10.3.2), so nothing will ever name it.
 * The event does not tell them apart: a controller older than xHCI 1.1 names
 * no TRB in it.  Giving back a TD the controller still serves would free its
 * IN buffer while the controller writes into it.  So the endpoint is stopped
 * first (xhci_ep_request_stop()); its Stop Endpoint completion gives up what
 * is left (xhci_ep_rt_iso_give_up()), and the Set TR Dequeue after it ends
 * the stop (xhci_ep_rt_iso_ring_moved()).
 */
void xhci_ep_rt_iso_ring_empty(struct ep_context *ep_ctx)
{
    if (xhci_td_is_empty(ep_ctx->active_tds))
        xhci_ep_rt_iso_stopped(ep_ctx);
    else
        xhci_ep_request_stop(ep_ctx);
}

BOOL xhci_ep_has_rt_iso(struct ep_context *ep_ctx)
{
    return ep_ctx->rt != NULL;
}

BOOL xhci_ep_rt_iso_stop_pending(struct ep_context *ep_ctx)
{
    return ep_ctx->rt && ep_ctx->rt->stop_pending;
}

void xhci_ep_rt_iso_give_up(struct ep_context *ep_ctx)
{
    xhci_td_fail_all(ep_ctx->active_tds, IOERR_ABORTED);
}

void xhci_ep_rt_iso_ring_moved(struct ep_context *ep_ctx)
{
    xhci_ep_rt_iso_stopped(ep_ctx);
}

void xhci_ep_schedule_rt_iso(struct ep_context *ep_ctx)
{
    if (ep_ctx->state != USB_DEV_EP_STATE_RT_ISO_RUNNING)
    {
        if (xhci_td_is_empty(ep_ctx->active_tds))
            xhci_ep_rt_iso_stopped(ep_ctx);
        return;
    }

    /* handle deferred queue - pending */
    xhci_ep_schedule_next(ep_ctx);

    if (!ep_ctx->rt)
    {
        Kprintf("No RT ISO state\n");
        xhci_ep_set_failed(ep_ctx);
        return;
    }

    if (ep_ctx->rt->direction == DIRECTION_IN)
        xhci_ep_schedule_rt_iso_in(ep_ctx);
    else
        xhci_ep_schedule_rt_iso_out(ep_ctx);
}

s8 xhci_ep_rt_iso_start(struct ep_context *ep_ctx)
{
    struct ExecBase *SysBase = ep_ctx->sysBase;
    if (ep_ctx->state != USB_DEV_EP_STATE_RT_ISO_STOPPED)
    {
        Kprintf("EP not in RT_ISO_STOPPED\n");
        return ERR_HCI_ERROR;
    }

    /* HCSPARAMS2.IST is 4 bits (xHCI 5.3.6): bit 3 selects the unit of bits[2:0]
     * — 0 = microframes (0..7), 1 = frames (0..7, i.e. 0..56 microframes).
     * Normalize to microframes once so users can add to MFINDEX directly. */
    u32 ist_raw = HCS_IST(mmio_read32(&ep_ctx->udev->controller->hccr->cr_hcsparams2));
    ep_ctx->rt->ist = (ist_raw & 0x8U) ? ((ist_raw & 0x7U) << 3) : (ist_raw & 0x7U);
    ep_ctx->rt->next_uframe = xhci_rt_iso_min_uf(ep_ctx);
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RT_ISO_RUNNING);

    const u32 uframes_per_td = ep_ctx->rt_uframes_per_esit ? (u32)ep_ctx->rt_uframes_per_esit : 1U;
    const u32 target_uframes = RT_ISO_IN_TARGET_FRAMES * 8U;
    ep_ctx->rt->inflight_tds_target = (target_uframes + uframes_per_td - 1U) / uframes_per_td;

    /* Build the per-endpoint IN staging slab now that we know both the packet size
     * and the target inflight depth.  OUT endpoints have no staging buffer. */
    if (ep_ctx->rt->direction == DIRECTION_IN && ep_ctx->max_packet_size > 0)
    {
        slab_cache_init(&ep_ctx->rt->in_staging_slab, SysBase,
                        ep_ctx->udev->controller->metaPool,
                        ep_ctx->udev->controller->dmaPool,
                        ep_ctx->max_packet_size,
                        DMA_ALIGN_MIN,
                        ep_ctx->rt->inflight_tds_target);
        ep_ctx->rt->in_staging_active = TRUE;
    }

    KprintfT("Starting RT ISO stream: IST=%lu uframes rt_next_uframe=%lu target_ms=%lu target_uframes=%lu uframes_per_td=%lu target_tds=%lu\n",
             (ULONG)ep_ctx->rt->ist,
             (ULONG)ep_ctx->rt->next_uframe,
             (ULONG)RT_ISO_IN_TARGET_FRAMES,
             (ULONG)target_uframes,
             (ULONG)uframes_per_td,
             (ULONG)ep_ctx->rt->inflight_tds_target);

    xhci_ep_schedule_rt_iso(ep_ctx);
    return ERR_NO_ERROR;
}

s8 xhci_ep_rt_iso_stop(struct ep_context *ep_ctx, struct USBIORequest *req)
{
    /* stopped already for the command that drops the endpoint, but not ended:
     * the answer to that command ends the stream, and this STOP with it */
    const BOOL dropping = ep_ctx->state == USB_DEV_EP_STATE_DROPPING && !xhci_td_is_empty(ep_ctx->active_tds);

    if (!ep_ctx->rt || (ep_ctx->state != USB_DEV_EP_STATE_RT_ISO_RUNNING && !dropping))
    {
        Kprintf("EP not in RT_ISO_RUNNING\n");
        return ERR_HCI_ERROR;
    }

    if (ep_ctx->rt->hooks != req->data_buffer)
    {
        Kprintf("bad params\n");
        return ERR_BAD_PARAMETERS;
    }

    if (ep_ctx->rt->stop_pending)
    {
        Kprintf("STOPRTISO already pending\n");
        return ERR_HCI_ERROR;
    }

    ep_ctx->rt->stop_pending = req;
    if (dropping)
        return ERR_NO_ERROR;

    if (xhci_td_is_empty(ep_ctx->active_tds))
        xhci_ep_rt_iso_stopped(ep_ctx);
    else
    {
        KprintfT("RT ISO stopping addr=%lu ep=%lu inflight_tds=%lu inflight_bytes=%lu\n",
                 (ULONG)req->virtual_address,
                 (ULONG)ep_ctx->ep_index,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx),
                 (ULONG)ep_ctx->rt->inflight_bytes);
        xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RT_ISO_STOPPING);
    }
    return ERR_NO_ERROR;
}