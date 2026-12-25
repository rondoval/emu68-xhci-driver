// SPDX-License-Identifier: GPL-2.0-only
#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#endif

#include <exec/errors.h>
#include <devices/hcd_api.h>

#include <xhci/xhci.h>
#include <xhci/ch9.h>
#include <xhci/usb_defs.h>
#include <xhci/xhci-commands.h>
#include <xhci/xhci-root-hub.h>
#include <xhci/xhci-descriptors.h>
#include <xhci/xhci-endpoint.h>
#include <xhci/xhci-udev.h>
#include <xhci/xhci-ring.h>
#include <xhci/xhci-context.h>
#include <xhci/xhci-lpm.h>
#include <xhci/xhci-hub.h>

#include <config.h>
#include <device.h>
#include <debug.h>
#include <bits.h>
#include <byteorder.h>
#include <memory.h>
#include <minlist.h>
#include <timing.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci-udev] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci-udev] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

/* Move udev to a new virtual address.  The sole writer of the migration, so
 * the invariant map[addr] == udev <=> udev->virtual_address == addr lives in
 * one place. */
static void xhci_udev_remap(struct xhci_ctrl *ctrl, struct usb_device *udev, u16 new_addr)
{
    if (ctrl->devices_by_virtual_address[udev->virtual_address] == udev)
        ctrl->devices_by_virtual_address[udev->virtual_address] = NULL;
    ctrl->devices_by_virtual_address[new_addr] = udev;
    udev->virtual_address = new_addr;
}

struct usb_device *xhci_udev_alloc(struct xhci_ctrl *ctrl, u16 virtual_address)
{
    if (!ctrl || virtual_address > USB_MAX_ADDRESS)
        return NULL;
    struct ExecBase *SysBase = ctrl->sysBase;

    if (ctrl->devices_by_virtual_address[virtual_address])
        xhci_udev_free(ctrl->devices_by_virtual_address[virtual_address]);

    struct usb_device *udev = pool_zalloc(ctrl->metaPool, sizeof(*udev));
    if (!udev)
    {
        Kprintf("Failed to allocate usb_device for addr %lu\n", (ULONG)virtual_address);
        goto nothing;
    }

    udev->virtual_address = virtual_address;
    udev->controller = ctrl;
    udev->sysBase = ctrl->sysBase;
    udev->speed = ctrl->pending_parent_speed;

    _NewMinList(&udev->configurations);

    /* Allocate the (output) device context that will be used in the HC. */
    udev->out_ctx = xhci_alloc_container_ctx(ctrl, XHCI_CTX_TYPE_DEVICE);
    if (!udev->out_ctx)
    {
        Kprintf("Failed to allocate out context for addr %lu\n", (ULONG)virtual_address);
        goto free_udev;
    }
    KprintfT("out_ctx bytes=%lx size=%lu\n",
             (ULONG)udev->out_ctx->bytes, (ULONG)udev->out_ctx->size);

    /* Allocate the (input) device context for address device command */
    udev->in_ctx = xhci_alloc_container_ctx(ctrl, XHCI_CTX_TYPE_INPUT);
    if (!udev->in_ctx)
    {
        Kprintf("Failed to allocate in context for addr %lu\n", (ULONG)virtual_address);
        goto destroy_out_ctx;
    }
    KprintfT("in_ctx bytes=%lx size=%lu\n",
             (ULONG)udev->in_ctx->bytes, (ULONG)udev->in_ctx->size);

    ctrl->devices_by_virtual_address[virtual_address] = udev;
    return udev;

destroy_out_ctx:
    xhci_free_container_ctx(ctrl, udev->out_ctx);
free_udev:
    pool_free(ctrl->metaPool, udev);
nothing:
    return NULL;
}

struct usb_device *xhci_udev_get(struct XHCIUnit *unit, u16 virtual_address)
{
    if (!unit || !unit->xhci_ctrl || virtual_address > USB_MAX_ADDRESS)
        return NULL;

    struct xhci_ctrl *ctrl = unit->xhci_ctrl;
    struct usb_device *udev = ctrl->devices_by_virtual_address[virtual_address];
    if (!udev)
    {
        // We'll be only creating contexts for newly detected devices
        if (virtual_address != 0 && virtual_address != xhci_roothub_get_address(ctrl->root_hub))
            return NULL;
        KprintfT("new device addr=%lu\n", (ULONG)virtual_address);
        udev = xhci_udev_alloc(ctrl, virtual_address);
    }

    return udev;
}

static void xhci_udev_flush(struct usb_device *udev, s8 reply_code)
{
    if (!udev)
        return;

    struct xhci_ctrl *ctrl = udev->controller;
    if (!ctrl)
        return;
    KprintfT("flushing device addr=%lu slot=%lu\n", (ULONG)udev->virtual_address, (ULONG)udev->slot_id);

    if (udev->virtual_address == xhci_roothub_get_address(ctrl->root_hub))
    {
        xhci_roothub_abort_int_request(ctrl->root_hub);
    }

    /* before the requests are answered: a SET_INTERFACE failed by the device's
     * removal must not switch it back */
    xhci_ep_switch_forget(udev);
    xhci_ep_destroy_contexts(udev, reply_code);
}

void xhci_udev_free(struct usb_device *udev)
{
    if (!udev)
        return;
    struct ExecBase *SysBase = udev->sysBase;

    struct xhci_ctrl *ctrl = udev->controller;
    if (!ctrl)
        return;

    xhci_udev_flush(udev, ERR_TIMEOUT);

    struct MinNode *node;
    while ((node = RemHeadMinList(&udev->configurations)) != NULL)
    {
        struct usb_config *conf = (struct usb_config *)node;
        pool_free(ctrl->metaPool, conf);
    }

    if (udev->in_ctx)
        xhci_free_container_ctx(udev->controller, udev->in_ctx);
    if (udev->out_ctx)
        xhci_free_container_ctx(udev->controller, udev->out_ctx);

    ctrl->dcbaa->dev_context_ptrs[udev->slot_id] = 0;
    ctrl->devices_by_virtual_address[udev->virtual_address] = NULL;
    ctrl->devices_by_slot_id[udev->slot_id] = NULL;
    pool_free(ctrl->metaPool, udev);
}

s8 xhci_udev_send_ctrl(struct usb_device *udev, struct USBIORequest *io)
{
    if (!udev || !io)
    {
        Kprintf("no IO request provided?\n");
        return ERR_BAD_PARAMETERS;
    }

    u32 timeout_ms = 0;
    if ((io->flags & DRIVER_FLAG_TIMEOUT_DEFINED))
        timeout_ms = io->timeout;

    s8 ret = xhci_ring_enqueue_td(udev, io, timeout_ms, FALSE);

    return ret;
}

/**
 * xhci_udev_settle_ep0() - Hold a request until the device has settled at the
 * address the controller just gave it.
 * @udev: the device; its Address Device (without BSR) sent SET_ADDRESS
 * @req: the request that waited for the address
 *
 * EP0 queues @req, and any request after it, for SET_ADDRESS_SETTLE_MS, until
 * xhci_udev_settle_poll() starts the queue.  An abort or the device's removal
 * answers a request on the queue as any other.
 */
void xhci_udev_settle_ep0(struct usb_device *udev, struct USBIORequest *req)
{
    struct xhci_ctrl *ctrl = udev->controller;
    struct ep_context *ep0 = xhci_ep_get_context_for_index(udev, 0);

    xhci_ep_set_settling(ep0);
    xhci_ep_enqueue(ep0, req);
    ctrl->settle_pending = TRUE;
    ctrl->settle_due_us = get_time(&ctrl->clock) + SET_ADDRESS_SETTLE_MS * 1000U;
}

/**
 * xhci_udev_settle_poll() - Start the EP0 queues once their settling is over.
 * @ctrl: the controller
 *
 * All settling EP0s start together, once the last to begin is done: one that
 * began earlier waits up to SET_ADDRESS_SETTLE_MS longer.
 *
 * Return: microseconds until they are done, 0 when none settles.
 */
u32 xhci_udev_settle_poll(struct xhci_ctrl *ctrl)
{
    if (!ctrl->settle_pending)
        return 0;

    const s32 wait_us = (s32)(ctrl->settle_due_us - get_time(&ctrl->clock));
    if (wait_us > 0)
        return (u32)wait_us;

    ctrl->settle_pending = FALSE;
    for (u32 addr = 0; addr <= USB_MAX_ADDRESS; ++addr)
    {
        struct usb_device *udev = ctrl->devices_by_virtual_address[addr];
        struct ep_context *ep0 = udev ? xhci_ep_get_context_for_index(udev, 0) : NULL;
        if (ep0 && xhci_ep_get_state(ep0) == USB_DEV_EP_STATE_SETTLING)
            xhci_ep_set_idle(ep0);
    }
    return 0;
}

/**
 * Issue an internal GET_DESCRIPTOR(hub) on EP0 before CONFIG_EP for hubs.
 * On completion, the hub descriptor data is cached and CONFIG_EP is issued
 * with the correct slot context fields.
 */
static BOOL xhci_udev_fetch_hub_descriptor(struct usb_device *udev)
{
    if (!udev || !udev->controller)
        return FALSE;
    struct ExecBase *SysBase = udev->sysBase;

    struct xhci_ctrl *ctrl = udev->controller;

    /* Choose descriptor type based on device speed */
    const u8 desc_type = (udev->speed >= USB_SPEED_SUPER) ? USB_DT_SS_HUB : USB_DT_HUB;
    const u8 desc_len = (desc_type == USB_DT_SS_HUB) ? 12 : 9;

    u8 *buf = dma_alloc(ctrl->dmaPool, DMA_ALIGN_MIN, desc_len);
    struct USBIORequest *io = pool_zalloc(ctrl->metaPool, sizeof(*io));
    if (!io || !buf)
    {
        Kprintf("xhci_udev_fetch_hub_descriptor: alloc failed, falling back to SET_CONFIGURATION without hub data\n");
        if (buf)
            dma_free(ctrl->dmaPool, buf);
        if (io)
            pool_free(ctrl->metaPool, io);
        return FALSE;
    }

    io->req.io_Command = CMD_REQUEST_CONTROL;
    io->req.io_Flags = IOF_QUICK;
    io->driver_private_flags = REQ_INTERNAL | REQ_ENQUEUED | REQ_HUB_DESC_FETCH;

    io->setup.bmRequestType = USB_DIR_IN | USB_RT_HUB;
    io->setup.bRequest = USB_REQ_GET_DESCRIPTOR;
    io->setup.wValue = le16((u16)(desc_type << 8));
    io->setup.wIndex = 0;
    io->setup.wLength = le16(desc_len);

    io->virtual_address = udev->virtual_address;
    io->data_buffer = buf;
    io->data_buffer_length = desc_len;
    io->direction = DIRECTION_IN;

    KprintfT("Fetching hub descriptor (type=0x%02lx len=%lu) for addr=%lu before CONFIG_EP\n",
             (ULONG)desc_type, (ULONG)desc_len, (ULONG)udev->virtual_address);

    /* Submit directly to the transfer ring — xhci_ep_enqueue only queues
     * for later and requires a completion event to drain, but EP0 may be
     * idle right now so nothing would ever kick the queue. */
    s8 ring_ret = xhci_ring_enqueue_td(udev, io, 1000, FALSE);
    if (ring_ret != ERR_NO_ERROR)
    {
        Kprintf("xhci_udev_fetch_hub_descriptor: ring_enqueue_td failed (%ld), falling back\n", (LONG)ring_ret);
        dma_free(ctrl->dmaPool, buf);
        pool_free(ctrl->metaPool, io);
        return FALSE;
    }

    return TRUE;
}

/**
 * Issue an internal GET_DESCRIPTOR(BOS, phase-1 header only) on EP0.
 * The caller stashes the request as UDEV_OP_CONFIGURE before calling; on failure
 * this leaves the stash intact so the caller can run the deferred config.
 * Returns TRUE if the fetch was submitted (SET_CONFIGURATION is deferred),
 * FALSE if the fetch could not be submitted (caller proceeds normally).
 */
static BOOL xhci_udev_fetch_bos(struct usb_device *udev)
{
    if (!udev || !udev->controller)
        return FALSE;
    struct ExecBase *SysBase = udev->sysBase;

    struct xhci_ctrl *ctrl = udev->controller;

    u8 *buf = dma_alloc(ctrl->dmaPool, DMA_ALIGN_MIN, sizeof(struct usb_bos_descriptor));
    struct USBIORequest *io = pool_zalloc(ctrl->metaPool, sizeof(*io));
    if (!io || !buf)
    {
        Kprintf("xhci_udev_fetch_bos: alloc failed\n");
        if (buf)
            dma_free(ctrl->dmaPool, buf);
        if (io)
            pool_free(ctrl->metaPool, io);
        return FALSE;
    }

    io->req.io_Command = CMD_REQUEST_CONTROL;
    io->req.io_Flags = IOF_QUICK;
    io->driver_private_flags = REQ_INTERNAL | REQ_ENQUEUED | REQ_BOS_FETCH;

    io->setup.bmRequestType = USB_DIR_IN | USB_TYPE_STANDARD | USB_RECIP_DEVICE;
    io->setup.bRequest = USB_REQ_GET_DESCRIPTOR;
    io->setup.wValue = le16((u16)(USB_DT_BOS << 8));
    io->setup.wIndex = 0;
    io->setup.wLength = le16((u16)sizeof(struct usb_bos_descriptor));

    io->virtual_address = udev->virtual_address;
    io->data_buffer = buf;
    io->data_buffer_length = (u32)sizeof(struct usb_bos_descriptor);
    io->direction = DIRECTION_IN;

    KprintfT("Fetching BOS header for addr=%lu before CONFIG_EP\n",
             (ULONG)udev->virtual_address);

    s8 ring_ret = xhci_ring_enqueue_td(udev, io, 1000, FALSE);
    if (ring_ret != ERR_NO_ERROR)
    {
        Kprintf("xhci_udev_fetch_bos: ring_enqueue_td failed (%ld)\n", (LONG)ring_ret);
        dma_free(ctrl->dmaPool, buf);
        pool_free(ctrl->metaPool, io);
        return FALSE;
    }

    return TRUE;
}

/**
 * internal_free() - Free an internal request that has ended, and tell the endpoint that waits for it.
 * @ctrl: the controller
 * @io: the request; its data buffer is freed already, or was never there
 */
static void internal_free(struct xhci_ctrl *ctrl, struct USBIORequest *io)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    struct usb_device *udev = NULL;
    const u32 waiter = io->reserved3;

    if (io->driver_private_flags & REQ_TT_CLEAR)
        udev = ctrl->devices_by_slot_id[REQ_WAITER_SLOT(waiter)];
    pool_free(ctrl->metaPool, io);

    struct ep_context *ep_ctx = udev ? xhci_ep_get_context_for_index(udev, REQ_WAITER_EP(waiter)) : NULL;
    if (ep_ctx)
        xhci_ep_tt_cleared(ep_ctx);
}

/* Hooks for responding to requests for lower layer */
void xhci_udev_io_reply_failed(struct xhci_ctrl *ctrl, struct USBIORequest *io, s8 err)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    if (io)
    {
        /* a SET_INTERFACE the device rejected waits for the controller to
         * switch back (xhci_ep_switch_answer()) */
        struct usb_device *owner = (io->virtual_address <= USB_MAX_ADDRESS)
                                       ? ctrl->devices_by_virtual_address[io->virtual_address]
                                       : NULL;
        if (owner && xhci_ep_switch_answer(owner, io, &err))
            return;

        io->req.io_Error = err;
        if (io->req.io_Command == CMD_REQUEST_BULK)
            ctrl->bulk_activity++; /* xhci_reset_warn_tick */

        /* Internal, reply-less requests (IOF_QUICK + magic tag).  Free the
         * transfer's payload buffer and the request struct, but do NOT resume
         * any deferred work from here: a BOS/hub pre-fetch that STALLs leaves
         * EP0 halted, and resuming the stashed SET_CONFIGURATION before EP0 has
         * been recovered just re-STALLs the SET_CONFIGURATION transfer in an
         * endless loop.  the UDEV_OP_CONFIGURE stash stays put and is
         * resumed from handle_set_deq() once the EP0 reset/stop recovery
         * completes. */
        if (io->driver_private_flags & REQ_INTERNAL)
        {
            /* Internal EP0 requests are fire-and-forget; without this line a
             * device rejecting e.g. SET_FEATURE(U1/U2_ENABLE) or SET_SEL would
             * be invisible.  But "device gone" (ERR_TIMEOUT) and "transfer
             * cancelled" (IOERR_ABORTED) are the expected outcome when a hub or
             * device is torn down: in-flight clear-halt / CLEAR_TT_BUFFER
             * recovery races the physical removal and floods the log.  Keep
             * those at debug level; a genuine device-level reject (STALL /
             * Request Error) never reports timeout/aborted, so it stays loud. */
            if (err == ERR_TIMEOUT || err == IOERR_ABORTED)
                KprintfT("internal EP0 request retired (device gone): addr %lu bmReqType=%02lx bReq=%02lx wValue=%lu err=%ld\n",
                         (ULONG)io->virtual_address, (ULONG)io->setup.bmRequestType,
                         (ULONG)io->setup.bRequest, (ULONG)le16(io->setup.wValue), (LONG)err);
            else
                Kprintf("internal EP0 request failed: addr %lu bmReqType=%02lx bReq=%02lx wValue=%lu err=%ld\n",
                        (ULONG)io->virtual_address, (ULONG)io->setup.bmRequestType,
                        (ULONG)io->setup.bRequest, (ULONG)le16(io->setup.wValue), (LONG)err);

            /* A rejected SET_SEL ends the LPM sequence (no device-initiated
             * U1/U2); free the op slot. */
            if ((io->driver_private_flags & REQ_SET_SEL) && ctrl)
            {
                struct usb_device *udev = ctrl->devices_by_virtual_address[io->virtual_address];
                if (udev)
                    xhci_udev_lpm_enable_end(udev);
            }
            if (ctrl && io->data_buffer)
                dma_free(ctrl->dmaPool, io->data_buffer);
            if (ctrl)
                internal_free(ctrl, io);
            return;
        }

        KprintfT("addr %lu EP %lu err=%ld\n", (ULONG)io->virtual_address, (ULONG)io->endpoint, (LONG)err);
        ReplyMsg((struct Message *)io);
    }
}

static void xhci_udev_handle_hub_prefetch(struct usb_device *udev, struct USBIORequest *io)
{
    struct xhci_ctrl *ctrl = udev->controller;

    /* ss_hub_desc was cached by xhci_udev_parse_control_message before we got
     * here; mark it so a repeat SET_CONFIGURATION skips the re-fetch (and, for
     * SS hubs, the chained BOS fetch below). */
    udev->hub_desc_fetched = TRUE;

    KprintfT("Hub descriptor pre-fetch done for addr=%lu (ports=%lu tt=%lu)\n",
             (ULONG)udev->virtual_address,
             (ULONG)udev->ss_hub_desc.bNbrPorts,
             (ULONG)udev->tt_think_time);

    if (ctrl && io->data_buffer)
    {
        dma_free(ctrl->dmaPool, io->data_buffer);
        io->data_buffer = NULL;
    }

    /* SS hubs: chain a BOS fetch so the hub's own U1/U2 exit latencies are
     * known — they are needed to compute Max Exit Latency for any downstream
     * device.  the UDEV_OP_CONFIGURE stash stays put and the BOS completion
     * (or EP0-recovery) path runs the deferred SET_CONFIGURATION. */
    if (udev->speed >= USB_SPEED_SUPER && xhci_udev_fetch_bos(udev))
        return;

    /* Hub data is cached (or the BOS fetch wasn't submitted): run the deferred
     * SET_CONFIGURATION now. */
    xhci_udev_run_pending_set_config(udev);
}

/* Reset the per-device multi-step operation slot to idle. */
static void xhci_udev_op_clear(struct usb_device *udev)
{
    udev->op.op = UDEV_OP_NONE;
    udev->op.step = 0;
    udev->op.waits = 0;
    udev->op.arg = 0;
    udev->op.stash = NULL;
}

/**
 * xhci_udev_restart_ep0() - Let EP0's queue go on.
 * @udev: the device
 *
 * A SET_INTERFACE or SET_CONFIGURATION that waited there for a switch or an
 * LPM enable to end (xhci_udev_switch_waits()) goes next.  A busy EP0 restarts
 * its queue itself when its transfer completes.
 */
void xhci_udev_restart_ep0(struct usb_device *udev)
{
    struct ep_context *ep0 = xhci_ep_get_context_for_index(udev, 0);
    if (ep0 && xhci_ep_get_state(ep0) == USB_DEV_EP_STATE_IDLE)
        xhci_ep_set_idle(ep0);
}

/**
 * udev_in_ctx_busy() - Whether a command in flight uses the device's input context.
 * @udev: the device
 *
 * An endpoint switch and an LPM enable build theirs in udev->in_ctx, and the
 * controller reads it only when it runs the command.
 *
 * Return: TRUE while one of them is under way.
 */
static BOOL udev_in_ctx_busy(const struct usb_device *udev)
{
    return udev->ep_switch.phase != EP_SWITCH_NONE || udev->op.op == UDEV_OP_LPM_ENABLE;
}

/**
 * xhci_udev_switch_waits() - Hold a SET_INTERFACE or SET_CONFIGURATION while
 * the device is busy.
 * @udev: the device
 * @io: the request
 *
 * One endpoint switch at a time, and none during an LPM enable
 * (udev_in_ctx_busy()).  @io waits on EP0's queue
 * until xhci_udev_restart_ep0() sends it again.
 *
 * Return: TRUE when @io waits.
 */
static BOOL xhci_udev_switch_waits(struct usb_device *udev, struct USBIORequest *io)
{
    struct ep_context *ep0 = xhci_ep_get_context_for_index(udev, 0);
    if (!ep0 || !udev_in_ctx_busy(udev))
        return FALSE;

    xhci_ep_enqueue(ep0, io);
    return TRUE;
}

/**
 * xhci_udev_lpm_enable_end() - End the LPM enable in flight, if any.
 * @udev: the device
 *
 * The sequence is done or given up; it holds no request.  A switch that
 * waited for it goes next.
 */
void xhci_udev_lpm_enable_end(struct usb_device *udev)
{
    if (udev->op.op != UDEV_OP_LPM_ENABLE)
        return;

    xhci_udev_op_clear(udev);
    xhci_udev_restart_ep0(udev);
}

/* Program the configuration and issue CONFIG_EP for req (the stashed
 * SET_CONFIGURATION travels onward as the command's completion request).
 * While the device is busy (xhci_udev_switch_waits()), req waits on EP0's
 * queue and comes back through xhci_udev_ctrl_set_config(). */
static void xhci_udev_do_set_config(struct usb_device *udev, struct USBIORequest *req)
{
    if (xhci_udev_switch_waits(udev, req))
        return;

    const u8 config_value = (u8)(le16(req->setup.wValue) & 0xffU);
    s8 ret = xhci_set_configuration(udev, config_value, req);
    if (ret != ERR_NO_ERROR)
    {
        Kprintf("SET_CONFIGURATION failed after pre-fetch\n");
        xhci_udev_io_reply_failed(udev->controller, req, ret);
    }
}

/**
 * Run the device SET_CONFIGURATION that was deferred behind a BOS/hub pre-fetch.
 * Consumes the UDEV_OP_CONFIGURE stash.  Must only be called once EP0 is idle
 * and its ring is clean — i.e. from the pre-fetch success path, or from
 * handle_set_deq() after an EP0 STALL/timeout recovery has completed
 * (UDEV_OP_EVENT_EP0_RECOVERED).
 */
void xhci_udev_run_pending_set_config(struct usb_device *udev)
{
    if (udev->op.op != UDEV_OP_CONFIGURE)
        return;

    struct USBIORequest *orig_req = udev->op.stash;
    xhci_udev_op_clear(udev);
    if (!orig_req)
        return;

    /* AbortIO came during the pre-fetch (xhci_td_abort_req()) */
    if (orig_req->driver_private_flags & REQ_ABORTED)
        xhci_udev_io_reply_failed(udev->controller, orig_req, IOERR_ABORTED);
    else
        xhci_udev_do_set_config(udev, orig_req);
}

/* Phase 1 of the BOS pre-fetch: validate the 5-byte header and issue the
 * full-length BOS fetch.  Returns TRUE if phase 2 was submitted (the
 * UDEV_OP_CONFIGURE stash stays put; the caller must not run set-config yet);
 * FALSE if it should give up and run the deferred SET_CONFIGURATION now.  On
 * submit or a post-free give-up *pbuf is cleared so the caller does not double
 * free; a header-validation give-up leaves *pbuf for the caller to free. */
static BOOL xhci_udev_bos_prefetch_phase1(struct usb_device *udev, u8 **pbuf)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;
    u8 *buf = *pbuf;

    KprintfT("HUB descriptor pre-fetch phase 1: total length field is %lu\n",
             (ULONG)le16(((struct usb_bos_descriptor *)buf)->wTotalLength));
    const struct usb_bos_descriptor *hdr = (const struct usb_bos_descriptor *)buf;
    if (hdr->bDescriptorType != USB_DT_BOS || hdr->bNumDeviceCaps == 0)
        return FALSE;

    u16 total = le16(hdr->wTotalLength);
    if (total <= (u16)sizeof(struct usb_bos_descriptor) || total > 512u)
    {
        Kprintf("BOS wTotalLength %lu out of range\n", (unsigned)total);
        return FALSE;
    }

    dma_free(ctrl->dmaPool, buf);
    *pbuf = NULL;

    u8 *buf2 = dma_alloc(ctrl->dmaPool, DMA_ALIGN_MIN, (u32)total);
    struct USBIORequest *io2 = pool_zalloc(ctrl->metaPool, sizeof(*io2));
    if (!io2 || !buf2)
    {
        Kprintf("xhci_udev_handle_bos_prefetch: phase-2 alloc failed\n");
        if (buf2)
            dma_free(ctrl->dmaPool, buf2);
        if (io2)
            pool_free(ctrl->metaPool, io2);
        return FALSE;
    }

    io2->req.io_Command = CMD_REQUEST_CONTROL;
    io2->req.io_Flags = IOF_QUICK;
    io2->driver_private_flags = REQ_INTERNAL | REQ_ENQUEUED | REQ_BOS_FETCH;

    io2->setup.bmRequestType = USB_DIR_IN | USB_TYPE_STANDARD | USB_RECIP_DEVICE;
    io2->setup.bRequest = USB_REQ_GET_DESCRIPTOR;
    io2->setup.wValue = le16((u16)(USB_DT_BOS << 8));
    io2->setup.wIndex = 0;
    io2->setup.wLength = le16(total);

    io2->virtual_address = udev->virtual_address;
    io2->data_buffer = buf2;
    io2->data_buffer_length = (u32)total;
    io2->direction = DIRECTION_IN;

    s8 ring_ret = xhci_ring_enqueue_td(udev, io2, 1000, FALSE);
    if (ring_ret != ERR_NO_ERROR)
    {
        Kprintf("xhci_udev_handle_bos_prefetch: phase-2 enqueue failed (%ld)\n", (LONG)ring_ret);
        dma_free(ctrl->dmaPool, buf2);
        pool_free(ctrl->metaPool, io2);
        return FALSE;
    }

    /* Phase 2 in flight; the UDEV_OP_CONFIGURE stash stays put */
    return TRUE;
}

static void xhci_udev_handle_bos_prefetch(struct usb_device *udev, struct USBIORequest *io)
{
    struct xhci_ctrl *ctrl = udev->controller;
    u8 *buf = io->data_buffer;
    KprintfT("BOS descriptor pre-fetch done for addr=%lu\n", (ULONG)udev->virtual_address);

    io->data_buffer = NULL;

    if (io->req.io_Error != ERR_NO_ERROR || !buf)
        goto run_set_config;

    if (io->data_buffer_length == (u32)sizeof(struct usb_bos_descriptor))
    {
        /* Phase 1: validate header and issue the full-BOS fetch. */
        if (xhci_udev_bos_prefetch_phase1(udev, &buf))
            return; /* phase 2 in flight */
    }
    else
    {
        /* Phase 2: hand the full BOS off to the LPM module, which parses the
         * Device Capability descriptors into udev's LPM fields and computes the
         * SEL/PEL/MEL parameters. */
        xhci_lpm_parse_bos_caps(udev, buf, io->data_buffer_length);
    }

run_set_config:
    /* BOS handling is terminal here (phase-2 parse, or a give-up path); cache it
     * so a repeat SET_CONFIGURATION reuses the LPM data instead of re-fetching.
     * The phase-1 success path returns earlier and does not reach this label. */
    udev->bos_fetched = TRUE;
    if (buf)
        dma_free(ctrl->dmaPool, buf);

    xhci_udev_run_pending_set_config(udev);
}

/**
 * Complete a successful internal (REQ_INTERNAL) request: run any deferred
 * pre-fetch completion handler, free transient payload buffers and release the
 * io struct.  Only used on the success path (xhci_udev_io_reply_data) where EP0
 * is healthy; the failure path frees the request directly and resumes the
 * deferred SET_CONFIGURATION from handle_set_deq() after EP0 recovery.
 */
static void xhci_udev_complete_internal(struct usb_device *udev, struct USBIORequest *io)
{
    struct xhci_ctrl *ctrl = udev->controller;

    /* Hub descriptor pre-fetch completion: now run the full
     * SET_CONFIGURATION + CONFIG_EP with real hub data available.
     * On the success path xhci_udev_parse_control_message already ran, so
     * xhci_hub_handle_get_descriptor cached ss_hub_desc + tt_think_time. */
    if (io->driver_private_flags & REQ_HUB_DESC_FETCH)
        xhci_udev_handle_hub_prefetch(udev, io);

    if (io->driver_private_flags & REQ_BOS_FETCH)
        xhci_udev_handle_bos_prefetch(udev, io);

    /* SET_SEL OUT transfer completed: free its 6-byte payload buffer and, now
     * that the device knows the exit latencies, enable device-initiated U1/U2
     * (UDEV_OP_LPM_ENABLE step 1).  A failed SET_SEL goes through
     * xhci_udev_io_reply_failed instead, which ends the op. */
    if (io->driver_private_flags & REQ_SET_SEL)
    {
        if (ctrl && io->data_buffer)
        {
            dma_free(ctrl->dmaPool, io->data_buffer);
            io->data_buffer = NULL;
        }
        xhci_udev_op_advance(udev, UDEV_OP_EVENT_SET_SEL_DONE);
    }

#ifdef TRACE
    /* Confirm the device actually accepted the LPM feature enables (rejects
     * land in xhci_udev_io_reply_failed instead). */
    if (io->setup.bRequest == USB_REQ_SET_FEATURE &&
        io->setup.bmRequestType == (USB_DIR_OUT | USB_TYPE_STANDARD | USB_RECIP_DEVICE) &&
        (le16(io->setup.wValue) == USB_DEVICE_U1_ENABLE ||
         le16(io->setup.wValue) == USB_DEVICE_U2_ENABLE))
        KprintfT("SET_FEATURE U%lu_ENABLE accepted by addr %lu\n",
                (ULONG)(le16(io->setup.wValue) - USB_DEVICE_U1_ENABLE + 1),
                (ULONG)io->virtual_address);
#endif

    if (ctrl)
        internal_free(ctrl, io);
}

/**
 * internal_request() - Make a control request of the driver's own, without data.
 * @udev: the device it is for
 * @bmRequestType: as in the setup packet, and the next four
 * @bRequest: as in the setup packet
 * @wValue: in the CPU's byte order
 * @wIndex: in the CPU's byte order
 * @wLength: in the CPU's byte order
 *
 * Return: the request; its answer frees it.  NULL without memory.
 */
static struct USBIORequest *internal_request(struct usb_device *udev, u8 bmRequestType, u8 bRequest,
                                             u16 wValue, u16 wIndex, u16 wLength)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct USBIORequest *io = pool_zalloc(udev->controller->metaPool, sizeof(*io));
    if (!io)
        return NULL;

    io->req.io_Command = CMD_REQUEST_CONTROL;
    io->req.io_Flags = IOF_QUICK;                           /* no reply port */
    io->driver_private_flags = REQ_INTERNAL | REQ_ENQUEUED; /* magic tag to free on completion */

    io->setup.bmRequestType = bmRequestType;
    io->setup.bRequest = bRequest;
    io->setup.wValue = le16(wValue);
    io->setup.wIndex = le16(wIndex);
    io->setup.wLength = le16(wLength);

    io->virtual_address = udev->virtual_address;

    u8 tt_port;
    io->flags = DRIVER_FLAG_TIMEOUT_DEFINED;
    io->timeout = xhci_tt_hub(udev, &tt_port) ? INTERNAL_REQUEST_TT_TIMEOUT_MS : INTERNAL_REQUEST_TIMEOUT_MS;
    return io;
}

/**
 * internal_send() - Send a request made by internal_request(), at once.
 * @udev: the device it is for
 * @io: the request; one that cannot be sent ends here, as one that failed
 */
static void internal_send(struct usb_device *udev, struct USBIORequest *io)
{
    const s8 err = xhci_udev_send_ctrl(udev, io);
    if (err != ERR_NO_ERROR)
        xhci_udev_io_reply_failed(udev->controller, io, err); /* frees the request */
}

void xhci_udev_send_control_request(struct usb_device *udev, u8 ep_index,
                                    u8 bmRequestType, u8 bRequest,
                                    u16 wValue, u16 wIndex, u16 wLength,
                                    BOOL enqueue)
{
    if (!udev || !udev->controller)
        return;

    struct ep_context *ep_ctx = xhci_ep_get_context_for_index(udev, ep_index);
    if (!ep_ctx)
    {
        Kprintf("No ep context for ep index %ld\n", ep_index);
        return;
    }

    struct USBIORequest *io = internal_request(udev, bmRequestType, bRequest, wValue, wIndex, wLength);
    if (!io)
        return;

    if (enqueue)
        /* defer sending */
        xhci_ep_enqueue(ep_ctx, io);
    else
        internal_send(udev, io);
}

inline static u8 xhci_ep_index_to_address(u8 ep_index)
{
    if (ep_index == 0)
        return 0;
    return (u8)(EP_INDEX_TO_ENDPOINT(ep_index) | ((ep_index & 0x1U) ? USB_DIR_OUT : USB_DIR_IN));
}

/* ---- Multi-step device operations ------------------------------------------
 * One operation in flight per device (struct udev_operation).  Cross-module
 * completion sites feed xhci_udev_op_advance(); op-specific steps live in its
 * dispatch.  LPM enable is advisory and stashless, so a newly started
 * operation preempts it; everything else is mutually exclusive by
 * construction (and rejected with a log if that assumption ever breaks).
 */

/* Abort the in-flight operation (which == UDEV_OP_NONE matches any), replying
 * the stashed request so the stack isn't left waiting. */
void xhci_udev_op_cancel(struct usb_device *udev, enum udev_op which, s8 err)
{
    if (udev->op.op == UDEV_OP_NONE)
        return;
    if (which != UDEV_OP_NONE && udev->op.op != which)
        return;

    KprintfT("addr %lu: cancelling op %lu (step %lu)\n",
             (ULONG)udev->virtual_address, (ULONG)udev->op.op, (ULONG)udev->op.step);

    struct USBIORequest *stash = udev->op.stash;
    xhci_udev_op_clear(udev);
    if (stash)
        xhci_udev_io_reply_failed(udev->controller, stash, err);
}

BOOL xhci_udev_op_begin(struct usb_device *udev, enum udev_op op, struct USBIORequest *stash)
{
    if (op != UDEV_OP_LPM_ENABLE)
        xhci_udev_lpm_enable_end(udev);

    if (udev->op.op != UDEV_OP_NONE)
    {
        Kprintf("addr %lu: op %lu in flight, cannot start %lu\n",
                (ULONG)udev->virtual_address, (ULONG)udev->op.op, (ULONG)op);
        return FALSE;
    }

    /* Slot-state gates (xHCI 4.5.3): operations only make sense once the
     * device has reached the matching state. */
    switch (op)
    {
    case UDEV_OP_CONFIGURE:
    case UDEV_OP_SUSPEND:
        if (udev->slot_state < USB_DEV_SLOT_STATE_ADDRESSED)
        {
            Kprintf("addr %lu: op %lu needs an addressed slot (state %lu)\n",
                    (ULONG)udev->virtual_address, (ULONG)op, (ULONG)udev->slot_state);
            return FALSE;
        }
        break;
    case UDEV_OP_LPM_ENABLE:
        if (udev->slot_state != USB_DEV_SLOT_STATE_CONFIGURED)
            return FALSE;
        break;
    default:
        return FALSE;
    }

    udev->op.op = op;
    udev->op.step = 0;
    udev->op.waits = 0;
    udev->op.arg = 0;
    udev->op.stash = stash;
    return TRUE;
}

/* ---- Port suspend (U3) sequencing -----------------------------------------
 * xHCI 4.15.1: all of a device's endpoints shall be stopped before its port is
 * directed to U3.  Stop Endpoint completes asynchronously, so the suspend is
 * sequenced as UDEV_OP_SUSPEND: stop every endpoint ring (queued TDs stay on
 * the rings), count the completions, and only then suspend the port - a root
 * port by writing PLS=U3, a device behind an external hub by forwarding the
 * deferred SetPortFeature(SUSPEND) to that hub.  Mirrors Linux
 * xhci_stop_device()/xhci_ring_device().  Suspending a hub does not recurse
 * into its children: the stack suspends leaf devices first (as usbcore does).
 */

/* Tail of the suspend sequence, run when the last Stop Endpoint completes. */
static void xhci_udev_suspend_finish(struct usb_device *udev)
{
    u8 port = udev->op.arg;
    struct USBIORequest *req = udev->op.stash;
    xhci_udev_op_clear(udev);

    if (port != 0)
    {
        xhci_roothub_set_port_u3(udev->controller->root_hub, port);
        return;
    }

    if (req)
    {
        u32 timeout_ms = (req->flags & DRIVER_FLAG_TIMEOUT_DEFINED) ? req->timeout : 0;
        s8 ret = xhci_ring_enqueue_td(udev->parent, req, timeout_ms, FALSE);
        if (ret != ERR_NO_ERROR)
            xhci_udev_io_reply_failed(udev->controller, req, ret);
    }
}

/* Stop all endpoint rings of udev ahead of a port suspend.  Returns TRUE if
 * Stop Endpoint commands are in flight and the port suspend is deferred to
 * xhci_udev_suspend_finish(); FALSE if there is nothing to wait for (caller
 * suspends the port synchronously). */
static BOOL xhci_udev_suspend_device(struct usb_device *udev, u8 root_port, struct USBIORequest *deferred_req)
{
    if (!xhci_udev_op_begin(udev, UDEV_OP_SUSPEND, deferred_req))
        return FALSE;

    u8 stops = 0;
    for (u8 i = 0; i < USB_MAX_ENDPOINT_CONTEXTS; ++i)
        if (udev->ep_context[i] && xhci_ep_request_suspend(udev->ep_context[i]))
            stops++;

    if (stops == 0)
    {
        xhci_udev_op_clear(udev); /* nothing to wait for; caller acts synchronously */
        return FALSE;
    }

    udev->op.waits = stops;
    udev->op.arg = root_port;
    KprintfT("suspending addr %lu: %lu endpoint stops pending\n",
             (ULONG)udev->virtual_address, (ULONG)stops);
    return TRUE;
}

/* Root-hub entry: stop the rings of the device on 1-based root port.  TRUE if
 * the U3 write is deferred until the stops complete. */
BOOL xhci_udev_suspend_port(struct usb_device *hub_udev, u8 port)
{
    struct usb_device *child = xhci_udev_find_child_on_port(hub_udev, port);
    if (!child)
        return FALSE;
    return xhci_udev_suspend_device(child, port, NULL);
}

/* Port resumed (root hub U0 write, or ClearPortFeature(SUSPEND) completion on
 * an external hub): restart the attached device's stopped endpoint rings. */
void xhci_udev_resume_port(struct usb_device *hub_udev, u8 port)
{
    struct usb_device *child = xhci_udev_find_child_on_port(hub_udev, port);
    if (!child)
        return;

    for (u8 i = 0; i < USB_MAX_ENDPOINT_CONTEXTS; ++i)
        if (child->ep_context[i])
            xhci_ep_resume(child->ep_context[i]);
}

/* Single entry point for async completions that advance the in-flight
 * operation.  (op, event) pairs that don't match are silently ignored - the
 * completion sites fire unconditionally and the op decides relevance. */
void xhci_udev_op_advance(struct usb_device *udev, enum udev_op_event event)
{
    struct udev_operation *op = &udev->op;

    switch (op->op)
    {
    case UDEV_OP_CONFIGURE:
        if (event == UDEV_OP_EVENT_EP0_RECOVERED)
            xhci_udev_run_pending_set_config(udev);
        return;

    case UDEV_OP_LPM_ENABLE:
        if (event == UDEV_OP_EVENT_MEL_EVAL_DONE && op->step == 0)
        {
            op->step = 1;
            /* No SET_SEL submitted: host-initiated only, sequence complete. */
            if (!xhci_lpm_enable_stage2(udev))
                xhci_udev_lpm_enable_end(udev);
        }
        else if (event == UDEV_OP_EVENT_SET_SEL_DONE && op->step == 1)
        {
            /* before the end: a switch waiting for it goes next, and the
             * LPM off it starts with must follow these on EP0 */
            xhci_lpm_devinit_enable(udev);
            xhci_udev_lpm_enable_end(udev);
        }
        return;

    case UDEV_OP_SUSPEND:
        if (event == UDEV_OP_EVENT_STOP_DONE && op->waits != 0 && --op->waits == 0)
            xhci_udev_suspend_finish(udev);
        return;

    default:
        KprintfT("addr %lu: event %lu with no op in flight\n",
                 (ULONG)udev->virtual_address, (ULONG)event);
        return;
    }
}

/* Issue an internal CLEAR_FEATURE(ENDPOINT_HALT) to endpoint (by ep_index) on udev. Fire-and-forget. */
void xhci_udev_clear_feature_halt(struct usb_device *udev, u8 ep_index)
{
    if (!udev || !udev->controller || ep_index == 0)
        return;

    /* Convert ep_index (DCI-1) to USB endpoint address (number + direction bit). */
    u8 addr = xhci_ep_index_to_address(ep_index);

    /* The next stack-issued clear-halt for this endpoint is a duplicate. */
    xhci_ep_mark_halt_synced(xhci_ep_get_context_for_index(udev, ep_index));

    xhci_udev_send_control_request(udev, ep_index,
                                   USB_DIR_OUT | USB_TYPE_STANDARD | USB_RECIP_ENDPOINT,
                                   USB_REQ_CLEAR_FEATURE,
                                   USB_ENDPOINT_HALT /* wValue */,
                                   addr /* wIndex */,
                                   0 /* wLength */,
                                   TRUE /* enqueue */);
}

/* The hub whose transaction translator (TT) serves a device, and the port by
 * which a request to that hub names the translator: the one the device hangs
 * off, or 1 on a hub that has a single translator for all its ports.  NULL =
 * there is no translator behind this device. */
static struct usb_device *udev_tt_request_target(struct usb_device *udev, u8 *tt_port)
{
    struct usb_device *hub = udev ? xhci_tt_hub(udev, tt_port) : NULL;

    if (hub && !xhci_hub_multi_tt_enabled(hub))
        *tt_port = 1;
    return hub;
}

/**
 * xhci_udev_clear_tt_buffer() - Have the hub forget a failed transfer of a device behind its translator.
 * @udev: the device
 * @ep_index: the endpoint the transfer was on, recovered from its halt otherwise
 * @ep_type: its USB_ENDPOINT_XFER_ type; only control and bulk transfers stay in a translator
 *
 * CLEAR_TT_BUFFER (USB 2.0 11.24.2.3) goes out at once: the hub's own EP0 is
 * idle as a rule, and nothing else would start it.  The endpoint is held until
 * the hub has answered, or INTERNAL_REQUEST_TIMEOUT_MS have passed
 * (xhci_ep_set_clearing_tt()).
 *
 * Return: TRUE when the endpoint goes on by itself after that, or has done so
 * already; FALSE when there is no translator to clear.
 */
BOOL xhci_udev_clear_tt_buffer(struct usb_device *udev, u8 ep_index, int ep_type)
{
    if (ep_type != USB_ENDPOINT_XFER_CONTROL && ep_type != USB_ENDPOINT_XFER_BULK)
        return FALSE;

    u8 tt_port;
    struct usb_device *hub = udev_tt_request_target(udev, &tt_port);
    struct ep_context *ep_ctx = xhci_ep_get_context_for_index(udev, ep_index);
    if (!hub || !ep_ctx)
        return FALSE;

    u16 devinfo = (u16)EP_INDEX_TO_ENDPOINT(ep_index);
    devinfo |= (u16)((u16)udev->xhci_address << 4);
    devinfo |= (u16)((u16)ep_type << 11);
    if ((ep_index & 0x1) == 0)
        devinfo |= TT_DEVINFO_IN;

    /* a control endpoint has a buffer for either direction */
    const u8 requests = (ep_type == USB_ENDPOINT_XFER_CONTROL) ? 2 : 1;
    xhci_ep_set_clearing_tt(ep_ctx, requests);
    for (u8 i = 0; i < requests; ++i)
    {
        struct USBIORequest *io = internal_request(hub, USB_DIR_OUT | USB_RT_PORT, HUB_CLEAR_TT_BUFFER,
                                                   devinfo, tt_port, 0);
        if (io)
        {
            io->driver_private_flags |= REQ_TT_CLEAR;
            io->reserved3 = REQ_WAITER(udev->slot_id, ep_index);
            internal_send(hub, io);
        }
        else
            xhci_ep_tt_cleared(ep_ctx);
        devinfo ^= TT_DEVINFO_IN;
    }
    return TRUE;
}

/**
 * xhci_udev_reset_tt() - Reset the transaction translator a device is behind.
 * @udev: the low or full speed device; nothing is sent for any other
 *
 * A translator (TT) carries the low and full speed transactions of the devices
 * on a high-speed hub.  One that has locked up answers none of them any more,
 * so the controller never finishes the one it has begun.  The hub itself still
 * answers at high speed, and RESET_TT (USB 2.0 11.24.2.9) returns the
 * translator to a known state.  Transactions it held for other devices are
 * lost; those transfers end in an error and are recovered as after any other.
 *
 * Nobody waits for the hub's answer.
 */
void xhci_udev_reset_tt(struct usb_device *udev)
{
    u8 tt_port;
    struct usb_device *hub = udev_tt_request_target(udev, &tt_port);
    if (!hub)
        return;

    Kprintf("RESET_TT to hub addr %lu TT port %lu (dev slot %lu)\n",
            (ULONG)hub->virtual_address, (ULONG)tt_port, (ULONG)udev->slot_id);

    xhci_udev_send_control_request(hub,
                                   0, /* ep_index 0 */
                                   USB_DIR_OUT | USB_RT_PORT,
                                   HUB_RESET_TT,
                                   0 /* wValue */,
                                   tt_port,
                                   0 /* wLength */,
                                   FALSE /* enqueue */);
}

/*
 * Descriptor access
 */

s32 xhci_ep_type_for_index(struct usb_device *udev, u8 ep_index)
{
    if (!udev)
        return -1;

    if (ep_index == 0)
        return USB_ENDPOINT_XFER_CONTROL;

    struct usb_config *cfg = udev->active_config;
    if (!cfg)
        return -1;

    u8 addr = xhci_ep_index_to_address(ep_index);

    for (int i = 0; i < cfg->no_of_if; ++i)
    {
        struct usb_interface *iface = &cfg->if_desc[i];
        struct usb_interface_altsetting *alt = iface->active_altsetting;
        if (!alt)
            continue;

        for (int e = 0; e < alt->no_of_ep; ++e)
        {
            struct usb_endpoint_descriptor *desc = &alt->ep_desc[e];
            if (desc->bEndpointAddress == addr)
                return desc->bmAttributes & USB_ENDPOINT_XFERTYPE_MASK;
        }
    }

    return -1;
}

void xhci_udev_disconnect(struct usb_device *udev, BOOL recursive)
{
    if (!udev || !udev->slot_id)
        return;

    /* Disconnect downstream devices first so hubs drain their children before vanishing. */
    if (recursive)
    {
        struct xhci_ctrl *ctrl = udev->controller;

        for (int i = 0; i <= USB_MAX_ADDRESS; ++i)
        {
            struct usb_device *child = ctrl->devices_by_virtual_address[i];
            if (!child || child == udev)
                continue;

            if (child->parent == udev)
                xhci_udev_disconnect(child, TRUE);
        }
    }

    KprintfT("disconnect device addr=%lu slot=%lu port=%lu\n",
             (ULONG)udev->virtual_address,
             (ULONG)udev->slot_id,
             (ULONG)udev->parent_port);

    /* An operation in flight dies with the device: reply its stashed request
     * (deferred SetPortFeature(SUSPEND) or SET_CONFIGURATION) so the stack
     * isn't left waiting; late completions land on UDEV_OP_NONE and are
     * ignored. */
    xhci_udev_op_cancel(udev, UDEV_OP_NONE, ERR_TIMEOUT);

    /* Clear USB2 hardware LPM on the root port before the slot goes away so
     * PORTPMSC.L1DS no longer references this (about to be freed) slot. */
    xhci_lpm_disable(udev);

    xhci_disable_slot(udev);
}

struct usb_device *xhci_udev_find_child_on_port(struct usb_device *hub, u32 port)
{
    if (!hub)
        return NULL;

    struct xhci_ctrl *ctrl = hub->controller;
    for (int i = 0; i <= USB_MAX_ADDRESS; ++i)
    {
        struct usb_device *cand = ctrl->devices_by_virtual_address[i];
        if (!cand || cand == hub || cand->slot_id == 0)
            continue;

        if (cand->parent == hub && cand->parent_port == port)
            return cand;
    }

    return NULL;
}

static void handle_get_device_descriptor(struct usb_device *udev, struct USBIORequest *io)
{
    // We don't need full descriptor... just the max packet size to detect changes that require endpoint reconfiguration.
    if (!io->data_buffer || io->actual_length < 8)
        return;

    struct usb_device_descriptor *dev_desc = (struct usb_device_descriptor *)io->data_buffer;
    KprintfT("Device Descriptor: bLength=%lu bDescriptorType=%lu bcdUSB=0x%04lx bDeviceClass=0x%02lx bDeviceSubClass=0x%02lx bDeviceProtocol=0x%02lx bMaxPacketSize0=%lu idVendor=0x%04lx idProduct=0x%04lx bcdDevice=0x%04lx iManufacturer=%lu iProduct=%lu iSerialNumber=%lu bNumConfigurations=%lu\n",
             (ULONG)dev_desc->bLength,
             (ULONG)dev_desc->bDescriptorType,
             (ULONG)le16(dev_desc->bcdUSB),
             (ULONG)dev_desc->bDeviceClass,
             (ULONG)dev_desc->bDeviceSubClass,
             (ULONG)dev_desc->bDeviceProtocol,
             (ULONG)dev_desc->bMaxPacketSize0,
             (ULONG)le16(dev_desc->idVendor),
             (ULONG)le16(dev_desc->idProduct),
             (ULONG)le16(dev_desc->bcdDevice),
             (ULONG)dev_desc->iManufacturer,
             (ULONG)dev_desc->iProduct,
             (ULONG)dev_desc->iSerialNumber,
             (ULONG)dev_desc->bNumConfigurations);

    udev->device_protocol = dev_desc->bDeviceProtocol;

    // For full speed devices, max packet size may change once we read the device descriptor
    if (udev->speed == USB_SPEED_FULL)
        xhci_update_maxpacket(udev, dev_desc->bMaxPacketSize0);

    if (udev->speed == USB_SPEED_SUPER && dev_desc->bMaxPacketSize0 != 64)
    {
        KprintfT("clamping SS bMaxPacketSize0 from %lu to 64\n", (ULONG)dev_desc->bMaxPacketSize0);
        dev_desc->bMaxPacketSize0 = 64;
    }

    if (io->actual_length >= sizeof(struct usb_device_descriptor))
        udev->product_string_index = dev_desc->iProduct;

    if (dev_desc->bDeviceClass == USB_CLASS_HUB && (!udev->is_hub || !udev->ss_hub_emulation))
    {
        KprintfT("Device at addr=%lu is a hub\n", (ULONG)udev->virtual_address);
        udev->is_hub = TRUE;

        /* Only enable SS hub emulation for real external hubs, not the virtual root hub.
         * Root hub (parent == NULL) already provides port status in USB 2.0 format. */
        if (udev->speed >= USB_SPEED_SUPER && !udev->ss_hub_emulation)
        {
            KprintfT("Detected USB 3.0 hub at addr=%lu, enabling translation mode\n", (ULONG)udev->virtual_address);
            udev->ss_hub_emulation = TRUE;
        }
    }

    if (le16(dev_desc->bcdUSB) >= 0x0300)
    {
        KprintfT("Device at addr=%lu is USB 3.0 capable, bcdUSB=0x%04lx\n", (ULONG)udev->virtual_address, (ULONG)le16(dev_desc->bcdUSB));
        KprintfT("Clamping bcdUSB to 0x0210 for compatibility\n");
        dev_desc->bcdUSB = le16(0x0210);
    }
}

static void xhci_trim_string_descriptor(struct USBIORequest *io)
{
    if (!io || !io->data_buffer || io->actual_length < 2)
        return;

    struct usb_string_descriptor *str_desc = (struct usb_string_descriptor *)io->data_buffer;
    if (str_desc->bDescriptorType != USB_DT_STRING || io->actual_length < str_desc->bLength || str_desc->bLength < 2)
        return;

    const u32 length = str_desc->bLength - 2U;
    for (u32 i = 0; i < length; i += 2U)
    {
        if (str_desc->bString[i] == 0 && str_desc->bString[i + 1] == 0)
            str_desc->bString[i] = 0x20; // replace embedded nulls with space
    }
}

static void xhci_append_ss_suffix(struct usb_device *udev, struct USBIORequest *io)
{
    if (!udev || !io || !io->data_buffer || io->actual_length < 2)
        return;

    if (udev->speed < USB_SPEED_SUPER)
        return;

    struct usb_string_descriptor *str_desc = (struct usb_string_descriptor *)io->data_buffer;
    if (str_desc->bDescriptorType != USB_DT_STRING)
        return;

    static const char suffix[] = " \0(\0S\0S\0)\0";
    static const int suffix_len = sizeof(suffix) - 1;

    if (str_desc->bLength > io->actual_length)
    {
        // the descriptor is actually larger than the buffer used to receive it, just mock the length
        str_desc->bLength = (__le8)(str_desc->bLength + (u8)suffix_len);
        return;
    }

    int length = str_desc->bLength;
    if (length < 2)
        return;
    length -= 2;

    for (int i = 0; i < suffix_len && length + i + 2 < (int)io->data_buffer_length; ++i)
        str_desc->bString[length + i] = (u8)suffix[i];

    str_desc->bLength = (u8)(str_desc->bLength + (u8)suffix_len);
    io->actual_length = (u32)str_desc->bLength < io->data_buffer_length ? (u32)str_desc->bLength : io->data_buffer_length;
}

static void handle_set_address(struct usb_device *udev, struct USBIORequest *io)
{
    u16 old_addr = io->virtual_address & 0x7F;
    u16 new_addr = le16(io->setup.wValue) & 0x7F;
    if (new_addr == old_addr)
        return;

    struct xhci_ctrl *ctrl = udev->controller;
    if (!ctrl)
        return;

    struct usb_device *current = ctrl->devices_by_virtual_address[old_addr];
    if (!current)
        current = udev;

    if (ctrl->devices_by_virtual_address[new_addr] && ctrl->devices_by_virtual_address[new_addr] != current)
    {
        Kprintf("overwriting existing ctx for addr %lu\n", (ULONG)new_addr);
        /* If we are replacing an existing device (e.g., hub power-cycle), disconnect it (and children) first. */
        xhci_udev_disconnect(ctrl->devices_by_virtual_address[new_addr], TRUE);
    }

    xhci_udev_remap(ctrl, current, new_addr);

    KprintfT("migrated ctx from addr %lu to %lu\n", (ULONG)old_addr, (ULONG)new_addr);
}

static void xhci_udev_parse_control_message(struct usb_device *udev, struct USBIORequest *io)
{
    KprintfT("dev=%lx addr=%lu bmReqType=%02lx bReq=%02lx wValue=%04lx wIndex=%04lx wLength=%04lx actual=%lu\n",
             (ULONG)udev, (ULONG)udev->virtual_address,
             (ULONG)io->setup.bmRequestType,
             (ULONG)io->setup.bRequest,
             le16(io->setup.wValue),
             le16(io->setup.wIndex),
             le16(io->setup.wLength),
             (ULONG)io->actual_length);

    const u8 descriptorType = (le16(io->setup.wValue) >> 8) & 0xFFU;
    const u16 typeReq = (u16)(((u16)io->setup.bmRequestType << 8) | io->setup.bRequest);

    switch (typeReq)
    {
    case (DeviceRequest | USB_REQ_GET_DESCRIPTOR):
        switch (descriptorType)
        {
        case USB_DT_CONFIG:
            /* If this was a successful GET_DESCRIPTOR(CONFIGURATION),
             * cache the configuration descriptor for later use.
             */
            xhci_parse_config_descriptor(udev, (u8 *)io->data_buffer, (u16)io->actual_length);

            /* USB 2.0 stacks  don't like seeing SS companion descriptors */
            xhci_hub_filter_ss_ep_companion_desc(io);
            break;
        case USB_DT_DEVICE:
            /* Update FS control endpoint max packet size based on device descriptor. */
            handle_get_device_descriptor(udev, io);
            break;
        case USB_DT_STRING:
        {
            const u16 string_index = le16(io->setup.wValue) & 0xFF;
            if (string_index && string_index == udev->product_string_index)
            {
                xhci_trim_string_descriptor(io);
                xhci_append_ss_suffix(udev, io);
            }
            break;
        }
        }
        break;
    case GetHubDescriptor:
        /* Record TT think time from hub descriptors so child devices can be programmed correctly. */
        if (descriptorType == USB_DT_HUB || descriptorType == USB_DT_SS_HUB)
            xhci_hub_handle_get_descriptor(udev, io, descriptorType);
        break;

    case GetPortStatus:
        /* Detect downstream port disconnects via hub GET_STATUS replies. */
        xhci_hub_handle_get_port_status(udev, io);
        break;

    case ClearPortFeature:
        /* Port resume on an external hub completed: restart the child's
         * endpoint rings stopped for the suspend. */
        if (le16(io->setup.wValue) == USB_PORT_FEAT_SUSPEND)
            xhci_udev_resume_port(udev, le16(io->setup.wIndex) & 0xffU);
        break;

    case (DeviceOutRequest | USB_REQ_SET_ADDRESS):
        /* If this was a successful standard SET_ADDRESS, migrate the glue context
         * from the old devaddr to the new one so subsequent transfers reuse the
         * same slot and endpoint state.
         * Note that the API assumes it is the stack that assigns USB address.
         * In reality, XHCI selects the address.
         * Hence virtual_address is what the stack uses; xhci_address is the real one.
         */
        handle_set_address(udev, io);
        break;
    }
}

void xhci_udev_io_reply_data(struct usb_device *udev, struct USBIORequest *io, s8 err, u32 actual)
{
    struct ExecBase *SysBase = udev->sysBase;
    if (!io || !udev)
        return;

    if (xhci_ep_switch_answer(udev, io, &err))
        return;

    io->actual_length = actual;
    io->req.io_Error = err;
    if (io->req.io_Command == CMD_REQUEST_BULK)
        udev->controller->bulk_activity++; /* xhci_reset_warn_tick */

    if (io->req.io_Command == CMD_REQUEST_CONTROL && err == ERR_NO_ERROR && io->endpoint == 0)
        xhci_udev_parse_control_message(udev, io);

    KprintfT("err=%ld actual=%lu\n", (LONG)err, (ULONG)actual);

    /* Internal, reply-less requests (IOF_QUICK + magic tag) */
    if (io->driver_private_flags & REQ_INTERNAL)
    {
        xhci_udev_complete_internal(udev, io);
        return;
    }

    ReplyMsg((struct Message *)io);
}

/* ---- Request dispatch entry points -------------------------------------- */

/* SET_CONFIGURATION special case: stash the request as UDEV_OP_CONFIGURE, then
 * optionally pre-fetch a descriptor on EP0 before configuring; the prefetch
 * completion resumes the deferred SET_CONFIGURATION
 * (xhci_udev_run_pending_set_config).
 *   - Hubs: GET_DESCRIPTOR(hub) so xhci_set_configuration() can program correct
 *     Number of Ports / TT Think Time into the slot context.
 *   - HS/SS: GET_DESCRIPTOR(BOS) for U1/U2 exit latencies (USB3) or BESL (USB2
 *     LPM), needed for Max Exit Latency.  Non-fatal.
 * EP0 is live (set up during ADDRESS_DEVICE).  A prefetch that can't be
 * submitted leaves the stash intact, so we just run the config now.
 * Returns TRUE when this was a SET_CONFIGURATION (always fully handled). */
static BOOL xhci_udev_ctrl_set_config(struct usb_device *udev, struct USBIORequest *io)
{
    struct USBSetupPacket *setup = &io->setup;
    if (!(setup->bRequest == USB_REQ_SET_CONFIGURATION &&
          (setup->bmRequestType & USB_TYPE_MASK) == USB_TYPE_STANDARD))
        return FALSE;

    /* before the op starts: it would call off an LPM enable whose Evaluate
     * Context is still to run */
    if (xhci_udev_switch_waits(udev, io))
        return TRUE;

    if (!xhci_udev_op_begin(udev, UDEV_OP_CONFIGURE, io))
    {
        /* op slot busy (unexpected): configure without the prefetch */
        xhci_udev_do_set_config(udev, io);
        return TRUE;
    }

    if (udev->is_hub)
    {
        if (!udev->hub_desc_fetched && xhci_udev_fetch_hub_descriptor(udev))
            return TRUE;
    }
    else if (udev->speed >= USB_SPEED_HIGH)
    {
        if (!udev->bos_fetched && xhci_udev_fetch_bos(udev))
            return TRUE;
    }

    /* LS/FS, or the prefetch wasn't submitted: configure immediately. */
    xhci_udev_run_pending_set_config(udev);
    return TRUE;
}

/* SET_INTERFACE: the controller switches the interface's endpoints first
 * (Configure Endpoint), and the request goes to the device when that has
 * completed (handle_config_ep()), as SET_CONFIGURATION does.  So the class
 * hears of the new setting only once its endpoints are enabled: a stream
 * started before would ring the doorbell of a disabled endpoint, which the
 * controller may ignore (xHCI 4.7), and an IN stream whose TDs are all queued
 * rings no other.  If the device rejects the request, the controller switches
 * back (xhci_ep_switch_answer()).  While the device is busy with another
 * switch or an LPM enable, the request waits on EP0's queue
 * (xhci_udev_switch_waits()).  Returns TRUE when the request was taken; FALSE
 * sends it on as it is. */
static BOOL xhci_udev_ctrl_set_interface(struct usb_device *udev, struct USBIORequest *io)
{
    struct USBSetupPacket *setup = &io->setup;
    if (!(setup->bRequest == USB_REQ_SET_INTERFACE &&
          setup->bmRequestType == (USB_DIR_OUT | USB_TYPE_STANDARD | USB_RECIP_INTERFACE)))
        return FALSE;

    if (xhci_udev_switch_waits(udev, io))
        return TRUE;

    return xhci_set_interface(udev, (u8)(le16(setup->wIndex) & 0xFFU),
                              (u8)(le16(setup->wValue) & 0xFFU), io);
}

/**
 * clear_halt_target() - The endpoint whose halt a request clears.
 * @setup: the request's setup packet
 *
 * Return: the endpoint's index; 0 for any other request, and for one that
 * names EP0, whose halt ends with the next SETUP.
 */
static u8 clear_halt_target(const struct USBSetupPacket *setup)
{
    if (setup->bmRequestType != (USB_DIR_OUT | USB_TYPE_STANDARD | USB_RECIP_ENDPOINT) ||
        setup->bRequest != USB_REQ_CLEAR_FEATURE || le16(setup->wValue) != USB_ENDPOINT_HALT)
        return 0;

    const u8 ep_addr = (u8)(le16(setup->wIndex) & 0xffU);
    if ((ep_addr & 0x0fU) == 0)
        return 0;
    return xhci_ep_index_from_parts(ep_addr & 0x0fU, (ep_addr & USB_DIR_IN) ? DIRECTION_IN : DIRECTION_OUT);
}

/**
 * xhci_udev_clear_halt_follow() - The device has cleared a halt: have the controller follow.
 * @udev: the device
 * @io: a control request it has just carried out
 *
 * CLEAR_FEATURE(ENDPOINT_HALT) starts the device's data toggle, or sequence
 * number, anew even when the endpoint was not halted (USB 2.0 9.4.5).  The
 * controller keeps its own, and when the two differ, the next packet passes for
 * one that came before and is dropped.  After a halt they agree: the recovery's
 * Reset Endpoint has started the controller's anew.  This is for the clear of
 * an endpoint that was fine, as in a mass-storage reset recovery.
 *
 * Only an endpoint with nothing to do can be reset without losing something;
 * a class that clears a halt has nothing on it.
 *
 * Return: TRUE when @io is answered once the controller has followed; FALSE
 * when there is nothing to do, and @io is the caller's to answer.
 */
BOOL xhci_udev_clear_halt_follow(struct usb_device *udev, struct USBIORequest *io)
{
    /* the driver's own clears belong to a recovery */
    if (io->req.io_Command != CMD_REQUEST_CONTROL || (io->driver_private_flags & REQ_INTERNAL))
        return FALSE;

    const u8 ep_index = clear_halt_target(&io->setup);
    struct ep_context *ep_ctx = (ep_index != 0) ? xhci_ep_get_context_for_index(udev, ep_index) : NULL;
    if (!ep_ctx || !xhci_ep_is_quiet(ep_ctx) || udev_in_ctx_busy(udev) || xhci_udev_going_away(udev))
        return FALSE;

    /* the other types have neither toggle nor sequence number */
    const s32 ep_type = xhci_ep_type_for_index(udev, ep_index);
    if (ep_type != USB_ENDPOINT_XFER_BULK && ep_type != USB_ENDPOINT_XFER_INT)
        return FALSE;

    xhci_ep_toggle_reset(udev, ep_index, io);
    return TRUE;
}

/* CLEAR_FEATURE(ENDPOINT_HALT) from the stack: keep the controller-side
 * endpoint state in sync with the device (mirror Linux xhci_endpoint_reset).
 * If our own STALL recovery already reset the endpoint and sent the
 * device-level clear-halt, answer without a duplicate wire request; if the
 * endpoint is still halted (the stack noticed before our event handling), run
 * our recovery - it ends with the internal clear-halt.  Returns TRUE only when
 * the request was answered here; an unsolicited clear on a healthy endpoint
 * (e.g. mass-storage reset recovery) returns FALSE and goes to the device, and
 * the controller follows when it has been there (xhci_udev_clear_halt_follow). */
static BOOL xhci_udev_ctrl_clear_ep_halt(struct usb_device *udev, struct USBIORequest *io)
{
    struct ExecBase *SysBase = udev->sysBase;
    const u8 halt_ep_index = (udev->slot_id != 0) ? clear_halt_target(&io->setup) : 0;
    struct ep_context *halt_ep_ctx = (halt_ep_index != 0)
                                         ? xhci_ep_get_context_for_index(udev, halt_ep_index)
                                         : NULL;
    if (!halt_ep_ctx)
        return FALSE;

    BOOL synced = xhci_ep_consume_halt_synced(halt_ep_ctx);
    if (!synced && xhci_read_hw_ep_state(udev, halt_ep_index) == EP_STATE_HALTED)
    {
        KprintfT("stack clear-halt on halted EP %lu: running recovery\n", (ULONG)halt_ep_index);
        xhci_reset_ep(udev, halt_ep_index);
        synced = TRUE;
    }
    if (!synced)
        return FALSE;

    io->req.io_Error = ERR_NO_ERROR;
    io->actual_length = 0;
    if (!(io->req.io_Flags & IOF_QUICK))
        ReplyMsg((struct Message *)io);
    return TRUE;
}

/* SetPortFeature(SUSPEND) to an external hub: stop the attached child's
 * endpoint rings first (xHCI 4.15.1); the request is forwarded to the hub once
 * the stops complete (xhci_udev_suspend_finish).  Returns TRUE if the child's
 * stop sequence was started (request deferred), FALSE to forward immediately. */
static BOOL xhci_udev_ctrl_hub_suspend(struct usb_device *udev, struct USBIORequest *io)
{
    struct USBSetupPacket *setup = &io->setup;
    if (!(udev->is_hub &&
          setup->bmRequestType == (USB_DIR_OUT | USB_RT_PORT) &&
          setup->bRequest == USB_REQ_SET_FEATURE &&
          le16(setup->wValue) == USB_PORT_FEAT_SUSPEND))
        return FALSE;

    struct usb_device *child = xhci_udev_find_child_on_port(udev, le16(setup->wIndex) & 0xffU);
    return (child && xhci_udev_suspend_device(child, 0, io)) ? TRUE : FALSE;
}

static s8 xhci_udev_send_ctrl_first(struct usb_device *udev, struct USBIORequest *io, u32 timeout_ms)
{
    struct ExecBase *SysBase = udev->sysBase;
    KprintfT("bmReqType=%02lx bReq=%02lx wValue=%04lx wIndex=%04lx wLength=%04lx\n",
             (ULONG)io->setup.bmRequestType,
             (ULONG)io->setup.bRequest,
             le16(io->setup.wValue),
             le16(io->setup.wIndex),
             le16(io->setup.wLength));

    /* Translate USB 2.0 hub requests to SS format for SS hubs */
    xhci_hub_translate_descriptor_request(udev, io);

    if (xhci_hub_filter_emulated_ctrl_request(udev, io))
        return ERR_NO_ERROR;

    struct xhci_ctrl *ctrl = udev->controller;
    if (io->virtual_address == xhci_roothub_get_address(ctrl->root_hub))
    {
        xhci_roothub_submit_ctrl_request(ctrl->root_hub, io);
        xhci_udev_parse_control_message(udev, io);
        if (io->req.io_Error != ERR_NO_ERROR)
            return io->req.io_Error;
        if (!(io->req.io_Flags & IOF_QUICK))
            ReplyMsg((struct Message *)io);
        return ERR_NO_ERROR;
    }

    struct USBSetupPacket *setup = &io->setup;
    if (setup->bRequest == USB_REQ_SET_ADDRESS && (setup->bmRequestType & USB_TYPE_MASK) == USB_TYPE_STANDARD)
    {
        xhci_address_device(udev, io);
        return ERR_NO_ERROR;
    }

    /* Standard-request special cases, each fully handled when it applies. */
    if (xhci_udev_ctrl_set_config(udev, io))
        return ERR_NO_ERROR;

    if (xhci_udev_ctrl_set_interface(udev, io))
        return ERR_NO_ERROR;

    if (xhci_udev_ctrl_clear_ep_halt(udev, io))
        return ERR_NO_ERROR;

    if (xhci_udev_ctrl_hub_suspend(udev, io))
        return ERR_NO_ERROR;

    /* If we don't have a slot yet, enable one and allocate Virt Dev */
    if (udev->slot_id == 0 && udev->virtual_address == 0)
    {
        // this will store the req and submit it once addressed
        xhci_address_device(udev, io);
        return ERR_NO_ERROR;
    }

    return xhci_ring_enqueue_td(udev, io, timeout_ms, FALSE);
}

s8 xhci_udev_send(struct USBIORequest *req)
{
    struct XHCIUnit *unit = (struct XHCIUnit *)req->req.io_Unit;
    if (!unit)
    {
        Kprintf("missing unit pointer (cmd=%lu, req=%lx, devaddr=%lu)\n",
                (ULONG)req->req.io_Command, (ULONG)req, (ULONG)req->virtual_address);
        return ERR_BAD_PARAMETERS;
    }

    struct usb_device *udev = xhci_udev_get(unit, req->virtual_address);
    if (!udev)
    {
        KprintfT("Device does not exist for addr %lu\n", (ULONG)req->virtual_address);
        return ERR_TIMEOUT;
    }

    u32 timeout_ms = 0;
    if ((req->flags & DRIVER_FLAG_TIMEOUT_DEFINED))
        timeout_ms = req->timeout;

    KprintfT("dev=%lx addr=%lu slot=%lu ep=%lu dir=%s len=%lu flags=%lx tmo=%lu\n",
             (ULONG)udev, (ULONG)udev->virtual_address, (ULONG)udev->slot_id,
             (ULONG)(req->endpoint & 0x0F), (req->direction == DIRECTION_IN) ? "IN" : "OUT",
             (ULONG)req->data_buffer_length, (ULONG)req->flags,
             (ULONG)timeout_ms);

    switch (req->req.io_Command)
    {
    case CMD_REQUEST_CONTROL:
        return xhci_udev_send_ctrl_first(udev, req, timeout_ms);
    case CMD_REQUEST_ISOCHRONOUS:
    case CMD_REQUEST_BULK:
        return xhci_ring_enqueue_td(udev, req, timeout_ms, FALSE);
    case CMD_REQUEST_INTERRUPT:
    {
        struct xhci_ctrl *ctrl = unit->xhci_ctrl;
        if (udev->virtual_address == xhci_roothub_get_address(ctrl->root_hub))
        {
            s8 result = xhci_roothub_submit_int_request(ctrl->root_hub, req);
            return result;
        }

        return xhci_ring_enqueue_td(udev, req, timeout_ms, FALSE);
    }
    default:
        Kprintf("unsupported command %lu (req=%lx, devaddr=%lu, endpoint=%lu, flags=0x%lx)\n",
                (ULONG)req->req.io_Command,
                (ULONG)req,
                (ULONG)req->virtual_address,
                (ULONG)req->endpoint,
                (ULONG)req->flags);
        return ERR_BAD_PARAMETERS;
    }
}
