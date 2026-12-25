/* SPDX-License-Identifier: GPL-2.0-only */

#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <debug.h>
#include <config.h>

#include <iomem.h>
#include <memory.h>
#include <timing.h>

#include <xhci/xhci.h>
#include <xhci/xhci-commands.h>
#include <xhci/xhci-context.h>
#include <xhci/xhci-descriptors.h>
#include <xhci/xhci-endpoint.h>
#include <xhci/xhci-udev.h>
#include <xhci/xhci-ring.h>
#include <devices/hcd_api.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci-commands] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci-commands] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

struct pending_command; /* forward declaration */
typedef void (*command_handler)(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event);

struct pending_command
{
    struct MinNode node;
    const union xhci_trb *cmd_trb; /* the command on the ring */
    struct usb_device *udev;       /* for slot/endpoint checks */
    u8 ep_index;                   /* endpoint index encoded into the command */
    command_handler complete;
    struct USBIORequest *req; /* to continue control transfers */
    trb_type type;            /* command type */
    BOOL deadline_active;
    u32 deadline_us;
    BOOL tt_reset_tried;      /* see xhci_unblock_command() */
    u32 tt_reset_us;          /* while !tt_reset_tried: when the translator is reset */
};

static const command_handler command_handlers[];

#ifdef TRACE
static u32 xhci_pending_command_count(struct xhci_ctrl *ctrl)
{
    u32 count = 0;

    for (struct MinNode *node = ctrl->pending_commands.mlh_Head; node->mln_Succ; node = node->mln_Succ)
        count++;

    return count;
}
#endif

#ifdef DEBUG
static const char *xhci_command_type_name(trb_type type)
{
    switch (type)
    {
    case TRB_ENABLE_SLOT:
        return "ENABLE_SLOT";
    case TRB_DISABLE_SLOT:
        return "DISABLE_SLOT";
    case TRB_ADDR_DEV:
        return "ADDRESS_DEVICE";
    case TRB_CONFIG_EP:
        return "CONFIGURE_ENDPOINT";
    case TRB_EVAL_CONTEXT:
        return "EVALUATE_CONTEXT";
    case TRB_RESET_EP:
        return "RESET_ENDPOINT";
    case TRB_STOP_RING:
        return "STOP_RING";
    case TRB_SET_DEQ:
        return "SET_DEQ";
    case TRB_RESET_DEV:
        return "RESET_DEVICE";
    default:
        return "UNKNOWN";
    }
}
#endif /* DEBUG (xhci_command_type_name) */

static inline struct pending_command *xhci_find_pending_command_by_trb(struct xhci_ctrl *ctrl, const union xhci_trb *trb)
{
    for (struct MinNode *node = ctrl->pending_commands.mlh_Head; node->mln_Succ; node = node->mln_Succ)
    {
        struct pending_command *cmd = (struct pending_command *)node;
        if (cmd->cmd_trb == trb)
            return cmd;
    }

    return NULL;
}

/* Only the head command executes, so the timeout clock is the head's: it
 * starts when a command becomes the head, not when it was queued.  A command
 * queued behind a slow or aborted one would otherwise reach the head with its
 * time already spent and be aborted on the next poll. */
static void xhci_start_head_command_clock(struct xhci_ctrl *ctrl)
{
    struct MinNode *head = ctrl->pending_commands.mlh_Head;
    if (!head->mln_Succ)
        return;

    struct pending_command *cmd = (struct pending_command *)head;
    const u32 now = get_time(&ctrl->clock);
    cmd->deadline_us = now + CMD_TIMEOUT_MS * 1000UL;
    cmd->deadline_active = TRUE;
    cmd->tt_reset_us = now + TT_RESET_AFTER_MS * 1000UL;
}

/**
 * command_endpoint() - The endpoint a finished endpoint command goes on with.
 * @cmd: a Stop Endpoint, Reset Endpoint or Set TR Dequeue
 *
 * Return: the endpoint.  NULL when the command has no next step: its endpoint
 * is gone (logged), or the controller is about to lose it
 * (xhci_ep_set_dropping()).
 */
static struct ep_context *command_endpoint(const struct pending_command *cmd)
{
    struct ep_context *ep_ctx = xhci_ep_get_context_for_index(cmd->udev, cmd->ep_index);
    if (!ep_ctx)
    {
        Kprintf("No ep context for addr %lu ep %lu\n", (ULONG)cmd->udev->virtual_address, (ULONG)cmd->ep_index);
        return NULL;
    }

    return (xhci_ep_get_state(ep_ctx) == USB_DEV_EP_STATE_DROPPING) ? NULL : ep_ctx;
}

static void xhci_fail_timed_out_command(struct xhci_ctrl *ctrl, struct pending_command *cmd)
{
    if (!cmd)
        return;

    switch (cmd->type)
    {
    case TRB_ENABLE_SLOT:
    case TRB_DISABLE_SLOT:
        Kprintf("%s Slot timed out for slot %ld%s\n",
                cmd->type == TRB_ENABLE_SLOT ? "Enable" : "Disable",
                cmd->udev ? (LONG)cmd->udev->slot_id : -1L,
                cmd->type == TRB_DISABLE_SLOT ? "; forcing software teardown" : "");
        if (cmd->udev)
            xhci_udev_free(cmd->udev);
        break;

    case TRB_ADDR_DEV:
        if (cmd->udev)
        {
            Kprintf("Address Device timed out for slot %lu\n", (ULONG)cmd->udev->slot_id);
            xhci_dump_slot_ctx("[xhci-commands] timeout cleanup:", cmd->udev, TRUE);
            xhci_dump_slot_ctx("[xhci-commands] timeout cleanup:", cmd->udev, FALSE);
            xhci_disable_slot(cmd->udev);
        }
        break;

    case TRB_RESET_EP:
    case TRB_STOP_RING:
    case TRB_SET_DEQ:
        if (cmd->udev)
        {
            struct ep_context *ep_ctx = command_endpoint(cmd);
            if (ep_ctx)
                xhci_ep_set_failed(ep_ctx);
        }
        break;

    default:
        break;
    }

    if (cmd->req)
        xhci_udev_io_reply_failed(ctrl, cmd->req, ERR_TIMEOUT);
}

/**
 * Generic function for queueing a command TRB on the command ring.
 * Check to make sure there's room on the command ring for one command TRB.
 *
 * @param ctrl		Host controller data structure
 * @param ptr		Pointer address to write in the first two fields (opt.)
 * @param slot_id	Slot ID to encode in the flags field (opt.)
 * @param ep_index	Endpoint index to encode in the flags field (opt.)
 * @param cmd		Command type to enqueue
 * @param trb_flags	Command-specific flags of the TRB (TRB_BSR), else 0
 * @param req       Optional IOUsbHWReq to continue control transfers after configuring endpoints;
 *                  answered here when the command cannot be queued
 * @param udev      Optional usb_device for slot/endpoint checks
 * Return: none
 */
static void xhci_queue_command(struct xhci_ctrl *ctrl, bus_addr_t addr, u32 slot_id, u8 ep_index, trb_type cmd, u32 trb_flags, struct USBIORequest *req, struct usb_device *udev)
{
    struct ExecBase *SysBase = ctrl->sysBase;

    /* It would complete after the Disable Slot, which frees the device. */
    if (udev && cmd != TRB_DISABLE_SLOT && xhci_udev_going_away(udev))
    {
        KprintfT("addr %lu is going away: no %s\n", (ULONG)udev->virtual_address, xhci_command_type_name(cmd));
        if (req)
            xhci_udev_io_reply_failed(ctrl, req, ERR_HCI_ERROR);
        return;
    }

    /* The pending entry before the TRB: a command on the ring without one
     * would complete with no handler.  A command that cannot be queued
     * answers @req, which nothing else would. */
    struct pending_command *pending_cmd = pool_zalloc(ctrl->metaPool, sizeof(struct pending_command));
    if (!pending_cmd)
    {
        Kprintf("Failed to allocate pending command\n");
        if (req)
            xhci_udev_io_reply_failed(ctrl, req, ERR_ALLOC_ERROR);
        return;
    }

    const union xhci_trb *trb = xhci_ring_enqueue_command(ctrl->cmd_ring, addr, slot_id, ep_index, cmd, trb_flags);
    if (trb == NULL)
    {
        Kprintf("Failed to queue command TRB for cmd %s\n", xhci_command_type_name(cmd));
        pool_free(ctrl->metaPool, pending_cmd);
        if (req)
            xhci_udev_io_reply_failed(ctrl, req, ERR_HCI_ERROR);
        return;
    }

    pending_cmd->cmd_trb = trb;
    pending_cmd->udev = udev;
    pending_cmd->ep_index = ep_index;
    pending_cmd->req = req;
    pending_cmd->type = cmd;
    pending_cmd->complete = command_handlers[cmd];
    AddTailMinList(&ctrl->pending_commands, (struct MinNode *)pending_cmd);
    if (ctrl->pending_commands.mlh_Head == (struct MinNode *)pending_cmd)
        xhci_start_head_command_clock(ctrl); /* else it starts when this one becomes the head */

    KprintfT("Queued command type=%s trb=%lx ptr=%lx_%08lx slot=%lu ep=%lu vaddr=%ld pending=%lu abort=%ld\n",
             xhci_command_type_name(cmd),
             (ULONG)trb,
             (ULONG)u64_hi32(addr),
             (ULONG)u64_lo32(addr),
             (ULONG)slot_id,
             (ULONG)ep_index,
             (ULONG)(udev ? udev->virtual_address : 0),
             xhci_pending_command_count(ctrl),
             (LONG)ctrl->cmd_abort_pending);

    /* Ring the command ring doorbell — suppressed while an abort is in
     * progress; COMP_CMD_STOP will restart the ring once the HC has stopped. */
    if (!ctrl->cmd_abort_pending)
        xhci_db_ring(ctrl->dba, 0, DB_VALUE_HOST);
}

/*
 * Command handlers
 */

static void handle_reset_ep(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    (void)ctrl;
    const u32 flags = le32(event->event_cmd.flags);
    const u32 slot_id = cmd->udev->slot_id;
    const u8 ep_index = cmd->ep_index;

    struct ep_context *ep_ctx = command_endpoint(cmd);
    if (!ep_ctx)
        return;

    if (TRB_TO_SLOT_ID(flags) != slot_id)
    {
        Kprintf("Expected a TRB for slot %lu, got %lu\n", (ULONG)slot_id, (ULONG)TRB_TO_SLOT_ID(flags));
        xhci_ep_set_failed(ep_ctx);
        return;
    }

    /* COMP_CTX_STATE = the endpoint was not Halted (raced out of it, or is in
     * Error state) - the ring flush via Set TR Dequeue is still the right
     * recovery, so fall through instead of wedging in RESETTING. */
    xhci_comp_code comp = GET_COMP_CODE(le32(event->event_cmd.status));
    if (comp != COMP_SUCCESS && comp != COMP_CTX_STATE)
    {
        Kprintf("Reset EP %lu failed with completion code %lu\n", (ULONG)ep_index, (ULONG)comp);
        xhci_ep_set_failed(ep_ctx);
        return;
    }

    struct xhci_ring *ring = xhci_ep_get_ring(ep_ctx);
    const bus_addr_t deq_ptr = xhci_ring_get_new_dequeue_ptr(ctrl, ring);

    KprintfT("Reset EP %lu completed (comp=%lu)\n", (ULONG)ep_index, (ULONG)comp);
    xhci_set_deq_pointer(cmd->udev, ep_index, deq_ptr);
}

/**
 * endpoint_goes_on() - A recovery is over: let the endpoint go on, and what waited for it.
 * @udev: the device.
 * @ep_ctx: the endpoint; the controller has it stopped, with nothing left to change on its ring.
 */
static void endpoint_goes_on(struct usb_device *udev, struct ep_context *ep_ctx)
{
    xhci_ep_set_idle(ep_ctx);

    /* A BOS/hub pre-fetch on EP0 may have STALLed or timed out mid-enumeration,
     * deferring the device's SET_CONFIGURATION until EP0 was recovered.  Both
     * the STALL (handle_reset_ep) and timeout (handle_stop_ring) recovery paths
     * end here, so this is the one safe point to resume a deferred
     * configuration. */
    if (xhci_ep_get_ep_index(ep_ctx) == 0)
        xhci_udev_op_advance(udev, UDEV_OP_EVENT_EP0_RECOVERED);
}

static void handle_set_deq(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    (void)ctrl;
    u32 flags = le32(event->event_cmd.flags);
    u32 slot_id = cmd->udev->slot_id;
    u8 ep_index = cmd->ep_index;
    xhci_comp_code comp = GET_COMP_CODE(le32(event->event_cmd.status));
    struct ep_context *ep_ctx = command_endpoint(cmd);
    if (!ep_ctx)
        return;

    if (TRB_TO_SLOT_ID(flags) != slot_id || comp != COMP_SUCCESS)
    {
        Kprintf("Expected a TRB for slot %lu with SUCCESS, got %lu with %lu\n",
                (ULONG)slot_id,
                (ULONG)TRB_TO_SLOT_ID(flags),
                (ULONG)comp);
        xhci_ep_set_failed(ep_ctx);
        return;
    }
    KprintfT("Set DEQ for EP %lu completed successfully, status code %lu (success=1)\n", (ULONG)ep_index, (ULONG)comp);

    if (xhci_ep_get_state(ep_ctx) == USB_DEV_EP_STATE_RESETTING)
    {
        KprintfT("EP %lu was resetting, completing reset\n", (ULONG)ep_index);
        /*
         * If this is due to e.g. STALL recovery, we need to sort out the device itself...:
         * issue ClearFeature(CLEAR_TT_BUFFER) to the hub if its control or bulk ep and dev is behind a TT
         * if not control ep,  issue ClearFeature(ENDPOINT_HALT) to the device.
         * We'll do that by pushing these to fron of the pending queue.
         */
        s32 ep_type = xhci_ep_type_for_index(cmd->udev, ep_index);

        if (ep_index != 0 && ep_type != USB_ENDPOINT_XFER_CONTROL)
        {
            /* Dispatch deferred device-side CLEAR_FEATURE after host recovery. */
            xhci_udev_clear_feature_halt(cmd->udev, ep_index);
        }

        /* For control/bulk endpoints behind a TT, clear the TT buffer on the hub. */
        if (cmd->udev->speed == USB_SPEED_FULL || cmd->udev->speed == USB_SPEED_LOW)
        {
            if (ep_type == USB_ENDPOINT_XFER_CONTROL || ep_type == USB_ENDPOINT_XFER_BULK)
            {
                xhci_udev_clear_tt_buffer(cmd->udev, ep_index, ep_type);
            }
        }
    }

    /* the ring of a stream is empty again: the stream has stopped */
    if (xhci_ep_has_rt_iso(ep_ctx))
    {
        xhci_ep_rt_iso_ring_moved(ep_ctx);
        return;
    }

    /* An abort or a timeout that came after the stop was handled sent no stop
     * of its own.  The endpoint is still stopped, at the pointer just set
     * (xHCI 4.6.10), so it is dealt with before the endpoint goes on. */
    if (xhci_ep_get_state(ep_ctx) == USB_DEV_EP_STATE_ABORTING)
    {
        bus_addr_t deq_ptr;
        if (xhci_ep_process_stop(ep_ctx, &deq_ptr) && deq_ptr)
        {
            xhci_set_deq_pointer(cmd->udev, ep_index, deq_ptr);
            return;
        }
    }

    endpoint_goes_on(cmd->udev, ep_ctx);
}

static void handle_stop_ring(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    (void)ctrl;
    u32 flags = le32(event->event_cmd.flags);
    trb_type type = TRB_FIELD_TO_TYPE(flags);
    xhci_comp_code comp = GET_COMP_CODE(le32(event->event_cmd.status));
    u32 slot_id = cmd->udev->slot_id;
    u8 ep_index = cmd->ep_index;
    struct ep_context *ep_ctx = command_endpoint(cmd);
    if (!ep_ctx)
        return;

    if (type != TRB_COMPLETION || TRB_TO_SLOT_ID(flags) != slot_id)
    {
        Kprintf("Expected a TRB for slot %lu completion, got %lu with %lu\n", (ULONG)slot_id, (ULONG)TRB_TO_SLOT_ID(flags), (ULONG)comp);
        xhci_ep_set_failed(ep_ctx);
        return;
    }

    /* Suspend stop (port about to be directed to U3): the ring and its queued
     * TDs stay untouched for the resume; just advance the suspend sequence.
     * Counted even on an unexpected completion code so the port suspend can't
     * wedge. */
    if (xhci_ep_get_state(ep_ctx) == USB_DEV_EP_STATE_SUSPENDED)
    {
        if (comp != COMP_SUCCESS && comp != COMP_CTX_STATE)
            Kprintf("Suspend stop EP %lu: unexpected completion code %lu\n", (ULONG)ep_index, (ULONG)comp);
        xhci_udev_op_advance(cmd->udev, UDEV_OP_EVENT_STOP_DONE);
        return;
    }

    if (comp != COMP_SUCCESS && comp != COMP_CTX_STATE)
    {
        Kprintf("Stop EP %lu failed with completion code %lu\n", (ULONG)ep_index, (ULONG)comp);
        xhci_ep_set_failed(ep_ctx);
        return;
    }

    KprintfT("Stopped EP %lu with completion code %lu\n", (ULONG)ep_index, (ULONG)comp);

    bus_addr_t deq_ptr;
    if (xhci_ep_process_stop(ep_ctx, &deq_ptr))
    {
        /* The endpoint halted before the stop reached it, and its halt event was
         * dropped as one of a ring being stopped.  Set TR Dequeue is refused
         * until a Reset Endpoint has been there.  In the Error state the ring
         * needs a new dequeue pointer; xhci_reset_ep() sets one. */
        const u32 hw_state = (comp == COMP_CTX_STATE) ? xhci_read_hw_ep_state(cmd->udev, ep_index) : EP_STATE_STOPPED;
        if (hw_state == EP_STATE_HALTED || (hw_state == EP_STATE_ERROR && !deq_ptr))
            xhci_reset_ep(cmd->udev, ep_index);
        else if (deq_ptr)
            xhci_set_deq_pointer(cmd->udev, ep_index, deq_ptr);
        else
            endpoint_goes_on(cmd->udev, ep_ctx);
        return;
    }

    /* a stopping RT ISO stream (xhci_ep_rt_iso_ring_empty()): what is left on
     * its ring is given up, and the ring restarts empty */
    if (xhci_ep_rt_iso_stop_pending(ep_ctx))
    {
        xhci_ep_rt_iso_give_up(ep_ctx);
        deq_ptr = xhci_ring_get_new_dequeue_ptr(ctrl, xhci_ep_get_ring(ep_ctx));
        xhci_set_deq_pointer(cmd->udev, ep_index, deq_ptr);
        return;
    }

    /* ordinary stop command */
    xhci_ep_set_failed(ep_ctx);

    struct xhci_ring *ring = xhci_ep_get_ring(ep_ctx);
    deq_ptr = xhci_ring_get_new_dequeue_ptr(ctrl, ring);
    xhci_set_deq_pointer(cmd->udev, ep_index, deq_ptr);
}

/*
 * so this one is awkward, because we do this just before doing control xfers
 * to make sure the endpoint is in the right state.
 * So after this is handled, we need to continue with the control xfer.
 */
static void handle_config_ep(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    const u32 status = le32(event->event_cmd.status);
    xhci_comp_code comp = GET_COMP_CODE(status);
#ifdef TRACE
    const u32 flags = le32(event->event_cmd.flags);
    const u32 slot_id = TRB_TO_SLOT_ID(flags);
    trb_type type = cmd->type;
    const char *type_name = xhci_command_type_name(type);
    if (type == TRB_EVAL_CONTEXT && cmd->udev)
    {
        xhci_dump_slot_ctx("[xhci-commands] handle_config_ep:", cmd->udev, TRUE);
        xhci_dump_slot_ctx("[xhci-commands] handle_config_ep:", cmd->udev, FALSE);
    }
#endif

    /* COMP_MEL_ERR (29): xHC rejected MAX_EXIT as too large for the current
     * schedule.  The ELD in bits 23:0 of status tells us by how much to
     * reduce.  Patch in_ctx and re-issue TRB_CONFIG_EP (spec §4.23.5.2). */
    if (comp == COMP_MEL_ERR &&
        (cmd->type == TRB_CONFIG_EP || cmd->type == TRB_EVAL_CONTEXT) && cmd->udev)
    {
        struct usb_device *udev = cmd->udev;
        u32 eld = EVENT_TRB_LEN(status);
        if (udev->mel_retry_count >= 3)
        {
            Kprintf("MEL retry limit reached for slot %lu (eld=%lu), giving up\n",
                    (ULONG)udev->slot_id, (ULONG)eld);
            xhci_udev_lpm_enable_end(udev);
            if (cmd->req)
                xhci_udev_io_reply_failed(udev->controller, cmd->req, ERR_HCI_ERROR);
            return;
        }
        udev->max_exit_latency_us = (udev->max_exit_latency_us > eld)
                                        ? udev->max_exit_latency_us - eld
                                        : 0;
        udev->mel_retry_count++;
        KprintfT("COMP_MEL_ERR slot %lu: eld=%lu new_mel=%lu retry=%lu\n",
                 (ULONG)udev->slot_id, (ULONG)eld,
                 (ULONG)udev->max_exit_latency_us, (ULONG)udev->mel_retry_count);
        xhci_update_mel_in_input_ctx(udev);
        xhci_configure_endpoints(udev, cmd->type == TRB_EVAL_CONTEXT, cmd->req);
        return;
    }

    if (comp != COMP_SUCCESS)
    {
        KprintfT("ERROR: %s command for slot %lu returned completion code 0x%lx.\n", type_name, (ULONG)slot_id, (ULONG)comp);
        if (cmd->type == TRB_EVAL_CONTEXT && cmd->udev)
            xhci_udev_lpm_enable_end(cmd->udev);
        /* the SET_CONFIGURATION or SET_INTERFACE that waited for the command
         * is not sent: the controller did not take the new endpoints, and
         * xhci_ep_switch_answer() undoes the switch on the driver's side */
        if (cmd->req)
            xhci_udev_io_reply_failed(ctrl, cmd->req, ERR_HCI_ERROR);
        return;
    }

    KprintfT("%s command for slot %lu completed successfully\n", type_name, (ULONG)slot_id);

    cmd->udev->mel_retry_count = 0;

    /* Configure Endpoint takes the slot to Configured, or back to Addressed
     * when it leaves no endpoint but EP0 (xHCI 4.6.6); Evaluate Context leaves
     * the slot state as it was (xHCI 4.6.7): an EP0 packet size evaluated
     * while the slot is in the Default state still awaits its SET_ADDRESS.
     * A device that went away meanwhile stays marked so. */
    if (cmd->type == TRB_CONFIG_EP && !xhci_udev_going_away(cmd->udev))
        cmd->udev->slot_state = (xhci_get_hardware_slot_state(cmd->udev) == SLOT_STATE_ADDRESSED)
                                    ? USB_DEV_SLOT_STATE_ADDRESSED
                                    : USB_DEV_SLOT_STATE_CONFIGURED;

    /* LPM enable starts at the end of an endpoint switch
     * (xhci_ep_switch_end()), once the device is configured: it rejects
     * SET_FEATURE(U1/U2_ENABLE) in the Address state.  The MEL Evaluate
     * Context it issues resumes the sequence here. */
    if (cmd->type == TRB_EVAL_CONTEXT)
    {
        xhci_ep0_commit_max_packet(cmd->udev);
        xhci_udev_op_advance(cmd->udev, UDEV_OP_EVENT_MEL_EVAL_DONE);
    }

    /* The request goes on to the device, unless the command switched the
     * controller back after the device rejected a SET_INTERFACE: then it has
     * been answered. */
    if (cmd->req && xhci_ep_switch_configured(cmd->udev, cmd->req))
    {
        u32 timeout = XHCI_TIMEOUT;
        if (cmd->req->flags & DRIVER_FLAG_TIMEOUT_DEFINED)
            timeout = cmd->req->timeout;

        s8 ret = xhci_ring_enqueue_td(cmd->udev, cmd->req, timeout, FALSE);
        if (ret != ERR_NO_ERROR)
            xhci_udev_io_reply_failed(ctrl, cmd->req, ret);
    }
}

static void handle_enable_slot(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    const u32 status = le32(event->event_cmd.status);
    const u32 flags = le32(event->event_cmd.flags);

    KprintfT("event status=%08lx flags=%08lx\n", (ULONG)status, (ULONG)flags);
    if (GET_COMP_CODE(status) != COMP_SUCCESS)
    {
        Kprintf("ERROR: Enable Slot command failed.\n");
        xhci_udev_io_reply_failed(ctrl, cmd->req, ERR_HCI_ERROR);
        return;
    }

    struct usb_device *udev = cmd->udev;
    const u32 slot_id = TRB_TO_SLOT_ID(flags);

    udev->slot_id = slot_id & 0xffU;
    udev->slot_state = USB_DEV_SLOT_STATE_ENABLED;
    ctrl->devices_by_slot_id[slot_id] = udev;
    KprintfT("assigned slot_id=%lu for addr=%lu\n", (ULONG)slot_id, (ULONG)udev->virtual_address);

    /* Point to output device context in dcbaa. */
    ctrl->dcbaa->dev_context_ptrs[slot_id] = le64(xhci_bus_addr(ctrl, udev->out_ctx->bytes));

    xhci_flush_cache(&ctrl->dcbaa->dev_context_ptrs[slot_id], sizeof(__le64), 0);
    KprintfT("DCBAA[%lu]=%lx\n", (ULONG)slot_id, (ULONG)udev->out_ctx->bytes);

    // Continue with Address Device command, passing cmd->req
    xhci_address_device(udev, cmd->req);
}

static void handle_disable_slot(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    (void)ctrl;
    const u32 status = le32(event->event_cmd.status);
    const xhci_comp_code comp = GET_COMP_CODE(status);

    KprintfT("event status=%08lx flags=%08lx\n", (ULONG)status, (ULONG)le32(event->event_cmd.flags));
    if (comp != COMP_SUCCESS)
    {
        Kprintf("ERROR: Disable Slot command failed for slot %lu (comp=%lu).\n",
                (ULONG)cmd->udev->slot_id, (ULONG)comp);
    }
    else
    {
        KprintfT("Disabled slot %lu successfully (comp=%lu).\n", (ULONG)cmd->udev->slot_id, (ULONG)comp);
    }
    cmd->udev->slot_state = USB_DEV_SLOT_STATE_DISABLED;
    xhci_udev_free(cmd->udev);
}

static void handle_address_device(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    const u32 status = le32(event->event_cmd.status);
    const xhci_comp_code comp = GET_COMP_CODE(status);

    KprintfT("event status=%08lx flags=%08lx\n", (ULONG)status, (ULONG)le32(event->event_cmd.flags));

    s8 err = ERR_NO_ERROR;
    switch (comp)
    {
    case COMP_CTX_STATE:
    case COMP_EBADSLT:
        Kprintf("Setup ERROR: address device command for slot %lu.\n", (ULONG)cmd->udev->slot_id);
        err = ERR_HCI_ERROR;
        break;
    case COMP_TX_ERR:
        Kprintf("Device not responding to set address.\n");
        err = ERR_TIMEOUT;
        break;
    case COMP_DEV_ERR:
        Kprintf("ERROR: Incompatible device for address device command.\n");
        err = ERR_BAD_PARAMETERS;
        break;
    case COMP_SUCCESS:
        KprintfT("Successful Address Device command\n");
        break;
    default:
        Kprintf("ERROR: unexpected command completion code 0x%lx.\n",
                GET_COMP_CODE(le32(event->event_cmd.status)));
        err = ERR_HCI_ERROR;
        break;
    }

    if (err)
    {
        if (cmd->udev)
        {
            Kprintf("Address Device failure for slot %lu (code %lu)\n", (ULONG)cmd->udev->slot_id, (ULONG)err);
            xhci_dump_slot_ctx("[xhci-commands] handle_address_device:", cmd->udev, TRUE);
            xhci_dump_slot_ctx("[xhci-commands] handle_address_device:", cmd->udev, FALSE);
        }
        /*
         * Unsuccessful Address Device command shall leave the
         * slot in default state. So, issue Disable Slot command now.
         */
        xhci_disable_slot(cmd->udev);
        if (cmd->req)
            xhci_udev_io_reply_failed(ctrl, cmd->req, err);
        return;
    }

    /* With TRB_BSR the slot is now in the Default state, the device still at
     * address 0; without, it is Addressed (xHCI 4.6.5).  A device that went
     * away meanwhile stays marked so. */
    const BOOL addressed = xhci_get_hardware_slot_state(cmd->udev) != SLOT_STATE_DEFAULT;
    if (!xhci_udev_going_away(cmd->udev))
        cmd->udev->slot_state = addressed ? USB_DEV_SLOT_STATE_ADDRESSED : USB_DEV_SLOT_STATE_DEFAULT;
    if (addressed)
        xhci_ep0_commit_max_packet(cmd->udev); /* the size the command carried is the controller's now */
    cmd->udev->xhci_address = xhci_get_hardware_address(cmd->udev) & 0xffU;
    KprintfT("Slot %lu state %lu, xHCI address %lu (Virtual address %lu)\n",
             (ULONG)cmd->udev->slot_id, (ULONG)cmd->udev->slot_state, (ULONG)cmd->udev->xhci_address,
             (cmd->req) ? (ULONG)cmd->req->virtual_address : (ULONG)0);

    /* Continue the original request after the device is addressed. */
    if (cmd->req)
    {
        struct USBSetupPacket *setup = &cmd->req->setup;
        BOOL is_set_address = (setup->bRequest == USB_REQ_SET_ADDRESS) &&
                              ((setup->bmRequestType & USB_TYPE_MASK) == USB_TYPE_STANDARD);

        if (is_set_address)
        {
            /* Upper layer will migrate the context based on virtual address. */
            xhci_udev_io_reply_data(cmd->udev, cmd->req, ERR_NO_ERROR, 0);
        }
        else if (cmd->udev->slot_state == USB_DEV_SLOT_STATE_ADDRESSED)
        {
            /* the controller has just sent SET_ADDRESS (a USB 3 device): the
             * request waits for the device to settle at its address */
            xhci_udev_settle_ep0(cmd->udev, cmd->req);
        }
        else
        {
            s8 ret = xhci_udev_send_ctrl(cmd->udev, cmd->req);
            if (ret != ERR_NO_ERROR)
                xhci_udev_io_reply_failed(ctrl, cmd->req, ret);
        }
    }
}

static void handle_reset_device(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    (void)ctrl;
#ifndef DEBUG
    (void)cmd; /* only referenced by debug logging below */
#endif
    const u32 status = le32(event->event_cmd.status);

    KprintfT("event status=%08lx flags=%08lx\n", (ULONG)status, (ULONG)le32(event->event_cmd.flags));
    if (GET_COMP_CODE(status) != COMP_SUCCESS)
    {
        Kprintf("ERROR: Reset Device command failed for slot %lu.\n", (ULONG)cmd->udev->slot_id);
        return;
    }

    KprintfT("Reset Device for slot %lu completed successfully.\n", (ULONG)cmd->udev->slot_id);
}

/*
 * Mapping of commands to their handlers
 */
static const command_handler command_handlers[] = {
    [TRB_ENABLE_SLOT] = handle_enable_slot,   /* Enable Slot Command */
    [TRB_DISABLE_SLOT] = handle_disable_slot, /* Disable Slot Command */
    [TRB_ADDR_DEV] = handle_address_device,   /* Address Device Command */
    [TRB_CONFIG_EP] = handle_config_ep,       /* Configure Endpoint Command */
    [TRB_EVAL_CONTEXT] = handle_config_ep,    /* Evaluate Context Command */
    [TRB_RESET_EP] = handle_reset_ep,         /* Reset Endpoint Command */
    [TRB_STOP_RING] = handle_stop_ring,       /* Stop Transfer Ring Command */
    [TRB_SET_DEQ] = handle_set_deq,           /* Set Transfer Ring Dequeue Pointer Command */
    [TRB_RESET_DEV] = handle_reset_device,    /* Reset Device Command */
};

/*
 * xhci_cmd_ring_resume_ptr - where the command ring resumes after it stopped
 * @ctrl: the controller
 *
 * At the next queued command: its TRB has not run (the abort held the
 * doorbell, or the controller stopped in front of it).  A queued TRB carries
 * the ring's cycle state at its position, which is the RCS the restart
 * needs.  With nothing queued, at the software enqueue position.
 *
 * Return: the CRCR value, pointer and RCS.
 */
static bus_addr_t xhci_cmd_ring_resume_ptr(struct xhci_ctrl *ctrl)
{
    const struct MinNode *head = ctrl->pending_commands.mlh_Head;
    if (!head->mln_Succ)
        return xhci_ring_get_new_dequeue_ptr(ctrl, ctrl->cmd_ring);

    const struct pending_command *next = (const struct pending_command *)head;
    const union xhci_trb *trb = next->cmd_trb;
    return xhci_bus_addr(ctrl, trb) | (le32(trb->generic.field[3]) & TRB_CYCLE);
}

/*
 * xhci_cmd_ring_set_deq - point the stopped command ring at a TRB
 * @ctrl: the controller
 * @deq: the TRB the ring is to go on at, with its cycle bit
 *
 * CRCR takes the pointer in steps of 64 bytes, four TRBs (xHCI 5.4.5), so the
 * controller goes on at the first TRB of @deq's group of four.  The TRBs in
 * front of @deq are commands that have run or timed out, and they still carry
 * the ring's present cycle state: the controller would execute them again.
 * They become No Op commands here.  The completion of one finds no pending
 * command and changes nothing.
 */
static void xhci_cmd_ring_set_deq(struct xhci_ctrl *ctrl, bus_addr_t deq)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    const bus_addr_t crcr = deq & ~(bus_addr_t)CMD_RING_ADDR_MASK; /* the group's first TRB, and the cycle bit */
    const u32 passed = ((u32)deq & CMD_RING_RSVD_BITS) / sizeof(union xhci_trb);
    union xhci_trb *trb = xhci_ram_ptr(ctrl, crcr & ~(bus_addr_t)TRB_CYCLE);

    for (u32 i = 0; i < passed; ++i)
    {
        trb[i].generic.field[0] = 0;
        trb[i].generic.field[1] = 0;
        trb[i].generic.field[2] = 0;
        trb[i].generic.field[3] = le32(TRB_TYPE(TRB_CMD_NOOP) | ((u32)deq & TRB_CYCLE));
    }
    if (passed)
        xhci_flush_cache(trb, passed * sizeof(*trb), 0);

    xhci_writeq(&ctrl->hcor->or_crcr, crcr);
}

/*
 * xhci_cmd_ring_stopped - restart the command ring after a timed-out command
 * @ctrl: the controller
 *
 * Runs on the Command Ring Stopped event that ends an abort, when that event
 * has not come CMD_ABORT_TIMEOUT_MS after the abort, and when a command timed
 * out on a ring that was not running at all.  The timed-out command is the
 * head with its deadline cleared, unless the abort's own completion
 * (COMP_CMD_ABORT) has retired it already; it is failed here.  The doorbell
 * stays held (cmd_abort_pending) while the failure queues follow-up commands,
 * a Disable Slot for one, until CRCR points at the next queued command: a
 * doorbell rung before that would restart the ring wherever it stopped.
 */
static void xhci_cmd_ring_stopped(struct xhci_ctrl *ctrl)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    struct MinNode *head = ctrl->pending_commands.mlh_Head;

    ctrl->cmd_abort_pending = TRUE;
    if (head->mln_Succ && !((struct pending_command *)head)->deadline_active)
    {
        struct pending_command *timed_out_cmd = (struct pending_command *)head;

        Kprintf("Failing timed out %s slot=%ld trb=%lx\n",
                xhci_command_type_name(timed_out_cmd->type),
                timed_out_cmd->udev ? (LONG)timed_out_cmd->udev->slot_id : -1L,
                (ULONG)timed_out_cmd->cmd_trb);
        Remove((struct Node *)timed_out_cmd);
        xhci_fail_timed_out_command(ctrl, timed_out_cmd);
        pool_free(ctrl->metaPool, timed_out_cmd);
    }

    /* CRCR takes a new pointer only while the ring is stopped */
    xhci_cmd_ring_set_deq(ctrl, xhci_cmd_ring_resume_ptr(ctrl));
    ctrl->cmd_abort_pending = FALSE;

    if (ctrl->pending_commands.mlh_Head->mln_Succ)
    {
        xhci_start_head_command_clock(ctrl);
        xhci_db_ring(ctrl->dba, 0, DB_VALUE_HOST);
    }
}

/**
 * xhci_unblock_command() - Help a command that waits for a locked-up translator.
 * @cmd: the command the controller is executing
 * @now: get_time() of this tick
 *
 * The controller answers a Stop Endpoint only once the transaction in progress
 * has ended, and works on no other command meanwhile.  For a low or full speed
 * device the hub's transaction translator has to end it; one that has locked
 * up (seen when a keyboard was pulled off its hub in use) never does, and the
 * command ring stands still for every device on the controller, Command Abort
 * included.  Resetting the translator ends the transaction, and the command
 * completes.  A Disable Slot can meet the same with a request still on EP0, and
 * an Address Device with the SET_ADDRESS it sends.  Once per command: if the
 * reset does not help, the command times out.
 */
static void xhci_unblock_command(struct pending_command *cmd, u32 now)
{
    if (cmd->tt_reset_tried || !time_deadline_passed(now, cmd->tt_reset_us))
        return;
    if (cmd->type != TRB_STOP_RING && cmd->type != TRB_DISABLE_SLOT && cmd->type != TRB_ADDR_DEV)
        return;

    cmd->tt_reset_tried = TRUE;
    xhci_udev_reset_tt(cmd->udev);
}

/* Command ring timeout handler
 * Called every UNIT_TASK_POLL_DELAY_MS ticks.
 *
 * Only the HEAD command is ever executing; the rest queue behind it.
 * When the head has been outstanding for CMD_TIMEOUT_MS without a
 * hardware completion event, we initiate the xHCI Command Abort sequence
 * per spec §4.6.1.2:
 *   1. Assert CA bit in CRCR.
 *   2. HC generates COMP_CMD_ABORT for the stuck command.
 *   3. HC generates COMP_CMD_STOP.
 *
 * While cmd_abort_pending is TRUE, xhci_queue_command suppresses the
 * doorbell so newly queued TRBs stay queued and are executed when the ring
 * restarts.  A controller that posts neither event, or one whose ring was
 * not running at all, has its timed-out command failed all the same
 * (xhci_cmd_ring_stopped): no command may wait for good, nor the stack's
 * request behind it.
 */
void xhci_process_command_timeouts(struct xhci_ctrl *ctrl)
{
    if (ctrl->cmd_abort_pending)
    {
        if (!time_deadline_passed(get_time(&ctrl->clock), ctrl->cmd_abort_deadline_us))
            return; /* still waiting for COMP_CMD_ABORT + COMP_CMD_STOP */

        Kprintf("No Command Ring Stopped event %lu ms after the abort (CRCR 0x%lx); taking the ring as stopped\n",
                (ULONG)CMD_ABORT_TIMEOUT_MS, (ULONG)xhci_readq(&ctrl->hcor->or_crcr));
        xhci_cmd_ring_stopped(ctrl);
        return;
    }

    /* Only the head command is executing; ignore the rest. */
    struct MinNode *head = ctrl->pending_commands.mlh_Head;
    if (!head->mln_Succ)
        return; /* empty list */

    struct pending_command *cmd = (struct pending_command *)head;
    if (!cmd->deadline_active)
        return; /* abort already fired */

    const u32 now = get_time(&ctrl->clock);
    if (!time_deadline_passed(now, cmd->deadline_us))
    {
        xhci_unblock_command(cmd, now);
        return; /* not timed out yet */
    }

    Kprintf("Command timeout: type=%s trb=%lx slot=%ld — asserting Command Abort (CA)\n",
            xhci_command_type_name(cmd->type),
            (ULONG)cmd->cmd_trb,
            cmd->udev ? (LONG)cmd->udev->slot_id : -1L);

    cmd->deadline_active = FALSE;
    u64 crcr = xhci_readq(&ctrl->hcor->or_crcr);
    if (!(crcr & CMD_RING_RUNNING))
    {
        /* Nothing to abort: the controller is not executing the ring */
        Kprintf("Command ring not running; failing the command\n");
        xhci_cmd_ring_stopped(ctrl);
        return;
    }

    ctrl->cmd_abort_pending = TRUE;
    ctrl->cmd_abort_deadline_us = get_time(&ctrl->clock) + CMD_ABORT_TIMEOUT_MS * 1000UL;
    /* Ring is running — assert CA and wait for hardware events. */
    xhci_writeq(&ctrl->hcor->or_crcr, CMD_RING_ABORT);
}

/* Command event dispatcher
 * Called when a Command Completion Event TRB is received
 */
void xhci_dispatch_command_event(struct xhci_ctrl *ctrl, union xhci_trb *event)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    const xhci_comp_code comp = (xhci_comp_code)GET_COMP_CODE(le32(event->event_cmd.status));
    const union xhci_trb *trb = xhci_ram_ptr(ctrl, le64(event->event_cmd.cmd_trb));

    /* COMP_CMD_STOP means the command ring has stopped after a CA abort.
     * The aborted command is handled by COMP_CMD_ABORT below; here the abort
     * ends and the ring restarts for the queued commands.  One that comes
     * after the abort timed out needs the restart just the same: the attempt
     * made at the timeout came to nothing if the controller was still at the
     * command then, for CRCR takes no pointer while the ring runs.  Only if
     * that attempt did succeed is the ring running now. */
    if (comp == COMP_CMD_STOP)
    {
        if (!ctrl->cmd_abort_pending && (xhci_readq(&ctrl->hcor->or_crcr) & CMD_RING_RUNNING))
        {
            Kprintf("Command Ring Stopped after the abort timed out; running again already\n");
            return;
        }
        Kprintf("Command Ring Stopped; restarting\n");
        xhci_cmd_ring_stopped(ctrl);
        return;
    }

    struct pending_command *cmd = xhci_find_pending_command_by_trb(ctrl, trb);

    if (comp == COMP_CMD_ABORT)
    {
        if (!cmd)
        {
            Kprintf("No matching pending command for aborted command TRB %lx\n", (ULONG)trb);
            return;
        }

        Kprintf("Command Abort completion for %s slot=%ld trb=%lx\n",
                xhci_command_type_name(cmd->type),
                cmd->udev ? (LONG)cmd->udev->slot_id : -1L,
                (ULONG)cmd->cmd_trb);
        Remove((struct Node *)cmd);
        xhci_fail_timed_out_command(ctrl, cmd);
        pool_free(ctrl->metaPool, cmd);
        xhci_start_head_command_clock(ctrl);
        return;
    }

    if (cmd)
    {
        if (cmd->complete)
            cmd->complete(ctrl, cmd, event);
        else
            Kprintf("No handler for command TRB %lx\n", (ULONG)trb);

        Remove((struct Node *)cmd);
        pool_free(ctrl->metaPool, cmd);
        xhci_start_head_command_clock(ctrl);
        return;
    }

    Kprintf("No matching pending command for command completion event TRB (%08lx %08lx %08lx %08lx)\n",
            (ULONG)le32(event->generic.field[0]),
            (ULONG)le32(event->generic.field[1]),
            (ULONG)le32(event->generic.field[2]),
            (ULONG)le32(event->generic.field[3]));
}

/*
 * Recover a halted or errored endpoint.  Reset Endpoint is only valid in the
 * Halted state (xHCI 4.6.8); an endpoint in the Error state (control endpoints,
 * xHCI 4.8.3) skips it and goes straight to Set TR Dequeue - issuing the reset
 * there would just fail with COMP_CTX_STATE.  Both paths converge in
 * handle_set_deq() with the ring flushed.
 */
void xhci_reset_ep(struct usb_device *udev, u8 ep_index)
{
    struct xhci_ctrl *ctrl = udev->controller;
    struct ep_context *ep_ctx = xhci_ep_get_context_for_index(udev, ep_index);
    if (!ep_ctx)
    {
        Kprintf("No ep context for addr %lu ep %lu\n", (ULONG)udev->virtual_address, (ULONG)ep_index);
        return;
    }

    /* about to be dropped, and its halt goes with it */
    if (xhci_ep_get_state(ep_ctx) == USB_DEV_EP_STATE_DROPPING)
        return;

    xhci_ep_set_resetting(ep_ctx);

    if (xhci_read_hw_ep_state(udev, ep_index) == EP_STATE_ERROR)
    {
        KprintfT("EP %lu in Error state, skipping Reset Endpoint\n", (ULONG)ep_index);
        struct xhci_ring *ring = xhci_ep_get_ring(ep_ctx);
        xhci_set_deq_pointer(udev, ep_index, xhci_ring_get_new_dequeue_ptr(udev->controller, ring));
        return;
    }

    // set TSP=0 - reset split transaction, flush cached TDs
    xhci_queue_command(ctrl, 0, udev->slot_id, ep_index, TRB_RESET_EP, 0, NULL, udev); // handle_reset_ep
}

/*
 * Stops transfer processing for an endpoint/ring. Used for endpoint reset and stall recovery, and also for aborting transfers on disconnect.
 * After the ring is stopped, we can set the dequeue pointer to the current enqueue pointer to flush any pending transfers and then restart the ring to continue processing new transfers.
 * The endpoint needs be in either Running or Halted state, otherwise this command will fail.
 */
void xhci_stop_ring(struct usb_device *udev, u8 ep_index)
{
    if (!udev || !udev->controller)
        return;

    xhci_queue_command(udev->controller, 0, udev->slot_id, ep_index, TRB_STOP_RING, 0, NULL, udev);
}

/*
 * Sets the transfer ring dequeue pointer for the given endpoint.
 * Used after a reset endpoint command to continue processing.
 * The endpoint needs to be either in Error or Stopped state.
 */
void xhci_set_deq_pointer(struct usb_device *udev, u8 ep_index, bus_addr_t deq_ptr)
{
    struct xhci_ctrl *ctrl = udev->controller;
    struct ep_context *ep_ctx = xhci_ep_get_context_for_index(udev, ep_index);
    if (!ep_ctx)
    {
        Kprintf("No ep context for addr %lu ep %lu\n", (ULONG)udev->virtual_address, (ULONG)ep_index);
        return;
    }

    xhci_queue_command(ctrl, deq_ptr, udev->slot_id, ep_index, TRB_SET_DEQ, 0, NULL, udev);
}

/*
 * Issues a reset device command to inform the xHCI controller
 * that the device has been reset by software (e.g. via USB port
 * reset on the root hub). The xHC will reinitialize the device
 * and its endpoints.
 */
void xhci_reset_device(struct usb_device *udev)
{
    struct xhci_ctrl *ctrl = udev->controller;
    // set slot id, cycle bit; clear other fields and issue reset device command
    xhci_queue_command(ctrl, 0, udev->slot_id, 0, TRB_RESET_DEV, 0, NULL, udev);
}

/**
 * Issue a configure endpoint command or evaluate context command
 *
 * @param udev	pointer to the Device Data Structure
 * @param ctx_change	flag to indicate the Context has changed or NOT
 * @param req       Optional IOUsbHWReq to continue control transfers after configuring endpoints
 * Return: 0 on success, -1 on failure
 */
void xhci_configure_endpoints(struct usb_device *udev, BOOL ctx_change, struct USBIORequest *req)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;
    struct xhci_container_ctx *in_ctx = udev->in_ctx;

    xhci_flush_cache(in_ctx->bytes, in_ctx->size, 0);
    /* A deconfiguration drops each endpoint rather than setting the DC flag:
     * the two are equivalent (xHCI 4.6.6), and every switch takes one path. */
    xhci_queue_command(ctrl, xhci_bus_addr(ctrl, in_ctx->bytes), udev->slot_id, 0, ctx_change ? TRB_EVAL_CONTEXT : TRB_CONFIG_EP, 0, req, udev);
}

/**
 * Issue Enable slot command to the controller to allocate
 * device slot and assign the slot id. It fails if the xHC
 * ran out of device slots, the Enable Slot command timed out,
 * or allocating memory failed.
 *
 * @param udev	pointer to the Device Data Structure
 * @param req   ioreq to reply to
 */
void xhci_enable_slot(struct usb_device *udev, struct USBIORequest *req)
{
    struct xhci_ctrl *ctrl = udev->controller;
    xhci_queue_command(ctrl, 0, 0, 0, TRB_ENABLE_SLOT, 0, req, udev);
}

void xhci_disable_slot(struct usb_device *udev)
{
    struct xhci_ctrl *ctrl = udev->controller;
    for (u8 ep_index = 0; ep_index < USB_MAX_ENDPOINT_CONTEXTS; ep_index++)
    {
        /* those of a switch in flight too: its command may yet install them */
        struct ep_context *ep_ctx = xhci_ep_get_context_for_index(udev, ep_index);
        struct ep_context *aside = udev->ep_switch.aside[ep_index];
        if (ep_ctx)
            xhci_ep_set_dropping(ep_ctx);
        if (aside)
            xhci_ep_set_dropping(aside);
    }

    if (udev->slot_state == USB_DEV_SLOT_STATE_DISABLED)
    {
        KprintfT("queue DISABLE_SLOT skipped; slot_id=%lu already disabled\n", (ULONG)udev->slot_id);
        return;
    }

    udev->slot_state = USB_DEV_SLOT_STATE_DISABLED;
    xhci_queue_command(ctrl, 0, udev->slot_id, 0, TRB_DISABLE_SLOT, 0, NULL, udev);
}

static void xhci_set_address(struct usb_device *udev, struct USBIORequest *req)
{
    struct xhci_ctrl *ctrl = udev->controller;
    u32 slot_id = udev->slot_id;

    /* If already addressed (internal address non-zero), don't re-issue. */
    if (udev->slot_state >= USB_DEV_SLOT_STATE_ADDRESSED)
    {
        KprintfT("slot %lu already addressed (xhci_address=0x%lx), skipping.\n",
                 (ULONG)slot_id, (ULONG)udev->xhci_address);
        if (req)
            xhci_udev_io_reply_data(udev, req, ERR_NO_ERROR, 0);
        return;
    }

    struct USBSetupPacket *setup = req ? &req->setup : NULL;
    const BOOL is_set_address = setup && setup->bRequest == USB_REQ_SET_ADDRESS &&
                                (setup->bmRequestType & USB_TYPE_MASK) == USB_TYPE_STANDARD;
    u32 trb_flags = 0;

    if (udev->slot_state == USB_DEV_SLOT_STATE_DEFAULT)
    {
        /* The SET_ADDRESS that follows the requests the device answered at
         * address 0: the controller sends it now. */
        xhci_setup_default_virt_dev(udev);
    }
    else
    {
        udev->parent = ctrl->pending_parent;
        udev->parent_port = ctrl->pending_parent_port;
        udev->speed = ctrl->pending_parent_speed;

        /*
         * This is the first Set Address since device plug-in
         * so setting up the slot context.
         */
        xhci_setup_addressable_virt_dev(udev);

        /* Neptune reads the device descriptor at address 0 before it sends
         * SET_ADDRESS, and waits out the device's recovery interval after it
         * (USB 2.0 9.2.6.3).  The slot of a USB 2 device asked something
         * else first goes to the Default state, and its SET_ADDRESS goes out
         * when Neptune sends it (xhci_setup_default_virt_dev()).  A USB 3
         * device is addressed at once, as Linux does: some fail requests in
         * the Default state. */
        if (!is_set_address && udev->speed != USB_SPEED_SUPER && udev->speed != USB_SPEED_SUPER_PLUS)
            trb_flags = TRB_BSR;
    }

    KprintfT("queue ADDR_DEV cmd, bsr=%lu in_ctx->bytes=%lx addr=%lu slot=%lu parent_addr=%lu parent_port=%lu route=0x%lx, depth=%lu\n",
             (ULONG)((trb_flags & TRB_BSR) != 0),
             (ULONG)udev->in_ctx->bytes,
             (ULONG)udev->virtual_address,
             (ULONG)slot_id,
             (ULONG)(udev->parent ? udev->parent->virtual_address : 0),
             (ULONG)udev->parent_port,
             (ULONG)udev->route,
             (ULONG)udev->route_depth);

#ifdef TRACE
    /* Dump parent hub's slot context so we can verify DEV_HUB is set */
    if (udev->parent && udev->parent->out_ctx && udev->parent->slot_id != 0)
        xhci_dump_slot_ctx("[xhci-commands] ADDR_DEV parent hub:", udev->parent, FALSE);
#endif

    xhci_queue_command(ctrl, xhci_bus_addr(ctrl, udev->in_ctx->bytes), slot_id, 0, TRB_ADDR_DEV, trb_flags, req, udev);
}

void xhci_address_device(struct usb_device *udev, struct USBIORequest *req)
{
    /*
     * A non-zero slot_id with slot_state==DISABLED means teardown is still in
     * flight (e.g. after a failed/timed-out ADDRESS_DEVICE). Don't reuse that
     * slot for a fresh address attempt until DISABLE_SLOT completes and frees
     * the device context.
     */
    if (xhci_udev_going_away(udev))
    {
        Kprintf("Refusing Address Device while slot teardown is pending: slot=%lu addr=%lu\n",
                (ULONG)udev->slot_id,
                (ULONG)udev->virtual_address);
        if (req)
            xhci_udev_io_reply_failed(udev->controller, req, ERR_HCI_ERROR);
        return;
    }

    /* If we don't have a slot yet, enable one and allocate Virt Dev */
    if (udev->slot_id == 0)
    {
        KprintfT("no slot_id yet; enabling slot...\n");
        xhci_enable_slot(udev, req);
        return;
    }

    xhci_set_address(udev, req);
}
