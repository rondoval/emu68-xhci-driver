/* SPDX-License-Identifier: GPL-2.0-only */

#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <debug.h>
#include <config.h>

#include <exec/errors.h>

#include <iomem.h>
#include <memory.h>
#include <timing.h>

#include <xhci/xhci.h>
#include <xhci/xhci-commands.h>
#include <xhci/xhci-context.h>
#include <xhci/xhci-descriptors.h>
#include <xhci/xhci-endpoint.h>
#include <xhci/xhci-lpm.h>
#include <xhci/xhci-td.h>
#include <xhci/xhci-udev.h>
#include <xhci/xhci-ring.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci-commands] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci-commands] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

struct pending_command; /* forward declaration */

/* TU-local command issuers (used before their definitions) */
static void xhci_enable_slot(struct usb_device *udev, struct xhci_xfer *req);
typedef void (*command_handler)(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event);

struct pending_command
{
    struct MinNode node;
    union xhci_trb *cmd_trb; /* where it is on the command ring */
    struct usb_device *udev; /* for slot/endpoint checks */
    u8 ep_index;             /* endpoint index encoded into the command */
    command_handler complete;
    struct xhci_xfer *req; /* to continue control transfers */
    trb_type type;            /* command type */
    BOOL deadline_active;
    u32 deadline_us;
    BOOL tt_reset_tried;      /* a Stop Endpoint: see xhci_unblock_stop_endpoint() */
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
    cmd->tt_reset_us = now + STOP_EP_TT_RESET_MS * 1000UL;
}

static void xhci_fail_timed_out_command(struct pending_command *cmd)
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
            struct ep_context *ep_ctx = xhci_ep_get_context_for_index(cmd->udev, cmd->ep_index);
            if (ep_ctx)
                xhci_ep_command_done(ep_ctx, cmd->type, FALSE);
        }
        break;

    case TRB_RESET_DEV:
        /* Nothing may resubmit into a half-reset slot; the generic tail
         * replies the op with UHIOERR_TIMEOUT (device-lost to the stack). */
        if (cmd->udev)
        {
            Kprintf("Reset Device timed out for slot %lu\n", (ULONG)cmd->udev->slot_id);
            for (u8 ep_index = 0; ep_index < USB_MAX_ENDPOINT_CONTEXTS; ep_index++)
            {
                struct ep_context *ep_ctx = xhci_ep_get_context_for_index(cmd->udev, ep_index);
                if (ep_ctx)
                    xhci_ep_set_failed(ep_ctx);
            }
        }
        break;

    default:
        break;
    }

    /* NULL udev: the per-type cleanup above may have freed or disabled it
     * (the ctx-op epilogues that need a device recover it by handle). */
    if (cmd->req)
        xhci_xfer_complete(NULL, cmd->req, UHIOERR_TIMEOUT, 0);
}

/* Queue one command for udev on the command ring and ring its doorbell.
 *
 * addr is what the command points at (an input context, a new dequeue
 * pointer; 0 if nothing), req an xfer to answer when the command completes
 * (or NULL), ep the endpoint part of an endpoint command (or NULL).  The
 * controller and the slot id are the device's - the slot id is still 0 when
 * Enable Slot asks for one.
 *
 * TRUE = on the ring with a handler waiting for its completion; FALSE = no
 * completion will be delivered for it, and req, if any, has been failed with
 * UHIOERR_HOSTERROR through its completion path - so its epilogue rolls back
 * exactly as for a command the controller refused. */
static BOOL xhci_queue_command(struct usb_device *udev, trb_type cmd, bus_addr_t addr, struct xhci_xfer *req,
                               const struct xhci_ep_cmd *ep)
{
    struct xhci_ctrl *ctrl = udev->controller;
    struct ExecBase *SysBase = ctrl->sysBase;
    const u8 ep_index = ep ? ep->ep_index : 0;

    /* the handler first: a TRB on the ring without one would still run, and
     * its completion would find nobody waiting */
    struct pending_command *pending_cmd = pool_zalloc(ctrl->metaPool, sizeof(struct pending_command));
    union xhci_trb *trb = pending_cmd ? xhci_ring_enqueue_command(ctrl->cmd_ring, cmd, udev->slot_id, addr, ep) : NULL;
    if (!trb)
    {
        Kprintf("Failed to queue command %s\n", xhci_command_type_name(cmd));
        if (pending_cmd)
            pool_free(ctrl->metaPool, pending_cmd);
        if (req)
            xhci_xfer_complete(udev, req, UHIOERR_HOSTERROR, 0);
        return FALSE;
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

    KprintfT("Queued command type=%s trb=%lx ptr=%08lx_%08lx slot=%lu ep=%lu pending=%lu abort=%ld\n",
             xhci_command_type_name(cmd),
             (ULONG)trb,
             (ULONG)u64_hi32(addr), (ULONG)u64_lo32(addr),
             (ULONG)udev->slot_id,
             (ULONG)ep_index,
             xhci_pending_command_count(ctrl),
             (LONG)ctrl->cmd_abort_pending);

    /* Ring the command ring doorbell — suppressed while an abort is in
     * progress; COMP_CMD_STOP will restart the ring once the HC has stopped. */
    if (!ctrl->cmd_abort_pending)
        xhci_db_ring(ctrl->dba, 0, DB_VALUE_HOST);

    return TRUE;
}

/*
 * Command handlers
 */

/* Stop Endpoint, Reset Endpoint, Set TR Dequeue: the steps of an endpoint's
 * recovery.  The endpoint sequences them itself (xhci-endpoint.c); all that
 * is decided here is whether the command did its work. */
static void handle_ep_command(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    (void)ctrl;
    struct ep_context *ep_ctx = xhci_ep_get_context_for_index(cmd->udev, cmd->ep_index);
    if (!ep_ctx)
    {
        Kprintf("No ep context for slot %lu ep %lu\n",
                (ULONG)cmd->udev->slot_id, (ULONG)cmd->ep_index);
        return;
    }

    /* COMP_CTX_STATE on a Stop or a Reset Endpoint: the endpoint had already
     * left the state the command acts on (stopped, raced out of Halted, or in
     * the Error state).  What follows - re-arming rings via Set TR Dequeue -
     * is still right, so that is no failure.  A Set TR Dequeue has no such
     * excuse. */
    const u32 slot_id = TRB_TO_SLOT_ID(le32(event->event_cmd.flags));
    const xhci_comp_code comp = GET_COMP_CODE(le32(event->event_cmd.status));
    const BOOL ok = slot_id == cmd->udev->slot_id &&
                    (comp == COMP_SUCCESS || (comp == COMP_CTX_STATE && cmd->type != TRB_SET_DEQ));
    if (!ok)
        Kprintf("%s for slot %lu ep %lu failed: completion code %lu, slot %lu\n",
                xhci_command_type_name(cmd->type), (ULONG)cmd->udev->slot_id, (ULONG)cmd->ep_index,
                (ULONG)comp, (ULONG)slot_id);

    xhci_ep_command_done(ep_ctx, cmd->type, ok);
}

/*
 * so this one is awkward, because we do this just before doing control xfers
 * to make sure the endpoint is in the right state.
 * So after this is handled, we need to continue with the control xfer.
 */
static void handle_config_ep(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    (void)ctrl;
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
     * schedule.  The LPM policy shrinks the MEL by the reported ELD; this
     * handler only re-issues the command (spec §4.23.5.2). */
    if (comp == COMP_MEL_ERR &&
        (cmd->type == TRB_CONFIG_EP || cmd->type == TRB_EVAL_CONTEXT) && cmd->udev &&
        /* the retry re-issues udev->in_ctx: stack ops only.  The clear-halt
         * toggle reset (toggle_in_ctx) fails below instead. */
        (!cmd->req || (cmd->req->priv_flags & REQ_CTX_OP)))
    {
        struct usb_device *udev = cmd->udev;
        u32 eld = EVENT_TRB_LEN(status);
        if (!xhci_lpm_handle_mel_err(udev, eld))
        {
            Kprintf("MEL retry limit reached for slot %lu (eld=%lu), giving up\n",
                    (ULONG)udev->slot_id, (ULONG)eld);
            if (cmd->req)
                xhci_xfer_complete(udev, cmd->req, UHIOERR_HOSTERROR, 0);
            return;
        }
        xhci_configure_endpoints(udev, udev->in_ctx, cmd->type == TRB_EVAL_CONTEXT, cmd->req);
        return;
    }

    if (comp != COMP_SUCCESS)
    {
        KprintfT("ERROR: %s command for slot %lu returned completion code 0x%lx.\n", type_name, (ULONG)slot_id, (ULONG)comp);
        /* bandwidth rejections get their own error so the stack can fall
         * back to a lighter altsetting (context ABI) */
        s8 err = (comp == COMP_BW_ERR || comp == COMP_2ND_BW_ERR)
                     ? UHIOERR_NO_BANDWIDTH
                     : UHIOERR_HOSTERROR;
        if (cmd->req)
            xhci_xfer_complete(cmd->udev, cmd->req, err, 0);
        return;
    }

    KprintfT("%s command for slot %lu completed successfully\n", type_name, (ULONG)slot_id);

    cmd->udev->lpm.mel_retry_count = 0;

    /* A context-ABI lifecycle op: this command WAS the operation — reply it.
     * The op epilogues own the slot_state transition (CONFIGURED on a
     * configure, ADDRESSED on a deconfigure; the lifecycle-neutral ops leave
     * it alone).  For NSCMD_USB_SET_LINK_POWER the command is the MEL
     * Evaluate Context, latched before the reply so the stack can arm the
     * port timeouts. */
    if (cmd->req)
        xhci_xfer_complete(cmd->udev, cmd->req, UHIOERR_NO_ERROR, 0);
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
        xhci_xfer_complete(NULL, cmd->req, UHIOERR_HOSTERROR, 0);
        /* Nothing references a slotless device — free it now. */
        if (cmd->udev)
            xhci_udev_free(cmd->udev);
        return;
    }

    struct usb_device *udev = cmd->udev;
    const u32 slot_id = TRB_TO_SLOT_ID(flags);

    udev->slot_id = slot_id & 0xffU;
    udev->slot_state = USB_DEV_SLOT_STATE_ENABLED;
    ctrl->devices_by_slot_id[slot_id] = udev;
    KprintfT("assigned slot_id=%lu\n", (ULONG)slot_id);

    /* Point to output device context in dcbaa. */
    ctrl->dcbaa->dev_context_ptrs[slot_id] = le64(xhci_bus_addr(ctrl, udev->out_ctx->bytes));

    cache_pre_dma(&ctrl->dcbaa->dev_context_ptrs[slot_id], sizeof(__le64), DMA_ReadFromRAM);
    KprintfT("DCBAA[%lu]=%lx\n", (ULONG)slot_id, (ULONG)le64(ctrl->dcbaa->dev_context_ptrs[slot_id]));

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
    (void)ctrl;
    const u32 status = le32(event->event_cmd.status);
    const xhci_comp_code comp = GET_COMP_CODE(status);

    KprintfT("event status=%08lx flags=%08lx\n", (ULONG)status, (ULONG)le32(event->event_cmd.flags));

    s8 err = UHIOERR_NO_ERROR;
    switch (comp)
    {
    case COMP_CTX_STATE:
    case COMP_EBADSLT:
        Kprintf("Setup ERROR: address device command for slot %lu.\n", (ULONG)cmd->udev->slot_id);
        err = UHIOERR_HOSTERROR;
        break;
    case COMP_TX_ERR:
        Kprintf("Device not responding to set address.\n");
        err = UHIOERR_TIMEOUT;
        /* Behind a transaction translator the failed SET_ADDRESS may still
         * sit in the hub's buffer (xHCI 4.6.5).  It went to the default
         * address, which is where the device still is - also after a
         * re-address that followed a device reset.  Nobody waits for the
         * hub's answer: the slot goes away below. */
        cmd->udev->xhci_address = 0;
        xhci_udev_clear_tt_buffer(cmd->udev, 0, USB_ENDPOINT_XFER_CONTROL);
        break;
    case COMP_DEV_ERR:
        Kprintf("ERROR: Incompatible device for address device command.\n");
        err = UHIOERR_BADPARAMS;
        break;
    case COMP_SUCCESS:
        KprintfT("Successful Address Device command\n");
        break;
    default:
        Kprintf("ERROR: unexpected command completion code 0x%lx.\n",
                GET_COMP_CODE(le32(event->event_cmd.status)));
        err = UHIOERR_HOSTERROR;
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
            xhci_xfer_complete(cmd->udev, cmd->req, err, 0);
        return;
    }

    cmd->udev->xhci_address = xhci_get_hardware_address(cmd->udev) & 0xffU;
    cmd->udev->slot_state = USB_DEV_SLOT_STATE_ADDRESSED;
    KprintfT("Assigned xHCI address %lu to slot %lu\n",
             (ULONG)cmd->udev->xhci_address, (ULONG)cmd->udev->slot_id);

    /* A context-ABI create op: the device is now addressed — fill the
     * handle and reply. */
    if (cmd->req)
        xhci_xfer_complete(cmd->udev, cmd->req, UHIOERR_NO_ERROR, 0);
}

static void handle_reset_device(struct xhci_ctrl *ctrl, struct pending_command *cmd, union xhci_trb *event)
{
    (void)ctrl;
    const u32 status = le32(event->event_cmd.status);
    struct usb_device *udev = cmd->udev;

    KprintfT("event status=%08lx flags=%08lx\n", (ULONG)status, (ULONG)le32(event->event_cmd.flags));
    if (GET_COMP_CODE(status) != COMP_SUCCESS)
    {
        Kprintf("ERROR: Reset Device command failed for slot %lu.\n", (ULONG)udev->slot_id);
        if (cmd->req)
            xhci_xfer_complete(udev, cmd->req, UHIOERR_HOSTERROR, 0);
        return;
    }

    KprintfT("Reset Device for slot %lu completed successfully.\n", (ULONG)udev->slot_id);

    /* The command dropped every endpoint but EP0 and put the slot in
     * Default: retire ALL software endpoint contexts (streams die with
     * them), failing everything in flight — recovery collateral, not
     * timeouts (the dead-count weighs TIMEOUT +3).  EP0 is rebuilt fresh by
     * the chained Address Device (ctx_wire_ep0), and the device's endpoint
     * tokens stay valid: the token generation is stamped per CREATE_DEVICE,
     * not per endpoint context. */
    xhci_ep_destroy_contexts(udev, IOERR_ABORTED);
    udev->slot_state = USB_DEV_SLOT_STATE_DEFAULT;

    /* BSR=0 re-address, threading the op reply: handle_address_device
     * replies it on success (handle preserved, device Addressed) and
     * disables the slot on failure (an op error is device-lost). */
    xhci_address_device(udev, cmd->req);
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
    [TRB_RESET_EP] = handle_ep_command,       /* Reset Endpoint Command */
    [TRB_STOP_RING] = handle_ep_command,      /* Stop Transfer Ring Command */
    [TRB_SET_DEQ] = handle_ep_command,        /* Set Transfer Ring Dequeue Pointer Command */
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
        cache_pre_dma(trb, passed * sizeof(*trb), DMA_ReadFromRAM);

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
        xhci_fail_timed_out_command(timed_out_cmd);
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
 * xhci_unblock_stop_endpoint() - Help a Stop Endpoint that does not complete.
 * @cmd: the command the controller is executing
 * @now: get_time() of this tick
 *
 * The controller answers a Stop Endpoint only once the transaction in progress
 * has ended, and works on no other command meanwhile.  For a low or full speed
 * device the hub's transaction translator has to end it; one that has locked
 * up (seen when a keyboard was pulled off its hub in use) never does, and the
 * command ring stands still for every device on the controller, Command Abort
 * included.  Resetting the translator ends the transaction, and the stop
 * completes.  Once per command: if it does not help, the command times out.
 */
static void xhci_unblock_stop_endpoint(struct pending_command *cmd, u32 now)
{
    if (cmd->type != TRB_STOP_RING || cmd->tt_reset_tried || !time_deadline_passed(now, cmd->tt_reset_us))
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
        xhci_unblock_stop_endpoint(cmd, now);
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
        xhci_fail_timed_out_command(cmd);
        pool_free(ctrl->metaPool, cmd);
        xhci_start_head_command_clock(ctrl);
        return;
    }

    if (cmd)
    {
        if (cmd->complete)
            cmd->complete(ctrl, cmd, event);
        else
            Kprintf("No handler for command TRB %lx\n", (ULONG)cmd->cmd_trb);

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

/* One command of an endpoint's recovery (see the header): Stop Endpoint and
 * Reset Endpoint address the endpoint, Set TR Dequeue one of its rings. */
BOOL xhci_queue_ep_command(struct usb_device *udev, u8 ep_index, trb_type cmd, u32 flags, struct xhci_ring *ring, bus_addr_t deq)
{
    const struct xhci_ep_cmd ep = {.ep_index = ep_index, .flags = flags, .ring = ring};
    return xhci_queue_command(udev, cmd, deq, NULL, &ep);
}

/*
 * Issues a Reset Device command (NSCMD_USB_RESET_DEVICE): the stack has just
 * port-reset the device — it sits in Default state on the wire — and this
 * informs the xHC, which drops every endpoint but EP0 and puts the slot in
 * Default (xHCI 4.6.11).  handle_reset_device retires the software endpoint
 * contexts and chains Address Device (BSR=0), so the handle comes back
 * Addressed with a fresh EP0; the stack rebuilds the rest with
 * SET_CONFIGURATION + CONFIGURE_ENDPOINTS (+ ALLOC_STREAMS).
 */
void xhci_reset_device(struct usb_device *udev, struct xhci_xfer *req)
{
    xhci_queue_command(udev, TRB_RESET_DEV, 0, req, NULL);
}

/* TRUE while any command of this device is still on the command ring. */
BOOL xhci_device_command_pending(struct usb_device *udev)
{
    struct xhci_ctrl *ctrl = udev->controller;

    for (struct MinNode *node = ctrl->pending_commands.mlh_Head; node->mln_Succ; node = node->mln_Succ)
    {
        if (((struct pending_command *)node)->udev == udev)
            return TRUE;
    }

    return FALSE;
}

/**
 * Issue a configure endpoint command or evaluate context command
 *
 * @param udev	pointer to the Device Data Structure
 * @param in_ctx	input context the command carries (udev->in_ctx, or
 *              	toggle_in_ctx for the clear-halt toggle reset)
 * @param ctx_change	flag to indicate the Context has changed or NOT
 * @param req       Optional xfer to reply when the command completes (or,
 *                  when it cannot be queued, at once with UHIOERR_HOSTERROR)
 */
void xhci_configure_endpoints(struct usb_device *udev, struct xhci_container_ctx *in_ctx, BOOL ctx_change, struct xhci_xfer *req)
{
    struct ExecBase *SysBase = udev->sysBase;

    cache_pre_dma(in_ctx->bytes, in_ctx->size, DMA_ReadFromRAM);
    xhci_queue_command(udev, ctx_change ? TRB_EVAL_CONTEXT : TRB_CONFIG_EP, xhci_bus_addr(udev->controller, in_ctx->bytes), req, NULL);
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
static void xhci_enable_slot(struct usb_device *udev, struct xhci_xfer *req)
{
    xhci_queue_command(udev, TRB_ENABLE_SLOT, 0, req, NULL);
}

void xhci_disable_slot(struct usb_device *udev)
{
    /* Quiesced endpoints, no Stop Endpoint outstanding: an abort landing in
     * this window is noted but issues nothing — its transfer is retired by
     * the DISABLE_SLOT completion (xhci_udev_free) or its command timeout. */
    for (u8 ep_index = 0; ep_index < USB_MAX_ENDPOINT_CONTEXTS; ep_index++)
    {
        struct ep_context *ep_ctx = xhci_ep_get_context_for_index(udev, ep_index);
        if (ep_ctx)
            xhci_ep_quiesce(ep_ctx);
    }

    if (udev->slot_state == USB_DEV_SLOT_STATE_DISABLED)
    {
        KprintfT("queue DISABLE_SLOT skipped; slot_id=%lu already disabled\n", (ULONG)udev->slot_id);
        return;
    }

    udev->slot_state = USB_DEV_SLOT_STATE_DISABLED;
    xhci_queue_command(udev, TRB_DISABLE_SLOT, 0, NULL, NULL);
}

static void xhci_set_address(struct usb_device *udev, struct xhci_xfer *req)
{

    /* If already addressed (internal address non-zero), don't re-issue.
     * The funnel runs the ctx-op epilogue, so a CREATE landing here still
     * gets its handle and EP0 token filled. */
    if (udev->slot_state >= USB_DEV_SLOT_STATE_ADDRESSED)
    {
        KprintfT("slot %lu already addressed (xhci_address=0x%lx), skipping.\n",
                 (ULONG)udev->slot_id, (ULONG)udev->xhci_address);
        if (req)
            xhci_xfer_complete(udev, req, UHIOERR_NO_ERROR, 0);
        return;
    }

    /* parent/port/speed were set explicitly by NSCMD_USB_CREATE_DEVICE */

    /*
     * This is the first Set Address since device plug-in
     * so setting up the slot context.
     */
    if (!xhci_setup_addressable_virt_dev(udev))
    {
        /* no EP0 ring to give the controller: the slot goes, as after an
         * Address Device that failed */
        xhci_disable_slot(udev);
        xhci_xfer_complete(udev, req, UHIOERR_OUTOFMEMORY, 0);
        return;
    }

    KprintfT("queue ADDR_DEV cmd, in_ctx->bytes=%lx slot=%lu parent_slot=%lu parent_port=%lu route=0x%lx, depth=%lu\n",
             (ULONG)udev->in_ctx->bytes,
             (ULONG)udev->slot_id,
             (ULONG)(udev->parent ? udev->parent->slot_id : 0),
             (ULONG)udev->parent_port,
             (ULONG)udev->route,
             (ULONG)udev->route_depth);

#ifdef TRACE
    /* Dump parent hub's slot context so we can verify DEV_HUB is set */
    if (udev->parent && udev->parent->out_ctx && udev->parent->slot_id != 0)
        xhci_dump_slot_ctx("[xhci-commands] ADDR_DEV parent hub:", udev->parent, FALSE);
#endif

    xhci_queue_command(udev, TRB_ADDR_DEV, xhci_bus_addr(udev->controller, udev->in_ctx->bytes), req, NULL);
}

void xhci_address_device(struct usb_device *udev, struct xhci_xfer *req)
{
    /*
     * A non-zero slot_id with slot_state==DISABLED means teardown is still in
     * flight (e.g. after a failed/timed-out ADDRESS_DEVICE). Don't reuse that
     * slot for a fresh address attempt until DISABLE_SLOT completes and frees
     * the device context.
     */
    if (udev->slot_id != 0 && udev->slot_state == USB_DEV_SLOT_STATE_DISABLED)
    {
        Kprintf("Refusing Address Device while slot teardown is pending: slot=%lu\n",
                (ULONG)udev->slot_id);
        if (req)
            xhci_xfer_complete(udev, req, UHIOERR_HOSTERROR, 0);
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
