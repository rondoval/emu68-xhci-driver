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

#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#endif

#include <exec/errors.h>

#include <debug.h>

#include <iomem.h>
#include <memory.h>

#include <xhci/xhci.h>
#include <xhci/ch9.h>
#include <xhci/xhci-commands.h>
#include <xhci/xhci-endpoint.h>
#include <xhci/xhci-ring.h>
#include <xhci/xhci-root-hub.h>
#include <xhci/xhci-udev.h>
#include <xhci/xhci-context.h>
#include <xhci/xhci-descriptors.h>
#include <xhci/xhci-lpm.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci-context] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci-context] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

/**
 * Allocates the Container context
 *
 * @param ctrl	Host controller data structure
 * @param type type of XHCI Container Context
 * Return: NULL if failed else pointer to the context on success
 */
struct xhci_container_ctx *xhci_alloc_container_ctx(struct xhci_ctrl *ctrl, u32 type)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    struct xhci_container_ctx *ctx = pool_zalloc(ctrl->metaPool, sizeof(struct xhci_container_ctx));
    if (!ctx)
    {
        Kprintf("Failed to allocate container context\n");
        return NULL;
    }

    if ((type != XHCI_CTX_TYPE_DEVICE) && (type != XHCI_CTX_TYPE_INPUT))
    {
        Kprintf("Invalid context type\n");
        pool_free(ctrl->metaPool, ctx);
        return NULL;
    }

    ctx->type = type;
    ctx->size = (USB_MAX_ENDPOINT_CONTEXTS + 1) * CTX_SIZE(mmio_read32(&ctrl->hccr->cr_hccparams1));
    if (type == XHCI_CTX_TYPE_INPUT)
        ctx->size += CTX_SIZE(mmio_read32(&ctrl->hccr->cr_hccparams1));

    ctx->bytes = xhci_malloc_page_bounded(ctrl, ctx->size, XHCI_ALIGNMENT);
    return ctx;
}

/**
 * frees the "xhci_container_ctx" pointer passed
 *
 * @param ptr	pointer to "xhci_container_ctx" to be freed
 * Return: none
 */
void xhci_free_container_ctx(struct xhci_ctrl *ctrl, struct xhci_container_ctx *ctx)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    dma_free(ctrl->dmaPool, ctx->bytes);
    pool_free(ctrl->metaPool, ctx);
}

/**
 * Give the input control context for the passed container context
 *
 * @param ctx	pointer to the context
 * Return: pointer to the Input control context data
 */
static struct xhci_input_control_ctx *xhci_get_input_control_ctx(struct xhci_container_ctx *ctx)
{
    /* Every caller passes a device's in_ctx, allocated as the input type, so
     * this is an invariant, not a runtime error: never return NULL here.  A
     * NULL result would be dereferenced at offset 4 by the callers, which GCC
     * compiles as a store to address 4 (the Exec base pointer) plus a trap. */
    KASSERT(ctx->type == XHCI_CTX_TYPE_INPUT, "xhci_get_input_control_ctx: not an input context");
    return (struct xhci_input_control_ctx *)ctx->bytes;
}

/**
 * Give the slot context for the passed container context
 *
 * @param ctrl	Host controller data structure
 * @param ctx	pointer to the context
 * Return: pointer to the slot control context data
 */
static struct xhci_slot_ctx *xhci_get_slot_ctx(struct xhci_ctrl *ctrl, struct xhci_container_ctx *ctx)
{
    if (ctx->type == XHCI_CTX_TYPE_DEVICE)
        return (struct xhci_slot_ctx *)ctx->bytes;

    return (struct xhci_slot_ctx *)(ctx->bytes + CTX_SIZE(mmio_read32(&ctrl->hccr->cr_hccparams1)));
}

/**
 * Gets the EP context from based on the ep_index
 *
 * @param ctrl	Host controller data structure
 * @param ctx	context container
 * @param ep_index	index of the endpoint
 * Return: pointer to the End point context
 */
static struct xhci_ep_ctx *xhci_get_ep_ctx(struct xhci_ctrl *ctrl, struct xhci_container_ctx *ctx, u8 ep_index)
{
    /* increment ep index by offset of start of ep ctx array */
    ep_index++;
    if (ctx->type == XHCI_CTX_TYPE_INPUT)
        ep_index++;

    return (struct xhci_ep_ctx *)(ctx->bytes + (ep_index * CTX_SIZE(mmio_read32(&ctrl->hccr->cr_hccparams1))));
}

u32 xhci_get_hardware_address(struct usb_device *udev)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_slot_ctx *slot_ctx = xhci_get_slot_ctx(udev->controller, udev->out_ctx);
    xhci_inval_cache(slot_ctx, sizeof(struct xhci_slot_ctx));
    return le32(slot_ctx->dev_state) & DEV_ADDR_MASK;
}

/**
 * xhci_get_hardware_slot_state() - The Slot State the controller reports
 * @udev: the device
 *
 * Return: SLOT_STATE_DISABLED (Enabled reads the same), SLOT_STATE_DEFAULT,
 * SLOT_STATE_ADDRESSED or SLOT_STATE_CONFIGURED, from the output Slot Context.
 */
u32 xhci_get_hardware_slot_state(struct usb_device *udev)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_slot_ctx *slot_ctx = xhci_get_slot_ctx(udev->controller, udev->out_ctx);
    xhci_inval_cache(slot_ctx, sizeof(struct xhci_slot_ctx));
    return GET_SLOT_STATE(le32(slot_ctx->dev_state));
}

bus_addr_t xhci_get_endpoint_deq_ptr(struct usb_device *udev, u8 ep_index)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ep_ctx *ep_ctx = xhci_get_ep_ctx(udev->controller, udev->out_ctx, ep_index);
    xhci_inval_cache(ep_ctx, sizeof(struct xhci_ep_ctx));
    return le64(ep_ctx->deq);
}

/**
 * Copy output xhci_ep_ctx to the input xhci_ep_ctx copy.
 * Useful when you want to change one particular aspect of the endpoint
 * and then issue a configure endpoint command.
 *
 * @param ctrl	Host controller data structure
 * @param in_ctx contains the input context
 * @param out_ctx contains the input context
 * @param ep_index index of the end point
 * Return: none
 */
static void xhci_endpoint_copy(struct xhci_ctrl *ctrl,
                               struct xhci_container_ctx *in_ctx,
                               struct xhci_container_ctx *out_ctx,
                               u8 ep_index)
{
    struct xhci_ep_ctx *out_ep_ctx = xhci_get_ep_ctx(ctrl, out_ctx, ep_index);
    struct xhci_ep_ctx *in_ep_ctx = xhci_get_ep_ctx(ctrl, in_ctx, ep_index);

    in_ep_ctx->ep_info = out_ep_ctx->ep_info;
    in_ep_ctx->ep_info2 = out_ep_ctx->ep_info2;
    in_ep_ctx->deq = out_ep_ctx->deq;
    in_ep_ctx->tx_info = out_ep_ctx->tx_info;
}

/**
 * Copy output xhci_slot_ctx to the input xhci_slot_ctx.
 * Useful when you want to change one particular aspect of the slot
 * and then issue a Configure Endpoint or Evaluate Context command.
 * Slot State and USB Device Address are not copied: the xHC alone sets them
 * (xHCI 4.5.3), and as input both are 0 (4.5.2).
 *
 * @param ctrl	Host controller data structure
 * @param in_ctx contains the inpout context
 * @param out_ctx contains the inpout context
 * Return: none
 */
static void xhci_slot_copy(struct xhci_ctrl *ctrl, struct xhci_container_ctx *in_ctx,
                           struct xhci_container_ctx *out_ctx)
{
    struct xhci_slot_ctx *in_slot_ctx = xhci_get_slot_ctx(ctrl, in_ctx);
    struct xhci_slot_ctx *out_slot_ctx = xhci_get_slot_ctx(ctrl, out_ctx);

    in_slot_ctx->dev_info = out_slot_ctx->dev_info;
    in_slot_ctx->dev_info2 = out_slot_ctx->dev_info2;
    in_slot_ctx->tt_info = out_slot_ctx->tt_info;
    in_slot_ctx->dev_state = 0;
}

static void build_route_string(struct usb_device *udev)
{
    if (!udev)
        return;

    struct usb_device *parent = udev->parent;
    if (!parent || !parent->parent)
    {
        /* root hub and the first tier hub don't need routing */
        udev->route = 0;
        udev->route_depth = 0;
        return;
    }

    u8 nibble = (udev->parent_port > 15) ? 0xf : udev->parent_port;
    u32 route_depth = parent->route_depth + 1U;
    udev->route_depth = (u8)((route_depth <= 0xffU) ? route_depth : 0xffU);
    if (parent->route_depth > 5)
    {
        Kprintf("Route depth %lu exceeds xHCI max of 5, not adding to route string\n", (ULONG)parent->route_depth);
        udev->route = parent->route;
        return;
    }

    /*
     * xHCI route string packs hub port numbers in 4-bit nibbles where
     * the first hub tier below root occupies bits [3:0], second tier
     * occupies [7:4], etc.
     *
     * route_depth tracks tier count (1 for first tier), so the nibble
     * shift is based on parent depth.
     */
    u32 route_shift = (u32)parent->route_depth << 2;
    udev->route = parent->route | ((u32)nibble << route_shift);
}

u32 xhci_find_root_port(struct usb_device *udev)
{
    u32 root_port = udev->parent_port;
    if (udev->parent)
    {
        struct usb_device *ancestor = udev->parent;

        while (ancestor)
        {
            if (ancestor->parent_port)
                root_port = ancestor->parent_port;

            if (!ancestor->parent)
                break;

            ancestor = ancestor->parent;
        }
    }
    return root_port;
}

/* TRUE if hub is a HS multi-TT hub with its multi-TT interface selected:
 * bDeviceProtocol == 2 (capability) and the active altsetting of the hub
 * interface has bInterfaceProtocol == 2. */
BOOL xhci_hub_multi_tt_enabled(struct usb_device *hub)
{
    if (!hub->is_hub || hub->speed != USB_SPEED_HIGH || hub->device_protocol != 2)
        return FALSE;

    struct usb_config *cfg = hub->active_config;
    if (!cfg)
        return FALSE;

    for (u8 i = 0; i < cfg->no_of_if; ++i)
    {
        struct usb_interface_altsetting *alt = cfg->if_desc[i].active_altsetting;
        if (alt && alt->desc.bInterfaceClass == USB_CLASS_HUB)
            return alt->desc.bInterfaceProtocol == 2;
    }
    return FALSE;
}

/* The hub whose transaction translator serves a low or full speed device: the
 * nearest high-speed hub up the tree.  *tt_port is the port of that hub the
 * device hangs off, directly or through full-speed hubs.  NULL = none (a
 * device of another speed, or one that sits on a root port or under a
 * full-speed hub that does; the root hub, emulated, has no slot and no
 * translator). */
struct usb_device *xhci_tt_hub(struct usb_device *udev, u8 *tt_port)
{
    if (udev->speed != USB_SPEED_LOW && udev->speed != USB_SPEED_FULL)
        return NULL;

    u8 port = udev->parent_port;

    for (struct usb_device *hub = udev->parent; hub; hub = hub->parent)
    {
        if (hub->is_hub && hub->slot_id != 0 && hub->speed >= USB_SPEED_HIGH)
        {
            *tt_port = port;
            return hub;
        }
        port = hub->parent_port;
    }

    return NULL;
}

/**
 * Setup an xHCI virtual device for a Set Address command
 *
 * @param udev pointer to the Device Data Structure
 * Return: FALSE when there is no memory for the control endpoint; Address Device must not be sent then
 */
BOOL xhci_setup_addressable_virt_dev(struct usb_device *udev)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;
    KprintfT("Setting up addressable virtual device addr=%lu parent_addr=%lu parent_port=%lu\n",
             (ULONG)udev->virtual_address,
             (ULONG)(udev->parent ? udev->parent->virtual_address : 0),
             (ULONG)udev->parent_port);
    build_route_string(udev);

    /* Extract the EP0 and Slot Ctrl */
    struct xhci_ep_ctx *ep0_ctx = xhci_get_ep_ctx(ctrl, udev->in_ctx, 0);
    struct xhci_slot_ctx *slot_ctx = xhci_get_slot_ctx(ctrl, udev->in_ctx);
    KprintfT("slot=%lu in_ctx=%lx out_ctx=%lx ep0_ctx=%lx slot_ctx=%lx\n",
             (ULONG)udev->slot_id, (ULONG)udev->in_ctx, (ULONG)udev->out_ctx,
             (ULONG)ep0_ctx, (ULONG)slot_ctx);

    u32 dev_info = le32(slot_ctx->dev_info);
    dev_info &= ~(ROUTE_STRING_MASK | DEV_SPEED | DEV_MTT | LAST_CTX_MASK);
    dev_info |= (udev->route & ROUTE_STRING_MASK);
    /* Only the control endpoint is valid - one endpoint context */
    dev_info |= LAST_CTX(1);

    switch (udev->speed)
    {
    case USB_SPEED_SUPER:
    case USB_SPEED_SUPER_PLUS:
        dev_info |= SLOT_SPEED_SS;
        break;
    case USB_SPEED_HIGH:
        dev_info |= SLOT_SPEED_HS;
        break;
    case USB_SPEED_FULL:
        dev_info |= SLOT_SPEED_FS;
        break;
    case USB_SPEED_LOW:
        dev_info |= SLOT_SPEED_LS;
        break;
    default:
        /* Speed was set earlier, this shouldn't happen. */
        Kprintf("Unknown device speed %lu\n", (ULONG)udev->speed);
    }

    slot_ctx->dev_info = le32(dev_info);

    // Find root hub port number
    u32 root_port = xhci_find_root_port(udev);

    KprintfT("xhci_setup_addressable_virt_dev: parent_addr=%lu port_num=%lu root_port_num=%lu speed=%lu route=%lx route_depth=%lu\n",
             (ULONG)udev->parent->virtual_address, (ULONG)udev->parent_port, (ULONG)root_port, (ULONG)udev->speed, (ULONG)udev->route, (ULONG)udev->route_depth);

    u32 dev_info2 = le32(slot_ctx->dev_info2);
    dev_info2 &= ~(ROOT_HUB_PORT_MASK << ROOT_HUB_PORT_SHIFT);
    dev_info2 |= ROOT_HUB_PORT(root_port);
    slot_ctx->dev_info2 = le32(dev_info2);

    u32 tt_info = 0;
    if (udev->speed == USB_SPEED_LOW || udev->speed == USB_SPEED_FULL)
    {
        u8 tt_port;
        struct usb_device *tt_hub = xhci_tt_hub(udev, &tt_port);

        if (tt_hub)
        {
            tt_info = TT_SLOT(tt_hub->slot_id) | TT_PORT(tt_port);

            /* xHCI 6.2.2: a LS/FS device behind a multi-TT hub mirrors
             * the hub's enabled MTT mode.  Safe at address time: the hub
             * class selects the TT mode before powering ports. */
            if (xhci_hub_multi_tt_enabled(tt_hub))
            {
                dev_info |= DEV_MTT;
                slot_ctx->dev_info = le32(dev_info);
            }

            KprintfT("xhci_setup_addressable_virt_dev: tt_slot=%lu tt_port=%lu tt_info=%08lx mtt=%ld\n",
                     (ULONG)tt_hub->slot_id, (ULONG)tt_port, (ULONG)tt_info,
                     (LONG)((dev_info & DEV_MTT) != 0));
        }
        else
            Kprintf("Low or full speed device addr %lu not behind a high-speed hub???\n", (ULONG)udev->virtual_address);
    }

    /* TODO for SS/SSP if connected by higher rank hub:
     * - TT_SLOT shoud contain slot id of the parent hub
     * - TT_PORT should be the port number on the parent hub that this device is connected to
     */

    slot_ctx->tt_info = le32(tt_info);

    /* Steps 4 and 5 - the EP0 ring is allocated below */
    ep0_ctx->ep_info2 = le32(EP_TYPE(CTRL_EP));
    KprintfT("xhci_setup_addressable_virt_dev: SPEED=%lu\n", (ULONG)udev->speed);

    u32 max_packet_size = 0;
    switch (udev->speed)
    {
    case USB_SPEED_SUPER:
    case USB_SPEED_SUPER_PLUS:
        ep0_ctx->ep_info2 |= le32(MAX_PACKET(512));
        max_packet_size = 512;
        KprintfT("xhci_setup_addressable_virt_dev: MPS=512\n");
        break;
    case USB_SPEED_HIGH:
    /* USB core guesses at a 64-byte max packet first for FS devices */
    case USB_SPEED_FULL:
        ep0_ctx->ep_info2 |= le32(MAX_PACKET(64));
        max_packet_size = 64;
        KprintfT("xhci_setup_addressable_virt_dev: MPS=64\n");
        break;
    case USB_SPEED_LOW:
        ep0_ctx->ep_info2 |= le32(MAX_PACKET(8));
        max_packet_size = 8;
        KprintfT("xhci_setup_addressable_virt_dev: MPS=8\n");
        break;
    default:
        /* New speed? */
        Kprintf("Unknown device speed %lu\n", (ULONG)udev->speed);
    }

    /* EP 0 can handle "burst" sizes of 1, so Max Burst Size field is 0 */
    ep0_ctx->ep_info2 |= le32(MAX_BURST(0) | ERROR_COUNT(3));

    if (!xhci_ep_create_context(udev, 0, max_packet_size, /*max_burst*/ 0))
    {
        Kprintf("Failed to create EP0 context\n");
        return FALSE;
    }

    struct ep_context *ep_ctx = xhci_ep_get_context_for_index(udev, 0);
    struct xhci_ring *ring = xhci_ep_get_ring(ep_ctx);
    ep0_ctx->deq = le64(xhci_ring_get_new_dequeue_ptr(udev->controller, ring));

    /*
     * xHCI spec 6.2.3:
     * software shall set 'Average TRB Length' to 8 for control endpoints.
     */
    ep0_ctx->tx_info = le32(EP_AVG_TRB_LENGTH(8));

    /* Steps 7 and 8 were done in xhci_alloc_virt_device() */

    xhci_flush_cache(ep0_ctx, sizeof(struct xhci_ep_ctx), 0);
    xhci_flush_cache(slot_ctx, sizeof(struct xhci_slot_ctx), 0);
    KprintfT("xhci_setup_addressable_virt_dev: ep0 deq=%lx tx_info=%08lx dev_info=%08lx dev_info2=%08lx\n",
             (ULONG)le64(ep0_ctx->deq), (ULONG)le32(ep0_ctx->tx_info),
             (ULONG)le32(slot_ctx->dev_info), (ULONG)le32(slot_ctx->dev_info2));

    struct xhci_input_control_ctx *ctrl_ctx = xhci_get_input_control_ctx(udev->in_ctx);
    ctrl_ctx->add_flags = le32(SLOT_FLAG | EP0_FLAG);
    ctrl_ctx->drop_flags = 0;

    xhci_flush_cache(ctrl_ctx, sizeof(struct xhci_input_control_ctx), 0);
    return TRUE;
}

/**
 * xhci_setup_default_virt_dev() - Ready the input context of a slot in the
 *                                 Default state for its SET_ADDRESS
 * @udev: the device, its slot in the Default state (an Address Device with
 *        TRB_BSR has completed)
 *
 * The second Address Device copies the Input Slot and Endpoint 0 Contexts to
 * the output context again (xHCI 4.6.5).  The slot context still holds what
 * xhci_setup_addressable_virt_dev() wrote.  EP0's is written anew, as that
 * function does, with two values brought up to date: the TR Dequeue Pointer,
 * to where the EP0 ring stands after the requests sent at address 0 (Linux's
 * xhci_copy_ep0_dequeue_into_input_ctx()), and the packet size the input
 * context carries last.  That is bMaxPacketSize0 once xhci_update_maxpacket()
 * has run, and an Evaluate Context for it may still be queued: it reads the
 * same packet size from this context.
 */
void xhci_setup_default_virt_dev(struct usb_device *udev)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;
    struct xhci_ep_ctx *ep0_ctx = xhci_get_ep_ctx(ctrl, udev->in_ctx, 0);
    struct xhci_ring *ring = xhci_ep_get_ring(xhci_ep_get_context_for_index(udev, 0));
    const u32 max_packet_size = MAX_PACKET_DECODED(le32(ep0_ctx->ep_info2));

    ep0_ctx->ep_info = 0;
    ep0_ctx->ep_info2 = le32(EP_TYPE(CTRL_EP) | MAX_PACKET(max_packet_size) |
                             MAX_BURST(0) | ERROR_COUNT(3));
    ep0_ctx->deq = le64(xhci_ring_get_new_dequeue_ptr(udev->controller, ring));
    ep0_ctx->tx_info = le32(EP_AVG_TRB_LENGTH(8));
    xhci_flush_cache(ep0_ctx, sizeof(struct xhci_ep_ctx), 0);

    struct xhci_input_control_ctx *ctrl_ctx = xhci_get_input_control_ctx(udev->in_ctx);
    ctrl_ctx->add_flags = le32(SLOT_FLAG | EP0_FLAG);
    ctrl_ctx->drop_flags = 0;
    xhci_flush_cache(ctrl_ctx, sizeof(struct xhci_input_control_ctx), 0);

    KprintfT("xhci_setup_default_virt_dev: slot=%lu ep0 deq=%lx mps=%lu\n",
             (ULONG)udev->slot_id, (ULONG)le64(ep0_ctx->deq), (ULONG)max_packet_size);
}

static void xhci_update_hub_tt(struct usb_device *udev, struct xhci_container_ctx *in_ctx)
{
    if (!udev || !udev->controller)
        return;

    if (udev->slot_id == 0)
        return;

    struct xhci_ctrl *ctrl = udev->controller;

    struct xhci_slot_ctx *slot_ctx = xhci_get_slot_ctx(ctrl, in_ctx);
    if (!slot_ctx)
        return;

    u32 dev_info = le32(slot_ctx->dev_info);
    u32 dev_info2 = le32(slot_ctx->dev_info2);
    u32 tt_info = le32(slot_ctx->tt_info);

    if (udev->is_hub)
    {
        dev_info |= DEV_HUB;
        dev_info2 &= ~(0xff << 24);
        dev_info2 |= XHCI_MAX_PORTS(udev->hub_num_ports);

        if (udev->speed == USB_SPEED_HIGH)
        {
            /* For high-speed hubs, TT think time is encoded in the hub descriptor */
            tt_info &= ~TT_THINK_TIME(0x03);
            tt_info |= TT_THINK_TIME(udev->tt_think_time);

            /* xHCI 6.2.2: MTT reflects the *enabled* multi-TT mode */
            if (xhci_hub_multi_tt_enabled(udev))
                dev_info |= DEV_MTT;
            else
                dev_info &= ~(u32)DEV_MTT;
        }
    }

    slot_ctx->dev_info = le32(dev_info);
    slot_ctx->dev_info2 = le32(dev_info2);
    slot_ctx->tt_info = le32(tt_info);
}

/*
 * Full speed devices may have a max packet size greater than 8 bytes, but the
 * USB core doesn't know that until it reads the first 8 bytes of the
 * descriptor.  If the usb_device's max packet size changes after that point,
 * we need to issue an evaluate context command and wait on it.
 *
 * Only the hardware context changes here.  The software packet size follows
 * once the controller has accepted the command (xhci_ep0_commit_max_packet),
 * so a refused command leaves the two agreeing.
 *
 * @param udev	pointer to the Device Data Structure
 */
void xhci_update_maxpacket(struct usb_device *udev, u16 max_packet_size)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;
    u8 ep_index = 0; /* control endpoint */

    xhci_inval_cache(udev->out_ctx->bytes, udev->out_ctx->size);
    KprintfT("Checking max packet size for ep 0 of address %lu (slot %lu)\n", (ULONG)udev->virtual_address, (ULONG)udev->slot_id);

    struct xhci_ep_ctx *ep_ctx = xhci_get_ep_ctx(ctrl, udev->out_ctx, ep_index);
    u16 hw_max_packet_size = (u16)MAX_PACKET_DECODED(le32(ep_ctx->ep_info2));

    if (hw_max_packet_size == max_packet_size)
    {
        KprintfT("Max Packet Size for ep 0 is already correct at %lu.\n", (ULONG)max_packet_size);
        return;
    }

    KprintfT("Max Packet Size for ep 0 changed to %lu.\n", (ULONG)max_packet_size);
    KprintfT("Max packet size in xHCI HW = %lu\n", (ULONG)hw_max_packet_size);

    /* Set up the modified control endpoint 0 */
    xhci_endpoint_copy(ctrl, udev->in_ctx,
                       udev->out_ctx, ep_index);
    ep_ctx = xhci_get_ep_ctx(ctrl, udev->in_ctx, ep_index);
    ep_ctx->ep_info2 &= le32(~MAX_PACKET(MAX_PACKET_MASK));
    ep_ctx->ep_info2 |= le32(MAX_PACKET(max_packet_size));

    /*
     * Set up the input context flags for the command
     * FIXME: This won't work if a non-default control endpoint
     * changes max packet sizes.
     */
    struct xhci_input_control_ctx *ctrl_ctx = xhci_get_input_control_ctx(udev->in_ctx);
    ctrl_ctx->add_flags = le32(EP0_FLAG);
    ctrl_ctx->drop_flags = 0;

    xhci_configure_endpoints(udev, TRUE, NULL);
}

/*
 * An Evaluate Context succeeded: the output context holds the EP0 packet size
 * the controller now uses, and the software size follows it.  Called after
 * every successful Evaluate Context; for the MEL ones EP0 is unchanged and
 * this is a no-op.
 */
void xhci_ep0_commit_max_packet(struct usb_device *udev)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;

    xhci_inval_cache(udev->out_ctx->bytes, udev->out_ctx->size);
    struct xhci_ep_ctx *ep_ctx = xhci_get_ep_ctx(ctrl, udev->out_ctx, 0);
    xhci_ep_set_max_packet_size(xhci_ep_get_context_for_index(udev, 0),
                                MAX_PACKET_DECODED(le32(ep_ctx->ep_info2)));
}

/**
 * Fill endpoint contexts for interface descriptor ifdesc.
 *
 * @param udev		pointer to the USB device structure
 * @param ctrl		pointer to the xhci pravte device structure
 * @param virt_dev	pointer to the xhci virtual device structure
 * @param ifdesc	pointer to the USB interface config descriptor
 * Return: returns the status of xhci_init_ep_contexts_if
 */
static s8 xhci_init_ep_contexts_if(struct usb_device *udev, struct usb_interface *ifdesc)
{
    struct xhci_ctrl *ctrl = udev->controller;
    KprintfT("xhci_init_ep_contexts_if: enter\n");
    struct xhci_ep_ctx *ep_ctx[USB_MAX_ENDPOINT_CONTEXTS];
    u8 cur_ep;
    u8 ep_index;
    u8 dir;
    u8 ep_type;
    u32 max_esit_payload;
    u8 interval;
    u8 mult;
    u8 max_burst;
    u32 avg_trb_len;
    u8 err_count = 0;
    struct usb_interface_altsetting *active_alt = ifdesc->active_altsetting;
    if (!active_alt)
    {
        Kprintf("xhci_init_ep_contexts_if: no active altsetting for iface %lu\n",
                (ULONG)ifdesc->interface_number);
        return ERR_BAD_PARAMETERS;
    }

    u8 num_of_ep = active_alt->no_of_ep;

    for (cur_ep = 0; cur_ep < num_of_ep; cur_ep++)
    {
        struct usb_endpoint_descriptor *endpt_desc = NULL;
        struct usb_ss_ep_comp_descriptor *ss_ep_comp_desc = NULL;

        endpt_desc = &active_alt->ep_desc[cur_ep];
        ss_ep_comp_desc = &active_alt->ss_ep_comp_desc[cur_ep];

        /*
         * Get values to fill the endpoint context, mostly from ep
         * descriptor. The average TRB buffer lengt for bulk endpoints
         * is unclear as we have no clue on scatter gather list entry
         * size. For Isoc and Int, set it to max available.
         * See xHCI 1.1 spec 4.14.1.1 for details.
         */
        max_esit_payload = xhci_get_max_esit_payload(udev, endpt_desc, ss_ep_comp_desc);
        interval = xhci_get_endpoint_interval(udev, endpt_desc);
        mult = xhci_get_endpoint_mult(udev, endpt_desc, ss_ep_comp_desc);
        max_burst = xhci_get_endpoint_max_burst(udev, endpt_desc, ss_ep_comp_desc);

        /* VL805 corrupts SS bulk OUT bursts for mass-storage devices behind a
         * hub (Linux XHCI_VLI_SS_BULK_OUT_BUG, xhci-mem.c). */
        if ((ctrl->quirks & XHCI_QUIRK_SS_BULK_OUT) && max_burst != 0 &&
            udev->speed >= USB_SPEED_SUPER && udev->route != 0 &&
            usb_endpoint_xfer_bulk(endpt_desc) && usb_endpoint_dir_out(endpt_desc) &&
            ifdesc->altsetting[0].desc.bInterfaceClass == USB_CLASS_MASS_STORAGE)
        {
            Kprintf("VL805 quirk: max_burst %lu -> 0 for addr %lu ep 0x%02lx (SS bulk OUT, UMS behind hub)\n",
                    (ULONG)max_burst, (ULONG)udev->virtual_address,
                    (ULONG)endpt_desc->bEndpointAddress);
            max_burst = 0;
        }

        avg_trb_len = max_esit_payload;

        ep_index = xhci_get_ep_index(endpt_desc);
        ep_ctx[ep_index] = xhci_get_ep_ctx(ctrl, udev->in_ctx, ep_index);

        u16 max_packet_size = usb_endpoint_maxp(endpt_desc);
        /* Allocate the ep rings */
        BOOL result = xhci_ep_create_context(udev, ep_index, max_packet_size, max_burst);
        if (!result)
            return ERR_ALLOC_ERROR;

        /*NOTE: ep_desc[0] actually represents EP1 and so on */
        dir = (((endpt_desc->bEndpointAddress) & (0x80)) >> 7);
        ep_type = ((endpt_desc->bmAttributes & 0x3U) | ((u32)dir << 2u)) & 0xffU;

        ep_ctx[ep_index]->ep_info = le32(EP_MAX_ESIT_PAYLOAD_HI(max_esit_payload) | EP_INTERVAL(interval) | EP_MULT(mult));

        ep_ctx[ep_index]->ep_info2 = le32(EP_TYPE(ep_type));
        ep_ctx[ep_index]->ep_info2 |= le32(MAX_PACKET(max_packet_size));

        /* Allow 3 retries for everything but isoc, set CErr = 3 */
        if (!usb_endpoint_xfer_isoc(endpt_desc))
            err_count = 3;
        ep_ctx[ep_index]->ep_info2 |= le32(MAX_BURST(max_burst) | ERROR_COUNT(err_count));

        struct ep_context *ep_context = xhci_ep_get_context_for_index(udev, ep_index);
        struct xhci_ring *ring = xhci_ep_get_ring(ep_context);
        ep_ctx[ep_index]->deq = le64(xhci_ring_get_new_dequeue_ptr(udev->controller, ring));

        xhci_ep_set_rt_interval(ep_context, interval);

        /*
         * xHCI spec 6.2.3:
         * 'Average TRB Length' should be 8 for control endpoints.
         */
        if (usb_endpoint_xfer_control(endpt_desc))
            avg_trb_len = 8;
        ep_ctx[ep_index]->tx_info = le32(EP_MAX_ESIT_PAYLOAD_LO(max_esit_payload) | EP_AVG_TRB_LENGTH(avg_trb_len));

        KprintfT("EP%lu %s: type=%lu maxp=%lu maxesit=%lu "
                 "interval=%lu mult=%lu maxburst=%lu\n",
                 (ULONG)usb_endpoint_num(endpt_desc),
                 dir ? "IN" : "OUT",
                 (ULONG)ep_type,
                 (ULONG)usb_endpoint_maxp(endpt_desc),
                 (ULONG)max_esit_payload,
                 (ULONG)interval,
                 (ULONG)(mult + 1),
                 (ULONG)(max_burst + 1));
    }

    return ERR_NO_ERROR;
}

static void xhci_update_slot_last_ctx(struct xhci_ctrl *ctrl,
                                      struct usb_device *udev,
                                      u32 max_ep_flag)
{
    if (!ctrl || !udev)
        return;

    struct xhci_slot_ctx *slot_ctx = xhci_get_slot_ctx(ctrl, udev->in_ctx);
    if (!slot_ctx)
        return;

    u32 dev_info = le32(slot_ctx->dev_info);
    dev_info &= ~LAST_CTX_MASK;
    dev_info |= LAST_CTX(max_ep_flag + 1);
    slot_ctx->dev_info = le32(dev_info);
}

/* Current hardware endpoint state (EP_STATE_*) from the output endpoint context. */
/* Reads the live hardware EP State (EP_STATE_*) from the HC's device context.
 * Distinct from xhci_ep_get_state(), which returns the driver's software
 * ep_state bookkeeping. */
u32 xhci_read_hw_ep_state(struct usb_device *udev, u8 ep_index)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ep_ctx *ep_ctx = xhci_get_ep_ctx(udev->controller, udev->out_ctx, ep_index);
    xhci_inval_cache(ep_ctx, sizeof(*ep_ctx));
    return le32(ep_ctx->ep_info) & EP_STATE_MASK;
}

/* Writes the current udev->max_exit_latency_us into MAX_EXIT in the input slot context. */
void xhci_update_mel_in_input_ctx(struct usb_device *udev)
{
    u32 mel = udev->max_exit_latency_us > 0xffffU ? 0xffffU : udev->max_exit_latency_us;
    struct xhci_slot_ctx *slot = xhci_get_slot_ctx(udev->controller, udev->in_ctx);
    u32 d2 = le32(slot->dev_info2);
    d2 = (d2 & ~MAX_EXIT) | mel;
    slot->dev_info2 = le32(d2);
}

/* Compute the device's MEL and, when non-zero, write it into the input slot
 * context.  Shared by xhci_set_configuration() and xhci_set_interface(). */
static void xhci_compute_and_apply_mel(struct usb_device *udev)
{
    udev->max_exit_latency_us = xhci_calculate_mel(udev);
    if (udev->max_exit_latency_us > 0)
        xhci_update_mel_in_input_ctx(udev);
}

/*
 * Switching endpoints (SET_INTERFACE, SET_CONFIGURATION)
 *
 * The controller switches first: a Configure Endpoint command drops the
 * endpoints of the settings the device leaves and adds those of the new ones,
 * and the request goes to the device once the command has completed.  For an
 * interface, the endpoints of its setting change; for a configuration, every
 * endpoint of the device goes and those of the configuration's default
 * settings come (none for configuration 0).  udev->ep_switch follows the
 * request until the device has answered it:
 *
 * CONFIGURING: the command is in flight.  The device's settings are the new
 *   ones already, and the old ones are kept in ep_switch.prev.  The device
 *   keeps the contexts of the endpoints dropped, stopped
 *   (xhci_ep_request_drop()), and those made for the new ones wait in
 *   ep_switch.aside.  If the command succeeds, the new ones take their places
 *   and the old are freed; if it fails, the new are freed, the old settings
 *   come back and the old endpoints go on (xhci_ep_drop_failed()).
 * SENT: the device has the request.  If it rejects it (a STALL, a timeout, an
 *   abort), the controller switches back to the settings the device kept
 *   (REVERTING), and the request is answered with the device's error once that
 *   command has completed.  If the switch back fails too, the controller keeps
 *   the new settings.
 *
 * Link power management depends on the device's periodic endpoints (USB 3.2
 * 9.4.9), so it is off from the command (xhci_lpm_off()) to the end of the
 * switch, which sets it up for the settings then in effect (xhci_lpm_enable()).
 *
 * One switch at a time per device, and none during an LPM enable, whose
 * Evaluate Context shares udev->in_ctx: a second request waits on EP0's queue
 * (xhci_udev_switch_waits()) until EP0 restarts it.
 */

/**
 * xhci_present_ep_mask() - The endpoints the device has contexts for.
 * @udev: the device
 *
 * Return: EP_FLAG() of each endpoint but EP0 with a context.
 */
static u32 xhci_present_ep_mask(struct usb_device *udev)
{
    u32 mask = 0;
    for (u8 i = 1; i < USB_MAX_ENDPOINT_CONTEXTS; ++i)
    {
        if (udev->ep_context[i])
            mask |= EP_FLAG(i);
    }
    return mask;
}

/**
 * xhci_settings_save() - Note the device's settings.
 * @udev: the device
 * @settings: filled in
 */
static void xhci_settings_save(const struct usb_device *udev, struct usb_settings *settings)
{
    struct usb_config *cfg = udev->active_config;

    settings->config = cfg;
    for (u8 i = 0; cfg && i < cfg->no_of_if; ++i)
        settings->alt[i] = cfg->if_desc[i].active_altsetting;
}

/**
 * xhci_settings_load() - Put the device at settings noted before.
 * @udev: the device
 * @settings: from xhci_settings_save()
 */
static void xhci_settings_load(struct usb_device *udev, const struct usb_settings *settings)
{
    struct usb_config *cfg = settings->config;

    udev->active_config = cfg;
    for (u8 i = 0; cfg && i < cfg->no_of_if; ++i)
        cfg->if_desc[i].active_altsetting = settings->alt[i];
}

/**
 * xhci_ep_switch_exchange() - Swap the device's settings with those before
 * the switch.
 * @udev: the device
 *
 * For a switch back: the settings the device kept are the current ones again,
 * and those it rejected are kept, for the controller keeps them if the switch
 * back fails.
 */
static void xhci_ep_switch_exchange(struct usb_device *udev)
{
    struct ep_switch *sw = &udev->ep_switch;
    struct usb_settings rejected;

    xhci_settings_save(udev, &rejected);
    xhci_settings_load(udev, &sw->prev);
    sw->prev = rejected;
}

/**
 * xhci_ep_switch_drop_mask() - The endpoints a switch takes away.
 * @udev: the device, at the settings it leaves
 * @iface: the interface switched, or NULL for the configuration
 *
 * Return: EP_FLAG() of each endpoint of @iface's setting, or of each endpoint
 * the device has.
 */
static u32 xhci_ep_switch_drop_mask(struct usb_device *udev, struct usb_interface *iface)
{
    if (iface)
        return xhci_collect_ep_mask(iface->active_altsetting, NULL);
    return xhci_present_ep_mask(udev);
}

/**
 * xhci_ep_switch_exchange_contexts() - Exchange the device's endpoint contexts
 * with those set aside.
 * @udev: the device
 *
 * Of the endpoints in udev->ep_switch.ep_mask.  The first exchange of a switch
 * empties the device's places for the new contexts, the second puts the old
 * ones back until the controller has decided, and a third installs the new
 * ones it has taken.
 */
static void xhci_ep_switch_exchange_contexts(struct usb_device *udev)
{
    struct ep_switch *sw = &udev->ep_switch;

    for (u8 i = 1; i < USB_MAX_ENDPOINT_CONTEXTS; ++i)
    {
        if (!(sw->ep_mask & EP_FLAG(i)))
            continue;

        struct ep_context *aside = sw->aside[i];
        sw->aside[i] = udev->ep_context[i];
        udev->ep_context[i] = aside;
    }
}

/**
 * xhci_ep_switch_release() - Free the contexts set aside.
 * @udev: the device; the controller uses none of them
 *
 * A request still on one of them is answered with IOERR_ABORTED.
 */
static void xhci_ep_switch_release(struct usb_device *udev)
{
    struct ep_switch *sw = &udev->ep_switch;

    for (u8 i = 1; i < USB_MAX_ENDPOINT_CONTEXTS; ++i)
    {
        struct ep_context *ep_ctx = sw->aside[i];
        sw->aside[i] = NULL;
        if (ep_ctx)
            xhci_ep_free_context(ep_ctx, IOERR_ABORTED);
    }
    sw->ep_mask = 0;
}

/**
 * xhci_ep_switch_restore() - Undo the switch on the driver's side.
 * @udev: the device; the controller kept the endpoints it had, and so did the
 *        device
 *
 * Frees the contexts made for the switch, puts back the settings before it,
 * and lets the endpoints that were to be dropped go on.
 */
static void xhci_ep_switch_restore(struct usb_device *udev)
{
    xhci_ep_switch_release(udev);
    xhci_settings_load(udev, &udev->ep_switch.prev);

    for (u8 i = 1; i < USB_MAX_ENDPOINT_CONTEXTS; ++i)
    {
        if (udev->ep_context[i])
            xhci_ep_drop_failed(udev->ep_context[i]);
    }
}

/**
 * xhci_ep_switch_end() - End the switch.
 * @udev: the device
 *
 * Link power management is set up again for the settings now in effect (not on
 * a device that went away, whose link is given up already), and a
 * SET_INTERFACE or SET_CONFIGURATION waiting on an idle EP0 goes next.
 */
static void xhci_ep_switch_end(struct usb_device *udev)
{
    udev->ep_switch.phase = EP_SWITCH_NONE;
    udev->ep_switch.req = NULL;

    if (udev->active_config && !xhci_udev_going_away(udev))
        xhci_lpm_enable(udev);
    xhci_udev_restart_ep0(udev);
}

/**
 * xhci_ep_switch_init_contexts() - Make the contexts of the endpoints a switch
 * adds.
 * @udev: the device, at its new settings
 * @iface: the interface switched, or NULL for each interface of the
 *         configuration
 *
 * Return: ERR_NO_ERROR, or the first error of xhci_init_ep_contexts_if().
 */
static s8 xhci_ep_switch_init_contexts(struct usb_device *udev, struct usb_interface *iface)
{
    if (iface)
        return xhci_init_ep_contexts_if(udev, iface);

    struct usb_config *cfg = udev->active_config;
    for (u8 i = 0; cfg && i < cfg->no_of_if; ++i)
    {
        s8 err = xhci_init_ep_contexts_if(udev, &cfg->if_desc[i]);
        if (err != ERR_NO_ERROR)
            return err;
    }
    return ERR_NO_ERROR;
}

/**
 * xhci_ep_switch_start() - Switch the controller to the device's settings.
 * @udev: the device; its settings are the new ones, udev->ep_switch.prev the
 *        old
 * @iface: the interface switched, or NULL for the configuration
 * @drop_mask: the endpoints the old settings had (xhci_ep_switch_drop_mask())
 * @req: the request the Configure Endpoint command carries
 * @phase: EP_SWITCH_CONFIGURING, or EP_SWITCH_REVERTING with
 *         udev->ep_switch.revert_err set
 *
 * Return: ERR_NO_ERROR when @req is the switch's; a command that cannot be
 * queued has answered it already (xhci_ep_switch_answer()).  Otherwise the new
 * endpoint contexts could not be made (logged): the settings are the old ones
 * again, and nothing changed.
 */
static s8 xhci_ep_switch_start(struct usb_device *udev, struct usb_interface *iface, u32 drop_mask,
                               struct USBIORequest *req, enum ep_switch_phase phase)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;
    struct ep_switch *sw = &udev->ep_switch;
    struct usb_config *cfg = udev->active_config;
    u32 add_mask = iface ? xhci_collect_ep_mask(iface->active_altsetting, NULL)
                         : xhci_collect_config_masks(cfg, NULL);

    sw->req = req;
    sw->iface = iface;
    /* adding an endpoint the controller has enabled, without dropping it, is
     * undefined (xHCI 4.6.6): one in both masks is dropped and added */
    sw->ep_mask = drop_mask | add_mask;
    xhci_ep_switch_exchange_contexts(udev);

    xhci_inval_cache(udev->out_ctx->bytes, udev->out_ctx->size);
    xhci_slot_copy(ctrl, udev->in_ctx, udev->out_ctx);
    xhci_compute_and_apply_mel(udev);
    /* a hub selects its multiple TTs by its setting: refresh the hub fields */
    xhci_update_hub_tt(udev, udev->in_ctx);
    xhci_endpoint_copy(ctrl, udev->in_ctx, udev->out_ctx, 0);

    s8 err = xhci_ep_switch_init_contexts(udev, iface);
    xhci_ep_switch_exchange_contexts(udev);
    if (err != ERR_NO_ERROR)
    {
        Kprintf("addr %lu: no endpoint contexts for the switch (err=%ld)\n",
                (ULONG)udev->virtual_address, (LONG)err);
        xhci_ep_switch_restore(udev);
        sw->req = NULL;
        return err;
    }

    struct xhci_input_control_ctx *ctrl_ctx = xhci_get_input_control_ctx(udev->in_ctx);
    ctrl_ctx->add_flags = le32(SLOT_FLAG | add_mask);
    ctrl_ctx->drop_flags = le32(drop_mask);
    xhci_update_slot_last_ctx(ctrl, udev, compute_max_ep_flag(cfg));

    KprintfT("addr %lu iface %ld: drop=0x%lx add=0x%lx\n",
             (ULONG)udev->virtual_address, iface ? (LONG)iface->interface_number : -1L,
             (ULONG)drop_mask, (ULONG)add_mask);

    if (phase == EP_SWITCH_CONFIGURING)
        xhci_lpm_off(udev);
    sw->phase = phase;

    /* the endpoints dropped are stopped first, by commands right ahead of
     * the one that drops them */
    for (u8 i = 1; i < USB_MAX_ENDPOINT_CONTEXTS; ++i)
    {
        if ((drop_mask & EP_FLAG(i)) && udev->ep_context[i])
            xhci_ep_request_drop(udev->ep_context[i]);
    }
    xhci_configure_endpoints(udev, FALSE, req);
    return ERR_NO_ERROR;
}

/**
 * xhci_ep_switch_back() - Switch the controller back to the settings the
 * device kept.
 * @udev: the device; it rejected the switch's request
 * @io: that request; it rides the Configure Endpoint command
 * @err: the device's answer, given once the controller is back
 *
 * Return: TRUE when the command carries @io.  FALSE when it could not be
 * issued (logged): the controller keeps the rejected settings.
 */
static BOOL xhci_ep_switch_back(struct usb_device *udev, struct USBIORequest *io, s8 err)
{
    struct ep_switch *sw = &udev->ep_switch;
    u32 drop_mask = xhci_ep_switch_drop_mask(udev, sw->iface);

    sw->revert_err = err;
    xhci_ep_switch_exchange(udev);
    if (xhci_ep_switch_start(udev, sw->iface, drop_mask, io, EP_SWITCH_REVERTING) == ERR_NO_ERROR)
        return TRUE;

    Kprintf("addr %lu: %s failed (%ld); the controller keeps the new endpoints\n",
            (ULONG)udev->virtual_address, sw->iface ? "SET_INTERFACE" : "SET_CONFIGURATION", (LONG)err);
    return FALSE;
}

/**
 * xhci_ep_toggle_reset() - Start an endpoint's data toggle or sequence number anew on the controller.
 * @udev: the device; nothing else is using udev->in_ctx
 * @ep_index: the endpoint, with nothing on its ring
 * @req: the clear-halt the device has carried out; it is answered when the command has ended
 *
 * Reset Endpoint does it for a halted endpoint only (xHCI 4.6.8).  For any other
 * a Configure Endpoint drops it and adds it again as it was (xHCI 4.6.6).  That
 * runs as an endpoint switch does, so that neither starts during the other.
 */
void xhci_ep_toggle_reset(struct usb_device *udev, u8 ep_index, struct USBIORequest *req)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;

    KprintfT("addr %lu EP %lu: starting the data toggle anew\n", (ULONG)udev->virtual_address, (ULONG)ep_index);
    udev->ep_switch.phase = EP_SWITCH_TOGGLE;
    udev->ep_switch.req = req;

    xhci_inval_cache(udev->out_ctx->bytes, udev->out_ctx->size);
    xhci_slot_copy(ctrl, udev->in_ctx, udev->out_ctx);
    xhci_update_hub_tt(udev, udev->in_ctx);
    xhci_endpoint_copy(ctrl, udev->in_ctx, udev->out_ctx, ep_index);

    struct xhci_ring *ring = xhci_ep_get_ring(xhci_ep_get_context_for_index(udev, ep_index));
    xhci_get_ep_ctx(ctrl, udev->in_ctx, ep_index)->deq = le64(xhci_ring_get_new_dequeue_ptr(ctrl, ring));

    struct xhci_input_control_ctx *ctrl_ctx = xhci_get_input_control_ctx(udev->in_ctx);
    ctrl_ctx->add_flags = le32(SLOT_FLAG | EP_FLAG(ep_index));
    ctrl_ctx->drop_flags = le32(EP_FLAG(ep_index));

    xhci_configure_endpoints(udev, FALSE, req);
}

/**
 * xhci_ep_switch_configured() - A Configure Endpoint carrying @req succeeded.
 * @udev: the device
 * @req: the request the command carries
 *
 * Return: TRUE when @req goes on to the device.  FALSE when it has been
 * answered: the command switched the controller back after the device
 * rejected the request, or followed a clear-halt the device has carried out.
 */
BOOL xhci_ep_switch_configured(struct usb_device *udev, struct USBIORequest *req)
{
    struct ep_switch *sw = &udev->ep_switch;
    if (sw->req != req)
        return TRUE;

    if (sw->phase == EP_SWITCH_TOGGLE)
    {
        xhci_udev_io_reply_data(udev, req, ERR_NO_ERROR, 0); /* ends it: xhci_ep_switch_answer() */
        return FALSE;
    }

    xhci_ep_switch_exchange_contexts(udev);
    xhci_ep_switch_release(udev);
    if (sw->phase == EP_SWITCH_CONFIGURING)
    {
        sw->phase = EP_SWITCH_SENT;
        return TRUE;
    }

    /* REVERTING: the controller is back at the settings the device kept */
    s8 err = sw->revert_err;
    xhci_ep_switch_end(udev);
    xhci_udev_io_reply_failed(udev->controller, req, err);
    return FALSE;
}

/**
 * xhci_ep_switch_answer() - A request is about to be answered.
 * @udev: its device
 * @io: the request
 * @err: the answer; when a switch back failed, it becomes the device's
 *
 * A switch ends with its request's answer.  If the device rejected the
 * request, the controller switches back first.
 *
 * Return: TRUE when the answer waits: @io now rides the Configure Endpoint that
 * switches the controller back (xhci_ep_switch_configured() answers it).
 */
BOOL xhci_ep_switch_answer(struct usb_device *udev, struct USBIORequest *io, s8 *err)
{
    struct ep_switch *sw = &udev->ep_switch;
    if (sw->req != io)
        return FALSE;

    switch (sw->phase)
    {
    case EP_SWITCH_TOGGLE:
        if (*err != ERR_NO_ERROR)
            Kprintf("addr %lu: the controller did not follow a clear-halt (%ld)\n",
                    (ULONG)udev->virtual_address, (LONG)*err);
        sw->phase = EP_SWITCH_NONE;
        sw->req = NULL;
        xhci_udev_restart_ep0(udev);
        return FALSE;

    case EP_SWITCH_SENT:
        if (*err != ERR_NO_ERROR && xhci_ep_switch_back(udev, io, *err))
            return TRUE;
        break;

    case EP_SWITCH_REVERTING:
        /* the switch back failed: the controller keeps the rejected settings */
        Kprintf("addr %lu: %s failed (%ld), and the controller could not switch back\n",
                (ULONG)udev->virtual_address, sw->iface ? "SET_INTERFACE" : "SET_CONFIGURATION",
                (LONG)sw->revert_err);
        *err = sw->revert_err;
        xhci_ep_switch_restore(udev);
        break;

    default:
        /* CONFIGURING: the command failed, and the controller kept the
         * endpoints it had */
        xhci_ep_switch_restore(udev);
        break;
    }

    xhci_ep_switch_end(udev);
    return FALSE;
}

/**
 * xhci_ep_switch_forget() - Drop the switch of a device that goes away.
 * @udev: the device
 *
 * Frees the contexts made for the switch and forgets it, so that answering its
 * request switches nothing back.
 */
void xhci_ep_switch_forget(struct usb_device *udev)
{
    xhci_ep_switch_release(udev);
    udev->ep_switch.phase = EP_SWITCH_NONE;
    udev->ep_switch.req = NULL;
}

/**
 * xhci_set_configuration() - Switch the device's endpoints on the controller.
 * @udev: the device; no other switch is in flight on it
 * @config_value: bConfigurationValue; 0 deconfigures the device
 * @req: the SET_CONFIGURATION request; it goes to the device once the
 *       Configure Endpoint command has completed (handle_config_ep())
 *
 * The command drops every endpoint the device has and adds those of the
 * configuration, each interface at its default setting (USB 2.0 9.1.1.5,
 * 9.2.3).  Configuration 0 adds none, and the controller takes the slot back
 * to the Addressed state (xHCI 4.6.6).
 *
 * Return: ERR_NO_ERROR when a Configure Endpoint command now carries @req.
 * Otherwise nothing changed (logged), and @req is the caller's to answer.
 */
s8 xhci_set_configuration(struct usb_device *udev, u8 config_value, struct USBIORequest *req)
{
    struct usb_config *cfg = NULL;
    if (config_value != 0)
    {
        cfg = xhci_find_config(udev, (int)config_value);
        if (!cfg)
        {
            Kprintf("addr %lu: no configuration %lu\n",
                    (ULONG)udev->virtual_address, (ULONG)config_value);
            return ERR_BAD_PARAMETERS;
        }
    }

    u32 drop_mask = xhci_ep_switch_drop_mask(udev, NULL);
    xhci_settings_save(udev, &udev->ep_switch.prev);
    udev->active_config = cfg;
    for (u8 i = 0; cfg && i < cfg->no_of_if; ++i)
        cfg->if_desc[i].active_altsetting = xhci_default_altsetting(&cfg->if_desc[i]);

#ifdef TRACE
    xhci_dump_config("[xhci] xhci_set_configuration:", cfg, udev->virtual_address);
#endif

    return xhci_ep_switch_start(udev, NULL, drop_mask, req, EP_SWITCH_CONFIGURING);
}

/**
 * xhci_set_interface() - Switch an interface's endpoints on the controller.
 * @udev: the device; no other switch is in flight on it
 * @iface_number: bInterfaceNumber
 * @alt_setting: bAlternateSetting
 * @req: the SET_INTERFACE request; it goes to the device once the Configure
 *       Endpoint command has completed (handle_config_ep())
 *
 * Return: TRUE when a Configure Endpoint command now carries @req.  FALSE when
 * the controller has nothing to change (the interface is already at that
 * setting) or the switch failed (logged): @req is the caller's to send.
 */
BOOL xhci_set_interface(struct usb_device *udev, u8 iface_number, u8 alt_setting, struct USBIORequest *req)
{
    if (!udev || !udev->controller)
    {
        Kprintf("xhci_set_interface: invalid usb_device pointer\n");
        return FALSE;
    }

    struct usb_config *cfg = udev->active_config;
    if (!cfg)
    {
        Kprintf("xhci_set_interface: no active config for addr %lu\n", (ULONG)udev->virtual_address);
        return FALSE;
    }

    struct usb_interface *iface = xhci_find_interface(cfg, iface_number);
    if (!iface)
    {
        Kprintf("xhci_set_interface: interface %lu not found in config %lu\n",
                (ULONG)iface_number, (ULONG)cfg->desc.bConfigurationValue);
        return FALSE;
    }

    struct usb_interface_altsetting *current_alt = iface->active_altsetting;

    if (current_alt && current_alt->desc.bAlternateSetting == alt_setting)
    {
        KprintfT("xhci_set_interface: iface %lu already at alt %lu\n",
                 (ULONG)iface_number, (ULONG)alt_setting);
        return FALSE;
    }

    struct usb_interface_altsetting *new_alt = xhci_find_altsetting(iface, alt_setting);
    if (!new_alt)
    {
        Kprintf("xhci_set_interface: alt %lu missing for iface %lu\n",
                (ULONG)alt_setting, (ULONG)iface_number);
        return FALSE;
    }

    u32 drop_mask = xhci_ep_switch_drop_mask(udev, iface);
    xhci_settings_save(udev, &udev->ep_switch.prev);
    iface->active_altsetting = new_alt;
    return xhci_ep_switch_start(udev, iface, drop_mask, req, EP_SWITCH_CONFIGURING) == ERR_NO_ERROR;
}

#ifdef DEBUG /* name helpers below are used only by the context dumps */

static const char *slot_state_name(u32 state)
{
    switch (state)
    {
    case SLOT_STATE_DISABLED:
        return "disabled";
    case SLOT_STATE_DEFAULT:
        return "default";
    case SLOT_STATE_ADDRESSED:
        return "addressed";
    case SLOT_STATE_CONFIGURED:
        return "configured";
    default:
        return "reserved";
    }
}

static const char *slot_speed_name(u32 dev_info)
{
    switch (dev_info & DEV_SPEED)
    {
    case SLOT_SPEED_LS:
        return "low";
    case SLOT_SPEED_FS:
        return "full";
    case SLOT_SPEED_HS:
        return "high";
    case SLOT_SPEED_SS:
        return "super";
    default:
        return "reserved";
    }
}

static const char *ep_state_name(u32 state)
{
    switch (state & EP_STATE_MASK)
    {
    case EP_STATE_DISABLED:
        return "disabled";
    case EP_STATE_RUNNING:
        return "running";
    case EP_STATE_HALTED:
        return "halted";
    case EP_STATE_STOPPED:
        return "stopped";
    case EP_STATE_ERROR:
        return "error";
    default:
        return "reserved";
    }
}

static const char *ep_type_name(u32 type)
{
    switch (type & 0x7)
    {
    case ISOC_OUT_EP:
        return "isoc-out";
    case BULK_OUT_EP:
        return "bulk-out";
    case INT_OUT_EP:
        return "int-out";
    case CTRL_EP:
        return "control";
    case ISOC_IN_EP:
        return "isoc-in";
    case BULK_IN_EP:
        return "bulk-in";
    case INT_IN_EP:
        return "int-in";
    default:
        return "reserved";
    }
}

void xhci_dump_slot_ctx(const char *tag, struct usb_device *udev, BOOL in_ctx)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_container_ctx *ctx = in_ctx ? udev->in_ctx : udev->out_ctx;
    struct xhci_slot_ctx *slot_ctx = xhci_get_slot_ctx(udev->controller, ctx);
    xhci_inval_cache(slot_ctx, sizeof(struct xhci_slot_ctx));
    const char *pfx = tag ? tag : "";

    if (!slot_ctx)
    {
        Kprintf("%s Slot context: (null)\n", pfx);
        return;
    }

    u32 dev_info = le32(slot_ctx->dev_info);
    u32 dev_info2 = le32(slot_ctx->dev_info2);
    u32 tt_info = le32(slot_ctx->tt_info);
    u32 dev_state = le32(slot_ctx->dev_state);

    u32 route = dev_info & ROUTE_STRING_MASK;
    u32 last_ctx = (dev_info & LAST_CTX_MASK) >> 27;
    s32 last_ep = (last_ctx == 0) ? -1 : ((s32)last_ctx - 1);

    u32 max_exit_latency = dev_info2 & MAX_EXIT;
    u32 root_port = DEVINFO_TO_ROOT_HUB_PORT(dev_info2);
    u32 max_ports = (dev_info2 >> 24) & 0xff;

    u32 tt_slot = tt_info & 0xff;
    u32 tt_port = (tt_info >> 8) & 0xff;
    u32 tt_think_code = (tt_info >> 16) & 0x3;
    u32 tt_think_bits = (tt_think_code + 1) * 8;

    u32 address = dev_state & DEV_ADDR_MASK;
    u32 slot_state = GET_SLOT_STATE(dev_state);
    Kprintf("%s Slot context %s @%lx\n", pfx, (in_ctx) ? "IN" : "OUT", (ULONG)slot_ctx);
    Kprintf("%s  dev_info=0x%08lx route=0x%05lx speed=%s hub=%ld mtt=%ld last_ctx=%lu (last_ep=%ld)\n",
            pfx,
            dev_info,
            route,
            slot_speed_name(dev_info),
            (LONG)((dev_info & DEV_HUB) != 0),
            (LONG)((dev_info & DEV_MTT) != 0),
            last_ctx,
            last_ep);
    Kprintf("%s  dev_info2=0x%08lx max_exit_latency=%lu root_port=%lu max_ports=%lu\n",
            pfx,
            dev_info2,
            max_exit_latency,
            root_port,
            max_ports);
    Kprintf("%s  tt_info=0x%08lx slot=%lu port=%lu think_time_code=%lu (%lu bit-times)\n",
            pfx,
            tt_info,
            tt_slot,
            tt_port,
            tt_think_code,
            tt_think_bits);
    Kprintf("%s  dev_state=0x%08lx xhci_address=%lu state=%s(%lu)\n",
            pfx,
            dev_state,
            address,
            slot_state_name(slot_state),
            slot_state);
}

#endif /* DEBUG (context-dump helpers + xhci_dump_slot_ctx) */

/* Issue an Evaluate Context carrying udev->max_exit_latency_us (mirror
 * xhci_change_max_exit_latency).  The xHC evaluates the slot's Max Exit
 * Latency only through Address Device / Evaluate Context (xHCI 6.2.2); the
 * value carried in a CONFIG_EP input context is ignored, and with an internal
 * MEL of 0 the controller will not take the link into U1/U2. */
void xhci_evaluate_mel(struct usb_device *udev)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ctrl *ctrl = udev->controller;

    struct xhci_input_control_ctx *ctrl_ctx = xhci_get_input_control_ctx(udev->in_ctx);
    ctrl_ctx->add_flags = le32(SLOT_FLAG);
    ctrl_ctx->drop_flags = 0;

    xhci_inval_cache(udev->out_ctx->bytes, udev->out_ctx->size);
    xhci_slot_copy(ctrl, udev->in_ctx, udev->out_ctx);
    xhci_update_mel_in_input_ctx(udev);

    KprintfT("Evaluate Context: MEL=%lu us for addr %lu (slot %lu)\n",
             (ULONG)udev->max_exit_latency_us, (ULONG)udev->virtual_address,
             (ULONG)udev->slot_id);
    xhci_configure_endpoints(udev, TRUE, NULL);
}

#ifdef DEBUG

void xhci_dump_ep_ctx(const char *tag, struct usb_device *udev, u8 ep_index)
{
    struct ExecBase *SysBase = udev->sysBase;
    struct xhci_ep_ctx *ep_ctx = xhci_get_ep_ctx(udev->controller, udev->out_ctx, ep_index);
    xhci_inval_cache(ep_ctx, sizeof(struct xhci_ep_ctx));
    const char *pfx = tag ? tag : "";

    if (!ep_ctx)
    {
        Kprintf("%s Endpoint context[%lu]: (null)\n", pfx, (ULONG)ep_index);
        return;
    }

    u32 ep_info = le32(ep_ctx->ep_info);
    u32 ep_info2 = le32(ep_ctx->ep_info2);
    bus_addr_t deq = le64(ep_ctx->deq);
    u32 tx_info = le32(ep_ctx->tx_info);

    u32 state = ep_info & EP_STATE_MASK;
    u32 mult = CTX_TO_EP_MULT(ep_info);
    u32 mult_count = mult + 1;
    u32 interval = CTX_TO_EP_INTERVAL(ep_info);
    u32 max_ps = (ep_info >> 10) & 0x1f;
    BOOL has_lsa = (ep_info & EP_HAS_LSA) != 0;

    u32 ep_type = CTX_TO_EP_TYPE(ep_info2);
    u32 error_count = (ep_info2 >> 1) & 0x3;
    u32 max_burst = CTX_TO_MAX_BURST(ep_info2);
    u32 max_packet = MAX_PACKET_DECODED(ep_info2);
    BOOL force_event = (ep_info2 & FORCE_EVENT) != 0;

    u32 esit_lo = (tx_info >> 16) & 0xffff;
    u32 esit_hi = (tx_info >> 24) & 0xff;
    u32 max_esit_payload = esit_lo | (esit_hi << 16);
    u32 avg_trb_len = EP_AVG_TRB_LENGTH(tx_info);

    u32 deq_low = (u32)(deq & 0xffffffffUL);
    u32 deq_high = (u32)((deq >> 32) & 0xffffffffUL);
    BOOL cycle_state = (deq & EP_CTX_CYCLE_MASK) != 0;

    Kprintf("%s Endpoint context[%lu] @%lx\n", pfx, ep_index, (ULONG)ep_ctx);
    Kprintf("%s  ep_info=0x%08lx state=%s(%lu) mult=%lu (%lu per uframe) interval=%lu streams=%lu lsa=%ld\n",
            pfx,
            ep_info,
            ep_state_name(state),
            state,
            mult,
            mult_count,
            interval,
            max_ps,
            has_lsa);
    Kprintf("%s  ep_info2=0x%08lx type=%s(%lu) max_packet=%lu max_burst=%lu error_count=%lu force_event=%ld\n",
            pfx,
            ep_info2,
            ep_type_name(ep_type),
            ep_type,
            max_packet,
            max_burst,
            error_count,
            force_event);
    if (deq_high)
        Kprintf("%s  deq=0x%08lx%08lx cycle=%ld\n",
                pfx,
                deq_high,
                deq_low,
                cycle_state);
    else
        Kprintf("%s  deq=0x%08lx cycle=%ld\n",
                pfx,
                deq_low,
                cycle_state);
    Kprintf("%s  tx_info=0x%08lx avg_trb_len=%lu max_esit_payload=%lu\n",
            pfx,
            tx_info,
            avg_trb_len,
            max_esit_payload);
}

#endif /* DEBUG (xhci_dump_ep_ctx) */
