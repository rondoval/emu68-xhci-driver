/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __XHCI_CONTEXT_H
#define __XHCI_CONTEXT_H

#include <types.h>
#include <bits.h>

/**
 * struct xhci_container_ctx
 * @type: Type of context.  Used to calculated offsets to contained contexts.
 * @size: Size of the context data
 * @bytes: The raw context data given to HW
 *
 * Represents either a Device or Input context.  Holds a pointer to the raw
 * memory used for the context (bytes).
 */
struct xhci_container_ctx
{
	u32 type;
#define XHCI_CTX_TYPE_DEVICE 0x1
#define XHCI_CTX_TYPE_INPUT 0x2

	u32 size;
	u8 *bytes;
};

/**
 * struct xhci_slot_ctx
 * @dev_info:	Route string, device speed, hub info, and last valid endpoint
 * @dev_info2:	Max exit latency for device number, root hub port number
 * @tt_info:	tt_info is used to construct split transaction tokens
 * @dev_state:	slot state and device address
 *
 * Slot Context - section 6.2.1.1.  This assumes the HC uses 32-byte context
 * structures.  If the HC uses 64-byte contexts, there is an additional 32 bytes
 * reserved at the end of the slot context for HC internal use.
 */
struct xhci_slot_ctx
{
	__le32 dev_info;
	__le32 dev_info2;
	__le32 tt_info;
	__le32 dev_state;
	/* offset 0x10 to 0x1f reserved for HC internal use */
	__le32 reserved[4];
};

/* dev_info bitmasks */
/* Route String - 0:19 */
#define ROUTE_STRING_MASK (0xfffffU)
/* Device speed - values defined by PORTSC Device Speed field - 20:23 */
#define DEV_SPEED (0xfU << 20)
/* bit 24 reserved */
/* Is this LS/FS device connected through a HS hub? - bit 25 */
#define DEV_MTT (0x1U << 25)
/* Set if the device is a hub - bit 26 */
#define DEV_HUB (0x1U << 26)
/* Index of the last valid endpoint context in this device context - 27:31 */
#define LAST_CTX_MASK (0x1fU << 27)
#define LAST_CTX(p) ((u32)(p) << 27)
#define LAST_CTX_TO_EP_NUM(p) (((p) >> 27) - 1)
#define SLOT_FLAG BIT(0)
#define EP0_FLAG BIT(1)
/* Add or drop flag of the endpoint context at @ep_index (its DCI is index + 1) */
#define EP_FLAG(ep_index) BIT((ep_index) + 1)

/* dev_info2 bitmasks */
/* Max Exit Latency (µs) - worst case time to wake up all links in dev path */
#define MAX_EXIT (0xffffU)
/* Root hub port number that is needed to access the USB device */
#define ROOT_HUB_PORT(p) (((u32)(p) & 0xffU) << 16)
#define ROOT_HUB_PORT_MASK (0xffU)
#define ROOT_HUB_PORT_SHIFT (16)
#define DEVINFO_TO_ROOT_HUB_PORT(p) (((p) >> 16) & 0xff)
/* Maximum number of ports under a hub device */
#define XHCI_MAX_PORTS(p) (((u32)(p) & 0xffU) << 24)

/* tt_info bitmasks */
/*
 * TT Hub Slot ID - for low or full speed devices attached to a high-speed hub
 * The Slot ID of the hub that isolates the high speed signaling from
 * this low or full-speed device.  '0' if attached to root hub port.
 */
#define TT_SLOT(p) (((u32)(p) & 0xffU) << 0)
/*
 * The number of the downstream facing port of the high-speed hub
 * '0' if the device is not low or full speed.
 */
#define TT_PORT(p) (((u32)(p) & 0xffU) << 8)
#define TT_THINK_TIME(p) (((u32)(p) & 0x3U) << 16)

/* dev_state bitmasks */
/* USB device address - assigned by the HC */
#define DEV_ADDR_MASK (0xffU)
/* bits 8:26 reserved */
/* Slot state */
#define SLOT_STATE (0x1fU << 27)
#define GET_SLOT_STATE(p) (((p) & (0x1fU << 27)) >> 27)

#define SLOT_STATE_DISABLED 0
#define SLOT_STATE_ENABLED SLOT_STATE_DISABLED
#define SLOT_STATE_DEFAULT 1
#define SLOT_STATE_ADDRESSED 2
#define SLOT_STATE_CONFIGURED 3

/**
 * struct xhci_ep_ctx
 * @ep_info:	endpoint state, streams, mult, and interval information.
 * @ep_info2:	information on endpoint type, max packet size, max burst size,
 *		error count, and whether the HC will force an event for all
 *		transactions.
 * @deq:	64-bit ring dequeue pointer address.  If the endpoint only
 *		defines one stream, this points to the endpoint transfer ring.
 *		Otherwise, it points to a stream context array, which has a
 *		ring pointer for each flow.
 * @tx_info:
 *		Average TRB lengths for the endpoint ring and
 *		max payload within an Endpoint Service Interval Time (ESIT).
 *
 * Endpoint Context - section 6.2.1.2.This assumes the HC uses 32-byte context
 * structures.If the HC uses 64-byte contexts, there is an additional 32 bytes
 * reserved at the end of the endpoint context for HC internal use.
 */
struct xhci_ep_ctx
{
	__le32 ep_info;
	__le32 ep_info2;
	__le64 deq;
	__le32 tx_info;
	/* offset 0x14 - 0x1f reserved for HC internal use */
	__le32 reserved[3];
};

/* ep_info bitmasks */
/*
 * Endpoint State - bits 0:2
 * 0 - disabled
 * 1 - running
 * 2 - halted due to halt condition - ok to manipulate endpoint ring
 * 3 - stopped
 * 4 - TRB error
 * 5-7 - reserved
 */
#define EP_STATE_MASK (0xf)
#define EP_STATE_DISABLED 0
#define EP_STATE_RUNNING 1
#define EP_STATE_HALTED 2
#define EP_STATE_STOPPED 3
#define EP_STATE_ERROR 4
/* Mult - Max number of burtst within an interval, in EP companion desc. */
#define EP_MULT(p) (((u32)(p) & 0x3U) << 8)
#define CTX_TO_EP_MULT(p) (((p) >> 8) & 0x3)
/* bits 10:14 are Max Primary Streams */
/* bit 15 is Linear Stream Array */
/* Interval - period between requests to an endpoint - 125u increments. */
#define EP_INTERVAL(p) (((u32)(p) & 0xffU) << 16)
#define EP_INTERVAL_TO_UFRAMES(p) (1 << (((p) >> 16) & 0xff))
#define CTX_TO_EP_INTERVAL(p) (((p) >> 16) & 0xff)
#define EP_MAXPSTREAMS_MASK (0x1fU << 10)
#define EP_MAXPSTREAMS(p) (((u32)(p) << 10) & EP_MAXPSTREAMS_MASK)
/* Endpoint is set up with a Linear Stream Array (vs. Secondary Stream Array) */
#define EP_HAS_LSA BIT(15)

/* ep_info2 bitmasks */
/*
 * Force Event - generate transfer events for all TRBs for this endpoint
 * This will tell the HC to ignore the IOC and ISP flags (for debugging only).
 */
#define FORCE_EVENT (0x1U)
#define ERROR_COUNT(p) (((u32)(p) & 0x3U) << 1)
#define CTX_TO_EP_TYPE(p) (((p) >> 3) & 0x7)
#define EP_TYPE(p) ((u32)(p) << 3)
#define ISOC_OUT_EP 1
#define BULK_OUT_EP 2
#define INT_OUT_EP 3
#define CTRL_EP 4
#define ISOC_IN_EP 5
#define BULK_IN_EP 6
#define INT_IN_EP 7
/* bit 6 reserved */
/* bit 7 is Host Initiate Disable - for disabling stream selection */
#define MAX_BURST(p) (((u32)(p) & 0xffU) << 8)
#define CTX_TO_MAX_BURST(p) (((p) >> 8) & 0xff)
#define MAX_PACKET(p) (((p) & 0xffff) << 16)
#define MAX_PACKET_MASK (0xffff)
#define MAX_PACKET_DECODED(p) (((p) >> 16) & 0xffff)

/* Get max packet size from ep desc. Bit 10..0 specify the max packet size.
 * USB2.0 spec 9.6.6.
 */
#define GET_MAX_PACKET(p) ((p) & 0x7ff)

/* tx_info bitmasks */
#define EP_AVG_TRB_LENGTH(p) ((p) & 0xffff)
#define EP_MAX_ESIT_PAYLOAD_LO(p) (((p) & 0xffff) << 16)
#define EP_MAX_ESIT_PAYLOAD_HI(p) ((((p) >> 16) & 0xff) << 24)
#define CTX_TO_MAX_ESIT_PAYLOAD(p) (((p) >> 16) & 0xffff)

/* deq bitmasks */
#define EP_CTX_CYCLE_MASK BIT(0)

/* reserved[0] bitmasks, MediaTek xHCI used */
#define EP_BPKTS(p) (((p) & 0x7f) << 0)
#define EP_BBM(p) (((p) & 0x1) << 11)

struct usb_device;

/**
 * struct xhci_input_control_context
 * Input control context; see section 6.2.5.
 *
 * @drop_context:	set the bit of the endpoint context you want to disable
 * @add_context:	set the bit of the endpoint context you want to enable
 */
struct xhci_input_control_ctx
{
	volatile __le32 drop_flags;
	volatile __le32 add_flags;
	__le32 rsvd2[6];
};

struct xhci_container_ctx *xhci_alloc_container_ctx(struct xhci_ctrl *ctrl, u32 type);
void xhci_free_container_ctx(struct xhci_ctrl *ctrl, struct xhci_container_ctx *ctx);

u32 xhci_get_hardware_address(struct usb_device *udev);
u32 xhci_get_hardware_slot_state(struct usb_device *udev);
u32 xhci_read_hw_ep_state(struct usb_device *udev, u8 ep_index);
bus_addr_t xhci_get_endpoint_deq_ptr(struct usb_device *udev, u8 ep_index);

struct usb_device *xhci_tt_hub(struct usb_device *udev, u8 *tt_port);
BOOL xhci_hub_multi_tt_enabled(struct usb_device *hub);
void xhci_setup_addressable_virt_dev(struct usb_device *udev);
void xhci_setup_default_virt_dev(struct usb_device *udev);

/* Walk the device tree to the root-hub port this device hangs off. */
u32 xhci_find_root_port(struct usb_device *udev);

void xhci_update_mel_in_input_ctx(struct usb_device *udev);
/* Build an input slot context and issue Evaluate Context to latch MAX_EXIT. */
void xhci_evaluate_mel(struct usb_device *udev);

void xhci_update_maxpacket(struct usb_device *udev, u16 max_packet_size);
void xhci_ep0_commit_max_packet(struct usb_device *udev);
s8 xhci_set_configuration(struct usb_device *udev, u8 config_value, struct USBIORequest *req);
BOOL xhci_set_interface(struct usb_device *udev, u8 iface_number, u8 alt_setting, struct USBIORequest *req);
/* The endpoint switch or toggle reset in flight (udev->ep_switch): its Configure
 * Endpoint succeeded, the request is being answered, the device goes away. */
void xhci_ep_toggle_reset(struct usb_device *udev, u8 ep_index, struct USBIORequest *req);
BOOL xhci_ep_switch_configured(struct usb_device *udev, struct USBIORequest *req);
BOOL xhci_ep_switch_answer(struct usb_device *udev, struct USBIORequest *io, s8 *err);
void xhci_ep_switch_forget(struct usb_device *udev);

/* Context dumps are debug-only; compiled out (calls included) without DEBUG. */
#ifdef DEBUG
void xhci_dump_ep_ctx(const char *tag, struct usb_device *udev, u8 ep_index);
void xhci_dump_slot_ctx(const char *tag, struct usb_device *udev, BOOL in_ctx);
#else
#define xhci_dump_ep_ctx(tag, udev, ep_index) ((void)0)
#define xhci_dump_slot_ctx(tag, udev, in_ctx) ((void)0)
#endif

#endif /* __XHCI_CONTEXT_H */