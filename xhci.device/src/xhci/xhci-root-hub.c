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

/**
 * This file gives the xhci stack for usb3.0 looking into
 * xhci specification Rev1.0 (5/21/10).
 * The quirk devices support hasn't been given yet.
 */

#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/timer_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#include <proto/timer.h>
#endif

#include <stddef.h>

#include <devices/timer.h>
#include <exec/errors.h>

#include <debug.h>
#include <memory.h>
#include <xhci/ch9.h>
#include <xhci/usb_defs.h>
#include <xhci/xhci.h>
#include <xhci/xhci-root-hub.h>
#include <xhci/xhci-udev.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci_root_hub] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci_root_hub] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

/* USB 2.0 7.1.7.7: resume signalling lasts at least TDRSMDN = 20 ms before
 * the port returns to U0. */
#define USB2_RESUME_SIGNAL_MS 20U
/* Time the port gets to reach U0 after it is directed there, before its
 * status is read again. */
#define USB2_RESUME_SETTLE_MS 3U

static const struct descriptor
{
	struct usb_hub_descriptor hub_30;
	struct usb_hub_descriptor hub_20;
	struct usb_device_descriptor device_30;
	struct usb_device_descriptor device_20;
	struct usb_config_descriptor config;
	struct usb_interface_descriptor interface;
	struct usb_endpoint_descriptor endpoint;
	struct usb_ss_ep_comp_descriptor ss_ep_comp;
	struct usb_bos_descriptor bos;
	struct usb_2_0_extension_capability_descriptor ext_cap;
	struct usb_ss_device_capability_descriptor ss_dev_cap;
	struct usb_container_id_capability_descriptor container_id_cap;
} __attribute__((packed)) prototype_descriptor = {
	.hub_30 = {
		.bLength = 12,
		.bDescriptorType = USB_DT_SS_HUB, /* hub descriptor */
		.bNbrPorts = 2,					  /* patched to real port count during init */
		.wHubCharacteristics = le16(HUB_CHAR_INDV_PORT_LPSM |
									HUB_CHAR_INDV_PORT_OCPM), /* per-port power + OC */
		.bPwrOn2PwrGood = 10,								  /* 20 ms between power on and usable */
		.bHubContrCurrent = 0,								  /* self-powered: no bus draw */
		.u.ss = {
			.bHubHdrDecLat = 0,	  /* no hub delay */
			.wHubDelay = le16(0), /* no hub delay */
			.DeviceRemovable = 0, /* every port takes removable devices */
		},
	},
	.hub_20 = {
		.bLength = 0,																	/* patched to the port count during init, with the port bitmaps */
		.bDescriptorType = USB_DT_HUB,													/* hub descriptor */
		.bNbrPorts = 2,																	/* patched to real port count during init */
		.wHubCharacteristics = le16(HUB_CHAR_INDV_PORT_LPSM | HUB_CHAR_INDV_PORT_OCPM), /* per-port power + OC */
		.bPwrOn2PwrGood = 10,															/* 20 ms between power on and usable */
		.bHubContrCurrent = 0,															/* self-powered: no bus draw */
	},
	.device_30 = {
		.bLength = sizeof(struct usb_device_descriptor), /* size of device descriptor */
		.bDescriptorType = USB_DT_DEVICE,				 /* device descriptor */
		.bcdUSB = le16(0x0310),							 /* advertise as USB 3.2 */
		.bDeviceClass = USB_CLASS_HUB,					 /* hub */
		.bDeviceSubClass = 0,							 /* no subclass */
		.bDeviceProtocol = USB_HUB_PR_SS,				 /* super-speed hub */
		.bMaxPacketSize0 = 9,							 /* control endpoint max packet */
		.idVendor = 0x0000,								 /* virtual root hub: leave VID zero */
		.idProduct = 0x0000,							 /* virtual root hub: leave PID zero */
		.bcdDevice = le16(0x0200),						 /* device revision */
		.iManufacturer = 1,								 /* string index */
		.iProduct = 2,									 /* string index */
		.iSerialNumber = 0,								 /* no serial */
		.bNumConfigurations = 1,						 /* single configuration */
	},
	.device_20 = {
		.bLength = sizeof(struct usb_device_descriptor), /* size of device descriptor */
		.bDescriptorType = USB_DT_DEVICE,				 /* device descriptor */
		.bcdUSB = le16(0x0200),							 /* advertise as USB 2.0 */
		.bDeviceClass = USB_CLASS_HUB,					 /* hub */
		.bDeviceSubClass = 0,
		.bDeviceProtocol = USB_HUB_PR_HS_SINGLE_TT, /* high-speed hub */
		.bMaxPacketSize0 = 64,						/* control endpoint max packet */
		.idVendor = 0x0000,							/* virtual root hub: leave VID zero */
		.idProduct = 0x0000,						/* virtual root hub: leave PID zero */
		.bcdDevice = le16(0x0200),					/* device revision */
		.iManufacturer = 1,							/* string index */
		.iProduct = 2,								/* string index */
		.iSerialNumber = 0,							/* no serial */
		.bNumConfigurations = 1,					/* single configuration */
	},
	.config = {
		.bLength = sizeof(struct usb_config_descriptor),																																		  /* size of configuration descriptor */
		.bDescriptorType = USB_DT_CONFIG,																																						  /* configuration descriptor */
		.wTotalLength = le16(sizeof(struct usb_config_descriptor) + sizeof(struct usb_interface_descriptor) + sizeof(struct usb_endpoint_descriptor) + sizeof(struct usb_ss_ep_comp_descriptor)), /* config + interface + endpoint + ss companion */
		.bNumInterfaces = 1,																																									  /* single interface */
		.bConfigurationValue = 1,																																								  /* configuration ID */
		.iConfiguration = 0,																																									  /* no string descriptor */
		.bmAttributes = USB_CONFIG_ATT_ONE | USB_CONFIG_ATT_SELFPOWER,																															  /* must-set + self-powered */
		.bMaxPower = 0,																																											  /* no bus power drawn */
	},
	.interface = {
		.bLength = sizeof(struct usb_interface_descriptor), /* size of interface descriptor */
		.bDescriptorType = USB_DT_INTERFACE,				/* interface descriptor */
		.bInterfaceNumber = 0,								/* interface index */
		.bAlternateSetting = 0,								/* only one setting */
		.bNumEndpoints = 1,									/* interrupt endpoint only */
		.bInterfaceClass = USB_CLASS_HUB,					/* hub functional interface */
		.bInterfaceSubClass = 0,							/* full/high-speed hub */
		.bInterfaceProtocol = 0,
		.iInterface = 0, /* no string */
	},
	.endpoint = {
		.bLength = sizeof(struct usb_endpoint_descriptor),						/* size of endpoint descriptor */
		.bDescriptorType = USB_DT_ENDPOINT,										/* endpoint descriptor */
		.bEndpointAddress = (USB_DIR_IN | 1),									/* INT IN endpoint 1 */
		.bmAttributes = USB_ENDPOINT_XFER_INT | USB_ENDPOINT_INTR_NOTIFICATION, /* interrupt */
		.wMaxPacketSize = le16(0),												/* patched during init: the change bitmap's length */
		.bInterval = 8,
	},
	.ss_ep_comp = {
		.bLength = sizeof(struct usb_ss_ep_comp_descriptor), /* size of SS endpoint companion descriptor */
		.bDescriptorType = USB_DT_SS_ENDPOINT_COMP,			 /* SS endpoint companion descriptor */
		.bMaxBurst = 0,										 /* no bursting */
		.bmAttributes = 0,									 /* no streams */
		.wBytesPerInterval = le16(0),						 /* patched during init: the change bitmap's length */
	},
	.bos = {
		.bLength = sizeof(struct usb_bos_descriptor),																																												   /* size of BOS descriptor */
		.bDescriptorType = USB_DT_BOS,																																																   /* BOS descriptor */
		.wTotalLength = le16(sizeof(struct usb_bos_descriptor) + sizeof(struct usb_2_0_extension_capability_descriptor) + sizeof(struct usb_ss_device_capability_descriptor) + sizeof(struct usb_container_id_capability_descriptor)), /* total length of all BOS descriptors */
		.bNumDeviceCaps = 3,																																																		   /* number of device capability descriptors */
	},
	.ext_cap = {
		.bLength = sizeof(struct usb_2_0_extension_capability_descriptor), /* size of USB 2.0 extension descriptor */
		.bDescriptorType = USB_DT_DEVICE_CAPABILITY,					   /* device capability descriptor */
		.bDevCapabilityType = USB_CAP_DESC_USB20_EXTENSION,				   /* USB 2.0 extension capability */
		.bmAttributes = le32(0),
	},
	.ss_dev_cap = {
		.bLength = sizeof(struct usb_ss_device_capability_descriptor), /* size of SuperSpeed USB device capability descriptor */
		.bDescriptorType = USB_DT_DEVICE_CAPABILITY,				   /* device capability descriptor */
		.bDevCapabilityType = USB_CAP_DESC_SS_USB_DEVICE,			   /* SuperSpeed USB device capability */
		.bmAttributes = 0,
		.wSpeedsSupported = le16(USB_SS_DEVICE_LOWSPEED_SUPPORT | USB_SS_DEVICE_FULLSPEED_SUPPORT | USB_SS_DEVICE_HIGHSPEED_SUPPORT | USB_SS_DEVICE_SUPERSPEED_SUPPORT), /* supports all speeds */
		.bFunctionalitySupport = 1,																																		 /* lowest speed is 1 (low speed) */
		.bU1DevExitLat = 0,																																				 /* no U1 exit latency */
		.wU2DevExitLat = le16(0),																																		 /* no U2 exit latency */
	},
	.container_id_cap = {
		.bLength = sizeof(struct usb_container_id_capability_descriptor), /* size of Container ID capability descriptor */
		.bDescriptorType = USB_DT_DEVICE_CAPABILITY,					  /* device capability descriptor */
		.bDevCapabilityType = USB_CAP_DESC_CONTAINER_ID,				  /* Container ID capability */
		.bReserved = 0,													  /* reserved: must be zero */
		.ContainerID = {0},												  /* fill in at runtime */
	},
};

struct xhci_root_hub_port
{
	u8 major_revision;
	u8 minor_revision;

	u8 slot_type;
	u8 max_hub_depth;
	BOOL usb3_lsecc;		  /* Link Soft Error Count Capability */
	BOOL usb2_integrated_hub; /* Integrated Hub Implemented */
	BOOL usb2_hs_only;		  /* High-Speed Only Capability */
	BOOL usb2_hw_lpm;		  /* Hardware LPM Capability */
	BOOL usb2_besl_lpm;		  /* BESL LPM Capability */

	/* USB2 port the stack suspended (SET_FEATURE(PORT_SUSPEND)) whose resume
	 * has not been reported yet: only such a port's link state change is a
	 * C_PORT_SUSPEND (rh_usb2_filter_link_change()). */
	BOOL usb2_suspended;
};

struct xhci_root_hub
{
	struct usb_device *udev;
	struct ExecBase *sysBase; /* udev->sysBase, copied at create */
	io_reply_data_fn io_reply_data;

	struct descriptor descriptor;

	/* INT endpoint request */
	struct USBIORequest *int_req;

	struct xhci_root_hub_port *ports;
	u8 num_ports;
	BOOL is_super_speed;
	BOOL remote_wakeup; /* DEVICE_REMOTE_WAKEUP feature state (bookkeeping only -
						 * the xHC manages root-port wake hardware itself) */
};

#ifdef TRACE
static void xhci_roothub_debug_port(struct xhci_root_hub *rh, u32 port)
{
	struct xhci_ctrl *ctrl = rh->udev->controller;
	u32 portsc = mmio_read32(&ctrl->hcor->portregs[port].or_portsc);
	KprintfT("port %lu status: 0x%08lx\n", (ULONG)port + 1, (ULONG)portsc);

	if (portsc & PORT_CONNECT) // ROS
		KprintfT("  device connected\n");
	else
		KprintfT("  no device\n");

	if (portsc & PORT_PE) // RW1CS don't disable 3.0 ports
		KprintfT("  port enabled\n");
	else
		KprintfT("  port disabled\n");

	if (portsc & PORT_OC) // RO
		KprintfT("  over-current condition\n");

	if (portsc & PORT_RESET) // RW1S
		KprintfT("  port in reset\n");
	else
		KprintfT("  port not in reset\n");

	u32 pls = portsc & PORT_PLS_MASK; // RWS
	switch (pls)
	{
	case XDEV_U0:
		KprintfT("  link state: U0 (active)\n");
		break;
	case XDEV_U1:
		KprintfT("  link state: U1\n");
		break;
	case XDEV_U2:
		KprintfT("  link state: U2\n");
		break;
	case XDEV_U3:
		KprintfT("  link state: U3 (suspended)\n");
		break;
	case XDEV_DISABLED:
		KprintfT("  link state: Disabled\n");
		break;
	case XDEV_RXDETECT:
		KprintfT("  link state: RxDetect\n");
		break;
	case XDEV_INACTIVE:
		KprintfT("  link state: Inactive\n");
		break;
	case XDEV_POLLING:
		KprintfT("  link state: Polling\n");
		break;
	case XDEV_RECOVERY:
		KprintfT("  link state: Recovery\n");
		break;
	case XDEV_HOTRESET:
		KprintfT("  link state: Hot Reset\n");
		break;
	case XDEV_COMPLIANCE:
		KprintfT("  link state: Compliance Mode\n");
		break;
	case XDEV_TESTMODE:
		KprintfT("  link state: Test Mode\n");
		break;
	case XDEV_RESUME:
		KprintfT("  link state: Resume\n");
		break;
	default:
		KprintfT("  link state: unknown (%lu)\n", (ULONG)(pls >> 5));
		break;
	}

	if (portsc & PORT_POWER) // RWS
		KprintfT("  port has power\n");
	else
		KprintfT("  port has no power\n");

	u32 speed = (portsc & DEV_SPEED_MASK); // ROS
	switch (speed)
	{
	case XDEV_FS:
		KprintfT("  device speed: Full Speed\n");
		break;
	case XDEV_LS:
		KprintfT("  device speed: Low Speed\n");
		break;
	case XDEV_HS:
		KprintfT("  device speed: High Speed\n");
		break;
	case XDEV_SS:
		KprintfT("  device speed: Super Speed\n");
		break;
	default:
		KprintfT("  device speed: unknown (%lu)\n", (ULONG)(speed >> 10));
		break;
	}

	if (portsc & PORT_CSC) // RW1CS connect or disconnect sets this to 1
		KprintfT("  connect status change\n");
	if (portsc & PORT_PEC) // RW1CS set to 1 on transition to disabled from enabled USB 2.0 only
		KprintfT("  port enable change\n");
	if (portsc & PORT_WRC) // RW1CS 1 when warm reset completes (WPR 1->0)
		KprintfT("  warm reset change\n");
	if (portsc & PORT_OCC) // RW1CS when OC transitions to 1
		KprintfT("  over-current change\n");
	if (portsc & PORT_RC) // RW1CS 1 when reset completes (PR 1->0 or WR 1->0)
		KprintfT("  reset change\n");
	if (portsc & PORT_PLC) // RW1CS when PLS changes - 4.19.1
		KprintfT("  port link state change\n");
	if (portsc & PORT_CEC) // RW1CS
		KprintfT("  port config error change\n");

	if (portsc & PORT_WR) // RW1S
		KprintfT("  warm reset in progress\n");
}
#endif

struct xhci_root_hub *xhci_roothub_create(struct usb_device *udev, io_reply_data_fn io_reply_data)
{
	struct ExecBase *SysBase = udev->sysBase;
	struct xhci_ctrl *ctrl = udev->controller;
	struct xhci_root_hub *rh = pool_zalloc(ctrl->metaPool, sizeof(struct xhci_root_hub));
	if (!rh)
		return NULL;

	rh->udev = udev;
	rh->sysBase = udev->sysBase;
	rh->io_reply_data = io_reply_data;

	memcpy(&rh->descriptor, &prototype_descriptor, sizeof(prototype_descriptor));

	u8 ports = HCS_MAX_PORTS(mmio_read32(&ctrl->hccr->cr_hcsparams1));
	if (ports > USB_MAXCHILDREN)
	{
		Kprintf("Controller has %lu ports; ports past %lu are left out\n", (ULONG)ports, (ULONG)USB_MAXCHILDREN);
		ports = USB_MAXCHILDREN;
	}
	rh->num_ports = ports;
	rh->descriptor.hub_30.bNbrPorts = ports;
	rh->descriptor.hub_20.bNbrPorts = ports;

	/* Everything sized by the port count: the change bitmap (the interrupt
	 * endpoint's packet) and the USB2 hub descriptor's two port bitmaps. */
	const u8 bitmap_bytes = USB_HUB_BITMAP_BYTES(ports);
	rh->descriptor.endpoint.wMaxPacketSize = le16(bitmap_bytes);
	rh->descriptor.ss_ep_comp.wBytesPerInterval = le16(bitmap_bytes);
	memset(rh->descriptor.hub_20.u.hs.bitmaps, 0, bitmap_bytes);				  /* DeviceRemovable: every port takes removable devices */
	memset(rh->descriptor.hub_20.u.hs.bitmaps + bitmap_bytes, 0xff, bitmap_bytes); /* PortPwrCtrlMask: all ones, as USB 2.0 asks */
	rh->descriptor.hub_20.bLength = (u8)(offsetof(struct usb_hub_descriptor, u) + 2u * bitmap_bytes);

	Kprintf("Initializing root hub with %lu ports\n", (ULONG)ports);

	/* Port Indicators */
	const u32 hccParams1 = mmio_read32(&ctrl->hccr->cr_hccparams1);
	u16 wHubCharacteristics = le16(rh->descriptor.hub_30.wHubCharacteristics);
	if (HCS_INDICATOR(hccParams1))
	{
		wHubCharacteristics |= HUB_CHAR_PORTIND;
		Kprintf("Host controller supports per-port indicators\n");
	}

	/* Port Power Control */
	if (HCC_PPC(hccParams1))
	{
		wHubCharacteristics |= HUB_CHAR_INDV_PORT_LPSM;
		Kprintf("Host controller supports per-port power control\n");
	}

	/* Advertise LTM when the controller consumes it (devices are enabled via
	 * SET_FEATURE(LTM_ENABLE) from xhci_lpm_enable).  The Set Latency
	 * Tolerance Value *command* is the reverse direction - host-platform
	 * latency reporting - which neither we nor Linux ever issue. */
	if (HCC_LTC(hccParams1))
		rh->descriptor.ss_dev_cap.bmAttributes |= USB_SS_DEVICE_ATT_LATENCY_TOLERANCE_MESSAGES;

	rh->descriptor.hub_30.wHubCharacteristics = le16(wHubCharacteristics);
	rh->descriptor.hub_20.wHubCharacteristics = le16(wHubCharacteristics);

	/* Exit latencies */
	const u32 hcsParams3 = mmio_read32(&ctrl->hccr->cr_hcsparams3);
	rh->descriptor.ss_dev_cap.bU1DevExitLat = HCS_U1_LATENCY(hcsParams3);
	rh->descriptor.ss_dev_cap.wU2DevExitLat = le16(HCS_U2_LATENCY(hcsParams3));
	Kprintf("Host controller U1 exit latency: %lu microseconds\n", (ULONG)rh->descriptor.ss_dev_cap.bU1DevExitLat);
	Kprintf("Host controller U2 exit latency: %lu microseconds\n", (ULONG)le16(rh->descriptor.ss_dev_cap.wU2DevExitLat));

	/* Create port structs and fill with data from protool extended capability */
	rh->ports = pool_zalloc(ctrl->metaPool, ports * sizeof(struct xhci_root_hub_port));
	if (!rh->ports)
	{
		pool_free(ctrl->metaPool, rh);
		Kprintf("Failed to allocate root hub port data\n");
		return NULL;
	}

	u32 next_offset = 0;
	u32 *cap_base;
	rh->is_super_speed = FALSE;

	while ((cap_base = xhci_find_next_capability(ctrl, XHCI_EXT_CAPS_PROTOCOL, &next_offset)) != NULL)
	{
		struct xhci_protocol_caps caps = xhci_get_protocol_caps(cap_base);
		for (u32 port_index = (u32)caps.port_offset - 1u; port_index < (u32)(caps.port_offset - 1 + caps.port_count) && port_index < ports; ++port_index)
		{
			rh->ports[port_index].major_revision = caps.major_revision;
			rh->ports[port_index].minor_revision = caps.minor_revision;
			rh->ports[port_index].slot_type = caps.protocol_slot_type;
			rh->ports[port_index].max_hub_depth = caps.max_hub_depth;
			rh->ports[port_index].usb3_lsecc = caps.usb3_lsecc;
			rh->ports[port_index].usb2_integrated_hub = caps.usb2_integrated_hub;
			rh->ports[port_index].usb2_hs_only = caps.usb2_hs_only;
			rh->ports[port_index].usb2_hw_lpm = caps.usb2_hw_lpm;
			rh->ports[port_index].usb2_besl_lpm = caps.usb2_besl_lpm;
			Kprintf("Port %lu: USB %lu.%lu, slot type %lu, max hub depth %lu\n",
					(ULONG)port_index + 1,
					(ULONG)caps.major_revision, (ULONG)caps.minor_revision,
					(ULONG)caps.protocol_slot_type, (ULONG)caps.max_hub_depth);
			if (caps.major_revision >= 3)
			{
				rh->is_super_speed = TRUE;
				if (caps.usb3_lsecc)
					Kprintf("  USB 3.0 Link Soft Error Count Capability\n");
			}
			else
			{
				if (caps.usb2_hs_only)
					Kprintf("  Supports only USB 2.0 High-Speed devices\n");
				if (caps.usb2_integrated_hub)
					Kprintf("  USB 2.0 Integrated Hub\n");
				if (caps.usb2_hw_lpm)
					Kprintf("  USB 2.0 Hardware LPM Capability\n");
				if (caps.usb2_besl_lpm)
					Kprintf("  USB 2.0 BESL LPM Capability\n");
			}
		}
	}

	rh->udev->speed = rh->is_super_speed ? USB_SPEED_SUPER : USB_SPEED_HIGH;

#ifdef TRACE
	for (u32 i = 0; i < ports; ++i)
		xhci_roothub_debug_port(rh, i);
#endif

	return rh;
}

void xhci_roothub_destroy(struct xhci_root_hub *rh)
{
	if (!rh)
		return;
	struct ExecBase *SysBase = rh->sysBase;

	xhci_roothub_abort_int_request(rh);

	if (rh->ports)
		pool_free(rh->udev->controller->metaPool, rh->ports);

	pool_free(rh->udev->controller->metaPool, rh);
}

u16 xhci_roothub_get_address(struct xhci_root_hub *rh)
{
	if (!rh || !rh->udev)
		return 0;

	return rh->udev->virtual_address;
}

u8 xhci_roothub_get_num_ports(struct xhci_root_hub *rh)
{
	if (!rh)
		return 0;

	return rh->num_ports;
}

/* Report the USB2 hardware-LPM (HLC) and BESL-LPM (BLC) capability of a 1-based
 * root-hub port. */
void xhci_roothub_port_lpm_caps(struct xhci_root_hub *rh, u32 port, BOOL *hw_lpm, BOOL *besl_lpm)
{
	if (hw_lpm)
		*hw_lpm = FALSE;
	if (besl_lpm)
		*besl_lpm = FALSE;
	if (!rh || !rh->ports || port == 0 || port > rh->num_ports)
		return;

	if (hw_lpm)
		*hw_lpm = rh->ports[port - 1].usb2_hw_lpm;
	if (besl_lpm)
		*besl_lpm = rh->ports[port - 1].usb2_besl_lpm;
}

/* Program the U1 or U2 inactivity timeout in a 1-based root-hub port's PORTPMSC. */
void xhci_roothub_set_usb3_port_timeout(struct xhci_root_hub *rh, u32 port, BOOL u2, u16 timeout)
{
	if (!rh || port == 0 || port > rh->num_ports)
		return;

	KprintfT("Setting USB3 port %lu timeout: U%lu timeout=%lu %s\n", (ULONG)port, (ULONG)(u2 ? 2 : 1),
			 (ULONG)timeout, u2 ? "x256 microseconds" : "microseconds");

	volatile u32 *pmsc = &rh->udev->controller->hcor->portregs[port - 1].or_portpmsc;
	u32 reg = mmio_read32(pmsc);
	if (u2)
	{
		reg &= ~(u32)PORT_U2_TIMEOUT(0xff);
		reg |= (u32)PORT_U2_TIMEOUT(timeout);
	}
	else
	{
		reg &= ~(u32)PORT_U1_TIMEOUT(0xff);
		reg |= (u32)PORT_U1_TIMEOUT(timeout);
	}
	mmio_write32(reg, pmsc);
	mmio_read32(pmsc); /* flush */
}

/* Program USB2 hardware LPM (L1) on a 1-based root-hub port.  In BESL mode also
 * writes PORTHLPMC (deep BESL + L1 timeout in 256us units + HIRDM=BESL). */
void xhci_roothub_set_usb2_hw_lpm(struct xhci_root_hub *rh, u32 port, u8 hird, u8 slot_id,
								  BOOL besl_mode, u8 besld, u16 l1_timeout_us)
{
	if (!rh || port == 0 || port > rh->num_ports)
		return;

	struct xhci_hcor_port_regs *pr = &rh->udev->controller->hcor->portregs[port - 1];

	KprintfT("Setting USB2 hardware LPM on port %lu: HIRD=%lu, slot ID=%lu, BESL mode=%lu, BESLD=%lu, L1 timeout=%lu microseconds\n",
			 (ULONG)port, (ULONG)hird, (ULONG)slot_id, (ULONG)besl_mode, (ULONG)besld, (ULONG)l1_timeout_us);

	if (besl_mode)
	{
		u32 hv = (u32)PORT_BESLD(besld) | (u32)PORT_L1_TIMEOUT(l1_timeout_us / 256u) | (u32)PORT_HIRDM(1);
		mmio_write32(hv, &pr->or_porthlpmc);
		mmio_read32(&pr->or_porthlpmc); /* flush */
	}

	u32 pm = mmio_read32(&pr->or_portpmsc);
	pm &= ~((u32)PORT_HIRD_MASK | (u32)PORT_L1DS_MASK);
	pm |= (u32)PORT_HIRD(hird) | (u32)PORT_RWE | (u32)PORT_L1DS(slot_id);
	mmio_write32(pm, &pr->or_portpmsc);
	pm = mmio_read32(&pr->or_portpmsc);
	pm |= (u32)PORT_HLE;
	mmio_write32(pm, &pr->or_portpmsc);
	mmio_read32(&pr->or_portpmsc); /* flush */
}

/* Disable USB2 hardware LPM (L1) on a 1-based root-hub port, clearing HLE, RWE,
 * HIRD and the stale L1 device slot.  Mirrors xhci_set_usb2_hardware_lpm(enable=0);
 * used on device teardown so PORTPMSC.L1DS no longer points at a freed slot. */
void xhci_roothub_clear_usb2_hw_lpm(struct xhci_root_hub *rh, u32 port)
{
	if (!rh || port == 0 || port > rh->num_ports)
		return;

	struct xhci_hcor_port_regs *pr = &rh->udev->controller->hcor->portregs[port - 1];

	u32 pm = mmio_read32(&pr->or_portpmsc);
	pm &= ~((u32)PORT_HLE | (u32)PORT_RWE | (u32)PORT_HIRD_MASK | (u32)PORT_L1DS_MASK);
	mmio_write32(pm, &pr->or_portpmsc);
	mmio_read32(&pr->or_portpmsc); /* flush */
}

/*
 * rh_usb2_filter_link_change - drop a USB2 port's link state change that is
 * not a resume
 * @rh:     root hub, a USB 2.0 one (!is_super_speed)
 * @portNo: 1-based port number
 * @portsc: the port's PORTSC, just read
 *
 * PORTSC.PLC (Port Link State Change) tells a USB 2.0 hub's class that a
 * suspended port has resumed, and that is all the hub protocol can say with
 * it (C_PORT_SUSPEND).  The controller raises it on other transitions as
 * well, among them the link leaving L1 when a device's link power management
 * is switched off as the device is freed (xhci_roothub_clear_usb2_hw_lpm()):
 * reported, the hub class would look for a resumed device on a port with
 * none.  So, PLC counts only on a port the stack suspended; on any other it
 * is cleared here, unreported.  A disconnect ends the suspend.
 *
 * Return: @portsc, without PLC if it was cleared.
 */
static u32 rh_usb2_filter_link_change(struct xhci_root_hub *rh, u8 portNo, u32 portsc)
{
	struct xhci_root_hub_port *port = &rh->ports[portNo - 1];

	if (!(portsc & PORT_CONNECT))
		port->usb2_suspended = FALSE;
	if (!(portsc & PORT_PLC) || port->usb2_suspended)
		return portsc;

	volatile u32 *portsc_reg = &rh->udev->controller->hcor->portregs[portNo - 1].or_portsc;
	mmio_write32(xhci_port_state_to_neutral(portsc) | PORT_PLC, portsc_reg);
	KprintfT("port %lu: link state change while not suspended, cleared\n", (ULONG)portNo);
	return portsc & ~(u32)PORT_PLC;
}

/*
 * rh_usb2_resume_change - a USB 2.0 root hub's C_PORT_SUSPEND for a port
 * @rh:     root hub, a USB 2.0 one (!is_super_speed)
 * @portNo: 1-based port number
 * @portsc: the port's PORTSC, just read
 *
 * A port the stack suspended is back in U0, by a host or a device-initiated
 * resume - or already in L1 (U2): with hardware LPM on, an idle link goes
 * back there on its own, and may be there when the hub class reads the
 * status.
 * Reported once: the suspend ends with the report, and the hub class's
 * CLEAR_FEATURE(C_PORT_SUSPEND) then clears PLC.  Missed, the suspend would
 * outlive the resume, and the next link change - L1 switched off when the
 * device is freed - would read as a resume on a port with no device.
 *
 * Return: USB_PORT_STAT_C_SUSPEND or 0.
 */
static u16 rh_usb2_resume_change(struct xhci_root_hub *rh, u8 portNo, u32 portsc)
{
	portsc = rh_usb2_filter_link_change(rh, portNo, portsc);
	const u32 link_state = portsc & PORT_PLS_MASK;
	if (!(portsc & PORT_PLC) || (link_state != XDEV_U0 && link_state != XDEV_U2))
		return 0;

	rh->ports[portNo - 1].usb2_suspended = FALSE;
	return USB_PORT_STAT_C_SUSPEND;
}

s8 xhci_roothub_submit_int_request(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	if (rh->int_req)
	{
		Kprintf("root hub interrupt request already pending\n");
		return ERR_HCI_ERROR;
	}

	rh->int_req = req;
	xhci_roothub_complete_int_request(rh);
	return ERR_NO_ERROR;
}

void xhci_roothub_complete_int_request(struct xhci_root_hub *rh)
{
	if (!rh || !rh->int_req)
		return;

	struct xhci_ctrl *ctrl = rh->udev->controller;

	u8 *buffer = (u8 *)rh->int_req->data_buffer;

	const u8 num_ports = rh->num_ports;
	const u8 need_bytes = USB_HUB_BITMAP_BYTES(num_ports);
	if (!buffer || rh->int_req->data_buffer_length < need_bytes)
	{
		rh->io_reply_data(rh->udev, rh->int_req, ERR_DEVICE_STALL, 0);
		rh->int_req = NULL;
		return;
	}

	memset(buffer, 0, need_bytes);

	const u32 change_mask = PORT_CSC | PORT_OCC | PORT_RC | PORT_WRC | PORT_PLC | PORT_CEC; /* status change bits to report in interrupt */
	BOOL change = FALSE;
	for (u8 port = 0; port < num_ports; ++port)
	{
		u32 portsc = mmio_read32(&ctrl->hcor->portregs[port].or_portsc);
		if (!rh->is_super_speed)
			portsc = rh_usb2_filter_link_change(rh, (u8)(port + 1U), portsc);
		u32 change_bits = portsc & change_mask;
		if (!change_bits)
			continue;

		buffer[(port + 1U) >> 3] |= (u8)(1U << ((port + 1U) & 7U));
		KprintfT("port %lu status change detected: changebits=0x%08lx\n", (ULONG)(port + 1), (ULONG)change_bits);
		change = TRUE;
	}

	if (!change)
	{
		KprintfT("no status change, not completing root hub interrupt\n");
		return;
	}

	rh->io_reply_data(rh->udev, rh->int_req, ERR_NO_ERROR, need_bytes);
	rh->int_req = NULL;
}

void xhci_roothub_abort_int_request(struct xhci_root_hub *rh)
{
	if (!rh || !rh->int_req)
		return;

	rh->io_reply_data(rh->udev, rh->int_req, IOERR_ABORTED, 0);
	rh->int_req = NULL;
}

inline static void xhci_roothub_stall(struct USBIORequest *req)
{
	if (req)
	{
		KprintfT("stall\n");
		req->actual_length = 0;
		req->req.io_Error = ERR_DEVICE_STALL;
	}
}

inline static void xhci_roothub_no_error(struct USBIORequest *req)
{
	if (req)
	{
		req->req.io_Error = ERR_NO_ERROR;
	}
}

inline static void xhci_roothub_reply(struct USBIORequest *req, void *data, u32 length)
{
	if (!req)
		return;

	u32 req_length = le16(req->setup.wLength);
	length = length < req_length ? length : req_length;

	if (data && length > 0)
		memcpy(req->data_buffer, data, length);

	req->actual_length = length;
	req->req.io_Error = ERR_NO_ERROR;
}

inline static void xhci_roothub_delay_ms(struct xhci_root_hub *rh, u32 milliseconds)
{
	struct ExecBase *SysBase = rh->sysBase;
	if (milliseconds == 0)
		return;

	struct MsgPort *timer_port = CreateMsgPort();
	if (!timer_port)
		return;

	struct timerequest *timer_req = (struct timerequest *)CreateIORequest(timer_port, sizeof(struct timerequest));
	if (!timer_req)
	{
		DeleteMsgPort(timer_port);
		return;
	}

	if (OpenDevice((CONST_STRPTR)TIMERNAME, UNIT_MICROHZ, (struct IORequest *)timer_req, 0) == 0)
	{
		timer_req->tr_node.io_Command = TR_ADDREQUEST;
		timer_req->tr_time.tv_secs = milliseconds / 1000UL;
		timer_req->tr_time.tv_micro = (milliseconds % 1000UL) * 1000UL;
		DoIO((struct IORequest *)timer_req);
		CloseDevice((struct IORequest *)timer_req);
	}

	DeleteIORequest((struct IORequest *)timer_req);
	DeleteMsgPort(timer_port);
}

/*
 * rh_usb2_complete_remote_wake - finish a resume a USB2 device started itself
 * @rh:     root hub, a USB 2.0 one (!is_super_speed)
 * @portNo: 1-based port number
 * @portsc: the port's PORTSC, just read
 *
 * A suspended USB2 device that wakes itself (remote wakeup) leaves its port in
 * the Resume link state, and the controller keeps it there until software has
 * let the resume signalling run for TDRSMDN and directs the port to U0 (xHCI
 * 4.15.2.2).  That is done here, when the hub class reads the status the wake
 * changed, so that the status it gets shows a resumed port
 * (rh_usb2_resume_change()).  The device's endpoint rings, stopped for the
 * suspend, restart when that status passes the control-reply snoop, as behind
 * an external hub (xhci_hub_restart_woken_child()).
 *
 * Return: @portsc, or the port's PORTSC read again if the resume was finished.
 */
static u32 rh_usb2_complete_remote_wake(struct xhci_root_hub *rh, u8 portNo, u32 portsc)
{
	/* the link state says nothing while the port is in reset (xHCI 4.19.1.1.4) */
	if (portsc & PORT_RESET || (portsc & PORT_PLS_MASK) != XDEV_RESUME)
		return portsc;

	KprintfT("port %lu: completing device-initiated resume (Resume -> U0)\n", (ULONG)portNo);
	struct xhci_hcor *hcor = rh->udev->controller->hcor;
	xhci_roothub_delay_ms(rh, USB2_RESUME_SIGNAL_MS);
	xhci_port_set_link_state(hcor, portNo, XDEV_U0);
	xhci_roothub_delay_ms(rh, USB2_RESUME_SETTLE_MS);
	return mmio_read32(&hcor->portregs[portNo - 1].or_portsc);
}

static void xhci_roothub_handle_device_get_configuration(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	KprintfT("USB_REQ_GET_CONFIGURATION\n");
	xhci_roothub_reply(req, &rh->descriptor.config.bConfigurationValue, 1);
}

static void xhci_roothub_handle_device_get_descriptor(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	struct USBSetupPacket *setup = &req->setup;

	switch (le16(setup->wValue) >> 8)
	{
	case USB_DT_BOS:
		KprintfT("get USB_DT_BOS\n");
		xhci_roothub_reply(req, &rh->descriptor.bos, le16(rh->descriptor.bos.wTotalLength));
		break;
	case USB_DT_DEVICE:
		KprintfT("get USB_DT_DEVICE\n");
		if (rh->is_super_speed)
			xhci_roothub_reply(req, &rh->descriptor.device_30, rh->descriptor.device_30.bLength);
		else
			xhci_roothub_reply(req, &rh->descriptor.device_20, rh->descriptor.device_20.bLength);
		break;
	case USB_DT_CONFIG:
		KprintfT("get USB_DT_CONFIG\n");
		xhci_roothub_reply(req, &rh->descriptor.config, le16(rh->descriptor.config.wTotalLength));
		break;
	case USB_DT_STRING:
		KprintfT("get USB_DT_STRING\n");
		switch (le16(setup->wValue) & 0xff)
		{
		case 0: /* Language */
			xhci_roothub_reply(req, "\4\3\11\4", 4);
			break;
		case 1: /* Vendor String  */
			xhci_roothub_reply(req, "\20\3P\0i\0s\0t\0o\0r\0m\0", 16);
			break;
		case 2: /* Product Name */
			xhci_roothub_reply(req, "\52\3X\0H\0C\0I\0 \0H\0o\0s\0t\0 \0C\0o\0n\0t\0r\0o\0l\0l\0e\0r\0", 42);
			break;
		default:
			Kprintf("unknown value DT_STRING %lx\n", le16(setup->wValue));
			xhci_roothub_stall(req);
		}
		break;
	default:
		Kprintf("get unknown wValue %lx\n", le16(setup->wValue));
		xhci_roothub_stall(req);
	}
}

static void xhci_roothub_handle_device_get_status(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	KprintfT("USB_REQ_GET_STATUS\n");
	/* Device GET_STATUS: bit0=self-powered, bit1=remote-wakeup */
	u8 status[2] = {(u8)(1 | (rh->remote_wakeup ? 2 : 0)), 0};
	xhci_roothub_reply(req, status, 2);
}

/* Direct a 1-based root-hub port to U3.  Deferred tail of the port-suspend
 * sequence (xhci_udev_suspend_finish): the attached device's endpoint rings
 * are already stopped when this runs. */
void xhci_roothub_set_port_u3(struct xhci_root_hub *rh, u8 port)
{
	if (!rh || port == 0 || port > rh->num_ports)
		return;

	xhci_port_set_link_state(rh->udev->controller->hcor, port, XDEV_U3);
	KprintfT("port %lu -> U3 standby (endpoints stopped)\n", (ULONG)port);
}

/**
 * Clears the Change bits of the Port Status Register
 *
 * @param wValue	request value
 * @param wIndex	request index
 * @param addr		address of port status register
 * @param port_status	state of port status register
 * Return: none
 */
inline static void xhci_roothub_clear_port_change_bit(u16 wValue, u8 portNo, volatile u32 *addr, u32 port_status)
{
	char *port_change_bit;
	u32 status;
	switch (wValue)
	{
	case USB_PORT_FEAT_C_CONNECTION:
		status = PORT_CSC;
		port_change_bit = "connect";
		break;
	case USB_PORT_FEAT_C_RESET:
		status = PORT_RC;
		port_change_bit = "reset";
		break;
	case USB_PORT_FEAT_C_OVER_CURRENT:
		status = PORT_OCC;
		port_change_bit = "over-current";
		break;
	case USB_SS_PORT_FEAT_C_LINK_STATE:
		status = PORT_PLC;
		port_change_bit = "port link state";
		break;
	case USB_SS_PORT_FEAT_C_CONFIG_ERROR:
		status = PORT_CEC;
		port_change_bit = "config error";
		break;
	case USB_SS_PORT_FEAT_C_BH_RESET:
		status = PORT_WRC;
		port_change_bit = "warm reset";
		break;
	case USB_PORT_FEAT_C_ENABLE:
		status = PORT_PEC;
		port_change_bit = "port enable";
		break;
	case USB_PORT_FEAT_C_SUSPEND:
		status = PORT_PLC;
		port_change_bit = "port suspend (PLC)";
		break;
	default:
		/* Should never happen */
		return;
	}

	/* Change bits are all write 1 to clear */
	mmio_write32(port_status | status, addr);

#ifdef TRACE
	port_status = mmio_read32(addr);
	KprintfT("clear port %s change, actual port %lu status  = 0x%lx\n", port_change_bit, (ULONG)portNo, (ULONG)port_status);
#else
	(void)port_change_bit;
	(void)portNo;
#endif
}

inline static struct xhci_hcor_port_regs *xhci_roothub_get_port(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	struct xhci_ctrl *ctrl = rh->udev->controller;
	u8 port = le16(req->setup.wIndex) & 0xffU; // port number is in low byte of wIndex;

	if (port == 0 || port > rh->num_ports)
		return NULL;

	return &ctrl->hcor->portregs[port - 1];
}

static void xhci_roothub_handle_port_clear_feature(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	const u16 wValue = le16(req->setup.wValue); // feature selector
	const u16 wIndex = le16(req->setup.wIndex); // selector | port
	const u8 portNo = wIndex & 0xffU;
	struct xhci_hcor_port_regs *port = xhci_roothub_get_port(rh, req);
	if (!port) /* port 0 or beyond the hub: a Request Error, as on a real hub */
	{
		Kprintf("invalid root hub port %lu\n", (ULONG)portNo);
		xhci_roothub_stall(req);
		return;
	}
#ifdef TRACE
	xhci_roothub_debug_port(rh, portNo - 1u);
#endif

	u32 reg = mmio_read32(&port->or_portsc);
	reg = xhci_port_state_to_neutral(reg);

	switch (wValue)
	{
	// Common for USB2 and USB3 ports
	case USB_PORT_FEAT_POWER:
		KprintfT("Clear port %lu PORT_POWER\n", (ULONG)portNo);
		reg &= ~PORT_POWER;
		mmio_write32(reg, &port->or_portsc);
		break;
	case USB_PORT_FEAT_C_CONNECTION:
	case USB_PORT_FEAT_C_OVER_CURRENT:
		xhci_roothub_clear_port_change_bit(wValue, portNo, &port->or_portsc, reg);
		break;
	case USB_PORT_FEAT_C_RESET:
		xhci_roothub_clear_port_change_bit(wValue, portNo, &port->or_portsc, reg);
		/* For USB 3.0 ports: a warm reset sets both PRC and WRC.
		 * The USB 2.0 stack won't send CLEAR_FEATURE(C_BH_PORT_RESET)
		 * so we clear WRC here alongside PRC. */
		if (rh->ports[portNo - 1].major_revision >= 3)
		{
			u32 tmp = mmio_read32(&port->or_portsc);
			if (tmp & PORT_WRC)
			{
				tmp = xhci_port_state_to_neutral(tmp);
				mmio_write32(tmp | PORT_WRC, &port->or_portsc);
			}
		}
		break;
	case USB_PORT_FEAT_CONNECTION:
	case USB_PORT_FEAT_OVER_CURRENT:
	case USB_PORT_FEAT_RESET:
		/* No-op */
		break;

		// USB3 specific features
	case USB_SS_PORT_FEAT_FORCE_LINKPM_ACCEPT:
		KprintfT("Clear port %lu FORCE_LINKPM_ACCEPT\n", (ULONG)portNo);
		reg = mmio_read32(&port->or_portpmsc);
		reg &= ~PORT_FLA;
		mmio_write32(reg, &port->or_portpmsc);
		break;
	case USB_SS_PORT_FEAT_C_LINK_STATE:
	case USB_SS_PORT_FEAT_C_CONFIG_ERROR:
	case USB_SS_PORT_FEAT_C_BH_RESET:
		xhci_roothub_clear_port_change_bit(wValue, portNo, &port->or_portsc, reg);
		break;
	case USB_PORT_FEAT_LINK_STATE:
		/* No-op */
		break;

	// USB2 specific features
	case USB_PORT_FEAT_ENABLE:
		KprintfT("Clear port %lu PORT_PE\n", (ULONG)portNo);
		if (rh->ports[portNo - 1].major_revision >= 3)
		{
			Kprintf("Can't disable USB 3.0 port\n");
			xhci_roothub_stall(req);
			return;
		}
		if (rh->udev->controller->quirks & XHCI_QUIRK_BROKEN_PORT_PED)
		{
			/* A disabled port here never reports the device leaving or the
			 * next one arriving: leave it enabled.  A real disable frees the
			 * device once the port status shows the port disabled
			 * (xhci_hub_handle_get_port_status()), so it is freed here
			 * instead: the stack has given it up, and a new one is reset
			 * first. */
			KprintfT("Port %lu: ignoring PORT_PE clear (broken port disable)\n", (ULONG)portNo);
			xhci_udev_disconnect(xhci_udev_find_child_on_port(rh->udev, portNo), TRUE);
			break;
		}
		reg |= PORT_PE;
		mmio_write32(reg, &port->or_portsc);
		break;
	case USB_PORT_FEAT_SUSPEND:
		KprintfT("Clear port %lu PORT_SUSPEND\n", (ULONG)portNo);
		/* For USB2, need to write 15 (XDEV_RESUME) first, wait 20ms, then write U0 */
		if (rh->ports[portNo - 1].major_revision < 3)
		{
			xhci_port_set_link_state(rh->udev->controller->hcor, portNo, XDEV_RESUME);
			xhci_roothub_delay_ms(rh, 25); // wait at least 20ms for resume to take effect
		}
		/* put port back to U0 (active) state */
		xhci_port_set_link_state(rh->udev->controller->hcor, portNo, XDEV_U0);
		/* Restart the attached device's endpoint rings (TDs kept across U3). */
		xhci_udev_resume_port(rh->udev, (u8)portNo);
		break;
	case USB_PORT_FEAT_C_ENABLE:
	case USB_PORT_FEAT_C_SUSPEND:
		xhci_roothub_clear_port_change_bit(wValue, portNo, &port->or_portsc, reg);
		break;

	default:
		Kprintf("Clear port %lu:Unknown feature 0x%lx\n", (ULONG)portNo, (ULONG)wValue);
		xhci_roothub_stall(req);
		return;
	}

	xhci_roothub_no_error(req);
}

static void xhci_roothub_handle_hub_get_descriptor(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	(void)rh;
	KprintfT("USB_REQ_GET_DESCRIPTOR HUB\n");
	const u16 wValue = le16(req->setup.wValue);
	if (wValue >> 8 == USB_DT_SS_HUB && rh->is_super_speed)
	{
		xhci_roothub_reply(req, &rh->descriptor.hub_30, rh->descriptor.hub_30.bLength);
	}
	else if (wValue >> 8 == USB_DT_HUB && !rh->is_super_speed)
	{
		xhci_roothub_reply(req, &rh->descriptor.hub_20, rh->descriptor.hub_20.bLength);
	}
	else
	{
		Kprintf("get unknown value %lx\n", wValue);
		xhci_roothub_stall(req);
		return;
	}
}

static void xhci_roothub_handle_hub_get_status(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	(void)rh;
	KprintfT("USB_REQ_GET_STATUS HUB\n");
	/* Hub GET_STATUS: bit0=local power source, bit1=over-current */
	u8 status[4] = {0, 0, 0, 0};
	xhci_roothub_reply(req, status, 4);
}

static void xhci_roothub_handle_port_get_status(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	const u16 wIndex = le16(req->setup.wIndex);
	const u16 wValue = le16(req->setup.wValue);
	const u16 wLength = le16(req->setup.wLength);
	const u8 portNo = wIndex & 0xffU;
	struct xhci_hcor_port_regs *port = xhci_roothub_get_port(rh, req);
	if (!port) /* port 0 or beyond the hub: a Request Error, as on a real hub */
	{
		Kprintf("invalid root hub port %lu\n", (ULONG)portNo);
		xhci_roothub_stall(req);
		return;
	}
	const u8 portStatusType = wValue & 0xffU;

	if (portStatusType != 0 || wLength != 4)
	{
		Kprintf("invalid get port status request value 0x%lx length %lu\n", (ULONG)wValue, (ULONG)wLength);
		xhci_roothub_stall(req);
		return;
	}

#ifdef TRACE
	xhci_roothub_debug_port(rh, portNo - 1u);
#endif

	u32 reg = mmio_read32(&port->or_portsc);
	if (!rh->is_super_speed)
		reg = rh_usb2_complete_remote_wake(rh, portNo, reg);

	u16 wPortStatus;
	if (rh->is_super_speed)
	{
		wPortStatus = reg & 0x3ff; // bits 0-9 same as portsc
		// bits 10-12 are speed for USB3, it's bit 10=1 if enhanced superspeed
		// fake low/full/high speed bits are used to convey info about USB 2.0 ports to higher layers
		switch (reg & DEV_SPEED_MASK)
		{
		case XDEV_FS:
			wPortStatus |= USB_SS_PORT_STAT_SPEED_FULL;
			break;
		case XDEV_LS:
			wPortStatus |= USB_SS_PORT_STAT_SPEED_LOW;
			break;
		case XDEV_HS:
			wPortStatus |= USB_SS_PORT_STAT_SPEED_HIGH;
			break;
		case XDEV_SS:
			wPortStatus |= USB_SS_PORT_STAT_SPEED_5GBPS;
			break;
		}
	}
	else
	{
		wPortStatus = reg & (PORT_CONNECT | PORT_PE | PORT_OC | PORT_RESET); // map bits that are the same in portsc to port status
		if (reg & PORT_POWER)
			wPortStatus |= USB_PORT_STAT_POWER;

		if ((reg & PORT_PLS_MASK) == XDEV_U3)
			wPortStatus |= USB_PORT_STAT_SUSPEND;

		switch (reg & DEV_SPEED_MASK)
		{
		case XDEV_FS:
			/* USB 2.0 full-speed is represented by neither LS nor HS bits set. */
			break;
		case XDEV_LS:
			wPortStatus |= USB_PORT_STAT_LOW_SPEED;
			break;
		case XDEV_HS:
			wPortStatus |= USB_PORT_STAT_HIGH_SPEED;
			break;
		}
	}

	u16 wPortChange = 0;
	if (reg & PORT_CSC)
		wPortChange |= USB_PORT_STAT_C_CONNECTION;
	if (reg & PORT_OCC)
		wPortChange |= USB_PORT_STAT_C_OVERCURRENT;
	if (reg & PORT_RC)
		wPortChange |= USB_PORT_STAT_C_RESET;

	if (rh->is_super_speed)
	{
		if (reg & PORT_WRC)
			wPortChange |= USB_SS_PORT_STAT_C_BH_RESET;
		if (reg & PORT_PLC)
			wPortChange |= USB_SS_PORT_STAT_C_LINK_STATE;
		if (reg & PORT_CEC)
			wPortChange |= USB_SS_PORT_STAT_C_CONFIG_ERROR;
	}

	// only report enable change for USB 2.0 ports, for USB 3.0 ports this is reserved
	if (rh->ports[portNo - 1].major_revision < 3 && (reg & PORT_PEC))
		wPortChange |= USB_PORT_STAT_C_ENABLE;

	// report C_PORT_SUSPEND for USB 2.0 hubs when a port the stack suspended resumed
	if (!rh->is_super_speed)
		wPortChange |= rh_usb2_resume_change(rh, portNo, reg);

	u8 tmpbuf[4] = {wPortStatus & 0xffU, (wPortStatus >> 8) & 0xffU, wPortChange & 0xffU, (wPortChange >> 8) & 0xffU};
	KprintfT("USB_REQ_GET_STATUS PORT %lu status=0x%lx\n", (ULONG)portNo, (ULONG)reg);
	xhci_roothub_reply(req, tmpbuf, 4);
}

static void xhci_roothub_handle_get_port_error_count(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	const u16 wIndex = le16(req->setup.wIndex);
	const u8 portNo = wIndex & 0xffU;
	struct xhci_hcor_port_regs *port = xhci_roothub_get_port(rh, req);
	if (!port) /* port 0 or beyond the hub: a Request Error, as on a real hub */
	{
		Kprintf("invalid root hub port %lu\n", (ULONG)portNo);
		xhci_roothub_stall(req);
		return;
	}

	if (rh->ports[portNo - 1].major_revision < 3)
	{
		Kprintf("get port error count not supported on USB 2.0 port %lu\n", (ULONG)portNo);
		xhci_roothub_stall(req);
		return;
	}
	if (req->setup.wValue != 0 || le16(req->setup.wLength) < 2)
	{
		Kprintf("invalid get port error count request value 0x%lx length %lu\n", le16(req->setup.wValue), (ULONG)le16(req->setup.wLength));
		xhci_roothub_stall(req);
		return;
	}

	const u16 errors = mmio_read32(&port->or_portli) & 0xffff;

	KprintfT("USB_REQ_GET_PORT_ERROR_COUNT PORT %lu error count=%lu\n", (ULONG)wIndex, errors);
	u8 tmpbuf[2] = {errors & 0xffU, (u8)(errors >> 8)};
	xhci_roothub_reply(req, tmpbuf, 2);
}

/*
 * rh_port_start_reset - start the reset of a port, and leave it to run
 * @port:   the port's registers
 * @portNo: 1-based port number, for the debug log
 * @warm:   a warm reset, which trains a SuperSpeed link from the start; only
 *          on a USB3 port
 *
 * A reset takes the 50 ms of a USB2 bus reset up to about half a second on a
 * SuperSpeed link that does not come up.  The unit task does not wait for it:
 * every transfer of every device on the controller ends through that task.  As
 * on a real hub, the port's status shows the reset while it runs, and its end
 * is a status change (C_PORT_RESET), whether it succeeded or not (xHCI
 * 4.19.5); the hub class waits for that.
 *
 * A reset that already runs is the one asked for: no other is started.
 */
static void rh_port_start_reset(struct xhci_hcor_port_regs *port, u8 portNo, BOOL warm)
{
	(void)portNo; /* debug prints only */
	u32 reg = mmio_read32(&port->or_portsc);
	if (reg & PORT_RESET)
	{
		KprintfT("port %lu is in reset already (portsc=%08lx)\n", (ULONG)portNo, (ULONG)reg);
		return;
	}

	KprintfT("port %lu %s reset (PLS=%lu portsc=%08lx)\n", (ULONG)portNo, warm ? "warm" : "bus",
			 (ULONG)((reg & PORT_PLS_MASK) >> 5), (ULONG)reg);
	if (!warm)
	{
		mmio_write32(xhci_port_state_to_neutral(reg) | PORT_RESET, &port->or_portsc);
		return;
	}

	/* Clear all pending change bits before the warm reset.
	 * Stale change bits (especially PLC from a Compliance
	 * transition) can cause the VL805 to botch the warm reset:
	 * the link bounces through disconnect/reconnect and recovers
	 * via normal link training instead, leaving WRC=0 and the
	 * device in a state where ADDRESS_DEVICE times out.
	 * Any controller posts no event for the end of the reset
	 * while one of them is still set (xHCI 4.19.2). */
	mmio_write32(xhci_port_state_to_neutral(reg) | PORT_CSC | PORT_PEC | PORT_WRC |
					 PORT_OCC | PORT_RC | PORT_PLC | PORT_CEC,
				 &port->or_portsc);

	/* Re-read and re-neutralize after clearing change bits */
	reg = mmio_read32(&port->or_portsc);
	mmio_write32(xhci_port_state_to_neutral(reg) | PORT_WR, &port->or_portsc);
}

static void xhci_roothub_handle_port_set_feature(struct xhci_root_hub *rh, struct USBIORequest *req)
{
	const u16 wValue = le16(req->setup.wValue);
	const u16 wIndex = le16(req->setup.wIndex);
	const u8 portNo = wIndex & 0xffU;
	struct xhci_hcor_port_regs *port = xhci_roothub_get_port(rh, req);
	if (!port) /* port 0 or beyond the hub: a Request Error, as on a real hub */
	{
		Kprintf("invalid root hub port %lu\n", (ULONG)portNo);
		xhci_roothub_stall(req);
		return;
	}

#ifdef TRACE
	xhci_roothub_debug_port(rh, portNo - 1u);
#endif

	u32 reg = mmio_read32(&port->or_portsc);
	reg = xhci_port_state_to_neutral(reg);

	switch (wValue)
	{
	// Common for USB2 and USB3 ports
	case USB_PORT_FEAT_RESET:
	{
		/* a reset ends any suspend: the device comes back in U0 unasked */
		rh->ports[portNo - 1].usb2_suspended = FALSE;

		/* Always warm-reset SuperSpeed root ports. A hot reset can leave the
		 * SuperSpeed link trained-but-dysfunctional (the port reports enabled
		 * /U0, yet ADDRESS_DEVICE times out), and that bad state is not
		 * observable from PORTSC - it is not limited to Compliance/SS.Inactive.
		 * A warm reset forces full link retraining and is the reliable path;
		 * it is a superset of a hot reset, so anything that worked after a hot
		 * reset still works after a warm reset. */
		rh_port_start_reset(port, portNo, rh->ports[portNo - 1].major_revision >= 3);
		break;
	}
	case USB_PORT_FEAT_POWER:
		KprintfT("Set port %lu PORT_POWER\n", (ULONG)portNo);
		reg |= PORT_POWER;
		mmio_write32(reg, &port->or_portsc);
		break;
	case USB_PORT_FEAT_CONNECTION:
	case USB_PORT_FEAT_OVER_CURRENT:
	case USB_PORT_FEAT_LOWSPEED:
	case USB_PORT_FEAT_HIGHSPEED:
		/* No-op */
		break;

	// USB3 specific features
	case USB_SS_PORT_FEAT_BH_RESET:
		KprintfT("Set port %lu PORT_BH_RESET\n", (ULONG)portNo);
		rh_port_start_reset(port, portNo, TRUE);
		break;
	case USB_SS_PORT_FEAT_U1_TIMEOUT:
		KprintfT("Setting port %lu U1 timeout to %lu microseconds\n", (ULONG)portNo, (ULONG)(wIndex >> 8));
		reg = mmio_read32(&port->or_portpmsc);
		reg &= ~0xffU;
		reg |= PORT_U1_TIMEOUT(wIndex >> 8);
		mmio_write32(reg, &port->or_portpmsc);
		break;
	case USB_SS_PORT_FEAT_U2_TIMEOUT:
		KprintfT("Setting port %lu U2 timeout to %lu microseconds\n", (ULONG)portNo, (ULONG)(wIndex >> 8));
		reg = mmio_read32(&port->or_portpmsc);
		reg &= ~0xff00U;
		reg |= PORT_U2_TIMEOUT(wIndex >> 8);
		mmio_write32(reg, &port->or_portpmsc);
		break;
	case USB_PORT_FEAT_LINK_STATE:
	{
		const u32 link_state = wIndex >> 8;
		KprintfT("Set port %lu PORT_LINK_STATE to %lu\n", (ULONG)portNo, (ULONG)link_state);
		if (link_state <= 5 || link_state == 10)
		{
			reg &= ~PORT_PLS_MASK;
			reg |= PORT_LINK_STROBE;
			reg |= link_state << 5;
			mmio_write32(reg, &port->or_portsc);
		}
		else
		{
			Kprintf("invalid link state %lu\n", (ULONG)link_state);
			xhci_roothub_stall(req);
			return;
		}
		break;
	}
	case USB_SS_PORT_FEAT_REMOTE_WAKE_MASK:
	{
		const u32 wake_mask = (wIndex >> 8) & 7;
		KprintfT("Set port %lu REMOTE_WAKE_MASK to %lx\n", (ULONG)portNo, (ULONG)wake_mask);
		reg &= ~(PORT_WKCONN_E | PORT_WKDISC_E | PORT_WKOC_E);
		reg |= wake_mask << 25;
		mmio_write32(reg, &port->or_portsc);
		break;
	}
	case USB_SS_PORT_FEAT_FORCE_LINKPM_ACCEPT:
		KprintfT("Set port %lu FORCE_LINKPM_ACCEPT\n", (ULONG)portNo);
		reg = mmio_read32(&port->or_portpmsc);
		reg |= PORT_FLA;
		mmio_write32(reg, &port->or_portpmsc);
		break;

	// USB2 specific features
	case USB_PORT_FEAT_SUSPEND:
		/* xHCI 4.15.1: the attached device's endpoint rings must be stopped
		 * before the port goes to U3.  With a device present the U3 write is
		 * deferred to xhci_udev_suspend_finish() (the request completes now;
		 * port status reflects U3 moments later).  Empty port, or a device
		 * with nothing to stop: suspend immediately.  Either way its
		 * return to U0 is the next C_PORT_SUSPEND (rh_usb2_resume_change()). */
		rh->ports[portNo - 1].usb2_suspended = TRUE;
		if (xhci_udev_suspend_port(rh->udev, (u8)portNo))
			break;
		KprintfT("Putting port %lu link to U3 standby\n", (ULONG)portNo);
		xhci_port_set_link_state(rh->udev->controller->hcor, portNo, XDEV_U3);
		break;
	case USB_PORT_FEAT_TEST:
		/* No-op */
		break;

	default:
		Kprintf("Set port %lu: unknown feature %lx\n", (ULONG)portNo, (ULONG)wValue);
		xhci_roothub_stall(req);
		return;
	}

	xhci_roothub_no_error(req);
}

/**
 * Submits the Requests to the XHCI Host Controller
 *
 * @param udev pointer to the USB device structure
 * @param io  pointer to the IOUsbHWReq structure
 */
void xhci_roothub_submit_ctrl_request(struct xhci_root_hub *rh, struct USBIORequest *io)
{
	const u16 wIndex = le16(io->setup.wIndex);
	const u16 wValue = le16(io->setup.wValue);

	struct USBSetupPacket *setup = &io->setup;

	if ((setup->bmRequestType & USB_RT_PORT) && (wIndex & 0xff) > rh->num_ports)
	{
		Kprintf("The request port(%lu) exceeds maximum port number\n", (ULONG)wIndex);
		xhci_roothub_stall(io);
		return;
	}

	const u16 typeReq = (u16)(((u16)setup->bmRequestType << 8) | setup->bRequest);
	switch (typeReq)
	{
	/* Standard device requests */
	case DeviceOutRequest | USB_REQ_CLEAR_FEATURE:
		/* Remote wakeup is bookkeeping only (the xHC manages root-port wake
		 * hardware); everything else is unsupported. */
		if (wValue == USB_DEVICE_REMOTE_WAKEUP)
		{
			rh->remote_wakeup = FALSE;
			xhci_roothub_no_error(io);
		}
		else
			xhci_roothub_stall(io);
		break;
	case DeviceRequest | USB_REQ_GET_CONFIGURATION:
		xhci_roothub_handle_device_get_configuration(rh, io);
		break;
	case DeviceRequest | USB_REQ_GET_DESCRIPTOR:
		xhci_roothub_handle_device_get_descriptor(rh, io);
		break;
	case DeviceRequest | USB_REQ_GET_STATUS:
		xhci_roothub_handle_device_get_status(rh, io);
		break;
	case DeviceOutRequest | USB_REQ_SET_ADDRESS:
		KprintfT("USB_REQ_SET_ADDRESS rootdev=%lu\n", (ULONG)wValue);
		/* Do nothing, higher layer will handle context migration */
		xhci_roothub_no_error(io);
		break;
	case DeviceOutRequest | USB_REQ_SET_CONFIGURATION:
		KprintfT("USB_REQ_SET_CONFIGURATION\n");
		/* Do nothing */
		xhci_roothub_no_error(io);
		break;
	case DeviceOutRequest | USB_REQ_SET_FEATURE:
		/* TEST_MODE is compliance-lab only; remote wakeup as above. */
		if (wValue == USB_DEVICE_REMOTE_WAKEUP)
		{
			rh->remote_wakeup = TRUE;
			xhci_roothub_no_error(io);
		}
		else
			xhci_roothub_stall(io);
		break;
	case DeviceOutRequest | USB_REQ_SET_ISOCH_DELAY:
		KprintfT("USB_REQ_SET_ISOCH_DELAY\n");
		/* Do nothing */
		xhci_roothub_no_error(io);
		break;
	case DeviceOutRequest | USB_REQ_SET_SEL:
		KprintfT("USB_REQ_SET_SEL\n");
		/* Do nothing */
		xhci_roothub_no_error(io);
		break;

	/* Hub class requests */
	case ClearHubFeature:
		KprintfT("CLEAR_FEATURE HUB feature=%lx\n", wValue);
		/* The xHC handles hub power/over-current in hardware and our hub
		 * GET_STATUS never reports the change bits - ACK as no-ops (mirrors
		 * Linux rh_call_control). */
		if (wValue == C_HUB_LOCAL_POWER || wValue == C_HUB_OVER_CURRENT)
			xhci_roothub_no_error(io);
		else
			xhci_roothub_stall(io);
		break;
	case ClearPortFeature:
		xhci_roothub_handle_port_clear_feature(rh, io);
		break;
	case GetHubDescriptor:
		xhci_roothub_handle_hub_get_descriptor(rh, io);
		break;
	case GetHubStatus:
		xhci_roothub_handle_hub_get_status(rh, io);
		break;
	case GetPortStatus:
		xhci_roothub_handle_port_get_status(rh, io);
		break;
	case GetPortErrorCount:
		KprintfT("USB_REQ_GET_PORT_ERROR_COUNT\n");
		xhci_roothub_handle_get_port_error_count(rh, io);
		break;
	case SetHubFeature:
		KprintfT("SET_FEATURE HUB feature=%lx\n", wValue);
		/* Same two features as ClearHubFeature; setting them is nonsensical
		 * for a root hub but harmless - ACK (mirrors Linux). */
		if (wValue == C_HUB_LOCAL_POWER || wValue == C_HUB_OVER_CURRENT)
			xhci_roothub_no_error(io);
		else
			xhci_roothub_stall(io);
		break;
	case SetHubDepth:
		KprintfT("SET_HUB_DEPTH depth=%lx\n", wValue);
		/* Do nothing */
		xhci_roothub_no_error(io);
		break;
	case SetPortFeature:
		xhci_roothub_handle_port_set_feature(rh, io);
		break;
	default:
		Kprintf("Unknown request\n");
		xhci_roothub_stall(io);
	}
}
