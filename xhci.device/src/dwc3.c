// SPDX-License-Identifier: GPL-2.0-only
/*
 * Settings of a Synopsys dwc3 USB core (dwc3.h).
 *
 * The properties and the registers behind them are those of the Linux dwc3 driver
 * (drivers/usb/dwc3/core.c, dwc3_core_init()), its Raspberry Pi version for
 * snps,axi-pipe-limit and the snps,enhanced-nak ones.  As in Linux, what the node
 * does not name keeps the value it has when we get the core.  Park mode is the
 * exception, see dwc3_apply_settings().
 */

#define __NOLIBBASE__
#include <devtree.h>

#include <bits.h>
#include <debug.h>
#include <dwc3.h>
#include <iomem.h>
#include <types.h>

/* Bus configuration 1: how many reads and writes may be under way at once, less one */
#define DWC3_GSBUSCFG1 0xC104UL
#define DWC3_GSBUSCFG1_PIPE_LIMIT 0x00000F00UL
#define DWC3_MAX_PIPE_LIMIT 16U

/* Threshold for sending: a SuperSpeed burst starts when this many packets are in
 * the core, and has at most this many, so that a slow bus does not leave the core
 * without data in the middle of it.  The two count only with the enable bit. */
#define DWC3_GTXTHRCFG 0xC108UL
#define DWC3_GTXTHRCFG_ENABLE BIT(29)
#define DWC3_GTXTHRCFG_PACKETS 0x0F000000UL
#define DWC3_GTXTHRCFG_BURST 0x00FF0000UL
#define DWC3_MAX_TX_PACKETS 15U
#define DWC3_MAX_TX_BURST 16U

/* User control 1.  In "park mode" the core stays with the only endpoint that has
 * work and asks for several of its packets at once.  "More NAKs": a device that had
 * nothing to say is asked again more often in the same frame.  The RP1 comes with
 * that on at high speed, although its node does not ask for it, and needs it:
 * without it a USB 2.0 stick read 22 MB/s in place of 33. */
#define DWC3_GUCTL1 0xC11CUL
#define DWC3_GUCTL1_MORE_NAKS_FS BIT(19)
#define DWC3_GUCTL1_MORE_NAKS_HS BIT(18)
#define DWC3_GUCTL1_NO_PARK_MODE_SS BIT(17)
#define DWC3_GUCTL1_NO_PARK_MODE_HS BIT(16)
#define DWC3_GUCTL1_NO_PARK_MODE_FSLS BIT(15)
#define DWC3_GUCTL1_NO_PARK_MODE (DWC3_GUCTL1_NO_PARK_MODE_SS | DWC3_GUCTL1_NO_PARK_MODE_HS | DWC3_GUCTL1_NO_PARK_MODE_FSLS)

/* The core's generation in the high half ("U3" is the dwc3), its revision in the
 * low one: 0x330A is 3.30a */
#define DWC3_GSNPSID 0xC120UL
#define DWC3_GSNPSID_CORE 0xFFFF0000UL
#define DWC3_GSNPSID_DWC3 0x55330000UL

/* Control of the SuperSpeed PHY; an RP1 core has one.  P3 is the PHY's lowest
 * power state. */
#define DWC3_GUSB3PIPECTL 0xC2C0UL
#define DWC3_GUSB3PIPECTL_NO_RX_DETECT_IN_P3 BIT(28)

/* The bits that are set where the node has the property */
static const struct
{
	const char *property;
	u32 reg;
	u32 bit;
} dwc3_flags[] = {
	{"snps,dis_rxdet_inp3_quirk", DWC3_GUSB3PIPECTL, DWC3_GUSB3PIPECTL_NO_RX_DETECT_IN_P3},
	{"snps,enhanced-nak-fs-quirk", DWC3_GUCTL1, DWC3_GUCTL1_MORE_NAKS_FS},
	{"snps,enhanced-nak-hs-quirk", DWC3_GUCTL1, DWC3_GUCTL1_MORE_NAKS_HS},
	{"snps,parkmode-disable-ss-quirk", DWC3_GUCTL1, DWC3_GUCTL1_NO_PARK_MODE_SS},
	{"snps,parkmode-disable-hs-quirk", DWC3_GUCTL1, DWC3_GUCTL1_NO_PARK_MODE_HS},
	{"snps,parkmode-disable-fsls-quirk", DWC3_GUCTL1, DWC3_GUCTL1_NO_PARK_MODE_FSLS},
};

/**
 * dwc3_number() - A setting that is a number of one byte.
 * @node:     the core's node
 * @property: the setting's name
 * @max:      the highest value the core takes
 *
 * Return: the value, 0 if the node has no such property or an unusable one.
 */
static u32 dwc3_number(APTR DeviceTreeBase, APTR node, const char *property, u32 max)
{
	APTR prop = DT_FindProperty(node, (CONST_STRPTR)property);
	if (prop == NULL || DT_GetPropLen(prop) != sizeof(u8))
		return 0;

	const u32 value = *(const u8 *)DT_GetPropValue(prop);
	return value <= max ? value : 0;
}

/**
 * dwc3_apply_settings() - Set up a core as its device tree node asks.
 * @node: the core's node
 * @regs: the start of the core's registers
 *
 * See dwc3.h.  Park mode is on at every speed the node does not switch it off for:
 * Raspberry Pi took the property for high speed out of the RP1's nodes because USB
 * 2.0 drives are slower without park mode, but the core comes with it off.
 */
void dwc3_apply_settings(APTR DeviceTreeBase, APTR node, UBYTE *regs)
{
	const u32 id = mmio_read32(regs + DWC3_GSNPSID);
	Kprintf("[dwc3] %s: %s: core %08lx, before: bus %08lx tx %08lx user %08lx phy %08lx\n", __func__,
			DT_GetKeyName(node), (ULONG)id,
			(ULONG)mmio_read32(regs + DWC3_GSBUSCFG1), (ULONG)mmio_read32(regs + DWC3_GTXTHRCFG),
			(ULONG)mmio_read32(regs + DWC3_GUCTL1), (ULONG)mmio_read32(regs + DWC3_GUSB3PIPECTL));
	if ((id & DWC3_GSNPSID_CORE) != DWC3_GSNPSID_DWC3)
		return;

	mmio_clear32((volatile __le32 *)(regs + DWC3_GUCTL1), DWC3_GUCTL1_NO_PARK_MODE);
	for (u32 i = 0; i < sizeof(dwc3_flags) / sizeof(dwc3_flags[0]); i++)
	{
		if (DT_FindProperty(node, (CONST_STRPTR)dwc3_flags[i].property) != NULL)
			mmio_set32((volatile __le32 *)(regs + dwc3_flags[i].reg), dwc3_flags[i].bit);
	}

	const u32 pipe_limit = dwc3_number(DeviceTreeBase, node, "snps,axi-pipe-limit", DWC3_MAX_PIPE_LIMIT);
	if (pipe_limit)
		mmio_update32((volatile __le32 *)(regs + DWC3_GSBUSCFG1), DWC3_GSBUSCFG1_PIPE_LIMIT,
					  mask_insert(pipe_limit - 1, DWC3_GSBUSCFG1_PIPE_LIMIT));

	const u32 packets = dwc3_number(DeviceTreeBase, node, "snps,tx-thr-num-pkt", DWC3_MAX_TX_PACKETS);
	const u32 burst = dwc3_number(DeviceTreeBase, node, "snps,tx-max-burst", DWC3_MAX_TX_BURST);
	if (packets && burst)
		mmio_update32((volatile __le32 *)(regs + DWC3_GTXTHRCFG), DWC3_GTXTHRCFG_PACKETS | DWC3_GTXTHRCFG_BURST,
					  DWC3_GTXTHRCFG_ENABLE | mask_insert(packets, DWC3_GTXTHRCFG_PACKETS) |
						  mask_insert(burst, DWC3_GTXTHRCFG_BURST));

	Kprintf("[dwc3] %s: after: bus %08lx tx %08lx user %08lx phy %08lx\n", __func__,
			(ULONG)mmio_read32(regs + DWC3_GSBUSCFG1), (ULONG)mmio_read32(regs + DWC3_GTXTHRCFG),
			(ULONG)mmio_read32(regs + DWC3_GUCTL1), (ULONG)mmio_read32(regs + DWC3_GUSB3PIPECTL));
}
