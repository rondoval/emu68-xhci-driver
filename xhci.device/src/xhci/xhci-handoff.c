/* SPDX-License-Identifier: GPL-2.0-only */
/* PC firmware ownership transfer, from Intel xHCI 1.2 sections 4.22.1 and 7.1.
 * Written for this driver; no implementation from another project is used. */
#include <xhci/xhci-handoff.h>
#include <errors.h>
#include <iomem.h>
#include <timing.h>

#define XHCI_LEGACY_SUPPORT 1U
#define XHCI_BIOS_OWNED (1U << 16)
#define XHCI_OS_OWNED (1U << 24)
#define XHCI_HANDOFF_TIMEOUT_US 1000000U

s32 xhci_bios_handoff(const struct clock *clock, volatile u8 *base, u32 size)
{
	if (!base || size < 20 || size - 1 > (uintptr_t)-1 - (uintptr_t)base)
		return -EINVAL;

	u32 caps = mmio_read32(base + 16); /* HCCPARAMS1 */
	if (caps == 0xffffffffU)
		return -ENODEV;
	u32 offset = (caps >> 16) * 4U;
	while (offset)
	{
		if (offset < 32 || offset > size - 4)
			return -EINVAL;
		u32 value = mmio_read32(base + offset);
		if (value == 0xffffffffU)
			return -ENODEV;
		if ((value & 0xffU) == XHCI_LEGACY_SUPPORT)
		{
			if (offset > size - 8)
				return -EINVAL;
			/* Byte access preserves the BIOS semaphore, which firmware may
			 * change concurrently. Assert our semaphore even if BIOS is idle. */
			u8 owned = mmio_read8(base + offset + 3);
			mmio_write8((u8)(owned | 1U), base + offset + 3);
			u32 deadline = get_time(clock) + XHCI_HANDOFF_TIMEOUT_US;
			for (;;)
			{
				value = mmio_read32(base + offset);
				if (value == 0xffffffffU)
					return -ENODEV;
				if ((value & (XHCI_BIOS_OWNED | XHCI_OS_OWNED)) == XHCI_OS_OWNED)
					break;
				if (time_deadline_passed(get_time(clock), deadline))
					return -ETIMEDOUT;
			}
			/* USBLEGCTLSTS: disable the five SMI enables, preserve RsvdP,
			 * write zero to RsvdZ, acknowledge only observed RW1C status. */
			u32 control = mmio_read32(base + offset + 4);
			if (control == 0xffffffffU)
				return -ENODEV;
			mmio_write32(control & (0x7U << 29 | 0xe1feeU), base + offset + 4);
			return 0;
		}
		u32 next = ((value >> 8) & 0xffU) * 4U;
		if (!next)
			return 0;
		/* Relative links always advance; bounds prevent wrap and cycles. */
		if (next > size - offset)
			return -EINVAL;
		offset += next;
	}
	return 0; /* No legacy support capability. */
}
