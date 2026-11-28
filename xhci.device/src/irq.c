// SPDX-License-Identifier: GPL-2.0-only
#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/gic400_protos.h>
#include <clib/bcmpcie_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#define GIC400_BASE_NAME unit->device->gic400Base
#include <proto/gic400.h>
#define BCMPCIE_BASE_NAME pcielibBase
#include <proto/bcmpcie.h>
#endif

#include <iomem.h>
#include <intserver.h>
#include <config.h>
#include <debug.h>
#ifdef PROFILE
#include <timing.h>
#endif
#include <libraries/openpci.h>
#include <libraries/pci_constants.h> /* PCI_IRQ_* flags */
#include <libraries/pci_irq.h>
#include <xhci/xhci.h>
#include <device.h>

#define XHCI_IRQ_ACK_MASK (STS_EINT | STS_FATAL | STS_PORT)

/* IMAN writes use the RsvdP bits captured at xhci_irq_start (iman_base has
 * IP/IE cleared).  IP is W1C: writing 1 always is a no-op when not pending,
 * a clear when it is — so both writes need no prior PCIe read. */
static inline void xhci_irq_disable_runtime(struct xhci_ctrl *ctrl)
{
	mmio_write32(ctrl->iman_base | IMAN_IP, &ctrl->ir_set->irq_pending); /* IE=0, clear IP */
}

static inline void xhci_irq_enable_runtime(struct xhci_ctrl *ctrl)
{
	mmio_write32(ctrl->iman_base | IMAN_IP | IMAN_IE, &ctrl->ir_set->irq_pending); /* IE=1, clear IP */
}

/*
 * The runtime gate: shut by the interrupt server, opened again by the unit
 * task once it has drained the event ring.
 *
 * MSI and MSI-X mask the vector at the PCIe root complex (MaskIntVector: a
 * register write inside the Pi) and leave the interrupter enabled; a message
 * the xHC sends meanwhile latches there and fires on unmask.  The xHC clears
 * IMAN.IP by itself once the message is out.
 * INTx, and the attach without PCI, gate the interrupter (IMAN.IE), which
 * deasserts the line - MaskIntVector on INTx is a config-space access and not
 * allowed from an interrupt server.
 */
static inline void xhci_irq_mask(struct XHCIUnit *unit)
{
	if (unit->msi_enabled && unit->xhci_ctrl->pci_dev)
	{
		struct Library *pcielibBase = unit->device->pcieBase;
		MaskIntVector(unit->xhci_ctrl->pci_dev, 0);
	}
	else
		xhci_irq_disable_runtime(unit->xhci_ctrl);
}

static inline void xhci_irq_unmask(struct XHCIUnit *unit)
{
	if (unit->msi_enabled && unit->xhci_ctrl->pci_dev)
	{
		struct Library *pcielibBase = unit->device->pcieBase;
		UnmaskIntVector(unit->xhci_ctrl->pci_dev, 0);
	}
	else
		xhci_irq_enable_runtime(unit->xhci_ctrl);
}

static inline void xhci_irq_update_cmd(struct xhci_ctrl *ctrl, BOOL enable)
{
	KprintfT("[xhci] %s: %s CMD_EIE | CMD_HSEIE\n", __func__, enable ? "enabling" : "disabling");
	u32 cmd = mmio_read32(&ctrl->hcor->or_usbcmd);
	if (enable)
		cmd |= (CMD_EIE | CMD_HSEIE);
	else
		cmd &= ~(CMD_EIE | CMD_HSEIE);
	mmio_write32(cmd, &ctrl->hcor->or_usbcmd);
}

#define RP1_APBS_MSIX_CFG_BASE 0xF2484008UL

static inline void rp1_msix_iack(struct XHCIUnit *unit)
{
	if (unit->bcm2712_mode && unit->msi_enabled && unit->irq_line >= 160 && unit->irq_line < 224)
	{
		volatile u32 *cfg = (volatile u32 *)(RP1_APBS_MSIX_CFG_BASE + 4UL * (ULONG)(unit->irq_line - 160));
		mmio_write32(0x0Du, cfg); /* ENABLE | IACK | IACK_EN */
	}
}

static EMU68_INTSERVER(xhci_int_isr)
ULONG xhci_int_isr(struct ExecBase *SysBase asm("a6"), struct XHCIUnit *unit asm("a1"),
                   ULONG vector asm("d0"))
{
	(void)vector;

	struct xhci_ctrl *ctrl = unit->xhci_ctrl;
	ULONG status = mmio_read32(&ctrl->hcor->or_usbsts) & XHCI_IRQ_ACK_MASK;

	/* Nothing flagged, so the xHC is not the one asserting: report
	 * not-handled (Z set) and let a shared line's chain walk continue. */
	if (!status)
	{
		rp1_msix_iack(unit);
		/* Ensure D0=0 is reloaded after MMIO write so Z=1 (not-handled) reaches Exec */
		ULONG zero;
		__asm__ volatile("moveq #0,%0" : "=d"(zero) :: "cc");
		return zero;
	}

	if (status & STS_FATAL)
	{
		Kprintf("[xhci] %s: fatal status interrupt (USBSTS=0x%08lx)\n", __func__, status);
	}

	/* Ack what was flagged, then shut the gate until the task has drained */
	mmio_write32(status & XHCI_IRQ_ACK_MASK, &ctrl->hcor->or_usbsts);
	xhci_irq_mask(unit);

#ifdef PROFILE
	/* XP_IRQ_TO_TASK start: overwritten (not accumulated) on coalesced IRQs,
	 * so the sample measures the LAST signal-to-pickup gap. */
	ctrl->irq_t0 = get_time();
#endif
	Signal(unit->task, 1UL << unit->irq_signal);

	return 1;
}

static inline void xhci_setup_isr(struct XHCIUnit *unit)
{
	unit->irq_isr.is_Node.ln_Type = NT_INTERRUPT;
	unit->irq_isr.is_Node.ln_Name = "xhci_isr";
	unit->irq_isr.is_Data = unit;
	unit->irq_isr.is_Code = (APTR)xhci_int_isr;
}

static inline void xhci_irq_start(struct xhci_ctrl *ctrl)
{
	ctrl->iman_base = mmio_read32(&ctrl->ir_set->irq_pending) & ~(IMAN_IP | IMAN_IE);
	xhci_irq_update_cmd(ctrl, TRUE);
	xhci_irq_enable_runtime(ctrl);
}

static inline void xhci_irq_stop(struct xhci_ctrl *ctrl)
{
	xhci_irq_disable_runtime(ctrl);
	xhci_irq_update_cmd(ctrl, FALSE);
}

void xhci_int_rearm(struct XHCIUnit *unit)
{
	if (unit->bcm2712_mode && !unit->msi_enabled)
		return;
	/* Events that arrived while the gate was shut raise the interrupt again */
	xhci_irq_unmask(unit);
	rp1_msix_iack(unit);
}

static s32 xhci_pci_int_enable(struct XHCIUnit *unit)
{
	struct xhci_ctrl *ctrl = unit->xhci_ctrl;
	struct Library *pcielibBase = unit->device->pcieBase;

	ULONG flags = PCI_IRQ_INTX;
	if (DEVICE_USE_MSI)
		flags |= PCI_IRQ_MSI;
	if (DEVICE_USE_MSIX)
		flags |= PCI_IRQ_MSIX;

	ULONG itype = 0;
	LONG rc = pci_irq_attach(pcielibBase, ctrl->pci_dev, &unit->irq_isr, flags, &itype);
	if (rc != 0)
	{
		Kprintf("[xhci] %s: interrupt attach failed: %s (%ld)\n", __func__,
				pcie_strerror(rc), rc);
		return -1;
	}

	unit->msi_enabled = (itype != PCI_IRQ_INTX);
	Kprintf("[xhci] %s: using %s\n", __func__,
			itype == PCI_IRQ_MSIX ? "MSI-X" : itype == PCI_IRQ_MSI ? "MSI"
																   : "INTx");

	return 0;
}

s32 xhci_int_enable(struct XHCIUnit *unit)
{
	xhci_setup_isr(unit);

	s32 result = 0;
	unit->msi_enabled = FALSE;
	if (unit->bcm2712_mode)
	{
		if (unit->device->gic400Base && unit->irq_line > 0)
		{
			result = AddIntServerEx((ULONG)unit->irq_line, 0x40, TRUE, &unit->irq_isr);
			if (result == 0)
			{
				unit->msi_enabled = TRUE;
				Kprintf("[xhci] %s: Pi 5 RP1 MIP0 MSI-X -> GIC IRQ %ld (unit %ld)\n",
						__func__, (LONG)unit->irq_line, unit->unitNumber);
				xhci_irq_start(unit->xhci_ctrl);
				rp1_msix_iack(unit);
				return 0;
			}
		}
		Kprintf("[xhci] %s: Pi 5 RP1 polled event mode (unit %ld)\n", __func__, unit->unitNumber);
		xhci_irq_start(unit->xhci_ctrl);
		return 0;
	}
	if (!unit->xhci_ctrl->pci_dev)
	{
		if (!unit->device->gic400Base)
			return -1;
		result = AddIntServerEx((ULONG)unit->irq_line, 0, FALSE, &unit->irq_isr);
	}
	else
		result = xhci_pci_int_enable(unit);

	xhci_irq_start(unit->xhci_ctrl);

	return result;
}

void xhci_int_shutdown(struct XHCIUnit *unit)
{
	if (!unit)
		return;

	struct Library *pcielibBase = unit->device->pcieBase;

	xhci_irq_stop(unit->xhci_ctrl);

	if (unit->bcm2712_mode)
	{
		if (unit->msi_enabled && unit->device->gic400Base && unit->irq_line > 0)
			RemIntServerEx((ULONG)unit->irq_line, &unit->irq_isr);
		return;
	}

	if (!unit->xhci_ctrl->pci_dev)
	{
		if (unit->device->gic400Base)
			RemIntServerEx((ULONG)unit->irq_line, &unit->irq_isr);
	}
	else
		pci_irq_detach(pcielibBase, unit->xhci_ctrl->pci_dev, &unit->irq_isr);
}
