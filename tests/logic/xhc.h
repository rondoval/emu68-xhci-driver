/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * xhc.h - a model of an xHCI controller and the devices on it (tests/README.md).
 *
 * It has what a controller has: its registers, and the bus. It takes the
 * commands and the transfers from the rings, follows their addresses as the
 * xHCI Specification 1.2 says, moves the data and posts the events. It knows
 * the offset between the bus and the 68k from the program that makes it, never
 * from the driver, so an address the driver gets wrong leads it astray.
 *
 * It works in xhc_run() alone. A write to a register reaches it through
 * registers.h.
 */
#ifndef XHCI_LOGIC_XHC_H
#define XHCI_LOGIC_XHC_H

#include <types.h>

#define XHC_REGISTER_BYTES 0x0c00u /* what BAR0 holds, up to the last doorbell */
#define XHC_OPERATIONAL 0x20u      /* where the operational registers start (CAPLENGTH) */

#define XHC_PORT_USB2 1u /* the root ports */
#define XHC_PORT_USB3 2u
#define XHC_PORT_USB3_OTHER 3u
#define XHC_SPEED_HIGH 3u /* 7.2.1, the default speed IDs */
#define XHC_SPEED_SUPER 4u

/* The data transfers since xhc_moved_clear(). */
struct XhcMoved
{
    ULONG transfers; /* TDs with a data buffer */
    ULONG buffers;   /* the TRBs they were made of */
    ULONG start;     /* the 68k address of the first one's first byte */
    ULONG bytes;     /* of all of them */
};

/* What a real controller would have gone wrong on. */
struct XhcFaults
{
    ULONG strays;  /* addresses that lead to no RAM the controller reaches */
    ULONG broken;  /* structures and buffers over a boundary, a TD handed over in part, or a command (USBCMD) while
                      the firmware runs the controller */
    ULONG spoiled; /* transfers to a device whose data was not xhc_pattern() */
    ULONG repeats; /* transfers whose first packet the other side took for one it had: only one side had started anew */
};

/* The USB Legacy Support Capability (7.1). */
struct XhcLegacy
{
    ULONG support; /* USBLEGSUP: who owns the controller */
    ULONG control; /* USBLEGCTLSTS: the firmware's interrupts */
};

void xhc_create(UBYTE *registers, bus_addr_t offset, BOOL wide);
void xhc_boot_firmware(BOOL releases); /* a PC's, which runs the controller until the driver asks for it, or never stops */
struct XhcLegacy xhc_legacy(void);
void xhc_reach(ULONG start, ULONG end, BOOL memory);
BOOL xhc_reaches(ULONG start, ULONG bytes);
BOOL xhc_run(void);
void xhc_write32(ULONG value, volatile __le32 *address);
void xhc_write8(UBYTE value, volatile UBYTE *address);

void xhc_plug(ULONG port, ULONG speed); /* a device on a root port, or none */
void xhc_break_link(ULONG port);        /* a USB 3 port's link fails */
BOOL xhc_end_reset(ULONG port, ULONG speed); /* a root port's reset ends, without a device for speed 0 */
ULONG xhc_resets(void);                 /* port resets the driver asked for */

/* What the devices send, and expect to be sent */
UBYTE xhc_pattern(ULONG position);
void xhc_answer(const UBYTE *data, ULONG bytes); /* the next transfer from a device brings this */
void xhc_stall(void);                            /* the next transfer is answered with a STALL */
void xhc_hold_devices(BOOL held);                /* the devices answer nothing yet */
void xhc_pause_devices(ULONG bytes);             /* they answer nothing more after so much data */
void xhc_hold_commands(BOOL held);               /* the next command does not end */
void xhc_refuse_configuration(void);             /* the next Configure Endpoint fails, there is no bandwidth */
void xhc_serve(ULONG intervals);                 /* let this many isochronous intervals pass */

const struct XhcMoved *xhc_moved(void);
void xhc_moved_clear(void);
const struct XhcFaults *xhc_faults(void);
ULONG xhc_slots(void); /* slots in use */
BOOL xhc_rung(ULONG slot, ULONG index); /* an endpoint's doorbell was rung, and it is not done */

#endif /* XHCI_LOGIC_XHC_H */
