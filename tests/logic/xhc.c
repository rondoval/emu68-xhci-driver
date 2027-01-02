// SPDX-License-Identifier: GPL-2.0-only
/*
 * xhc.c - the controller's side of the DMA (xhc.h). The section numbers are
 * those of the xHCI Specification 1.2b. Its layouts are written out here and
 * not taken from the driver's headers: the same model serves both xHCI drivers.
 */

#include <string.h>

#include <byteorder.h>

#include "xhc.h"

/* ---- The registers (5.3 to 5.6) ---- */

#define CAPLENGTH_VERSION 0x00u
#define HCSPARAMS1 0x04u
#define HCSPARAMS2 0x08u
#define HCCPARAMS1 0x10u
#define DBOFF 0x14u
#define RTSOFF 0x18u
#define USBCMD (XHC_OPERATIONAL + 0x00u)
#define USBSTS (XHC_OPERATIONAL + 0x04u)
#define PAGESIZE (XHC_OPERATIONAL + 0x08u)
#define CRCR (XHC_OPERATIONAL + 0x18u)
#define DCBAAP (XHC_OPERATIONAL + 0x30u)
#define PORTSC(port) (XHC_OPERATIONAL + PORTSC_OFFSET + PORT_BYTES * (port)) /* from 1 */
#define PORTSC_OFFSET 0x3f0u
#define PORT_BYTES 0x10u
#define CAPABILITIES 0x500u /* the extended ones (7) */
#define LAST_PROTOCOL (CAPABILITIES + 0x10u)
#define LEGACY_SUPPORT (CAPABILITIES + 0x20u) /* 7.1, with a PC's firmware */
#define LEGACY_CONTROL (LEGACY_SUPPORT + 0x04u)
#define RUNTIME 0x600u
#define MFINDEX (RUNTIME + 0x00u)
#define ERSTSZ (RUNTIME + 0x28u)
#define ERSTBA (RUNTIME + 0x30u)
#define ERDP (RUNTIME + 0x38u)
#define DOORBELLS 0x800u

#define XHCI_VERSION 0x0110u
#define SLOTS 8u
#define PORTS 3u               /* one of USB 2, two of USB 3 */
#define EVENT_SEGMENTS_LOG2 3u /* ERST Max */
#define SCRATCHPADS 2u
#define STREAMS_LOG2 3u        /* MaxPSASize: arrays of 2^(n+1) */

#define USBCMD_RUN 0x1u
#define USBCMD_RESET 0x2u
#define USBSTS_HALTED 0x1u
#define USBSTS_CLEARABLE 0x41cu /* the bits a 1 clears */
#define CRCR_CYCLE 0x1u
#define CRCR_ABORT 0x4u
#define CRCR_RUNNING 0x8u
#define PORTSC_CONNECTED 0x1u
#define PORTSC_ENABLED 0x2u
#define PORTSC_RESET 0x10u
#define PORTSC_LINK_MASK 0x1e0u
#define PORTSC_LINK_RX_DETECT 0xa0u
#define PORTSC_LINK_INACTIVE 0xc0u
#define PORTSC_LINK_RESUME 0x1e0u
#define PORTSC_POWER 0x200u
#define PORTSC_SPEED_SHIFT 10
#define PORTSC_WRITABLE 0x0e00c200u /* and not acted on: power, the indicator, the wake enables */
#define PORTSC_CONNECT_CHANGE 0x20000u
#define PORTSC_WARM_RESET_CHANGE 0x80000u
#define PORTSC_RESET_CHANGE 0x200000u
#define PORTSC_LINK_CHANGE 0x400000u
#define PORTSC_CHANGES 0xfe0000u /* a 1 clears them */
#define PORTSC_WARM_RESET 0x80000000u
#define MFINDEX_MASK 0x3fffu
#define LEGACY_ID 1u
#define LEGACY_LINK ((LEGACY_SUPPORT - LAST_PROTOCOL) / 4u << 8) /* the next capability pointer that leads to it */
#define LEGACY_FIRMWARE_OWNED 0x00010000u
#define LEGACY_OS_OWNED_BYTE (LEGACY_SUPPORT + 3u)
#define LEGACY_OS_OWNED 0x01u           /* in that byte */
#define LEGACY_RESERVED 0xa4540000u     /* some of the bits to preserve */
#define LEGACY_INTERRUPTS 0x0000e011u   /* what raises an SMI */
#define LEGACY_EVENTS 0xe0000000u       /* a 1 clears */
#define LEGACY_CONTROL_BOOTED 0xe00effffu /* all of those, and all the bits to preserve */
#define FRAME 8u /* microframes */

/* ---- What is in the RAM (6) ---- */

#define PAGE 4096u
#define SEGMENT_BOUNDARY 0x10000u /* 6.4.1: no buffer goes over one */
#define TRB_BYTES 16u
#define CONTEXT_WORDS 8u /* HCCPARAMS1.CSZ is 0 */
#define CONTEXT_BYTES 32u
#define CONTEXTS 32u     /* a slot's, and one for each endpoint */
#define LINKS_MAX 80u    /* more Link TRBs in a row than a ring has segments */
#define POINTER_MASK (~(bus_addr_t)0xfu)

#define TRB_CYCLE 0x1u
#define TRB_TOGGLE 0x2u /* a Link TRB's Toggle Cycle */
#define TRB_CHAIN 0x10u
#define TRB_IOC 0x20u
#define TRB_IMMEDIATE 0x40u
#define TRB_DECONFIGURE 0x200u       /* of a Configure Endpoint */
#define TRB_PRESERVE 0x200u         /* of a Reset Endpoint: TSP */
#define TRB_BLOCK_SET_ADDRESS 0x200u /* of an Address Device: BSR */
#define TRB_DEVICE_TO_HOST 0x10000u
#define TRB_TYPE(control) (((control) >> 10) & 0x3fu)
#define TRB_SLOT(control) ((control) >> 24)
#define TRB_ENDPOINT(control) (((control) >> 16) & 0x1fu)
#define TRB_LENGTH(status) ((status) & 0x1ffffu)

enum TrbType : ULONG
{
    TYPE_NORMAL = 1,
    TYPE_SETUP = 2,
    TYPE_DATA = 3,
    TYPE_STATUS = 4,
    TYPE_ISOCH = 5,
    TYPE_LINK = 6,
    TYPE_ENABLE_SLOT = 9,
    TYPE_DISABLE_SLOT = 10,
    TYPE_ADDRESS_DEVICE = 11,
    TYPE_CONFIGURE_ENDPOINT = 12,
    TYPE_EVALUATE_CONTEXT = 13,
    TYPE_RESET_ENDPOINT = 14,
    TYPE_STOP_ENDPOINT = 15,
    TYPE_SET_DEQUEUE = 16,
    TYPE_RESET_DEVICE = 17,
    TYPE_NO_OP_COMMAND = 23,
    TYPE_TRANSFER_EVENT = 32,
    TYPE_COMMAND_EVENT = 33,
    TYPE_PORT_EVENT = 34,
};

/* The requests a device's endpoints notice (USB 2.0 9.4): bmRequestType, and bRequest above it. */
#define REQUEST_CLEAR_FEATURE 0x0102u /* of an endpoint */
#define REQUEST_SET_CONFIGURATION 0x0900u
#define REQUEST_SET_INTERFACE 0x0b01u
#define FEATURE_ENDPOINT_HALT 0u

enum CompletionCode : ULONG
{
    CODE_SUCCESS = 1,
    CODE_TRB_ERROR = 5,
    CODE_STALL = 6,
    CODE_BANDWIDTH = 8,
    CODE_NO_SLOTS = 9,
    CODE_SLOT_NOT_ENABLED = 11,
    CODE_RING_UNDERRUN = 14,
    CODE_RING_OVERRUN = 15,
    CODE_CONTEXT_STATE = 19,
    CODE_COMMAND_RING_STOPPED = 24,
    CODE_COMMAND_ABORTED = 25,
    CODE_STOPPED = 26,
    CODE_STOPPED_INVALID_LENGTH = 27,
};

enum EndpointState : ULONG
{
    ENDPOINT_DISABLED = 0,
    ENDPOINT_RUNNING = 1,
    ENDPOINT_HALTED = 2,
    ENDPOINT_STOPPED = 3,
    ENDPOINT_STATE_MASK = 7,
};

enum EndpointType : ULONG
{
    ENDPOINT_ISOCH_OUT = 1,
    ENDPOINT_CONTROL = 4,
    ENDPOINT_ISOCH_IN = 5, /* and up: from the device */
};

enum SlotState : ULONG
{
    SLOT_DEFAULT = 1,
    SLOT_ADDRESSED = 2,
    SLOT_CONFIGURED = 3,
};

/* RAM the controller reaches, as 68k addresses. */
struct Region
{
    ULONG start; /* first byte */
    ULONG end;   /* one past the last */
    BOOL memory; /* there is memory; without it the addresses are only compared */
};

#define REGIONS_MAX 4u

/* A TRB, in the CPU's byte order. */
struct Trb
{
    bus_addr_t at;      /* where it is */
    bus_addr_t pointer; /* its first two words */
    ULONG status;       /* the third */
    ULONG control;      /* the fourth */
};

/* A ring as its consumer sees it. */
struct Ring
{
    bus_addr_t at; /* the next TRB */
    ULONG cycle;   /* the cycle bit of a TRB handed over */
};

struct Endpoint
{
    ULONG state;        /* an EndpointState */
    ULONG type;         /* an EndpointType */
    struct Ring ring;   /* without streams */
    bus_addr_t streams; /* the stream context array, 0 without streams */
    ULONG rung;         /* a bit for each stream whose doorbell was rung; bit 0 without streams */
    ULONG position;     /* bytes moved of the TD it is in the middle of, 0 between two */
    ULONG inTrb;        /* of them, those of the TRB it is at */
    BOOL advanced;      /* its data toggle or sequence number is past the start */
};

struct Slot
{
    BOOL enabled;
    struct Endpoint endpoints[CONTEXTS]; /* by Device Context Index; 0 is unused */
    bus_addr_t setup;                    /* the control transfer's setup packet, its first byte in the lowest bits */
    ULONG advanced;                      /* what the device has past the start, a bit for each Device Context Index */
};

static struct
{
    UBYTE *registers;
    bus_addr_t offset; /* a bus address less the 68k address of the same byte */
    BOOL wide;         /* it uses the high half of an address (HCCPARAMS1.AC64) */
    struct Region regions[REGIONS_MAX];
    ULONG regionCount;
    BOOL running;
    BOOL firmware;         /* a PC's firmware started it, and it has the capability for that */
    BOOL firmwareReleases; /* which gives it up when asked */

    struct Ring commands;
    BOOL commandsRunning; /* CRCR.CRR */
    BOOL commandsHeld;    /* the next command does not end */
    BOOL refuse;          /* the next Configure Endpoint fails */
    BOOL abort;           /* CRCR.CA was set */
    ULONG crcrLow;        /* the low half of the next pointer */

    struct Ring events; /* where the next one goes, and its cycle bit */
    ULONG eventsLeft;   /* in this segment */
    ULONG eventSegment;
    ULONG posted; /* events so far */

    struct Slot slots[SLOTS + 1u];
    BOOL warm[PORTS + 1u]; /* a port's reset is a warm one */
    ULONG resets;          /* port resets asked for */
    BOOL devicesHeld;
    ULONG bytesLeft;     /* data the devices still move before they are held, 0 for no limit */
    BOOL stall;          /* of the next transfer */
    const UBYTE *answer; /* of the next transfer from a device, or NULL */
    ULONG answerBytes;
    ULONG intervals; /* isochronous ones left to serve */

    struct XhcMoved moved;
    struct XhcFaults faults;
} xhc;

/* ---- RAM ---- */

/**
 * xhc_reach() - Let the controller reach some RAM.
 * @start: its first byte, a 68k address.
 * @end: one past its last.
 * @memory: there is memory; FALSE for made-up addresses, which are never touched.
 */
void xhc_reach(ULONG start, ULONG end, BOOL memory)
{
    if (xhc.regionCount < REGIONS_MAX)
        xhc.regions[xhc.regionCount++] = (struct Region){start, end, memory};
}

/**
 * find_region() - Find the region that holds some RAM.
 * @start: its first byte, a 68k address in 64 bits: a wrong bus address gives one past 4 GiB.
 * @bytes: its size.
 *
 * Return: the region, or NULL.
 */
static const struct Region *find_region(u64 start, ULONG bytes)
{
    for (ULONG i = 0; i < xhc.regionCount; i++)
        if (start >= xhc.regions[i].start && start + bytes <= xhc.regions[i].end)
            return &xhc.regions[i];
    return NULL;
}

/**
 * xhc_reaches() - Tell whether the controller reaches some RAM.
 * @start: its first byte, a 68k address.
 * @bytes: its size.
 *
 * Return: TRUE when it reaches all of it.
 */
BOOL xhc_reaches(ULONG start, ULONG bytes)
{
    return find_region(start, bytes) != NULL;
}

/**
 * region_of() - Find the RAM behind a bus address.
 * @address: set to its 68k address.
 * @bus: the bus address.
 * @bytes: how much the controller wants there.
 *
 * Return: the region that holds all of it, or NULL, counted as a stray.
 */
static const struct Region *region_of(ULONG *address, bus_addr_t bus, ULONG bytes)
{
    if (!xhc.wide)
        bus = (ULONG)bus;

    const struct Region *region = find_region(bus - xhc.offset, bytes);

    if (region == NULL)
        xhc.faults.strays++;
    *address = (ULONG)(bus - xhc.offset);
    return region;
}

/**
 * at() - The memory behind a bus address.
 * @bus: the bus address.
 * @bytes: how much the controller reads or writes there.
 *
 * Return: the 68k's pointer to it, or NULL where there is no memory.
 */
static APTR at(bus_addr_t bus, ULONG bytes)
{
    ULONG address;
    const struct Region *region = region_of(&address, bus, bytes);

    return region != NULL && region->memory ? (APTR)address : NULL;
}

/**
 * page_at() - The memory of a structure that has to lie in one page (table 6-1).
 * @bus: its bus address.
 * @bytes: its size.
 *
 * Return: as at().
 */
static __le32 *page_at(bus_addr_t bus, ULONG bytes)
{
    if (((ULONG)bus & (PAGE - 1u)) + bytes > PAGE)
        xhc.faults.broken++;
    return at(bus, bytes);
}

/**
 * read64() - Read an address out of a structure.
 * @words: its two words.
 *
 * Return: the address.
 */
static bus_addr_t read64(const volatile __le32 *words)
{
    return (bus_addr_t)le32(words[1]) << 32 | le32(words[0]);
}

/**
 * write64() - Write an address into a structure.
 * @words: its two words.
 * @value: the address.
 */
static void write64(volatile __le32 *words, bus_addr_t value)
{
    words[0] = le32((ULONG)value);
    words[1] = le32((ULONG)(value >> 32));
}

/* ---- Registers ---- */

/**
 * reg() - A register's memory.
 * @offset: where the register is.
 *
 * Return: the memory.
 */
static volatile __le32 *reg(ULONG offset)
{
    return (volatile __le32 *)(xhc.registers + offset);
}

/**
 * set_status() - Set or clear a bit of USBSTS.
 * @bit: the bit.
 * @on: what it becomes.
 */
static void set_status(ULONG bit, BOOL on)
{
    const ULONG status = le32(*reg(USBSTS)) & ~bit;

    *reg(USBSTS) = le32(on ? status | bit : status);
}

/**
 * set_commands_running() - Set or clear CRCR.CRR, the one bit of CRCR that can be read (5.4.5).
 * @running: what it becomes.
 */
static void set_commands_running(BOOL running)
{
    xhc.commandsRunning = running;
    write64(reg(CRCR), running ? CRCR_RUNNING : 0u);
}

/**
 * xhc_legacy() - Who owns the controller.
 *
 * Return: the two registers, 0 without the capability.
 */
struct XhcLegacy xhc_legacy(void)
{
    if (!xhc.firmware)
        return (struct XhcLegacy){0, 0};
    return (struct XhcLegacy){le32(*reg(LEGACY_SUPPORT)), le32(*reg(LEGACY_CONTROL))};
}

/**
 * set_legacy() - Give the controller the USB Legacy Support Capability, the last of its list.
 * @legacy: the two registers.
 */
static void set_legacy(const struct XhcLegacy *legacy)
{
    *reg(LAST_PROTOCOL) = le32(le32(*reg(LAST_PROTOCOL)) | LEGACY_LINK);
    *reg(LEGACY_SUPPORT) = le32(legacy->support);
    *reg(LEGACY_CONTROL) = le32(legacy->control);
}

/**
 * reset() - What a new controller has, and one after USBCMD.HCRST.
 */
static void reset(void)
{
    static const ULONG values[][2] = {
        {CAPLENGTH_VERSION, XHCI_VERSION << 16 | XHC_OPERATIONAL},
        {HCSPARAMS1, PORTS << 24 | 1u << 8 | SLOTS},
        {HCSPARAMS2, SCRATCHPADS << 27 | EVENT_SEGMENTS_LOG2 << 4},
        {HCCPARAMS1, (CAPABILITIES / 4u) << 16 | STREAMS_LOG2 << 12},
        {DBOFF, DOORBELLS},
        {RTSOFF, RUNTIME},
        {USBSTS, USBSTS_HALTED},
        {PAGESIZE, 1},
        /* 7.2: port 1 is a USB 2 one, ports 2 and 3 are USB 3 ones */
        {CAPABILITIES + 0x00u, 0x02000000u | (0x10u / 4u) << 8 | 2u},
        {CAPABILITIES + 0x08u, 1u << 8 | 1u},
        {CAPABILITIES + 0x10u, 0x03000000u | 2u},
        {CAPABILITIES + 0x18u, 2u << 8 | 2u},
    };

    const struct XhcLegacy legacy = xhc_legacy(); /* 4.22.1: HCRST leaves it as it is */

    memset(xhc.registers, 0, XHC_REGISTER_BYTES);
    for (ULONG i = 0; i < sizeof(values) / sizeof(values[0]); i++)
        *reg(values[i][0]) = le32(values[i][1]);
    if (xhc.wide)
        *reg(HCCPARAMS1) = le32(le32(*reg(HCCPARAMS1)) | 1u);
    if (xhc.firmware)
        set_legacy(&legacy);
    memset(xhc.slots, 0, sizeof(xhc.slots));
    xhc.running = FALSE;
    xhc.commandsRunning = FALSE;
    xhc.abort = FALSE;
}

/**
 * xhc_create() - Make a controller that was just switched on.
 * @registers: its BAR0, XHC_REGISTER_BYTES of memory.
 * @offset: how much higher the bus has the 68k's RAM.
 * @wide: it can use 64-bit addresses.
 */
void xhc_create(UBYTE *registers, bus_addr_t offset, BOOL wide)
{
    memset(&xhc, 0, sizeof(xhc));
    xhc.registers = registers;
    xhc.offset = offset;
    xhc.wide = wide;
    reset();
}

/**
 * xhc_boot_firmware() - A PC's firmware has started the controller before the driver comes.
 * @releases: it stops when it is asked to; FALSE for one that never does.
 */
void xhc_boot_firmware(BOOL releases)
{
    xhc.firmware = TRUE;
    xhc.firmwareReleases = releases;
    set_legacy(&(struct XhcLegacy){LEGACY_RESERVED | LEGACY_FIRMWARE_OWNED | LEGACY_ID, LEGACY_CONTROL_BOOTED});
}

/* ---- The event ring (4.9.4) ---- */

/**
 * event_segment() - Read an entry of the Event Ring Segment Table (6.5).
 * @index: which.
 * @size: set to its TRBs.
 *
 * Return: the segment's bus address.
 */
static bus_addr_t event_segment(ULONG index, ULONG *size)
{
    const __le32 *entry = at(read64(reg(ERSTBA)) + index * TRB_BYTES, TRB_BYTES);

    *size = entry != NULL ? le32(entry[2]) & 0xffffu : 0;
    return entry != NULL ? read64(entry) : 0;
}

/**
 * enter_event_segment() - Go on with the events in a segment.
 * @index: which.
 */
static void enter_event_segment(ULONG index)
{
    xhc.eventSegment = index;
    xhc.events.at = event_segment(index, &xhc.eventsLeft);
}

/**
 * check_event_dequeue() - Look whether ERDP points into the event ring; anywhere else the
 * controller would never take the ring for empty.
 */
static void check_event_dequeue(void)
{
    const bus_addr_t dequeue = read64(reg(ERDP)) & POINTER_MASK;
    const ULONG segments = le32(*reg(ERSTSZ));

    for (ULONG i = 0; i < segments; i++)
    {
        ULONG size;
        const bus_addr_t start = event_segment(i, &size);

        if (dequeue >= start && dequeue < start + size * TRB_BYTES)
            return;
    }
    xhc.faults.strays++;
}

/**
 * post() - Post an event.
 * @pointer: its first two words.
 * @status: the third.
 * @control: the fourth, without the cycle bit.
 */
static void post(bus_addr_t pointer, ULONG status, ULONG control)
{
    volatile __le32 *event = at(xhc.events.at, TRB_BYTES);

    if (event == NULL)
        return;
    write64(event, pointer);
    event[2] = le32(status);
    event[3] = le32(control | xhc.events.cycle);
    xhc.posted++;
    xhc.events.at += TRB_BYTES;
    if (--xhc.eventsLeft != 0)
        return;

    const BOOL wraps = xhc.eventSegment + 1u == le32(*reg(ERSTSZ));
    xhc.events.cycle ^= wraps ? TRB_CYCLE : 0u;
    enter_event_segment(wraps ? 0 : xhc.eventSegment + 1u);
}

/**
 * post_transfer() - Post a Transfer Event (6.4.2.1).
 * @slot: the device's slot.
 * @endpoint: the Device Context Index.
 * @trb: the bus address of the TRB it is about.
 * @code: how that ended.
 * @left: bytes not moved.
 */
static void post_transfer(ULONG slot, ULONG endpoint, bus_addr_t trb, ULONG code, ULONG left)
{
    post(trb, code << 24 | left, slot << 24 | endpoint << 16 | TYPE_TRANSFER_EVENT << 10);
}

/**
 * change_port() - Give PORTSC a new value, and post a Port Status Change Event (6.4.2.3) for the first change bit
 * that is set: with one set before there is none (4.19.2).
 * @port: the port.
 * @state: the value.
 */
static void change_port(ULONG port, ULONG state)
{
    const ULONG before = le32(*reg(PORTSC(port)));

    *reg(PORTSC(port)) = le32(state);
    if (state & PORTSC_CHANGES && !(before & PORTSC_CHANGES))
        post(port << 24, CODE_SUCCESS << 24, TYPE_PORT_EVENT << 10);
}

/* ---- Rings ---- */

/**
 * read_trb() - Read the TRB a ring is at.
 * @ring: the ring.
 * @trb: filled in.
 *
 * Return: FALSE when it was not handed over yet, or there is no RAM.
 */
static BOOL read_trb(const struct Ring *ring, struct Trb *trb)
{
    const volatile __le32 *words = at(ring->at, TRB_BYTES);

    if (words == NULL)
        return FALSE;
    *trb = (struct Trb){ring->at, read64(words), le32(words[2]), le32(words[3])};
    return (trb->control & TRB_CYCLE) == ring->cycle;
}

/**
 * fetch() - Read the next TRB, over the Link TRBs in front of it (4.11.5.1).
 * @ring: the ring, left at the TRB.
 * @trb: filled in.
 *
 * Return: FALSE when there is none.
 */
static BOOL fetch(struct Ring *ring, struct Trb *trb)
{
    for (ULONG links = 0; links < LINKS_MAX; links++)
    {
        if (!read_trb(ring, trb))
            return FALSE;
        if (TRB_TYPE(trb->control) != TYPE_LINK)
            return TRUE;
        ring->at = trb->pointer & POINTER_MASK;
        if (trb->control & TRB_TOGGLE)
            ring->cycle ^= TRB_CYCLE;
    }
    xhc.faults.broken++;
    return FALSE;
}

/* ---- Contexts (6.2) ---- */

/**
 * output_context() - A context of a slot's Output Device Context.
 * @slot: the slot.
 * @index: 0 the slot's own, else an endpoint's.
 *
 * Return: its words, or NULL.
 */
static __le32 *output_context(ULONG slot, ULONG index)
{
    const __le32 *entry = at(read64(reg(DCBAAP)) + slot * sizeof(bus_addr_t), sizeof(bus_addr_t));

    if (entry == NULL)
        return NULL;

    __le32 *contexts = page_at(read64(entry), CONTEXTS * CONTEXT_BYTES);
    return contexts != NULL ? contexts + index * CONTEXT_WORDS : NULL;
}

/**
 * set_slot_state() - Write a slot's state and address.
 * @slot: the slot.
 * @state: the SlotState.
 */
static void set_slot_state(ULONG slot, ULONG state)
{
    __le32 *context = output_context(slot, 0);

    if (context != NULL)
        context[3] = le32(state << 27 | (state >= SLOT_ADDRESSED ? slot : 0u));
}

/**
 * set_endpoint_state() - Change an endpoint's state, in its Output Endpoint Context too.
 * @slot: its slot.
 * @index: its Device Context Index.
 * @state: the EndpointState.
 */
static void set_endpoint_state(ULONG slot, ULONG index, ULONG state)
{
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];
    __le32 *context = output_context(slot, index);

    endpoint->state = state;
    if (context == NULL)
        return;
    context[0] = le32((le32(context[0]) & ~(ULONG)ENDPOINT_STATE_MASK) | state);
    if (endpoint->streams == 0)
        write64(&context[2], endpoint->ring.at | endpoint->ring.cycle);
}

/**
 * add_endpoint() - Take an endpoint from an Input Context.
 * @slot: its slot.
 * @index: its Device Context Index.
 * @input: its Input Endpoint Context.
 */
static void add_endpoint(ULONG slot, ULONG index, const __le32 *input)
{
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];
    __le32 *output = output_context(slot, index);
    const ULONG streams = le32(input[0]) >> 10 & 0x1fu; /* MaxPStreams */
    const bus_addr_t pointer = read64(&input[2]);

    if (output == NULL)
        return;
    memcpy(output, input, CONTEXT_BYTES);
    memset(endpoint, 0, sizeof(*endpoint));
    endpoint->type = le32(input[1]) >> 3 & 7u;
    if (streams == 0)
        endpoint->ring = (struct Ring){pointer & POINTER_MASK, (ULONG)pointer & TRB_CYCLE};
    else
        endpoint->streams = pointer & POINTER_MASK;
    (void)at(pointer & POINTER_MASK, streams == 0 ? TRB_BYTES : TRB_BYTES << (streams + 1u));
    set_endpoint_state(slot, index, ENDPOINT_RUNNING);
}

/**
 * drop_endpoint() - Disable an endpoint.
 * @slot: its slot.
 * @index: its Device Context Index.
 */
static void drop_endpoint(ULONG slot, ULONG index)
{
    __le32 *output = output_context(slot, index);

    memset(&xhc.slots[slot].endpoints[index], 0, sizeof(struct Endpoint));
    if (output != NULL)
        memset(output, 0, CONTEXT_BYTES);
}

/* ---- Commands (4.6) ---- */

/**
 * input_context() - A command's Input Context.
 * @trb: the command.
 *
 * Return: the Input Control Context, with the slot's context after it, or NULL.
 */
static const __le32 *input_context(const struct Trb *trb)
{
    return page_at(trb->pointer & POINTER_MASK, (CONTEXTS + 1u) * CONTEXT_BYTES);
}

/**
 * enable_slot() - Enable Slot (4.6.3).
 *
 * Return: the slot, or 0.
 */
static ULONG enable_slot(void)
{
    for (ULONG slot = 1; slot <= SLOTS; slot++)
    {
        if (xhc.slots[slot].enabled)
            continue;
        xhc.slots[slot].enabled = TRUE;
        return slot;
    }
    return 0;
}

/**
 * disable_slot() - Disable Slot (4.6.4).
 * @trb: unused.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG disable_slot(const struct Trb *trb, ULONG slot)
{
    (void)trb;
    memset(&xhc.slots[slot], 0, sizeof(xhc.slots[slot]));
    return CODE_SUCCESS;
}

/**
 * address_device() - Address Device (4.6.5). With BSR set the device stays at address 0.
 * @trb: the command.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG address_device(const struct Trb *trb, ULONG slot)
{
    const __le32 *input = input_context(trb);
    __le32 *output = output_context(slot, 0);

    if (input == NULL || output == NULL || (le32(input[1]) & 3u) != 3u)
        return CODE_TRB_ERROR;
    memcpy(output, input + CONTEXT_WORDS, CONTEXT_BYTES);
    add_endpoint(slot, 1, input + 2u * CONTEXT_WORDS);
    set_slot_state(slot, trb->control & TRB_BLOCK_SET_ADDRESS ? SLOT_DEFAULT : SLOT_ADDRESSED);
    return CODE_SUCCESS;
}

/**
 * drop_all() - Disable every endpoint but the control one.
 * @slot: the slot.
 */
static void drop_all(ULONG slot)
{
    for (ULONG index = 2; index < CONTEXTS; index++)
        drop_endpoint(slot, index);
}

/**
 * configure_endpoint() - Configure Endpoint (4.6.6).
 * @trb: the command.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG configure_endpoint(const struct Trb *trb, ULONG slot)
{
    const __le32 *input = input_context(trb);

    if (trb->control & TRB_DECONFIGURE)
    {
        drop_all(slot);
        set_slot_state(slot, SLOT_ADDRESSED);
        return CODE_SUCCESS;
    }
    if (input == NULL)
        return CODE_TRB_ERROR;
    if (xhc.refuse)
    {
        xhc.refuse = FALSE;
        return CODE_BANDWIDTH; /* nothing has changed */
    }
    for (ULONG index = 2; index < CONTEXTS; index++)
    {
        if (le32(input[0]) & 1u << index)
            drop_endpoint(slot, index);
        if (le32(input[1]) & 1u << index)
            add_endpoint(slot, index, input + (index + 1u) * CONTEXT_WORDS);
    }
    set_slot_state(slot, SLOT_CONFIGURED);
    return CODE_SUCCESS;
}

/**
 * evaluate_context() - Evaluate Context (4.6.7): the control endpoint's packet size.
 * @trb: the command.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG evaluate_context(const struct Trb *trb, ULONG slot)
{
    const __le32 *input = input_context(trb);
    __le32 *output = output_context(slot, 1);

    if (input == NULL || output == NULL)
        return CODE_TRB_ERROR;
    if (le32(input[1]) & 2u)
        output[1] = input[2u * CONTEXT_WORDS + 1u];
    return CODE_SUCCESS;
}

/**
 * reset_endpoint() - Reset Endpoint (4.6.8).
 * @trb: the command.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG reset_endpoint(const struct Trb *trb, ULONG slot)
{
    const ULONG index = TRB_ENDPOINT(trb->control);

    if (xhc.slots[slot].endpoints[index].state != ENDPOINT_HALTED)
        return CODE_CONTEXT_STATE;
    if (!(trb->control & TRB_PRESERVE))
        xhc.slots[slot].endpoints[index].advanced = FALSE;
    set_endpoint_state(slot, index, ENDPOINT_STOPPED);
    return CODE_SUCCESS;
}

/**
 * post_stopped() - Post the event that tells where an endpoint stopped (4.6.9): between two TDs, or in the middle of
 * one, with what is left of the TRB.
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 */
static void post_stopped(ULONG slot, ULONG index)
{
    const struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];
    struct Trb trb;

    if (endpoint->position != 0 && read_trb(&endpoint->ring, &trb))
        post_transfer(slot, index, trb.at, CODE_STOPPED, TRB_LENGTH(trb.status) - endpoint->inTrb);
    else
        post_transfer(slot, index, endpoint->ring.at, CODE_STOPPED_INVALID_LENGTH, 0);
}

/**
 * stop_endpoint() - Stop Endpoint (4.6.9). It goes on from there when its doorbell rings.
 * @trb: the command.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG stop_endpoint(const struct Trb *trb, ULONG slot)
{
    const ULONG index = TRB_ENDPOINT(trb->control);
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];

    if (endpoint->state != ENDPOINT_RUNNING)
        return CODE_CONTEXT_STATE;
    endpoint->rung = 0;
    set_endpoint_state(slot, index, ENDPOINT_STOPPED);
    if (endpoint->streams == 0)
        post_stopped(slot, index);
    return CODE_SUCCESS;
}

/**
 * set_dequeue() - Set TR Dequeue Pointer (4.6.10). A TD the endpoint was in the middle of is forgotten.
 * @trb: the command.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG set_dequeue(const struct Trb *trb, ULONG slot)
{
    const ULONG index = TRB_ENDPOINT(trb->control);
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];

    if (endpoint->state != ENDPOINT_STOPPED)
        return CODE_CONTEXT_STATE;
    (void)at(trb->pointer & POINTER_MASK, TRB_BYTES);
    if (endpoint->streams != 0)
    {
        __le32 *context = at(endpoint->streams + (trb->status >> 16) * TRB_BYTES, TRB_BYTES);

        if (context != NULL)
            write64(context, trb->pointer);
        return CODE_SUCCESS;
    }
    endpoint->ring = (struct Ring){trb->pointer & POINTER_MASK, (ULONG)trb->pointer & TRB_CYCLE};
    endpoint->position = 0;
    endpoint->inTrb = 0;
    set_endpoint_state(slot, index, ENDPOINT_STOPPED);
    return CODE_SUCCESS;
}

/**
 * reset_device() - Reset Device (4.6.11).
 * @trb: unused.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG reset_device(const struct Trb *trb, ULONG slot)
{
    (void)trb;
    drop_all(slot);
    xhc.slots[slot].advanced = 0;
    set_slot_state(slot, SLOT_DEFAULT);
    return CODE_SUCCESS;
}

typedef ULONG (*Command)(const struct Trb *trb, ULONG slot);

static const Command commands[] = {
    [TYPE_DISABLE_SLOT] = disable_slot,
    [TYPE_ADDRESS_DEVICE] = address_device,
    [TYPE_CONFIGURE_ENDPOINT] = configure_endpoint,
    [TYPE_EVALUATE_CONTEXT] = evaluate_context,
    [TYPE_RESET_ENDPOINT] = reset_endpoint,
    [TYPE_STOP_ENDPOINT] = stop_endpoint,
    [TYPE_SET_DEQUEUE] = set_dequeue,
    [TYPE_RESET_DEVICE] = reset_device,
};

/**
 * execute() - Execute a command that names a slot.
 * @trb: the command.
 * @slot: the slot.
 *
 * Return: the completion code.
 */
static ULONG execute(const struct Trb *trb, ULONG slot)
{
    const ULONG type = TRB_TYPE(trb->control);

    if (type >= sizeof(commands) / sizeof(commands[0]) || commands[type] == NULL)
        return CODE_TRB_ERROR;
    if (slot == 0 || slot > SLOTS || !xhc.slots[slot].enabled)
        return CODE_SLOT_NOT_ENABLED;
    return commands[type](trb, slot);
}

/**
 * post_command() - Post a Command Completion Event (6.4.2.2).
 * @trb: the command's bus address.
 * @code: how it ended.
 * @slot: its slot.
 */
static void post_command(bus_addr_t trb, ULONG code, ULONG slot)
{
    post(trb, code << 24, slot << 24 | TYPE_COMMAND_EVENT << 10);
}

/**
 * run_command() - Execute the command the ring is at.
 * @trb: the command.
 */
static void run_command(const struct Trb *trb)
{
    ULONG slot = TRB_SLOT(trb->control);
    ULONG code = CODE_SUCCESS;

    if (TRB_TYPE(trb->control) == TYPE_ENABLE_SLOT)
    {
        slot = enable_slot();
        code = slot != 0 ? CODE_SUCCESS : CODE_NO_SLOTS;
    }
    else if (TRB_TYPE(trb->control) != TYPE_NO_OP_COMMAND)
        code = execute(trb, slot);
    xhc.commands.at += TRB_BYTES;
    post_command(trb->at, code, slot);
}

/**
 * abort_command() - Command Abort (4.6.1.2): end the command that hangs, and stop the ring.
 */
static void abort_command(void)
{
    struct Trb trb;

    xhc.abort = FALSE;
    xhc.commandsHeld = FALSE;
    if (fetch(&xhc.commands, &trb))
    {
        xhc.commands.at += TRB_BYTES;
        post_command(trb.at, CODE_COMMAND_ABORTED, TRB_SLOT(trb.control));
    }
    post_command(xhc.commands.at, CODE_COMMAND_RING_STOPPED, 0);
    set_commands_running(FALSE);
}

/**
 * run_commands() - Execute what is on the command ring.
 */
static void run_commands(void)
{
    struct Trb trb;

    if (xhc.abort)
        abort_command();
    while (xhc.commandsRunning && !xhc.commandsHeld && fetch(&xhc.commands, &trb))
        run_command(&trb);
}

/* ---- Transfers (4.11) ---- */

/**
 * xhc_pattern() - The data a device sends, and expects to be sent.
 * @position: the byte's place in the transfer.
 *
 * Return: the byte.
 */
UBYTE xhc_pattern(ULONG position)
{
    return (UBYTE)(position * 7u + (position >> 8) + 3u);
}

/**
 * from_device() - Write what a device sends.
 * @buffer: where to.
 * @position: its first byte's place in the transfer.
 * @bytes: how much.
 */
static void from_device(UBYTE *buffer, ULONG position, ULONG bytes)
{
    for (ULONG i = 0; i < bytes; i++)
    {
        const ULONG place = position + i;

        buffer[i] = xhc.answer != NULL && place < xhc.answerBytes ? xhc.answer[place] : xhc_pattern(place);
    }
}

/**
 * to_device() - Look at what a device is sent.
 * @buffer: where it is.
 * @position: its first byte's place in the transfer.
 * @bytes: how much.
 *
 * Return: TRUE when it is the pattern.
 */
static BOOL to_device(const UBYTE *buffer, ULONG position, ULONG bytes)
{
    for (ULONG i = 0; i < bytes; i++)
        if (buffer[i] != xhc_pattern(position + i))
            return FALSE;
    return TRUE;
}

/**
 * take_bytes() - See how much of some data the devices move; behind the last they were to move they are held.
 * @bytes: how much there is.
 *
 * Return: how much moves now.
 */
static ULONG take_bytes(ULONG bytes)
{
    if (xhc.bytesLeft == 0)
        return bytes;
    if (bytes > xhc.bytesLeft)
        bytes = xhc.bytesLeft;
    xhc.bytesLeft -= bytes;
    if (xhc.bytesLeft == 0)
        xhc.devicesHeld = TRUE;
    return bytes;
}

/**
 * move() - Move the data of one TRB, or what is left of it.
 * @trb: the TRB.
 * @incoming: from the device.
 * @position: the place in the transfer of the next byte.
 * @done: the bytes of the TRB that have moved already.
 *
 * Return: the bytes that moved now; less than are left when the device went quiet.
 */
static ULONG move(const struct Trb *trb, BOOL incoming, ULONG position, ULONG done)
{
    const ULONG length = TRB_LENGTH(trb->status);
    ULONG address;

    if (done == 0)
        xhc.moved.buffers++;
    if (length == 0 || trb->control & TRB_IMMEDIATE)
        return length; /* 6.4.1: the pointer means nothing */
    if (((ULONG)trb->pointer & (SEGMENT_BOUNDARY - 1u)) + length > SEGMENT_BOUNDARY)
        xhc.faults.broken++;

    const struct Region *region = region_of(&address, trb->pointer, length);
    const ULONG bytes = take_bytes(length - done);
    address += done;
    if (xhc.moved.bytes == 0)
        xhc.moved.start = address;
    xhc.moved.bytes += bytes;
    if (region == NULL || !region->memory)
        return bytes;
    if (incoming)
        from_device((UBYTE *)address, position, bytes);
    else if (!to_device((const UBYTE *)address, position, bytes))
        xhc.faults.spoiled++;
    return bytes;
}

/**
 * is_data() - Tell a TRB with a data buffer.
 * @type: its type.
 *
 * Return: TRUE for one.
 */
static BOOL is_data(ULONG type)
{
    return type == TYPE_NORMAL || type == TYPE_DATA || type == TYPE_ISOCH;
}

/**
 * is_incoming() - Tell which way a TRB's data goes.
 * @endpoint: its endpoint.
 * @trb: the TD's first TRB.
 *
 * Return: TRUE from the device.
 */
static BOOL is_incoming(const struct Endpoint *endpoint, const struct Trb *trb)
{
    if (endpoint->type == ENDPOINT_CONTROL)
        return (trb->control & TRB_DEVICE_TO_HOST) != 0;
    return endpoint->type >= ENDPOINT_ISOCH_IN;
}

/**
 * stalls() - Answer a TRB with the STALL that was asked for (4.10.2.1).
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 * @trb: the TRB.
 *
 * Return: TRUE when it did, and the endpoint is Halted.
 */
static BOOL stalls(ULONG slot, ULONG index, const struct Trb *trb)
{
    const ULONG type = TRB_TYPE(trb->control);

    if (!xhc.stall || (!is_data(type) && type != TYPE_STATUS))
        return FALSE;
    xhc.stall = FALSE;
    xhc.slots[slot].endpoints[index].rung = 0;
    set_endpoint_state(slot, index, ENDPOINT_HALTED);
    post_transfer(slot, index, trb->at, CODE_STALL, TRB_LENGTH(trb->status));
    return TRUE;
}

/**
 * is_isoch() - Tell an isochronous endpoint.
 * @endpoint: the endpoint.
 *
 * Return: TRUE for one.
 */
static BOOL is_isoch(const struct Endpoint *endpoint)
{
    return endpoint->type == ENDPOINT_ISOCH_IN || endpoint->type == ENDPOINT_ISOCH_OUT;
}

/**
 * carry_out() - The device carries out a control transfer's request (USB 2.0 9.4), as far as its endpoints notice.
 * @slot: the device's slot.
 */
static void carry_out(ULONG slot)
{
    struct Slot *device = &xhc.slots[slot];
    const ULONG request = (ULONG)device->setup & 0xffffu;
    const ULONG value = (ULONG)device->setup >> 16;
    const ULONG address = (ULONG)(device->setup >> 32) & 0xffffu;

    if (request == REQUEST_SET_CONFIGURATION || request == REQUEST_SET_INTERFACE)
        device->advanced = 0;
    else if (request == REQUEST_CLEAR_FEATURE && value == FEATURE_ENDPOINT_HALT)
        device->advanced &= ~(1u << ((address & 0xfu) * 2u + (address >> 7 & 1u)));
}

/**
 * advance() - Move an endpoint's data toggle or sequence number on, on both sides (USB 2.0 8.6).
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 *
 * When only one side has started anew, the first packet passes for one the other has had, and is dropped.
 */
static void advance(ULONG slot, ULONG index)
{
    struct Slot *device = &xhc.slots[slot];
    struct Endpoint *endpoint = &device->endpoints[index];

    if (endpoint->type == ENDPOINT_CONTROL || is_isoch(endpoint) || endpoint->streams != 0)
        return;
    if (endpoint->advanced != ((device->advanced & 1u << index) != 0))
        xhc.faults.repeats++;
    endpoint->advanced = TRUE;
    device->advanced |= 1u << index;
}

/**
 * enter_td() - Start a TD, or go on with the one the endpoint is in the middle of.
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 * @data: the TD has data.
 *
 * Return: the bytes of it that have moved already.
 */
static ULONG enter_td(ULONG slot, ULONG index, BOOL data)
{
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];
    const ULONG position = endpoint->position;

    endpoint->position = 0;
    if (data && position == 0)
    {
        xhc.moved.transfers++;
        advance(slot, index);
    }
    return position;
}

/**
 * move_trb() - Move a TRB's data for the TD an endpoint is in.
 * @endpoint: the endpoint; left in the middle of the TRB when the device went quiet there.
 * @trb: the TRB.
 * @incoming: from the device.
 * @position: the bytes of the TD that have moved; brought up to date.
 *
 * Return: FALSE when some of the TRB's data is left.
 */
static BOOL move_trb(struct Endpoint *endpoint, const struct Trb *trb, BOOL incoming, ULONG *position)
{
    const ULONG done = endpoint->inTrb;
    const ULONG bytes = move(trb, incoming, *position, done);

    *position += bytes;
    if (done + bytes < TRB_LENGTH(trb->status))
    {
        endpoint->inTrb = done + bytes;
        endpoint->position = *position;
        return FALSE;
    }
    endpoint->inTrb = 0;
    return TRUE;
}

/**
 * run_trb() - Execute one TRB of a transfer.
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 * @trb: the TRB.
 * @incoming: from the device.
 * @position: the bytes of the TD that have moved; brought up to date.
 *
 * Return: FALSE when the endpoint halted on it, or its device went quiet in the middle.
 */
static BOOL run_trb(ULONG slot, ULONG index, const struct Trb *trb, BOOL incoming, ULONG *position)
{
    const ULONG type = TRB_TYPE(trb->control);

    if (stalls(slot, index, trb))
        return FALSE;
    if (type == TYPE_SETUP)
        xhc.slots[slot].setup = trb->pointer;
    else if (type == TYPE_STATUS)
        carry_out(slot);
    return !is_data(type) || move_trb(&xhc.slots[slot].endpoints[index], trb, incoming, position);
}

/**
 * run_td() - Execute the TD a ring is at, or what is left of it.
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 * @ring: the ring, left behind the TD.
 * @first: the TD's first TRB; the next one when the endpoint is in the middle of it.
 *
 * Return: FALSE when the endpoint halted on it, or its device went quiet in the middle.
 */
static BOOL run_td(ULONG slot, ULONG index, struct Ring *ring, const struct Trb *first)
{
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];
    const BOOL incoming = is_incoming(endpoint, first);
    const BOOL data = is_data(TRB_TYPE(first->control));
    struct Trb trb = *first;
    ULONG position = enter_td(slot, index, data);

    for (;;)
    {
        if (!run_trb(slot, index, &trb, incoming, &position))
            return FALSE;
        ring->at += TRB_BYTES;
        if (trb.control & TRB_IOC)
            post_transfer(slot, index, trb.at, CODE_SUCCESS, 0);
        if (!(trb.control & TRB_CHAIN))
            break;
        if (!fetch(ring, &trb))
        {
            xhc.faults.broken++; /* the driver hands a TD's first TRB over last */
            break;
        }
        if (xhc.devicesHeld)
        {
            endpoint->position = position;
            return FALSE;
        }
    }
    if (data && incoming)
        xhc.answer = NULL;
    return TRUE;
}

/**
 * serve_interval() - Serve an isochronous endpoint in one interval (4.10.3.1).
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 */
static void serve_interval(ULONG slot, ULONG index)
{
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];
    struct Trb trb;

    if (!is_isoch(endpoint) || endpoint->state != ENDPOINT_RUNNING || endpoint->rung == 0)
        return;
    if (fetch(&endpoint->ring, &trb))
    {
        run_td(slot, index, &endpoint->ring, &trb);
        return;
    }
    endpoint->rung = 0; /* it waits for the next doorbell */
    post_transfer(slot, index, endpoint->ring.at,
                  endpoint->type == ENDPOINT_ISOCH_IN ? CODE_RING_OVERRUN : CODE_RING_UNDERRUN, 0);
}

/**
 * run_ring() - Execute the TDs on a ring, as long as the devices answer.
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 * @ring: the ring.
 */
static void run_ring(ULONG slot, ULONG index, struct Ring *ring)
{
    struct Trb trb;

    while (!xhc.devicesHeld && fetch(ring, &trb))
        if (!run_td(slot, index, ring, &trb))
            return;
}

/**
 * run_streams() - Execute the TDs of the streams whose doorbells were rung (4.12).
 * @slot: the slot.
 * @index: the endpoint's Device Context Index.
 */
static void run_streams(ULONG slot, ULONG index)
{
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];

    for (ULONG stream = 1; endpoint->rung >> stream != 0; stream++)
    {
        if (!(endpoint->rung & 1u << stream))
            continue;

        __le32 *context = at(endpoint->streams + stream * TRB_BYTES, TRB_BYTES);
        if (context == NULL)
            continue;
        const bus_addr_t pointer = read64(context);
        struct Ring ring = {pointer & POINTER_MASK, (ULONG)pointer & TRB_CYCLE};
        run_ring(slot, index, &ring);
        write64(context, ring.at | ((ULONG)pointer & 0xeu) | ring.cycle);
    }
    endpoint->rung = 0;
}

/**
 * run_endpoint() - Let an endpoint work until it is idle; an isochronous one has its intervals.
 * @slot: the slot.
 * @index: its Device Context Index.
 */
static void run_endpoint(ULONG slot, ULONG index)
{
    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];

    if (is_isoch(endpoint) || endpoint->state != ENDPOINT_RUNNING || endpoint->rung == 0)
        return;
    if (endpoint->streams != 0)
    {
        run_streams(slot, index);
        return;
    }
    run_ring(slot, index, &endpoint->ring);
    if (!xhc.devicesHeld)
        endpoint->rung = 0; /* else it goes on when the device does */
}

/**
 * serve_endpoints() - Do something with every endpoint of every slot.
 * @serve: what.
 */
static void serve_endpoints(void (*serve)(ULONG slot, ULONG index))
{
    for (ULONG slot = 1; slot <= SLOTS; slot++)
        for (ULONG index = 1; index < CONTEXTS; index++)
            serve(slot, index);
}

/**
 * xhc_run() - Let the controller and the devices work until they are idle.
 *
 * Return: TRUE when there are new events.
 */
BOOL xhc_run(void)
{
    const ULONG before = xhc.posted;

    if (!xhc.running)
        return FALSE;
    run_commands();
    if (!xhc.devicesHeld)
        serve_endpoints(run_endpoint);
    for (; xhc.intervals > 0; xhc.intervals--)
    {
        *reg(MFINDEX) = le32((le32(*reg(MFINDEX)) + FRAME) & MFINDEX_MASK);
        serve_endpoints(serve_interval);
    }
    return xhc.posted != before;
}

/* ---- Register writes ---- */

/**
 * start() - USBCMD.R/S set: the structures the controller needs at once.
 */
static void start(void)
{
    const __le32 *contexts = page_at(read64(reg(DCBAAP)), (SLOTS + 1u) * sizeof(bus_addr_t));
    const __le32 *scratchpads = NULL;

    if (contexts != NULL)
        scratchpads = page_at(read64(contexts), SCRATCHPADS * sizeof(bus_addr_t));
    for (ULONG i = 0; scratchpads != NULL && i < SCRATCHPADS; i++)
        (void)page_at(read64(&scratchpads[2u * i]), PAGE); /* 4.20 */
    xhc.events.cycle = TRB_CYCLE;
    enter_event_segment(0);
    check_event_dequeue();
    xhc.running = TRUE;
}

/**
 * write_command() - USBCMD.
 * @offset: unused.
 * @value: what was written.
 */
static void write_command(ULONG offset, ULONG value)
{
    const struct XhcLegacy legacy = xhc_legacy();

    if (legacy.support & LEGACY_FIRMWARE_OWNED || legacy.control & LEGACY_INTERRUPTS)
        xhc.faults.broken++;
    if (value & USBCMD_RESET)
    {
        reset();
        return;
    }
    *reg(offset) = le32(value);
    if (value & USBCMD_RUN && !xhc.running)
        start();
    if (!(value & USBCMD_RUN))
        xhc.running = FALSE;
    set_status(USBSTS_HALTED, !xhc.running);
}

/**
 * write_status() - USBSTS: a 1 clears.
 * @offset: unused.
 * @value: what was written.
 */
static void write_status(ULONG offset, ULONG value)
{
    (void)offset;
    set_status(value & USBSTS_CLEARABLE, FALSE);
}

/**
 * write_crcr() - CRCR: the ring's pointer while it stands, the abort while it runs.
 * @offset: which half.
 * @value: what was written.
 */
static void write_crcr(ULONG offset, ULONG value)
{
    if (xhc.commandsRunning)
    {
        xhc.abort = xhc.abort || (offset == CRCR && value & CRCR_ABORT);
        return;
    }
    if (offset == CRCR)
    {
        xhc.crcrLow = value;
        return;
    }
    xhc.commands.at = (bus_addr_t)value << 32 | (xhc.crcrLow & ~0x3fu);
    xhc.commands.cycle = xhc.crcrLow & CRCR_CYCLE;
    (void)at(xhc.commands.at, TRB_BYTES);
}

/**
 * write_event_dequeue() - The high half of ERDP.
 * @offset: the register.
 * @value: what was written.
 */
static void write_event_dequeue(ULONG offset, ULONG value)
{
    *reg(offset) = le32(value);
    if (xhc.running)
        check_event_dequeue();
}

/**
 * write_legacy_control() - USBLEGCTLSTS: a 1 clears an event, the other bits are kept as written.
 * @offset: the register.
 * @value: what was written.
 */
static void write_legacy_control(ULONG offset, ULONG value)
{
    const ULONG events = le32(*reg(offset)) & ~value & LEGACY_EVENTS;

    *reg(offset) = le32((value & ~LEGACY_EVENTS) | events);
}

/**
 * write_port() - PORTSC (5.4.8): a 1 clears a change bit or disables the port, and a reset starts on a port with a
 * device or one in the Error state (4.19.1.2.6). It runs until xhc_end_reset(). The link state says nothing
 * meanwhile (4.19.1.1.4, 4.19.1.2.5): here it reads as Resume, which the driver must not act on. A link state the
 * driver asks for is not modelled.
 * @offset: the register.
 * @value: what was written.
 */
static void write_port(ULONG offset, ULONG value)
{
    const ULONG port = (offset - PORTSC(0)) / PORT_BYTES;
    ULONG state = le32(*reg(offset)) & ~PORTSC_WRITABLE & ~(value & (PORTSC_CHANGES | PORTSC_ENABLED));

    state |= value & PORTSC_WRITABLE;
    if (value & (PORTSC_RESET | PORTSC_WARM_RESET))
    {
        const BOOL broken = (state & PORTSC_LINK_MASK) == PORTSC_LINK_INACTIVE;

        xhc.resets++;
        if (state & PORTSC_POWER && (state & PORTSC_CONNECTED || broken))
        {
            xhc.warm[port] = (value & PORTSC_WARM_RESET) != 0;
            state &= ~(PORTSC_ENABLED | PORTSC_LINK_MASK);
            state |= PORTSC_CONNECTED | PORTSC_RESET | PORTSC_LINK_RESUME;
        }
    }
    *reg(offset) = le32(state);
}

/**
 * xhc_write8() - A write to one byte of a register: the OS semaphore of USBLEGSUP, nothing else allows it.
 * @value: what is written.
 * @address: the byte.
 */
void xhc_write8(UBYTE value, volatile UBYTE *address)
{
    if (!xhc.firmware || (ULONG)address - (ULONG)xhc.registers != LEGACY_OS_OWNED_BYTE)
    {
        xhc.faults.strays++;
        return;
    }
    *address = value;
    if (value & LEGACY_OS_OWNED && xhc.firmwareReleases)
        *reg(LEGACY_SUPPORT) = le32(le32(*reg(LEGACY_SUPPORT)) & ~LEGACY_FIRMWARE_OWNED);
}

/**
 * ring_doorbell() - A doorbell (5.6).
 * @slot: whose; 0 for the command ring.
 * @value: the endpoint, and its stream.
 */
static void ring_doorbell(ULONG slot, ULONG value)
{
    const ULONG index = value & 0xffu;

    if (slot == 0)
    {
        set_commands_running(xhc.running);
        return;
    }
    if (slot > SLOTS || index >= CONTEXTS)
        return;

    struct Endpoint *endpoint = &xhc.slots[slot].endpoints[index];
    if (endpoint->state == ENDPOINT_STOPPED)
        set_endpoint_state(slot, index, ENDPOINT_RUNNING);
    if (endpoint->state == ENDPOINT_RUNNING)
        endpoint->rung |= 1u << (value >> 16);
}

/**
 * xhc_write32() - A write to a register.
 * @value: what is written.
 * @address: the register.
 */
void xhc_write32(ULONG value, volatile __le32 *address)
{
    static const struct
    {
        ULONG offset;
        void (*write)(ULONG offset, ULONG value);
    } writers[] = {
        {USBCMD, write_command},
        {USBSTS, write_status},
        {CRCR, write_crcr},
        {CRCR + 4u, write_crcr},
        {ERDP + 4u, write_event_dequeue},
        {LEGACY_CONTROL, write_legacy_control},
        {PORTSC(1), write_port},
        {PORTSC(2), write_port},
        {PORTSC(3), write_port},
    };
    const ULONG offset = (ULONG)address - (ULONG)xhc.registers;

    if (offset >= XHC_REGISTER_BYTES)
    {
        xhc.faults.strays++;
        return;
    }
    if (offset >= DOORBELLS)
    {
        ring_doorbell((offset - DOORBELLS) / sizeof(ULONG), value);
        return;
    }
    for (ULONG i = 0; i < sizeof(writers) / sizeof(writers[0]); i++)
    {
        if (writers[i].offset != offset)
            continue;
        writers[i].write(offset, value);
        return;
    }
    *address = le32(value);
}

/* ---- The program's side ---- */

/**
 * xhc_plug() - Put a device on a root port, which was reset for it, or pull it.
 * @port: the port, from 1.
 * @speed: the device's, an XHC_SPEED_ one; 0 without a device.
 */
void xhc_plug(ULONG port, ULONG speed)
{
    const ULONG device = PORTSC_CONNECTED | PORTSC_ENABLED | speed << PORTSC_SPEED_SHIFT | PORTSC_RESET_CHANGE;

    *reg(PORTSC(port)) = le32(PORTSC_POWER | (speed != 0 ? device : PORTSC_CONNECT_CHANGE));
}

/**
 * xhc_break_link() - A USB 3 port's link fails: the port goes to the Error state (4.19.1.2.6).
 * @port: the port.
 */
void xhc_break_link(ULONG port)
{
    *reg(PORTSC(port)) = le32(PORTSC_POWER | PORTSC_LINK_INACTIVE | PORTSC_LINK_CHANGE);
}

/**
 * xhc_end_reset() - The reset of a root port ends (4.19.5).
 * @port: the port.
 * @speed: the speed of the device that is there now, an XHC_SPEED_ one; 0 when the link did not come up.
 *
 * Return: FALSE when no reset was running.
 */
BOOL xhc_end_reset(ULONG port, ULONG speed)
{
    const ULONG before = le32(*reg(PORTSC(port)));
    ULONG state = (before & (PORTSC_WRITABLE | PORTSC_CHANGES)) | PORTSC_RESET_CHANGE;

    if (!(before & PORTSC_RESET))
        return FALSE;
    state |= xhc.warm[port] ? PORTSC_WARM_RESET_CHANGE : 0u;
    state |= speed != 0 ? PORTSC_CONNECTED | PORTSC_ENABLED | speed << PORTSC_SPEED_SHIFT
                        : PORTSC_LINK_RX_DETECT | PORTSC_CONNECT_CHANGE;
    change_port(port, state);
    return TRUE;
}

/**
 * xhc_resets() - Count the port resets the driver asked for.
 *
 * Return: how many, also of ports with nothing to reset.
 */
ULONG xhc_resets(void)
{
    return xhc.resets;
}

/**
 * xhc_answer() - Give the next transfer from a device its data.
 * @data: the data, which has to stay; NULL for the pattern.
 * @bytes: its size; the pattern follows it.
 */
void xhc_answer(const UBYTE *data, ULONG bytes)
{
    xhc.answer = data;
    xhc.answerBytes = bytes;
}

/**
 * xhc_stall() - Answer the next transfer with a STALL.
 */
void xhc_stall(void)
{
    xhc.stall = TRUE;
}

/**
 * xhc_hold_devices() - Have the devices answer nothing, as one without data does.
 * @held: whether.
 */
void xhc_hold_devices(BOOL held)
{
    xhc.devicesHeld = held;
}

/**
 * xhc_pause_devices() - Have the devices answer nothing more once some data has moved, until xhc_hold_devices(FALSE).
 * @bytes: how much, at least one byte; it may end inside a TRB.
 */
void xhc_pause_devices(ULONG bytes)
{
    xhc.bytesLeft = bytes;
}

/**
 * xhc_hold_commands() - Have the next command hang, until it is aborted.
 * @held: whether.
 */
void xhc_hold_commands(BOOL held)
{
    xhc.commandsHeld = held;
}

/**
 * xhc_refuse_configuration() - Refuse the next Configure Endpoint, as a controller without the bandwidth for it does.
 */
void xhc_refuse_configuration(void)
{
    xhc.refuse = TRUE;
}

/**
 * xhc_serve() - Let isochronous intervals pass.
 * @intervals: how many.
 */
void xhc_serve(ULONG intervals)
{
    xhc.intervals = intervals;
}

/**
 * xhc_moved() - The data transfers since xhc_moved_clear().
 *
 * Return: them.
 */
const struct XhcMoved *xhc_moved(void)
{
    return &xhc.moved;
}

/**
 * xhc_moved_clear() - Forget them.
 */
void xhc_moved_clear(void)
{
    memset(&xhc.moved, 0, sizeof(xhc.moved));
}

/**
 * xhc_faults() - What went wrong since xhc_create().
 *
 * Return: the counts.
 */
const struct XhcFaults *xhc_faults(void)
{
    return &xhc.faults;
}

/**
 * xhc_slots() - How many slots are in use.
 *
 * Return: the number.
 */
ULONG xhc_slots(void)
{
    ULONG count = 0;

    for (ULONG slot = 1; slot <= SLOTS; slot++)
        count += xhc.slots[slot].enabled ? 1u : 0u;
    return count;
}

/**
 * xhc_rung() - Tell whether an endpoint has work.
 * @slot: its slot.
 * @index: its Device Context Index.
 *
 * Return: TRUE when its doorbell was rung and it is not done.
 */
BOOL xhc_rung(ULONG slot, ULONG index)
{
    return xhc.slots[slot].endpoints[index].rung != 0;
}
