// SPDX-License-Identifier: GPL-2.0-only
/*
 * dma.c - LogicDma: every address the controller gets. The driver's own core
 * (src/xhci) and its commands (src/unit_commands.c) run against the controller
 * of xhc.c, which finds everything from the bus addresses alone. The program
 * sends the requests a USB stack does, and makes a device usable the same way:
 * port status, address, descriptors, configuration.
 *
 * Steps:
 *   tree=<file>                        the device tree, whose /memory says what of Exec's RAM is Emu68's
 *   start=<high>,<low>                 a controller that sees RAM this much higher
 *   start_32bit=<high>,<low>           the same, one that ignores the high half of an address
 *   start_pool=<high>,<low>            the same as start, one that reaches the DMA pool's RAM alone
 *   firmware=<0|1>                     the controllers from now on are on PCI in a PC, whose firmware runs them: 1, it
 *                                      gives one up when asked; 0, it never does
 *   stop                               xhci_deregister()
 *   device                             a device on a root port, with all its endpoints
 *   destroy                            the device pulled
 *   control_in|control_out=<buffer>    a control transfer
 *   read|write=<buffer>                a bulk transfer
 *   poll=<buffer>                      an interrupt transfer from the device
 *   iso_read|iso_write=<buffer>        an isochronous transfer
 *   audio_out|audio_in=<place>,<n>     a running stream, through the hooks, stopped after n packets
 *   queue=<count>                      so many reads queued on a device that is slow, then all served
 *   queue_behind=<count>               so many slow reads behind enough others to fill the ring
 *   abort=<count>                      queue, the first and the middle one aborted before, and one more read then
 *   abort_last=<count>                 the same without that one
 *   abort_inside=<number>,<bytes>      two reads, that one (0 or 1) aborted when so much of the first has come
 *   abort_behind=<count>,<served>      queue, the last one aborted while the driver has yet to see that so many ended
 *   abort_late=<count>                 the same, the middle one aborted while the driver ends the first abort
 *   stall_control|stall_bulk           a transfer that ends with a STALL; for bulk the halt cleared
 *   clear_halt                         the halt cleared of the bulk endpoint from the device, which has none
 *   clear_refused                      the same, and the controller refuses the command the driver has for it
 *   hub                                a high-speed hub, and a full-speed device behind it
 *   stall_behind_hub=<ms>              a control transfer it refuses, and another one, while the hub answers nothing
 *                                      for that long
 *   timeout                            a command that hangs and is aborted
 *   timeout_queued                     the same with a Stop Endpoint behind it
 *   port_plug=<port>,<speed>           a device on that root port, an XHC_SPEED_ one, or none for 0; the change stays set
 *   port_break=<port>                  the link of that USB 3 port fails
 *   port_reset|port_warm_reset=<port>  the hub class asks for a reset
 *   port_clear=<port>,<feature>        it clears a change, by its feature selector
 *   port_status=<port>                 it reads the port's status
 *   port_watch=<port>                  it waits on the hub's interrupt endpoint
 *   port_end=<port>,<speed>            the reset ends, with a device of that speed, or without one for 0
 *   exhaust|refill                     take what is left of the driver's DMA pool, give it back
 *   fail=<number>                      the driver's allocation of that number from now on fails, the first is 1, 0 for none
 *   segments=<count>|segments_back     leave the driver so many free ring segments and no memory for more, give the
 *                                      others back
 *   read_untracked=<buffer>            a bulk read, with no memory left for the driver's record of it
 *
 * A buffer is <place>,<offset>,<bytes>. The places: ram, which the controller
 * reaches; far, addresses it reaches with no memory behind them, for transfers
 * larger than the program's RAM; slow, as Chip RAM is, which it does not reach,
 * so the driver copies through a buffer of its own.
 */

#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local, the fake exec */
#include <proto/exec.h>

#include <exec/errors.h>
#include <exec/execbase.h>
#include <exec/io.h>
#include <exec/memory.h>
#include <utility/hooks.h>

#include <string.h>

#include <devtree.h>
#include <minlist.h>
#include <device.h>
#include <config.h>
#include <devices/hcd_api.h>
#include <xhci/usb_defs.h>
#include <xhci/xhci.h>
#include <xhci/xhci-commands.h>
#include <xhci/xhci-events.h>
#include <xhci/xhci-hub.h>
#include <xhci/xhci-td.h>
#include <xhci/xhci-udev.h>

#include <emu68test/kv.h>
#include <emu68test/logic.h>

#include "xhc.h"

#define POOL_BYTES (3072u * 1024u) /* the RAM the DMA pool takes from */
#define WINDOW 0x10000u            /* 64 KB, where TRBs have to end; a place starts on one */
#define BUFFER_BYTES 0x30000u      /* the ram and the slow place */
#define FAR_START 0x50000000u      /* the far place */
#define FAR_BYTES 0x04000000u
#define LVO_ALLOC_POOLED (-708)
#define US_PER_MS 1000u
#define HOOK_ENTRY(function) ((HOOKFUNC)(void (*)(void))(function)) /* its registers are the hook's */

#define ADDRESS_DEFAULT 0u /* a device's before SET_ADDRESS */
#define ADDRESS_HUB 1u     /* what the stack gives the root hub */
#define HUB_INTERRUPT 1u   /* its interrupt endpoint */
#define ADDRESS_DEVICE 2u  /* and the device */
#define ADDRESS_OUTER 3u   /* and a hub on another root port */
#define ADDRESS_BEHIND 4u  /* and the device behind that */
#define SLOT_BEHIND 3u     /* its slot: the third device made */
#define CONTEXT_CONTROL 1u /* the Device Context Index of the control endpoint */
#define EP_BULK_IN 0x81u
#define EP_BULK_OUT 0x02u
#define EP_POLL 0x83u
#define EP_ISO_IN 0x84u
#define EP_ISO_OUT 0x05u
#define EP_NUMBER_MASK 0x0fu
#define PACKET_BULK 1024u
#define PACKET_POLL 64u
#define PACKET_ISO 192u
#define INTERVAL_FRAME 4u /* 2^(4-1) microframes */

#define QUEUE_MAX 1024u
#define QUEUE_BYTES 64u       /* one cache line: no copy */
#define FULL_READS 600u       /* more than a ring of two segments holds */
#define BEHIND_MAX 16u
#define BEHIND_BYTES 5000u    /* a medium bounce buffer */
#define AUDIO_SLOTS 16u       /* packets' buffers, used in turn */
#define AUDIO_PREFETCH (AUDIO_SLOTS / 2u * PACKET_ISO)
#define AUDIO_STOP_MAX 256u   /* intervals a stream may take to stop */
#define CHUNKS_MAX 256u
#define CHUNK_LARGEST (1024u * 1024u)
#define CHUNK_SMALLEST 64u

/* The device's endpoints, but for the control one. */
enum EndpointIndex : ULONG
{
    BULK_IN,
    BULK_OUT,
    POLL,
    ISO_IN,
    ISO_OUT,
    ENDPOINT_COUNT,
};

static const struct
{
    UBYTE address;
    UWORD command; /* its transfers' */
} endpoints[ENDPOINT_COUNT] = {
    [BULK_IN] = {EP_BULK_IN, CMD_REQUEST_BULK},
    [BULK_OUT] = {EP_BULK_OUT, CMD_REQUEST_BULK},
    [POLL] = {EP_POLL, CMD_REQUEST_INTERRUPT},
    [ISO_IN] = {EP_ISO_IN, CMD_REQUEST_ISOCHRONOUS},
    [ISO_OUT] = {EP_ISO_OUT, CMD_REQUEST_ISOCHRONOUS},
};

/* What the device answers to GET_DESCRIPTOR (USB 3.2 9.6) */
#define LOW_HIGH(value) (UBYTE)(value), (UBYTE)((value) >> 8)
#define CONFIGURATION_BYTES (USB_DT_CONFIG_SIZE + USB_DT_INTERFACE_SIZE + ENDPOINT_COUNT * (USB_DT_ENDPOINT_SIZE + USB_DT_SS_EP_COMP_SIZE))
#define ENDPOINT(address, type, packet, interval, per_interval)                                                        \
    USB_DT_ENDPOINT_SIZE, USB_DT_ENDPOINT, address, type, LOW_HIGH(packet), interval, /* and its companion: */         \
        USB_DT_SS_EP_COMP_SIZE, USB_DT_SS_ENDPOINT_COMP, 0, 0, LOW_HIGH(per_interval)

static const UBYTE deviceDescriptor[] = {
    USB_DT_DEVICE_SIZE, USB_DT_DEVICE, LOW_HIGH(0x0300), USB_CLASS_VENDOR_SPEC, 0, 0, 9 /* 2^9: 512 */,
    LOW_HIGH(1), LOW_HIGH(1), LOW_HIGH(0x0100), 0, 0, 0, 1,
};

static const UBYTE configuration[CONFIGURATION_BYTES] = {
    USB_DT_CONFIG_SIZE, USB_DT_CONFIG, LOW_HIGH(CONFIGURATION_BYTES), 1, 1, 0, 0x80, 50,
    USB_DT_INTERFACE_SIZE, USB_DT_INTERFACE, 0, 0, ENDPOINT_COUNT, USB_CLASS_VENDOR_SPEC, 0, 0, 0,
    ENDPOINT(EP_BULK_IN, USB_ENDPOINT_XFER_BULK, PACKET_BULK, 0, 0),
    ENDPOINT(EP_BULK_OUT, USB_ENDPOINT_XFER_BULK, PACKET_BULK, 0, 0),
    ENDPOINT(EP_POLL, USB_ENDPOINT_XFER_INT, PACKET_POLL, INTERVAL_FRAME, PACKET_POLL),
    ENDPOINT(EP_ISO_IN, USB_ENDPOINT_XFER_ISOC, PACKET_ISO, INTERVAL_FRAME, PACKET_ISO),
    ENDPOINT(EP_ISO_OUT, USB_ENDPOINT_XFER_ISOC, PACKET_ISO, INTERVAL_FRAME, PACKET_ISO),
};

/* The same for a high-speed hub with one translator for all its ports, and a full-speed device behind it. */
#define HUB_CONFIGURATION_BYTES (USB_DT_CONFIG_SIZE + USB_DT_INTERFACE_SIZE + USB_DT_ENDPOINT_SIZE)

static const UBYTE hubDevice[] = {
    USB_DT_DEVICE_SIZE, USB_DT_DEVICE, LOW_HIGH(0x0200), USB_CLASS_HUB, 0, 1, 64,
    LOW_HIGH(1), LOW_HIGH(2), LOW_HIGH(0x0100), 0, 0, 0, 1,
};

static const UBYTE hubConfiguration[HUB_CONFIGURATION_BYTES] = {
    USB_DT_CONFIG_SIZE, USB_DT_CONFIG, LOW_HIGH(HUB_CONFIGURATION_BYTES), 1, 1, 0, 0x80, 50,
    USB_DT_INTERFACE_SIZE, USB_DT_INTERFACE, 0, 0, 1, USB_CLASS_HUB, 0, 0, 0,
    USB_DT_ENDPOINT_SIZE, USB_DT_ENDPOINT, 0x81, USB_ENDPOINT_XFER_INT, LOW_HIGH(1), 12,
};

static const UBYTE hubDescriptor[] = {9, USB_DT_HUB, 4, LOW_HIGH(0), 50, 100, 0, 0xff};

static const UBYTE hubPortStatus[] = {
    LOW_HIGH(USB_PORT_STAT_CONNECTION | USB_PORT_STAT_ENABLE | USB_PORT_STAT_POWER), LOW_HIGH(USB_PORT_STAT_C_RESET),
};

static const UBYTE fullSpeedDevice[] = {
    USB_DT_DEVICE_SIZE, USB_DT_DEVICE, LOW_HIGH(0x0110), USB_CLASS_VENDOR_SPEC, 0, 0, 64,
    LOW_HIGH(1), LOW_HIGH(3), LOW_HIGH(0x0100), 0, 0, 0, 1,
};

/* A place for buffers. */
struct Place
{
    const char *name; /* in the steps */
    UBYTE *start;     /* its first byte */
    ULONG bytes;
    BOOL memory; /* there is memory */
};

enum PlaceIndex : ULONG
{
    RAM,
    FAR,
    SLOW,
    PLACE_COUNT,
};

/* A buffer as a step names it. */
struct Buffer
{
    const struct Place *place;
    UBYTE *start;
    ULONG bytes;
};

typedef APTR (*AllocPooledEntry)(APTR pool asm("a0"), ULONG size asm("d0"));

static struct
{
    struct XHCIDevice device;
    struct XHCIUnit unit;
    struct xhci_ctrl *ctrl;
    struct USBIORequest io;                 /* the stack's own requests: descriptors, ports, streams */
    struct USBIORequest hanging;            /* one the controller does not answer */
    struct USBIORequest reads[QUEUE_MAX];   /* the step's transfers */
    struct USBIORequest behind[BEHIND_MAX]; /* and those behind them */
    struct MemHeader pool;                  /* the RAM the DMA pool takes from */
    ULONG poolFree;                         /* what was free in it at first */
    struct MemHeader headers[2];            /* of ram and far: nothing left for the pool */
    struct Place places[PLACE_COUNT];
    BOOL firmware;                          /* the controllers are in a PC, whose firmware runs them */
    BOOL firmwareReleases;                  /* until it is asked to stop */
    ULONG timeUs;                           /* the clock */
    __le32 counter;                         /* the same, as the driver reads it */

    LONG error;                             /* of the last step */
    BOOL data;                              /* the data arrived whole */
    ULONG completed;                        /* transfers answered in the step */
    ULONG aborted;                          /* of them, with IOERR_ABORTED */
    ULONG actual;                           /* bytes of all of them */
    const UBYTE *expected;                  /* where the step's transfer starts */

    UWORD portStatus;                       /* wPortStatus and wPortChange, in a step that reads them */
    UWORD portChange;
    struct USBIORequest watch;              /* on the root hub's interrupt endpoint */
    UBYTE changes[sizeof(ULONG)];           /* what it brought */

    const struct Place *audioPlace;
    ULONG audioSlot;                        /* the next packet's buffer */

    APTR chunks[CHUNKS_MAX];                /* of the driver's pool, taken away from it */
    ULONG chunkCount;

    APTR *segments;                 /* ring segments taken from the driver, each points to the next */
    ULONG segmentCapacity;          /* how many the driver allocates at a time */

    ULONG failing;                  /* the allocation to fail, counted down; 0 for none */
    AllocPooledEntry allocPooled;   /* the harness's AllocPooled() */
} test;

static UBYTE registers[XHC_REGISTER_BYTES] __attribute__((aligned(8)));

/* ---- Time and work ---- */

/**
 * work() - Let the controller and the driver run until both are idle.
 */
static void work(void)
{
    while (xhc_run())
        xhci_process_event_trb(test.ctrl);
}

/**
 * settle() - Let the time pass that a device gets after SET_ADDRESS.
 */
static void settle(void)
{
    for (ULONG us = xhci_udev_settle_poll(test.ctrl); us != 0; us = xhci_udev_settle_poll(test.ctrl))
    {
        test.timeUs += us;
        test.counter = le32(test.timeUs);
    }
    work();
}

/**
 * pass_time() - Let time pass, and the driver look at its timeouts as the unit task's tick does.
 * @ms: how much.
 */
static void pass_time(ULONG ms)
{
    test.timeUs += ms * US_PER_MS;
    test.counter = le32(test.timeUs);
    xhci_process_command_timeouts(test.ctrl);
    xhci_process_event_timeouts(test.ctrl);
    work();
}

/* ---- Buffers ---- */

/**
 * make_place() - Allocate a place, on a 64 KB boundary.
 * @place: filled in.
 * @name: its name.
 */
static void make_place(struct Place *place, const char *name)
{
    struct ExecBase *SysBase = logic_exec();
    const ULONG memory = (ULONG)AllocMem(BUFFER_BYTES + WINDOW, MEMF_PUBLIC | MEMF_CLEAR);

    *place = (struct Place){name, (UBYTE *)((memory + WINDOW - 1u) & ~(WINDOW - 1u)), BUFFER_BYTES, TRUE};
}

/**
 * find_place() - Read a place's name.
 * @operands: "<place>,...".
 * @rest: set to what follows the comma.
 *
 * Return: the place, or NULL.
 */
static const struct Place *find_place(const char *operands, const char **rest)
{
    for (ULONG i = 0; operands != NULL && i < PLACE_COUNT; i++)
    {
        const ULONG length = strlen(test.places[i].name);

        if (strncmp(operands, test.places[i].name, length) != 0 || operands[length] != ',')
            continue;
        *rest = operands + length + 1u;
        return &test.places[i];
    }
    return NULL;
}

/**
 * make_buffer() - Check a buffer against its place.
 * @buffer: filled in.
 * @place: the place.
 * @offset: where in it.
 * @bytes: the size.
 *
 * Return: FALSE when it does not fit.
 */
static BOOL make_buffer(struct Buffer *buffer, const struct Place *place, ULONG offset, ULONG bytes)
{
    *buffer = (struct Buffer){place, place->start + offset, bytes};
    return offset <= place->bytes && bytes <= place->bytes - offset;
}

/**
 * read_buffer() - Read "<place>,<offset>,<bytes>".
 * @operands: the text, or NULL.
 * @buffer: filled in.
 *
 * Return: FALSE for a text it does not understand.
 */
static BOOL read_buffer(const char *operands, struct Buffer *buffer)
{
    const char *rest;
    ULONG numbers[2];
    const struct Place *place = find_place(operands, &rest);

    return place != NULL && logic_numbers(rest, numbers, LOGIC_COUNT_OF(numbers)) &&
           make_buffer(buffer, place, numbers[0], numbers[1]);
}

/**
 * fill() - Fill memory with what the devices send, or with something else.
 * @memory: the memory.
 * @bytes: its size.
 * @flip: XORed into each byte: 0 for the pattern.
 */
static void fill(UBYTE *memory, ULONG bytes, UBYTE flip)
{
    for (ULONG i = 0; i < bytes; i++)
        memory[i] = xhc_pattern(i) ^ flip;
}

/**
 * is_pattern() - Look for the pattern.
 * @memory: the memory.
 * @bytes: its size.
 *
 * Return: TRUE when all of it is there.
 */
static BOOL is_pattern(const UBYTE *memory, ULONG bytes)
{
    for (ULONG i = 0; i < bytes; i++)
        if (memory[i] != xhc_pattern(i))
            return FALSE;
    return TRUE;
}

/**
 * begin() - Forget the last step.
 */
static void begin(void)
{
    xhc_moved_clear();
    test.error = 0;
    test.data = TRUE;
    test.completed = 0;
    test.aborted = 0;
    test.actual = 0;
    test.expected = NULL;
    test.portStatus = 0;
    test.portChange = 0;
}

/* ---- The driver's interface ---- */

/**
 * replied() - Look whether the driver answered a request.
 * @io: the request.
 *
 * Return: TRUE if so.
 */
static BOOL replied(const struct USBIORequest *io)
{
    return io->req.io_Message.mn_Node.ln_Type == NT_REPLYMSG;
}

/**
 * send() - Send a request, as the unit task takes it from its port.
 * @io: the request, filled in but for its header.
 * @command: the command.
 */
static void send(struct USBIORequest *io, UWORD command)
{
    io->req.io_Message.mn_Node.ln_Type = NT_MESSAGE;
    io->req.io_Message.mn_Length = sizeof(*io);
    io->req.io_Unit = &test.unit.unit;
    io->req.io_Command = command;
    ProcessCommand(io);
}

/**
 * take() - Note the driver's answer to a transfer.
 * @io: the transfer.
 */
static void take(const struct USBIORequest *io)
{
    if (!replied(io))
        return;
    test.completed++;
    if (io->req.io_Error == IOERR_ABORTED)
        test.aborted++;
    else if (io->req.io_Error != ERR_NO_ERROR)
        test.error = io->req.io_Error;
    else
        test.actual += io->actual_length;
}

/**
 * submit() - Hand a transfer to the driver.
 * @io: the request for it.
 * @index: the endpoint.
 * @buffer: its data.
 */
static void submit(struct USBIORequest *io, ULONG index, const struct Buffer *buffer)
{
    const UBYTE address = endpoints[index].address;

    *io = (struct USBIORequest){.virtual_address = ADDRESS_DEVICE, .endpoint = address & EP_NUMBER_MASK,
                                .direction = address & USB_DIR_IN ? DIRECTION_IN : DIRECTION_OUT,
                                .data_buffer = buffer->start, .data_buffer_length = buffer->bytes};
    send(io, endpoints[index].command);
}

/**
 * control() - Send a control transfer, and let the driver work.
 * @io: the request for it.
 * @address: the device's address.
 * @setup: the setup packet, without wLength.
 * @data: the data.
 * @bytes: its size.
 */
static void control(struct USBIORequest *io, UWORD address, const struct USBSetupPacket *setup, APTR data,
                    ULONG bytes)
{
    *io = (struct USBIORequest){.virtual_address = address, .setup = *setup, .data_buffer = data,
                                .direction = setup->bmRequestType & USB_DIR_IN ? DIRECTION_IN : DIRECTION_OUT,
                                .data_buffer_length = bytes};
    io->setup.wLength = le16((u16)bytes);
    send(io, CMD_REQUEST_CONTROL);
    work();
}

/**
 * ask() - A control transfer of the stack's own that has to succeed.
 * @address: the device's address.
 * @type: bmRequestType.
 * @request: bRequest.
 * @value: wValue.
 * @index: wIndex.
 * @bytes: the data's size; it goes to the ram place.
 *
 * Return: FALSE when it failed: the error is the step's.
 */
static BOOL ask(UWORD address, UBYTE type, UBYTE request, UWORD value, UWORD index, ULONG bytes)
{
    const struct USBSetupPacket setup = {type, request, le16(value), le16(index), 0};

    control(&test.io, address, &setup, test.places[RAM].start, bytes);
    settle();
    test.error = replied(&test.io) ? test.io.req.io_Error : -1;
    return test.error == ERR_NO_ERROR;
}

/* ---- Start and stop ---- */

/**
 * step_tree() - Serve the device tree.
 * @context: unused.
 * @prefix: unused.
 * @operands: the blob's file.
 *
 * Return: FALSE for a file that is no tree.
 */
static BOOL step_tree(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return operands != NULL && logic_devicetree_file(operands) != NULL;
}

/**
 * start_hub() - Take the root hub into use: its descriptor says that it is a USB 3 one.
 */
static void start_hub(void)
{
    if (ask(ADDRESS_DEFAULT, USB_DIR_IN, USB_REQ_GET_DESCRIPTOR, USB_DT_DEVICE << 8, 0, USB_DT_DEVICE_SIZE))
        ask(ADDRESS_DEFAULT, USB_DIR_OUT, USB_REQ_SET_ADDRESS, ADDRESS_HUB, 0, 0);
}

/**
 * attach() - Start the driver on a new controller.
 * @operands: the DMA offset's halves.
 * @wide: the controller uses 64-bit addresses.
 * @pool_only: it reaches the DMA pool's RAM alone.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL attach(const char *operands, BOOL wide, BOOL pool_only)
{
    ULONG halves[2];

    if (test.unit.xhci_ctrl != NULL || !logic_numbers(operands, halves, LOGIC_COUNT_OF(halves)))
        return FALSE;

    struct dt_dma_window window = DT_DMA_WINDOW_ALL;
    window.offset = (bus_addr_t)halves[0] << 32 | halves[1];
    xhc_create(registers, window.offset, wide);
    xhc_reach((ULONG)test.pool.mh_Lower, (ULONG)test.pool.mh_Upper, TRUE);
    if (pool_only)
    {
        window.start = (ULONG)test.pool.mh_Lower;
        window.end = (ULONG)test.pool.mh_Upper;
    }
    for (ULONG i = RAM; i <= FAR && !pool_only; i++)
        xhc_reach((ULONG)test.places[i].start, (ULONG)test.places[i].start + test.places[i].bytes,
                  test.places[i].memory);

    memset(test.ctrl, 0, sizeof(*test.ctrl));
    test.ctrl->sysBase = logic_exec();
    test.ctrl->utilityBase = logic_utility();
    test.ctrl->clock.count = &test.counter;
    if (test.firmware)
    {
        xhc_boot_firmware(test.firmwareReleases);
        test.ctrl->pci_dev = (struct pci_dev *)registers; /* there is one: the driver's core asks no more */
    }
    begin();
    test.error = xhci_register(test.ctrl, (struct xhci_hccr *)registers,
                               (struct xhci_hcor *)(registers + XHC_OPERATIONAL), &window);
    if (test.error == 0)
    {
        test.unit.xhci_ctrl = test.ctrl;
        start_hub();
    }
    return TRUE;
}

/**
 * step_start() - Start the driver.
 * @context: unused.
 * @prefix: unused.
 * @operands: the DMA offset's halves.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_start(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return attach(operands, TRUE, FALSE);
}

/**
 * step_start_32bit() - Start it on a controller without 64-bit addresses.
 * @context: unused.
 * @prefix: unused.
 * @operands: the DMA offset's halves.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_start_32bit(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return attach(operands, FALSE, FALSE);
}

/**
 * step_start_pool() - Start it on a controller that reaches a part of the RAM.
 * @context: unused.
 * @prefix: unused.
 * @operands: the DMA offset's halves.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_start_pool(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return attach(operands, TRUE, TRUE);
}

/**
 * step_firmware() - Put the controllers in a PC.
 * @context: unused.
 * @prefix: unused.
 * @operands: whether its firmware gives one up.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_firmware(void *context, const char *prefix, const char *operands)
{
    ULONG releases;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &releases, 1))
        return FALSE;
    test.firmware = TRUE;
    test.firmwareReleases = releases != 0;
    return TRUE;
}

/**
 * step_stop() - Stop the driver.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands, or it does not run.
 */
static BOOL step_stop(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    if (test.unit.xhci_ctrl == NULL || operands != NULL)
        return FALSE;
    begin();
    xhci_deregister(test.ctrl);
    test.unit.xhci_ctrl = NULL;
    return TRUE;
}

/* ---- The device ---- */

/**
 * plug() - Put a device on a root port, or pull it, and ask for the port's status as the stack's hub class does.
 * @port: the port.
 * @speed: the device's XHC_SPEED_, 0 without one.
 *
 * Return: FALSE when that failed.
 */
static BOOL plug(UWORD port, ULONG speed)
{
    xhc_plug(port, speed);
    return ask(ADDRESS_HUB, USB_DIR_IN | USB_RT_PORT, USB_REQ_GET_STATUS, 0, port, sizeof(ULONG));
}

/**
 * describe() - Read a new device's descriptor: the driver gives it a slot for that.
 * @io: the request for it.
 * @descriptor: what the device answers.
 */
static void describe(struct USBIORequest *io, const UBYTE descriptor[USB_DT_DEVICE_SIZE])
{
    static const struct USBSetupPacket setup = {USB_DIR_IN, USB_REQ_GET_DESCRIPTOR, le16(USB_DT_DEVICE << 8), 0, 0};

    xhc_answer(descriptor, USB_DT_DEVICE_SIZE);
    control(io, ADDRESS_DEFAULT, &setup, test.places[RAM].start, USB_DT_DEVICE_SIZE);
    settle();
    xhc_answer(NULL, 0); /* it was not asked when the driver got no slot */
}

/**
 * configure() - Give the device its address and its endpoints.
 */
static void configure(void)
{
    if (!ask(ADDRESS_DEFAULT, USB_DIR_OUT, USB_REQ_SET_ADDRESS, ADDRESS_DEVICE, 0, 0))
        return;
    xhc_answer(configuration, sizeof(configuration));
    if (ask(ADDRESS_DEVICE, USB_DIR_IN, USB_REQ_GET_DESCRIPTOR, USB_DT_CONFIG << 8, 0, sizeof(configuration)))
        ask(ADDRESS_DEVICE, USB_DIR_OUT, USB_REQ_SET_CONFIGURATION, 1, 0, 0);
}

/**
 * step_device() - A device, with all its endpoints.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_device(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    if (!plug(XHC_PORT_USB3, XHC_SPEED_SUPER))
        return FALSE;
    describe(&test.io, deviceDescriptor);
    test.error = replied(&test.io) ? test.io.req.io_Error : -1;
    if (test.error == ERR_NO_ERROR)
        configure();
    return operands == NULL;
}

/**
 * ask_for() - A control transfer of the stack's own that has to bring something.
 * @address: the device's address.
 * @type: bmRequestType.
 * @request: bRequest.
 * @value: wValue.
 * @index: wIndex.
 * @answer: what the device sends.
 * @bytes: its size.
 *
 * Return: FALSE when it failed: the error is the step's.
 */
static BOOL ask_for(UWORD address, UBYTE type, UBYTE request, UWORD value, UWORD index, const UBYTE *answer,
                    ULONG bytes)
{
    xhc_answer(answer, bytes);
    return ask(address, USB_DIR_IN | type, request, value, index, bytes);
}

/**
 * step_hub() - A high-speed hub, and a full-speed device behind it, each with its address.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_hub(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    if (!plug(XHC_PORT_USB2, XHC_SPEED_HIGH))
        return FALSE;
    describe(&test.io, hubDevice);
    if (!ask(ADDRESS_DEFAULT, USB_DIR_OUT, USB_REQ_SET_ADDRESS, ADDRESS_OUTER, 0, 0) ||
        !ask_for(ADDRESS_OUTER, 0, USB_REQ_GET_DESCRIPTOR, USB_DT_CONFIG << 8, 0, hubConfiguration,
                 sizeof(hubConfiguration)))
        return FALSE;
    xhc_answer(hubDescriptor, sizeof(hubDescriptor)); /* the driver reads it itself */
    if (!ask(ADDRESS_OUTER, USB_DIR_OUT, USB_REQ_SET_CONFIGURATION, 1, 0, 0) ||
        !ask_for(ADDRESS_OUTER, USB_RT_PORT, USB_REQ_GET_STATUS, 0, 1, hubPortStatus, sizeof(hubPortStatus)))
        return FALSE;
    describe(&test.io, fullSpeedDevice);
    return ask(ADDRESS_DEFAULT, USB_DIR_OUT, USB_REQ_SET_ADDRESS, ADDRESS_BEHIND, 0, 0) && operands == NULL;
}

/**
 * step_destroy() - The device gone.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_destroy(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    plug(XHC_PORT_USB3, 0);
    return operands == NULL;
}

/* ---- Transfers ---- */

/**
 * prepare() - Fill a transfer's buffer.
 * @buffer: the buffer.
 * @incoming: the data comes from the device.
 */
static void prepare(const struct Buffer *buffer, BOOL incoming)
{
    begin();
    test.expected = buffer->start;
    if (buffer->place->memory)
        fill(buffer->start, buffer->bytes, incoming ? 0xffu : 0u);
}

/**
 * finish() - Look at the data of a transfer.
 * @buffer: the buffer. What was sent to the device is xhc.c's to judge.
 */
static void finish(const struct Buffer *buffer)
{
    test.data = !buffer->place->memory || is_pattern(buffer->start, buffer->bytes);
}

/**
 * step_control_in() - A control transfer from the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_control_in(void *context, const char *prefix, const char *operands)
{
    static const struct USBSetupPacket setup = {.bmRequestType = USB_DIR_IN | USB_TYPE_VENDOR};
    struct Buffer buffer;

    (void)context;
    (void)prefix;
    if (!read_buffer(operands, &buffer))
        return FALSE;
    prepare(&buffer, TRUE);
    control(&test.reads[0], ADDRESS_DEVICE, &setup, buffer.start, buffer.bytes);
    take(&test.reads[0]);
    finish(&buffer);
    return TRUE;
}

/**
 * step_control_out() - A control transfer to the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_control_out(void *context, const char *prefix, const char *operands)
{
    static const struct USBSetupPacket setup = {.bmRequestType = USB_TYPE_VENDOR};
    struct Buffer buffer;

    (void)context;
    (void)prefix;
    if (!read_buffer(operands, &buffer))
        return FALSE;
    prepare(&buffer, FALSE);
    control(&test.reads[0], ADDRESS_DEVICE, &setup, buffer.start, buffer.bytes);
    take(&test.reads[0]);
    finish(&buffer);
    return TRUE;
}

/**
 * transfer() - One transfer.
 * @operands: its buffer.
 * @index: its endpoint.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL transfer(const char *operands, ULONG index)
{
    struct Buffer buffer;

    if (!read_buffer(operands, &buffer))
        return FALSE;
    prepare(&buffer, (endpoints[index].address & USB_DIR_IN) != 0);
    submit(&test.reads[0], index, &buffer);
    xhc_serve(endpoints[index].command == CMD_REQUEST_ISOCHRONOUS ? 1u : 0u);
    work();
    take(&test.reads[0]);
    finish(&buffer);
    return TRUE;
}

/**
 * step_read() - A bulk transfer from the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_read(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return transfer(operands, BULK_IN);
}

/**
 * step_write() - A bulk transfer to the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_write(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return transfer(operands, BULK_OUT);
}

/**
 * step_poll() - An interrupt transfer from the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_poll(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return transfer(operands, POLL);
}

/**
 * step_iso_read() - An isochronous transfer from the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_iso_read(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return transfer(operands, ISO_IN);
}

/**
 * step_iso_write() - An isochronous transfer to the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_iso_write(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return transfer(operands, ISO_OUT);
}

/* ---- A running audio stream ---- */

/**
 * next_packet() - The buffer of the stream's next packet.
 *
 * Return: the buffer. Two in a row differ, so the driver does not go on in the last one.
 */
static UBYTE *next_packet(void)
{
    return test.audioPlace->start + (test.audioSlot++ % AUDIO_SLOTS) * PACKET_ISO;
}

/**
 * audio_request() - The driver asks for a packet to send, or for room for one.
 * @hook: unused.
 * @object: unused.
 * @request: filled in.
 *
 * Return: 0.
 */
static ULONG audio_request(struct Hook *hook asm("a0"), APTR object asm("a2"),
                           struct USBBufferRequest *request asm("a1"))
{
    (void)hook;
    (void)object;
    request->data = next_packet();
    request->length = PACKET_ISO;
    return 0;
}

/**
 * audio_out_done() - A packet was sent.
 * @hook: unused.
 * @object: unused.
 * @request: the packet.
 *
 * Return: 0.
 */
static ULONG audio_out_done(struct Hook *hook asm("a0"), APTR object asm("a2"),
                            const struct USBBufferRequest *request asm("a1"))
{
    (void)hook;
    (void)object;
    test.completed++;
    test.actual += request->length;
    return 0;
}

/**
 * audio_in_done() - A packet came.
 * @hook: unused.
 * @object: unused.
 * @request: the packet.
 *
 * Return: 0.
 */
static ULONG audio_in_done(struct Hook *hook asm("a0"), APTR object asm("a2"),
                           const struct USBBufferRequest *request asm("a1"))
{
    (void)hook;
    (void)object;
    test.completed++;
    test.actual += request->length;
    test.data = test.data && is_pattern(request->data, PACKET_ISO);
    memset(request->data, 0, PACKET_ISO);
    return 0;
}

/**
 * stream() - Send one of a stream's own commands.
 * @index: the endpoint.
 * @command: the command.
 * @hooks: the stream's hooks.
 *
 * Return: FALSE when it failed: the error is the step's.
 */
static BOOL stream(ULONG index, UWORD command, struct USBRealtimeHooks *hooks)
{
    const UBYTE address = endpoints[index].address;

    test.io = (struct USBIORequest){.virtual_address = ADDRESS_DEVICE, .endpoint = address & EP_NUMBER_MASK,
                                    .direction = address & USB_DIR_IN ? DIRECTION_IN : DIRECTION_OUT,
                                    .data_buffer = hooks, .data_buffer_length = sizeof(*hooks)};
    send(&test.io, command);
    for (ULONG i = 0; i < AUDIO_STOP_MAX && !replied(&test.io); i++) /* a stop waits for the packets on their way */
    {
        xhc_serve(1);
        work();
    }
    test.error = replied(&test.io) ? test.io.req.io_Error : -1;
    return test.error == ERR_NO_ERROR;
}

/**
 * run_audio() - Run a stream, and stop it.
 * @index: its endpoint.
 * @hooks: its hooks.
 * @packets: how many packets it runs for.
 */
static void run_audio(ULONG index, struct USBRealtimeHooks *hooks, ULONG packets)
{
    if (!stream(index, CMD_REGISTER_ISOCHRONOUS_HOOKS, hooks) ||
        !stream(index, CMD_START_REALTIME_ISOCHRONOUS, hooks))
        return;
    for (ULONG i = 0; i < packets; i++)
    {
        xhc_serve(1);
        work();
    }
    if (stream(index, CMD_STOP_REALTIME_ISOCHRONOUS, hooks))
        stream(index, CMD_UNREGISTER_ISOCHRONOUS_HOOKS, hooks);
    xhc_serve(0);
}

/**
 * audio() - Run an audio stream.
 * @operands: the place of its buffers, and the packets.
 * @index: its endpoint.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL audio(const char *operands, ULONG index)
{
    static struct Hook request = {.h_Entry = HOOK_ENTRY(audio_request)};
    static struct Hook out = {.h_Entry = HOOK_ENTRY(audio_out_done)};
    static struct Hook in = {.h_Entry = HOOK_ENTRY(audio_in_done)};
    static struct USBRealtimeHooks hooks = {.input_request_hook = &request, .output_request_hook = &request,
                                            .input_done_hook = &in, .output_done_hook = &out,
                                            .max_output_prefetch = AUDIO_PREFETCH};
    const char *rest;
    ULONG packets;

    test.audioPlace = find_place(operands, &rest);
    if (test.audioPlace == NULL || !test.audioPlace->memory || !logic_numbers(rest, &packets, 1))
        return FALSE;
    begin();
    test.audioSlot = 0;
    test.expected = test.audioPlace->start;
    for (ULONG i = 0; i < AUDIO_SLOTS; i++)
        fill(test.audioPlace->start + i * PACKET_ISO, PACKET_ISO, index == ISO_IN ? 0xffu : 0u);
    run_audio(index, &hooks, packets);
    return TRUE;
}

/**
 * step_audio_out() - An audio stream to the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the place and the packets.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_audio_out(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return audio(operands, ISO_OUT);
}

/**
 * step_audio_in() - An audio stream from the device.
 * @context: unused.
 * @prefix: unused.
 * @operands: the place and the packets.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_audio_in(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return audio(operands, ISO_IN);
}

/* ---- What goes wrong ---- */

/**
 * read_count() - Read how many reads a step queues.
 * @operands: the text, or NULL.
 * @count: set to that.
 *
 * Return: FALSE for a text it does not understand.
 */
static BOOL read_count(const char *operands, ULONG *count)
{
    return logic_numbers(operands, count, 1) && *count > 0 && *count <= QUEUE_MAX;
}

/**
 * queue_read() - Queue one read.
 * @number: which.
 */
static void queue_read(ULONG number)
{
    const struct Buffer buffer = {&test.places[RAM], test.places[RAM].start + number * QUEUE_BYTES, QUEUE_BYTES};

    submit(&test.reads[number], BULK_IN, &buffer);
    work();
}

/**
 * queue_reads() - Queue reads on a device that does not answer yet.
 * @count: how many.
 */
static void queue_reads(ULONG count)
{
    begin();
    test.expected = test.places[RAM].start;
    fill(test.places[RAM].start, count * QUEUE_BYTES, 0xffu);
    xhc_hold_devices(TRUE);
    for (ULONG i = 0; i < count; i++)
        queue_read(i);
}

/**
 * serve_reads() - Let the device answer them.
 * @count: how many were queued.
 * @first: whether the first one is to be there.
 * @middle: whether the middle one is.
 */
static void serve_reads(ULONG count, BOOL first, BOOL middle)
{
    xhc_hold_devices(FALSE);
    work();
    for (ULONG i = 0; i < count; i++)
    {
        const BOOL wanted = i == 0 ? first : i == count / 2u ? middle : TRUE;

        take(&test.reads[i]);
        if (is_pattern(test.places[RAM].start + i * QUEUE_BYTES, QUEUE_BYTES) != wanted)
            test.data = FALSE;
    }
}

/**
 * step_queue() - Many reads at once: the ring wraps, and grows.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_queue(void *context, const char *prefix, const char *operands)
{
    ULONG count;

    (void)context;
    (void)prefix;
    if (!read_count(operands, &count))
        return FALSE;
    queue_reads(count);
    serve_reads(count, TRUE, TRUE);
    return TRUE;
}

/**
 * step_queue_behind() - Reads that have to be copied, behind enough others to fill the ring.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_queue_behind(void *context, const char *prefix, const char *operands)
{
    ULONG count;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &count, 1) || count > BEHIND_MAX)
        return FALSE;
    queue_reads(FULL_READS);
    for (ULONG i = 0; i < count; i++)
    {
        struct Buffer buffer;

        make_buffer(&buffer, &test.places[SLOW], i * BEHIND_BYTES, BEHIND_BYTES);
        fill(buffer.start, buffer.bytes, 0xffu);
        submit(&test.behind[i], BULK_IN, &buffer);
    }
    serve_reads(FULL_READS, TRUE, TRUE);
    for (ULONG i = 0; i < count; i++)
    {
        take(&test.behind[i]);
        test.data = test.data && is_pattern(test.places[SLOW].start + i * BEHIND_BYTES, BEHIND_BYTES);
    }
    return TRUE;
}

/**
 * abort_two() - Queue reads, and abort the first and the middle one.
 * @count: how many reads.
 */
static void abort_two(ULONG count)
{
    queue_reads(count);
    xhci_td_abort_req(&test.reads[0]);
    work();
    xhci_td_abort_req(&test.reads[count / 2u]);
    work();
}

/**
 * step_abort() - Many reads, two of them aborted, and one more after that.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_abort(void *context, const char *prefix, const char *operands)
{
    ULONG count;

    (void)context;
    (void)prefix;
    if (!read_count(operands, &count) || count == QUEUE_MAX)
        return FALSE;
    abort_two(count);
    queue_read(count);
    serve_reads(count, FALSE, FALSE);
    take(&test.reads[count]);
    return TRUE;
}

/**
 * step_abort_last() - The same, with nothing after it.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_abort_last(void *context, const char *prefix, const char *operands)
{
    ULONG count;

    (void)context;
    (void)prefix;
    if (!read_count(operands, &count))
        return FALSE;
    abort_two(count);
    serve_reads(count, FALSE, FALSE);
    return TRUE;
}

/**
 * came_around_abort() - Check what step_abort_inside()'s two reads brought.
 * @start: the first one's buffer, of two windows; the second one's is behind it.
 * @aborted: which one was aborted.
 * @bytes: what the device had sent by then.
 *
 * Return: TRUE when an aborted first read has those bytes and is answered with
 * its whole TRBs', and the read that stayed has all of its data.
 */
static BOOL came_around_abort(const UBYTE *start, ULONG aborted, ULONG bytes)
{
    const BOOL second = is_pattern(start + 2u * WINDOW, QUEUE_BYTES);

    if (aborted != 0)
        return !second && is_pattern(start, 2u * WINDOW);
    return second && is_pattern(start, bytes) && test.reads[0].actual_length == (bytes & ~(WINDOW - 1u));
}

/**
 * step_abort_inside() - Two reads, one of them aborted when the device went quiet in the middle of the first.
 * @context: unused.
 * @prefix: unused.
 * @operands: which one, 0 or 1, and the bytes the device sends before.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_abort_inside(void *context, const char *prefix, const char *operands)
{
    UBYTE *start = test.places[RAM].start;
    const struct Buffer reads[] = {{&test.places[RAM], start, 2u * WINDOW},
                                   {&test.places[RAM], start + 2u * WINDOW, QUEUE_BYTES}};
    ULONG values[2]; /* which, and the bytes */

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, values, 2) || values[0] >= LOGIC_COUNT_OF(reads) || values[1] == 0)
        return FALSE;
    begin();
    test.expected = start;
    fill(start, 2u * WINDOW + QUEUE_BYTES, 0xffu);
    xhc_pause_devices(values[1]);
    for (ULONG i = 0; i < LOGIC_COUNT_OF(reads); i++)
        submit(&test.reads[i], BULK_IN, &reads[i]);
    work();
    xhci_td_abort_req(&test.reads[values[0]]);
    work();
    test.data = replied(&test.reads[values[0]]); /* before the device goes on */
    xhc_hold_devices(FALSE);
    work();
    take(&test.reads[0]);
    take(&test.reads[1]);
    if (!came_around_abort(start, values[0], values[1]))
        test.data = FALSE;
    return TRUE;
}

/**
 * step_abort_behind() - Many reads, the last one aborted when the first ones have ended without the driver's knowledge.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many, and how many of them have ended.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_abort_behind(void *context, const char *prefix, const char *operands)
{
    ULONG values[2]; /* the reads, and those that ended */

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, values, 2) || values[0] > QUEUE_MAX || values[1] == 0 || values[1] >= values[0])
        return FALSE;
    queue_reads(values[0]);
    xhc_hold_devices(FALSE);
    xhc_pause_devices(values[1] * QUEUE_BYTES);
    xhc_run(); /* their events wait on the event ring now */
    xhci_td_abort_req(&test.reads[values[0] - 1u]);
    work();
    xhc_hold_devices(FALSE);
    work();
    for (ULONG i = 0; i < values[0]; i++)
    {
        take(&test.reads[i]);
        if (is_pattern(test.places[RAM].start + i * QUEUE_BYTES, QUEUE_BYTES) != (i < values[0] - 1u))
            test.data = FALSE;
    }
    return TRUE;
}

/**
 * step_abort_late() - Many reads, one aborted, and another while the driver ends that abort.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_abort_late(void *context, const char *prefix, const char *operands)
{
    ULONG count;

    (void)context;
    (void)prefix;
    if (!read_count(operands, &count))
        return FALSE;
    queue_reads(count);
    xhci_td_abort_req(&test.reads[0]);
    xhc_run(); /* the Stop Endpoint */
    xhci_process_event_trb(test.ctrl); /* its Set TR Dequeue Pointer waits on the command ring now */
    xhci_td_abort_req(&test.reads[count / 2u]);
    work();
    test.data = test.data && replied(&test.reads[count / 2u]); /* before the device answers anything */
    serve_reads(count, FALSE, FALSE);
    return TRUE;
}

/**
 * step_stall_control() - A control transfer the device refuses.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_stall_control(void *context, const char *prefix, const char *operands)
{
    static const struct USBSetupPacket setup = {.bmRequestType = USB_DIR_IN | USB_TYPE_VENDOR};

    (void)context;
    (void)prefix;
    begin();
    xhc_stall();
    control(&test.reads[0], ADDRESS_DEVICE, &setup, test.places[RAM].start, PACKET_POLL);
    take(&test.reads[0]);
    return operands == NULL;
}

/**
 * step_stall_bulk() - A bulk transfer the device halts on, and the halt cleared.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_stall_bulk(void *context, const char *prefix, const char *operands)
{
    static const struct USBSetupPacket setup = {.bmRequestType = USB_RECIP_ENDPOINT,
                                                .bRequest = USB_REQ_CLEAR_FEATURE,
                                                .wIndex = le16(EP_BULK_IN)};
    struct Buffer buffer;

    (void)context;
    (void)prefix;
    begin();
    xhc_stall();
    make_buffer(&buffer, &test.places[RAM], 0, PACKET_BULK);
    submit(&test.reads[0], BULK_IN, &buffer);
    work();
    control(&test.reads[1], ADDRESS_DEVICE, &setup, NULL, 0);
    take(&test.reads[0]);
    take(&test.reads[1]);
    return operands == NULL;
}

/**
 * hang() - Put a second device on the other port, and have the controller not answer when the driver wants a slot
 * for it.
 */
static void hang(void)
{
    plug(XHC_PORT_USB2, XHC_SPEED_HIGH);
    xhc_hold_commands(TRUE);
    describe(&test.hanging, deviceDescriptor);
}

/**
 * hung() - The error the request for that device ended with, once the time for it is over.
 *
 * Return: the error.
 */
static LONG hung(void)
{
    if (replied(&test.hanging))
        return -1;
    pass_time(CMD_TIMEOUT_MS + 1u);
    return replied(&test.hanging) ? test.hanging.req.io_Error : -1;
}

/**
 * clear_halt() - Clear the halt of the bulk endpoint from the device.
 * @io: the request for it.
 */
static void clear_halt(struct USBIORequest *io)
{
    static const struct USBSetupPacket setup = {USB_RECIP_ENDPOINT, USB_REQ_CLEAR_FEATURE, le16(USB_ENDPOINT_HALT),
                                                le16(EP_BULK_IN), 0};

    control(io, ADDRESS_DEVICE, &setup, NULL, 0);
    take(io);
}

/**
 * step_clear_halt() - The halt of an endpoint cleared that has none, as a class does when it starts a device over.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_clear_halt(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    clear_halt(&test.reads[0]);
    return operands == NULL;
}

/**
 * step_clear_refused() - The same, and the controller refuses the command the driver has for it.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_clear_refused(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    xhc_refuse_configuration();
    clear_halt(&test.reads[0]);
    return operands == NULL;
}

/**
 * step_stall_behind_hub() - A control transfer refused by the device behind the hub, and another one, while the hub
 * answers nothing.
 * @context: unused.
 * @prefix: unused.
 * @operands: for how long, in ms.
 *
 * What the refused one left in the hub has to be cleared before the second goes out. The data flag tells that the
 * second waited for as long as the hub was quiet.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_stall_behind_hub(void *context, const char *prefix, const char *operands)
{
    static const struct USBSetupPacket setup = {.bmRequestType = USB_DIR_IN | USB_TYPE_VENDOR,
                                                .wLength = le16(PACKET_POLL)};
    ULONG quiet;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &quiet, 1))
        return FALSE;
    begin();
    for (ULONG i = 0; i < 2u; i++)
        test.reads[i] = (struct USBIORequest){.virtual_address = ADDRESS_BEHIND, .setup = setup,
                                              .direction = DIRECTION_IN, .data_buffer_length = PACKET_POLL,
                                              .data_buffer = test.places[RAM].start + i * PACKET_POLL};
    xhc_stall();
    send(&test.reads[0], CMD_REQUEST_CONTROL);
    xhc_run();
    xhc_hold_devices(TRUE);
    xhci_process_event_trb(test.ctrl); /* the STALL is answered, and the recovery begins */
    send(&test.reads[1], CMD_REQUEST_CONTROL);
    work();
    pass_time(quiet);
    test.data = !xhc_rung(SLOT_BEHIND, CONTEXT_CONTROL);
    xhc_hold_devices(FALSE);
    work();
    take(&test.reads[0]);
    take(&test.reads[1]);
    return TRUE;
}

/**
 * step_timeout() - A command that hangs; then the same again, and the device pulled.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_timeout(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    hang();
    const LONG error = hung();

    plug(XHC_PORT_USB2, XHC_SPEED_HIGH);
    describe(&test.io, deviceDescriptor);
    const BOOL again = replied(&test.io) && test.io.req.io_Error == ERR_NO_ERROR;

    if (plug(XHC_PORT_USB2, 0))
        test.error = again ? error : -1;
    return operands == NULL;
}

/**
 * step_timeout_queued() - A command that hangs with another behind it: the Stop Endpoint for a read that is aborted.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_timeout_queued(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    queue_reads(1);
    hang();
    xhci_td_abort_req(&test.reads[0]);
    work();
    const BOOL early = replied(&test.reads[0]);
    const LONG error = hung();

    xhc_hold_devices(FALSE);
    work();
    take(&test.reads[0]);
    if (plug(XHC_PORT_USB2, 0))
        test.error = early ? -1 : error;
    return operands == NULL;
}

/**
 * step_exhaust() - Take what is left of the driver's DMA pool.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands, or more pieces than it has room for.
 */
static BOOL step_exhaust(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    for (ULONG bytes = CHUNK_LARGEST; bytes >= CHUNK_SMALLEST; bytes /= 2u)
    {
        APTR memory;

        while (test.chunkCount < CHUNKS_MAX &&
               (memory = dma_alloc(test.ctrl->dmaPool, DMA_ALIGN_MIN, bytes)) != NULL)
            test.chunks[test.chunkCount++] = memory;
    }
    return operands == NULL && test.chunkCount < CHUNKS_MAX;
}

/**
 * step_refill() - Give it back.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_refill(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    while (test.chunkCount > 0)
        dma_free(test.ctrl->dmaPool, test.chunks[--test.chunkCount]);
    return operands == NULL;
}

/**
 * step_read_untracked() - A bulk read whose TD is written before the driver finds no memory for its record of it.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_read_untracked(void *context, const char *prefix, const char *operands)
{
    struct slab_cache *records = &test.ctrl->td_slab;
    struct Buffer buffer;
    APTR *taken = NULL;
    APTR *record;

    (void)context;
    (void)prefix;
    if (!read_buffer(operands, &buffer))
        return FALSE;
    begin();
    logic_fail_allocations(~0u);
    while ((record = slab_alloc(records)) != NULL)
    {
        *record = taken;
        taken = record;
    }
    submit(&test.reads[0], BULK_IN, &buffer);
    work();
    logic_fail_allocations(0);
    take(&test.reads[0]);
    while ((record = taken) != NULL)
    {
        taken = *record;
        slab_free(records, record);
    }
    return TRUE;
}

/**
 * stub_alloc_pooled() - AllocPooled(), the harness's unless it is the one to fail.
 * @pool: the pool.
 * @size: its size.
 *
 * Return: the memory, or NULL.
 */
static APTR stub_alloc_pooled(APTR pool asm("a0"), ULONG size asm("d0"))
{
    if (test.failing != 0 && --test.failing == 0)
        return NULL;
    return test.allocPooled(pool, size);
}

/**
 * step_fail() - Let one of the driver's next allocations fail.
 * @context: unused.
 * @prefix: unused.
 * @operands: which, the next is 1; 0 for none.
 *
 * Return: FALSE for other operands.
 */
static BOOL step_fail(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    begin();
    return logic_numbers(operands, &test.failing, 1);
}

/**
 * step_segments() - Leave the driver a few free ring segments and no memory for more.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many.
 *
 * The driver's next allocation of segments is made larger than the RAM there is.
 *
 * Return: FALSE for other operands, before a start, or when segments are taken already.
 */
static BOOL step_segments(void *context, const char *prefix, const char *operands)
{
    struct slab_cache *segments = &test.ctrl->seg_slab;
    APTR *segment;
    ULONG count;

    (void)context;
    (void)prefix;
    if (test.unit.xhci_ctrl == NULL || test.segmentCapacity != 0 || !logic_numbers(operands, &count, 1))
        return FALSE;
    begin();
    test.segmentCapacity = segments->slab_capacity;
    segments->slab_capacity = POOL_BYTES / segments->obj_size + 1u;
    while ((segment = slab_alloc(segments)) != NULL)
    {
        *segment = test.segments;
        test.segments = segment;
    }
    for (; count > 0 && (segment = test.segments) != NULL; count--)
    {
        test.segments = *segment;
        slab_free(segments, segment);
    }
    return count == 0;
}

/**
 * step_segments_back() - Give the others back.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands, or none were taken.
 */
static BOOL step_segments_back(void *context, const char *prefix, const char *operands)
{
    struct slab_cache *segments = &test.ctrl->seg_slab;
    APTR *segment;

    (void)context;
    (void)prefix;
    if (test.segmentCapacity == 0)
        return FALSE;
    begin();
    segments->slab_capacity = test.segmentCapacity;
    test.segmentCapacity = 0;
    while ((segment = test.segments) != NULL)
    {
        test.segments = *segment;
        slab_free(segments, segment);
    }
    return operands == NULL;
}

/* ---- The root hub ---- */

/**
 * ask_port() - A request to the root hub about a port. The fake exec has no OpenDevice(), so there is no
 * timer.device: a driver that waits before it answers ends the run.
 * @port: the port, from 1.
 * @direction: USB_DIR_IN or USB_DIR_OUT.
 * @request: bRequest.
 * @value: wValue.
 * @bytes: the data's size; it goes to the ram place.
 */
static void ask_port(ULONG port, UBYTE direction, UBYTE request, UWORD value, ULONG bytes)
{
    ask(ADDRESS_HUB, direction | USB_RT_PORT, request, value, (UWORD)port, bytes);
}

/**
 * step_port_plug() - Put a device on a root port, or pull it. The hub class is not told.
 * @context: unused.
 * @prefix: unused.
 * @operands: the port and the speed.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_port_plug(void *context, const char *prefix, const char *operands)
{
    ULONG numbers[2];

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, numbers, LOGIC_COUNT_OF(numbers)))
        return FALSE;
    begin();
    xhc_plug(numbers[0], numbers[1]);
    return TRUE;
}

/**
 * step_port_break() - The link of a USB 3 port fails.
 * @context: unused.
 * @prefix: unused.
 * @operands: the port.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_port_break(void *context, const char *prefix, const char *operands)
{
    ULONG port;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &port, 1))
        return FALSE;
    begin();
    xhc_break_link(port);
    return TRUE;
}

/**
 * set_port_feature() - A step that sets a feature of a port.
 * @operands: the port.
 * @feature: the feature selector.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL set_port_feature(const char *operands, UWORD feature)
{
    ULONG port;

    if (!logic_numbers(operands, &port, 1))
        return FALSE;
    begin();
    ask_port(port, USB_DIR_OUT, USB_REQ_SET_FEATURE, feature, 0);
    return TRUE;
}

/**
 * step_port_reset() - Ask for the reset of a port.
 * @context: unused.
 * @prefix: unused.
 * @operands: the port.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_port_reset(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return set_port_feature(operands, USB_PORT_FEAT_RESET);
}

/**
 * step_port_warm_reset() - Ask for the warm reset of a USB 3 port.
 * @context: unused.
 * @prefix: unused.
 * @operands: the port.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_port_warm_reset(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return set_port_feature(operands, USB_SS_PORT_FEAT_BH_RESET);
}

/**
 * step_port_clear() - Clear a change of a port.
 * @context: unused.
 * @prefix: unused.
 * @operands: the port and the change's feature selector.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_port_clear(void *context, const char *prefix, const char *operands)
{
    ULONG numbers[2];

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, numbers, LOGIC_COUNT_OF(numbers)))
        return FALSE;
    begin();
    ask_port(numbers[0], USB_DIR_OUT, USB_REQ_CLEAR_FEATURE, (UWORD)numbers[1], 0);
    return TRUE;
}

/**
 * step_port_status() - Read a port's status.
 * @context: unused.
 * @prefix: unused.
 * @operands: the port.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_port_status(void *context, const char *prefix, const char *operands)
{
    const __le16 *words = (const __le16 *)test.places[RAM].start;
    ULONG port;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &port, 1))
        return FALSE;
    begin();
    ask_port(port, USB_DIR_IN, USB_REQ_GET_STATUS, 0, sizeof(ULONG));
    test.portStatus = le16(words[0]);
    test.portChange = le16(words[1]);
    return TRUE;
}

/**
 * step_port_watch() - Wait for a change on the hub's interrupt endpoint. It is answered when there is one.
 * @context: unused.
 * @prefix: unused.
 * @operands: a port; the hub has them all.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_port_watch(void *context, const char *prefix, const char *operands)
{
    ULONG port;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &port, 1))
        return FALSE;
    begin();
    test.watch = (struct USBIORequest){.virtual_address = ADDRESS_HUB, .endpoint = HUB_INTERRUPT,
                                       .direction = DIRECTION_IN, .data_buffer = test.changes,
                                       .data_buffer_length = sizeof(test.changes)};
    send(&test.watch, CMD_REQUEST_INTERRUPT);
    take(&test.watch);
    return TRUE;
}

/**
 * step_port_end() - The reset of a port ends.
 * @context: unused.
 * @prefix: unused.
 * @operands: the port, and the speed of the device on it now.
 *
 * Return: FALSE for operands it does not understand, or without a reset.
 */
static BOOL step_port_end(void *context, const char *prefix, const char *operands)
{
    ULONG numbers[2];

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, numbers, LOGIC_COUNT_OF(numbers)))
        return FALSE;
    begin();
    if (!xhc_end_reset(numbers[0], numbers[1]))
        return FALSE;
    xhci_process_event_trb(test.ctrl);
    take(&test.watch);
    return TRUE;
}

/* ---- State ---- */

/**
 * place_of() - Name the place of the first data the controller moved.
 * @moved: the transfers.
 *
 * Return: the name.
 */
static const char *place_of(const struct XhcMoved *moved)
{
    if (moved->bytes == 0)
        return "none";
    if (test.expected != NULL && moved->start == (ULONG)test.expected)
        return "buffer";
    if (moved->start >= (ULONG)test.pool.mh_Lower && moved->start < (ULONG)test.pool.mh_Upper)
        return "pool";
    return "elsewhere";
}

/**
 * print_state() - Print what the controller saw and what the driver holds.
 * @context: unused.
 * @prefix: the step's prefix.
 */
static void print_state(const void *context, const char *prefix)
{
    const struct XhcMoved *moved = xhc_moved();
    const struct XhcFaults *faults = xhc_faults();
    const struct XhcLegacy legacy = xhc_legacy();
    char key[LOGIC_KEY_TEXT];

    (void)context;
    logic_key(key, prefix, ".error");
    kv_num(key, test.error);
    logic_print_number(prefix, ".completed", test.completed);
    logic_print_number(prefix, ".aborted", test.aborted);
    logic_print_number(prefix, ".actual", test.actual);
    logic_print_flag(prefix, ".data", test.data);
    logic_print_text(prefix, ".place", place_of(moved));
    logic_print_number(prefix, ".transfers", moved->transfers);
    logic_print_number(prefix, ".buffers", moved->buffers);
    logic_print_number(prefix, ".bytes", moved->bytes);
    logic_print_number(prefix, ".strays", faults->strays);
    logic_print_number(prefix, ".broken", faults->broken);
    logic_print_number(prefix, ".spoiled", faults->spoiled);
    logic_print_number(prefix, ".repeats", faults->repeats);
    logic_print_number(prefix, ".cache_strays", logic_cache_strays());
    logic_print_number(prefix, ".held", logic_dma_held());
    logic_print_number(prefix, ".taken", test.poolFree - test.pool.mh_Free);
    logic_print_number(prefix, ".slots", xhc_slots());
    logic_print_number(prefix, ".resets", xhc_resets());
    logic_key(key, prefix, ".port_status");
    kv_hex(key, test.portStatus);
    logic_key(key, prefix, ".port_change");
    kv_hex(key, test.portChange);
    logic_key(key, prefix, ".legacy_support");
    kv_hex(key, legacy.support);
    logic_key(key, prefix, ".legacy_control");
    kv_hex(key, legacy.control);
    logic_print_number(prefix, ".locks", (ULONG)logic_semaphores());
}

static const struct LogicStep steps[] = {
    {"tree", step_tree},
    {"start", step_start},
    {"start_32bit", step_start_32bit},
    {"start_pool", step_start_pool},
    {"firmware", step_firmware},
    {"stop", step_stop},
    {"device", step_device},
    {"destroy", step_destroy},
    {"control_in", step_control_in},
    {"control_out", step_control_out},
    {"read", step_read},
    {"write", step_write},
    {"poll", step_poll},
    {"iso_read", step_iso_read},
    {"iso_write", step_iso_write},
    {"audio_out", step_audio_out},
    {"audio_in", step_audio_in},
    {"queue", step_queue},
    {"queue_behind", step_queue_behind},
    {"abort", step_abort},
    {"abort_last", step_abort_last},
    {"abort_late", step_abort_late},
    {"abort_inside", step_abort_inside},
    {"abort_behind", step_abort_behind},
    {"stall_control", step_stall_control},
    {"stall_bulk", step_stall_bulk},
    {"clear_halt", step_clear_halt},
    {"clear_refused", step_clear_refused},
    {"hub", step_hub},
    {"stall_behind_hub", step_stall_behind_hub},
    {"timeout", step_timeout},
    {"timeout_queued", step_timeout_queued},
    {"port_plug", step_port_plug},
    {"port_break", step_port_break},
    {"port_reset", step_port_reset},
    {"port_warm_reset", step_port_warm_reset},
    {"port_clear", step_port_clear},
    {"port_status", step_port_status},
    {"port_watch", step_port_watch},
    {"port_end", step_port_end},
    {"exhaust", step_exhaust},
    {"refill", step_refill},
    {"fail", step_fail},
    {"segments", step_segments},
    {"segments_back", step_segments_back},
    {"read_untracked", step_read_untracked},
};

/**
 * add_ram() - Give Exec's list the pool's RAM and the places the controller reaches; slow is on no list.
 */
static void add_ram(void)
{
    struct ExecBase *SysBase = logic_exec();

    test.ctrl = AllocMem(sizeof(*test.ctrl), MEMF_PUBLIC | MEMF_CLEAR);
    logic_ram_block(&test.pool, POOL_BYTES);
    test.poolFree = test.pool.mh_Free;
    make_place(&test.places[RAM], "ram");
    make_place(&test.places[SLOW], "slow");
    test.places[FAR] = (struct Place){"far", (UBYTE *)FAR_START, FAR_BYTES, FALSE};

    _NewMinList((struct MinList *)&SysBase->MemList);
    AddTail(&SysBase->MemList, &test.pool.mh_Node);
    for (ULONG i = RAM; i <= FAR; i++)
    {
        logic_ram_block(&test.headers[i], 0);
        test.headers[i].mh_Lower = test.places[i].start;
        test.headers[i].mh_Upper = test.places[i].start + test.places[i].bytes;
        AddTail(&SysBase->MemList, &test.headers[i].mh_Node);
    }
}

/**
 * main() - Run the steps of the command line.
 * @argc: its words.
 * @argv: the program's name, then the steps.
 *
 * Return: the harness's code.
 */
int main(int argc, char **argv)
{
    static const struct LogicProgram program = {"dma", steps, LOGIC_COUNT_OF(steps), print_state};

    add_ram();
    logic_dma_exec(&(struct LogicDevice){work, xhc_reaches});
    /* the vector is a jmp, its target behind the opcode */
    test.allocPooled = *(AllocPooledEntry *)((UBYTE *)logic_exec() + LVO_ALLOC_POOLED + sizeof(UWORD));
    fake_library_model((struct Library *)logic_exec(),
                       &(struct FakeFunction){LVO_ALLOC_POOLED, (APTR)stub_alloc_pooled}, 1);
    test.device.utilityBase = logic_utility();
    test.unit.sysBase = logic_exec();
    test.unit.device = &test.device;
    return logic_main(&program, NULL, argc, argv);
}
