// SPDX-License-Identifier: GPL-2.0-only
/*
 * dma.c - LogicDma: every address the controller gets. The driver's own core
 * (src/xhci) runs against the controller of xhc.c, which finds everything from
 * the bus addresses alone.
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
 *   reset_device                       after a port reset: Reset Device, and its endpoints again
 *   destroy                            the device gone
 *   control_in|control_out=<buffer>    a control transfer
 *   read|write=<buffer>                a bulk transfer
 *   poll=<buffer>                      an interrupt transfer from the device
 *   iso_read|iso_write=<buffer>        an isochronous transfer
 *   streams=<count>                    streams on a second bulk endpoint
 *   stream_read=<buffer>,<stream>      a transfer on one of them
 *   streams_free                       taken back
 *   audio_out|audio_in=<place>,<n>     a running stream, through the hooks, stopped after n packets
 *   queue=<count>                      so many reads queued on a device that is slow, then all served
 *   abort=<count>                      the same, the first and the middle one aborted before
 *   abort_inside=<number>,<bytes>      two reads, that one (0 or 1) aborted when so much of the first has come
 *   stall_control|stall_bulk           a transfer that ends with a STALL; for bulk the halt cleared
 *   stall_abort_control                a control transfer aborted when it has just ended with a STALL, and one behind it
 *   stall_abort=<number>               two reads, the first ends with a STALL, and that one (0 or 1) is aborted before
 *                                      the driver knows; then the halt cleared
 *   stall_refused                      a read that ends with a STALL, a configuration before the driver knows, which the
 *                                      controller refuses; then the halt cleared
 *   clear_halt                         the halt cleared of the bulk endpoint from the device, which has none
 *   timeout                            a command that hangs and is aborted
 *   timeout_queued                     the same with a Reset Device behind it
 *   port_plug=<port>,<speed>           a device on that root port, an XHC_SPEED_ one, or none for 0; the change stays set
 *   port_break=<port>                  the link of that USB 3 port fails
 *   port_reset|port_warm_reset=<port>  the hub class asks for a reset
 *   port_clear=<port>,<feature>        it clears a change, by its feature selector
 *   port_status=<port>                 it reads the port's status
 *   port_watch=<port>                  it waits on the hub's interrupt endpoint
 *   port_end=<port>,<speed>            the reset ends, with a device of that speed, or without one for 0
 *   exhaust|refill                     take what is left of the DMA pool's RAM, give it back
 *   fail=<number>                      the driver's allocation of that number from now on fails, the first is 1, 0 for none
 *   segments=<count>|segments_back     leave the driver so many free ring segments and no memory for more, give the
 *                                      others back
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
#include <devices/timer.h>
#include <utility/hooks.h>

#include <string.h>

#include <devtree.h>
#include <minlist.h>
#include <device.h>
#include <config.h>
#include <xhci/usb_defs.h>
#include <xhci/xhci.h>
#include <xhci/xhci-commands.h>
#include <xhci/xhci-ctx-ops.h>
#include <xhci/xhci-direct.h>
#include <xhci/xhci-events.h>
#include <xhci/xhci-root-hub.h>

#include <emu68test/kv.h>
#include <emu68test/logic.h>

#include "xhc.h"

#define POOL_BYTES (3072u * 1024u) /* the RAM the DMA pool takes from */
#define WINDOW 0x10000u            /* 64 KB, where TRBs have to end; a place starts on one */
#define BUFFER_BYTES 0x30000u      /* the ram and the slow place */
#define FAR_START 0x50000000u      /* the far place */
#define FAR_BYTES 0x04000000u
#define US_PER_MS 1000u
#define TRANSFER_TIMEOUT_MS 0u /* none */
#define HOOK_ENTRY(function) ((HOOKFUNC)(void (*)(void))(function)) /* its registers are the hook's */

#define LVO_ALLOC_POOLED (-708)

#define ROOT_PORT 1u
#define HUB_INTERRUPT 2u /* endpoint 1 IN: its Device Context Index is 3 */
#define EP_BULK_IN 0x81u
#define EP_BULK_OUT 0x02u
#define EP_POLL 0x83u
#define EP_ISO_IN 0x84u
#define EP_ISO_OUT 0x05u
#define EP_STREAMS 0x86u
#define PACKET_BULK 1024u
#define PACKET_POLL 64u
#define PACKET_ISO 192u
#define INTERVAL_FRAME 4u /* 2^(4-1) microframes */
#define STREAMS_MAX 8u

#define QUEUE_MAX 1024u
#define QUEUE_BYTES 64u    /* one cache line: no copy */
#define AUDIO_SLOTS 16u    /* packets' buffers, used in turn */
#define AUDIO_STOP_MAX 256u /* intervals a stream may take to stop */
#define CHUNKS_MAX 128u
#define CHUNK_LARGEST (1024u * 1024u)
#define CHUNK_SMALLEST 64u

/* The device's endpoints; control has no descriptor. */
enum EndpointIndex : ULONG
{
    BULK_IN,
    BULK_OUT,
    POLL,
    ISO_IN,
    ISO_OUT,
    STREAMS,
    ENDPOINT_COUNT,
};

static const struct UhcdEndpointDesc descriptors[ENDPOINT_COUNT] = {
    [BULK_IN] = {.ed_Address = EP_BULK_IN, .ed_Type = UHCD_EPTYPE_BULK, .ed_MaxPacket = PACKET_BULK},
    [BULK_OUT] = {.ed_Address = EP_BULK_OUT, .ed_Type = UHCD_EPTYPE_BULK, .ed_MaxPacket = PACKET_BULK},
    [POLL] = {.ed_Address = EP_POLL, .ed_Type = UHCD_EPTYPE_INTERRUPT, .ed_MaxPacket = PACKET_POLL,
              .ed_Interval = INTERVAL_FRAME, .ed_BytesPerInterval = PACKET_POLL},
    [ISO_IN] = {.ed_Address = EP_ISO_IN, .ed_Type = UHCD_EPTYPE_ISO, .ed_MaxPacket = PACKET_ISO,
                .ed_Interval = INTERVAL_FRAME, .ed_BytesPerInterval = PACKET_ISO},
    [ISO_OUT] = {.ed_Address = EP_ISO_OUT, .ed_Type = UHCD_EPTYPE_ISO, .ed_MaxPacket = PACKET_ISO,
                 .ed_Interval = INTERVAL_FRAME, .ed_BytesPerInterval = PACKET_ISO},
    [STREAMS] = {.ed_Address = EP_STREAMS, .ed_Type = UHCD_EPTYPE_BULK, .ed_MaxPacket = PACKET_BULK,
                 .ed_MaxStreams = STREAMS_MAX},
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

/* A piece of the pool's RAM taken away from the driver. */
struct Chunk
{
    APTR memory;
    ULONG bytes;
};

typedef APTR (*AllocPooledEntry)(APTR pool asm("a0"), ULONG size asm("d0"));

static struct
{
    struct XHCIUnit unit;
    struct xhci_ctrl *ctrl;
    struct IOStdReq io;             /* the operation */
    struct IOStdReq hanging;        /* one the controller does not answer */
    struct MemHeader pool;          /* the RAM the DMA pool takes from */
    ULONG poolFree;                 /* what was free in it at first */
    struct MemHeader headers[2];    /* of ram and far: nothing left for the pool */
    struct Place places[PLACE_COUNT];
    BOOL firmware;                  /* the controllers are in a PC, whose firmware runs them */
    BOOL firmwareReleases;          /* until it is asked to stop */
    ULONG timeUs;                   /* the clock */
    __le32 counter;                 /* the same, as the driver reads it */

    ULONG handle;                   /* the device's */
    APTR control;                   /* the tokens of its endpoints */
    struct UhcdEndpointDesc endpoints[ENDPOINT_COUNT];

    struct Hook done;               /* the driver's completion hook */
    LONG error;                     /* of the last step */
    BOOL data;                      /* the data arrived whole */
    ULONG completed;                /* transfers answered in the step */
    ULONG aborted;                  /* of them, with IOERR_ABORTED */
    ULONG actual;                   /* bytes of all of them */
    const UBYTE *expected;          /* where the step's transfer starts */

    UWORD portStatus;               /* wPortStatus and wPortChange, in a step that reads them */
    UWORD portChange;
    UBYTE changes[sizeof(ULONG)];   /* what the root hub's interrupt endpoint brought */
    struct timerequest sleep;       /* the unit task's, for a device the fake exec does not have */

    const struct Place *audioPlace;
    ULONG audioSlot;                /* the next packet's buffer */

    struct Chunk chunks[CHUNKS_MAX];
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
 * done_hook() - The driver's answer to a transfer.
 * @hook: unused.
 * @object: unused.
 * @done: the answer.
 *
 * Return: 0.
 */
static ULONG done_hook(struct Hook *hook asm("a0"), APTR object asm("a2"), const struct UhcdXferDone *done asm("a1"))
{
    const BYTE error = (BYTE)done->uxd_Error;

    (void)hook;
    (void)object;
    test.completed++;
    test.actual += done->uxd_Actual;
    if (error == IOERR_ABORTED)
        test.aborted++;
    else if (error != UHIOERR_NO_ERROR)
        test.error = error;
    return 0;
}

/**
 * replied() - Look whether the driver answered an operation since the last one was sent.
 * @io: the operation.
 *
 * Return: TRUE if so.
 */
static BOOL replied(const struct IOStdReq *io)
{
    const struct LogicCall *calls;
    const ULONG count = logic_calls(&calls);

    for (ULONG i = 0; i < count; i++)
        if (calls[i].kind == LOGIC_REPLYMSG && calls[i].target == io)
            return TRUE;
    return FALSE;
}

/**
 * send() - Send an operation to the driver, and let it work.
 * @io: the request for it.
 * @command: the NSCMD_USB_ command.
 * @block: its parameters.
 *
 * Return: TRUE when it is answered, the error in @io.
 */
static BOOL send(struct IOStdReq *io, UWORD command, APTR block)
{
    memset(io, 0, sizeof(*io));
    io->io_Command = command;
    io->io_Data = block;
    io->io_Unit = &test.unit.unit;
    logic_calls_clear();
    if (xhci_ctxops_process(io) == COMMAND_PROCESSED)
        return TRUE;
    work();
    return replied(io);
}

/**
 * operate() - Send an operation that has to succeed.
 * @command: the command.
 * @block: its parameters.
 *
 * Return: FALSE when it failed: the error is the step's.
 */
static BOOL operate(UWORD command, APTR block)
{
    test.error = send(&test.io, command, block) ? test.io.io_Error : -1;
    return test.error == 0;
}

/**
 * submit() - Hand a transfer to the driver.
 * @token: the endpoint's.
 * @buffer: its data.
 * @stream: the stream, 0 without.
 * @cookie: to tell it by.
 */
static void submit(APTR token, const struct Buffer *buffer, UWORD stream, ULONG cookie)
{
    const LONG error = xhci_direct_submit(&test.unit, token, buffer->start, buffer->bytes, TRANSFER_TIMEOUT_MS,
                                          stream, 0, (APTR)cookie);

    if (error != UHIOERR_NO_ERROR)
        test.error = error;
}

/**
 * control() - A control transfer.
 * @request_type: bmRequestType.
 * @request: bRequest.
 * @index: wIndex.
 * @data: the data.
 * @bytes: its size.
 */
static void control(UBYTE request_type, UBYTE request, UWORD index, APTR data, ULONG bytes)
{
    const struct UhcdSetupData setup = {
        .usd_RequestType = request_type,
        .usd_Request = request,
        .usd_Index = le16(index),
        .usd_Length = le16((u16)bytes),
    };
    const LONG error =
        xhci_direct_ctrl_submit(&test.unit, test.control, &setup, data, bytes, TRANSFER_TIMEOUT_MS, NULL);

    if (error != UHIOERR_NO_ERROR)
        test.error = error;
    work();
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
        test.unit.xhci_ctrl = test.ctrl;
    test.ctrl->sleep_timer.sysBase = logic_exec();
    test.ctrl->sleep_timer.req = &test.sleep;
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
 * configure() - Give the device its endpoints.
 *
 * Return: FALSE when that failed.
 */
static BOOL configure(void)
{
    struct UhcdConfigureEndpoints block = {.ceo_DeviceHandle = test.handle, .ceo_ConfigValue = 1,
                                           .ceo_NumAdd = ENDPOINT_COUNT, .ceo_Add = test.endpoints,
                                           .ceo_Flags = UHCD_CEF_REPLACE};

    memcpy(test.endpoints, descriptors, sizeof(test.endpoints));
    return operate(NSCMD_USB_CONFIGURE_ENDPOINTS, &block);
}

/**
 * step_device() - Attach to the driver, and make a device with all its endpoints.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_device(void *context, const char *prefix, const char *operands)
{
    struct UhcdAttach hello = {.ato_DoneHook = &test.done};
    struct UhcdCreateDevice create = {.cdo_ParentHandle = UHCD_HANDLE_ROOTHUB, .cdo_HubPort = ROOT_PORT,
                                      .cdo_Speed = UHCD_SPEED_SUPER};

    (void)context;
    (void)prefix;
    begin();
    test.done.h_Entry = HOOK_ENTRY(done_hook);
    if (operate(NSCMD_USB_ATTACH, &hello) && operate(NSCMD_USB_CREATE_DEVICE, &create))
    {
        test.handle = create.cdo_DeviceHandle;
        test.control = create.cdo_Ep0Token;
        configure();
    }
    return operands == NULL;
}

/**
 * step_reset_device() - The device after a port reset.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_reset_device(void *context, const char *prefix, const char *operands)
{
    struct UhcdResetDevice block = {test.handle};

    (void)context;
    (void)prefix;
    begin();
    if (operate(NSCMD_USB_RESET_DEVICE, &block))
        configure();
    return operands == NULL;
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
    struct UhcdDestroyDevice block = {test.handle};

    (void)context;
    (void)prefix;
    begin();
    operate(NSCMD_USB_DESTROY_DEVICE, &block);
    work(); /* the operation does not wait for the controller */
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
    struct Buffer buffer;

    (void)context;
    (void)prefix;
    if (!read_buffer(operands, &buffer))
        return FALSE;
    prepare(&buffer, TRUE);
    control(USB_DIR_IN | USB_TYPE_VENDOR, 0, 0, buffer.start, buffer.bytes);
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
    struct Buffer buffer;

    (void)context;
    (void)prefix;
    if (!read_buffer(operands, &buffer))
        return FALSE;
    prepare(&buffer, FALSE);
    control(USB_TYPE_VENDOR, 0, 0, buffer.start, buffer.bytes);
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
    prepare(&buffer, (descriptors[index].ed_Address & USB_DIR_IN) != 0);
    submit(test.endpoints[index].ed_Token, &buffer, 0, 1);
    xhc_serve(descriptors[index].ed_Type == UHCD_EPTYPE_ISO ? 1u : 0u);
    work();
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

/* ---- Streams ---- */

/**
 * step_streams() - Give the second bulk endpoint streams.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_streams(void *context, const char *prefix, const char *operands)
{
    struct UhcdStreams block = {.sto_DeviceHandle = test.handle, .sto_EpAddress = EP_STREAMS};
    ULONG count;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &count, 1))
        return FALSE;
    begin();
    block.sto_NumStreams = (UWORD)count;
    operate(NSCMD_USB_ALLOC_STREAMS, &block);
    return TRUE;
}

/**
 * step_streams_free() - Take them back.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_streams_free(void *context, const char *prefix, const char *operands)
{
    struct UhcdStreams block = {.sto_DeviceHandle = test.handle, .sto_EpAddress = EP_STREAMS};

    (void)context;
    (void)prefix;
    begin();
    operate(NSCMD_USB_FREE_STREAMS, &block);
    return operands == NULL;
}

/**
 * step_stream_read() - A transfer on a stream.
 * @context: unused.
 * @prefix: unused.
 * @operands: the buffer, and the stream.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_stream_read(void *context, const char *prefix, const char *operands)
{
    const char *rest;
    ULONG numbers[3];
    const struct Place *place = find_place(operands, &rest);
    struct Buffer buffer;

    (void)context;
    (void)prefix;
    if (place == NULL || !logic_numbers(rest, numbers, LOGIC_COUNT_OF(numbers)) ||
        !make_buffer(&buffer, place, numbers[0], numbers[1]))
        return FALSE;
    prepare(&buffer, TRUE);
    submit(test.endpoints[STREAMS].ed_Token, &buffer, (UWORD)numbers[2], 1);
    work();
    finish(&buffer);
    return TRUE;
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
 * run_audio() - Run a stream, and stop it.
 * @block: the endpoint and the hooks.
 * @packets: how many packets it runs for.
 */
static void run_audio(struct UhcdIsoHooks *block, ULONG packets)
{
    if (!operate(NSCMD_USB_REGISTER_HOOKS, block) || !operate(NSCMD_USB_START_STREAM, block))
        return;
    for (ULONG i = 0; i < packets; i++)
    {
        xhc_serve(1);
        work();
    }

    BOOL stopped = send(&test.io, NSCMD_USB_STOP_STREAM, block);
    for (ULONG i = 0; i < AUDIO_STOP_MAX && !stopped; i++)
    {
        xhc_serve(1);
        work();
        stopped = replied(&test.io);
    }
    xhc_serve(0);
    test.error = stopped ? test.io.io_Error : -1;
    if (test.error == 0)
        operate(NSCMD_USB_UNREGISTER_HOOKS, block);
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
    static struct USBIsoHooks hooks = {.uih_OutRequestHook = &request, .uih_OutDoneHook = &out,
                                       .uih_InRequestHook = &request, .uih_InDoneHook = &in};
    struct UhcdIsoHooks block = {.uio_DeviceHandle = test.handle, .uio_EpAddress = descriptors[index].ed_Address,
                                 .uio_Hooks = &hooks};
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
    run_audio(&block, packets);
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
 * queue_reads() - Queue reads on a device that does not answer yet.
 * @operands: how many.
 * @count: set to that.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL queue_reads(const char *operands, ULONG *count)
{
    if (!logic_numbers(operands, count, 1) || *count == 0 || *count > QUEUE_MAX)
        return FALSE;
    begin();
    test.expected = test.places[RAM].start;
    fill(test.places[RAM].start, *count * QUEUE_BYTES, 0xffu);
    xhc_hold_devices(TRUE);
    for (ULONG i = 0; i < *count; i++)
    {
        const struct Buffer buffer = {&test.places[RAM], test.places[RAM].start + i * QUEUE_BYTES, QUEUE_BYTES};

        submit(test.endpoints[BULK_IN].ed_Token, &buffer, 0, i + 1u);
        work();
    }
    return TRUE;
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
    if (!queue_reads(operands, &count))
        return FALSE;
    serve_reads(count, TRUE, TRUE);
    return TRUE;
}

/**
 * step_abort() - Many reads, two of them aborted.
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
    if (!queue_reads(operands, &count))
        return FALSE;
    xhci_direct_abort(&test.unit, test.endpoints[BULK_IN].ed_Token, (APTR)1u);
    work();
    xhci_direct_abort(&test.unit, test.endpoints[BULK_IN].ed_Token, (APTR)(count / 2u + 1u));
    work();
    serve_reads(count, FALSE, FALSE);
    return TRUE;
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
        submit(test.endpoints[BULK_IN].ed_Token, &reads[i], 0, i + 1u);
    work();
    xhci_direct_abort(&test.unit, test.endpoints[BULK_IN].ed_Token, (APTR)(values[0] + 1u));
    work();
    xhc_hold_devices(FALSE);
    work();
    test.data = is_pattern(start, values[0] == 0 ? values[1] : 2u * WINDOW) &&
                is_pattern(reads[1].start, QUEUE_BYTES) == (values[0] == 0);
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
    (void)context;
    (void)prefix;
    begin();
    xhc_stall();
    control(USB_DIR_IN | USB_TYPE_VENDOR, 0, 0, test.places[RAM].start, PACKET_POLL);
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
    struct Buffer buffer;

    (void)context;
    (void)prefix;
    begin();
    xhc_stall();
    make_buffer(&buffer, &test.places[RAM], 0, PACKET_BULK);
    submit(test.endpoints[BULK_IN].ed_Token, &buffer, 0, 1);
    work();
    control(USB_RECIP_ENDPOINT, USB_REQ_CLEAR_FEATURE, EP_BULK_IN, NULL, 0);
    return operands == NULL;
}

/**
 * step_stall_abort_control() - A control transfer aborted when it has just ended with a STALL, and one behind it.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_stall_abort_control(void *context, const char *prefix, const char *operands)
{
    const struct UhcdSetupData setup = {
        .usd_RequestType = USB_DIR_IN | USB_TYPE_VENDOR,
        .usd_Length = le16(PACKET_POLL),
    };
    UBYTE *start = test.places[RAM].start;

    (void)context;
    (void)prefix;
    begin();
    xhc_stall();
    for (ULONG i = 0; i < 2u; i++)
        test.error = xhci_direct_ctrl_submit(&test.unit, test.control, &setup, start + i * PACKET_POLL, PACKET_POLL,
                                             TRANSFER_TIMEOUT_MS, (APTR)(i + 1u));
    xhc_run(); /* the STALL is in the event ring, the driver has not read it */
    xhci_direct_abort(&test.unit, test.control, (APTR)1u);
    work();
    return operands == NULL;
}

/**
 * step_stall_abort() - Two reads, one of them aborted when the first has just ended with a STALL; the halt cleared.
 * @context: unused.
 * @prefix: unused.
 * @operands: which one, 0 or 1.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_stall_abort(void *context, const char *prefix, const char *operands)
{
    ULONG which;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &which, 1) || which > 1u)
        return FALSE;
    begin();
    xhc_stall();
    for (ULONG i = 0; i < 2u; i++)
    {
        const struct Buffer buffer = {&test.places[RAM], test.places[RAM].start + i * QUEUE_BYTES, QUEUE_BYTES};

        submit(test.endpoints[BULK_IN].ed_Token, &buffer, 0, i + 1u);
    }
    xhc_run(); /* the STALL is in the event ring, the driver has not read it */
    xhci_direct_abort(&test.unit, test.endpoints[BULK_IN].ed_Token, (APTR)(which + 1u));
    work();
    control(USB_RECIP_ENDPOINT, USB_REQ_CLEAR_FEATURE, EP_BULK_IN, NULL, 0);
    return TRUE;
}

/**
 * step_stall_refused() - A configuration when a read has just ended with a STALL. The controller refuses it, so the
 * endpoints stay; the halt cleared.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_stall_refused(void *context, const char *prefix, const char *operands)
{
    const struct Buffer buffer = {&test.places[RAM], test.places[RAM].start, PACKET_BULK};
    struct UhcdEndpointDesc kept[ENDPOINT_COUNT];

    (void)context;
    (void)prefix;
    begin();
    xhc_stall();
    submit(test.endpoints[BULK_IN].ed_Token, &buffer, 0, 1);
    xhc_run(); /* the STALL is in the event ring, the driver has not read it */
    memcpy(kept, test.endpoints, sizeof(kept));
    xhc_refuse_configuration();
    if (configure())
        return FALSE;
    memcpy(test.endpoints, kept, sizeof(kept));
    test.error = 0; /* the configuration's; the read's was answered before it or comes now */
    control(USB_RECIP_ENDPOINT, USB_REQ_CLEAR_FEATURE, EP_BULK_IN, NULL, 0);
    return operands == NULL;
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
    control(USB_RECIP_ENDPOINT, USB_REQ_CLEAR_FEATURE, EP_BULK_IN, NULL, 0);
    return operands == NULL;
}

/**
 * hang() - Have the driver make a second device, and the controller not answer.
 * @create: the request's parameters, filled in.
 *
 * Return: FALSE when the driver answered at once.
 */
static BOOL hang(struct UhcdCreateDevice *create)
{
    *create = (struct UhcdCreateDevice){.cdo_ParentHandle = UHCD_HANDLE_ROOTHUB_USB2, .cdo_HubPort = ROOT_PORT,
                                        .cdo_Speed = UHCD_SPEED_HIGH};
    begin();
    xhc_hold_commands(TRUE);
    return !send(&test.hanging, NSCMD_USB_CREATE_DEVICE, create);
}

/**
 * step_timeout() - A command that hangs; then the same again, and what it made taken away.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_timeout(void *context, const char *prefix, const char *operands)
{
    struct UhcdCreateDevice create;
    const BOOL hung = hang(&create);

    (void)context;
    (void)prefix;
    pass_time(CMD_TIMEOUT_MS + 1u);
    const LONG error = hung && replied(&test.hanging) ? test.hanging.io_Error : -1;

    if (operate(NSCMD_USB_CREATE_DEVICE, &create))
    {
        struct UhcdDestroyDevice destroy = {create.cdo_DeviceHandle};

        operate(NSCMD_USB_DESTROY_DEVICE, &destroy);
        work();
    }
    if (test.error == 0)
        test.error = error;
    return operands == NULL;
}

/**
 * step_timeout_queued() - A command that hangs with another behind it, a Reset Device.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_timeout_queued(void *context, const char *prefix, const char *operands)
{
    struct UhcdCreateDevice create;
    struct UhcdResetDevice reset = {test.handle};
    const BOOL hung = hang(&create);
    const BOOL early = send(&test.io, NSCMD_USB_RESET_DEVICE, &reset);

    (void)context;
    (void)prefix;
    pass_time(CMD_TIMEOUT_MS + 1u);
    const LONG error = hung && replied(&test.hanging) ? test.hanging.io_Error : -1;

    test.error = !early && replied(&test.io) ? test.io.io_Error : -1;
    if (test.error == 0 && configure())
        test.error = error;
    return operands == NULL;
}

/**
 * step_exhaust() - Take what is left of the DMA pool's RAM.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_exhaust(void *context, const char *prefix, const char *operands)
{
    struct ExecBase *SysBase = logic_exec();

    (void)context;
    (void)prefix;
    begin();
    for (ULONG bytes = CHUNK_LARGEST; bytes >= CHUNK_SMALLEST; bytes /= 2u)
    {
        APTR memory;

        while (test.chunkCount < CHUNKS_MAX && (memory = Allocate(&test.pool, bytes)) != NULL)
            test.chunks[test.chunkCount++] = (struct Chunk){memory, bytes};
    }
    return operands == NULL;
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
    struct ExecBase *SysBase = logic_exec();

    (void)context;
    (void)prefix;
    begin();
    while (test.chunkCount > 0)
    {
        const struct Chunk *chunk = &test.chunks[--test.chunkCount];

        Deallocate(&test.pool, chunk->memory, chunk->bytes);
    }
    return operands == NULL;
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
 * hub_token() - Name an endpoint of the root hub that has a port: the USB 2 ports are one hub, the USB 3 ones another.
 * @port: the port.
 * @endpoint: the endpoint's Device Context Index, less 1.
 *
 * Return: the token.
 */
static APTR hub_token(ULONG port, UBYTE endpoint)
{
    return xhci_direct_roothub_token(port == XHC_PORT_USB2 ? RH_VIEW_USB2 : RH_VIEW_SS, endpoint);
}

/**
 * serve_hub() - Have the driver serve what was sent to the root hub, as the unit task takes it from its port.
 */
static void serve_hub(void)
{
    struct Message *message;

    while ((message = logic_port_take()) != NULL)
        xhci_direct_rh_submit((struct IORequest *)message);
}

/**
 * ask_port() - A request to the root hub about a port. There is no timer.device here and the fake exec has no
 * DoIO(): a driver that waits before it answers ends the run.
 * @port: the port, from 1.
 * @direction: USB_DIR_IN or USB_DIR_OUT.
 * @request: bRequest.
 * @value: wValue.
 * @bytes: the data's size; it goes to the ram place.
 */
static void ask_port(ULONG port, UBYTE direction, UBYTE request, UWORD value, ULONG bytes)
{
    const struct UhcdSetupData setup = {
        .usd_RequestType = direction | USB_RT_PORT,
        .usd_Request = request,
        .usd_Value = le16(value),
        .usd_Index = le16((u16)(port == XHC_PORT_USB2 ? 1u : port - XHC_PORT_USB2)), /* each hub counts from 1 */
        .usd_Length = le16((u16)bytes),
    };
    const LONG error = xhci_direct_ctrl_submit(&test.unit, hub_token(port, 0), &setup, test.places[RAM].start, bytes,
                                               TRANSFER_TIMEOUT_MS, NULL);

    if (error != UHIOERR_NO_ERROR)
        test.error = error;
    serve_hub();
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
 * @operands: a port of the hub.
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
    test.error = xhci_direct_submit(&test.unit, hub_token(port, HUB_INTERRUPT), test.changes, sizeof(test.changes),
                                    TRANSFER_TIMEOUT_MS, 0, 0, NULL);
    serve_hub();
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
    {"reset_device", step_reset_device},
    {"destroy", step_destroy},
    {"control_in", step_control_in},
    {"control_out", step_control_out},
    {"read", step_read},
    {"write", step_write},
    {"poll", step_poll},
    {"iso_read", step_iso_read},
    {"iso_write", step_iso_write},
    {"streams", step_streams},
    {"stream_read", step_stream_read},
    {"streams_free", step_streams_free},
    {"audio_out", step_audio_out},
    {"audio_in", step_audio_in},
    {"queue", step_queue},
    {"abort", step_abort},
    {"abort_inside", step_abort_inside},
    {"stall_control", step_stall_control},
    {"stall_bulk", step_stall_bulk},
    {"stall_abort_control", step_stall_abort_control},
    {"stall_abort", step_stall_abort},
    {"stall_refused", step_stall_refused},
    {"clear_halt", step_clear_halt},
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
    test.unit.sysBase = logic_exec();
    return logic_main(&program, NULL, argc, argv);
}
