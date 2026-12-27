// SPDX-License-Identifier: GPL-2.0-only
#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/bcmpcie_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#define BCMPCIE_BASE_NAME pcielibBase
#include <proto/bcmpcie.h>
#endif

#include <exec/types.h>
#include <exec/resident.h>
#include <exec/io.h>
#include <exec/devices.h>
#include <exec/errors.h>
#include <dos/dosextens.h>


#include <libraries/openpci.h>
#include <libraries/pci_constants.h>

#include <devices/newstyle.h>
#include <devices/usbhcd_context.h>

#include <device.h>
#include <config.h>
#include <emu68_features.h>
#include <minlist.h>
#include <debug.h>
#include <xhci/xhci.h>

/*
    Put the function at the very beginning of the file in order to avoid
    unexpected results when user executes the device by mistake
*/
int doNotExecute(void);
int __attribute__((used, section(".text.entry"))) doNotExecute(void)
{
    return -1;
}

/*
    Put this marker at the very end of your executable. It's not absolutely
    mandatory but will let rom tag scanner of exec.library work better/faster.
*/
extern const UBYTE endOfCode;

/*
    Const fields containing name of device and ID string. Note! It's not the
    version string as in case of executables (i.e. the $VER:), but rather
    "name version.revision (date)" string.
*/
static const char deviceName[] = DEVICE_NAME;
static const char deviceIdString[] = DEVICE_IDSTRING;
static const APTR initTable[4];

/*
    Resident structure describing the object. RTF_AUTOINIT means the rt_Init field
    points to the initializer table defined below. RTF_COLDSTART defines when the
    object will be initialized (coldstart means, before dos.library, after scheduler
    is started)
*/
static struct Resident const xhciDeviceResident __attribute__((used, section(".text.modhdr"))) = {
    RTC_MATCHWORD,
    (struct Resident *)&xhciDeviceResident,
    (APTR)&endOfCode,
    RTF_AUTOINIT | RTF_COLDSTART,
    DEVICE_VERSION,
    NT_DEVICE,
    DEVICE_PRIORITY,
    (APTR)&deviceName,
    (APTR)&deviceIdString,
    (APTR)&initTable};

/*
    Initializer table. First field is the size of structure describing the object,
    can be sizeof(struct Library), sizeof(struct Device) or any size necessary to
    store user defined object extending the Device structure.
*/
APTR initFunction(struct XHCIDevice *base asm("d0"), ULONG segList asm("a0"), struct ExecBase *SysBase asm("a6"));

static const APTR funcTable[];
static const APTR initTable[4] = {
    (APTR)sizeof(struct XHCIDevice),
    (APTR)funcTable,
    NULL,
    (APTR)initFunction};

void openLib(struct IORequest *io asm("a1"), LONG unitNumber asm("d0"), ULONG flags asm("d1"), struct XHCIDevice *base asm("a6"));
ULONG closeLib(struct IORequest *io asm("a1"), struct XHCIDevice *base asm("a6"));
ULONG expungeLib(struct XHCIDevice *base asm("a6"));
APTR extFunc(struct XHCIDevice *base asm("a6"));
void beginIO(struct IORequest *io asm("a1"), struct XHCIDevice *base asm("a6"));
LONG abortIO(struct IORequest *io asm("a1"), struct XHCIDevice *base asm("a6"));

static const APTR funcTable[] = {
    (APTR)openLib,
    (APTR)closeLib,
    (APTR)expungeLib,
    (APTR)extFunc,
    (APTR)beginIO,
    (APTR)abortIO,
    (APTR)-1};

s32 xhci_open_pcie_library(struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    /* Opened once per device open count: xhci_close_libraries() closes it once,
     * when the last unit closes. */
    if (base->pcieBase != NULL)
        return 0;

    /* v2: the typed multi-vector interrupt API (AllocIntVectors, LVO -342…) is
     * only present in bcmpcie.library 2.0.  Requesting v2 makes the open fail
     * cleanly against an older 1.x library rather than crashing on a call that
     * lands past its function table. */
    base->pcieBase = OpenLibrary((CONST_STRPTR) "bcmpcie.library", 2);
    if (base->pcieBase == NULL)
    {
        Kprintf("[xhci] %s: Failed to open %s\n", __func__, "bcmpcie.library");
        return -1;
    }

    struct Library *pcielibBase = base->pcieBase;
    UWORD flags = pci_bus();
    if (!(flags & BCM2711PCIeBus))
    {
        Kprintf("[xhci] %s: %s bus flags=0x%04lx, BCM2711PCIeBus not set\n", __func__, "bcmpcie.library", (ULONG)flags);
        CloseLibrary(pcielibBase);
        base->pcieBase = NULL;
        return -1;
    }

    return 0;
}

static void xhci_close_libraries(struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    if (base->pcieBase != NULL)
    {
        CloseLibrary(base->pcieBase);
        base->pcieBase = NULL;
    }

    if (base->gic400Base != NULL)
    {
        CloseLibrary(base->gic400Base);
        base->gic400Base = NULL;
    }

    if (base->utilityBase != NULL)
    {
        CloseLibrary(base->utilityBase);
        base->utilityBase = NULL;
    }
}

static s32 xhci_open_libraries(struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    if (base->utilityBase != NULL && base->gic400Base != NULL)
        return 0;

    xhci_close_libraries(base);

    base->utilityBase = OpenLibrary((CONST_STRPTR) "utility.library", LIB_MIN_VERSION);
    if (base->utilityBase == NULL)
    {
        Kprintf("[xhci] %s: Failed to open utility.library\n", __func__);
        return -1;
    }

    base->gic400Base = OpenLibrary((CONST_STRPTR) "gic400.library", 0);
    if (base->gic400Base == NULL)
    {
        Kprintf("[xhci] %s: Failed to open gic400.library\n", __func__);
        xhci_close_libraries(base);
        return -1;
    }

    return 0;
}

/* ColdReboot leaves PCI configuration intact. Clear just the enable bits
 * on the halted function before the next PCI probe sizes its BARs. */
static BOOL clear_pci_enable(struct Library *pcielibBase, struct pci_dev *pd,
                             UBYTE reg, UWORD enable)
{
    UWORD value = pci_read_config_word(reg, pd);
    if (value == 0xffffU)
        return FALSE;
    if (!(value & enable))
        return TRUE;

    pci_write_config_word(reg, (UWORD)(value & ~enable), pd);
    return !(pci_read_config_word(reg, pd) & enable);
}

static BOOL clear_message_enable(struct Library *pcielibBase, struct pci_dev *pd,
                                 UBYTE capability, UBYTE flags, UWORD enable)
{
    ULONG offset = FindCapability(pd, capability);
    if (!offset)
        return TRUE;
    if (offset > 0xffU - flags - 1)
        return FALSE;

    return clear_pci_enable(pcielibBase, pd, (UBYTE)(offset + flags), enable);
}

static void xhci_reset_pci(struct Library *pcielibBase, struct xhci_ctrl *ctrl,
                           struct Interrupt *isr)
{
    struct pci_dev *pd = ctrl->pci_dev;

    /* A halted controller can still leave its INTx route enabled across
     * reboot. Remove only this server and let the provider mask the line. */
    if (GetIntVectorType(pd) == PCI_IRQ_INTX)
    {
        RemIntVectorServer(pd, 0, isr);
    }

    /* Try each independently even if another bit fails to clear. */
    BOOL msi = clear_message_enable(pcielibBase, pd, PCI_CAP_ID_MSI,
                                    PCI_MSI_FLAGS, PCI_MSI_FLAGS_ENABLE);
    BOOL msix = clear_message_enable(pcielibBase, pd, PCI_CAP_ID_MSIX,
                                     PCI_MSIX_FLAGS, PCI_MSIX_FLAGS_ENABLE);
    BOOL master = clear_pci_enable(pcielibBase, pd, PCI_COMMAND, PCI_COMMAND_MASTER);

    if (!msi || !msix || !master)
    {
        Kprintf("xhci: PCI reset quiesce failed\n");
        return;
    }

    /* Halting preserves the slots and event ring. Discard them before
     * the next OS session reuses the buffers for a different purpose. */
    if (xhci_reset(ctrl->hcor))
        Kprintf("xhci: controller reset failed before reboot\n");
}

/* reset_guard prepare: halt every controller so ring/event/MSI DMA stops
 * before the machine resets. */
static void xhci_reset_prepare(APTR user)
{
    struct XHCIDevice *base = user;

    for (struct MinNode *node = base->units.mlh_Head; node->mln_Succ != NULL; node = node->mln_Succ)
    {
        struct XHCIUnit *unit = (struct XHCIUnit *)node;

        struct xhci_ctrl *ctrl = unit->xhci_ctrl;
        if (!ctrl || !xhci_reset_quiesce(ctrl))
            continue;

        /* PCI configuration calls may take a semaphore. Keep interrupt
         * and supervisor callers on the MMIO-only halt path. */
        if (ctrl->pci_dev && reset_guard_can_wait(&base->resetGuard))
            xhci_reset_pci(base->pcieBase, ctrl, &unit->irq_isr);
    }
}

/*
 * xhci_reset_defer - reset_guard defer callback: Ctrl-Amiga-Amiga.
 *
 * Interrupt context, called from the keyboard reset handler.  A unit whose
 * task runs keeps its controller going: filesystems on USB drives still have
 * to write their pending data, from their own tasks, after their own handlers
 * ran.  Its unit task sees resetWarned on the next tick and halts the
 * controller once bulk traffic stops (xhci_reset_warn_tick).  A controller
 * with no task to drain it is halted here, as the inline path would; with no
 * unit left to wait for, the reset is reported done at once.
 */
static void xhci_reset_defer(APTR user)
{
    struct XHCIDevice *base = user;
    UWORD draining = 0;

    for (struct MinNode *node = base->units.mlh_Head; node->mln_Succ != NULL; node = node->mln_Succ)
    {
        struct XHCIUnit *unit = (struct XHCIUnit *)node;

        if (!unit->xhci_ctrl)
            continue;
        if (unit->task)
            draining++;
        else
            xhci_reset_quiesce(unit->xhci_ctrl);
    }
    base->resetPendingUnits = draining;
    base->resetWarned = 1;

    if (draining == 0)
        reset_guard_done(&base->resetGuard);
}

/* One unit has halted its controller after the warning; the last one tells
 * keyboard.device we are done. */
void xhci_device_reset_unit_done(struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    BOOL last;

    Forbid();
    last = base->resetPendingUnits > 0 && --base->resetPendingUnits == 0;
    Permit();

    if (last)
        reset_guard_done(&base->resetGuard);
}

APTR initFunction(struct XHCIDevice *base asm("d0"), ULONG segList asm("a0"), struct ExecBase *SysBase asm("a6"))
{
    KprintfT("[xhci] %s: Initializing device\n", __func__);

    if (!emu68_has_dcache_range_ops(SysBase))
    {
        Kprintf("[xhci] %s: rangeops build, but Emu68 lacks dcache-range-ops rev 1 - refusing to load. Install the standard driver package or update Emu68.\n", __func__);
        ULONG size = (ULONG)base->device.dd_Library.lib_NegSize + base->device.dd_Library.lib_PosSize;
        FreeMem((APTR)((ULONG)base - base->device.dd_Library.lib_NegSize), size);
        return NULL;
    }

    base->segList = segList;
    base->sysBase = SysBase;
    base->device.dd_Library.lib_Revision = DEVICE_REVISION;
    _NewMinList(&base->units);
    base->utilityBase = NULL;
    base->gic400Base = NULL;
    base->pcieBase = NULL;

    base->resetWarned = 0;
    base->resetPendingUnits = 0;
    InitSemaphore(&base->openLock);
    if (reset_guard_install(&base->resetGuard, SysBase, xhci_reset_prepare, base,
                            (CONST_STRPTR)"xhci.device"))
        reset_guard_set_defer(&base->resetGuard, xhci_reset_defer);
    else
        Kprintf("[xhci] %s: reset guard install failed\n", __func__);

    return base;
}

/*
 * open_device - OpenDevice()'s work, under openLock (openLib()).
 */
static void open_device(struct IORequest *io, LONG unitNumber, ULONG flags __attribute__((unused)),
                        struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    BOOL firstOpen = FALSE;
    BOOL createdUnit = FALSE;

    KprintfT("[xhci] %s: Opening device with unit number %ld and flags %lx\n", __func__, unitNumber, flags);

    if (io->io_Message.mn_Length < sizeof(struct IOStdReq))
    {
        Kprintf("[xhci] %s: Invalid request length %lu\n", __func__, (ULONG)io->io_Message.mn_Length);
        io->io_Error = IOERR_OPENFAIL;
        io->io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
        io->io_Unit = NULL;
        return;
    }

    // Seek through the list of units to find the one with the requested unit number
    struct XHCIUnit *unit = NULL;
    for (struct MinNode *node = base->units.mlh_Head; node->mln_Succ != NULL; node = node->mln_Succ)
    {
        struct XHCIUnit *currentUnit = (struct XHCIUnit *)node;
        if (currentUnit->unitNumber == unitNumber)
        {
            unit = currentUnit;
            break;
        }
    }

    if (unit == NULL)
    {
        KprintfT("[xhci] %s: Allocating unit structure\n", __func__);
        unit = AllocMem(sizeof(struct XHCIUnit), MEMF_FAST | MEMF_PUBLIC | MEMF_CLEAR);
        if (unit == NULL)
        {
            Kprintf("[xhci]%s: Failed to allocate unit\n", __func__);
            io->io_Error = IOERR_OPENFAIL;
            io->io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
            io->io_Unit = NULL;
            return;
        }
        unit->sysBase = base->sysBase;
        unit->device = base;
        AddTailMinList(&base->units, (struct MinNode *)unit);
        createdUnit = TRUE;
    }

    if (unit->unit.unit_OpenCnt > 0)
    {
        KprintfT("[xhci] %s: Unit is already open, we only support exclusive access\n", __func__);
        io->io_Error = IOERR_UNITBUSY;
        io->io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
        io->io_Unit = NULL;
        return;
    }

    firstOpen = (base->device.dd_Library.lib_OpenCnt == 0);
    if (firstOpen && xhci_open_libraries(base) != 0)
        goto err_free_unit;

    int result = UnitOpen(unit, unitNumber);
    if (result != UHIOERR_NO_ERROR)
    {
        Kprintf("[xhci] %s: Failed to open unit, error code %ld\n", __func__, result);
        goto err_close_libs;
    }

    KprintfT("[xhci] %s: Unit opened successfully\n", __func__);
    io->io_Unit = (struct Unit *)unit;
    base->device.dd_Library.lib_OpenCnt++;
    base->device.dd_Library.lib_Flags &= (UBYTE)~LIBF_DELEXP;
    io->io_Message.mn_Node.ln_Type = NT_REPLYMSG;

    /* In contrast to normal library there is no need to return anything */
    return;

err_close_libs:
    if (firstOpen)
        xhci_close_libraries(base);
err_free_unit:
    io->io_Error = IOERR_OPENFAIL;
    io->io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
    io->io_Unit = NULL;
    /* closeLib frees a unit on its last close, so a unit that failed to open
     * here can only be the one created above. */
    if (createdUnit)
    {
        RemoveMinNode((struct MinNode *)unit);
        FreeMem(unit, sizeof(struct XHCIUnit));
    }
}

/*
 * openLib - OpenDevice().  Exec calls it under Forbid(), which the open's
 * waits break: openLock keeps a close, or another open, from running in
 * between, and an expunge out (expungeLib()).
 */
void openLib(struct IORequest *io asm("a1"), LONG unitNumber asm("d0"),
             ULONG flags asm("d1"), struct XHCIDevice *base asm("a6"))
{
    struct ExecBase *SysBase = base->sysBase;
    ObtainSemaphore(&base->openLock);
    open_device(io, unitNumber, flags, base);
    ReleaseSemaphore(&base->openLock);
}

/*
 * close_device - CloseDevice()'s work, under openLock (closeLib()).
 */
static void close_device(struct IORequest *io, struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    struct XHCIUnit *unit = (struct XHCIUnit *)io->io_Unit;
    KprintfT("[xhci] %s: Closing device\n", __func__);

    int result = UnitClose(unit);
    if (result == 0) // last user of Unit disappeared
    {
        KprintfT("[xhci] %s: Unit closed successfully, freeing resources\n", __func__);
        RemoveMinNode((struct MinNode *)unit);
        FreeMem(unit, sizeof(struct XHCIUnit));
    }

    base->device.dd_Library.lib_OpenCnt--;

    if (base->device.dd_Library.lib_OpenCnt == 0)
        xhci_close_libraries(base);
}

/*
 * closeLib - CloseDevice(), under openLock like openLib(); an expunge asked
 * for meanwhile runs once the lock is free again.
 *
 * Return: expungeLib()'s segment list when the close expunged, else 0.
 */
ULONG closeLib(struct IORequest *io asm("a1"), struct XHCIDevice *base asm("a6"))
{
    struct ExecBase *SysBase = base->sysBase;
    ObtainSemaphore(&base->openLock);
    close_device(io, base);
    ReleaseSemaphore(&base->openLock);
    if (base->device.dd_Library.lib_OpenCnt == 0 && (base->device.dd_Library.lib_Flags & LIBF_DELEXP))
        return expungeLib(base);
    return 0;
}

ULONG expungeLib(struct XHCIDevice *base asm("a6"))
{
    struct ExecBase *SysBase = base->sysBase;
    KprintfT("[xhci] %s: Expunging device\n", __func__);
    /* An open or close still under way holds openLock across its waits */
    if (base->device.dd_Library.lib_OpenCnt > 0 || !AttemptSemaphore(&base->openLock))
    {
        KprintfT("[xhci] %s: Device is still open, cannot expunge\n", __func__);
        base->device.dd_Library.lib_Flags |= LIBF_DELEXP;
        return 0;
    }
    else
    {
        /* The ColdReboot vector may have been re-patched on top of our
         * stub — then the code must stay resident. */
        if (!reset_guard_remove(&base->resetGuard))
        {
            KprintfT("[xhci] %s: reset guard not removable, staying resident\n", __func__);
            ReleaseSemaphore(&base->openLock);
            return 0;
        }

        ULONG segList = base->segList;
        /* Nobody waits for it: no open or close runs, and under Forbid() none starts */
        ReleaseSemaphore(&base->openLock);

        /* Remove yourself from list of devices */
        Forbid();
        Remove((struct Node *)base);
        Permit();

        /* Calculate size of device base and deallocate memory */
        ULONG size = (ULONG)(base->device.dd_Library.lib_NegSize + base->device.dd_Library.lib_PosSize);
        APTR pointer = (APTR)((ULONG)base - base->device.dd_Library.lib_NegSize);
        FreeMem(pointer, size);

        return segList;
    }
}

APTR extFunc(struct XHCIDevice *base asm("a6"))
{
    return base;
}

/* Transfers are direct calls through the entries exchanged at NSCMD_USB_ATTACH,
 * so no data-path command reaches BeginIO.  The context lifecycle ops and the
 * unit commands are serialized by the unit task (io_Error is (re)initialized by
 * ProcessCommand before any handler runs); everything else is IOERR_NOCMD.
 * No QUICK_IO: every accepted request completes asynchronously. */
void beginIO(struct IORequest *io asm("a1"), struct XHCIDevice *base asm("a6"))
{
    struct ExecBase *SysBase = base->sysBase;
    struct XHCIUnit *unit = (struct XHCIUnit *)io->io_Unit;
    const UWORD cmd = io->io_Command;

    if (unit == NULL)
    {
        Kprintf("[xhci] %s: request has no unit\n", __func__);
        io->io_Error = IOERR_OPENFAIL;
        if (!(io->io_Flags & IOF_QUICK))
            ReplyMsg(&io->io_Message);
        return;
    }

    if (UHCD_IS_CTXCMD(cmd) || cmd == CMD_FLUSH || cmd == UHCMD_QUERYDEVICE ||
        cmd == UHCMD_USBRESET || cmd == NSCMD_DEVICEQUERY)
    {
        KprintfT("[xhci] %s: Queuing %04lx\n", __func__, (ULONG)cmd);
        io->io_Error = 0;
        io->io_Flags &= (UBYTE)~IOF_QUICK;
        PutMsg(&unit->unit.unit_MsgPort, &io->io_Message);
        return;
    }

    KprintfT("[xhci] %s: Unsupported command %04lx\n", __func__, (ULONG)cmd);
    io->io_Error = IOERR_NOCMD;
    if (!(io->io_Flags & IOF_QUICK))
        ReplyMsg(&io->io_Message);
}

/* The only queued requests are the commands waiting at the unit port;
 * transfers never travel as messages (the direct path aborts via the
 * UhcdAbortFunc entry, xhci-direct.c) and a command already picked up by the
 * unit task completes naturally.  Best-effort: pull a still-queued message off
 * the port, otherwise decline.  AbortIO is a wish. */
LONG abortIO(struct IORequest *io asm("a1"), struct XHCIDevice *base asm("a6"))
{
    struct ExecBase *SysBase = base->sysBase;
    KprintfT("[xhci] %s: Aborting IO request %lx\n", __func__, io);

    struct XHCIUnit *unit = (struct XHCIUnit *)io->io_Unit;
    if (unit == NULL)
        return 0;

    BOOL pulled = FALSE;
    Disable();
    for (struct Node *node = unit->unit.unit_MsgPort.mp_MsgList.lh_Head;
         node->ln_Succ != NULL; node = node->ln_Succ)
    {
        if (node == &io->io_Message.mn_Node)
        {
            Remove(node);
            pulled = TRUE;
            break;
        }
    }
    Enable();

    if (pulled)
    {
        /* Removed from the port: the request is ours alone, reply it outside
         * the critical section. */
        io->io_Error = IOERR_ABORTED;
        ReplyMsg(&io->io_Message);
    }

    return 0;
}
