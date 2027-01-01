// SPDX-License-Identifier: GPL-2.0-only
#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/pcie_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#define PCIE_BASE_NAME pcielibBase
#include <proto/pcie.h>
#endif

#include <exec/types.h>
#include <exec/resident.h>
#include <exec/io.h>
#include <exec/devices.h>
#include <exec/errors.h>
#include <dos/dosextens.h>

#include <devices/hcd_api.h>

#include <libraries/openpci.h>

#include <device.h>
#include <libraries/interrupt.h>
#include <config.h>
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

void openLib(struct USBIORequest *io asm("a1"), LONG unitNumber asm("d0"), ULONG flags asm("d1"), struct XHCIDevice *base asm("a6"));
ULONG closeLib(struct USBIORequest *io asm("a1"), struct XHCIDevice *base asm("a6"));
ULONG expungeLib(struct XHCIDevice *base asm("a6"));
APTR extFunc(struct XHCIDevice *base asm("a6"));
void beginIO(struct USBIORequest *io asm("a1"), struct XHCIDevice *base asm("a6"));
LONG abortIO(struct USBIORequest *io asm("a1"), struct XHCIDevice *base asm("a6"));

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
    /* The library has this name since its version 3 (bcmpcie.library before);
     * it finds the machine's PCIe host bridge by itself. */
    base->pcieBase = OpenLibrary((CONST_STRPTR) "pcie.library", 3);
    if (base->pcieBase == NULL)
    {
        Kprintf("[xhci] %s: Failed to open %s\n", __func__, "pcie.library 3");
        return -1;
    }

    struct Library *pcielibBase = base->pcieBase;
    if (!pci_bus()) /* non-zero while a bus is up */
    {
        Kprintf("[xhci] %s: pcie.library has no PCIe bus\n", __func__);
        CloseLibrary(pcielibBase);
        base->pcieBase = NULL;
        return -1;
    }

    return 0;
}

s32 xhci_open_interrupts(struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    /* As for pcie.library: opened once, closed by xhci_close_libraries() */
    if (base->interrupts.interruptBase != NULL || base->interrupts.gic400Base != NULL)
        return 0;

    if (!int_service_open(SysBase, &base->interrupts))
    {
        Kprintf("[xhci] %s: no %s and no %s\n", __func__, INTERRUPTNAME, INT_GIC400_NAME);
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

    int_service_close(SysBase, &base->interrupts);

    if (base->utilityBase != NULL)
    {
        CloseLibrary(base->utilityBase);
        base->utilityBase = NULL;
    }
}

static s32 xhci_open_libraries(struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    if (base->utilityBase != NULL)
        return 0;

    xhci_close_libraries(base);

    base->utilityBase = OpenLibrary((CONST_STRPTR) "utility.library", LIB_MIN_VERSION);
    if (base->utilityBase == NULL)
    {
        Kprintf("[xhci] %s: Failed to open utility.library\n", __func__);
        return -1;
    }

    return 0;
}

/*
 * xhci_reset_prepare - reset_guard prepare: stop every controller before the 68k restarts.
 *
 * Called from ColdReboot(), in whatever context that was called.  A halted
 * controller writes no more to RAM.  A PCI one is also reset and its
 * interrupts and bus mastering are switched off (UnitResetPci()), which may
 * wait for pcie.library's semaphore: only a caller that may wait does it.
 */
static void xhci_reset_prepare(APTR user)
{
    struct XHCIDevice *base = user;
    struct ExecBase *SysBase = base->sysBase;
    const BOOL may_wait = reset_guard_can_wait(&base->resetGuard);

    /* Keeps the unit tasks away from a controller in reset, which only
     * busy-waits, and the units on their list. */
    if (may_wait)
        Forbid();

    for (struct MinNode *node = base->units.mlh_Head; node->mln_Succ != NULL; node = node->mln_Succ)
    {
        struct XHCIUnit *unit = (struct XHCIUnit *)node;

        if (!unit->xhci_ctrl)
            continue;
        if (may_wait && unit->controller == XHCI_PCI)
            UnitResetPci(unit);
        else
            xhci_reset_quiesce(unit->xhci_ctrl);
    }

    if (may_wait)
        Permit();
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
 *
 * Done is reported with reset_guard_ack(), which leaves xhci_reset_prepare()
 * to a ColdReboot() that follows: a USB keyboard's class runs the reset
 * handlers and then calls ColdReboot(), and the 68k restarts alone.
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
        reset_guard_ack(&base->resetGuard);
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
        reset_guard_ack(&base->resetGuard);
}

APTR initFunction(struct XHCIDevice *base asm("d0"), ULONG segList asm("a0"), struct ExecBase *SysBase asm("a6"))
{
    base->sysBase = SysBase;
    KprintfT("[xhci] %s: Initializing device\n", __func__);
    base->segList = segList;
    base->device.dd_Library.lib_Revision = DEVICE_REVISION;
    _NewMinList(&base->units);
    base->utilityBase = NULL;
    base->interrupts = (struct int_service){0};
    base->pcieBase = NULL;

    base->resetWarned = 0;
    base->resetPendingUnits = 0;
    InitSemaphore(&base->openLock);
    if (reset_guard_install(&base->resetGuard, SysBase, xhci_reset_prepare, base,
                            (CONST_STRPTR)deviceName))
        reset_guard_set_defer(&base->resetGuard, xhci_reset_defer);
    else
        Kprintf("[xhci] %s: reset guard install failed\n", __func__);

    return base;
}

/*
 * open_device - OpenDevice()'s work, under openLock (openLib()).
 */
static void open_device(struct USBIORequest *io, LONG unitNumber, ULONG flags __attribute__((unused)),
                        struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    BOOL firstOpen = FALSE;
    BOOL createdUnit = FALSE;

    KprintfT("[xhci] %s: Opening device with unit number %ld and flags %lx\n", __func__, unitNumber, flags);

    if (io->req.io_Message.mn_Length < sizeof(struct IOStdReq))
    {
        Kprintf("[xhci] %s: Invalid request length %lu\n", __func__, (ULONG)io->req.io_Message.mn_Length);
        io->req.io_Error = IOERR_OPENFAIL;
        io->req.io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
        io->req.io_Unit = NULL;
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
            io->req.io_Error = IOERR_OPENFAIL;
            io->req.io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
            io->req.io_Unit = NULL;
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
        io->req.io_Error = IOERR_UNITBUSY;
        io->req.io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
        io->req.io_Unit = NULL;
        return;
    }

    firstOpen = (base->device.dd_Library.lib_OpenCnt == 0);
    if (firstOpen && xhci_open_libraries(base) != 0)
    {
        io->req.io_Error = IOERR_OPENFAIL;
        io->req.io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
        io->req.io_Unit = NULL;
        if (createdUnit)
        {
            RemoveMinNode((struct MinNode *)unit);
            FreeMem(unit, sizeof(struct XHCIUnit));
        }
        return;
    }

    int result = UnitOpen(unit, unitNumber, (LONG)flags);

    if (result == ERR_NO_ERROR)
    {
        KprintfT("[xhci] %s: Unit opened successfully\n", __func__);
        io->req.io_Unit = (struct Unit *)unit;
        base->device.dd_Library.lib_OpenCnt++;
        base->device.dd_Library.lib_Flags &= (UBYTE)~LIBF_DELEXP;
        io->req.io_Message.mn_Node.ln_Type = NT_REPLYMSG;
    }
    else
    {
        Kprintf("[xhci] %s: Failed to open unit, error code %ld\n", __func__, result);
        io->req.io_Error = IOERR_OPENFAIL;
        io->req.io_Device = NULL; /* a CloseDevice() after the failed open must not reach closeLib */
        io->req.io_Unit = NULL;

        RemoveMinNode((struct MinNode *)unit);
        FreeMem(unit, sizeof(struct XHCIUnit));

        if (firstOpen)
            xhci_close_libraries(base);
    }

    /* In contrast to normal library there is no need to return anything */
    return;
}

/*
 * openLib - OpenDevice().  Exec calls it under Forbid(), which the open's
 * waits break: openLock keeps a close, or another open, from running in
 * between, and an expunge out (expungeLib()).
 */
void openLib(struct USBIORequest *io asm("a1"), LONG unitNumber asm("d0"),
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
static void close_device(struct USBIORequest *io, struct XHCIDevice *base)
{
    struct ExecBase *SysBase = base->sysBase;
    struct XHCIUnit *unit = (struct XHCIUnit *)io->req.io_Unit;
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
ULONG closeLib(struct USBIORequest *io asm("a1"), struct XHCIDevice *base asm("a6"))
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
