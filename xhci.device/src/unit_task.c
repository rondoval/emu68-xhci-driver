// SPDX-License-Identifier: GPL-2.0-only
#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/timer_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#include <proto/timer.h>
#endif

#include <dos/dos.h>

#include <device.h>
#include <minlist.h>
#include <debug.h>
#include <config.h>

#include <devices/hcd_api.h>
#include <xhci/xhci.h> /* struct xhci_ctrl, xhci_reset_quiesce */
#include <xhci/xhci-events.h>
#include <xhci/xhci-commands.h>
#include <xhci/xhci-udev.h>


/*
 * xhci_reset_warn_tick - drain one controller after Ctrl-Amiga-Amiga.
 *
 * Called on every unit-task tick.  Once the keyboard reset handler has set
 * base->resetWarned (xhci_reset_defer), filesystems on USB drives still flush
 * through this controller from their own tasks (PFS3 writes its pending data,
 * CMD_UPDATE, TD_MOTOR, then reports done itself).  The controller keeps
 * running and is halted once no bulk request has arrived or been replied for
 * XHCI_RESET_IDLE_MS, or XHCI_RESET_DEADLINE_MS after the warning at the
 * latest, which leaves the halt inside the keyboard's 10 s.  Everything here
 * runs on the unit task, the only one that touches the controller.
 */
static void xhci_reset_warn_tick(struct XHCIUnit *unit)
{
    struct xhci_ctrl *ctrl = unit->xhci_ctrl;
    const UWORD idle_ticks = XHCI_RESET_IDLE_MS / UNIT_TASK_POLL_DELAY_MS;
    const UWORD deadline_ticks = XHCI_RESET_DEADLINE_MS / UNIT_TASK_POLL_DELAY_MS;

    if (!unit->device->resetWarned || unit->reset_phase == XHCI_RESET_HALTED)
        return;

    if (unit->reset_phase == XHCI_RESET_NONE)
    {
        unit->reset_phase = XHCI_RESET_DRAINING;
        unit->reset_ticks = 0;
        unit->reset_idle_ticks = 0;
        unit->reset_activity = ctrl->bulk_activity;
        return;
    }

    unit->reset_ticks++;
    if (ctrl->bulk_activity != unit->reset_activity)
        unit->reset_idle_ticks = 0;
    else
        unit->reset_idle_ticks++;
    unit->reset_activity = ctrl->bulk_activity;

    if (unit->reset_idle_ticks < idle_ticks && unit->reset_ticks < deadline_ticks)
        return;

    Kprintf("[xhci] %s: %s after %lu ms, halting\n", __func__,
            unit->reset_idle_ticks >= idle_ticks ? "idle" : "deadline",
            (ULONG)unit->reset_ticks * UNIT_TASK_POLL_DELAY_MS);
    xhci_reset_quiesce(ctrl);
    unit->reset_phase = XHCI_RESET_HALTED;
    xhci_device_reset_unit_done(unit->device);
}

static void UnitTask(struct XHCIUnit *unit, struct Task *parent)
{
    struct ExecBase *SysBase = unit->sysBase;
    // Initialize the built in msg port, we'll receive commands here
    _NewMinList((struct MinList *)&unit->unit.unit_MsgPort.mp_MsgList);
    unit->unit.unit_MsgPort.mp_SigTask = FindTask(NULL);
    BYTE msg_sigbit = AllocSignal(-1);
    if (msg_sigbit == -1)
    {
        Kprintf("[xhci] %s: Failed to allocate message signal\n", __func__);
        goto free_signals;
    }
    unit->unit.unit_MsgPort.mp_SigBit = (UBYTE)msg_sigbit;
    unit->unit.unit_MsgPort.mp_Flags = PA_SIGNAL;
    unit->unit.unit_MsgPort.mp_Node.ln_Type = NT_MSGPORT;

    // Allocate singal for interrupt handler
    unit->irq_signal = AllocSignal(-1);
    if(unit->irq_signal == -1)
    {
        Kprintf("[xhci] %s: Failed to allocate event signal\n", __func__);
        goto free_signals;
    }

    // Create a watchdog timer
    struct MsgPort *microHZTimerPort = CreateMsgPort();
    struct timerequest *packetTimerReq = CreateIORequest(microHZTimerPort, sizeof(struct timerequest));
    if (microHZTimerPort == NULL || packetTimerReq == NULL)
    {
        Kprintf("[xhci] %s: Failed to create timer msg port or request\n", __func__);
        goto free_ports;
    }

    LONG ret = OpenDevice((CONST_STRPTR)TIMERNAME, UNIT_MICROHZ, (struct IORequest *)packetTimerReq, LIB_MIN_VERSION);
    if (ret)
    {
        Kprintf("[xhci] %s: Failed to open timer device ret=%ld\n", __func__, ret);
        goto free_ports;
    }

    /* The settle timer: one-shot, on the same port and timer unit, armed while
     * an EP0 settles after the controller's SET_ADDRESS (xhci_udev_settle_poll()). */
    struct timerequest *settleReq = CreateIORequest(microHZTimerPort, sizeof(struct timerequest));
    if (settleReq == NULL)
    {
        Kprintf("[xhci] %s: Failed to create the settle timer\n", __func__);
        goto close_timer;
    }
    settleReq->tr_node.io_Device = packetTimerReq->tr_node.io_Device;
    settleReq->tr_node.io_Unit = packetTimerReq->tr_node.io_Unit;
    BOOL settle_armed = FALSE;

    const u32 delay = UNIT_TASK_POLL_DELAY_MS * 1000;

    // Set a timer... we need to pull on RX
    packetTimerReq->tr_node.io_Command = TR_ADDREQUEST;
    packetTimerReq->tr_time.tv_secs = 0;
    packetTimerReq->tr_time.tv_micro = delay;
    SendIO(&packetTimerReq->tr_node);

    unit->task = FindTask(NULL);
    /* Signal parent that Unit task is up and running now */
    Signal(parent, SIGBREAKF_CTRL_F);

    KprintfT("[xhci] %s: Entering main unit task loop\n", __func__);

    ULONG sigset;
    ULONG waitMask = (1UL << unit->unit.unit_MsgPort.mp_SigBit) |
                     (1UL << microHZTimerPort->mp_SigBit) |
                     (1UL << unit->irq_signal) |
                     SIGBREAKF_CTRL_C;

    do
    {
        sigset = Wait(waitMask);

        if(sigset & (1UL << unit->irq_signal))
        {
            xhci_process_event_trb(unit->xhci_ctrl);
            xhci_int_rearm(unit);
        }
        
        // IO queue got a new message
        if (sigset & (1UL << unit->unit.unit_MsgPort.mp_SigBit))
        {
            struct USBIORequest *io;
            // Drain command queue and process it
            while ((io = (struct USBIORequest *)GetMsg(&unit->unit.unit_MsgPort)))
            {
                if (io->req.io_Command == CMD_REQUEST_BULK)
                    unit->xhci_ctrl->bulk_activity++; /* xhci_reset_warn_tick */
                ProcessCommand(io);
            }
        }


        // Timer expired, time to check timeouts
        if (sigset & (1UL << microHZTimerPort->mp_SigBit))
        {
            /* the port serves both timers: each is handled once it is back */
            if (CheckIO(&packetTimerReq->tr_node))
            {
                WaitIO(&packetTimerReq->tr_node);

                xhci_process_command_timeouts(unit->xhci_ctrl);
                xhci_process_event_timeouts(unit->xhci_ctrl);
                xhci_reset_warn_tick(unit);

                /* Re-arm timer */
                packetTimerReq->tr_node.io_Command = TR_ADDREQUEST;
                packetTimerReq->tr_time.tv_secs = 0;
                packetTimerReq->tr_time.tv_micro = delay;
                SendIO(&packetTimerReq->tr_node);
            }

            if (settle_armed && CheckIO(&settleReq->tr_node))
            {
                WaitIO(&settleReq->tr_node);
                settle_armed = FALSE;
            }
        }

        /* EP0s settling after SET_ADDRESS: start those done, wake for the rest */
        if (!settle_armed)
        {
            const u32 settle_us = xhci_udev_settle_poll(unit->xhci_ctrl);
            if (settle_us)
            {
                settleReq->tr_node.io_Command = TR_ADDREQUEST;
                settleReq->tr_time.tv_secs = 0;
                settleReq->tr_time.tv_micro = settle_us;
                SendIO(&settleReq->tr_node);
                settle_armed = TRUE;
            }
        }

        if (sigset & SIGBREAKF_CTRL_C)
        {
            KprintfT("[xhci] %s: Received SIGBREAKF_CTRL_C, stopping xhci task\n", __func__);
            AbortIO(&packetTimerReq->tr_node);
            WaitIO(&packetTimerReq->tr_node);
            if (settle_armed)
            {
                AbortIO(&settleReq->tr_node);
                WaitIO(&settleReq->tr_node);
            }
        }
    } while ((sigset & SIGBREAKF_CTRL_C) == 0);

    DeleteIORequest((struct IORequest *)settleReq);
close_timer:
    CloseDevice(&packetTimerReq->tr_node);
free_ports:
    DeleteIORequest((struct IORequest *)packetTimerReq);
    DeleteMsgPort(microHZTimerPort);
free_signals:
    FreeSignal(unit->irq_signal);
    FreeSignal((BYTE)unit->unit.unit_MsgPort.mp_SigBit);

    Signal(parent, SIGBREAKF_CTRL_C);
    unit->task = NULL;
}

s32 UnitTaskStart(struct XHCIUnit *unit)
{
    struct ExecBase *SysBase = unit->sysBase;
    KprintfT("[xhci] %s: xhci task starting\n", __func__);

    // Get all memory we need for the receiver task
    struct MemList *ml = AllocMem(sizeof(struct MemList) + sizeof(struct MemEntry), MEMF_PUBLIC | MEMF_CLEAR);
    struct Task *task = AllocMem(sizeof(struct Task), MEMF_PUBLIC | MEMF_CLEAR);
    ULONG *stack = AllocMem(STACK_SIZE, MEMF_PUBLIC | MEMF_CLEAR);
    if (!ml || !task || !stack)
    {
        Kprintf("[xhci] %s: Failed to allocate memory for xhci task\n", __func__);
        if (ml)
            FreeMem(ml, sizeof(struct MemList) + sizeof(struct MemEntry));
        if (task)
            FreeMem(task, sizeof(struct Task));
        if (stack)
            FreeMem(stack, STACK_SIZE);
        return ERR_HCI_ERROR;
    }

    // Prepare mem list, put task and its stack there
    ml->ml_NumEntries = 2;
    ml->ml_ME[0].me_Un.meu_Addr = task;
    ml->ml_ME[0].me_Length = sizeof(struct Task);

    ml->ml_ME[1].me_Un.meu_Addr = &stack[0];
    ml->ml_ME[1].me_Length = STACK_SIZE;

    // Set up stack
    task->tc_SPLower = &stack[0];
    task->tc_SPUpper = &stack[STACK_SIZE / sizeof(ULONG)];

    // Push ThisTask and Unit on the stack
    stack = (ULONG *)task->tc_SPUpper;
    *--stack = (ULONG)FindTask(NULL);
    *--stack = (ULONG)unit;
    task->tc_SPReg = stack;

    task->tc_Node.ln_Name = "XHCI USB driver";
    task->tc_Node.ln_Type = NT_TASK;
    task->tc_Node.ln_Pri = UNIT_TASK_PRIORITY;

    _NewMinList((struct MinList *)&task->tc_MemEntry);
    AddHead(&task->tc_MemEntry, &ml->ml_Node);

    SetSignal(0UL, SIGBREAKF_CTRL_F);

    APTR result = AddTask(task, UnitTask, NULL);
    if (result == NULL)
    {
        Kprintf("[xhci] %s: Failed to add xhci task\n", __func__);
        FreeMem(ml, sizeof(struct MemList) + sizeof(struct MemEntry));
        FreeMem(task, sizeof(struct Task));
        FreeMem(&stack[0], STACK_SIZE);
        return ERR_HCI_ERROR;
    }

    ULONG sig = Wait(SIGBREAKF_CTRL_F | SIGBREAKF_CTRL_C);
    if (sig & SIGBREAKF_CTRL_C)    {
        Kprintf("[xhci] %s: xhci task failed to start\n", __func__);
        FreeMem(ml, sizeof(struct MemList) + sizeof(struct MemEntry));
        FreeMem(task, sizeof(struct Task));
        FreeMem(&stack[0], STACK_SIZE);
        return ERR_HCI_ERROR;
    }
    KprintfT("[xhci] %s: xhci task started\n", __func__);
    return ERR_NO_ERROR;
}

void UnitTaskStop(struct XHCIUnit *unit)
{
    if (!unit->task)
        return;
    struct ExecBase *SysBase = unit->sysBase;

    KprintfT("[xhci] %s: xhci task stopping\n", __func__);

    struct MsgPort *timerPort = CreateMsgPort();
    struct timerequest *timerReq = CreateIORequest(timerPort, sizeof(struct timerequest));

    if (timerPort && timerReq)
    {
        BYTE result = OpenDevice((CONST_STRPTR) "timer.device", UNIT_VBLANK, (struct IORequest *)timerReq, LIB_MIN_VERSION);
        if (result != NULL)
        {
            Kprintf("[xhci] %s: Failed to open timer device: %ld\n", __func__, result);
            // We'll continue anyway
        }
    }

    Signal(unit->task, SIGBREAKF_CTRL_C);
    while (unit->task != NULL)
    {
        if (timerPort && timerReq)
        {
            timerReq->tr_node.io_Command = TR_ADDREQUEST;
            timerReq->tr_time.tv_secs = 0;
            timerReq->tr_time.tv_micro = 250000;
            DoIO(&timerReq->tr_node);
        }
    }

    SetSignal(0UL, SIGBREAKF_CTRL_F | SIGBREAKF_CTRL_C);

    if (timerReq)
    {
        CloseDevice(&timerReq->tr_node);
        DeleteIORequest(&timerReq->tr_node);
    }
    if (timerPort)
        DeleteMsgPort(timerPort);

    KprintfT("[xhci] %s: xhci task stopped\n", __func__);
}