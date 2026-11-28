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
#include <driver_task.h>
#include <drv_timer.h>

#include <xhci/xhci.h>
#include <xhci/xhci-events.h>
#include <xhci/xhci-commands.h>


/*
 * xhci_reset_warn_tick - drain one controller after Ctrl-Amiga-Amiga.
 *
 * Called on every unit-task tick.  Once the keyboard reset handler has set
 * base->resetWarned (xhci_reset_defer), filesystems on USB drives still flush
 * through this controller from their own tasks (PFS3 writes its pending data,
 * CMD_UPDATE, TD_MOTOR, then reports done itself).  The controller keeps
 * running and is halted once no bulk transfer has started or finished for
 * XHCI_RESET_IDLE_MS, or XHCI_RESET_DEADLINE_MS after the warning at the
 * latest, which leaves the halt inside the keyboard's 10 s.
 */
static void xhci_reset_warn_tick(struct XHCIUnit *unit)
{
    struct ExecBase *SysBase = unit->sysBase;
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
    lock_prof_obtain(&ctrl->lockProf, &ctrl->xfer_lock);
    xhci_reset_quiesce(ctrl);
    lock_prof_release(&ctrl->lockProf, &ctrl->xfer_lock);
    unit->reset_phase = XHCI_RESET_HALTED;
    xhci_device_reset_unit_done(unit->device);
}

static void UnitTask(struct XHCIUnit *unit, struct Task *parent)
{
    struct ExecBase *SysBase = unit->sysBase;
    unit->irq_signal = -1;

    // Initialize the built in msg port, we'll receive commands here
    BYTE msg_sigbit = drv_unit_msgport_init(SysBase, &unit->unit);
    if (msg_sigbit == -1)
    {
        Kprintf("[xhci] %s: Failed to allocate message signal\n", __func__);
        goto free_signals;
    }

    // Allocate signal for interrupt handler
    unit->irq_signal = AllocSignal(-1);
    if(unit->irq_signal == -1)
    {
        Kprintf("[xhci] %s: Failed to allocate event signal\n", __func__);
        goto free_signals;
    }

    /* Periodic tick: drives the command-ring and transfer-deadline timeout scans */
    struct drv_timer tick;
    if (!drv_timer_open(&tick, SysBase))
    {
        Kprintf("[xhci] %s: Failed to open timer device\n", __func__);
        goto free_signals;
    }
    const ULONG poll_ms = unit->bcm2712_mode ? 2UL : UNIT_TASK_POLL_DELAY_MS;
    ULONG timeout_div = 0;
    drv_timer_arm_ms(&tick, poll_ms);

    /* The root-hub port waits' sleep timer: task-bound, so opened (and later
     * closed) here.  Failure is non-fatal — the waits degrade to hot polls. */
    if (!drv_timer_open(&unit->xhci_ctrl->sleep_timer, SysBase))
        Kprintf("[xhci] %s: no sleep timer; port waits will spin\n", __func__);

    unit->task = FindTask(NULL);
    /* Signal parent that Unit task is up and running now */
    Signal(parent, SIGBREAKF_CTRL_F);

    KprintfT("[xhci] %s: Entering main unit task loop\n", __func__);

    ULONG sigset;
    ULONG waitMask = (1UL << unit->unit.unit_MsgPort.mp_SigBit) |
                     drv_timer_sigmask(&tick) |
                     (1UL << unit->irq_signal) |
                     SIGBREAKF_CTRL_C;

    do
    {
        sigset = Wait(waitMask);

        /* Every work block runs under the transfer-plane lock: the direct
         * submit/abort entries touch the same rings, TD lists and pools
         * from other tasks' contexts. */
        if(sigset & (1UL << unit->irq_signal))
        {
            struct xhci_ctrl *ctrl = unit->xhci_ctrl;
#ifdef PROFILE
            if (ctrl->irq_t0)
            {
                perf_add(&ctrl->perf, XP_IRQ_TO_TASK, ctrl->irq_t0);
                ctrl->irq_t0 = 0;
            }
#endif
            lock_prof_obtain(&ctrl->lockProf, &ctrl->xfer_lock);
            PERF_T0(drain_t0);
            xhci_process_event_trb(ctrl);
            PERF_ADD(&ctrl->perf, XP_EVT_DRAIN, drain_t0);
            lock_prof_release(&ctrl->lockProf, &ctrl->xfer_lock);
            xhci_int_rearm(unit);
        }

        // IO queue got a new message
        if (sigset & (1UL << unit->unit.unit_MsgPort.mp_SigBit))
        {
            struct IORequest *io;
            // Drain command queue and process it
            while ((io = (struct IORequest *)GetMsg(&unit->unit.unit_MsgPort)))
            {
                lock_prof_obtain(&unit->xhci_ctrl->lockProf, &unit->xhci_ctrl->xfer_lock);
                ProcessCommand(io);
                lock_prof_release(&unit->xhci_ctrl->lockProf, &unit->xhci_ctrl->xfer_lock);
            }
        }


        // Timer expired, time to check events and timeouts
        if (sigset & drv_timer_sigmask(&tick))
        {
            drv_timer_consume(&tick);

            lock_prof_obtain(&unit->xhci_ctrl->lockProf, &unit->xhci_ctrl->xfer_lock);
            /* Events no interrupt announced: an RT-ISO IN batch cut short by
             * an allocation failure ends on a TD whose completion is logged
             * silently (BEI), or Pi 5 RP1 polled event mode. */
            xhci_process_event_trb(unit->xhci_ctrl);
            if (!(unit->bcm2712_mode && !unit->msi_enabled) || (++timeout_div >= (UNIT_TASK_POLL_DELAY_MS / 2UL)))
            {
                timeout_div = 0;
                xhci_process_command_timeouts(unit->xhci_ctrl);
                xhci_process_event_timeouts(unit->xhci_ctrl);
            }
            lock_prof_release(&unit->xhci_ctrl->lockProf, &unit->xhci_ctrl->xfer_lock);
            xhci_reset_warn_tick(unit);
            if (unit->bcm2712_mode && unit->msi_enabled)
                xhci_int_rearm(unit);

#ifdef PROFILE
            if (++unit->xhci_ctrl->profTicks >= XHCI_PROF_REPORT_TICKS)
            {
                unit->xhci_ctrl->profTicks = 0;
                perf_report(&unit->xhci_ctrl->perf);
                lock_prof_report(&unit->xhci_ctrl->lockProf);
            }
#endif

            drv_timer_arm_ms(&tick, (unit->bcm2712_mode && !unit->msi_enabled) ? 2UL : UNIT_TASK_POLL_DELAY_MS);
        }

        if (sigset & SIGBREAKF_CTRL_C)
        {
            KprintfT("[xhci] %s: Received SIGBREAKF_CTRL_C, stopping xhci task\n", __func__);
            drv_timer_cancel(&tick);
        }
    } while ((sigset & SIGBREAKF_CTRL_C) == 0);

    drv_timer_close(&unit->xhci_ctrl->sleep_timer);
    drv_timer_close(&tick);
free_signals:
    /* Reachable before every signal exists — freeing an unallocated -1 (or
     * worse, the cleared struct's bit 0, which belongs to Exec) must not
     * happen. */
    if (unit->irq_signal != -1)
        FreeSignal(unit->irq_signal);
    if (msg_sigbit != -1)
        FreeSignal(msg_sigbit);

    /* drv_task_exit clears the liveness slot first (drv_task_join polls it),
     * then reports CTRL_F for a task that ran / CTRL_C for one that never got
     * to its loop. */
    drv_task_exit(SysBase, &unit->task, parent, unit->task != NULL);
}

s32 UnitTaskStart(struct XHCIUnit *unit)
{
    struct ExecBase *SysBase = unit->sysBase;
    return drv_task_spawn(SysBase, unit, UnitTask, "XHCI USB driver",
                          STACK_SIZE, UNIT_TASK_PRIORITY) == 0
               ? UHIOERR_NO_ERROR
               : UHIOERR_HOSTERROR;
}

void UnitTaskStop(struct XHCIUnit *unit)
{
    struct ExecBase *SysBase = unit->sysBase;
    drv_task_join(SysBase, &unit->task);
}
