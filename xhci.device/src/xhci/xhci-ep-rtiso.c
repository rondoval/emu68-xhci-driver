/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The clock-driven RT-ISO engine (NSCMD_USB_REGISTER/UNREGISTER_HOOKS,
 * START/STOP_STREAM — ABI doc §10.3): continuous iso streaming keyed on
 * {handle, endpoint} through a struct USBIsoHooks block.  Microframe/Frame-ID
 * scheduling, inflight accounting, the IN staging slab and the hook dispatch
 * live here; the endpoint lifecycle and state machine stay in
 * xhci-endpoint.c (shared internals in xhci-endpoint-priv.h).
 */

#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/utility_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#define UTILITY_BASE_NAME ep_ctx->udev->controller->utilityBase
#include <proto/utility.h>
#endif

#include <exec/errors.h>

#include <memory.h>
#include <debug.h>
#include <config.h>
#include <minlist.h>
#include <timing.h>

#include "xhci-endpoint-priv.h"
#include <xhci/xhci-submit.h>
#include <xhci/xhci-udev.h>
#include <xhci/xhci-ring.h>
#include <xhci/xhci.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci-rtiso] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci-rtiso] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

/* Hook object for every iso hook call: the registrant's uih_Object (Neptune
 * passes the classic IOUsbHWRTIso block so class hooks run unchanged), the
 * hooks block itself as fallback. */
#define RT_HOOK_OBJ(hooks) ((hooks)->uih_Object ? (hooks)->uih_Object : (APTR)(hooks))

/* uih_ReleaseHook: exactly once, only when the stream dies WITHOUT a client
 * STOP (endpoint failure, device teardown). */
void xhci_ep_rt_iso_fire_release(struct ep_context *ep_ctx)
{
    struct rt_iso_state *rt = ep_ctx->rt;
    if (!rt || rt->release_fired || !rt->hooks || !rt->hooks->uih_ReleaseHook)
        return;
    rt->release_fired = TRUE;
    CallHookPkt(rt->hooks->uih_ReleaseHook, RT_HOOK_OBJ(rt->hooks), NULL);
}

void xhci_ep_destroy_rt_staging_slab(struct ep_context *ep_ctx)
{
    if (!ep_ctx->rt || !ep_ctx->rt->in_staging_active)
        return;
    slab_cache_destroy(&ep_ctx->rt->in_staging_slab);
    ep_ctx->rt->in_staging_active = FALSE;
}

/*
 * RT ISO functions
 */
void xhci_ep_set_rt_service(struct ep_context *ep_ctx, u8 interval, u32 max_esit_payload)
{
    /* xHCI EP Context Interval is log2 of microframes-per-ESIT. */
    ep_ctx->rt_uframes_per_esit = (u16)(1U << interval);
    ep_ctx->rt_esit_payload = max_esit_payload;
}

#define RT_ISO_SCHED_OFFSET_UFRAMES 32U /* a stream's first TD: this far past the IST */
#define RT_ISO_RUNNING_LEAD_UFRAMES 8U  /* a running stream's TDs: at least this far past it */
#define RT_ISO_UFRAMES_PER_FRAME 8U
#define RT_ISO_IRQ_FRAMES_MAX 8U        /* the longest completion interrupt period */
#define RT_ISO_IRQ_SHARE 4U             /* the period: at most a quarter of the pipeline */
#define RT_ISO_FAR_UFRAMES 64U          /* a refill pass this far ahead needs no clock per TD */
#define RT_ISO_FRAME_MASK 0x7ffU /* Frame ID modulus: 2048 frames */
#define RT_ISO_UF_MASK 0x3fffU   /* microframe modulus: 2048 frames * 8 = 16384 */
#define RT_ISO_UF_HALF 0x2000U   /* half the microframe clock: a distance's sign */
#define RT_ISO_UF_SPAN 0x4000U   /* the whole microframe clock */
#define RT_UFRAME_TO_FRAME(uf) (((uf) >> 3) & RT_ISO_FRAME_MASK)

/* to - from on the 14-bit microframe clock, as a signed distance */
static s32 rt_uf_delta(u32 to, u32 from)
{
    const u32 raw = (to - from) & RT_ISO_UF_MASK;
    return (raw >= RT_ISO_UF_HALF) ? (s32)raw - (s32)RT_ISO_UF_SPAN : (s32)raw;
}

/* Earliest microframe a TD may be given, @lead past MFINDEX and the IST,
 * rounded UP to the next ESIT boundary. */
static u16 xhci_rt_iso_min_uf(struct ep_context *ep_ctx, u32 lead)
{
    u32 mfindex = mmio_read32(&ep_ctx->udev->controller->run_regs->microframe_index);
    u32 raw = mfindex + ep_ctx->rt->ist + lead;
    u32 ivf_mask = (u32)ep_ctx->rt_uframes_per_esit - 1U;
    return (u16)(((raw + ivf_mask) & ~ivf_mask) & RT_ISO_UF_MASK);
}

/* If rt_next_uframe has fallen behind the HW window, advance it by whole
 * ESITs to the next valid slot >= min. Updates rt_next_uframe in place
 * so the caller's post-submit advance keeps the stream contiguous.
 * Returns the 11-bit Frame ID for the resulting microframe.
 *
 * A running stream is late only when its next TD would fall inside the IST
 * and a frame's margin.  The first TD's larger offset, applied here too,
 * dropped microframes from every pipeline shorter than it: a 4 ms prefetch
 * of 192 kHz audio lost one in twenty-five. */
static u16 xhci_rt_iso_clamp_frame(struct ep_context *ep_ctx)
{
    u16 uf = ep_ctx->rt->next_uframe;
    const s32 delta = rt_uf_delta(xhci_rt_iso_min_uf(ep_ctx, RT_ISO_RUNNING_LEAD_UFRAMES), uf);

    if (delta > 0)
    {
        u32 ivf_mask = (u32)ep_ctx->rt_uframes_per_esit - 1U;
        u32 advance = ((u32)delta + ivf_mask) & ~ivf_mask;
        uf = (u16)((uf + advance) & RT_ISO_UF_MASK);
        ep_ctx->rt->next_uframe = uf;
        ep_ctx->rt->skipped_uframes += advance;
        ep_ctx->rt->late_refills++;
    }
    return RT_UFRAME_TO_FRAME(uf);
}

inline static void xhci_ep_rt_iso_update_counters(struct ep_context *ep_ctx, u32 length)
{
    /* Maintain RT ISO inflight counters. */
    if (ep_ctx->rt->inflight_bytes >= length)
        ep_ctx->rt->inflight_bytes -= length;
}

inline static void xhci_ep_rt_iso_zero_counters(struct ep_context *ep_ctx)
{
    ep_ctx->rt->inflight_bytes = 0;
}

/* Free a staging buffer that was allocated from this endpoint's iso_in_staging_slab.
 * Falls back to pool_free if the slab is no longer active (edge-case teardown guard). */
void xhci_ep_free_rt_iso_buffer(struct ep_context *ep_ctx, APTR data_buffer)
{
    if (!data_buffer)
        return;
    if (ep_ctx && ep_ctx->rt && ep_ctx->rt->in_staging_active)
        slab_free(&ep_ctx->rt->in_staging_slab, data_buffer);
}

static void xhci_ep_set_rt_stopped(struct ep_context *ep_ctx)
{
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RT_ISO_STOPPED);
    if (ep_ctx->rt)
    {
        ep_ctx->rt->stop_pending = NULL;
        ep_ctx->rt->last_buffer = NULL;
        ep_ctx->rt->last_filled = 0;
        xhci_ep_rt_iso_zero_counters(ep_ctx);
    }
    xhci_ep_destroy_rt_staging_slab(ep_ctx);
}

s8 xhci_ep_rt_iso_add_handler(struct ep_context *ep_ctx, struct USBIsoHooks *hooks, u8 direction)
{
    if (!hooks || !ep_ctx)
        return UHIOERR_BADPARAMS;
    struct ExecBase *SysBase = ep_ctx->sysBase;

    if (ep_ctx->state != USB_DEV_EP_STATE_IDLE)
    {
        /* can only enable RT ISO if EP is idle */
        Kprintf("EP not idle. Current state: %lu\n", (ULONG)ep_ctx->state);
        return UHIOERR_HOSTERROR;
    }

    if (!ep_ctx->rt)
    {
        ep_ctx->rt = pool_zalloc(ep_ctx->udev->controller->metaPool, sizeof(struct rt_iso_state));
        if (!ep_ctx->rt)
        {
            Kprintf("Failed to allocate RT ISO state\n");
            return UHIOERR_OUTOFMEMORY;
        }
    }

    xhci_ep_set_rt_stopped(ep_ctx);

    ep_ctx->rt->hooks = hooks;
    ep_ctx->rt->direction = direction;
    ep_ctx->rt->release_fired = FALSE;

#ifdef TRACE
    struct USBIsoHooks *rt = hooks;
    if (direction == XHCI_DIR_IN)
    {
        KprintfT("Added ISO handler: EP %lu in req hook: %lx, in done hook: %lx, prefetch: %lu\n", (ULONG)ep_ctx->ep_index, (ULONG)rt->uih_InRequestHook, (ULONG)rt->uih_InDoneHook, (ULONG)rt->uih_MaxPrefetch);
    }
    else
    {
        KprintfT("Added ISO handler: EP %lu out req hook: %lx, out done hook: %lx, prefetch: %lu\n", (ULONG)ep_ctx->ep_index, (ULONG)rt->uih_OutRequestHook, (ULONG)rt->uih_OutDoneHook, (ULONG)rt->uih_MaxPrefetch);
    }
#endif
    return UHIOERR_NO_ERROR;
}

s8 xhci_ep_rt_iso_rem_handler(struct ep_context *ep_ctx, struct USBIsoHooks *hooks)
{
    if (!hooks || !ep_ctx)
    {
        Kprintf("Invalid parameters to remove RT ISO handler\n");
        return UHIOERR_BADPARAMS;
    }
    struct ExecBase *SysBase = ep_ctx->sysBase;

    if (!ep_ctx->rt || hooks != ep_ctx->rt->hooks)
    {
        Kprintf("Mismatched RT ISO handler removal request\n");
        return UHIOERR_BADPARAMS;
    }

    /* Refused only while a TD or a STOP may still need the hooks: the client
     * frees them after this call whatever the answer.  So an endpoint that
     * failed, or is about to be dropped, lets go of them too. */
    if (ep_ctx->state == USB_DEV_EP_STATE_RT_ISO_RUNNING || ep_ctx->rt->stop_pending ||
        !xhci_td_is_empty(ep_default_tds(ep_ctx)))
    {
        Kprintf("RT ISO stream not stopped. Current state: %lu\n", (ULONG)ep_ctx->state);
        return UHIOERR_HOSTERROR;
    }

    xhci_ep_destroy_rt_staging_slab(ep_ctx);
    pool_free(ep_ctx->udev->controller->metaPool, ep_ctx->rt);
    ep_ctx->rt = NULL;
    if (ep_ctx->state == USB_DEV_EP_STATE_RT_ISO_STOPPED)
        xhci_ep_set_idle(ep_ctx);
    KprintfT("Successfully removed ISO handler\n");
    return UHIOERR_NO_ERROR;
}

void xhci_ep_rt_iso_in(struct ep_context *ep_ctx, APTR buffer, u32 length, u32 act_len, u16 rt_frame, u16 ubr_flags)
{
    struct USBIsoHooks *hooks = ep_ctx->rt->hooks;

    /* An interval that brought nothing is routine on a fast endpoint and no
     * business of the class - unless it failed and the class asked to hear of
     * those (UHCD_IHF_IN_ERRORS). */
    struct xhci_ctrl *ctrl = ep_ctx->udev->controller;
    PERF_T0_IF(&ctrl->perf, done_t0, ctrl->prof_sample);
    if (act_len > 0 || (ubr_flags && (hooks->uih_Flags & UHCD_IHF_IN_ERRORS)))
    {
        /* Pull a destination buffer from the class, copy staged DMA into it, then signal completion. */
        struct USBBufferRequest rt_buffer_req;
        rt_buffer_req.frame = rt_frame;
        rt_buffer_req.flags = 0;
        rt_buffer_req.length = act_len;
        rt_buffer_req.data = NULL;

        CallHookPkt(hooks->uih_InRequestHook, RT_HOOK_OBJ(hooks), &rt_buffer_req);

        if (rt_buffer_req.data)
        {
            u32 copy_len = act_len < rt_buffer_req.length ? act_len : rt_buffer_req.length;
            memcpy(rt_buffer_req.data, buffer, copy_len);
            rt_buffer_req.length = copy_len;
            rt_buffer_req.flags = ubr_flags; /* done direction carries the wire status */

            CallHookPkt(hooks->uih_InDoneHook, RT_HOOK_OBJ(hooks), &rt_buffer_req);
        }
    }
    PERF_ADD_IF(&ctrl->perf, XP_RT_DONE, done_t0, ctrl->prof_sample);

    xhci_ep_rt_iso_update_counters(ep_ctx, length);
}

void xhci_ep_rt_iso_out(struct ep_context *ep_ctx, APTR buffer, u32 length, u32 act_len, u16 rt_frame, u16 ubr_flags)
{
    struct USBIsoHooks *hooks = ep_ctx->rt->hooks;
    (void)buffer;

    if (hooks->uih_OutDoneHook)
    {
        /* OUT path: completion hook only. OutReqHook is before transfer. */
        struct USBBufferRequest rt_buffer_req;
        rt_buffer_req.data = buffer;
        rt_buffer_req.frame = rt_frame;
        rt_buffer_req.length = act_len;
        rt_buffer_req.flags = ubr_flags; /* done direction carries the wire status */
        struct xhci_ctrl *ctrl = ep_ctx->udev->controller;
        PERF_T0_IF(&ctrl->perf, done_t0, ctrl->prof_sample);
        CallHookPkt(hooks->uih_OutDoneHook, RT_HOOK_OBJ(hooks), &rt_buffer_req);
        PERF_ADD_IF(&ctrl->perf, XP_RT_DONE, done_t0, ctrl->prof_sample);
    }

    xhci_ep_rt_iso_update_counters(ep_ctx, length);
}

/* Shared per-TD scheduling steps of the IN and OUT schedulers — the CFC
 * frame policy and the room/grow backpressure live in exactly one place. */
static BOOL rt_ensure_room(struct ep_context *ep_ctx)
{
    if (xhci_submit_has_room(ep_ctx, 2))
        return TRUE;
    return xhci_ring_grow(ep_ctx->udev->controller, xhci_ep_get_ring(ep_ctx), XHCI_SEGMENTS_PER_RING) &&
           xhci_submit_has_room(ep_ctx, 2);
}

/*
 * A refill pass far enough ahead of the controller - RT_ISO_FAR_UFRAMES
 * from MFINDEX + IST to the stream's next microframe - neither looks at the
 * clock for each TD nor hands each over at once: its TDs follow on from the
 * last, and go to the controller together, with one doorbell at the pass's
 * end.  No hook runs that long.  A nearer pass, a stream's first among
 * them, picks each TD's frame by the clock and (OUT) hands each over at
 * once, since a class's request hook may mix its next pass and run long.
 * Without CFC the next microframe only trails the controller (it serves
 * each TD as soon as it can), so such a pass is never wrongly far.
 */
static BOOL rt_pass_is_far(struct ep_context *ep_ctx)
{
    const u32 mfindex = mmio_read32(&ep_ctx->udev->controller->run_regs->microframe_index);
    return rt_uf_delta(ep_ctx->rt->next_uframe, mfindex + ep_ctx->rt->ist) >= (s32)RT_ISO_FAR_UFRAMES;
}

static u16 rt_pick_frame(struct ep_context *ep_ctx, BOOL far)
{
    /* CFC controllers pin Frame ID to a slot; without CFC the HW chooses via
     * SIA, but the hooks still see a monotonic frame counter. */
    return (ep_ctx->udev->controller->cfc_supported && !far)
               ? xhci_rt_iso_clamp_frame(ep_ctx)
               : RT_UFRAME_TO_FRAME(ep_ctx->rt->next_uframe);
}

/*
 * Completion events and interrupts (enum xhci_rt_signal).  An endpoint served
 * every microframe would otherwise interrupt 8000 times a second, and run a
 * refill for each TD.  A stream interrupts once a period: the largest power
 * of two up to a quarter of the pipeline, so three quarters of it remain
 * while an interrupt waits to be served and the class's hooks run; none
 * below a frame (every TD interrupts then), at most RT_ISO_IRQ_FRAMES_MAX
 * frames.  Periods are aligned to frame numbers, and the TD starting one
 * interrupts, OUT and IN alike.  A controller serves an endpoint in the same
 * microframe of each of its intervals (the CM4's in the first of a frame),
 * so a stream's OUT and its feedback IN interrupt in the same microframe,
 * one wake-up for both.  The refills run from these interrupts.
 *
 * Between them an IN TD raises an event without an interrupt: its data has
 * to be handed over.  An OUT TD raises none: the controller reports it only
 * if it fails or misses its interval, and the next event of a later TD tells
 * it was sent.  The first OUT TD of each refill pass is the exception, with
 * an event: when the ring runs empty, the silent TDs before the oldest TD
 * that owes an event are the ones the controller sent
 * (xhci_td_take_sent_rt()).  A stream's end needs no interrupt of its own:
 * the controller reports the ring empty after the last TD, and that event
 * interrupts.
 */
static u32 rt_irq_period(const struct ep_context *ep_ctx, u32 depth_uframes)
{
    const u32 most = RT_ISO_IRQ_FRAMES_MAX * RT_ISO_UFRAMES_PER_FRAME;
    const u32 quarter = depth_uframes / RT_ISO_IRQ_SHARE;
    u32 period = RT_ISO_UFRAMES_PER_FRAME;

    if (ep_ctx->udev->controller->hci_version < 0x100 || quarter < period)
        return 0; /* BEI is xHCI 1.0's */
    while (period * 2U <= quarter && period < most)
        period *= 2U;
    return period;
}

/* Is uframe the edge of an interrupt period?  Without periods every one is. */
static BOOL rt_period_edge(u32 uframe, u32 period)
{
    return period == 0 || (uframe & (period - 1U)) == 0;
}

/* The signal of the TD at uframe: the TD starting an interrupt period
 * interrupts; between them one that owes an event (every IN TD, an OUT
 * pass's first) raises one, and any other none. */
static enum xhci_rt_signal rt_td_signal(u32 uframe, u32 period, BOOL owes_event)
{
    if (rt_period_edge(uframe, period))
        return XHCI_RT_INTERRUPT;
    return owes_event ? XHCI_RT_EVENT : XHCI_RT_SILENT;
}

/* An OUT TD's interrupt period comes from the pipeline its prefetch holds at
 * this TD's length; an IN stream's is fixed at its start. */
static u32 rt_out_irq_period(const struct ep_context *ep_ctx, u32 prefetch_bytes, u32 length)
{
    const u32 depth_tds = prefetch_bytes / (length ? length : 1U);
    return rt_irq_period(ep_ctx, depth_tds * ep_ctx->rt_uframes_per_esit);
}

static void rt_advance(struct ep_context *ep_ctx, u32 bytes)
{
    ep_ctx->rt->next_uframe = (u16)(((u32)ep_ctx->rt->next_uframe + ep_ctx->rt_uframes_per_esit) & RT_ISO_UF_MASK);
    ep_ctx->rt->inflight_bytes += bytes;
}

/**
 * rt_queue_empty_out() - Send an interval the class had nothing for.
 * @ep_ctx: the OUT stream's endpoint.
 * @far: the pass is far ahead (rt_pass_is_far()).
 *
 * A request hook that gives no span gives an empty interval: it goes out as
 * a zero-length packet, as other hosts send it (AROS's pcixhci, denebusb),
 * so the stream keeps its timing and the done hook hears of the interval.
 * The pass ends with it: asking again at once would get the same answer.
 * The TD interrupts, so the class is asked again once it has gone: with
 * nothing else in flight nothing else would ask, and the stream stayed
 * silent until the next START.  A class that keeps answering empty costs an
 * interrupt an interval.
 */
static void rt_queue_empty_out(struct ep_context *ep_ctx, BOOL far)
{
    const struct xhci_rt_td_desc desc = {
        .frame = rt_pick_frame(ep_ctx, far), /* the hook may have run long */
        .dir = XHCI_DIR_OUT,
        .signal = XHCI_RT_INTERRUPT,
    };
    s8 ret = xhci_submit_rt_td(ep_ctx->udev, ep_ctx, NULL, 0, &desc, far);
    if (ret != UHIOERR_NO_ERROR)
    {
        Kprintf("RT ISO empty TD failed %ld\n", (LONG)ret);
        return;
    }
    rt_advance(ep_ctx, 0);
}

static void xhci_ep_schedule_rt_iso_out(struct ep_context *ep_ctx)
{
    struct USBIsoHooks *hooks = ep_ctx->rt->hooks;
    u32 prefetch_bytes = hooks->uih_MaxPrefetch ? hooks->uih_MaxPrefetch : 2048;
    const BOOL far = rt_pass_is_far(ep_ctx);
    BOOL pass_first = TRUE;

    while (ep_ctx->rt->inflight_bytes < prefetch_bytes)
    {
        /* Don't enqueue if the ring can't take an RT TD (two TRBs at most: a
         * buffer crossing 64 KB); try to grow first */
        if (!rt_ensure_room(ep_ctx))
            break;

        struct USBBufferRequest rt_buffer_req;
        rt_buffer_req.length = prefetch_bytes;
        rt_buffer_req.data = ep_ctx->rt->last_buffer;
        rt_buffer_req.flags = 0;
        rt_buffer_req.frame = rt_pick_frame(ep_ctx, far); /* monotonic frame counter to avoid jumps */

        KprintfT("RT ISO OUT sched frame=%lu len=%lu inflight_bytes=%lu inflight_tds=%lu\n",
                 (ULONG)rt_buffer_req.frame,
                 (ULONG)rt_buffer_req.length,
                 (ULONG)ep_ctx->rt->inflight_bytes,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx));

        struct xhci_ctrl *ctrl = ep_ctx->udev->controller;
        PERF_T0_IF(&ctrl->perf, req_t0, ctrl->prof_sample);
        CallHookPkt(hooks->uih_OutRequestHook, RT_HOOK_OBJ(hooks), &rt_buffer_req);
        PERF_ADD_HIST_IF(&ctrl->perf, XP_RT_OUT_REQ, req_t0, ctrl->prof_sample, &ctrl->rtReqHist);

        if (!rt_buffer_req.data || rt_buffer_req.length == 0)
        {
            KprintfT("RT ISO hook provided no buffer/length\n");
            rt_queue_empty_out(ep_ctx, far);
            break;
        }

        u32 offset = 0;
        if (rt_buffer_req.data == ep_ctx->rt->last_buffer)
        {
            offset = ep_ctx->rt->last_filled;
        }
        else
        {
            ep_ctx->rt->last_buffer = rt_buffer_req.data;
        }
        ep_ctx->rt->last_filled = offset + rt_buffer_req.length;

        /* The hook may have run long (a class mixes its next pass from it): a
         * near pass picks the frame again and hands the TD to the controller
         * at once, so no TD reaches it later than its frame allows.  The pick
         * comes before the signal: a late one moves next_uframe on. */
        const u32 length = rt_buffer_req.length;
        const u16 frame = rt_pick_frame(ep_ctx, far);
        const struct xhci_rt_td_desc desc = {
            .frame = frame,
            .dir = XHCI_DIR_OUT,
            .signal = rt_td_signal(ep_ctx->rt->next_uframe, rt_out_irq_period(ep_ctx, prefetch_bytes, length),
                                   pass_first),
        };
        PERF_T0_IF(&ctrl->perf, submit_t0, ctrl->prof_sample);
        s8 ret = xhci_submit_rt_td(ep_ctx->udev, ep_ctx,
                                   (APTR)((u8 *)rt_buffer_req.data + offset), length, &desc, far);
        PERF_ADD_IF(&ctrl->perf, XP_RT_SUBMIT, submit_t0, ctrl->prof_sample);
        if (ret != UHIOERR_NO_ERROR)
        {
            Kprintf("RT ISO submit failed %ld\n", (LONG)ret);
            break;
        }

        pass_first = FALSE;
        rt_advance(ep_ctx, length);
        KprintfT("RT ISO OUT queued frame=%lu len=%lu inflight_bytes=%lu inflight_tds=%lu\n",
                 (ULONG)desc.frame,
                 (ULONG)length,
                 (ULONG)ep_ctx->rt->inflight_bytes,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx));
    }

    xhci_submit_giveback(ep_ctx->udev, ep_ctx);
}

/*
 * The pipeline, RT_ISO_IN_TARGET_FRAMES deep, is topped up an interrupt
 * period at a time (see rt_irq_period), so the hooks run at most a period
 * late.
 */
static void xhci_ep_schedule_rt_iso_in(struct ep_context *ep_ctx)
{
    const u32 period = ep_ctx->rt->in_irq_period;
    const u32 uframes_per_esit = ep_ctx->rt_uframes_per_esit;
    const u32 batch = (period > uframes_per_esit) ? period / uframes_per_esit : 1U;
    const u32 inflight = xhci_ep_get_active_td_count(ep_ctx);
    if (inflight + batch > ep_ctx->rt->inflight_tds_target)
        return;
    const BOOL far = rt_pass_is_far(ep_ctx);

    for (u32 remaining = ep_ctx->rt->inflight_tds_target - inflight; remaining; --remaining)
    {
        /* Same backpressure rule as the OUT path: bail before alloc if no room. */
        if (!rt_ensure_room(ep_ctx))
            break;

        /* the pick comes before the signal: a late one moves next_uframe on */
        const u16 frame = rt_pick_frame(ep_ctx, far);
        const struct xhci_rt_td_desc desc = {
            .frame = frame,
            .dir = XHCI_DIR_IN,
            .signal = rt_td_signal(ep_ctx->rt->next_uframe, period, TRUE), /* its data is handed over */
        };
        /* One TD per service interval, sized for everything the interval can
         * carry: a high-bandwidth or SuperSpeed endpoint sends several
         * packets in it. */
        const u32 td_length = ep_ctx->rt_esit_payload;

        APTR staging = slab_alloc(&ep_ctx->rt->in_staging_slab);
        if (!staging)
        {
            Kprintf("Failed to alloc RT ISO staging buffer\n");
            break;
        }

        KprintfT("RT ISO IN sched frame=%lu len=%lu inflight_bytes=%lu inflight_tds=%lu\n",
                 (ULONG)desc.frame,
                 (ULONG)td_length,
                 (ULONG)ep_ctx->rt->inflight_bytes,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx));

        struct xhci_ctrl *ctrl = ep_ctx->udev->controller;
        PERF_T0_IF(&ctrl->perf, submit_t0, ctrl->prof_sample);
        /* IN TDs go to the controller together, at the pass's end */
        s8 ret = xhci_submit_rt_td(ep_ctx->udev, ep_ctx, staging, td_length, &desc, TRUE);
        PERF_ADD_IF(&ctrl->perf, XP_RT_SUBMIT, submit_t0, ctrl->prof_sample);
        if (ret != UHIOERR_NO_ERROR)
        {
            slab_free(&ep_ctx->rt->in_staging_slab, staging);
            Kprintf("RT ISO submit failed %ld\n", (LONG)ret);
            break;
        }

        rt_advance(ep_ctx, td_length);
        KprintfT("RT ISO IN queued frame=%lu len=%lu inflight_bytes=%lu inflight_tds=%lu\n",
                 (ULONG)desc.frame,
                 (ULONG)td_length,
                 (ULONG)ep_ctx->rt->inflight_bytes,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx));
    }

    xhci_submit_giveback(ep_ctx->udev, ep_ctx);
}

/**
 * xhci_ep_rt_iso_stopped() - A stream with nothing left in flight has stopped.
 * @ep_ctx: the stream's endpoint.
 *
 * Nothing of the run is kept for the next START: the IN staging slab goes (a
 * START builds its own, and one built over it would leak it), and so do the
 * OUT pipeline's byte count and the span a class was filling, which TDs
 * dropped on the way out would leave behind.  Then the client's STOP is
 * answered.
 */
void xhci_ep_rt_iso_stopped(struct ep_context *ep_ctx)
{
    struct xhci_xfer *stop_req = ep_ctx->rt ? ep_ctx->rt->stop_pending : NULL;

    xhci_ep_set_rt_stopped(ep_ctx);
    if (!stop_req)
        return;

    stop_req->error = UHIOERR_NO_ERROR;
    xhci_xfer_reply(stop_req); /* the STOP_STREAM shadow copies back to its client */
}

BOOL xhci_ep_rt_iso_take_sent(struct ep_context *ep_ctx, struct xhci_td_completion *out)
{
    return xhci_td_take_sent_rt(ep_default_tds(ep_ctx), out);
}

/**
 * xhci_ep_rt_iso_ring_empty() - A stopping stream's ring ran empty.
 * @ep_ctx: the stream's endpoint, in RT_ISO_STOPPING.
 *
 * The silent TDs the controller sent before the ring ran empty have been
 * delivered (xhci_ep_rt_iso_take_sent()).  With nothing left on the list the
 * stop is done.  A TD that is left owes an event, and it is one of two kinds:
 * queued after the ring ran empty, with this event already on its way, so the
 * controller is serving it now; or missed without an event, so nothing will
 * ever name it.  The event does not tell them apart: a controller older than
 * xHCI 1.1 names no TRB in it (xHCI 4.10.3.1).  Dropping a TD the controller
 * still serves would give its IN buffer back while the controller writes into
 * it.  So the endpoint is stopped first (xhci_ep_request_stop()), and the
 * recovery that follows retires what is left and ends the stop (ep_service()).
 */
void xhci_ep_rt_iso_ring_empty(struct ep_context *ep_ctx)
{
    if (xhci_td_is_empty(ep_default_tds(ep_ctx)))
        xhci_ep_rt_iso_stopped(ep_ctx);
    else
        xhci_ep_request_stop(ep_ctx);
}

void xhci_ep_schedule_rt_iso(struct ep_context *ep_ctx)
{
    if (ep_ctx->state != USB_DEV_EP_STATE_RT_ISO_RUNNING)
    {
        if (xhci_td_is_empty(ep_default_tds(ep_ctx)))
            xhci_ep_rt_iso_stopped(ep_ctx);
        return;
    }

    /* handle deferred queue - pending */
    xhci_ep_schedule_next(ep_ctx);

    if (!ep_ctx->rt)
    {
        Kprintf("No RT ISO state\n");
        xhci_ep_set_failed(ep_ctx);
        return;
    }

    struct xhci_ctrl *ctrl = ep_ctx->udev->controller;
    PERF_T0_IF(&ctrl->perf, sched_t0, ctrl->prof_sample);
    if (ep_ctx->rt->direction == XHCI_DIR_IN)
        xhci_ep_schedule_rt_iso_in(ep_ctx);
    else
        xhci_ep_schedule_rt_iso_out(ep_ctx);
    PERF_ADD_IF(&ctrl->perf, XP_RT_SCHED, sched_t0, ctrl->prof_sample);
}

s8 xhci_ep_rt_iso_start(struct ep_context *ep_ctx)
{
    if (ep_ctx->state != USB_DEV_EP_STATE_RT_ISO_STOPPED)
    {
        Kprintf("EP not in RT_ISO_STOPPED\n");
        return UHIOERR_HOSTERROR;
    }

    /* HCSPARAMS2.IST is 4 bits (xHCI 5.3.6): bit 3 selects the unit of bits[2:0]
     * — 0 = microframes (0..7), 1 = frames (0..7, i.e. 0..56 microframes).
     * Normalize to microframes once so users can add to MFINDEX directly. */
    u32 ist_raw = HCS_IST(mmio_read32(&ep_ctx->udev->controller->hccr->cr_hcsparams2));
    ep_ctx->rt->ist = (ist_raw & 0x8U) ? ((ist_raw & 0x7U) << 3) : (ist_raw & 0x7U);
    ep_ctx->rt->next_uframe = xhci_rt_iso_min_uf(ep_ctx, RT_ISO_SCHED_OFFSET_UFRAMES);
    xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RT_ISO_RUNNING);

    const u32 uframes_per_esit = ep_ctx->rt_uframes_per_esit;
    const u32 target_uframes = RT_ISO_IN_TARGET_FRAMES * RT_ISO_UFRAMES_PER_FRAME;
    ep_ctx->rt->inflight_tds_target = (target_uframes + uframes_per_esit - 1U) / uframes_per_esit;

    ep_ctx->rt->in_irq_period = rt_irq_period(ep_ctx, ep_ctx->rt->inflight_tds_target * uframes_per_esit);
    ep_ctx->rt->release_fired = FALSE;
    ep_ctx->rt->skipped_uframes = 0;
    ep_ctx->rt->late_refills = 0;
    Kprintf("RT ISO start slot %lu ep %lu: IST %lu uframes\n",
            (ULONG)ep_ctx->udev->slot_id, (ULONG)ep_ctx->ep_index, (ULONG)ep_ctx->rt->ist);

    /* Build the per-endpoint IN staging slab now that we know both the TD length
     * and the target inflight depth.  OUT endpoints have no staging buffer.
     *
     * Each buffer is aligned to its own size rounded up to a power of two, so
     * none crosses a 64 KB boundary and every IN TD is exactly one TRB (the
     * payload of one interval never exceeds 48 KB): it completes with that
     * TRB's one event, whose residue is the TD's. */
    if (ep_ctx->rt->direction == XHCI_DIR_IN && ep_ctx->rt_esit_payload > 0)
    {
        slab_cache_init(&ep_ctx->rt->in_staging_slab, ep_ctx->sysBase,
                        ep_ctx->udev->controller->metaPool,
                        ep_ctx->udev->controller->dmaPool,
                        ep_ctx->rt_esit_payload,
                        round_up_pow2_u32(ep_ctx->rt_esit_payload),
                        ep_ctx->rt->inflight_tds_target);
        ep_ctx->rt->in_staging_active = TRUE;
    }

    KprintfT("Starting RT ISO stream: IST=%lu uframes rt_next_uframe=%lu target_ms=%lu target_uframes=%lu uframes_per_esit=%lu target_tds=%lu\n",
             (ULONG)ep_ctx->rt->ist,
             (ULONG)ep_ctx->rt->next_uframe,
             (ULONG)RT_ISO_IN_TARGET_FRAMES,
             (ULONG)target_uframes,
             (ULONG)uframes_per_esit,
             (ULONG)ep_ctx->rt->inflight_tds_target);

    xhci_ep_schedule_rt_iso(ep_ctx);
    return UHIOERR_NO_ERROR;
}

s8 xhci_ep_rt_iso_stop(struct ep_context *ep_ctx, struct USBIsoHooks *hooks, struct xhci_xfer *stop_token)
{
    /* being stopped already, for a flush or for the command that drops the
     * endpoint: what ends the stream then answers this STOP too */
    const BOOL ending = (ep_ctx->flush_error || (ep_ctx->hold & EP_HOLD_DROP)) &&
                        !xhci_td_is_empty(ep_default_tds(ep_ctx));

    if (!ep_ctx->rt || (ep_ctx->state != USB_DEV_EP_STATE_RT_ISO_RUNNING && !ending))
    {
        Kprintf("EP not in RT_ISO_RUNNING\n");
        return UHIOERR_HOSTERROR;
    }

    if (ep_ctx->rt->hooks != hooks)
    {
        Kprintf("bad params\n");
        return UHIOERR_BADPARAMS;
    }

    if (ep_ctx->rt->stop_pending)
    {
        Kprintf("STOPRTISO already pending\n");
        return UHIOERR_HOSTERROR;
    }

    ep_ctx->rt->stop_pending = stop_token;
    Kprintf("RT ISO stop slot %lu ep %lu: %lu microframes skipped in %lu late refills\n",
            (ULONG)ep_ctx->udev->slot_id, (ULONG)ep_ctx->ep_index,
            (ULONG)ep_ctx->rt->skipped_uframes, (ULONG)ep_ctx->rt->late_refills);
    if (ending)
        return UHIOERR_NO_ERROR;

    if (xhci_td_is_empty(ep_default_tds(ep_ctx)))
        xhci_ep_rt_iso_stopped(ep_ctx);
    else
    {
        KprintfT("RT ISO stopping slot=%lu ep=%lu inflight_tds=%lu inflight_bytes=%lu\n",
                 (ULONG)ep_ctx->udev->slot_id,
                 (ULONG)ep_ctx->ep_index,
                 (ULONG)xhci_ep_get_active_td_count(ep_ctx),
                 (ULONG)ep_ctx->rt->inflight_bytes);
        xhci_ep_transition(ep_ctx, USB_DEV_EP_STATE_RT_ISO_STOPPING);
    }
    return UHIOERR_NO_ERROR;
}