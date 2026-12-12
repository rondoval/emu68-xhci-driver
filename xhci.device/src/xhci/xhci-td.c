/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The TD tracker: one list per transfer ring of the TDs on it, oldest first,
 * and what a transfer event, a stop or a teardown does to them.  The API is
 * the endpoint layer's alone (xhci-td-priv.h); every function requires
 * ctrl->xfer_lock held.
 */

#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#endif

#include <exec/errors.h>

#include <memory.h>
#include <timing.h>
#include <xhci/xhci-context.h> /* EP_CTX_CYCLE_MASK */
#include <xhci/xhci-endpoint.h>
#include <xhci/xhci-ring.h>
#include <xhci/xhci-submit.h>
#include <xhci/xhci-udev.h>
#include "xhci-td-priv.h"
#include <xhci/xhci.h>
#include <minlist.h>
#include <debug.h>

#ifdef DEBUG
#undef Kprintf
#define Kprintf(fmt, ...) PrintPistorm("[xhci-td] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

#ifdef TRACE
#undef KprintfT
#define KprintfT(fmt, ...) PrintPistorm("[xhci-td] %s: " fmt, __func__, ##__VA_ARGS__)
#endif

/* A TD on a ring: a request's, or an RT ISO TD that owns its buffer. */
struct xhci_td
{
    struct MinNode node; /* on its ring's list */
    BOOL is_rt_iso;      /* the payload is u.rt, not u.req */
    union
    {
        struct xhci_xfer *req; /* the request it carries (!is_rt_iso), never NULL */
        struct
        {
            struct xhci_dma_span span;   /* mapped buffer, owned by the TD; an IN
                                          * one is from the endpoint's staging slab */
            struct xhci_rt_td_desc desc; /* frame, direction, completion signal */
        } rt;
    } u;
    dma_addr_t last_trb;   /* trb_addrs[trb_count - 1]: the TRB whose event ends
                            * it as a rule, the lookup's fast key */
    u32 length;            /* bytes it carries */
    u32 trb_count;         /* TRBs written for it */
    u32 trb_cap;           /* entries trb_addrs was allocated for (its size class) */
    dma_addr_t *trb_addrs; /* ring address of each of its TRBs, owned by the TD */
    BOOL short_seen;       /* a short packet ended it before its last TRB, */
    u32 short_act_len;     /* having moved this many bytes: the length it
                            * completes with at its last TRB's event */
};

/* The TDs on one transfer ring. */
struct xhci_td_list
{
    struct MinList list;       /* struct xhci_td, oldest first: in ring order */
    struct xhci_ctrl *ctrl;    /* the controller: its TD and TRB-address slabs */
    struct ExecBase *sysBase;  /* ctrl->sysBase, copied at create */
    u32 count;                 /* TDs on list */
    struct xhci_ring *ring;    /* the ring these TDs ride (one list per ring) */
    struct ep_context *ep_ctx; /* back-reference for per-endpoint resource cleanup */
    struct xhci_td *named_td;  /* RT ISO: the TD an event names while the TDs before it
                                * come out, one a call (xhci_td_complete_by_trb); NULL
                                * otherwise.  Spares a search per call */
};

/**
 * td_oldest() - The oldest TD on a list.
 * @td_list: the list.
 *
 * Return: the TD at its head, NULL if the list is empty.
 */
static inline struct xhci_td *td_oldest(const struct xhci_td_list *td_list)
{
    struct MinNode *head = td_list->list.mlh_Head;
    return head->mln_Succ ? (struct xhci_td *)head : NULL;
}

/**
 * td_next() - The TD after one on its list.
 * @td: a TD on a list.
 *
 * Return: the next TD, NULL after the last.
 */
static inline struct xhci_td *td_next(const struct xhci_td *td)
{
    struct MinNode *next = td->node.mln_Succ;
    return next->mln_Succ ? (struct xhci_td *)next : NULL;
}

/**
 * td_is_expired_at() - Whether a TD is past its NAK deadline.
 * @td: the TD.
 * @now: get_time() of the caller's tick.
 *
 * A TD's deadline is its request's; RT ISO TDs have none.
 *
 * Return: TRUE if it is past its deadline.
 */
static inline BOOL td_is_expired_at(const struct xhci_td *td, u32 now)
{
    return !td->is_rt_iso && xhci_xfer_expired(td->u.req, now);
}

/**
 * xhci_td_slab_init() - Set up the controller's TD slab.
 * @ctrl: the controller.
 */
void xhci_td_slab_init(struct xhci_ctrl *ctrl)
{
    slab_cache_init(&ctrl->td_slab, ctrl->sysBase, ctrl->metaPool, NULL, sizeof(struct xhci_td), DMA_ALIGN_MIN, 2048);
}

/**
 * xhci_td_slab_destroy() - Release the controller's TD slab.
 * @ctrl: the controller.
 */
void xhci_td_slab_destroy(struct xhci_ctrl *ctrl)
{
    slab_cache_destroy(&ctrl->td_slab);
}

/**
 * xhci_td_create_list() - Make a ring's TD list and register it on the ring.
 * @ctrl: the controller.
 * @ep_ctx: the endpoint the ring belongs to.
 * @ring: the ring (xhci_ring_set_td_list()).
 *
 * Return: the empty list, NULL when no memory is left.
 */
struct xhci_td_list *xhci_td_create_list(struct xhci_ctrl *ctrl, struct ep_context *ep_ctx,
                                         struct xhci_ring *ring)
{
    struct ExecBase *SysBase = ctrl->sysBase;
    struct xhci_td_list *td_list = pool_zalloc(ctrl->metaPool, sizeof(struct xhci_td_list));
    if (!td_list)
    {
        Kprintf("Failed to alloc TD list\n");
        return NULL;
    }

    _NewMinList(&td_list->list);
    td_list->ctrl = ctrl;
    td_list->sysBase = ctrl->sysBase;
    td_list->ring = ring;
    td_list->ep_ctx = ep_ctx;

    xhci_ring_set_td_list(ring, td_list);
    return td_list;
}

/**
 * xhci_td_destroy_list() - Fail a list's TDs, unregister it and free it.
 * @td_list: the list; NULL does nothing.
 * @error: the io_Error its requests are answered with.
 */
void xhci_td_destroy_list(struct xhci_td_list *td_list, s8 error)
{
    if (!td_list)
        return;
    struct ExecBase *SysBase = td_list->sysBase;

    xhci_td_fail_all(td_list, error);

    xhci_ring_set_td_list(td_list->ring, NULL);
    pool_free(td_list->ctrl->metaPool, td_list);
}

/**
 * xhci_td_is_empty() - Whether a list holds no TD.
 * @td_list: the list; NULL counts as empty.
 *
 * Return: TRUE if no TD is on it.
 */
BOOL xhci_td_is_empty(struct xhci_td_list *td_list)
{
    return !td_list || _IsMinListEmpty(&td_list->list);
}

/**
 * xhci_td_any_expired() - Whether any TD on a list is past its NAK deadline.
 * @td_list: the ring's TD list.
 * @now: get_time() of the caller's tick.
 *
 * Return: TRUE at the first expired TD found.
 */
BOOL xhci_td_any_expired(struct xhci_td_list *td_list, u32 now)
{
    if (!td_list)
        return FALSE;

    for (const struct xhci_td *td = td_oldest(td_list); td; td = td_next(td))
    {
        if (td_is_expired_at(td, now))
        {
            KprintfT("Found expired TD req=%lx deadline=%lu now=%lu\n",
                     (ULONG)td->u.req, (ULONG)td->u.req->deadline_us, (ULONG)now);
            return TRUE;
        }
    }
    return FALSE;
}

/**
 * xhci_td_find_by_cookie() - The direct transfer on a ring with a cookie.
 * @td_list: the ring's TD list.
 * @cookie: the cookie its client gave it.
 *
 * Return: the request, NULL if none on the list has @cookie.
 */
struct xhci_xfer *xhci_td_find_by_cookie(struct xhci_td_list *td_list, APTR cookie)
{
    if (!td_list)
        return NULL;

    for (const struct xhci_td *td = td_oldest(td_list); td; td = td_next(td))
    {
        if (!td->is_rt_iso && (td->u.req->priv_flags & REQ_DIRECT) && td->u.req->cookie == cookie)
            return td->u.req;
    }
    return NULL;
}

/**
 * xhci_td_count() - The number of TDs on a list.
 * @td_list: the list; NULL counts as empty.
 *
 * Return: the count.
 */
u32 xhci_td_count(struct xhci_td_list *td_list)
{
    return td_list ? td_list->count : 0;
}

/**
 * td_new() - Put a new TD at the end of a list.
 * @td_list: the ring's TD list.
 * @trb_addrs: ring address of each TRB written for it; the TD takes it over.
 * @trb_count: TRBs written, at least one.
 * @trb_cap: entries @trb_addrs was allocated for.
 *
 * The caller fills in the payload and the length.
 *
 * Return: the TD, NULL when no memory is left (@trb_addrs stays the caller's).
 */
static struct xhci_td *td_new(struct xhci_td_list *td_list, dma_addr_t *trb_addrs, u32 trb_count, u32 trb_cap)
{
    struct ExecBase *SysBase = td_list->sysBase;
    struct xhci_td *td = slab_zalloc(&td_list->ctrl->td_slab);
    if (!td)
    {
        Kprintf("Failed to alloc xhci_td\n");
        return NULL;
    }

    td->trb_count = trb_count;
    td->trb_cap = trb_cap;
    td->trb_addrs = trb_addrs;
    td->last_trb = trb_addrs[trb_count - 1];

    AddTailMinList(&td_list->list, &td->node);
    td_list->count++;
    return td;
}

/**
 * xhci_td_add() - Track the TD of a request.
 * @td_list: the ring's TD list.
 * @req: the request; marked REQ_ON_RING.
 * @trb_addrs: ring address of each TRB written; the TD takes it over.
 * @trb_count: TRBs written.
 * @trb_cap: entries @trb_addrs was allocated for.
 *
 * Return: TRUE if tracked; FALSE (no list, no memory) leaves @trb_addrs the
 * caller's.
 */
BOOL xhci_td_add(struct xhci_td_list *td_list,
                 struct xhci_xfer *req,
                 dma_addr_t *trb_addrs,
                 u32 trb_count,
                 u32 trb_cap)
{
    if (!td_list)
        return FALSE;

    struct xhci_td *td = td_new(td_list, trb_addrs, trb_count, trb_cap);
    if (!td)
        return FALSE;

    td->u.req = req;
    td->length = req->data_length;
    req->priv_flags |= REQ_ON_RING;
    return TRUE;
}

/**
 * xhci_td_add_rt() - Track an RT ISO TD.
 * @td_list: the ring's TD list.
 * @span: its mapped buffer; the TD takes it over.
 * @desc: its frame, direction and completion signal.
 * @trb_addrs: ring address of each TRB written; the TD takes it over.
 * @trb_count: TRBs written.
 *
 * Return: TRUE if tracked; FALSE (no list, no memory) leaves @span and
 * @trb_addrs the caller's.
 */
BOOL xhci_td_add_rt(struct xhci_td_list *td_list,
                    const struct xhci_dma_span *span,
                    const struct xhci_rt_td_desc *desc,
                    dma_addr_t *trb_addrs,
                    u32 trb_count)
{
    if (!td_list)
        return FALSE;

    /* never link-aligned: an RT TD writes the TRBs it reserved, so its count
     * is its cap */
    struct xhci_td *td = td_new(td_list, trb_addrs, trb_count, trb_count);
    if (!td)
        return FALSE;

    td->is_rt_iso = TRUE;
    td->u.rt.span = *span;
    td->u.rt.desc = *desc;
    td->length = span->length;
    return TRUE;
}

/**
 * td_sum_trb_lengths() - Data bytes of a TD's first TRBs.
 * @td: the TD.
 * @end: index of the first TRB not counted.
 *
 * A control TD's setup TRB is not data.  TRB lengths are read back from the
 * ring; the controller never modifies them.
 *
 * Return: the sum of the lengths of the TRBs before @end.
 */
static u32 td_sum_trb_lengths(const struct xhci_td *td, u32 end)
{
    const u32 first = (!td->is_rt_iso && td->u.req->type == UHCD_EPTYPE_CONTROL) ? 1u : 0u;
    u32 sum = 0;

    for (u32 i = first; i < end; ++i)
    {
        const struct xhci_generic_trb *trb = (const struct xhci_generic_trb *)(uintptr_t)td->trb_addrs[i];
        sum += TRB_LEN(le32(trb->field[2]));
    }
    return sum;
}

/**
 * td_bytes_through() - Data bytes a TD moved up to and including one of its TRBs.
 * @td: the TD.
 * @trb_index: index of the TRB an event names.
 * @residue: the event's length field: bytes that TRB did not move.
 *
 * The TRBs before @trb_index moved all their bytes; @trb_index moved its
 * length less @residue.  A control TD's setup TRB moves no data
 * (td_sum_trb_lengths()).
 *
 * Return: the byte count.
 */
static u32 td_bytes_through(const struct xhci_td *td, u32 trb_index, u32 residue)
{
    const u32 sum = td_sum_trb_lengths(td, trb_index + 1);
    return (sum > residue) ? sum - residue : 0;
}

/**
 * td_trb_index() - Where a TRB is in a TD.
 * @td: the TD.
 * @trb_addr: a TRB's ring address.
 *
 * Return: the TRB's index in the TD, -1 if it is not one of the TD's.
 */
static s32 td_trb_index(const struct xhci_td *td, dma_addr_t trb_addr)
{
    for (u32 i = 0; i < td->trb_count; ++i)
    {
        if (td->trb_addrs[i] == trb_addr)
            return (s32)i;
    }
    return -1;
}

/**
 * td_find_by_trb() - The TD a TRB belongs to.
 * @td_list: the ring's TD list.
 * @trb_addr: the TRB's ring address.
 * @trb_index_out: the TRB's index in the TD, when one is found.
 *
 * A fast pass first: the event of a TD's last TRB is the overwhelming case,
 * so the scan of the TRBs inside the TDs (mid-TD shorts, recovery stops) only
 * runs when no TD's last TRB matched.
 *
 * Return: the TD, NULL if no TD on the list holds the TRB.
 */
static struct xhci_td *td_find_by_trb(struct xhci_td_list *td_list, dma_addr_t trb_addr, u32 *trb_index_out)
{
    for (struct xhci_td *td = td_oldest(td_list); td; td = td_next(td))
    {
        if (td->last_trb == trb_addr)
        {
            *trb_index_out = td->trb_count - 1;
            return td;
        }
    }

    for (struct xhci_td *td = td_oldest(td_list); td; td = td_next(td))
    {
        const s32 trb_index = td_trb_index(td, trb_addr);
        if (trb_index >= 0)
        {
            *trb_index_out = (u32)trb_index;
            return td;
        }
    }
    return NULL;
}

/**
 * td_find_named() - td_find_by_trb(), trying the TD the last event named first.
 * @td_list: the ring's TD list.
 * @trb_addr: the TRB's ring address.
 * @trb_index_out: the TRB's index in the TD, when one is found.
 *
 * The TDs the controller went past to reach an event's TD come out one a
 * call (xhci_td_complete_by_trb()), and each call would search the list again.
 *
 * Return: the TD, NULL if no TD on the list holds the TRB.
 */
static struct xhci_td *td_find_named(struct xhci_td_list *td_list, dma_addr_t trb_addr, u32 *trb_index_out)
{
    struct xhci_td *named_td = td_list->named_td;
    if (named_td)
    {
        const s32 trb_index = td_trb_index(named_td, trb_addr);
        if (trb_index >= 0)
        {
            *trb_index_out = (u32)trb_index;
            return named_td;
        }
    }
    return td_find_by_trb(td_list, trb_addr, trb_index_out);
}

/**
 * td_unlink() - Take a TD off its list.
 * @td_list: the list it is on.
 * @td: the TD; still the caller's to free (td_free()).
 */
static void td_unlink(struct xhci_td_list *td_list, struct xhci_td *td)
{
    struct ExecBase *SysBase = td_list->sysBase;
    if (td_list->named_td == td)
        td_list->named_td = NULL;
    RemoveMinNode(&td->node);
    td_list->count--;
}

/**
 * td_free() - Free a TD taken off its list, with its TRB-address array.
 * @td_list: the list it was on.
 * @td: the TD.
 */
static void td_free(struct xhci_td_list *td_list, struct xhci_td *td)
{
    xhci_td_trb_addrs_free(td_list->ctrl, td->trb_addrs, td->trb_cap);
    slab_free(&td_list->ctrl->td_slab, td);
}

/**
 * td_cancel() - End a TD without its completion event.
 * @td_list: the list it is on.
 * @td: the TD; taken off and freed.
 * @error: the io_Error its request is answered with.
 * @actual: bytes it moved.
 *
 * Its request is answered with @error and @actual.  An RT ISO TD has no
 * request: its buffer is released and its data dropped.
 */
static void td_cancel(struct xhci_td_list *td_list, struct xhci_td *td, s8 error, u32 actual)
{
    td_unlink(td_list, td);

    if (td->is_rt_iso)
    {
        xhci_dma_span_unmap(td_list->ctrl, &td->u.rt.span, 0);
        if (td->u.rt.desc.dir == XHCI_DIR_IN)
            xhci_ep_free_rt_iso_buffer(td_list->ep_ctx, td->u.rt.span.buffer);
    }
    else
    {
        xhci_dma_span_unmap(td_list->ctrl, &td->u.req->data_span, actual);
        xhci_xfer_complete(NULL, td->u.req, error, actual);
    }

    td_free(td_list, td);
}

/**
 * td_is_aborted() - Whether an abort was asked for a TD's request.
 * @td: the TD.
 * @abort_reqs: struct xhci_xfer_node, the requests to abort.
 *
 * RT ISO TDs are stopped through the hook API, never aborted.
 *
 * Return: TRUE if @abort_reqs names its request.
 */
static BOOL td_is_aborted(const struct xhci_td *td, struct MinList *abort_reqs)
{
    if (td->is_rt_iso)
        return FALSE;

    for (struct MinNode *node = abort_reqs->mlh_Head; node->mln_Succ; node = node->mln_Succ)
    {
        if (((struct xhci_xfer_node *)node)->req == td->u.req)
            return TRUE;
    }
    return FALSE;
}

/**
 * td_consume() - Take a TD off its list and hand its payload to the completion path.
 * @td_list: the list it is on.
 * @td: the TD; taken off and freed.
 * @act_len: bytes it moved.
 * @passed: no event named it: the controller went past it (td_consume_passed()).
 * @out: its completion.
 */
static void td_consume(struct xhci_td_list *td_list, struct xhci_td *td, u32 act_len, BOOL passed,
                       struct xhci_td_completion *out)
{
    if (td->is_rt_iso)
    {
        *out = (struct xhci_td_completion){
            .rt = TRUE,
            .passed = passed,
            .rt_buffer = td->u.rt.span.buffer,
            .rt_length = td->u.rt.span.length,
            .rt_desc = td->u.rt.desc,
            .act_len = act_len,
        };
        /* the completion path consumes the data (and frees IN staging) */
        xhci_dma_span_unmap(td_list->ctrl, &td->u.rt.span, act_len);
    }
    else
    {
        *out = (struct xhci_td_completion){
            .passed = passed,
            .req = td->u.req,
            .act_len = act_len,
        };
        xhci_dma_span_unmap(td_list->ctrl, &td->u.req->data_span, act_len);
    }

    td_unlink(td_list, td);
    td_free(td_list, td);
}

/**
 * td_consume_passed() - Take an RT ISO TD off its list as one that no event named.
 * @td_list: the list it is on.
 * @td: the TD; taken off and freed.
 * @out: its completion, with out->passed set.
 *
 * The controller went past it (xhci_td_complete_by_trb(),
 * xhci_td_take_sent_rt()).  A silent TD owed no event and counts as sent,
 * whole; any other was missed, and nothing of it was transferred.
 */
static void td_consume_passed(struct xhci_td_list *td_list, struct xhci_td *td,
                              struct xhci_td_completion *out)
{
    const BOOL sent = td->u.rt.desc.signal == XHCI_RT_SILENT;
    td_consume(td_list, td, sent ? td->length : 0, TRUE, out);
}

/**
 * xhci_td_complete_by_trb() - Complete, or defer, the TD a transfer event names.
 * @td_list: the ring's TD list.
 * @trb_addr: the event's TRB pointer.
 * @residue: the event's length field: bytes that TRB did not move.
 * @short_packet: the event's completion code is Short Packet.
 * @out: the completion of the TD taken off.
 * @deferred: set when the event's TD is kept for a later event.
 *
 * A short packet on a non-final TRB (an IN TD's TRBs have ISP, td_isp())
 * records the exact transferred length (bytes in the preceding data TRBs plus
 * the short TRB's consumed bytes) and keeps the TD for the event of its final
 * TRB, which consumes it with the recorded length.  xHCI 4.10.1.1 says only
 * that the controller goes on to the next TD; a controller of xHCI 1.0 or
 * later sends that final event as well (Linux, which ends the TD at the
 * short packet's event, drops it as a "spurious success" on all of them).
 *
 * On consumption out->act_len is the exact transferred byte count; the per-TRB
 * event residue is only trusted when no mid-TD short was seen.
 *
 * An iso ring retires its TDs in queue order.  An event that names a TD
 * behind the oldest one says the controller went past the TDs before it
 * without an event for them.  A silent TD owed none (enum xhci_rt_signal)
 * and counts as sent.  Any other was missed without saying so, and nothing
 * of it was transferred: xHCI 4.10.3.2 lets a controller without the
 * Contiguous Frame ID capability skip the Missed Service Error event of a
 * missed interval, and any controller drop those events (all but the last
 * one of each ring) while its event ring is full.  A silent TD missed that
 * way counts as sent too, since nothing tells the two apart: the class hears
 * of a lost packet as sent, and the stream goes on as it would.  The TDs gone
 * past come out first, oldest first and one a call, with out->passed set:
 * the caller calls again until it has the event's own TD.
 *
 * Return: TRUE with a TD taken off into @out; FALSE when no TD of the list
 * holds @trb_addr, or (*@deferred) when its TD is kept.
 */
BOOL xhci_td_complete_by_trb(struct xhci_td_list *td_list, dma_addr_t trb_addr,
                             u32 residue, BOOL short_packet,
                             struct xhci_td_completion *out, BOOL *deferred)
{
    *deferred = FALSE;

    if (!td_list)
        return FALSE;

    u32 trb_index;
    struct xhci_td *td = td_find_named(td_list, trb_addr, &trb_index);
    if (!td)
        return FALSE;

    struct xhci_td *oldest = td_oldest(td_list);
    if (td->is_rt_iso && td != oldest)
    {
        td_list->named_td = td;
        td_consume_passed(td_list, oldest, out);
        return TRUE;
    }

    u32 act_len;
    if (td->short_seen)
        act_len = td->short_act_len; /* fixed by a short packet on an earlier TRB */
    else if (trb_index + 1 == td->trb_count)
        /* the final TRB's residue is the TD's: td_bytes_through() without
         * reading the ring back, on every completion */
        act_len = (td->length > residue) ? td->length - residue : 0;
    else
    {
        act_len = td_bytes_through(td, trb_index, residue);
        if (short_packet)
        {
            /* the TD ends with its final TRB's event (see above) */
            td->short_act_len = act_len;
            td->short_seen = TRUE;
            *deferred = TRUE;
            KprintfT("mid-TD short at TRB %lu/%lu: act_len=%lu\n",
                     (ULONG)trb_index, (ULONG)td->trb_count, (ULONG)act_len);
            return FALSE;
        }
        /* an error (stall, babble, transaction error) ends the TD here */
    }

    td_consume(td_list, td, act_len, FALSE, out);
    return TRUE;
}

/**
 * xhci_td_take_sent_rt() - Take the oldest TD of an RT ISO ring that ran empty, if it was sent.
 * @td_list: the ring's TD list; the controller just reported the ring empty.
 * @out: the TD's completion, as if an event had named it, with out->passed set.
 *
 * The controller found the ring empty, so it had gone past every TD queued
 * before that.  The silent ones owed no event and count as sent (see
 * xhci_td_complete_by_trb()); nothing else will ever name them.  A TD on the
 * list that owes an event was queued after the ring ran empty (or missed
 * without one, which a later event shows): its event would have come first
 * otherwise.  So was everything behind it, because every refill pass starts
 * with such a TD (xhci-ep-rtiso.c).  Only the run of silent TDs at the head
 * of the list is taken, then.
 *
 * Return: TRUE with the oldest TD taken, FALSE when the list is empty or its
 * oldest TD is not a silent one.
 */
BOOL xhci_td_take_sent_rt(struct xhci_td_list *td_list, struct xhci_td_completion *out)
{
    if (!td_list)
        return FALSE;

    struct xhci_td *oldest = td_oldest(td_list);
    if (!oldest || !oldest->is_rt_iso || oldest->u.rt.desc.signal != XHCI_RT_SILENT)
        return FALSE;

    td_consume_passed(td_list, oldest, out);
    return TRUE;
}

/**
 * xhci_td_restart_deq() - Where a ring whose stopped-in TD is gone goes on.
 * @td_list: the ring's TD list.
 *
 * The one place a dequeue pointer for a transfer ring is made.  A stopped
 * endpoint keeps its own position, and a doorbell makes it carry on from
 * there.  The pointer only has to be moved when the TD the controller
 * stopped in is no longer on the list - it failed with a halt, or it was
 * retired.  Then the ring goes on at the oldest TD left, or at the software
 * enqueue if none is left.
 *
 * The cycle bit comes from the TRB itself, not from the endpoint context's
 * DCS: the VL805 writes that field back wrong (Linux XHCI_EP_CTX_BROKEN_DCS),
 * and the TRB's cycle is what the controller has to match anyway.
 *
 * Return: the dequeue pointer, with its cycle bit.
 */
dma_addr_t xhci_td_restart_deq(struct xhci_td_list *td_list)
{
    const struct xhci_td *oldest = td_oldest(td_list);
    if (oldest)
        return xhci_ring_get_deq_ptr_for_trb(td_list->ring, oldest->trb_addrs[0]);

    return xhci_ring_get_new_dequeue_ptr(td_list->ring);
}

/**
 * xhci_td_oldest_trb() - First TRB of the oldest TD on a ring.
 * @td_list: the ring's TD list.
 *
 * TDs sit on the list in ring order, so the head's first TRB is where the
 * controller's work on the ring begins: the room check keeps the enqueue out
 * of its segment (xhci_ring_td_fits()).
 *
 * Return: the TRB's ring address, 0 if the list is empty.
 */
dma_addr_t xhci_td_oldest_trb(struct xhci_td_list *td_list)
{
    const struct xhci_td *oldest = td_oldest(td_list);
    return oldest ? oldest->trb_addrs[0] : 0;
}

/**
 * xhci_td_fail_all() - End every TD on a list without its event.
 * @td_list: the list; NULL does nothing.
 * @error: the io_Error their requests are answered with (td_cancel()).
 */
void xhci_td_fail_all(struct xhci_td_list *td_list, s8 error)
{
    if (!td_list)
        return;

    struct xhci_td *td;
    while ((td = td_oldest(td_list)) != NULL)
        td_cancel(td_list, td, error, 0);
}

/**
 * xhci_td_retire() - Retire TDs of a stopped ring, and say whether it has to be re-armed.
 * @td_list: the ring's TD list.
 * @abort_reqs: struct xhci_xfer_node, the requests whose TDs go.
 * @now_us: get_time(); the TDs past their deadline by then go too.
 * @stopped_deq: where the controller stopped on this ring.
 * @all: every TD goes.
 *
 * A victim's TRBs become No-Ops, which the controller steps over, and its
 * request is answered: UHIOERR_NAKTIMEOUT for an expired one (a deadline is
 * a NAK timeout, not "device dead" - the stack weighs UHIOERR_TIMEOUT three
 * times worse), IOERR_ABORTED otherwise.  Either way with the bytes its
 * fully consumed TRBs moved: Neptune's bulk streams go on after a NAK timeout
 * with a non-zero actual.  The TRB the controller was working on counts as
 * not moved.
 *
 * Return: 0 when the controller carries on by itself: nothing was retired,
 * or @stopped_deq is still inside a TD of the list.  Otherwise the TD it
 * stopped in is gone, and the dequeue pointer to re-arm the ring at
 * (xhci_td_restart_deq()).
 */
dma_addr_t xhci_td_retire(struct xhci_td_list *td_list, struct MinList *abort_reqs, u32 now_us,
                          dma_addr_t stopped_deq, BOOL all)
{
    if (!td_list)
        return 0;

    const dma_addr_t stopped_trb = stopped_deq & ~(dma_addr_t)EP_CTX_CYCLE_MASK;
    BOOL retired = FALSE;
    BOOL stopped_in_survivor = FALSE;

    struct xhci_td *next;
    for (struct xhci_td *td = td_oldest(td_list); td; td = next)
    {
        next = td_next(td);
        const s32 stopped_index = td_trb_index(td, stopped_trb);
        const BOOL expired = td_is_expired_at(td, now_us);

        if (!all && !expired && !td_is_aborted(td, abort_reqs))
        {
            stopped_in_survivor |= stopped_index >= 0;
            continue;
        }

        const u32 actual = (stopped_index > 0) ? td_sum_trb_lengths(td, (u32)stopped_index) : 0;

        /* stopped_index < 0: the controller never reached this TD */
        Kprintf("retiring TD: first TRB %08lx, stopped at %08lx (index %ld), actual %lu, %s\n",
                (ULONG)td->trb_addrs[0], (ULONG)stopped_trb, (LONG)stopped_index,
                actual, expired ? "expired" : "aborted");

        xhci_ring_patch_trbs_to_noop(td_list->ring, td->trb_addrs, td->trb_count, 0);
        td_cancel(td_list, td, expired ? UHIOERR_NAKTIMEOUT : IOERR_ABORTED, actual);
        retired = TRUE;
    }

    if (!retired || stopped_in_survivor)
        return 0;

    return xhci_td_restart_deq(td_list);
}
