/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * TD-list internals shared by exactly two translation units: xhci-td.c (the
 * tracker) and the endpoint layer (xhci-endpoint.c / xhci-ep-rtiso.c via
 * xhci-endpoint-priv.h).  Deliberately in src/, not include/ — nothing else
 * may track TDs.  Every function requires ctrl->xfer_lock held.
 */

#ifndef __XHCI_TD_PRIV_H
#define __XHCI_TD_PRIV_H

#include <minlist.h>
#include <xhci/xhci-td.h>
#include <xhci/xhci-xfer.h>

/* A list entry that refers to a request: an abort asked for it
 * (ep_context.abort_reqs, xhci_td_retire()). */
struct xhci_xfer_node
{
    struct MinNode node;   /* on the list */
    struct xhci_xfer *req; /* the request */
};

struct xhci_td_list; /* the TDs on one transfer ring (xhci-td.c) */
struct xhci_ring;
union xhci_trb;
struct xhci_trb_list;
struct ep_context;
struct xhci_dma_span;
struct xhci_rt_td_desc;

/* One TD list per transfer ring; creation registers the list on its ring
 * (xhci_ring_set_td_list), destruction clears it. */
struct xhci_td_list *xhci_td_create_list(struct xhci_ctrl *ctrl, struct ep_context *ep_ctx,
    struct xhci_ring *ring);
void xhci_td_destroy_list(struct xhci_td_list *td_list, s8 error);

BOOL xhci_td_is_empty(struct xhci_td_list *td_list);
/* is any TD on the list past its NAK deadline at now (get_time())? */
BOOL xhci_td_any_expired(struct xhci_td_list *td_list, u32 now);
/* the on-ring direct transfer with this cookie, or NULL */
struct xhci_xfer *xhci_td_find_by_cookie(struct xhci_td_list *td_list, APTR cookie);
u32 xhci_td_count(struct xhci_td_list *td_list);
/* Retire TDs of a stopped ring: the TDs of the abort-listed requests
 * (struct xhci_xfer_node) and the expired ones, or - flush_error not 0 -
 * every TD.  Returns the dequeue pointer to re-arm the ring at; 0 = the controller carries on by itself from where it stopped
 * (nothing retired, or it stopped in a TD that stays).  See xhci-td.c. */
bus_addr_t xhci_td_retire(struct xhci_td_list *td_list, struct MinList *abort_reqs, u32 now_us,
    const union xhci_trb *stopped_trb, s8 flush_error);

/* The TD of a request; trbs lists each TRB written for it. */
BOOL xhci_td_add(struct xhci_td_list *td_list,
    struct xhci_xfer *req,
    const struct xhci_trb_list *trbs);

/* RT ISO TD: the TD itself owns the mapped span; an IN one is a buffer of the
 * endpoint's staging slab (freed by the completion/teardown paths). */
BOOL xhci_td_add_rt(struct xhci_td_list *td_list,
    const struct xhci_dma_span *span,
    const struct xhci_rt_td_desc *desc,
    const struct xhci_trb_list *trbs);

/* Complete the TD containing trb with an exact transferred length, or -
 * for a short packet on a non-final TRB - record the length and keep the TD
 * until its final-TRB event (*deferred = TRUE, returns FALSE). */
BOOL xhci_td_complete_by_trb(struct xhci_td_list *td_list, const union xhci_trb *trb,
                             u32 residue, BOOL short_packet,
                             struct xhci_td_completion *out, BOOL *deferred);

/* The ring ran empty: take its oldest TD if it is a silent one, which the
 * controller sent without an event (see xhci-td.c).  FALSE: none to take. */
BOOL xhci_td_take_sent_rt(struct xhci_td_list *td_list, struct xhci_td_completion *out);

/* The dequeue pointer (with its cycle bit) that carries a ring on at the
 * oldest TD still on the list, or at the software enqueue if none is: what a
 * ring is re-armed at when the TD the controller stopped in is gone. */
bus_addr_t xhci_td_restart_deq(struct xhci_td_list *td_list);

/* First TRB of the oldest TD on the list (NULL if empty): the room check's bound. */
union xhci_trb *xhci_td_oldest_trb(struct xhci_td_list *td_list);

/* End every TD without its event: requests answered with error, RT ISO
 * buffers released. */
void xhci_td_fail_all(struct xhci_td_list *td_list, s8 error);

#endif /* __XHCI_TD_PRIV_H */
