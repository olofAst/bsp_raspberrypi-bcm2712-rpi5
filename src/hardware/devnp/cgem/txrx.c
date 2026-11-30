/*
 * Cadence GEM io-pkt driver: transmit and receive paths.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */
#include "cgem.h"
#include <atomic.h>
#include "bpfilter.h"
#if NBPFILTER > 0
#include <net/bpf.h>
#include <net/bpfdesc.h>
#endif

/* ------------------------------------------------------------------ receive */

/* Hand a fresh cluster to receive descriptor i */
static void cgem_rx_arm(Cgem *cgem, unsigned i, struct mbuf *m)
{
    uint32_t * const d = cgem_desc(cgem, cgem->rxd, i);
    const off64_t phys = pool_phys(m->m_ext.ext_buf, m->m_ext.ext_page);

    /* the MAC writes at buffer + CGEM_RX_OFFSET; keep m_data in step */
    m->m_data = m->m_ext.ext_buf + CGEM_RX_OFFSET;
    CACHE_INVAL(&cgem->cachectl, m->m_ext.ext_buf, phys, m->m_ext.ext_size);

    cgem->rx_mb[i] = m;
    d[1] = 0;
    /* writing word 0 with USED clear gives the descriptor to the MAC: do it last */
    cgem_desc_set_addr(cgem, d, (uint64_t)phys + cgem->bmstr,
                       (i == CGEM_NUM_RX - 1) ? RXD_WRAP : 0);
}

int cgem_rx_fill(Cgem *cgem)
{
    unsigned i;

    for (i = 0; i < CGEM_NUM_RX; i++) {
        struct mbuf * const m = m_getcl(M_NOWAIT, MT_DATA, M_PKTHDR);
        if (m == NULL) {
            CGEM_ERROR("out of mbuf clusters for the receive ring");
            cgem_rx_free(cgem);
            return ENOMEM;
        }
        cgem_rx_arm(cgem, i, m);
    }
    return EOK;
}

void cgem_rx_free(Cgem *cgem)
{
    unsigned i;

    if (cgem->rxd == NULL) {
        return;
    }
    for (i = 0; i < CGEM_NUM_RX; i++) {
        uint32_t * const d = cgem_desc(cgem, cgem->rxd, i);
        /* USED: nothing for the MAC to fill */
        cgem_desc_set_addr(cgem, d, 0, RXD_USED | ((i == CGEM_NUM_RX - 1) ? RXD_WRAP : 0));
        if (cgem->rx_mb[i] != NULL) {
            m_freem(cgem->rx_mb[i]);
            cgem->rx_mb[i] = NULL;
        }
    }
}

void cgem_rx_process(Cgem *cgem, struct nw_work_thread *wtp)
{
    struct ifnet *ifp = &cgem->sc_ec.ec_if;
    unsigned budget = CGEM_NUM_RX;

    while (budget-- != 0) {
        const unsigned i = cgem->rx_idx;
        uint32_t * const d = cgem_desc(cgem, cgem->rxd, i);
        struct mbuf *m, *mnew;
        uint32_t ctrl;
        unsigned len;
        uint8_t *dptr;

        if ((d[0] & RXD_USED) == 0) {
            break;
        }
        ctrl = d[1];
        m = cgem->rx_mb[i];
        cgem->rx_idx = (i + 1) % CGEM_NUM_RX;

        len = RXD_LEN(ctrl);
        if (((ctrl & (RXD_SOF | RXD_EOF)) != (RXD_SOF | RXD_EOF)) ||
            (len == 0) || (len > (CGEM_RX_BUF_SIZE - CGEM_RX_OFFSET))) {
            /* a frame that does not fit one buffer: not expected at the standard MTU */
            ifp->if_ierrors++;
            cgem->stats.un.estats.internal_rx_errors++;
            cgem_rx_arm(cgem, i, m);
            continue;
        }

        mnew = m_getcl_wtp(M_DONTWAIT, MT_DATA, M_PKTHDR, wtp);
        if (mnew == NULL) {
            /* no replacement: drop this frame and reuse its buffer */
            cgem->stats.rx_failed_allocs++;
            ifp->if_ierrors++;
            cgem_rx_arm(cgem, i, m);
            continue;
        }
        cgem_rx_arm(cgem, i, mnew);

        m->m_pkthdr.len = m->m_len = len;
        m->m_pkthdr.rcvif = ifp;
        CACHE_INVAL(&cgem->cachectl, m->m_data, pool_phys(m->m_data, m->m_ext.ext_page), len);

        cgem->stats.octets_rxed_ok += len;
        cgem->stats.rxed_ok++;
        ifp->if_ipackets++;
        dptr = mtod(m, uint8_t *);
        if (dptr[0] & 1) {
            if (IS_BROADCAST(dptr)) {
                cgem->stats.rxed_broadcast++;
            } else {
                cgem->stats.rxed_multicast++;
            }
        }
#if NBPFILTER > 0
        if (ifp->if_bpf) {
            bpf_mtap(ifp->if_bpf, m);
        }
#endif
        ifp->if_input(ifp, m);
    }
}

/* ----------------------------------------------------------------- transmit */

void cgem_tx_free(Cgem *cgem)
{
    unsigned i;

    for (i = 0; i < CGEM_NUM_TX; i++) {
        if (cgem->tx_mb[i] != NULL) {
            m_free(cgem->tx_mb[i]);
            cgem->tx_mb[i] = NULL;
        }
        cgem->tx_last[i] = 0;
    }
}

/*
 * Free the frames the MAC has sent. When a frame is done the MAC sets USED
 * in the frame's first descriptor only, so walk frame by frame and mark the
 * remaining descriptors as owned by software ourselves.
 */
void cgem_tx_reap(Cgem *cgem)
{
    struct ifnet *ifp = &cgem->sc_ec.ec_if;
    unsigned tail = cgem->tx_tail;

    while (tail != cgem->tx_head) {
        uint32_t * const first = cgem_desc(cgem, cgem->txd, tail);
        unsigned last;

        if ((first[1] & TXD_USED) == 0) {
            break;
        }
        if (first[1] & TXD_ERR_MASK) {
            ifp->if_oerrors++;
            cgem->stats.un.estats.internal_tx_errors++;
        }
        do {
            uint32_t * const d = cgem_desc(cgem, cgem->txd, tail);
            d[1] = TXD_USED | ((tail == CGEM_NUM_TX - 1) ? TXD_WRAP : 0);
            if (cgem->tx_mb[tail] != NULL) {
                m_free(cgem->tx_mb[tail]);
                cgem->tx_mb[tail] = NULL;
            }
            last = cgem->tx_last[tail];
            cgem->tx_last[tail] = 0;
            tail = (tail + 1) % CGEM_NUM_TX;
        } while (!last && (tail != cgem->tx_head));
        cgem->tx_tail = tail;
    }
}

static struct mbuf *cgem_defrag(struct mbuf *m)
{
    struct mbuf *m2;

    MGET(m2, M_DONTWAIT, MT_DATA);
    if (m2 == NULL) {
        return NULL;
    }
    M_COPY_PKTHDR(m2, m);
    MCLGET(m2, M_DONTWAIT);
    if ((m2->m_flags & M_EXT) == 0) {
        m_freem(m2);
        return NULL;
    }
    if ((size_t) m->m_pkthdr.len > m2->m_ext.ext_size) {
        m_freem(m2);
        return NULL;
    }
    m_copydata(m, 0, m->m_pkthdr.len, mtod(m2, caddr_t));
    m2->m_pkthdr.len = m2->m_len = m->m_pkthdr.len;
    return m2;
}

static unsigned cgem_tx_space(Cgem *cgem)
{
    /* one slot stays empty so that head == tail always means "ring empty" */
    return (CGEM_NUM_TX - 1) - ((cgem->tx_head + CGEM_NUM_TX - cgem->tx_tail) % CGEM_NUM_TX);
}

/* Queue one frame of 'parts' non-empty mbufs; the caller checked there is room */
static void cgem_tx(Cgem *cgem, struct mbuf *m, unsigned parts)
{
    struct ifnet *ifp = &cgem->sc_ec.ec_if;
    const unsigned first = cgem->tx_head;
    uint8_t *dptr = mtod(m, uint8_t *);
    uint32_t first_ctrl = 0;
    unsigned slot = first, len = 0, n = 0;
    struct mbuf *m2;

    if (dptr[0] & 1) {
        if (IS_BROADCAST(dptr)) {
            cgem->stats.txed_broadcast++;
        } else {
            cgem->stats.txed_multicast++;
        }
    }
#if NBPFILTER > 0
    if (ifp->if_bpf) {
        bpf_mtap(ifp->if_bpf, m);
    }
#endif

    for (m2 = m; m2 != NULL;) {
        uint32_t * const d = cgem_desc(cgem, cgem->txd, slot);
        uint32_t ctrl;
        off64_t phys;

        if (m2->m_len == 0) {
            m2 = m_free(m2);
            continue;
        }
        phys = mbuf_phys(m2);
        CACHE_FLUSH(&cgem->cachectl, m2->m_data, phys, m2->m_len);
        len += m2->m_len;
        n++;

        cgem->tx_mb[slot] = m2;
        cgem->tx_last[slot] = (n == parts);
        ctrl = ((uint32_t)m2->m_len & TXD_LEN_MASK) |
               ((slot == CGEM_NUM_TX - 1) ? TXD_WRAP : 0) |
               ((n == parts) ? TXD_LAST : 0);
        cgem_desc_set_addr(cgem, d, (uint64_t)phys + cgem->bmstr, 0);
        if (slot == first) {
            /* the first descriptor is released last, once the whole frame is described */
            first_ctrl = ctrl;
        } else {
            d[1] = ctrl;
        }
        slot = (slot + 1) % CGEM_NUM_TX;
        m2 = m2->m_next;
    }

    cgem_desc(cgem, cgem->txd, first)[1] = first_ctrl;     /* USED clear: the MAC may send it */
    cgem->tx_head = slot;
    cgem_wr(cgem, CGEM_NCR, cgem_rd(cgem, CGEM_NCR) | NCR_TSTART);

    cgem->stats.octets_txed_ok += len;
    cgem->stats.txed_ok++;
    ifp->if_opackets++;
}

void cgem_start(struct ifnet *ifp)
{
    struct nw_work_thread *wtp = WTP;
    Cgem *cgem = ifp->if_softc;
    struct mbuf *m, *m2;

    if (!(ifp->if_flags_tx & IFF_RUNNING) || (cgem->cfg.flags & NIC_FLAG_LINK_DOWN)) {
        NW_SIGUNLOCK_P(&ifp->if_snd_ex, cgem->iopkt, wtp);
        return;
    }

    ifp->if_flags_tx |= IFF_OACTIVE;
    for (;;) {
        unsigned parts = 0;

        IFQ_POLL(&ifp->if_snd, m);
        if (m == NULL) {
            break;
        }
        for (m2 = m; m2; m2 = m2->m_next) {
            if (m2->m_len) {
                parts++;
            }
        }

        if (parts > cgem_tx_space(cgem)) {
            /* ring full: leave the frame queued, the transmit interrupt restarts us */
            if (cgem_tx_space(cgem) == 0) {
                NW_SIGUNLOCK_P(&ifp->if_snd_ex, cgem->iopkt, wtp);
                return;     /* IFF_OACTIVE stays set */
            }
        }
        IFQ_DEQUEUE(&ifp->if_snd, m);

        /* A long chain, or one that does not fit what is left: copy it into one cluster */
        if ((parts > 8) || (parts > cgem_tx_space(cgem))) {
            m2 = cgem_defrag(m);
            m_freem(m);
            if (m2 == NULL) {
                cgem->stats.tx_failed_allocs++;
                ifp->if_oerrors++;
                continue;
            }
            m = m2;
            parts = 1;
        }
        if (parts == 0) {
            m_freem(m);
            continue;
        }
        cgem_tx(cgem, m, parts);
    }
    ifp->if_flags_tx &= ~IFF_OACTIVE;
    NW_SIGUNLOCK_P(&ifp->if_snd_ex, cgem->iopkt, wtp);
}

/* ---------------------------------------------------------------- interrupt */

int cgem_process_interrupt(void *arg, struct nw_work_thread *wtp)
{
    Cgem *cgem = arg;
    struct ifnet *ifp = &cgem->sc_ec.ec_if;
    const uint32_t status = cgem->isr_status;

    atomic_clr(&cgem->isr_status, status);

    if (status & INT_HRESP) {
        CGEM_ERROR("DMA bus error (HRESP): check the bmstr= option");
    }

    /* always look at both rings: status bits can be merged or lost, the rings do not lie */
    cgem_wr(cgem, CGEM_RSR, cgem_rd(cgem, CGEM_RSR));
    cgem_rx_process(cgem, wtp);

    cgem_wr(cgem, CGEM_TSR, cgem_rd(cgem, CGEM_TSR));
    cgem_tx_reap(cgem);

    /* room in the transmit ring again: restart a stalled queue */
    if ((ifp->if_flags_tx & IFF_OACTIVE) || !IFQ_IS_EMPTY(&ifp->if_snd)) {
        NW_SIGLOCK_P(&ifp->if_snd_ex, cgem->iopkt, wtp);
        if (ifp->if_flags_tx & IFF_RUNNING) {
            ifp->if_flags_tx &= ~IFF_OACTIVE;
            cgem_start(ifp);        /* releases the lock */
        } else {
            NW_SIGUNLOCK_P(&ifp->if_snd_ex, cgem->iopkt, wtp);
        }
    }
    return 1;
}
