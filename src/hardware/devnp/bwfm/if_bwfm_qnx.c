/*
 * Copyright (c) 2010-2016 Broadcom Corporation
 * Copyright (c) 2016,2017 Patrick Wildt <patrick@blueri.se>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/*
 * SDIO bus layer of the bwfm driver for QNX io-pkt on the Raspberry Pi 5.
 *
 * The bus functions follow NetBSD's sys/dev/sdmmc/if_bwfm_sdio.c. What is
 * different here:
 *
 * - The SDIO host is sdhc.c (the BCM2712 "sdio2" controller, commands polled,
 *   data by ADMA2) instead of the sdmmc framework.
 * - There are no threads, mutexes or condition variables: everything runs in
 *   io-pkt's stack context. The chip is polled from a callout
 *   (bwfm_qnx_service()), and a control request waits for its answer by
 *   polling the bus itself (bwfm_sdio_rxctl()).
 * - Received frames are not handed to the stack from inside the bus code but
 *   queued (sc_rxq) and delivered by bwfm_qnx_service(), so that the stack is
 *   never entered while a control request is waiting.
 *
 * The chip must come fresh out of reset (WL_ON low, then high) and its pins
 * must be on their SD2 function before the driver is loaded: one aborted
 * transfer leaves data queued in the chip, and every later register read
 * then returns the answer to the read before it.
 */

#include "bwfm_qnx.h"
#include "bwfmreg.h"
#include "bwfmvar.h"
#include "if_bwfm_sdio.h"
#include "sdhc.h"

#include <nw_dl.h>

#define DEVNAME(sc)	device_xname((sc)->sc_sc.sc_dev)

#define BWFM_SDIO_CLOCK_HZ	25000000U
#define BWFM_POLL_MS		3	/* callout period while the chip is idle */
#define BWFM_CTL_TIMEOUT_MS	5000	/* as NetBSD */
#define BWFM_CTL_RESEND_MS	400	/* a request without answer is sent again */

#define TXCOUNT_MAX		64
#define TXCOUNT_BURST		32

enum bwfm_sdio_clkstate {
	CLK_NONE,
	CLK_SDONLY,
	CLK_PENDING,
	CLK_AVAIL
};

struct bwfm_sdio_softc {
	struct bwfm_softc	  sc_sc;	/* first: bwfm.c casts */

	uint32_t		  sc_bar0;
	enum bwfm_sdio_clkstate	  sc_clkstate;
	bool			  sc_alp_only;
	bool			  sc_sr_enabled;
	struct bwfm_core	 *sc_cc;

	uint8_t			 *sc_bounce_buf;
	size_t			  sc_bounce_size;

	uint8_t			  sc_tx_seq;
	uint8_t			  sc_tx_max_seq;
	uint8_t			  sc_rx_seq;
	bool			  sc_rxskip;

	/* m_nextpkt lists */
	struct mbuf		 *sc_txq_head, *sc_txq_tail;	/* data frames to send */
	int			  sc_tx_count;
	struct mbuf		 *sc_rxq_head, *sc_rxq_tail;	/* received, for the stack */
	struct mbuf		 *sc_ctlq_head, *sc_ctlq_tail;	/* control answers */

	int			  sc_busy;	/* bwfm_qnx_service() is running */
	struct callout		  sc_poll_co;
	bool			  sc_poll_running;
	bool			  sc_bwfm_attached;
	int			  sc_verbose;
	unsigned long		  sc_bus_errors;

	/* for the message when a control request gets no answer */
	unsigned long		  sc_ctl_sent, sc_ctl_rcvd, sc_frames_rcvd, sc_data_sent;
	uint32_t		  sc_last_intstat;
	unsigned long		  sc_unsignalled, sc_ctl_resent;
	unsigned		  sc_dbg_tx, sc_dbg_rx;
	uint8_t			  sc_ctl_req[8192 + 64];	/* the request being answered */
	size_t			  sc_ctl_len;
	int			  sc_task_depth;
};

/* io-pkt's device comes first in what dev_attach() allocates */
struct bwfm_qnx_softc {
	struct device		  sc_dev;
	struct bwfm_sdio_softc	  sc;
};

static const struct bwfm_firmware_selector bwfm_sdio_fwtab[] = {
	BWFM_FW_ENTRY(BRCM_CC_4345_CHIP_ID,
		      BWFM_FWSEL_REV_EQ(9), "brcmfmac43456-sdio"),
	BWFM_FW_ENTRY(BRCM_CC_4345_CHIP_ID,
		      BWFM_FWSEL_ALLREVS, "brcmfmac43455-sdio"),
	BWFM_FW_ENTRY_END
};

static void	bwfm_qnx_service(struct bwfm_sdio_softc *);
static void	bwfm_sdio_task1(struct bwfm_sdio_softc *);
static void	bwfm_sdio_rx_frames(struct bwfm_sdio_softc *);
static void	bwfm_sdio_tx_frames(struct bwfm_sdio_softc *);

/* ---- mbuf lists ---- */

static void
bwfm_list_put(struct mbuf **head, struct mbuf **tail, struct mbuf *m)
{
	m->m_nextpkt = NULL;
	if (*head == NULL)
		*head = m;
	else
		(*tail)->m_nextpkt = m;
	*tail = m;
}

static struct mbuf *
bwfm_list_get(struct mbuf **head, struct mbuf **tail)
{
	struct mbuf *m = *head;

	if (m != NULL) {
		*head = m->m_nextpkt;
		if (*head == NULL)
			*tail = NULL;
		m->m_nextpkt = NULL;
	}
	return m;
}

static void
bwfm_list_purge(struct mbuf **head, struct mbuf **tail)
{
	struct mbuf *m;

	while ((m = bwfm_list_get(head, tail)) != NULL)
		m_freem(m);
}

static struct mbuf *
bwfm_sdio_newbuf(void)
{
	struct mbuf *m;

	MGETHDR(m, M_DONTWAIT, MT_DATA);
	if (m == NULL)
		return NULL;

	MCLGET(m, M_DONTWAIT);
	if (!(m->m_flags & M_EXT)) {
		m_freem(m);
		return NULL;
	}

	m->m_len = m->m_pkthdr.len = MCLBYTES;
	return m;
}

/* A list of single mbufs chained by m_next, as NetBSD's glom code uses it */
static struct mbuf *
bwfm_qget(struct mbuf **q)
{
	struct mbuf *m = NULL;

	if (*q != NULL) {
		m = *q;
		*q = m->m_next;
		m->m_next = NULL;
	}

	return m;
}

static void
bwfm_qput(struct mbuf **q, struct mbuf *m)
{
	if (*q == NULL)
		*q = m;
	else
		m_cat(*q, m);
}

/* ---- register and memory access ---- */

static void
bwfm_sdio_bus_error(struct bwfm_sdio_softc *sc, const char *what, uint32_t addr)
{
	if (sc->sc_bus_errors++ < 20)
		printf("%s: SDIO %s at %05x failed\n", DEVNAME(sc), what, addr);
}

static void
bwfm_sdio_backplane(struct bwfm_sdio_softc *sc, uint32_t addr)
{
	uint32_t bar0 = addr & ~BWFM_SDIO_SB_OFT_ADDR_MASK;

	if (sc->sc_bar0 == bar0)
		return;

	(void)sdio_write_1(1, BWFM_SDIO_FUNC1_SBADDRLOW, (bar0 >>  8) & 0xff);
	(void)sdio_write_1(1, BWFM_SDIO_FUNC1_SBADDRMID, (bar0 >> 16) & 0xff);
	(void)sdio_write_1(1, BWFM_SDIO_FUNC1_SBADDRHIGH, (bar0 >> 24) & 0xff);
	sc->sc_bar0 = bar0;
}

/*
 * 0x00 ~ 0x7FF: function 0 CCCR and FBR
 * the rest: function 1 (miscellaneous registers and the backplane window)
 */
static uint8_t
bwfm_sdio_read_1(struct bwfm_sdio_softc *sc, uint32_t addr)
{
	uint8_t rv = 0;

	if (sdio_read_1(((addr & ~0x7ffU) == 0) ? 0 : 1, addr, &rv) != 0)
		bwfm_sdio_bus_error(sc, "read_1", addr);
	return rv;
}

static void
bwfm_sdio_write_1(struct bwfm_sdio_softc *sc, uint32_t addr, uint8_t data)
{
	if (sdio_write_1(((addr & ~0x7ffU) == 0) ? 0 : 1, addr, data) != 0)
		bwfm_sdio_bus_error(sc, "write_1", addr);
}

static uint32_t
bwfm_sdio_read_4(struct bwfm_sdio_softc *sc, uint32_t addr)
{
	uint32_t rv = 0;

	bwfm_sdio_backplane(sc, addr);

	addr &= BWFM_SDIO_SB_OFT_ADDR_MASK;
	addr |= BWFM_SDIO_SB_ACCESS_2_4B_FLAG;

	if (sdio_read_ext(1, addr, &rv, 4, 1) != 0)
		bwfm_sdio_bus_error(sc, "read_4", addr);
	return le32toh(rv);
}

static void
bwfm_sdio_write_4(struct bwfm_sdio_softc *sc, uint32_t addr, uint32_t data)
{
	bwfm_sdio_backplane(sc, addr);

	addr &= BWFM_SDIO_SB_OFT_ADDR_MASK;
	addr |= BWFM_SDIO_SB_ACCESS_2_4B_FLAG;

	data = htole32(data);
	if (sdio_write_ext(1, addr, &data, 4, 1) != 0)
		bwfm_sdio_bus_error(sc, "write_4", addr);
}

static int
bwfm_sdio_ram_read_write(struct bwfm_sdio_softc *sc, uint32_t reg,
    char *data, size_t left, int write)
{
	uint32_t sbaddr, sdaddr, off;
	size_t size;
	int err;

	err = off = 0;
	while (left > 0) {
		sbaddr = reg + off;
		bwfm_sdio_backplane(sc, sbaddr);

		sdaddr = sbaddr & BWFM_SDIO_SB_OFT_ADDR_MASK;
		size = ulmin(left, (BWFM_SDIO_SB_OFT_ADDR_PAGE - sdaddr));
		sdaddr |= BWFM_SDIO_SB_ACCESS_2_4B_FLAG;

		if (write) {
			memcpy(sc->sc_bounce_buf, data + off, size);
			if (roundup(size, 4) != size)
				memset(sc->sc_bounce_buf + size, 0,
				    roundup(size, 4) - size);
			err = sdio_write_ext(1, sdaddr, sc->sc_bounce_buf,
			    roundup(size, 4), 1);
		} else {
			err = sdio_read_ext(1, sdaddr, sc->sc_bounce_buf,
			    roundup(size, 4), 1);
			memcpy(data + off, sc->sc_bounce_buf, size);
		}
		if (err)
			break;

		off += size;
		left -= size;
	}

	if (err)
		printf("%s: RAM %s at %08x failed\n", DEVNAME(sc),
		    write ? "write" : "read", reg + off);

	return err;
}

/* The frame channel: function 2. Written with an increasing address, read from a FIFO. */
static int
bwfm_sdio_frame_read_write(struct bwfm_sdio_softc *sc,
    char *data, size_t size, int write)
{
	uint32_t addr;
	int err;

	addr = sc->sc_cc->co_base;
	bwfm_sdio_backplane(sc, addr);

	addr &= BWFM_SDIO_SB_OFT_ADDR_MASK;
	addr |= BWFM_SDIO_SB_ACCESS_2_4B_FLAG;

	if (write)
		err = sdio_write_ext(2, addr, data, size, 1);
	else
		err = sdio_read_ext(2, addr, data, size, 0);

	if (err)
		bwfm_sdio_bus_error(sc, write ? "frame write" : "frame read", (uint32_t)size);
	return err;
}

static uint32_t
bwfm_sdio_dev_read(struct bwfm_sdio_softc *sc, uint32_t reg)
{
	struct bwfm_core *core;

	core = bwfm_chip_get_core(&sc->sc_sc, BWFM_AGENT_CORE_SDIO_DEV);
	return bwfm_sdio_read_4(sc, core->co_base + reg);
}

static void
bwfm_sdio_dev_write(struct bwfm_sdio_softc *sc, uint32_t reg, uint32_t val)
{
	struct bwfm_core *core;

	core = bwfm_chip_get_core(&sc->sc_sc, BWFM_AGENT_CORE_SDIO_DEV);
	bwfm_sdio_write_4(sc, core->co_base + reg, val);
}

/* ---- what bwfm.c's chip code needs from the bus ---- */

static uint32_t
bwfm_sdio_buscore_read(struct bwfm_softc *bwfm, uint32_t reg)
{
	return bwfm_sdio_read_4((void *)bwfm, reg);
}

static void
bwfm_sdio_buscore_write(struct bwfm_softc *bwfm, uint32_t reg, uint32_t val)
{
	bwfm_sdio_write_4((void *)bwfm, reg, val);
}

static int
bwfm_sdio_buscore_prepare(struct bwfm_softc *bwfm)
{
	struct bwfm_sdio_softc *sc = (void *)bwfm;
	uint8_t clkval, clkset, clkmask;
	int i;

	clkset = BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL_REQ |
	    BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HW_CLKREQ_OFF;
	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR, clkset);

	clkmask = BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL |
	    BWFM_SDIO_FUNC1_CHIPCLKCSR_HT_AVAIL;
	clkval = bwfm_sdio_read_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR);

	if ((clkval & ~clkmask) != clkset) {
		printf("%s: wrote 0x%02x read 0x%02x\n", DEVNAME(sc),
		    clkset, clkval);
		return 1;
	}

	for (i = 1000; i > 0; i--) {
		clkval = bwfm_sdio_read_1(sc,
		    BWFM_SDIO_FUNC1_CHIPCLKCSR);
		if (clkval & clkmask)
			break;
	}
	if (i == 0) {
		printf("%s: timeout on ALPAV wait, clkval 0x%02x\n",
		    DEVNAME(sc), clkval);
		return 1;
	}

	clkset = BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HW_CLKREQ_OFF |
	    BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_ALP;
	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR, clkset);
	/* NetBSD: 65 us. Longer here, so that the first backplane read is good. */
	delay(5000);

	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_SDIOPULLUP, 0);

	/* The chip ID register has to read the same, and not 0, twice */
	sc->sc_bar0 = 0xffffffff;
	for (i = 0; i < 50; i++) {
		uint32_t a = bwfm_sdio_read_4(sc, BWFM_CHIP_BASE + BWFM_CHIP_REG_CHIPID);
		uint32_t b = bwfm_sdio_read_4(sc, BWFM_CHIP_BASE + BWFM_CHIP_REG_CHIPID);
		if (a != 0 && a != 0xffffffff && a == b)
			return 0;
		delay(1000);
	}
	printf("%s: the chip's backplane does not answer\n", DEVNAME(sc));
	return 1;
}

static void
bwfm_sdio_buscore_activate(struct bwfm_softc *bwfm, uint32_t rstvec)
{
	struct bwfm_sdio_softc *sc = (void *)bwfm;
	struct bwfm_core *core;

	core = bwfm_chip_get_core(&sc->sc_sc, BWFM_AGENT_CORE_SDIO_DEV);
	bwfm_sdio_buscore_write(&sc->sc_sc,
	    core->co_base + BWFM_SDPCMD_INTSTATUS, 0xFFFFFFFF);

	if (rstvec)
		bwfm_sdio_ram_read_write(sc, 0, (char *)&rstvec,
		    sizeof(rstvec), 1);
}

static const struct bwfm_buscore_ops bwfm_sdio_buscore_ops = {
	.bc_read = bwfm_sdio_buscore_read,
	.bc_write = bwfm_sdio_buscore_write,
	.bc_prepare = bwfm_sdio_buscore_prepare,
	.bc_activate = bwfm_sdio_buscore_activate,
};

/* ---- clocks ---- */

static void
bwfm_sdio_htclk(struct bwfm_sdio_softc *sc, bool on)
{
	uint32_t clkctl, req;
	int i;

	if (sc->sc_sr_enabled) {
		sc->sc_clkstate = on ? CLK_AVAIL : CLK_SDONLY;
		return;
	}

	if (on) {
		if (sc->sc_alp_only)
			req = BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL_REQ;
		else
			req = BWFM_SDIO_FUNC1_CHIPCLKCSR_HT_AVAIL_REQ;
		bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR, req);

		clkctl = bwfm_sdio_read_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR);
		for (i = 0; i < 500; i++) {
			if (BWFM_SDIO_FUNC1_CHIPCLKCSR_CLKAV(clkctl,
			    sc->sc_alp_only))
				break;
			clkctl = bwfm_sdio_read_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR);
			delay(10000);
		}
		if (i >= 500) {
			printf("%s: %s clock avail timeout\n", DEVNAME(sc),
			    sc->sc_alp_only ? "ALP" : "HT");
			return;
		}

		sc->sc_clkstate = CLK_AVAIL;
	} else {
		sc->sc_clkstate = CLK_SDONLY;
		bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR, 0);
	}
}

static void
bwfm_sdio_clkctl(struct bwfm_sdio_softc *sc, enum bwfm_sdio_clkstate newstate)
{
	enum bwfm_sdio_clkstate oldstate;

	oldstate = sc->sc_clkstate;
	if (oldstate == newstate)
		return;

	switch (newstate) {
	case CLK_AVAIL:
		if (oldstate == CLK_NONE)
			sc->sc_clkstate = CLK_SDONLY; /* XXX */
		bwfm_sdio_htclk(sc, true);
		break;
	case CLK_SDONLY:
		if (oldstate == CLK_NONE)
			sc->sc_clkstate = newstate;
		else if (oldstate == CLK_AVAIL)
			bwfm_sdio_htclk(sc, false);
		break;
	case CLK_NONE:
		if (oldstate == CLK_AVAIL)
			bwfm_sdio_htclk(sc, false);
		sc->sc_clkstate = newstate;
		break;
	default:
		break;
	}
}

/* ---- firmware ---- */

static int
bwfm_nvram_convert(u_char *buf, size_t len, size_t *newlenp)
{
	u_char *src, *dst, *end = buf + len;
	bool skip = false;
	size_t count = 0, pad;
	uint32_t token;

	for (src = buf, dst = buf; src != end; ++src) {
		if (*src == '\n') {
			if (count > 0)
				*dst++ = '\0';
			count = 0;
			skip = false;
			continue;
		}
		if (skip)
			continue;
		if (*src == '#' && count == 0) {
			skip = true;
			continue;
		}
		if (*src == '\r' || *src == ' ')
			continue;
		*dst++ = *src;
		++count;
	}

	count = dst - buf;
	pad = roundup(count + 1, 4) - count;

	if (count + pad + sizeof(token) > len)
		return 1;

	memset(dst, 0, pad);
	count += pad;
	dst += pad;

	token = (count / 4) & 0xffff;
	token |= ~token << 16;
	token = htole32(token);

	memcpy(dst, &token, sizeof(token));
	count += sizeof(token);

	*newlenp = count;

	return 0;
}

static int
bwfm_sdio_load_microcode(struct bwfm_sdio_softc *sc, u_char *ucode, size_t size,
    u_char *nvram, size_t nvlen)
{
	struct bwfm_softc *bwfm = &sc->sc_sc;
	char *verify = NULL;
	int err;

	bwfm_sdio_clkctl(sc, CLK_AVAIL);

	/* Upload firmware */
	err = bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase,
	    (char *)ucode, size, 1);
	if (err)
		goto out;

	/* Verify firmware */
	verify = kmem_zalloc(size, KM_SLEEP);
	if (verify == NULL) {
		err = ENOMEM;
		goto out;
	}
	err = bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase,
	    verify, size, 0);
	if (err || memcmp(verify, ucode, size)) {
		printf("%s: firmware verification failed\n",
		    DEVNAME(sc));
		kmem_free(verify, size);
		err = EIO;
		goto out;
	}
	kmem_free(verify, size);

	/* Upload nvram */
	err = bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase +
	    bwfm->sc_chip.ch_ramsize - nvlen, (char *)nvram, nvlen, 1);
	if (err)
		goto out;

	/* Verify nvram */
	verify = kmem_zalloc(nvlen, KM_SLEEP);
	if (verify == NULL) {
		err = ENOMEM;
		goto out;
	}
	err = bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase +
	    bwfm->sc_chip.ch_ramsize - nvlen, verify, nvlen, 0);
	if (err || memcmp(verify, nvram, nvlen)) {
		printf("%s: nvram verification failed\n",
		    DEVNAME(sc));
		kmem_free(verify, nvlen);
		err = EIO;
		goto out;
	}
	kmem_free(verify, nvlen);

	/* Load reset vector from firmware and kickstart core. */
	bwfm_chip_set_active(bwfm, *(uint32_t *)ucode);

out:
	bwfm_sdio_clkctl(sc, CLK_SDONLY);
	return err;
}

/* ---- sending ---- */

static int
bwfm_sdio_tx_ok(struct bwfm_sdio_softc *sc)
{
	uint8_t space;

	space = sc->sc_tx_max_seq - sc->sc_tx_seq;
	return space != 0 && (space & 0x80) == 0;
}

/* Header, payload and padding of one frame in the bounce buffer; its length on the bus */
static size_t
bwfm_sdio_frame_header(struct bwfm_sdio_softc *sc, size_t paylen, uint8_t chan)
{
	struct bwfm_sdio_hwhdr *hwhdr;
	struct bwfm_sdio_swhdr *swhdr;
	size_t len, roundto, nlen;

	len = sizeof(*hwhdr) + sizeof(*swhdr) + paylen;

	/* Zero-pad to either block-size or 4-byte alignment. */
	if (len > 512 && (len % 512) != 0)
		roundto = 512;
	else
		roundto = 4;
	nlen = roundup(len, roundto);
	if (nlen > sc->sc_bounce_size)
		return 0;

	hwhdr = (void *)sc->sc_bounce_buf;
	hwhdr->frmlen = htole16(len);
	hwhdr->cksum = htole16(~len);

	swhdr = (void *)&hwhdr[1];
	swhdr->seqnr = sc->sc_tx_seq;
	swhdr->chanflag = chan;
	swhdr->nextlen = 0;
	swhdr->dataoff = sizeof(*hwhdr) + sizeof(*swhdr);
	swhdr->flowctl = 0;
	swhdr->maxseqnr = 0;
	swhdr->res0 = 0;

	if (nlen != len)
		memset(sc->sc_bounce_buf + len, 0, nlen - len);
	return nlen;
}

static int
bwfm_sdio_tx_dataframe(struct bwfm_sdio_softc *sc, struct mbuf *m)
{
	struct bwfm_proto_bcdc_hdr *bcdc;
	const size_t hdrlen = sizeof(struct bwfm_sdio_hwhdr) + sizeof(struct bwfm_sdio_swhdr);
	size_t nlen;
	int err;

	nlen = bwfm_sdio_frame_header(sc, sizeof(*bcdc) + m->m_pkthdr.len,
	    BWFM_SDIO_SWHDR_CHANNEL_DATA);
	if (nlen == 0)
		return EMSGSIZE;

	bcdc = (void *)(sc->sc_bounce_buf + hdrlen);
	bcdc->data_offset = 0;
	bcdc->priority = WME_AC_BE;
	bcdc->flags = BWFM_BCDC_FLAG_VER(BWFM_BCDC_FLAG_PROTO_VER);
	bcdc->flags2 = 0;
	m_copydata(m, 0, m->m_pkthdr.len, (caddr_t)&bcdc[1]);

	err = bwfm_sdio_frame_read_write(sc, (char *)sc->sc_bounce_buf, nlen, 1);
	if (sc->sc_verbose && sc->sc_dbg_tx++ < 8) {
		uint8_t *p = (uint8_t *)&bcdc[1];
		printf("%s: tx data %d bytes (bus %zu), to %02x:%02x:%02x:%02x:%02x:%02x type %02x%02x, "
		    "seq %u max %u, err %d\n", DEVNAME(sc), m->m_pkthdr.len, nlen,
		    p[0], p[1], p[2], p[3], p[4], p[5], p[12], p[13],
		    sc->sc_tx_seq, sc->sc_tx_max_seq, err);
	}
	if (err == 0)
		sc->sc_tx_seq++;
	return err;
}

static void
bwfm_sdio_tx_frames(struct bwfm_sdio_softc *sc)
{
	struct ifnet *ifp = sc->sc_sc.sc_ic.ic_ifp;
	struct mbuf *m;
	uint8_t space;
	bool sent = false;

	if (!bwfm_sdio_tx_ok(sc))
		space = 1;
	else
		space = sc->sc_tx_max_seq - sc->sc_tx_seq;
	space = uimin(space, TXCOUNT_BURST);

	while (space-- > 0) {
		m = bwfm_list_get(&sc->sc_txq_head, &sc->sc_txq_tail);
		if (m == NULL)
			break;

		if (bwfm_sdio_tx_dataframe(sc, m) == 0) {
			if_statinc(ifp, if_opackets);
			sc->sc_data_sent++;
		}
		else
			if_statinc(ifp, if_oerrors);
		sc->sc_tx_count--;
		sent = true;
		m_freem(m);
	}

	/* Tell the stack to produce more: bwfm_start() set IFF_OACTIVE when we were full */
	if (sent && ifp != NULL && (ifp->if_flags_tx & IFF_OACTIVE) &&
	    sc->sc_tx_count < TXCOUNT_MAX / 2) {
		struct nw_work_thread *wtp = WTP;

		NW_SIGLOCK_P(&ifp->if_snd_ex, iopkt_selfp, wtp);
		ifp->if_flags_tx &= ~IFF_OACTIVE;
		if (IFQ_IS_EMPTY(&ifp->if_snd))
			NW_SIGUNLOCK_P(&ifp->if_snd_ex, iopkt_selfp, wtp);
		else
			(*ifp->if_start)(ifp);		/* releases the lock */
	}
}

/* ---- receiving ---- */

/* A data or event frame in an mbuf, BCDC header still in front: strip it and queue */
static void
bwfm_sdio_rx_queue(struct bwfm_sdio_softc *sc, struct mbuf *m)
{
	struct bwfm_proto_bcdc_hdr *bcdc;
	size_t hoff;

	bcdc = mtod(m, struct bwfm_proto_bcdc_hdr *);
	hoff = sizeof(*bcdc) + ((size_t)bcdc->data_offset << 2);
	if (m->m_len < hoff) {
		printf("%s: short bcdc packet %d < %zu\n",
		    DEVNAME(sc), m->m_len, hoff);
		m_freem(m);
		return;
	}
	m_adj(m, hoff);
	/* don't pass empty packet to stack */
	if (m->m_len == 0) {
		m_freem(m);
		return;
	}
	if (sc->sc_verbose && m->m_len >= 14) {
		uint8_t *p = mtod(m, uint8_t *);
		if (!(p[12] == 0x88 && p[13] == 0x6c) && sc->sc_dbg_rx++ < 8)
		{
			printf("%s: rx data %d bytes from %02x:%02x:%02x:%02x:%02x:%02x type %02x%02x\n",
			    DEVNAME(sc), m->m_len, p[6], p[7], p[8], p[9], p[10], p[11], p[12], p[13]);
			if (sc->sc_verbose > 1 && m->m_len >= 48)
				printf("%s:   %02x%02x%02x%02x%02x%02x %02x%02x%02x%02x%02x%02x %02x%02x | "
				    "%02x%02x %02x%02x %02x%02x %02x%02x %02x %02x %02x%02x "
				    "%02x%02x%02x%02x %02x%02x%02x%02x | %02x%02x %02x%02x %02x%02x %02x%02x\n",
				    DEVNAME(sc), p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9],
				    p[10], p[11], p[12], p[13], p[14], p[15], p[16], p[17], p[18], p[19],
				    p[20], p[21], p[22], p[23], p[24], p[25], p[26], p[27], p[28], p[29],
				    p[30], p[31], p[32], p[33], p[34], p[35], p[36], p[37], p[38], p[39],
				    p[40], p[41]);
		}
	}
	bwfm_list_put(&sc->sc_rxq_head, &sc->sc_rxq_tail, m);
}

static void
bwfm_sdio_rx_glom(struct bwfm_sdio_softc *sc, uint16_t *sublen, int nsub,
    uint16_t *nextlen)
{
	struct bwfm_sdio_hwhdr hwhdr;
	struct bwfm_sdio_swhdr swhdr;
	struct mbuf *m, *m0;
	size_t flen, off, slen;
	int i;
	const size_t hdrlen = sizeof(hwhdr) + sizeof(swhdr);

	if (nsub == 0) {
		printf("%s: rx_glom nsub == 0\n", DEVNAME(sc));
		return;
	}

	m0 = NULL;
	for (i = 0; i < nsub; i++) {
		m = bwfm_sdio_newbuf();
		if (m == NULL) {
			printf("%s: rx_glom no buffer\n", DEVNAME(sc));
			m_freem(m0);
			return;
		}
		slen = le16toh(sublen[i]);
		if (roundup(slen, 4) > m->m_len) {
			m_freem(m);
			m_freem(m0);
			printf("%s: glom subframe larger than mbuf\n", DEVNAME(sc));
			return;
		}
		/* through the bounce buffer: the SDIO host wants its own (DMA) memory */
		if (bwfm_sdio_frame_read_write(sc, (char *)sc->sc_bounce_buf,
		    roundup(slen, 4), 0)) {
			m_freem(m);
			m_freem(m0);
			printf("%s: glom frame I/O error\n", DEVNAME(sc));
			return;
		}
		memcpy(mtod(m, char *), sc->sc_bounce_buf, slen);
		m->m_len = m->m_pkthdr.len = slen;
		bwfm_qput(&m0, m);
	}

	if (m0->m_len >= hdrlen) {
		m_copydata(m0, 0, sizeof(hwhdr), (caddr_t)&hwhdr);
		m_copydata(m0, sizeof(hwhdr), sizeof(swhdr), (caddr_t)&swhdr);

		/* TODO: Verify actual superframe header */

		/* remove superframe header */
		if (m0->m_len >= swhdr.dataoff)
			m_adj(m0, swhdr.dataoff);
	}

	*nextlen = 0;
	while ((m = bwfm_qget(&m0)) != NULL) {
		if (m->m_len < hdrlen) {
			printf("%s: tiny glom subframe %d < %zu\n", DEVNAME(sc),
			    m->m_len, hdrlen);
			goto drop;
		}

		m_copydata(m, 0, sizeof(hwhdr), (caddr_t)&hwhdr);
		m_copydata(m, sizeof(hwhdr), sizeof(swhdr), (caddr_t)&swhdr);

		hwhdr.frmlen = le16toh(hwhdr.frmlen);
		hwhdr.cksum = le16toh(hwhdr.cksum);

		if (hwhdr.frmlen == 0 && hwhdr.cksum == 0)
			goto drop;

		if ((hwhdr.frmlen ^ hwhdr.cksum) != 0xffff) {
			printf("%s: glom checksum error\n", DEVNAME(sc));
			goto drop;
		}

		if (hwhdr.frmlen < hdrlen) {
			printf("%s: glom length error\n", DEVNAME(sc));
			goto drop;
		}

		flen = hwhdr.frmlen - hdrlen;
		if (flen == 0)
			goto drop;

		if (hwhdr.frmlen > m->m_len) {
			printf("%s: short glom subframe %d < %u\n",
			    DEVNAME(sc), m->m_len, hwhdr.frmlen);
			goto drop;
		}

		if (swhdr.dataoff < hdrlen) {
			printf("%s: data offset %u in header\n",
			    DEVNAME(sc), swhdr.dataoff);
			goto drop;
		}

		off = swhdr.dataoff - hdrlen;
		if (off > flen) {
			printf("%s: offset %zu beyond end %zu\n",
			    DEVNAME(sc), off, flen);
			goto drop;
		}

		m_adj(m, (int)hwhdr.frmlen - m->m_len);
		*nextlen = (uint16_t)swhdr.nextlen << 4;

		switch (swhdr.chanflag & BWFM_SDIO_SWHDR_CHANNEL_MASK) {
		case BWFM_SDIO_SWHDR_CHANNEL_EVENT:
		case BWFM_SDIO_SWHDR_CHANNEL_DATA:
			m_adj(m, swhdr.dataoff);
			m->m_pkthdr.len = m->m_len;
			bwfm_sdio_rx_queue(sc, m);
			break;
		default:
			printf("%s: channel %u not allowed in glom\n",
			    DEVNAME(sc), swhdr.chanflag & BWFM_SDIO_SWHDR_CHANNEL_MASK);
			goto drop;
		}

		continue;
drop:
		m_free(m);
		break;
	}
	m_freem(m0);
}

static void
bwfm_sdio_rx_frames(struct bwfm_sdio_softc *sc)
{
	struct bwfm_sdio_hwhdr *hwhdr;
	struct bwfm_sdio_swhdr *swhdr;
	uint16_t *sublen, nextlen = 0;
	struct mbuf *m;
	size_t flen, off;
	char *data;
	int nsub;
	size_t subsize, len;
	const size_t hdrlen = sizeof(*hwhdr) + sizeof(*swhdr);
	int budget = 64;	/* frames per call, so that sending gets its turn */

	hwhdr = (struct bwfm_sdio_hwhdr *)sc->sc_bounce_buf;
	swhdr = (struct bwfm_sdio_swhdr *)&hwhdr[1];
	data = (char *)&swhdr[1];

	while (budget-- > 0) {
		/* If we know the next size, just read ahead. */
		if (nextlen) {
			len = nextlen;
			nextlen = 0;
		} else {
			len = hdrlen;
		}
		if (len > sc->sc_bounce_size)
			break;

		if (bwfm_sdio_frame_read_write(sc, (char *)sc->sc_bounce_buf,
		    len, 0))
			break;

		hwhdr->frmlen = le16toh(hwhdr->frmlen);
		hwhdr->cksum = le16toh(hwhdr->cksum);

		if (hwhdr->frmlen == 0 && hwhdr->cksum == 0)
			break;		/* nothing more */

		if ((hwhdr->frmlen ^ hwhdr->cksum) != 0xffff) {
			printf("%s: checksum error\n", DEVNAME(sc));
			break;
		}

		if (hwhdr->frmlen < hdrlen) {
			printf("%s: length error\n", DEVNAME(sc));
			break;
		}

		if (len > hdrlen && hwhdr->frmlen > len) {
			printf("%s: length error (%u > %zu)\n",
			    DEVNAME(sc), hwhdr->frmlen, len);
			break;
		}

		sc->sc_rx_seq = swhdr->seqnr + 1;
		sc->sc_tx_max_seq = swhdr->maxseqnr;
		sc->sc_frames_rcvd++;
		if ((uint8_t)(sc->sc_tx_max_seq - sc->sc_tx_seq) > TXCOUNT_MAX)
			sc->sc_tx_max_seq = (uint8_t)(sc->sc_tx_seq + 2);

		flen = hwhdr->frmlen - hdrlen;
		if (flen == 0) {
			nextlen = (uint16_t)swhdr->nextlen << 4;
			continue;
		}

		if (len <= hdrlen) {
			if (roundup(flen, 4) > sc->sc_bounce_size - hdrlen)
				break;
			if (bwfm_sdio_frame_read_write(sc, data,
			    roundup(flen, 4), 0))
				break;
		}

		if (swhdr->dataoff < hdrlen) {
			printf("%s: data offset %u in header\n",
			    DEVNAME(sc), swhdr->dataoff);
			break;
		}

		off = swhdr->dataoff - hdrlen;
		if (off > flen) {
			printf("%s: offset %zu beyond end %zu\n",
			    DEVNAME(sc), off, flen);
			break;
		}

		switch (swhdr->chanflag & BWFM_SDIO_SWHDR_CHANNEL_MASK) {
		case BWFM_SDIO_SWHDR_CHANNEL_CONTROL:
		case BWFM_SDIO_SWHDR_CHANNEL_EVENT:
		case BWFM_SDIO_SWHDR_CHANNEL_DATA:
			nextlen = (uint16_t)swhdr->nextlen << 4;
			m = bwfm_sdio_newbuf();
			if (m == NULL) {
				printf("%s: no receive buffer\n", DEVNAME(sc));
				break;
			}
			if (flen - off > m->m_len) {
				printf("%s: frame bigger than anticipated (%zu)\n",
				    DEVNAME(sc), flen - off);
				m_freem(m);
				break;
			}
			m->m_len = m->m_pkthdr.len = flen - off;
			memcpy(mtod(m, char *), data + off, flen - off);
			if ((swhdr->chanflag & BWFM_SDIO_SWHDR_CHANNEL_MASK) ==
			    BWFM_SDIO_SWHDR_CHANNEL_CONTROL) {
				bwfm_list_put(&sc->sc_ctlq_head, &sc->sc_ctlq_tail, m);
				sc->sc_ctl_rcvd++;
			} else
				bwfm_sdio_rx_queue(sc, m);
			break;
		case BWFM_SDIO_SWHDR_CHANNEL_GLOM:
			if ((flen % sizeof(uint16_t)) != 0) {
				printf("%s: odd length (%zu) glom table\n",
				    DEVNAME(sc), flen);
				break;
			}
			nsub = flen / sizeof(uint16_t);
			subsize = nsub * sizeof(uint16_t);
			sublen = NULL;
			nextlen = 0;
			if (subsize > 0)
				sublen = kmem_zalloc(subsize, KM_NOSLEEP);
			if (sublen != NULL) {
				memcpy(sublen, data, subsize);
				bwfm_sdio_rx_glom(sc, sublen, nsub, &nextlen);
				kmem_free(sublen, subsize);
				sc->sc_rx_seq += nsub;
			}
			break;
		default:
			printf("%s: unknown channel\n", DEVNAME(sc));
			break;
		}
	}
}

/* One look at the chip: what it has for us, and what we have for it */
static void
bwfm_sdio_task1(struct bwfm_sdio_softc *sc)
{
	uint32_t intstat, hostint;
	bool dosend;

	dosend = sc->sc_clkstate == CLK_AVAIL;

	sc->sc_task_depth++;
	intstat = bwfm_sdio_dev_read(sc, BWFM_SDPCMD_INTSTATUS);
	if (intstat) {
		bwfm_sdio_dev_write(sc, BWFM_SDPCMD_INTSTATUS, intstat);
		sc->sc_last_intstat = intstat;
	}

	if (intstat & SDPCMD_INTSTATUS_HMB_HOST_INT) {
		hostint = bwfm_sdio_dev_read(sc, SDPCMD_TOHOSTMAILBOXDATA);
		bwfm_sdio_dev_write(sc, SDPCMD_TOSBMAILBOX,
		    SDPCMD_TOSBMAILBOX_INT_ACK);
		if (hostint & SDPCMD_TOHOSTMAILBOXDATA_FWHALT)
			printf("%s: firmware halted\n", DEVNAME(sc));
		if (hostint & SDPCMD_TOHOSTMAILBOXDATA_NAKHANDLED)
			sc->sc_rxskip = false;
	}

	if ((intstat & SDPCMD_INTSTATUS_HMB_FRAME_IND) && !sc->sc_rxskip)
		bwfm_sdio_rx_frames(sc);

	if (intstat & SDPCMD_INTSTATUS_HMB_FC_STATE)
		dosend = false;

	if ((intstat & SDPCMD_INTSTATUS_HMB_FC_CHANGE) && dosend) {
		intstat = bwfm_sdio_dev_read(sc, BWFM_SDPCMD_INTSTATUS);
		if (intstat & (SDPCMD_INTSTATUS_HMB_FC_STATE | SDPCMD_INTSTATUS_HMB_FC_CHANGE))
			dosend = false;
	}

	if (dosend && sc->sc_txq_head != NULL)
		bwfm_sdio_tx_frames(sc);
	sc->sc_task_depth--;
}

/*
 * The driver's work, in stack context: poll the chip, give the stack what
 * was received, run what bwfm.c deferred (events, key and state changes).
 */
static void
bwfm_qnx_service(struct bwfm_sdio_softc *sc)
{
	struct mbuf *m;
	int loops = 4;

	if (sc->sc_busy || !sc->sc_bwfm_attached)
		return;
	sc->sc_busy = 1;

	do {
		bwfm_sdio_task1(sc);

		while ((m = bwfm_list_get(&sc->sc_rxq_head, &sc->sc_rxq_tail)) != NULL)
			bwfm_rx(&sc->sc_sc, m);

		bwfm_qnx_run_tasks(sc->sc_sc.sc_taskq);
	} while (--loops > 0 &&
	    (sc->sc_rxq_head != NULL || (sc->sc_txq_head != NULL && bwfm_sdio_tx_ok(sc))));

	sc->sc_busy = 0;
}

static void
bwfm_qnx_poll(void *arg)
{
	struct bwfm_sdio_softc *sc = arg;

	if (!sc->sc_poll_running)
		return;
	bwfm_qnx_service(sc);
	callout_msec(&sc->sc_poll_co, BWFM_POLL_MS, bwfm_qnx_poll, sc);
}

/* ---- what bwfm.c needs from the bus ---- */

/* Send what bwfm_start() queued */
static void
bwfm_sdio_kick(struct bwfm_softc *bwfm)
{
	bwfm_qnx_service((void *)bwfm);
}

static void
bwfm_sdio_stop(struct bwfm_softc *bwfm)
{
	struct bwfm_sdio_softc *sc = (void *)bwfm;

	bwfm_list_purge(&sc->sc_txq_head, &sc->sc_txq_tail);
	sc->sc_tx_count = 0;
}

static int
bwfm_sdio_txcheck(struct bwfm_softc *bwfm)
{
	struct bwfm_sdio_softc *sc = (void *)bwfm;

	return (sc->sc_tx_count >= TXCOUNT_MAX) ? ENOBUFS : 0;
}

static int
bwfm_sdio_txdata(struct bwfm_softc *bwfm, struct mbuf **mp)
{
	struct bwfm_sdio_softc *sc = (void *)bwfm;

	if (sc->sc_tx_count >= TXCOUNT_MAX)
		return ENOBUFS;

	sc->sc_tx_count++;
	bwfm_list_put(&sc->sc_txq_head, &sc->sc_txq_tail, *mp);
	return 0;
}

/* The end of the firmware's console log, which it keeps in its RAM */
static void
bwfm_sdio_print_console(struct bwfm_sdio_softc *sc)
{
	struct bwfm_softc *bwfm = &sc->sc_sc;
	struct bwfm_sdio_sdpcm sdpcm;
	struct bwfm_sdio_console c;
	uint32_t addr, i, from;
	char *log, line[160];
	size_t n = 0;

	if (bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase +
	    bwfm->sc_chip.ch_ramsize - 4, (char *)&addr, sizeof(addr), 0))
		return;
	addr = le32toh(addr);
	if (addr == 0 || ((~addr >> 16) & 0xffff) == (addr & 0xffff))
		return;
	if (bwfm_sdio_ram_read_write(sc, addr, (char *)&sdpcm, sizeof(sdpcm), 0) ||
	    sdpcm.console_addr == 0 ||
	    bwfm_sdio_ram_read_write(sc, le32toh(sdpcm.console_addr), (char *)&c, sizeof(c), 0))
		return;
	c.log_buf = le32toh(c.log_buf);
	c.log_bufsz = le32toh(c.log_bufsz);
	c.log_idx = le32toh(c.log_idx);
	if (c.log_bufsz == 0 || c.log_bufsz > 16384 || c.log_idx > c.log_bufsz)
		return;
	log = malloc(c.log_bufsz, M_DEVBUF, M_NOWAIT);
	if (log == NULL)
		return;
	if (bwfm_sdio_ram_read_write(sc, c.log_buf, log, c.log_bufsz, 0) == 0) {
		printf("%s: firmware console (flags %08x):\n", DEVNAME(sc), le32toh(sdpcm.flags));
		from = (c.log_idx > 700) ? c.log_idx - 700 : 0;
		for (i = from; i < c.log_idx; i++) {
			if (log[i] == '\n' || n == sizeof(line) - 1) {
				line[n] = '\0';
				if (n > 0)
					printf("%s:   | %s\n", DEVNAME(sc), line);
				n = 0;
			} else if (log[i] >= 0x20 && log[i] < 0x7f)
				line[n++] = log[i];
		}
	}
	free(log, M_DEVBUF);
}

static int
bwfm_sdio_send_ctl(struct bwfm_sdio_softc *sc)
{
	const size_t hdrlen = sizeof(struct bwfm_sdio_hwhdr) + sizeof(struct bwfm_sdio_swhdr);
	size_t nlen;

	nlen = bwfm_sdio_frame_header(sc, sc->sc_ctl_len, BWFM_SDIO_SWHDR_CHANNEL_CONTROL);
	if (nlen == 0)
		return EMSGSIZE;
	memcpy(sc->sc_bounce_buf + hdrlen, sc->sc_ctl_req, sc->sc_ctl_len);

	if (bwfm_sdio_frame_read_write(sc, (char *)sc->sc_bounce_buf, nlen, 1) != 0)
		return EIO;
	sc->sc_tx_seq++;
	sc->sc_ctl_sent++;
	return 0;
}

/* A control request goes out at once, not through the transmit queue */
static int
bwfm_sdio_txctl(struct bwfm_softc *bwfm, char *buf, size_t len)
{
	struct bwfm_sdio_softc *sc = (void *)bwfm;

	/* answers nobody waited for */
	bwfm_list_purge(&sc->sc_ctlq_head, &sc->sc_ctlq_tail);

	/* kept, to send it again when no answer comes */
	if (len > sizeof(sc->sc_ctl_req))
		return EMSGSIZE;
	memcpy(sc->sc_ctl_req, buf, len);
	sc->sc_ctl_len = len;
	return bwfm_sdio_send_ctl(sc);
}

static int
bwfm_sdio_rxctl(struct bwfm_softc *bwfm, char *buf, size_t *lenp)
{
	struct bwfm_sdio_softc *sc = (void *)bwfm;
	struct mbuf *m;
	uint64_t start = sdhc_now_ms();
	uint64_t end = start + BWFM_CTL_TIMEOUT_MS;
	uint64_t forced = start + 200;
	uint64_t resend = start + BWFM_CTL_RESEND_MS;

	while ((m = bwfm_list_get(&sc->sc_ctlq_head, &sc->sc_ctlq_tail)) == NULL) {
		if (sdhc_now_ms() > resend) {
			/* Seen right after the radio is brought up: a request is lost. */
			resend = sdhc_now_ms() + 3 * BWFM_CTL_RESEND_MS;
			if (sc->sc_ctl_resent++ < 8) {
				printf("%s: no answer after %u ms, sending the request again "
				    "(cmd %u, tx seq %u max %u, intstatus last %08x)\n", DEVNAME(sc),
				    (unsigned)(sdhc_now_ms() - start),
				    le32toh(*(uint32_t *)sc->sc_ctl_req), sc->sc_tx_seq,
				    sc->sc_tx_max_seq, sc->sc_last_intstat);
				if (sc->sc_ctl_resent == 1 && sc->sc_verbose)
					bwfm_sdio_print_console(sc);
			}
			(void)bwfm_sdio_send_ctl(sc);
		}
		if (sdhc_now_ms() > forced) {
			/*
			 * Seen after the radio is brought up: the answer is in the
			 * chip, but its "frame" interrupt status bit is not set.
			 * Look for frames without waiting for the bit.
			 */
			forced = sdhc_now_ms() + 200;
			bwfm_sdio_rx_frames(sc);
			if (sc->sc_ctlq_head != NULL) {
				if (sc->sc_unsignalled++ < 5)
					printf("%s: control answer after %u ms without a frame "
					    "indication (cmd %u, intstatus last %08x)\n", DEVNAME(sc),
					    (unsigned)(sdhc_now_ms() - start), le32toh(*(uint32_t *)buf),
					    sc->sc_last_intstat);
				continue;
			}
		}
		if (sdhc_now_ms() > end) {
			printf("%s: no answer to a control request (cmd %u): tx seq %u max %u, "
			    "rx seq %u, ctl sent %lu rcvd %lu, frames rcvd %lu, data sent %lu, "
			    "intstatus now %08x last %08x, service %d task depth %d, clk csr %02x\n",
			    DEVNAME(sc), le32toh(*(uint32_t *)buf), sc->sc_tx_seq, sc->sc_tx_max_seq,
			    sc->sc_rx_seq, sc->sc_ctl_sent, sc->sc_ctl_rcvd, sc->sc_frames_rcvd,
			    sc->sc_data_sent, bwfm_sdio_dev_read(sc, BWFM_SDPCMD_INTSTATUS),
			    sc->sc_last_intstat, sc->sc_busy, sc->sc_task_depth,
			    bwfm_sdio_read_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR));
			return 1;
		}
		/* received data frames stay queued until bwfm_qnx_service() */
		bwfm_sdio_task1(sc);
		if (sc->sc_ctlq_head == NULL)
			delay(300);
	}

	if (sc->sc_verbose && sdhc_now_ms() - start > 500)
		printf("%s: control answer took %u ms (cmd %u)\n", DEVNAME(sc),
		    (unsigned)(sdhc_now_ms() - start), le32toh(*(uint32_t *)buf));

	if (m->m_len > *lenp) {
		m_freem(m);
		return 1;
	}

	*lenp = m->m_len;
	m_copydata(m, 0, m->m_len, buf);
	m_freem(m);
	return 0;
}

static const struct bwfm_bus_ops bwfm_sdio_bus_ops = {
	.bs_init = bwfm_sdio_kick,
	.bs_stop = bwfm_sdio_stop,
	.bs_txcheck = bwfm_sdio_txcheck,
	.bs_txdata = bwfm_sdio_txdata,
	.bs_txctl = bwfm_sdio_txctl,
	.bs_rxctl = bwfm_sdio_rxctl,
};

/* ---- attach ---- */

static int
bwfm_sdio_attach(struct bwfm_sdio_softc *sc)
{
	struct bwfm_softc *bwfm = &sc->sc_sc;
	struct bwfm_firmware_context fwctx;
	struct bwfm_core *core;
	size_t ucsize = 0, nvlen = 0, nvsize = 0, clmsize = 0;
	uint8_t *ucode, *nvram, *clm;
	uint32_t reg, clk;
	int err = ENXIO;

	sc->sc_bounce_size = 64 * 1024;
	sc->sc_bounce_buf = malloc(sc->sc_bounce_size, M_DEVBUF, M_NOWAIT | M_ZERO);
	if (sc->sc_bounce_buf == NULL)
		return ENOMEM;
	sc->sc_tx_seq = 0xff;
	sc->sc_bar0 = 0xffffffff;

	sdhc_verbose = (sc->sc_verbose > 1) ? sc->sc_verbose - 1 : 0;
	if (sdhc_init(BWFM_SDIO_CLOCK_HZ) != 0) {
		printf("%s: no SDIO card. Is WL_ON (GPIO 28) high and are GPIO 30-35 "
		    "on their SD2 function?\n", DEVNAME(sc));
		return ENODEV;
	}

	/* as bwfm_sdio_attach() */
	(void)sdio_set_blocklen(1, 64);
	(void)sdio_set_blocklen(2, 512);

	if (sdio_function_enable(1) != 0) {
		printf("%s: cannot enable function 1\n", DEVNAME(sc));
		goto fail;
	}

	/* Force PLL off */
	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR,
	    BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HW_CLKREQ_OFF |
	    BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL_REQ);

	bwfm->sc_buscore_ops = &bwfm_sdio_buscore_ops;
	if (bwfm_chip_attach(bwfm) != 0) {
		printf("%s: cannot attach chip\n", DEVNAME(sc));
		goto fail;
	}

	sc->sc_cc = bwfm_chip_get_core(bwfm, BWFM_AGENT_CORE_CHIPCOMMON);
	core = bwfm_chip_get_core(bwfm, BWFM_AGENT_CORE_SDIO_DEV);
	if (sc->sc_cc == NULL || core == NULL) {
		printf("%s: cannot find the chipcommon or SDIO core\n", DEVNAME(sc));
		goto fail;
	}

	if (core->co_rev >= 12) {
		reg = bwfm_sdio_read_1(sc, BWFM_SDIO_FUNC1_SLEEPCSR);
		if ((reg & BWFM_SDIO_FUNC1_SLEEPCSR_KSO) == 0) {
			reg |= BWFM_SDIO_FUNC1_SLEEPCSR_KSO;
			bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_SLEEPCSR, reg);
		}
	}

	bwfm_sdio_write_1(sc, BWFM_SDIO_CCCR_CARDCTRL,
	    bwfm_sdio_read_1(sc, BWFM_SDIO_CCCR_CARDCTRL) |
	    BWFM_SDIO_CCCR_CARDCTRL_WLANRESET);

	core = bwfm_chip_get_pmu(bwfm);
	bwfm_sdio_write_4(sc, core->co_base + BWFM_CHIP_REG_PMUCONTROL,
	    bwfm_sdio_read_4(sc, core->co_base + BWFM_CHIP_REG_PMUCONTROL) |
	    (BWFM_CHIP_REG_PMUCONTROL_RES_RELOAD <<
	     BWFM_CHIP_REG_PMUCONTROL_RES_SHIFT));

	(void)sdio_function_disable(2);

	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR, 0);
	sc->sc_clkstate = CLK_SDONLY;

	/* as bwfm_sdio_attachhook() */
	printf("%s: chip %s rev %u, RAM %u bytes at 0x%x\n", DEVNAME(sc),
	    bwfm->sc_chip.ch_name, bwfm->sc_chip.ch_chiprev,
	    bwfm->sc_chip.ch_ramsize, bwfm->sc_chip.ch_rambase);

	bwfm_firmware_context_init(&fwctx,
	    bwfm->sc_chip.ch_chip, bwfm->sc_chip.ch_chiprev, NULL,
	    BWFM_FWREQ(BWFM_FILETYPE_UCODE)
	    | BWFM_FWREQ(BWFM_FILETYPE_NVRAM)
	    | BWFM_FWOPT(BWFM_FILETYPE_CLM));

	if (!bwfm_firmware_open(bwfm, bwfm_sdio_fwtab, &fwctx)) {
		printf("%s: firmware files missing in %s "
		    "(brcmfmac43455-sdio.bin, .txt, .clm_blob)\n", DEVNAME(sc), bwfm_fw_dir);
		goto fail;
	}

	ucode = bwfm_firmware_data(&fwctx, BWFM_FILETYPE_UCODE, &ucsize);
	nvram = bwfm_firmware_data(&fwctx, BWFM_FILETYPE_NVRAM, &nvlen);
	clm = bwfm_firmware_data(&fwctx, BWFM_FILETYPE_CLM, &clmsize);

	if (ucode == NULL || nvram == NULL ||
	    bwfm_nvram_convert(nvram, nvlen, &nvsize)) {
		printf("%s: unable to use the firmware or NVRAM file\n", DEVNAME(sc));
		goto fwfail;
	}

	sc->sc_alp_only = true;
	if (bwfm_sdio_load_microcode(sc, ucode, ucsize, nvram, nvsize) != 0) {
		printf("%s: could not load microcode\n", DEVNAME(sc));
		goto fwfail;
	}
	sc->sc_alp_only = false;

	delay(50000);
	bwfm_sdio_clkctl(sc, CLK_AVAIL);
	if (sc->sc_clkstate != CLK_AVAIL) {
		printf("%s: no HT clock: the firmware did not start\n", DEVNAME(sc));
		goto fwfail;
	}

	clk = bwfm_sdio_read_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR);
	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR,
	    clk | BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HT);

	bwfm_sdio_dev_write(sc, SDPCMD_TOSBMAILBOXDATA,
	    SDPCM_PROT_VERSION << SDPCM_PROT_VERSION_SHIFT);
	if (sdio_function_enable(2) != 0) {
		printf("%s: cannot enable function 2\n", DEVNAME(sc));
		goto fwfail;
	}

	bwfm_sdio_dev_write(sc, SDPCMD_HOSTINTMASK,
	    SDPCMD_INTSTATUS_HMB_SW_MASK | SDPCMD_INTSTATUS_CHIPACTIVE);
	bwfm_sdio_write_1(sc, BWFM_SDIO_WATERMARK, 8);

	/*
	 * NetBSD enables the chip's save/restore sleep here when the chip can do
	 * it (the 4345 can). The chip then dozes when idle and has to be woken
	 * (KSO) before each access, which this bus layer does not do yet: with
	 * it enabled, answers to control requests arrived one request late. So
	 * the chip is kept awake, with its HT clock forced on.
	 */
	(void)reg;

	delay(100000);

	bwfm->sc_bus_ops = &bwfm_sdio_bus_ops;
	bwfm->sc_proto_ops = &bwfm_proto_bcdc_ops;

	/* used and cleared by bwfm_attach */
	bwfm->sc_clm = clm;
	bwfm->sc_clmsize = clmsize;

	bwfm_attach(bwfm);
	bwfm_firmware_close(&fwctx);
	if (!bwfm->sc_if_attached) {
		printf("%s: the firmware did not accept the driver's set-up\n", DEVNAME(sc));
		goto fail;
	}
	sc->sc_bwfm_attached = true;

	callout_init(&sc->sc_poll_co);
	sc->sc_poll_running = true;
	callout_msec(&sc->sc_poll_co, BWFM_POLL_MS, bwfm_qnx_poll, sc);
	return 0;

fwfail:
	bwfm_firmware_close(&fwctx);
fail:
	sdhc_fini();
	return err;
}

/* ---- io-pkt ---- */

struct bwfm_attach_args {
	char			*options;
	struct _iopkt_self	*iopkt;
};

static int
bwfm_qnx_attach(struct device *parent, struct device *self, void *aux)
{
	struct bwfm_qnx_softc *qsc = (struct bwfm_qnx_softc *)self;
	struct bwfm_attach_args *args = aux;
	struct bwfm_sdio_softc *sc = &qsc->sc;

	sc->sc_sc.sc_dev = self;
	if (args->options != NULL) {
		const char *v = strstr(args->options, "verbose");
		if (v != NULL)
			sc->sc_verbose = (v[7] == '=') ? atoi(v + 8) : 1;
		bwfm_qnx_verbose = sc->sc_verbose;
		v = strstr(args->options, "conf=");
		if (v != NULL) {
			char path[128];
			size_t n = strcspn(v + 5, ",");
			if (n > 0 && n < sizeof(path)) {
				memcpy(path, v + 5, n);
				path[n] = '\0';
				if (bwfm_read_conf(path) != 0)
					printf("%s: cannot read %s\n", self->dv_xname, path);
			}
		}
		v = strstr(args->options, "fwdir=");
		if (v != NULL) {
			size_t n = strcspn(v + 6, ",");
			if (n > 0 && n < sizeof(bwfm_fw_dir)) {
				memcpy(bwfm_fw_dir, v + 6, n);
				bwfm_fw_dir[n] = '\0';
			}
		}
	}
	return bwfm_sdio_attach(sc);
}

static int
bwfm_qnx_detach(struct device *self, int flags)
{
	struct bwfm_qnx_softc *qsc = (struct bwfm_qnx_softc *)self;
	struct bwfm_sdio_softc *sc = &qsc->sc;

	sc->sc_poll_running = false;
	if (sc->sc_bwfm_attached) {
		callout_stop(&sc->sc_poll_co);
		sc->sc_bwfm_attached = false;
		(void)bwfm_detach(&sc->sc_sc, flags);
	}
	bwfm_list_purge(&sc->sc_txq_head, &sc->sc_txq_tail);
	bwfm_list_purge(&sc->sc_rxq_head, &sc->sc_rxq_tail);
	bwfm_list_purge(&sc->sc_ctlq_head, &sc->sc_ctlq_tail);
	sdhc_fini();
	if (sc->sc_bounce_buf != NULL)
		free(sc->sc_bounce_buf, M_DEVBUF);
	return 0;
}

CFATTACH_DECL(bwfm,
    sizeof(struct bwfm_qnx_softc),
    NULL,
    bwfm_qnx_attach,
    bwfm_qnx_detach,
    NULL);

static int
bwfm_entry(void *dll_hdl, struct _iopkt_self *iopkt, char *options)
{
	struct bwfm_attach_args args;
	struct device *dev = NULL;	/* no parent */
	struct ifnet *ifp;
	int single = 1;

	IFNET_FOREACH(ifp) {
		if (strncmp(ifp->if_xname, "bwfm", 4) == 0) {
			printf("bwfm: driver already loaded for %s\n", ifp->if_xname);
			return EBUSY;
		}
	}

	memset(&args, 0, sizeof(args));
	args.iopkt = iopkt;
	args.options = options;

	if (dev_attach("bwfm", options, &bwfm_ca, &args, &single, &dev, NULL) != EOK)
		return ENODEV;

	dev->dv_dll_hdl = dll_hdl;
	return EOK;
}

struct _iopkt_drvr_entry IOPKT_DRVR_ENTRY_SYM(bwfm) = IOPKT_DRVR_ENTRY_SYM_INIT(bwfm_entry);

#ifdef VARIANT_a
/* This is what gets specified in the stack's dl.c */
struct nw_dll_syms bwfm_syms[] = {
	{"iopkt_drvr_entry", &IOPKT_DRVR_ENTRY_SYM(bwfm)},
	{NULL, NULL}
};
#endif
