/*
 * wifi-fwload: load firmware into the CYW43455 and start it.
 *
 * The bus functions follow NetBSD's sys/dev/sdmmc/if_bwfm_sdio.c
 * (Copyright (c) 2010-2016 Broadcom Corporation,
 *  Copyright (c) 2016,2017 Patrick Wildt, ISC licence), on top of sdhc.c.
 */
#include <errno.h>
#include <fcntl.h>
#include <sys/stat.h>
#include "fwcompat.h"
#include "if_bwfm_sdio.h"
#include "sdhc.h"

int bwfm_debug;

/* Give up instead of working on with garbage */
static void
bus_error(const char *what, uint32_t addr)
{
	static int errors;

	printf("bwfm0: %s %05x failed\n", what, addr);
	if (++errors >= 4) {
		printf("too many SDIO errors, giving up\n");
		sdhc_fini();
		exit(EXIT_FAILURE);
	}
}

enum bwfm_sdio_clkstate { CLK_NONE, CLK_SDONLY, CLK_PENDING, CLK_AVAIL };

struct bwfm_sdio_softc {
	struct bwfm_softc	 sc_sc;
	uint32_t		 sc_bar0;
	enum bwfm_sdio_clkstate	 sc_clkstate;
	bool			 sc_alp_only;
	bool			 sc_sr_enabled;
	struct bwfm_core	*sc_cc;
	uint32_t		 sc_console_addr;
	uint8_t			 sc_tx_seq;
	uint8_t			 sc_tx_max_seq;
	uint8_t			 sc_rx_seq;
	uint16_t		 sc_reqid;
	uint8_t			 sc_ctl[8192 + 64];	/* last control response */
	size_t			 sc_ctl_len;
	bool			 sc_ctl_valid;
	int			 sc_scan_done;
	int			 sc_scan_count;
	uint8_t			 sc_frame[64 * 1024];
	uint8_t			 sc_bounce[64 * 1024];
};

void fw_delay(unsigned us)
{
	if (us >= 1000) {
		(void)usleep(us);
	} else {
		struct timespec ts = { 0, (long)us * 1000L };
		(void)nanospin(&ts);
	}
}

static void
bwfm_sdio_backplane(struct bwfm_sdio_softc *sc, uint32_t addr)
{
	uint32_t bar0 = addr & ~BWFM_SDIO_SB_OFT_ADDR_MASK;

	if (sc->sc_bar0 == bar0)
		return;
	(void)sdio_write_1(1, BWFM_SDIO_FUNC1_SBADDRLOW, (bar0 >> 8) & 0xff);
	(void)sdio_write_1(1, BWFM_SDIO_FUNC1_SBADDRMID, (bar0 >> 16) & 0xff);
	(void)sdio_write_1(1, BWFM_SDIO_FUNC1_SBADDRHIGH, (bar0 >> 24) & 0xff);
	sc->sc_bar0 = bar0;
}

/* 0x00-0x7ff: function 0; the rest: function 1 */
static uint8_t
bwfm_sdio_read_1(struct bwfm_sdio_softc *sc, uint32_t addr)
{
	uint8_t v = 0;

	if (sdio_read_1(((addr & ~0x7ffU) == 0) ? 0 : 1, addr, &v) != 0)
		bus_error("read_1", addr);
	return v;
}

static void
bwfm_sdio_write_1(struct bwfm_sdio_softc *sc, uint32_t addr, uint8_t data)
{
	if (sdio_write_1(((addr & ~0x7ffU) == 0) ? 0 : 1, addr, data) != 0)
		bus_error("write_1", addr);
}

static uint32_t
bwfm_sdio_read_4(struct bwfm_sdio_softc *sc, uint32_t addr)
{
	uint32_t v = 0;

	bwfm_sdio_backplane(sc, addr);
	addr &= BWFM_SDIO_SB_OFT_ADDR_MASK;
	addr |= BWFM_SDIO_SB_ACCESS_2_4B_FLAG;
	if (sdio_read_ext(1, addr, &v, 4, 1) != 0)
		bus_error("read_4", addr);
	return v;
}

static void
bwfm_sdio_write_4(struct bwfm_sdio_softc *sc, uint32_t addr, uint32_t data)
{
	bwfm_sdio_backplane(sc, addr);
	addr &= BWFM_SDIO_SB_OFT_ADDR_MASK;
	addr |= BWFM_SDIO_SB_ACCESS_2_4B_FLAG;
	if (sdio_write_ext(1, addr, &data, 4, 1) != 0)
		bus_error("write_4", addr);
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
			memcpy(sc->sc_bounce, data + off, size);
			if (roundup(size, 4) != size)
				memset(sc->sc_bounce + size, 0,
				    roundup(size, 4) - size);
			err = sdio_write_ext(1, sdaddr, sc->sc_bounce,
			    roundup(size, 4), 1);
		} else {
			err = sdio_read_ext(1, sdaddr, sc->sc_bounce,
			    roundup(size, 4), 1);
			memcpy(data + off, sc->sc_bounce, size);
		}
		if (err)
			break;

		off += size;
		left -= size;
	}
	if (err)
		printf("%s: ram %s at %08x failed\n", DEVNAME(sc),
		    write ? "write" : "read", reg + off);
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
		clkval = bwfm_sdio_read_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR);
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
	/*
	 * NetBSD waits 65 us here. On the Pi 5 the first backplane read then
	 * came back with a data CRC error, and the polled host never recovered
	 * from it (every later read returned the block before it).
	 */
	delay(5000);

	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_SDIOPULLUP, 0);

	/*
	 * Seen on the Pi 5: the first backplane read after this can return 0.
	 * Wait until the chip ID register reads the same, non-zero, twice.
	 */
	sc->sc_bar0 = 0xffffffff;
	for (i = 0; i < 50; i++) {
		uint32_t a = bwfm_sdio_read_4(sc, BWFM_CHIP_BASE + BWFM_CHIP_REG_CHIPID);
		uint32_t b = bwfm_sdio_read_4(sc, BWFM_CHIP_BASE + BWFM_CHIP_REG_CHIPID);
		if (a != 0 && a != 0xffffffff && a == b)
			break;
		delay(1000);
	}
	if (i == 50) {
		printf("%s: the backplane does not answer\n", DEVNAME(sc));
		return 1;
	}
	return 0;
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
		for (i = 0; i < 50; i++) {
			if (BWFM_SDIO_FUNC1_CHIPCLKCSR_CLKAV(clkctl,
			    sc->sc_alp_only))
				break;
			clkctl = bwfm_sdio_read_1(sc,
			    BWFM_SDIO_FUNC1_CHIPCLKCSR);
			(void)usleep(100000);
		}
		if (i >= 50) {
			printf("%s: %s clock avail timeout, CSR %02x\n", DEVNAME(sc),
			    sc->sc_alp_only ? "ALP" : "HT", clkctl);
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
	enum bwfm_sdio_clkstate oldstate = sc->sc_clkstate;

	if (oldstate == newstate)
		return;

	switch (newstate) {
	case CLK_AVAIL:
		if (oldstate == CLK_NONE)
			sc->sc_clkstate = CLK_SDONLY;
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
	char *verify;
	uint64_t t0 = sdhc_now_ms();
	int err;

	bwfm_sdio_clkctl(sc, CLK_AVAIL);

	printf("firmware: %zu bytes to 0x%08x\n", size, bwfm->sc_chip.ch_rambase);
	err = bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase,
	    (char *)ucode, size, 1);
	if (err)
		goto out;
	printf("firmware written in %u ms, verifying\n", (unsigned)(sdhc_now_ms() - t0));

	verify = calloc(1, size);
	err = bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase,
	    verify, size, 0);
	if (err || memcmp(verify, ucode, size)) {
		size_t i;
		for (i = 0; i < size && verify[i] == (char)ucode[i]; i++)
			;
		printf("%s: firmware verification failed at offset %zu of %zu\n", DEVNAME(sc), i, size);
		for (size_t k = (i & ~15UL); k < (i & ~15UL) + 96 && k < size; k += 16) {
			printf("  %06zx wrote", k);
			for (int j = 0; j < 16; j++) printf(" %02x", ucode[k + j]);
			printf("\n         read");
			for (int j = 0; j < 16; j++) printf(" %02x", (uint8_t)verify[k + j]);
			printf("\n");
		}
		free(verify);
		err = 1;
		goto out;
	}
	free(verify);

	printf("nvram: %zu bytes to 0x%08x\n", nvlen,
	    (unsigned)(bwfm->sc_chip.ch_rambase + bwfm->sc_chip.ch_ramsize - nvlen));
	err = bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase +
	    bwfm->sc_chip.ch_ramsize - nvlen, (char *)nvram, nvlen, 1);
	if (err)
		goto out;

	verify = calloc(1, nvlen);
	err = bwfm_sdio_ram_read_write(sc, bwfm->sc_chip.ch_rambase +
	    bwfm->sc_chip.ch_ramsize - nvlen, verify, nvlen, 0);
	if (err || memcmp(verify, nvram, nvlen)) {
		printf("%s: nvram verification failed\n", DEVNAME(sc));
		free(verify);
		err = 1;
		goto out;
	}
	free(verify);

	printf("starting the chip's processor, reset vector %08x\n", *(uint32_t *)ucode);
	bwfm_chip_set_active(bwfm, *(uint32_t *)ucode);

out:
	bwfm_sdio_clkctl(sc, CLK_SDONLY);
	return err;
}

/* Print the firmware's console log (it is kept in the chip's RAM) */
static void
bwfm_sdio_console(struct bwfm_sdio_softc *sc)
{
	struct bwfm_softc *bwfm = &sc->sc_sc;
	struct bwfm_sdio_sdpcm sdpcm;
	struct bwfm_sdio_console c;
	uint32_t addr, shaddr;
	char *buf;

	shaddr = bwfm->sc_chip.ch_rambase + bwfm->sc_chip.ch_ramsize - 4;
	if (!bwfm->sc_chip.ch_rambase && sc->sc_sr_enabled)
		shaddr -= bwfm->sc_chip.ch_srsize;
	if (bwfm_sdio_ram_read_write(sc, shaddr, (char *)&addr, sizeof(addr), 0))
		return;
	if (addr == 0 || ((~addr >> 16) & 0xffff) == (addr & 0xffff)) {
		printf("no shared area yet (last RAM word %08x): the firmware has not started\n", addr);
		return;
	}
	if (bwfm_sdio_ram_read_write(sc, addr, (char *)&sdpcm, sizeof(sdpcm), 0))
		return;
	printf("shared area at %08x: flags %08x, console at %08x\n", addr, sdpcm.flags, sdpcm.console_addr);
	if (sdpcm.console_addr == 0)
		return;
	if (bwfm_sdio_ram_read_write(sc, sdpcm.console_addr, (char *)&c, sizeof(c), 0))
		return;
	if (c.log_bufsz == 0 || c.log_bufsz > 65536 || c.log_idx > c.log_bufsz)
		return;
	buf = calloc(1, c.log_bufsz + 1);
	if (bwfm_sdio_ram_read_write(sc, c.log_buf, buf, c.log_bufsz, 0) == 0) {
		printf("---- firmware console ----\n");
		for (uint32_t i = 0; i < c.log_idx; i++)
			if (buf[i] != '\r' && buf[i] != '\0')
				putchar(buf[i]);
		printf("--------------------------\n");
	}
	free(buf);
}

static u_char *
read_file(const char *dir, const char *name, size_t *size, size_t extra)
{
	char path[512];
	struct stat st;
	u_char *p;
	int fd;

	snprintf(path, sizeof(path), "%s/%s", dir, name);
	fd = open(path, O_RDONLY);
	if (fd == -1 || fstat(fd, &st) == -1) {
		printf("cannot open %s: %s\n", path, strerror(errno));
		return NULL;
	}
	p = calloc(1, st.st_size + extra);
	if (read(fd, p, st.st_size) != st.st_size) {
		printf("cannot read %s\n", path);
		return NULL;
	}
	close(fd);
	*size = st.st_size;
	return p;
}

/*
 * The firmware's frame channel (SDIO function 2) and its control protocol,
 * after bwfm_sdio_tx_ctrlframe(), bwfm_sdio_rx_frames() and the BCDC code
 * of NetBSD's driver; polled.
 */
static int
bwfm_sdio_frame_read_write(struct bwfm_sdio_softc *sc, char *data, size_t size,
    int write)
{
	uint32_t addr;

	addr = sc->sc_cc->co_base;
	bwfm_sdio_backplane(sc, addr);
	addr &= BWFM_SDIO_SB_OFT_ADDR_MASK;
	addr |= BWFM_SDIO_SB_ACCESS_2_4B_FLAG;
	if (write)
		return sdio_write_ext(2, addr, data, size, 1);
	return sdio_read_ext(2, addr, data, size, 0);
}

static int
bwfm_sdio_txctl(struct bwfm_sdio_softc *sc, const void *buf, size_t blen)
{
	struct bwfm_sdio_hwhdr *hwhdr = (void *)sc->sc_frame;
	struct bwfm_sdio_swhdr *swhdr = (void *)&hwhdr[1];
	size_t len, roundto, nlen;

	len = sizeof(*hwhdr) + sizeof(*swhdr) + blen;
	roundto = (len > 512 && (len % 512) != 0) ? 512 : 4;
	nlen = roundup(len, roundto);
	if (nlen > sizeof(sc->sc_frame))
		return -1;
	memset(sc->sc_frame, 0, nlen);
	hwhdr->frmlen = htole16(len);
	hwhdr->cksum = htole16(~len);
	swhdr->seqnr = sc->sc_tx_seq;
	swhdr->chanflag = BWFM_SDIO_SWHDR_CHANNEL_CONTROL;
	swhdr->dataoff = sizeof(*hwhdr) + sizeof(*swhdr);
	memcpy(&swhdr[1], buf, blen);
	if (bwfm_sdio_frame_read_write(sc, (char *)sc->sc_frame, nlen, 1) != 0) {
		printf("%s: control frame write failed\n", DEVNAME(sc));
		return -1;
	}
	sc->sc_tx_seq++;
	return 0;
}

static void
bwfm_event(struct bwfm_sdio_softc *sc, uint8_t *p, size_t len)
{
	struct bwfm_event *e = (void *)p;
	uint32_t type, status;

	if (len < sizeof(*e) || ntohs(e->ehdr.ether_type) != BWFM_ETHERTYPE_LINK_CTL)
		return;
	type = ntohl(e->msg.event_type);
	status = ntohl(e->msg.status);
	if (type != BWFM_E_ESCAN_RESULT) {
		printf("event %u status %u reason %u\n", type, status, ntohl(e->msg.reason));
		return;
	}
	if (status != BWFM_E_STATUS_PARTIAL) {
		sc->sc_scan_done = 1;
		return;
	}
	len -= sizeof(*e);
	struct bwfm_escan_results *res = (void *)&e[1];
	if (len < sizeof(*res))
		return;
	uint8_t *q = (uint8_t *)res->bss_info;
	len -= sizeof(*res);
	for (int i = 0; i < le16toh(res->bss_count); i++) {
		struct bwfm_bss_info bss;
		char ssid[BWFM_MAX_SSID_LEN + 1];

		if (len < sizeof(bss))
			break;
		memcpy(&bss, q, sizeof(bss));
		memset(ssid, 0, sizeof(ssid));
		memcpy(ssid, bss.ssid, bss.ssid_len > BWFM_MAX_SSID_LEN ? BWFM_MAX_SSID_LEN : bss.ssid_len);
		for (char *c = ssid; *c; c++)
			if (*c < 0x20 || *c > 0x7e) *c = '?';
		printf("  %02x:%02x:%02x:%02x:%02x:%02x  ch %3u  %4d dBm  %s%s\n",
		    bss.bssid[0], bss.bssid[1], bss.bssid[2], bss.bssid[3], bss.bssid[4], bss.bssid[5],
		    (bss.ctl_ch != 0) ? bss.ctl_ch : (bss.chanspec & 0xff), (int16_t)bss.rssi,
		    (bss.capability & 0x0010) ? "[secured] " : "[open]    ", ssid);
		sc->sc_scan_count++;
		if (bss.length < sizeof(bss) || bss.length > len)
			break;
		q += bss.length;
		len -= bss.length;
	}
}

static void
bwfm_sdio_rx_frames(struct bwfm_sdio_softc *sc)
{
	struct bwfm_sdio_hwhdr *hwhdr = (void *)sc->sc_frame;
	struct bwfm_sdio_swhdr *swhdr = (void *)&hwhdr[1];
	char *data = (char *)&swhdr[1];
	const size_t hdrlen = sizeof(*hwhdr) + sizeof(*swhdr);
	size_t flen, off, len;
	uint16_t nextlen = 0;

	for (;;) {
		len = nextlen ? nextlen : hdrlen;
		nextlen = 0;
		if (len > sizeof(sc->sc_frame))
			break;
		if (bwfm_sdio_frame_read_write(sc, (char *)sc->sc_frame, len, 0)) {
			printf("%s: frame read error, %zu bytes\n", DEVNAME(sc), len);
			break;
		}
		if (hwhdr->frmlen == 0 && hwhdr->cksum == 0)
			break;					/* nothing more */
		if ((hwhdr->frmlen ^ hwhdr->cksum) != 0xffff) {
			printf("%s: frame checksum error (%04x %04x)\n", DEVNAME(sc), hwhdr->frmlen, hwhdr->cksum);
			break;
		}
		if (hwhdr->frmlen < hdrlen || (len > hdrlen && hwhdr->frmlen > len)) {
			printf("%s: frame length error\n", DEVNAME(sc));
			break;
		}
		sc->sc_rx_seq = swhdr->seqnr + 1;
		sc->sc_tx_max_seq = swhdr->maxseqnr;
		flen = hwhdr->frmlen - hdrlen;
		if (flen == 0) {
			nextlen = (uint16_t)swhdr->nextlen << 4;
			continue;
		}
		if (len <= hdrlen) {
			if (roundup(flen, 4) > sizeof(sc->sc_frame) - hdrlen)
				break;
			if (bwfm_sdio_frame_read_write(sc, data, roundup(flen, 4), 0)) {
				printf("%s: frame body read error, %zu bytes\n", DEVNAME(sc), flen);
				break;
			}
		}
		if (swhdr->dataoff < hdrlen || (size_t)(swhdr->dataoff - hdrlen) > flen) {
			printf("%s: bad data offset %u\n", DEVNAME(sc), swhdr->dataoff);
			break;
		}
		off = swhdr->dataoff - hdrlen;
		nextlen = (uint16_t)swhdr->nextlen << 4;

		switch (swhdr->chanflag & BWFM_SDIO_SWHDR_CHANNEL_MASK) {
		case BWFM_SDIO_SWHDR_CHANNEL_CONTROL:
			if (flen - off <= sizeof(sc->sc_ctl)) {
				memcpy(sc->sc_ctl, data + off, flen - off);
				sc->sc_ctl_len = flen - off;
				sc->sc_ctl_valid = true;
			}
			break;
		case BWFM_SDIO_SWHDR_CHANNEL_EVENT:
		case BWFM_SDIO_SWHDR_CHANNEL_DATA: {
			struct bwfm_proto_bcdc_hdr *bcdc = (void *)(data + off);
			size_t hoff = sizeof(*bcdc) + ((size_t)bcdc->data_offset << 2);
			if (flen - off > hoff)
				bwfm_event(sc, (uint8_t *)data + off + hoff, flen - off - hoff);
			break;
		}
		case BWFM_SDIO_SWHDR_CHANNEL_GLOM:
			printf("%s: glom frame (not handled by this test tool)\n", DEVNAME(sc));
			nextlen = 0;
			break;
		default:
			printf("%s: unknown channel %u\n", DEVNAME(sc), swhdr->chanflag & 0xf);
			break;
		}
	}
}

/* One pass over the firmware's interrupt status; returns it */
static uint32_t
bwfm_sdio_poll(struct bwfm_sdio_softc *sc)
{
	uint32_t intstat, hostint;

	intstat = bwfm_sdio_dev_read(sc, BWFM_SDPCMD_INTSTATUS);
	if (intstat)
		bwfm_sdio_dev_write(sc, BWFM_SDPCMD_INTSTATUS, intstat);
	if (intstat & SDPCMD_INTSTATUS_HMB_HOST_INT) {
		hostint = bwfm_sdio_dev_read(sc, SDPCMD_TOHOSTMAILBOXDATA);
		bwfm_sdio_dev_write(sc, SDPCMD_TOSBMAILBOX, SDPCMD_TOSBMAILBOX_INT_ACK);
		if (hostint & SDPCMD_TOHOSTMAILBOXDATA_FWHALT)
			printf("%s: firmware halted\n", DEVNAME(sc));
	}
	if (intstat & SDPCMD_INTSTATUS_HMB_FRAME_IND)
		bwfm_sdio_rx_frames(sc);
	return intstat;
}

/* BCDC command: returns 0, the firmware's status, or -1 */
static int
bwfm_dcmd(struct bwfm_sdio_softc *sc, int cmd, void *buf, size_t len, int set)
{
	static struct bwfm_proto_bcdc_dcmd dcmd;
	struct bwfm_proto_bcdc_dcmd *r = (void *)sc->sc_ctl;
	uint16_t reqid = sc->sc_reqid++;
	uint64_t end;

	if (len > sizeof(dcmd.buf))
		return -1;
	memset(&dcmd.hdr, 0, sizeof(dcmd.hdr));
	dcmd.hdr.cmd = htole32(cmd);
	dcmd.hdr.len = htole32(len);
	dcmd.hdr.flags = htole32((set ? BWFM_BCDC_DCMD_SET : BWFM_BCDC_DCMD_GET) |
	    BWFM_BCDC_DCMD_ID_SET(reqid) | BWFM_BCDC_DCMD_IF_SET(0));
	memcpy(dcmd.buf, buf, len);
	sc->sc_ctl_valid = false;
	if (bwfm_sdio_txctl(sc, &dcmd, sizeof(dcmd.hdr) + len) != 0)
		return -1;

	end = sdhc_now_ms() + 2000;
	for (;;) {
		(void)bwfm_sdio_poll(sc);
		if (sc->sc_ctl_valid) {
			sc->sc_ctl_valid = false;
			if (sc->sc_ctl_len >= sizeof(r->hdr) &&
			    BWFM_BCDC_DCMD_ID_GET(le32toh(r->hdr.flags)) == reqid)
				break;
		}
		if (sdhc_now_ms() > end) {
			printf("%s: no answer to command %d\n", DEVNAME(sc), cmd);
			return -1;
		}
		(void)usleep(1000);
	}
	if (!set) {
		size_t n = sc->sc_ctl_len - sizeof(r->hdr);
		memcpy(buf, r->buf, n < len ? n : len);
	}
	if (le32toh(r->hdr.flags) & BWFM_BCDC_DCMD_ERROR)
		return (int)le32toh(r->hdr.status);
	return 0;
}

static int
bwfm_cmd_set_int(struct bwfm_sdio_softc *sc, int cmd, uint32_t val)
{
	val = htole32(val);
	return bwfm_dcmd(sc, cmd, &val, sizeof(val), 1);
}

static int
bwfm_var_get(struct bwfm_sdio_softc *sc, const char *name, void *data, size_t len)
{
	static char buf[8192];
	size_t n = strlen(name) + 1;
	int err;

	if (n + len > sizeof(buf))
		return -1;
	memset(buf, 0, n + len);
	memcpy(buf, name, n);
	err = bwfm_dcmd(sc, BWFM_C_GET_VAR, buf, (n > len) ? n : len, 0);
	memcpy(data, buf, len);
	return err;
}

static int
bwfm_var_set(struct bwfm_sdio_softc *sc, const char *name, const void *data, size_t len)
{
	static char buf[8192];
	size_t n = strlen(name) + 1;

	if (n + len > sizeof(buf))
		return -1;
	memcpy(buf, name, n);
	memcpy(buf + n, data, len);
	return bwfm_dcmd(sc, BWFM_C_SET_VAR, buf, n + len, 1);
}

static int
bwfm_var_set_int(struct bwfm_sdio_softc *sc, const char *name, uint32_t val)
{
	val = htole32(val);
	return bwfm_var_set(sc, name, &val, sizeof(val));
}

/* Identify the firmware, load the regulatory blob, scan once */
static int
bwfm_talk(struct bwfm_sdio_softc *sc, const char *dir, int scan)
{
	uint8_t mac[6], evmask[BWFM_EVENT_MASK_LEN];
	char ver[BWFM_DCMD_SMLEN];
	uint32_t tmp = 0;
	size_t clmsize = 0;
	u_char *clm;
	int err;

	sc->sc_tx_seq = 0xff;
	(void)bwfm_cmd_set_int(sc, BWFM_C_DOWN, 1);
	if (bwfm_dcmd(sc, BWFM_C_GET_VERSION, &tmp, sizeof(tmp), 0) != 0) {
		printf("the firmware does not answer commands\n");
		return -1;
	}
	printf("firmware I/O version %u\n", tmp);
	if (bwfm_var_get(sc, "cur_etheraddr", mac, sizeof(mac)) == 0)
		printf("MAC address %02x:%02x:%02x:%02x:%02x:%02x\n",
		    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

	clm = read_file(dir, "brcmfmac43455-sdio.clm_blob", &clmsize, 0);
	if (clm != NULL) {
		struct bwfm_dload_data *d = malloc(sizeof(*d) + BWFM_DLOAD_MAX_LEN);
		size_t off = 0, remain = clmsize, len;

		while (remain) {
			len = (remain < BWFM_DLOAD_MAX_LEN) ? remain : BWFM_DLOAD_MAX_LEN;
			d->flag = BWFM_DLOAD_FLAG_HANDLER_VER_1;
			if (off == 0)
				d->flag |= BWFM_DLOAD_FLAG_BEGIN;
			if (remain <= BWFM_DLOAD_MAX_LEN)
				d->flag |= BWFM_DLOAD_FLAG_END;
			d->type = BWFM_DLOAD_TYPE_CLM;
			d->len = len;
			d->crc = 0;
			memcpy(d->data, clm + off, len);
			if ((err = bwfm_var_set(sc, "clmload", d, sizeof(*d) + len)) != 0) {
				printf("could not load the regulatory blob (%d)\n", err);
				break;
			}
			off += len;
			remain -= len;
		}
		if (remain == 0)
			printf("regulatory blob loaded, %zu bytes\n", clmsize);
		free(d);
	}

	memset(ver, 0, sizeof(ver));
	if (bwfm_var_get(sc, "ver", ver, sizeof(ver) - 1) == 0)
		printf("firmware: %s", ver);
	if (!scan)
		return 0;

	memset(evmask, 0, sizeof(evmask));
	evmask[BWFM_E_ESCAN_RESULT / 8] |= 1 << (BWFM_E_ESCAN_RESULT % 8);
	if ((err = bwfm_var_set(sc, "event_msgs", evmask, sizeof(evmask))) != 0)
		printf("could not set the event mask (%d)\n", err);
	(void)bwfm_var_set_int(sc, "mpc", 1);
	if ((err = bwfm_cmd_set_int(sc, BWFM_C_UP, 0)) != 0)
		printf("could not bring the radio up (%d)\n", err);
	(void)bwfm_cmd_set_int(sc, BWFM_C_SET_INFRA, 1);
	(void)bwfm_cmd_set_int(sc, BWFM_C_SET_AP, 0);
	(void)bwfm_cmd_set_int(sc, BWFM_C_SET_PASSIVE_SCAN, 0);

	struct bwfm_escan_params params;
	memset(&params, 0, sizeof(params));
	memset(params.scan_params.bssid, 0xff, sizeof(params.scan_params.bssid));
	params.scan_params.bss_type = DOT11_BSSTYPE_ANY;
	params.scan_params.scan_type = BWFM_SCANTYPE_DEFAULT;
	params.scan_params.nprobes = htole32(-1);
	params.scan_params.active_time = htole32(-1);
	params.scan_params.passive_time = htole32(-1);
	params.scan_params.home_time = htole32(-1);
	params.version = htole32(BWFM_ESCAN_REQ_VERSION);
	params.action = htole16(WL_ESCAN_ACTION_START);
	params.sync_id = htole16(0x1234);
	if ((err = bwfm_var_set(sc, "escan", &params, sizeof(params))) != 0) {
		printf("could not start a scan (%d)\n", err);
		return -1;
	}
	printf("scanning ...\n");
	uint64_t end = sdhc_now_ms() + 15000;
	while (!sc->sc_scan_done && sdhc_now_ms() < end) {
		(void)bwfm_sdio_poll(sc);
		(void)usleep(5000);
	}
	printf("scan %s, %d networks seen\n", sc->sc_scan_done ? "complete" : "timed out", sc->sc_scan_count);
	(void)bwfm_cmd_set_int(sc, BWFM_C_DOWN, 1);
	return 0;
}

int
main(int argc, char **argv)
{
	static struct bwfm_sdio_softc softc;
	struct bwfm_sdio_softc *sc = &softc;
	struct bwfm_softc *bwfm = &sc->sc_sc;
	struct bwfm_core *core;
	const char *dir = "/etc/firmware";
	uint32_t hz = 25000000, reg, clk;
	size_t ucsize = 0, nvlen = 0, nvsize = 0;
	u_char *ucode, *nvram;
	int opt, stress = 0, scan = 0;

	while ((opt = getopt(argc, argv, "vd:f:t:Vs")) != -1) {
		switch (opt) {
		case 'v': bwfm_debug++; sdhc_verbose = bwfm_debug - 1; break;
		case 'd': dir = optarg; break;
		case 'f': hz = strtoul(optarg, NULL, 0); break;
		case 't': stress = atoi(optarg); break;
		case 'V': sdhc_1v8 = 1; break;
		case 's': scan = 1; break;
		default: return EXIT_FAILURE;
		}
	}
	setvbuf(stdout, NULL, _IOLBF, 0);

	ucode = read_file(dir, "brcmfmac43455-sdio.bin", &ucsize, 0);
	nvram = read_file(dir, "brcmfmac43455-sdio.txt", &nvlen, 16);
	if (ucode == NULL || nvram == NULL)
		return EXIT_FAILURE;
	if (bwfm_nvram_convert(nvram, nvlen + 16, &nvsize)) {
		printf("cannot convert the nvram file\n");
		return EXIT_FAILURE;
	}

	if (sdhc_init(hz) != 0)
		return EXIT_FAILURE;

	/* as bwfm_sdio_attach() */
	sc->sc_bar0 = 0xffffffff;
	(void)sdio_set_blocklen(1, 64);
	(void)sdio_set_blocklen(2, 512);
	if (sdio_function_enable(1) != 0) {
		printf("cannot enable function 1\n");
		return EXIT_FAILURE;
	}
	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR,
	    BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HW_CLKREQ_OFF |
	    BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL_REQ);

	if (stress > 0) {
		/* How reliable are data reads? The chip ID register never changes. */
		uint32_t first = 0, second = 0, v;
		int bad = 0, fail = 0;
		uint64_t t0 = sdhc_now_ms();

		if (bwfm_sdio_buscore_prepare(bwfm) != 0)
			return EXIT_FAILURE;
		sc->sc_bar0 = 0xffffffff;
		bwfm_sdio_backplane(sc, 0x18000000);
		for (int i = 0; i < stress; i++) {
			uint32_t w = 0;
			v = 0;
			/* two different registers in turn: a late answer shows up as a swap */
			if (sdio_read_ext(1, 0x8000, &v, 4, 1) != 0 ||
			    sdio_read_ext(1, 0x80fc, &w, 4, 1) != 0) {
				fail++;
				continue;
			}
			if (i == 0) { first = v; second = w; }
			if (v != first || w != second || (v & 0xffff) != 0x4345) {
				if (bad < 5) printf("  read %d: %08x %08x\n", i, v, w);
				bad++;
			}
		}
		printf("%d reads of chip ID and EROM pointer at %u Hz%s: %08x %08x, %d wrong, %d failed, %u ms\n",
		    stress, hz, sdhc_1v8 ? ", 1.8 V signalling" : "", first, second, bad, fail,
		    (unsigned)(sdhc_now_ms() - t0));
		sdhc_fini();
		return (bad || fail) ? EXIT_FAILURE : EXIT_SUCCESS;
	}

	bwfm->sc_buscore_ops = &bwfm_sdio_buscore_ops;
	if (bwfm_chip_attach(bwfm) != 0) {
		printf("cannot attach chip\n");
		return EXIT_FAILURE;
	}
	printf("chip %s rev %u, RAM %u bytes at 0x%08x, PMU rev %u\n", bwfm->sc_chip.ch_name,
	    bwfm->sc_chip.ch_chiprev, bwfm->sc_chip.ch_ramsize, bwfm->sc_chip.ch_rambase,
	    bwfm->sc_chip.ch_pmurev);
	LIST_FOREACH(core, &bwfm->sc_chip.ch_list, co_link)
		printf("  core 0x%03x rev %-2u base 0x%08x wrap 0x%08x\n",
		    core->co_id, core->co_rev, core->co_base, core->co_wrapbase);

	sc->sc_cc = bwfm_chip_get_core(bwfm, BWFM_AGENT_CORE_CHIPCOMMON);
	core = bwfm_chip_get_core(bwfm, BWFM_AGENT_CORE_SDIO_DEV);
	if (sc->sc_cc == NULL || core == NULL) {
		printf("cannot find the chipcommon or SDIO core\n");
		return EXIT_FAILURE;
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
	sc->sc_alp_only = true;
	if (bwfm_sdio_load_microcode(sc, ucode, ucsize, nvram, nvsize) != 0) {
		printf("could not load the firmware\n");
		return EXIT_FAILURE;
	}
	sc->sc_alp_only = false;

	(void)usleep(50000);
	bwfm_sdio_clkctl(sc, CLK_AVAIL);
	if (sc->sc_clkstate != CLK_AVAIL) {
		printf("no HT clock: the firmware did not start\n");
		sc->sc_alp_only = true;
		bwfm_sdio_clkctl(sc, CLK_AVAIL);
		bwfm_sdio_console(sc);
		return EXIT_FAILURE;
	}
	printf("HT clock available: the firmware is running\n");

	clk = bwfm_sdio_read_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR);
	bwfm_sdio_write_1(sc, BWFM_SDIO_FUNC1_CHIPCLKCSR,
	    clk | BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HT);

	bwfm_sdio_dev_write(sc, SDPCMD_TOSBMAILBOXDATA,
	    SDPCM_PROT_VERSION << SDPCM_PROT_VERSION_SHIFT);
	if (sdio_function_enable(2) != 0) {
		printf("cannot enable function 2 (the firmware's data channel)\n");
		bwfm_sdio_console(sc);
		return EXIT_FAILURE;
	}
	printf("function 2 ready: the firmware accepts frames\n");

	bwfm_sdio_dev_write(sc, SDPCMD_HOSTINTMASK,
	    SDPCMD_INTSTATUS_HMB_SW_MASK | SDPCMD_INTSTATUS_CHIPACTIVE);
	bwfm_sdio_write_1(sc, BWFM_SDIO_WATERMARK, 8);
	printf("SDIO core int status %08x\n", bwfm_sdio_dev_read(sc, BWFM_SDPCMD_INTSTATUS));

	(void)usleep(200000);
	if (bwfm_debug)
		bwfm_sdio_console(sc);
	if (bwfm_talk(sc, dir, scan) != 0) {
		bwfm_sdio_console(sc);
		return EXIT_FAILURE;
	}
	if (bwfm_debug)
		bwfm_sdio_console(sc);
	return EXIT_SUCCESS;
}
