/*
 * DesignWare SSI (DW_apb_ssi) SPI controller of the Raspberry Pi 5's RP1,
 * for the SDP 7.1 spi-master framework.
 *
 * The SDP 8.0 BSP has a driver for this controller, but for the io-spi
 * framework, which SDP 7.1 does not have (src/hardware/spi, not built).
 * This one is written for spi-master; the register use follows that driver
 * and Linux's spi-dw-core.c.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <string.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/slog.h>
#include <sys/slogcodes.h>
#include <hw/inout.h>
#include <hw/spi-master.h>

#define DWC_SPI0_BASE           0x1f00050000ULL
#define DWC_SPI_REGLEN          0x100U
#define DWC_SPI_INPUT_CLOCK     200000000U
#define DWC_NUM_DEVS            2U

#define DW_SPI_CTRLR0           0x00
#define DW_SPI_CTRLR1           0x04
#define DW_SPI_SSIENR           0x08
#define DW_SPI_SER              0x10
#define DW_SPI_BAUDR            0x14
#define DW_SPI_TXFTLR           0x18
#define DW_SPI_RXFTLR           0x1c
#define DW_SPI_TXFLR            0x20
#define DW_SPI_RXFLR            0x24
#define DW_SPI_SR               0x28
#define DW_SPI_IMR              0x2c
#define DW_SPI_ICR              0x48
#define DW_SPI_VERSION          0x5c
#define DW_SPI_DR               0x60

#define CTRLR0_DFS_MASK         0x0000000fU     /* frame size - 1, controllers up to 16 bits */
#define CTRLR0_SCPH             (1U << 6)
#define CTRLR0_SCPOL            (1U << 7)
#define CTRLR0_TMOD_MASK        (3U << 8)       /* 0: transmit and receive */
#define CTRLR0_SRL              (1U << 11)      /* shift register loop: test mode */
#define CTRLR0_DFS32_SHIFT      16
#define CTRLR0_DFS32_MASK       (0x1fU << CTRLR0_DFS32_SHIFT)

#define SR_BUSY                 (1U << 0)

#define slog_err(...)   (void)slogf(_SLOG_SETCODE(_SLOGC_CHAR, 0), _SLOG_ERROR, __VA_ARGS__)
#define slog_info(...)  (void)slogf(_SLOG_SETCODE(_SLOGC_CHAR, 0), _SLOG_INFO, __VA_ARGS__)

typedef struct {
    SPIDEV          spi;        /* has to be first: spi-master's own data */
    uint64_t        pbase;
    uintptr_t       vbase;
    uint32_t        clock;
    uint32_t        fifo_len;
    bool            dfs32;      /* frame size field is 5 bits at bit 16 */
    bool            loopback;
    bool            verbose;
} dwc_spi_t;

static void *dwcspi_init(void *hdl, char *options);
static void dwcspi_dinit(void *hdl);
static int dwcspi_drvinfo(void *hdl, spi_drvinfo_t *info);
static int dwcspi_devinfo(void *hdl, uint32_t device, spi_devinfo_t *info);
static int dwcspi_setcfg(void *hdl, uint16_t device, spi_cfg_t *cfg);
static void *dwcspi_xfer(void *hdl, uint32_t device, uint8_t *buf, int *len);

spi_funcs_t spi_drv_entry = {
    sizeof(spi_funcs_t),
    dwcspi_init,
    dwcspi_dinit,
    dwcspi_drvinfo,
    dwcspi_devinfo,
    dwcspi_setcfg,
    dwcspi_xfer,
    NULL                        /* no DMA transfers */
};

static spi_devinfo_t devlist[DWC_NUM_DEVS] = {
    { 0x00, "SPI-DEV0", { 8 | SPI_MODE_BODER_MSB, 1000000 } },     /* chip select 0 */
    { 0x01, "SPI-DEV1", { 8 | SPI_MODE_BODER_MSB, 1000000 } },     /* chip select 1 */
};

static uint64_t now_us(void)
{
    struct timespec ts;

    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return ((uint64_t)ts.tv_sec * 1000000U) + ((uint64_t)ts.tv_nsec / 1000U);
}

static int dwcspi_options(dwc_spi_t *dev, char *optstring)
{
    static char *opts[] = { "base", "clock", "loopback", "verbose", NULL };
    char *options, *freeptr, *value;

    if (optstring == NULL) {
        return 0;
    }
    freeptr = options = strdup(optstring);
    if (options == NULL) {
        return -1;
    }
    while (*options != '\0') {
        switch (getsubopt(&options, opts, &value)) {
        case 0:
            if (value != NULL) dev->pbase = strtoull(value, NULL, 0);
            break;
        case 1:
            if (value != NULL) dev->clock = (uint32_t)strtoul(value, NULL, 0);
            break;
        case 2:
            dev->loopback = true;
            break;
        case 3:
            dev->verbose = true;
            break;
        default:
            break;      /* not ours */
        }
    }
    free(freeptr);
    return 0;
}

/* Bits per word of a device, 0 if the controller cannot do it */
static unsigned dwcspi_bits(const dwc_spi_t *dev, const spi_cfg_t *cfg)
{
    const unsigned bits = cfg->mode & SPI_MODE_CHAR_LEN_MASK;

    if ((bits < 4U) || (bits > (dev->dfs32 ? 32U : 16U))) {
        return 0;
    }
    return bits;
}

static void *dwcspi_init(void *hdl, char *options)
{
    dwc_spi_t   *dev;
    uint32_t    fifo;

    dev = calloc(1, sizeof(*dev));
    if (dev == NULL) {
        return NULL;
    }
    dev->pbase = DWC_SPI0_BASE;
    dev->clock = DWC_SPI_INPUT_CLOCK;

    if (dwcspi_options(dev, options) != 0) {
        goto fail;
    }
    if (ThreadCtl(_NTO_TCTL_IO, 0) == -1) {
        slog_err("spi-dwc: ThreadCtl: %s", strerror(errno));
        goto fail;
    }
    dev->vbase = mmap_device_io(DWC_SPI_REGLEN, dev->pbase);
    if (dev->vbase == (uintptr_t)MAP_FAILED) {
        slog_err("spi-dwc: cannot map the registers at 0x%llx", (unsigned long long)dev->pbase);
        goto fail;
    }

    out32(dev->vbase + DW_SPI_SSIENR, 0);
    out32(dev->vbase + DW_SPI_IMR, 0);
    out32(dev->vbase + DW_SPI_SER, 0);

    /* 32-bit controllers keep the frame size in a second field */
    out32(dev->vbase + DW_SPI_CTRLR0, 0xffffffffU);
    dev->dfs32 = (in32(dev->vbase + DW_SPI_CTRLR0) & CTRLR0_DFS32_MASK) != 0U;
    out32(dev->vbase + DW_SPI_CTRLR0, 0);

    /* FIFO depth: the largest threshold the register keeps, plus one */
    for (fifo = 1; fifo < 256U; fifo++) {
        out32(dev->vbase + DW_SPI_TXFTLR, fifo);
        if (in32(dev->vbase + DW_SPI_TXFTLR) != fifo) {
            break;
        }
    }
    out32(dev->vbase + DW_SPI_TXFTLR, 0);
    dev->fifo_len = (fifo == 1U) ? 0U : fifo;
    if (dev->fifo_len == 0U) {
        slog_err("spi-dwc: no DesignWare SSI controller at 0x%llx (version register %08x)",
                 (unsigned long long)dev->pbase, in32(dev->vbase + DW_SPI_VERSION));
        (void)munmap_device_io(dev->vbase, DWC_SPI_REGLEN);
        goto fail;
    }

    slog_info("spi-dwc: controller at 0x%llx, version %08x, FIFO %u, up to %u bits%s",
              (unsigned long long)dev->pbase, in32(dev->vbase + DW_SPI_VERSION), dev->fifo_len,
              dev->dfs32 ? 32U : 16U, dev->loopback ? ", loopback" : "");

    dev->spi.hdl = hdl;
    return dev;

fail:
    free(dev);
    return NULL;
}

static void dwcspi_dinit(void *hdl)
{
    dwc_spi_t *dev = hdl;

    out32(dev->vbase + DW_SPI_SER, 0);
    out32(dev->vbase + DW_SPI_SSIENR, 0);
    (void)munmap_device_io(dev->vbase, DWC_SPI_REGLEN);
    free(dev);
}

static int dwcspi_drvinfo(void *hdl, spi_drvinfo_t *info)
{
    info->version = (SPI_VERSION_MAJOR << SPI_VERMAJOR_SHIFT) |
                    (SPI_VERSION_MINOR << SPI_VERMINOR_SHIFT) |
                    (SPI_REVISION << SPI_VERREV_SHIFT);
    (void)strcpy(info->name, "DesignWare SSI");
    info->feature = 0;
    return EOK;
}

static int dwcspi_devinfo(void *hdl, uint32_t device, spi_devinfo_t *info)
{
    const uint32_t id = device & SPI_DEV_ID_MASK;

    if (id >= DWC_NUM_DEVS) {
        return EINVAL;
    }
    (void)memcpy(info, &devlist[id], sizeof(*info));
    return EOK;
}

static int dwcspi_setcfg(void *hdl, uint16_t device, spi_cfg_t *cfg)
{
    dwc_spi_t       *dev = hdl;
    const uint16_t  id = device & SPI_DEV_ID_MASK;

    if (id >= DWC_NUM_DEVS) {
        return EINVAL;
    }
    if ((dwcspi_bits(dev, cfg) == 0U) || (cfg->clock_rate == 0U) ||
        ((cfg->mode & SPI_MODE_BODER_MSB) == 0U) ||     /* the controller shifts MSB first */
        ((cfg->mode & SPI_MODE_CSPOL_HIGH) != 0U)) {    /* and its chip select is active low */
        return EINVAL;
    }
    (void)memcpy(&devlist[id].cfg, cfg, sizeof(*cfg));
    return EOK;
}

static uint32_t get_word(const uint8_t *buf, unsigned n, unsigned bytes)
{
    switch (bytes) {
    case 1:  return buf[n];
    case 2:  return *(const uint16_t *)(const void *)&buf[n * 2U];
    default: return *(const uint32_t *)(const void *)&buf[n * 4U];
    }
}

static void put_word(uint8_t *buf, unsigned n, unsigned bytes, uint32_t val)
{
    switch (bytes) {
    case 1:  buf[n] = (uint8_t)val; break;
    case 2:  *(uint16_t *)(void *)&buf[n * 2U] = (uint16_t)val; break;
    default: *(uint32_t *)(void *)&buf[n * 4U] = val; break;
    }
}

/*
 * Exchange *len bytes in buf, in place. The controller drives the chip
 * select itself: low from the first word until its transmit FIFO runs
 * empty. So the FIFO is loaded before the chip select is enabled, and kept
 * fed until the last word.
 */
static void *dwcspi_xfer(void *hdl, uint32_t device, uint8_t *buf, int *len)
{
    dwc_spi_t           *dev = hdl;
    const uintptr_t     base = dev->vbase;
    const uint32_t      id = device & SPI_DEV_ID_MASK;
    const spi_cfg_t     *cfg;
    unsigned            bits, bytes, words, sent = 0, got = 0;
    uint32_t            ctrl, div;
    uint64_t            deadline;
    bool                selected = false;

    if ((id >= DWC_NUM_DEVS) || (*len <= 0)) {
        *len = -1;
        return buf;
    }
    cfg = &devlist[id].cfg;
    bits = dwcspi_bits(dev, cfg);
    bytes = (bits <= 8U) ? 1U : ((bits <= 16U) ? 2U : 4U);
    if ((bits == 0U) || (((unsigned)*len % bytes) != 0U)) {
        *len = -1;
        return buf;
    }
    words = (unsigned)*len / bytes;

    /* SCLK = clock / divider, divider even, 2 to 65534: never faster than asked */
    div = (dev->clock + cfg->clock_rate - 1U) / cfg->clock_rate;
    div = (div + 1U) & ~1U;
    if (div < 2U) div = 2U;
    if (div > 0xfffeU) div = 0xfffeU;

    ctrl = dev->dfs32 ? ((bits - 1U) << CTRLR0_DFS32_SHIFT) : ((bits - 1U) & CTRLR0_DFS_MASK);
    if (cfg->mode & SPI_MODE_CKPOL_HIGH)    ctrl |= CTRLR0_SCPOL;
    if (cfg->mode & SPI_MODE_CKPHASE_HALF)  ctrl |= CTRLR0_SCPH;
    if (dev->loopback)                      ctrl |= CTRLR0_SRL;

    out32(base + DW_SPI_SSIENR, 0);         /* also empties both FIFOs */
    out32(base + DW_SPI_CTRLR0, ctrl);
    out32(base + DW_SPI_BAUDR, div);
    out32(base + DW_SPI_IMR, 0);
    out32(base + DW_SPI_SER, 0);
    out32(base + DW_SPI_SSIENR, 1);

    /* generous: ten times the transfer, at least 100 ms */
    deadline = now_us() + 100000U +
               (10ULL * words * bits * 1000000ULL * div) / dev->clock;

    while (got < words) {
        /* what the transmit FIFO takes, without the answers overrunning the receive FIFO */
        unsigned room = dev->fifo_len - in32(base + DW_SPI_TXFLR);
        const unsigned gap = dev->fifo_len - (sent - got);

        if (room > gap) room = gap;
        while ((room > 0U) && (sent < words)) {
            out32(base + DW_SPI_DR, get_word(buf, sent, bytes));
            sent++;
            room--;
        }
        if (!selected) {
            out32(base + DW_SPI_SER, 1U << id);     /* chip select down, clock starts */
            selected = true;
        }
        while ((got < sent) && (in32(base + DW_SPI_RXFLR) != 0U)) {
            put_word(buf, got, bytes, in32(base + DW_SPI_DR));
            got++;
        }
        if (now_us() > deadline) {
            slog_err("spi-dwc: transfer timed out, %u of %u words, status %02x",
                     got, words, in32(base + DW_SPI_SR));
            break;
        }
    }
    while ((in32(base + DW_SPI_SR) & SR_BUSY) && (now_us() <= deadline)) {
        /* the last word is still on the wire */
    }

    out32(base + DW_SPI_SER, 0);
    out32(base + DW_SPI_SSIENR, 0);

    if (dev->verbose) {
        slog_info("spi-dwc: device %u, %u words of %u bits at %u Hz: %s",
                  id, words, bits, dev->clock / div, (got == words) ? "done" : "FAILED");
    }
    *len = (got == words) ? (int)(got * bytes) : -1;
    return buf;
}
