/*
 * Polled SDIO host for the BCM2712 "sdio2" SDHCI controller at 0x1001100000
 * (Linux: brcm,bcm2712-sdhci; configuration block at +0x400).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <hw/inout.h>
#include <pthread.h>
#include "sdhc.h"

#define SDIO2_BASE          0x1001100000ULL
#define SDIO2_SIZE          0x1000U
#define CFG_OFF             0x400U
#define CFG_CTRL_CD_TEST_EN  0x80000000U
#define CFG_CTRL_CD_TEST_LEV 0x40000000U

#define SDH_BLKSZ           0x04
#define SDH_BLKCNT          0x06
#define SDH_ARG             0x08
#define SDH_XFER            0x0c
#define SDH_CMD             0x0e
#define SDH_RESP            0x10
#define SDH_DATA            0x20
#define SDH_PSTATE          0x24
#define SDH_HCTL            0x28
#define SDH_PWR             0x29
#define SDH_CLK             0x2c
#define SDH_TMO             0x2e
#define SDH_RST             0x2f
#define SDH_IS              0x30
#define SDH_IE              0x34
#define SDH_ISE             0x38
#define SDH_HCTL2           0x3e
#define SDH_CAP             0x40

#define IS_CMD_DONE         0x00000001U
#define IS_XFER_DONE        0x00000002U
#define IS_BUF_WR           0x00000010U
#define IS_BUF_RD           0x00000020U
#define IS_ERR              0x00008000U

#define SDH_ADMA_ES         0x54
#define SDH_ADMA_ADDR       0x58

#define XFER_DMA            0x0001U
#define XFER_BLKCNT_EN      0x0002U
#define XFER_READ           0x0010U
#define XFER_MULTI          0x0020U

#define RSP_NONE            0x00U
#define RSP_R4              0x02U
#define RSP_R1              0x1aU
#define RSP_R1B             0x1bU
#define CMD_DATA            0x20U

#define SDIO_MAX_FN         8

#define HCTL_4BIT           0x02U
#define HCTL_HISPD          0x04U
#define HCTL_ADMA64         0x18U

#define ADMA2_VALID         0x0001U
#define ADMA2_END           0x0002U
#define ADMA2_TRAN          0x0020U

struct adma64_desc {
    uint16_t    attr;
    uint16_t    len;
    uint32_t    addr_lo;
    uint32_t    addr_hi;
};

#define DMA_BUF_SIZE        0x10000U        /* one descriptor's worth */
#define DMA_AREA_SIZE       (DMA_BUF_SIZE + 0x1000U)

static uint8_t              *dma_buf;       /* physically contiguous, uncached */
static uint64_t             dma_buf_phys;
static struct adma64_desc   *dma_desc;
static uint64_t             dma_desc_phys;

int sdhc_verbose;
int sdhc_1v8;

static uintptr_t    sdh = (uintptr_t)MAP_FAILED;
static uint32_t     baseclk;
static unsigned     blklen[SDIO_MAX_FN];

uint64_t sdhc_now_ms(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return ((uint64_t)ts.tv_sec * 1000U) + ((uint64_t)ts.tv_nsec / 1000000U);
}

static uint32_t wait_is(uint32_t bits, unsigned ms)
{
    uint64_t end = sdhc_now_ms() + ms;
    uint32_t is;
    do {
        is = in32(sdh + SDH_IS);
    } while (((is & bits) == 0) && (sdhc_now_ms() < end));
    return is;
}

static int sd_reset(uint8_t mask)
{
    uint64_t end = sdhc_now_ms() + 100;
    out8(sdh + SDH_RST, mask);
    while (in8(sdh + SDH_RST) & mask) {
        if (sdhc_now_ms() > end) return -1;
    }
    return 0;
}

static int sd_clock(uint32_t hz)
{
    uint32_t div = 0;
    if (hz < baseclk) {
        div = (baseclk + (2U * hz) - 1U) / (2U * hz);
        if (div > 1023U) div = 1023U;
    }
    out16(sdh + SDH_CLK, 0);
    uint16_t v = (uint16_t)(((div & 0xffU) << 8) | ((div >> 8) << 6) | 1U);
    out16(sdh + SDH_CLK, v);
    uint64_t end = sdhc_now_ms() + 100;
    while (!(in16(sdh + SDH_CLK) & 2U)) {
        if (sdhc_now_ms() > end) {
            printf("sdhc: internal clock did not become stable\n");
            return -1;
        }
    }
    out16(sdh + SDH_CLK, v | 4U);
    if (sdhc_verbose) printf("sdhc: clock divider %u = %u Hz\n", div, div ? baseclk / (2U * div) : baseclk);
    return 0;
}

static void sd_recover(void)
{
    (void)sd_reset(0x06);
    out32(sdh + SDH_IS, 0xffffffffU);
}

/*
 * One command. With buf: nblk blocks of blksz bytes are read or written
 * through the data port.
 */
static int sd_cmd1(unsigned idx, uint32_t arg, unsigned flags, uint32_t *resp,
                   uint8_t *buf, unsigned blksz, unsigned nblk, int write);

/* The host has one set of registers and one DMA buffer: one command at a time. */
static volatile unsigned sd_in_cmd;
unsigned long sdhc_concurrent, sdhc_empty_reads;

static int sd_cmd(unsigned idx, uint32_t arg, unsigned flags, uint32_t *resp,
                  uint8_t *buf, unsigned blksz, unsigned nblk, int write)
{
    int ret;

    if (__sync_fetch_and_add(&sd_in_cmd, 1) != 0) {
        if (sdhc_concurrent++ < 10)
            printf("sdhc: CMD%u arg %08x started while another command runs (thread %d)\n",
                   idx, arg, (int)pthread_self());
    }
    ret = sd_cmd1(idx, arg, flags, resp, buf, blksz, nblk, write);
    (void)__sync_fetch_and_sub(&sd_in_cmd, 1);
    return ret;
}

static int sd_cmd1(unsigned idx, uint32_t arg, unsigned flags, uint32_t *resp,
                   uint8_t *buf, unsigned blksz, unsigned nblk, int write)
{
    uint32_t is;
    uint64_t end = sdhc_now_ms() + 100;

    while (in32(sdh + SDH_PSTATE) & (buf ? 3U : 1U)) {
        if (sdhc_now_ms() > end) {
            sd_recover();
            break;
        }
    }
    out32(sdh + SDH_IS, 0xffffffffU);
    if (buf) {
        /*
         * Data goes by ADMA2. (Polled reads of the data port do not work on
         * this controller: every word read was the one received before it.)
         */
        uint16_t xfer = (write ? 0 : XFER_READ) | XFER_DMA;
        size_t   len = (size_t)blksz * nblk;
        if (len > DMA_BUF_SIZE) {
            printf("sdhc: transfer of %zu bytes is too large\n", len);
            return -1;
        }
        if (write) memcpy(dma_buf, buf, len);
        else memset(dma_buf, 0xa5, len);            /* never hand out what an earlier transfer left */
        dma_desc->attr = ADMA2_VALID | ADMA2_END | ADMA2_TRAN;
        dma_desc->len = (uint16_t)len;              /* 0 means 65536 */
        dma_desc->addr_lo = (uint32_t)dma_buf_phys;
        dma_desc->addr_hi = (uint32_t)(dma_buf_phys >> 32);
        out32(sdh + SDH_ADMA_ADDR, (uint32_t)dma_desc_phys);
        out32(sdh + SDH_ADMA_ADDR + 4, (uint32_t)(dma_desc_phys >> 32));
        if (nblk > 1) xfer |= XFER_MULTI | XFER_BLKCNT_EN;
        out16(sdh + SDH_BLKSZ, (uint16_t)blksz);
        out16(sdh + SDH_BLKCNT, (uint16_t)nblk);
        out16(sdh + SDH_XFER, xfer);
        flags |= CMD_DATA;
    }
    else {
        out16(sdh + SDH_XFER, 0);
    }
    out32(sdh + SDH_ARG, arg);
    out16(sdh + SDH_CMD, (uint16_t)((idx << 8) | flags));

    is = wait_is(IS_ERR | IS_CMD_DONE, 200);
    if ((is & IS_ERR) || !(is & IS_CMD_DONE)) {
        if (sdhc_verbose) printf("sdhc: CMD%u arg %08x failed, int status %08x\n", idx, arg, is);
        sd_recover();
        return -1;
    }
    out32(sdh + SDH_IS, IS_CMD_DONE);
    uint32_t r = in32(sdh + SDH_RESP);
    if (resp) *resp = r;
    if (sdhc_verbose > 1) printf("sdhc: CMD%u arg %08x -> %08x\n", idx, arg, r);
    if ((idx == 52 || idx == 53) && (r & 0xcb00U)) {
        /* R5 flags: COM_CRC_ERROR, ILLEGAL_COMMAND, ERROR, FUNCTION_NUMBER, OUT_OF_RANGE */
        if (sdhc_verbose) printf("sdhc: CMD%u arg %08x: card reports error, R5 %08x\n", idx, arg, r);
        if (buf) sd_recover();
        return -1;
    }

    if (buf) {
        is = wait_is(IS_ERR | IS_XFER_DONE, 2000);
        if ((is & IS_ERR) || !(is & IS_XFER_DONE)) {
            printf("sdhc: CMD%u arg %08x: data transfer failed, int status %08x, ADMA error %02x, present state %08x\n",
                   idx, arg, is, in8(sdh + SDH_ADMA_ES), in32(sdh + SDH_PSTATE));
            sd_recover();
            return -1;
        }
        if (!write) {
            size_t n = (size_t)blksz * nblk, i;
            for (i = 0; i < n && dma_buf[i] == 0xa5; i++)
                ;
            if (i == n && n >= 4) {
                /* still what was put there before the transfer: nothing arrived */
                if (sdhc_empty_reads++ < 10)
                    printf("sdhc: CMD%u arg %08x: complete, but no data in the buffer "
                           "(int status %08x, present state %08x, ADMA error %02x)\n",
                           idx, arg, is, in32(sdh + SDH_PSTATE), in8(sdh + SDH_ADMA_ES));
                out32(sdh + SDH_IS, 0xffffffffU);
                return -1;
            }
            memcpy(buf, dma_buf, n);
        }
    }
    out32(sdh + SDH_IS, 0xffffffffU);
    return 0;
}

int sdio_read_1(unsigned fn, uint32_t addr, uint8_t *val)
{
    uint32_t r;
    if (sd_cmd(52, (fn << 28) | ((addr & 0x1ffffU) << 9), RSP_R1, &r, NULL, 0, 0, 0) != 0) return -1;
    *val = (uint8_t)r;
    return 0;
}

int sdio_write_1(unsigned fn, uint32_t addr, uint8_t val)
{
    return sd_cmd(52, 0x80000000U | (fn << 28) | ((addr & 0x1ffffU) << 9) | val, RSP_R1, NULL, NULL, 0, 0, 0);
}

int sdio_set_blocklen(unsigned fn, unsigned len)
{
    if (fn >= SDIO_MAX_FN) return -1;
    if (sdio_write_1(0, (fn * 0x100U) + 0x10U, (uint8_t)len) != 0 ||
        sdio_write_1(0, (fn * 0x100U) + 0x11U, (uint8_t)(len >> 8)) != 0) {
        return -1;
    }
    blklen[fn] = len;
    return 0;
}

int sdio_function_enable(unsigned fn)
{
    uint8_t v;
    if (sdio_read_1(0, 0x02, &v) != 0) return -1;
    if (sdio_write_1(0, 0x02, v | (uint8_t)(1U << fn)) != 0) return -1;
    uint64_t end = sdhc_now_ms() + 3000;
    do {
        if (sdio_read_1(0, 0x03, &v) == 0 && (v & (1U << fn))) return 0;
        (void)usleep(2000);
    } while (sdhc_now_ms() < end);
    return -1;
}

int sdio_function_disable(unsigned fn)
{
    uint8_t v;
    if (sdio_read_1(0, 0x02, &v) != 0) return -1;
    return sdio_write_1(0, 0x02, v & (uint8_t)~(1U << fn));
}

static int sdio_rw_ext(unsigned fn, uint32_t addr, uint8_t *buf, size_t len, int incr, int write)
{
    uint32_t base = (write ? 0x80000000U : 0U) | (fn << 28) | (incr ? (1U << 26) : 0U);
    unsigned bl = (fn < SDIO_MAX_FN) ? blklen[fn] : 0;
    int      retries = 0;

    while (len > 0) {
        unsigned n;
        int err;
        if (bl != 0 && len >= bl) {
            unsigned nblk = (unsigned)(len / bl);
            if (nblk > 511U) nblk = 511U;
            if (nblk > (DMA_BUF_SIZE / 2U) / bl) nblk = (DMA_BUF_SIZE / 2U) / bl;
            n = nblk * bl;
            err = sd_cmd(53, base | (1U << 27) | ((addr & 0x1ffffU) << 9) | nblk, RSP_R1, NULL, buf, bl, nblk, write);
        }
        else {
            n = (unsigned)((len > 512U) ? 512U : len);
            if (bl != 0 && n > bl) n = bl;
            err = sd_cmd(53, base | ((addr & 0x1ffffU) << 9) | (n & 0x1ffU), RSP_R1, NULL, buf, n, 1, write);
        }
        if (err != 0) {
            /*
             * The card may still hold the data of the broken transfer and
             * would hand it out on the next one: I/O abort for this function.
             */
            (void)sdio_write_1(0, 0x06, (uint8_t)fn);
            if (fn == 1 && ++retries <= 2) {
                if (sdhc_verbose) printf("sdhc: function 1 transfer at %05x aborted, trying again\n", addr);
                continue;                           /* registers and RAM can be accessed again */
            }
            return -1;
        }
        buf += n;
        len -= n;
        if (incr) addr += n;
    }
    return 0;
}

int sdio_read_ext(unsigned fn, uint32_t addr, void *buf, size_t len, int incr)
{
    return sdio_rw_ext(fn, addr, buf, len, incr, 0);
}

int sdio_write_ext(unsigned fn, uint32_t addr, const void *buf, size_t len, int incr)
{
    return sdio_rw_ext(fn, addr, (uint8_t *)(uintptr_t)buf, len, incr, 1);
}

int sdhc_init(uint32_t hz)
{
    uint32_t r, ocr = 0;
    uint8_t  v;

    if (ThreadCtl(_NTO_TCTL_IO, 0) == -1) {
        perror("ThreadCtl");
        return -1;
    }
    sdh = (uintptr_t)mmap_device_memory(NULL, SDIO2_SIZE, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, SDIO2_BASE);
    if (sdh == (uintptr_t)MAP_FAILED) {
        perror("mmap");
        return -1;
    }
    if (dma_buf == NULL) {
        off64_t phys;
        size_t  clen;
        void    *p = mmap(NULL, DMA_AREA_SIZE, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                          MAP_PHYS | MAP_ANON | MAP_PRIVATE, NOFD, 0);
        if (p == MAP_FAILED || mem_offset64(p, NOFD, DMA_AREA_SIZE, &phys, &clen) == -1 || clen < DMA_AREA_SIZE) {
            printf("sdhc: cannot get DMA memory: %s\n", strerror(errno));
            return -1;
        }
        dma_buf = p;
        dma_buf_phys = (uint64_t)phys;
        dma_desc = (struct adma64_desc *)(dma_buf + DMA_BUF_SIZE);
        dma_desc_phys = dma_buf_phys + DMA_BUF_SIZE;
        if (sdhc_verbose) printf("sdhc: DMA buffer at physical %llx\n", (unsigned long long)dma_buf_phys);
    }
    baseclk = ((in32(sdh + SDH_CAP) >> 8) & 0xffU) * 1000000U;
    if (baseclk == 0) {
        printf("sdhc: no base clock in the capabilities\n");
        return -1;
    }
    /* soldered chip: force "card present", as Linux does for non-removable */
    r = in32(sdh + CFG_OFF);
    out32(sdh + CFG_OFF, (r & ~CFG_CTRL_CD_TEST_LEV) | CFG_CTRL_CD_TEST_EN);

    if (sd_reset(0x01) != 0) {
        printf("sdhc: controller reset timed out\n");
        return -1;
    }
    out32(sdh + SDH_IE, 0x03ff00ffU);
    out32(sdh + SDH_ISE, 0);
    out8(sdh + SDH_TMO, 0x0e);
    out8(sdh + SDH_HCTL, HCTL_ADMA64);
    if (sdhc_1v8) {
        out8(sdh + SDH_PWR, 0x0b);                              /* 1.8 V, bus power on */
        out16(sdh + SDH_HCTL2, in16(sdh + SDH_HCTL2) | 0x0008U); /* 1.8 V signalling */
    }
    else {
        out8(sdh + SDH_PWR, 0x0f);
    }
    if (sd_clock(400000) != 0) return -1;
    (void)usleep(20000);

    /* I/O reset in case the card is still selected from an earlier run */
    (void)sd_cmd(52, 0x80000000U | (0x06U << 9) | 0x08U, RSP_R1, NULL, NULL, 0, 0, 0);
    (void)usleep(2000);
    (void)sd_cmd(0, 0, RSP_NONE, NULL, NULL, 0, 0, 0);
    (void)usleep(2000);
    if (sd_cmd(5, 0, RSP_R4, &ocr, NULL, 0, 0, 0) != 0) {
        printf("sdhc: no SDIO card (is WL_ON, GPIO 28, high and are GPIO 30-35 on their SD2 function?)\n");
        return -1;
    }
    r = 0;
    for (int i = 0; i < 100 && !(r & 0x80000000U); i++) {
        if (sd_cmd(5, ocr & 0x00ff8000U, RSP_R4, &r, NULL, 0, 0, 0) != 0) return -1;
        if (!(r & 0x80000000U)) (void)usleep(10000);
    }
    if (!(r & 0x80000000U)) {
        printf("sdhc: card not ready, OCR %08x\n", r);
        return -1;
    }
    if (sd_cmd(3, 0, RSP_R1, &r, NULL, 0, 0, 0) != 0) return -1;
    if (sd_cmd(7, r & 0xffff0000U, RSP_R1B, NULL, NULL, 0, 0, 0) != 0) return -1;

    /* 4-bit bus (data reads were unreliable on a 1-bit bus) */
    if (sdio_read_1(0, 0x07, &v) != 0 || sdio_write_1(0, 0x07, (uint8_t)((v & ~0x03U) | 0x02U)) != 0) return -1;
    out8(sdh + SDH_HCTL, HCTL_ADMA64 | HCTL_4BIT);

    if (hz > 25000000U) {
        /* high speed: CCCR 0x13 EHS, host control HISPD */
        if (sdio_read_1(0, 0x13, &v) == 0 && (v & 0x01U) && sdio_write_1(0, 0x13, v | 0x02U) == 0) {
            out8(sdh + SDH_HCTL, HCTL_ADMA64 | HCTL_4BIT | HCTL_HISPD);
        }
        else {
            hz = 25000000U;
        }
    }
    memset(blklen, 0, sizeof(blklen));
    return sd_clock(hz);
}

void sdhc_fini(void)
{
    if (sdh != (uintptr_t)MAP_FAILED) {
        out16(sdh + SDH_CLK, 0);
        (void)munmap_device_memory((void *)sdh, SDIO2_SIZE);
        sdh = (uintptr_t)MAP_FAILED;
    }
}
