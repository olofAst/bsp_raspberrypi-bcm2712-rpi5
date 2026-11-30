/*
 * wifi-probe: first step of Wi-Fi support for the Raspberry Pi 5.
 *
 * The CYW43455 sits on the BCM2712's second SDHCI controller (Linux: sdio2,
 * "brcm,bcm2712-sdhci" at 0x1001100000, configuration block at +0x400).
 * This program runs the controller by polling, enumerates the SDIO card
 * and reads the chip's identification through its backplane window.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <hw/inout.h>
#include <time.h>

#define SDIO2_BASE          0x1001100000ULL
#define SDIO2_SIZE          0x1000U
#define CFG_OFF             0x400U

/* SDHCI */
#define SDH_BLKSZ           0x04    /* 16 */
#define SDH_BLKCNT          0x06    /* 16 */
#define SDH_ARG             0x08
#define SDH_XFER            0x0c    /* 16 */
#define SDH_CMD             0x0e    /* 16 */
#define SDH_RESP            0x10
#define SDH_DATA            0x20
#define SDH_PSTATE          0x24
#define SDH_HCTL            0x28    /* 8 */
#define SDH_PWR             0x29    /* 8 */
#define SDH_CLK             0x2c    /* 16 */
#define SDH_TMO             0x2e    /* 8 */
#define SDH_RST             0x2f    /* 8 */
#define SDH_IS              0x30
#define SDH_IE              0x34
#define SDH_ISE             0x38
#define SDH_CAP             0x40
#define SDH_VER             0xfe    /* 16 */

#define IS_CMD_DONE         0x00000001U
#define IS_XFER_DONE        0x00000002U
#define IS_BUF_RD           0x00000020U
#define IS_ERR              0x00008000U

#define RSP_NONE            0x00U
#define RSP_R4              0x02U               /* 48 bit, no CRC/index check */
#define RSP_R1              0x1aU               /* 48 bit + CRC + index */
#define RSP_R1B             0x1bU
#define CMD_DATA            0x20U

/* brcm configuration block */
#define CFG_CTRL            0x00U
#define CFG_CTRL_CD_TEST_EN  0x80000000U
#define CFG_CTRL_CD_TEST_LEV 0x40000000U

static uintptr_t    sdh;
static int          verbose;
static uint32_t     baseclk;

static void msleep(unsigned ms) { (void)usleep(ms * 1000U); }

static uint64_t now_ms(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return ((uint64_t)ts.tv_sec * 1000U) + ((uint64_t)ts.tv_nsec / 1000000U);
}

/* Wait up to ms for one of the bits in the interrupt status register */
static uint32_t wait_is(uint32_t bits, unsigned ms)
{
    uint64_t end = now_ms() + ms;
    uint32_t is;
    do {
        is = in32(sdh + SDH_IS);
    } while (((is & bits) == 0) && (now_ms() < end));
    return is;
}

static int sd_reset(uint8_t mask)
{
    out8(sdh + SDH_RST, mask);
    for (int i = 0; i < 200; i++) {
        if ((in8(sdh + SDH_RST) & mask) == 0) return 0;
        msleep(1);
    }
    return -1;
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
    for (int i = 0; i < 200; i++) {
        if (in16(sdh + SDH_CLK) & 2U) {
            out16(sdh + SDH_CLK, v | 4U);
            if (verbose) printf("clock: divider %u = %u Hz\n", div, div ? baseclk / (2U * div) : baseclk);
            return 0;
        }
        msleep(1);
    }
    printf("internal clock did not become stable\n");
    return -1;
}

/* Send a command; with buf != NULL read len bytes of data (one block). */
static int sd_cmd(unsigned idx, uint32_t arg, unsigned flags, uint32_t *resp, uint8_t *buf, unsigned len)
{
    uint32_t is;
    int i;

    for (i = 0; i < 1000; i++) {
        if ((in32(sdh + SDH_PSTATE) & (buf ? 3U : 1U)) == 0) break;
        usleep(100);
    }
    out32(sdh + SDH_IS, 0xffffffffU);
    if (buf) {
        out16(sdh + SDH_BLKSZ, (uint16_t)len);
        out16(sdh + SDH_BLKCNT, 1);
        out16(sdh + SDH_XFER, 0x0010);      /* read, single block */
        flags |= CMD_DATA;
    }
    else {
        out16(sdh + SDH_XFER, 0);
    }
    out32(sdh + SDH_ARG, arg);
    out16(sdh + SDH_CMD, (uint16_t)((idx << 8) | flags));

    is = wait_is(IS_ERR | IS_CMD_DONE, 200);
    if ((is & IS_ERR) || !(is & IS_CMD_DONE)) {
        if (verbose) printf("  CMD%u arg %08x: failed, int status %08x\n", idx, arg, is);
        (void)sd_reset(0x06);               /* CMD and DAT lines */
        out32(sdh + SDH_IS, 0xffffffffU);
        return -1;
    }
    uint32_t r = in32(sdh + SDH_RESP);
    if (resp) *resp = r;
    if (verbose) printf("  CMD%u arg %08x -> %08x\n", idx, arg, r);

    if (buf) {
        is = wait_is(IS_ERR | IS_BUF_RD, 500);
        if ((is & IS_ERR) || !(is & IS_BUF_RD)) {
            printf("  CMD%u arg %08x: no data, int status %08x, present state %08x\n", idx, arg, is, in32(sdh + SDH_PSTATE));
            (void)sd_reset(0x06);
            out32(sdh + SDH_IS, 0xffffffffU);
            return -1;
        }
        for (unsigned n = 0; n < len; n += 4) {
            uint32_t w = in32(sdh + SDH_DATA);
            for (unsigned b = 0; b < 4 && n + b < len; b++) buf[n + b] = (uint8_t)(w >> (8 * b));
        }
    }
    out32(sdh + SDH_IS, 0xffffffffU);
    return 0;
}

/* CMD52: one register of function fn */
static int io_rd(unsigned fn, uint32_t addr, uint8_t *val)
{
    uint32_t r;
    if (sd_cmd(52, (fn << 28) | (addr << 9), RSP_R1, &r, NULL, 0) != 0) return -1;
    *val = (uint8_t)r;
    return 0;
}

static int io_wr(unsigned fn, uint32_t addr, uint8_t val)
{
    uint32_t r;
    return sd_cmd(52, 0x80000000U | (fn << 28) | (addr << 9) | val, RSP_R1, &r, NULL, 0);
}

/* CMD53: read len bytes from function fn, incrementing address */
static int io_rd_ext(unsigned fn, uint32_t addr, uint8_t *buf, unsigned len)
{
    return sd_cmd(53, (fn << 28) | (1U << 26) | (addr << 9) | len, RSP_R1, NULL, buf, len);
}

/* Read a 32-bit word of the chip's backplane through function 1 */
static int bp_rd32(uint32_t addr, uint32_t *val)
{
    uint8_t b[4];
    if (io_wr(1, 0x1000a, (uint8_t)((addr >> 8) & 0x80U)) != 0 ||
        io_wr(1, 0x1000b, (uint8_t)(addr >> 16)) != 0 ||
        io_wr(1, 0x1000c, (uint8_t)(addr >> 24)) != 0) {
        return -1;
    }
    /* bit 15 of the offset selects 4-byte access */
    if (io_rd_ext(1, (addr & 0x7fffU) | 0x8000U, b, 4) != 0) return -1;
    *val = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    return 0;
}

int main(int argc, char **argv)
{
    int      opt, keep = 0, wide = 1, slow = 0;
    uint32_t r, ocr = 0, rca;
    uint8_t  v = 0, cis[3];

    while ((opt = getopt(argc, argv, "vk1s")) != -1) {
        if (opt == 'v') verbose++;
        else if (opt == 'k') keep = 1;
        else if (opt == '1') wide = 0;
        else if (opt == 's') slow = 1;
        else return EXIT_FAILURE;
    }
    if (ThreadCtl(_NTO_TCTL_IO, 0) == -1) {
        perror("ThreadCtl");
        return EXIT_FAILURE;
    }
    sdh = (uintptr_t)mmap_device_memory(NULL, SDIO2_SIZE, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, SDIO2_BASE);
    if (sdh == (uintptr_t)MAP_FAILED) {
        perror("mmap");
        return EXIT_FAILURE;
    }
    uint32_t cap = in32(sdh + SDH_CAP);
    baseclk = ((cap >> 8) & 0xffU) * 1000000U;
    printf("SDHCI version %04x, capabilities %08x %08x, base clock %u MHz, present state %08x\n",
           in16(sdh + SDH_VER), cap, in32(sdh + SDH_CAP + 4), baseclk / 1000000U, in32(sdh + SDH_PSTATE));
    if (baseclk == 0) {
        printf("no base clock in the capabilities; is this the right controller?\n");
        return EXIT_FAILURE;
    }

    /* The chip is soldered on: force "card present" as Linux does for non-removable */
    r = in32(sdh + CFG_OFF + CFG_CTRL);
    out32(sdh + CFG_OFF + CFG_CTRL, (r & ~CFG_CTRL_CD_TEST_LEV) | CFG_CTRL_CD_TEST_EN);

    if (sd_reset(0x01) != 0) {
        printf("controller reset timed out\n");
        return EXIT_FAILURE;
    }
    out32(sdh + SDH_IE, 0x03ff00ffU);       /* status bits on, */
    out32(sdh + SDH_ISE, 0);                /* no interrupts: polled */
    out8(sdh + SDH_TMO, 0x0e);
    out8(sdh + SDH_HCTL, 0);                /* 1-bit bus */
    out8(sdh + SDH_PWR, 0x0f);              /* 3.3 V, bus power on */
    if (sd_clock(400000) != 0) return EXIT_FAILURE;
    msleep(20);
    printf("present state after setup %08x\n", in32(sdh + SDH_PSTATE));

    /* I/O reset (CCCR 6, RES), in case the card is still selected from an earlier run */
    (void)sd_cmd(52, 0x80000000U | (0x06U << 9) | 0x08U, RSP_R1, NULL, NULL, 0);
    msleep(2);
    (void)sd_cmd(0, 0, RSP_NONE, NULL, NULL, 0);
    msleep(2);
    /* CMD5: is there an SDIO card, and which voltages */
    if (sd_cmd(5, 0, RSP_R4, &ocr, NULL, 0) != 0) {
        printf("no answer to CMD5: no SDIO card. Check WL_ON (GPIO 28 high) and the SD2 pin functions of GPIO 30-35\n");
        return EXIT_FAILURE;
    }
    printf("CMD5: OCR %08x, %u I/O functions\n", ocr, (ocr >> 28) & 7U);
    for (int i = 0; i < 100; i++) {
        if (sd_cmd(5, ocr & 0x00ff8000U, RSP_R4, &r, NULL, 0) != 0) {
            printf("CMD5 with voltage window failed\n");
            return EXIT_FAILURE;
        }
        if (r & 0x80000000U) break;
        msleep(10);
    }
    if (!(r & 0x80000000U)) {
        printf("card never became ready (%08x)\n", r);
        return EXIT_FAILURE;
    }
    if (sd_cmd(3, 0, RSP_R1, &r, NULL, 0) != 0) { printf("CMD3 failed\n"); return EXIT_FAILURE; }
    rca = r & 0xffff0000U;
    if (sd_cmd(7, rca, RSP_R1B, &r, NULL, 0) != 0) { printf("CMD7 failed\n"); return EXIT_FAILURE; }
    printf("card selected, RCA %04x\n", rca >> 16);

    if (io_rd(0, 0x00, &v) == 0) printf("CCCR/SDIO revision %02x\n", v);
    if (io_rd(0, 0x08, &v) == 0) printf("card capability %02x\n", v);
    if (io_rd(0, 0x13, &v) == 0) printf("high-speed register %02x\n", v);

    /* manufacturer ID tuple (0x20) in the common CIS */
    if (io_rd(0, 0x09, &cis[0]) == 0 && io_rd(0, 0x0a, &cis[1]) == 0 && io_rd(0, 0x0b, &cis[2]) == 0) {
        uint32_t p = cis[0] | ((uint32_t)cis[1] << 8) | ((uint32_t)cis[2] << 16);
        for (int n = 0; n < 32 && p != 0; n++) {
            uint8_t code, link, d[4];
            if (io_rd(0, p, &code) != 0 || code == 0xff) break;
            if (io_rd(0, p + 1, &link) != 0) break;
            if (code == 0x20 && link >= 4) {
                for (unsigned i = 0; i < 4; i++) (void)io_rd(0, p + 2 + i, &d[i]);
                printf("SDIO manufacturer %04x, card %04x\n", d[0] | (d[1] << 8), d[2] | (d[3] << 8));
                break;
            }
            p += 2U + link;
        }
    }

    if (!slow) (void)sd_clock(25000000);
    if (wide) {
        /* 4-bit bus: CCCR bus interface control, then the host */
        if (io_wr(0, 0x07, 0x02) != 0) { printf("cannot switch the card to 4-bit\n"); return EXIT_FAILURE; }
        out8(sdh + SDH_HCTL, 0x02);
        printf("4-bit bus\n");
    }

    /* function 1 = backplane access */
    if (io_wr(0, 0x02, 0x02) != 0) { printf("cannot enable function 1\n"); return EXIT_FAILURE; }
    for (int i = 0; i < 100; i++) {
        if (io_rd(0, 0x03, &v) == 0 && (v & 0x02)) break;
        msleep(5);
    }
    printf("function 1 %s\n", (v & 0x02) ? "ready" : "NOT ready");

    /* ask for the ALP clock so the backplane answers */
    (void)io_wr(1, 0x1000e, 0x28);          /* FORCE_HW_CLKREQ_OFF | ALP_AVAIL_REQ */
    for (int i = 0; i < 100; i++) {
        if (io_rd(1, 0x1000e, &v) == 0 && (v & 0x40)) break;    /* ALP_AVAIL */
        msleep(2);
    }
    printf("chip clock CSR %02x (%s)\n", v, (v & 0x40) ? "ALP clock available" : "no ALP clock");
    /* as brcmfmac's buscoreprep: force the ALP clock on, no pull-ups from the chip */
    (void)io_wr(1, 0x1000e, 0x21);          /* FORCE_HW_CLKREQ_OFF | FORCE_ALP */
    msleep(1);
    (void)io_wr(1, 0x1000f, 0x00);

    if (bp_rd32(0x18000000U, &r) != 0) {
        uint8_t b[4] = { 0, 0, 0, 0 };
        printf("CMD53 read of the chip ID register failed, reading it bytewise\n");
        for (unsigned i = 0; i < 4; i++) {
            if (io_rd(1, i, &b[i]) != 0) {
                printf("could not read the chip ID register\n");
                return EXIT_FAILURE;
            }
        }
        r = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    }
    unsigned id = r & 0xffffU;
    printf("chip ID register %08x: chip %x (%u), revision %u, package %u\n",
           r, id, id, (r >> 16) & 0xfU, (r >> 20) & 0xfU);
    if (id == 0x4345U) printf("This is the CYW43455 (BCM4345).\n");

    if (!keep) out16(sdh + SDH_CLK, 0);
    return EXIT_SUCCESS;
}
