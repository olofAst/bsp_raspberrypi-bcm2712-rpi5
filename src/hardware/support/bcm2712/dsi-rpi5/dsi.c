/*
 * DSI display output of the Raspberry Pi 5 for the Raspberry Pi 7" touch display.
 *
 * On the Pi 5 the DSI hosts live in RP1 and have nothing to do with the HDMI
 * pipeline of the BCM2712. Each MIPI connector has three register blocks:
 *   - a pixel DMA that reads a frame buffer from host memory (over PCIe)
 *     and generates the video timing,
 *   - a Synopsys DesignWare MIPI DSI host with its D-PHY,
 *   - a small configuration block that selects DSI or CSI-2.
 * The display itself has a Toshiba TC358762 DSI to parallel RGB bridge, set up
 * with DSI generic writes, and an Atmel microcontroller on I2C (0x45) that
 * switches the supplies, the resets and the backlight.
 *
 * Register layouts, the PHY table and the order of operations follow the
 * hardware as described by the Raspberry Pi Linux drivers (rp1-dsi,
 * tc358762, rpi-panel-attiny-regulator).
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <devctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/neutrino.h>
#include <hw/i2c.h>

#define FB_NAME             "/rpi5-dsi-fb"

/* RP1 as the host sees it (BAR1 at 0x1f_0000_0000) */
#define RP1_BASE            0x1f00000000ULL
#define RP1_CLOCKS          (RP1_BASE + 0x018000U)
#define RP1_CLOCKS_SIZE     0x11000U
#define RP1_MIPI0_DMA       (RP1_BASE + 0x118000U)
#define RP1_MIPI0_HOST      (RP1_BASE + 0x11c000U)
#define RP1_MIPI0_CFG       (RP1_BASE + 0x120000U)
#define RP1_MIPI_STEP       0x018000U           /* MIPI1 = MIPI0 + this */
#define XOSC_HZ             50000000U           /* reference clock of the D-PHY */

/* ---- RP1 clocks ---- */
#define CLK_MIPI0_CFG_CTRL  0x000c4U            /* MIPI1: + 0x10 */
#define CLK_MIPI0_DPI_CTRL  0x04020U            /* MIPI1: + 0x10 */
#define CLK_DIV_INT         0x04U               /* relative to the CTRL register */
#define CLK_DIV_FRAC        0x08U
#define CLK_CTRL_ENABLE     (1U << 11)
#define CLK_CTRL_AUXSRC(n)  ((uint32_t)(n) << 5)
#define CLK_CTRL_AUXSRC_MSK CLK_CTRL_AUXSRC(0x1f)
#define DPI_AUXSRC_BYTECLK  3U                  /* the DSI byte clock of the same connector */

/* ---- MIPI configuration block ---- */
#define MIPICFG_CFG         0x04U               /* 0 = DSI, not CSI-2 */
#define MIPICFG_INTE        0x2cU

/* ---- DesignWare DSI host ---- */
#define DSI_VERSION         0x000U
#define DSI_PWR_UP          0x004U
#define DSI_CLKMGR_CFG      0x008U
#define DSI_DPI_COLOR_CODING 0x010U
#define DSI_DPI_CFG_POL     0x014U
#define DSI_DPI_LP_CMD_TIM  0x018U
#define DSI_PCKHDL_CFG      0x02cU
#define  PCKHDL_EOTP_TX     (1U << 0)
#define  PCKHDL_BTA         (1U << 2)
#define DSI_GEN_VCID        0x030U
#define DSI_MODE_CFG        0x034U              /* 0 = video, 1 = command */
#define DSI_VID_MODE_CFG    0x038U
#define  VID_MODE_LP_CMD    (1U << 15)
#define  VID_MODE_LP_ALL    (0x3fU << 8)        /* low power in every blanking region */
#define  VID_MODE_SYNC_PULSES 0U
#define  VID_MODE_SYNC_EVENTS 1U
#define DSI_VID_PKT_SIZE    0x03cU
#define DSI_VID_NUM_CHUNKS  0x040U
#define DSI_VID_NULL_SIZE   0x044U
#define DSI_VID_HSA_TIME    0x048U
#define DSI_VID_HBP_TIME    0x04cU
#define DSI_VID_HLINE_TIME  0x050U
#define DSI_VID_VSA_LINES   0x054U
#define DSI_VID_VBP_LINES   0x058U
#define DSI_VID_VFP_LINES   0x05cU
#define DSI_VID_VACTIVE     0x060U
#define DSI_CMD_MODE_CFG    0x068U
#define  CMD_MODE_ALL_LP    0x10f7f00U
#define DSI_GEN_HDR         0x06cU
#define DSI_GEN_PLD_DATA    0x070U
#define DSI_CMD_PKT_STATUS  0x074U
#define DSI_TO_CNT_CFG      0x078U
#define DSI_BTA_TO_CNT      0x08cU
#define DSI_LPCLK_CTRL      0x094U
#define DSI_PHY_TMR_LPCLK   0x098U
#define DSI_PHY_TMR_CFG     0x09cU
#define DSI_PHYRSTZ         0x0a0U
#define  PHYRSTZ_SHUTDOWNZ  (1U << 0)
#define  PHYRSTZ_RSTZ       (1U << 1)
#define DSI_PHY_IF_CFG      0x0a4U
#define DSI_PHY_STATUS      0x0b0U
#define  PHY_STATUS_LOCK    (1U << 0)
#define  PHY_STATUS_STOP_D0 (1U << 4)
#define DSI_PHY_TST_CTRL0   0x0b4U
#define  TST_CLR            (1U << 0)
#define  TST_CLK            (1U << 1)
#define DSI_PHY_TST_CTRL1   0x0b8U
#define  TST_EN             (1U << 16)
#define DSI_INT_ST0         0x0bcU
#define DSI_INT_ST1         0x0c0U

/* D-PHY test interface registers */
#define DPHY_PLL_INPUT_DIV  0x17U
#define DPHY_PLL_LOOP_DIV   0x18U
#define DPHY_PLL_DIV_CTRL   0x19U
#define DPHY_HS_RX_CTRL_L0  0x44U

/* ---- pixel DMA ---- */
#define DMA_CONTROL         0x00U
#define  DMA_CTL_ARM        (1U << 0)
#define  DMA_CTL_AUTO_REPEAT (1U << 1)
#define  DMA_CTL_HIGH_WATER(n) ((uint32_t)(n) << 3)
#define  DMA_CTL_PORCHES_SYNCS (0x3fU << 17)    /* HBP, HFP, VBP, VFP, HSYNC, VSYNC enables */
#define DMA_IRQ_EN          0x04U
#define DMA_IRQ_FLAGS       0x08U
#define  DMA_IRQ_UNDERFLOW  (1U << 1)
#define DMA_QOS             0x0cU
#define DMA_ADDR_L          0x10U
#define DMA_STRIDE          0x14U
#define DMA_VISIBLE_AREA    0x18U
#define DMA_SYNC_WIDTH      0x1cU
#define DMA_BACK_PORCH      0x20U               /* includes the sync width */
#define DMA_FRONT_PORCH     0x24U
#define DMA_SHIFT           0x28U
#define DMA_IMASK           0x2cU
#define DMA_OMASK           0x30U
#define DMA_RGBSZ           0x34U
#define DMA_PANICS          0x38U
#define DMA_STATUS          0x3cU
#define  DMA_STATUS_BUSY    0xf8fU
#define DMA_ADDR_H          0x40U
#define ROWS_COLS(rows, cols) ((((uint32_t)(cols) - 1U) << 16) | ((uint32_t)(rows) - 1U))

/* ---- TC358762 bridge (16-bit register address, 32-bit value) ---- */
#define TC_PPI_STARTPPI     0x0104U
#define TC_PPI_LPTXTIMECNT  0x0114U
#define TC_PPI_D0S_ATMR     0x0144U
#define TC_PPI_D1S_ATMR     0x0148U
#define TC_PPI_D0S_CLRSIPO  0x0164U
#define TC_PPI_D1S_CLRSIPO  0x0168U
#define TC_DSI_STARTDSI     0x0204U
#define TC_DSI_LANEENABLE   0x0210U
#define TC_LCDCTRL          0x0420U
#define TC_LCD_HS_HBP       0x0424U
#define TC_LCD_HDISP_HFP    0x0428U
#define TC_LCD_VS_VBP       0x042cU
#define TC_LCD_VDISP_VFP    0x0430U
#define TC_SPICMR           0x0450U
#define TC_SYSCTRL          0x0464U

/* ---- Atmel microcontroller on the display board ---- */
#define ATTINY_ADDR         0x45U
#define ATT_ID              0x80U
#define ATT_PORTA           0x81U
#define  PA_LCD_LR          (1U << 2)
#define ATT_PORTB           0x82U
#define  PB_LCD_VCC_N       (1U << 1)
#define  PB_LCD_MAIN        (1U << 7)
#define ATT_PORTC           0x83U
#define  PC_LED_EN          (1U << 0)
#define  PC_RST_TP_N        (1U << 1)
#define  PC_RST_LCD_N       (1U << 2)
#define  PC_RST_BRIDGE_N    (1U << 3)
#define ATT_PWM             0x86U

#define DSI_DT_GENERIC_LONG_WRITE   0x29U

struct mode {
    unsigned clock_khz;
    unsigned hdisplay, hsync_start, hsync_end, htotal;
    unsigned vdisplay, vsync_start, vsync_end, vtotal;
};

/* Raspberry Pi 7" display: 800x480, one data lane, 24 bits a pixel */
static const struct mode panel_mode = {
    30000,
    800, 800 + 131, 800 + 131 + 2, 800 + 131 + 2 + 45,
    480, 480 + 7,   480 + 7 + 2,   480 + 7 + 2 + 22,
};
#define LANES   1U
#define BPP     24U

/* D-PHY settings by lane bit rate (Mbit/s) */
static const struct hsfreq {
    uint16_t mbps_max;
    uint8_t  range, clk_lp2hs, clk_hs2lp, data_lp2hs, data_hs2lp;
} hsfreq_table[] = {
    {   89, 0x00,  32, 20,  26, 13 }, {   99, 0x10,  35, 23,  28, 14 }, {  109, 0x20,  32, 22,  26, 13 },
    {  129, 0x01,  31, 20,  27, 13 }, {  139, 0x11,  33, 22,  26, 14 }, {  149, 0x21,  33, 21,  26, 14 },
    {  169, 0x02,  32, 20,  27, 13 }, {  179, 0x12,  36, 23,  30, 15 }, {  199, 0x22,  40, 22,  33, 15 },
    {  219, 0x03,  40, 22,  33, 15 }, {  239, 0x13,  44, 24,  36, 16 }, {  249, 0x23,  48, 24,  38, 17 },
    {  269, 0x04,  48, 24,  38, 17 }, {  299, 0x14,  50, 27,  41, 18 }, {  329, 0x05,  56, 28,  45, 18 },
    {  359, 0x15,  59, 28,  48, 19 }, {  399, 0x25,  61, 30,  50, 20 }, {  449, 0x06,  67, 31,  55, 21 },
    {  499, 0x16,  73, 31,  59, 22 }, {  549, 0x07,  79, 36,  63, 24 }, {  599, 0x17,  83, 37,  68, 25 },
    {  649, 0x08,  90, 38,  73, 27 }, {  699, 0x18,  95, 40,  77, 28 }, {  749, 0x09, 102, 40,  84, 28 },
    {  799, 0x19, 106, 42,  87, 30 }, {  849, 0x29, 113, 44,  93, 31 }, {  899, 0x39, 118, 47,  98, 32 },
    {  949, 0x0a, 124, 47, 102, 34 }, {  999, 0x1a, 130, 49, 107, 35 }, { 1049, 0x2a, 135, 51, 111, 37 },
    { 1099, 0x3a, 139, 51, 114, 38 }, { 1149, 0x0b, 146, 54, 120, 40 }, { 1199, 0x1b, 153, 57, 125, 41 },
    { 1249, 0x2b, 158, 58, 130, 42 }, { 1299, 0x3b, 163, 58, 135, 44 }, { 1349, 0x0c, 168, 60, 140, 45 },
    { 1399, 0x1c, 172, 64, 144, 47 }, { 1449, 0x2c, 176, 65, 148, 48 }, { 1500, 0x3c, 181, 66, 153, 50 },
};

static volatile uint32_t *clk, *dma, *host, *cfg;
static int      verbose, port = 1, i2c_fd = -1;
static uint8_t  portc;

#define RD(blk, reg)        ((blk)[(reg) / 4U])
#define WR(blk, reg, val)   ((blk)[(reg) / 4U] = (uint32_t)(val))
#define VPRINT(...)         do { if (verbose) { printf(__VA_ARGS__); } } while (0)

static void msleep(unsigned ms)
{
    (void)usleep(ms * 1000U);
}

static volatile uint32_t *map(uint64_t phys, size_t size)
{
    void * const p = mmap_device_memory(NULL, size, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, phys);
    if (p == MAP_FAILED) {
        fprintf(stderr, "dsi-rpi5: cannot map 0x%llx: %s\n", (unsigned long long)phys, strerror(errno));
        exit(EXIT_FAILURE);
    }
    return p;
}

/* ------------------------------------------------------------------ I2C */

static int att_write(unsigned reg, unsigned val)
{
    struct {
        i2c_send_t  hdr;
        uint8_t     data[2];
    } msg;
    int err = EOK;

    /* the microcontroller sometimes does not answer: try a few times */
    for (unsigned attempt = 0; attempt < 5U; attempt++) {
        memset(&msg, 0, sizeof(msg));
        msg.hdr.slave.addr = ATTINY_ADDR;
        msg.hdr.slave.fmt = I2C_ADDRFMT_7BIT;
        msg.hdr.len = 2;
        msg.hdr.stop = 1;
        msg.data[0] = (uint8_t)reg;
        msg.data[1] = (uint8_t)val;
        err = devctl(i2c_fd, DCMD_I2C_SEND, &msg, sizeof(msg), NULL);
        if (err == EOK) {
            return 0;
        }
        msleep(2);
    }
    fprintf(stderr, "dsi-rpi5: display controller, register 0x%02x: %s\n", reg, strerror(err));
    return -1;
}

static int att_read(unsigned reg)
{
    struct {
        i2c_send_t  hdr;
        uint8_t     data[1];
    } smsg;
    struct {
        i2c_recv_t  hdr;
        uint8_t     data[1];
    } rmsg;

    /* separate write and read: the microcontroller does not do a repeated start */
    memset(&smsg, 0, sizeof(smsg));
    smsg.hdr.slave.addr = ATTINY_ADDR;
    smsg.hdr.slave.fmt = I2C_ADDRFMT_7BIT;
    smsg.hdr.len = 1;
    smsg.hdr.stop = 1;
    smsg.data[0] = (uint8_t)reg;
    if (devctl(i2c_fd, DCMD_I2C_SEND, &smsg, sizeof(smsg), NULL) != EOK) {
        return -1;
    }
    msleep(1);
    memset(&rmsg, 0, sizeof(rmsg));
    rmsg.hdr.slave.addr = ATTINY_ADDR;
    rmsg.hdr.slave.fmt = I2C_ADDRFMT_7BIT;
    rmsg.hdr.len = 1;
    rmsg.hdr.stop = 1;
    if (devctl(i2c_fd, DCMD_I2C_RECV, &rmsg, sizeof(rmsg), NULL) != EOK) {
        return -1;
    }
    return rmsg.data[0];
}

static int att_open(const char *path)
{
    i2c_fd = open(path, O_RDWR);
    if (i2c_fd == -1) {
        fprintf(stderr, "dsi-rpi5: %s: %s\n", path, strerror(errno));
        return -1;
    }
    const int id = att_read(ATT_ID);
    if (id < 0) {
        fprintf(stderr, "dsi-rpi5: no answer from the display at I2C address 0x%02x on %s\n", ATTINY_ADDR, path);
        return -1;
    }
    /* 0xde: display version 1.0, 0xc3: version 1.1 */
    VPRINT("display controller id 0x%02x%s\n", id, ((id == 0xde) || (id == 0xc3)) ? "" : " (unknown)");
    return 0;
}

static int att_portc(unsigned set, unsigned clear)
{
    portc = (uint8_t)((portc | set) & ~clear);
    return att_write(ATT_PORTC, portc);
}

static int panel_power_on(void)
{
    int err = 0;

    portc = 0;
    err |= att_write(ATT_PORTC, 0);             /* bridge, panel and touch controller in reset */
    msleep(8);
    err |= att_write(ATT_PORTA, PA_LCD_LR);     /* scan direction */
    msleep(8);
    err |= att_write(ATT_PORTB, PB_LCD_MAIN);   /* main regulator and panel supply on */
    msleep(8);
    err |= att_portc(PC_LED_EN, 0);
    msleep(80);
    return err;
}

static void panel_power_off(void)
{
    (void)att_write(ATT_PWM, 0);
    msleep(8);
    (void)att_write(ATT_PORTA, 0);
    msleep(8);
    (void)att_write(ATT_PORTB, PB_LCD_VCC_N);
    msleep(8);
    (void)att_write(ATT_PORTC, 0);
    msleep(30);
}

/* ------------------------------------------------------------------ clocks */

static void clocks_cfg_on(void)
{
    const unsigned ctrl = CLK_MIPI0_CFG_CTRL + ((unsigned)port * 0x10U);

    /* PHY configuration clock: the 50 MHz crystal / 2 */
    WR(clk, ctrl + CLK_DIV_INT, 2);
    uint32_t v = RD(clk, ctrl) & ~CLK_CTRL_AUXSRC_MSK;
    if (port == 1) {
        v |= 1U;            /* clock source field: the auxiliary list (only MIPI1 has this field) */
    }
    WR(clk, ctrl, v | CLK_CTRL_ENABLE);
}

static void clocks_dpi(int on)
{
    const unsigned ctrl = CLK_MIPI0_DPI_CTRL + ((unsigned)port * 0x10U);

    if (!on) {
        WR(clk, ctrl, RD(clk, ctrl) & ~CLK_CTRL_ENABLE);
        return;
    }
    /*
     * Pixel clock = byte clock * 8 * lanes / bpp, taken from the DSI byte clock so
     * that both stay in an exact ratio. Divider is 16.16 fixed point.
     */
    const uint32_t div = (BPP << 16) / (8U * LANES);
    uint32_t v = (RD(clk, ctrl) & ~(CLK_CTRL_AUXSRC_MSK | CLK_CTRL_ENABLE)) | CLK_CTRL_AUXSRC(DPI_AUXSRC_BYTECLK);
    WR(clk, ctrl, v);
    WR(clk, ctrl + CLK_DIV_INT, div >> 16);
    WR(clk, ctrl + CLK_DIV_FRAC, div << 16);
    WR(clk, ctrl, v | CLK_CTRL_ENABLE);
}

/* ------------------------------------------------------------------ D-PHY */

static void dphy_write(unsigned code, unsigned data)
{
    /* test clock is high on entry and on exit */
    WR(host, DSI_PHY_TST_CTRL1, code | TST_EN);
    WR(host, DSI_PHY_TST_CTRL0, 0);
    (void)RD(host, DSI_PHY_TST_CTRL1);
    WR(host, DSI_PHY_TST_CTRL1, data);
    WR(host, DSI_PHY_TST_CTRL0, TST_CLK);
}

/*
 * PLL: rate = m / n * reference, m even (2..300), reference / n in 5..40 MHz.
 * Returns the rate it will make, 0 when nothing comes within 1/64.
 */
static uint32_t dphy_pll_dividers(uint32_t want, unsigned *m_out, unsigned *n_out)
{
    uint64_t best_err = want;
    unsigned best_m = 0, best_n = 0;

    for (unsigned n = 1U + (XOSC_HZ / 40000000U); ((n * 5000000U) <= XOSC_HZ) && (n < 100U); n++) {
        const unsigned half_m = (unsigned)((((uint64_t)n * want) + XOSC_HZ) / (2ULL * XOSC_HZ));
        if ((half_m == 0U) || (half_m >= 150U)) {
            continue;
        }
        const uint64_t got = (2ULL * half_m * XOSC_HZ) / n;
        const uint64_t err = (got > want) ? (got - want) : (want - got);
        if (err < best_err) {
            best_err = err;
            best_m = 2U * half_m;
            best_n = n;
        }
    }
    if ((best_n == 0U) || ((64U * best_err) >= want)) {
        return 0;
    }
    *m_out = best_m;
    *n_out = best_n;
    return (uint32_t)(((uint64_t)best_m * XOSC_HZ) / best_n);
}

/* Returns the lane bit rate the PLL makes (0 = failed) and the table entry used */
static uint32_t dphy_init(uint32_t bit_rate, const struct hsfreq **hs_out)
{
    unsigned m = 0, n = 0;

    WR(host, DSI_PHYRSTZ, 0);
    WR(host, DSI_PHY_TST_CTRL0, TST_CLK);
    WR(host, DSI_PHY_TST_CTRL1, 0);
    WR(host, DSI_PHY_TST_CTRL0, TST_CLK | TST_CLR);
    (void)usleep(10);
    WR(host, DSI_PHY_TST_CTRL0, TST_CLK);
    (void)usleep(10);

    const uint32_t actual = dphy_pll_dividers(bit_rate, &m, &n);
    if (actual == 0U) {
        fprintf(stderr, "dsi-rpi5: no PLL setting for %u bit/s\n", bit_rate);
        return 0;
    }
    const unsigned mbps = actual / 1000000U;
    unsigned i = 0;
    while ((i < ((sizeof(hsfreq_table) / sizeof(hsfreq_table[0])) - 1U)) && (mbps > hsfreq_table[i].mbps_max)) {
        i++;
    }
    *hs_out = &hsfreq_table[i];
    dphy_write(DPHY_HS_RX_CTRL_L0, (unsigned)hsfreq_table[i].range << 1);
    dphy_write(DPHY_PLL_DIV_CTRL, 0x30);                        /* use the programmed m and n */
    dphy_write(DPHY_PLL_INPUT_DIV, n - 1U);
    dphy_write(DPHY_PLL_LOOP_DIV, 0x80U | ((m - 1U) >> 5));     /* high bits of m - 1 */
    dphy_write(DPHY_PLL_LOOP_DIV, (m - 1U) & 0x1fU);            /* low bits */
    VPRINT("PHY: %u bit/s = %u * %u Hz / %u, range 0x%02x\n", actual, m, XOSC_HZ, n, hsfreq_table[i].range);

    (void)usleep(10);
    WR(host, DSI_PHYRSTZ, PHYRSTZ_SHUTDOWNZ);
    (void)usleep(10);
    WR(host, DSI_PHYRSTZ, PHYRSTZ_SHUTDOWNZ | PHYRSTZ_RSTZ);
    (void)usleep(10);
    return actual;
}

/* ------------------------------------------------------------------ DSI host */

static int wait_bits(unsigned reg, uint32_t mask, uint32_t value, unsigned ms)
{
    for (unsigned i = 0; i < (ms * 10U); i++) {
        if ((RD(host, reg) & mask) == value) {
            return 0;
        }
        (void)usleep(100);
    }
    return -1;
}

/* Bring the host and the PHY up, in command mode. */
static int host_setup(const struct mode *m)
{
    const struct hsfreq *hs = NULL;
    uint32_t byte_clock = (BPP * 125U * m->clock_khz) / LANES;      /* bit rate / 8 */

    WR(cfg, MIPICFG_CFG, 0);        /* DSI, not CSI-2 */
    WR(cfg, MIPICFG_INTE, 0);       /* polled: no interrupts */

    WR(host, DSI_PHY_IF_CFG, LANES - 1U);
    WR(host, DSI_DPI_CFG_POL, 0);
    WR(host, DSI_GEN_VCID, 0);
    WR(host, DSI_DPI_COLOR_CODING, 0x005);      /* 24 bit */

    /* Non-burst mode with sync pulses; commands in low power mode */
    WR(host, DSI_VID_MODE_CFG, VID_MODE_LP_ALL | VID_MODE_LP_CMD | VID_MODE_SYNC_PULSES);
    WR(host, DSI_CMD_MODE_CFG, CMD_MODE_ALL_LP);
    WR(host, DSI_PCKHDL_CFG, PCKHDL_BTA | PCKHDL_EOTP_TX);
    WR(host, DSI_MODE_CFG, 1);

    /* Time-outs and the escape clock (20 MHz at most) */
    uint32_t timeout = (BPP * m->htotal * m->vdisplay) / (7U * 0x50U * LANES);
    if (timeout > 0xffffU) {
        timeout = 0;
    }
    WR(host, DSI_TO_CNT_CFG, (timeout << 16) | 0x40U);
    WR(host, DSI_BTA_TO_CNT, 0xd00);
    uint32_t clkdiv = 1U + (byte_clock / 20000000U);
    if (clkdiv < 2U) {
        clkdiv = 2;
    }
    WR(host, DSI_CLKMGR_CFG, (0x50U << 8) | clkdiv);

    /* Video timing: horizontal values in byte clocks */
    WR(host, DSI_VID_PKT_SIZE, m->hdisplay);
    WR(host, DSI_VID_NUM_CHUNKS, 0);
    WR(host, DSI_VID_NULL_SIZE, 0);
    WR(host, DSI_VID_HSA_TIME, (BPP * (m->hsync_end - m->hsync_start)) / (8U * LANES));
    WR(host, DSI_VID_HBP_TIME, (BPP * (m->htotal - m->hsync_end)) / (8U * LANES));
    WR(host, DSI_VID_HLINE_TIME, (BPP * m->htotal) / (8U * LANES));
    WR(host, DSI_VID_VSA_LINES, m->vsync_end - m->vsync_start);
    WR(host, DSI_VID_VBP_LINES, m->vtotal - m->vsync_end);
    WR(host, DSI_VID_VFP_LINES, m->vsync_start - m->vdisplay);
    WR(host, DSI_VID_VACTIVE, m->vdisplay);

    byte_clock = dphy_init(8U * byte_clock, &hs) / 8U;
    if (byte_clock == 0U) {
        return -1;
    }
    WR(host, DSI_PHY_TMR_LPCLK, ((uint32_t)hs->clk_hs2lp << 16) | hs->clk_lp2hs);
    WR(host, DSI_PHY_TMR_CFG, ((uint32_t)hs->data_hs2lp << 16) | hs->data_lp2hs);

    /* How many bytes of low power command fit in a line of vertical blanking */
    int cmdtim = (int)m->htotal - (int)(m->hsync_end - m->hsync_start);
    cmdtim = (((int)BPP * cmdtim) - 64) / (int)(8U * LANES);
    cmdtim -= (int)hs->data_hs2lp + (int)hs->data_lp2hs;
    cmdtim = (cmdtim / (int)clkdiv) - 24;
    cmdtim = (cmdtim > 0) ? (cmdtim >> 4) : 0;
    WR(host, DSI_DPI_LP_CMD_TIM, (uint32_t)cmdtim << 16);

    if (wait_bits(DSI_PHY_STATUS, PHY_STATUS_LOCK, PHY_STATUS_LOCK, 200) != 0) {
        fprintf(stderr, "dsi-rpi5: the PHY PLL did not lock (status 0x%x)\n", RD(host, DSI_PHY_STATUS));
        return -1;
    }
    WR(host, DSI_LPCLK_CTRL, 1);        /* continuous high speed clock */
    WR(host, DSI_PHY_TST_CTRL0, TST_CLK);
    WR(host, DSI_PWR_UP, 1);

    clocks_dpi(1);                      /* the byte clock runs now: start the pixel clock */

    if (wait_bits(DSI_PHY_STATUS, PHY_STATUS_STOP_D0, PHY_STATUS_STOP_D0, 50) != 0) {
        fprintf(stderr, "dsi-rpi5: data lane 0 did not reach the stop state (status 0x%x)\n",
                RD(host, DSI_PHY_STATUS));
        return -1;
    }
    VPRINT("DSI host up: byte clock %u Hz, pixel clock %u Hz, PHY status 0x%x\n",
           byte_clock, (byte_clock * 8U * LANES) / BPP, RD(host, DSI_PHY_STATUS));
    return 0;
}

static void host_stop(void)
{
    WR(host, DSI_MODE_CFG, 1);
    WR(host, DSI_LPCLK_CTRL, 2);
    WR(host, DSI_PWR_UP, 0);
    WR(host, DSI_PHYRSTZ, 0);
    clocks_dpi(0);
}

/* Both command FIFOs empty */
static int cmd_idle(void)
{
    return wait_bits(DSI_CMD_PKT_STATUS, 0xf, 0x5, 30);
}

/* Generic long write in low power mode */
static int dsi_write(const uint8_t *data, unsigned len)
{
    if (cmd_idle() != 0) {
        fprintf(stderr, "dsi-rpi5: command FIFO busy (status 0x%x)\n", RD(host, DSI_CMD_PKT_STATUS));
        return -1;
    }
    WR(host, DSI_VID_MODE_CFG, RD(host, DSI_VID_MODE_CFG) | VID_MODE_LP_CMD);
    WR(host, DSI_CMD_MODE_CFG, CMD_MODE_ALL_LP);
    (void)RD(host, DSI_CMD_MODE_CFG);

    for (unsigned i = 0; i < len; i += 4U) {
        uint32_t word = 0;
        for (unsigned j = 0; (j < 4U) && ((i + j) < len); j++) {
            word |= (uint32_t)data[i + j] << (8U * j);
        }
        WR(host, DSI_GEN_PLD_DATA, word);
    }
    WR(host, DSI_GEN_HDR, DSI_DT_GENERIC_LONG_WRITE | (len << 8));
    return cmd_idle();
}

/* ------------------------------------------------------------------ bridge */

static int tc_err;

static void tc_write(unsigned reg, uint32_t val)
{
    const uint8_t data[6] = {
        (uint8_t)reg, (uint8_t)(reg >> 8),
        (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)(val >> 16), (uint8_t)(val >> 24),
    };
    if (tc_err == 0) {
        tc_err = dsi_write(data, sizeof(data));
    }
}

static int bridge_init(const struct mode *m)
{
    tc_err = 0;
    tc_write(TC_DSI_LANEENABLE, 0x3);           /* clock lane and data lane 0 */
    tc_write(TC_PPI_D0S_CLRSIPO, 5);
    tc_write(TC_PPI_D1S_CLRSIPO, 5);
    tc_write(TC_PPI_D0S_ATMR, 0);
    tc_write(TC_PPI_D1S_ATMR, 0);
    tc_write(TC_PPI_LPTXTIMECNT, 3);
    tc_write(TC_SPICMR, 0);
    /* 24 bit, own timing generator, vsync delay 1, hsync and vsync active low */
    tc_write(TC_LCDCTRL, (1U << 20) | (1U << 19) | (1U << 17) | (1U << 8) | (1U << 6) | (1U << 4));
    tc_write(TC_SYSCTRL, 0x040f);
    tc_write(TC_LCD_HS_HBP, (m->hsync_end - m->hsync_start) | ((m->htotal - m->hsync_end) << 16));
    tc_write(TC_LCD_HDISP_HFP, m->hdisplay | ((m->hsync_start - m->hdisplay) << 16));
    tc_write(TC_LCD_VS_VBP, (m->vsync_end - m->vsync_start) | ((m->vtotal - m->vsync_end) << 16));
    tc_write(TC_LCD_VDISP_VFP, m->vdisplay | ((m->vsync_start - m->vdisplay) << 16));
    msleep(100);
    tc_write(TC_PPI_STARTPPI, 1);
    tc_write(TC_DSI_STARTDSI, 1);
    msleep(100);
    return tc_err;
}

/* ------------------------------------------------------------------ pixel DMA */

static void dma_start(const struct mode *m, uint64_t bus_addr, unsigned stride)
{
    WR(dma, DMA_VISIBLE_AREA, ROWS_COLS(m->vdisplay, m->hdisplay));
    WR(dma, DMA_SYNC_WIDTH, ROWS_COLS(m->vsync_end - m->vsync_start, m->hsync_end - m->hsync_start));
    WR(dma, DMA_BACK_PORCH, ROWS_COLS(m->vtotal - m->vsync_start, m->htotal - m->hsync_start));
    WR(dma, DMA_FRONT_PORCH, ROWS_COLS(m->vsync_start - m->vdisplay, m->hsync_start - m->hdisplay));

    /*
     * Memory word 0xXXRRGGBB to 24 bit output: masks are 10 bits a colour
     * (left justified), shifts are the position of each colour's top bit.
     */
    const uint32_t mask8 = 0x3fcU | (0x3fcU << 10) | (0x3fcU << 20);
    const uint32_t shift = 23U | (15U << 5) | (7U << 10);
    WR(dma, DMA_IMASK, mask8);
    WR(dma, DMA_OMASK, mask8);
    WR(dma, DMA_SHIFT, shift | (shift << 15));
    WR(dma, DMA_RGBSZ, 3U << 16);                   /* 4 bytes a pixel */
    WR(dma, DMA_QOS, (0xbU << 4) | (0x2U << 8) | (0x8U << 12) | (0x7U << 16));
    WR(dma, DMA_IRQ_FLAGS, 0xffffffffU);
    WR(dma, DMA_IRQ_EN, 0xfffU << 16);              /* nothing enabled; line match parked */

    const int busy = (RD(dma, DMA_STATUS) & DMA_STATUS_BUSY) != 0U;
    if (busy) {
        fprintf(stderr, "dsi-rpi5: pixel DMA already busy (status 0x%x)\n", RD(dma, DMA_STATUS));
    }
    WR(dma, DMA_CONTROL, (busy ? 0U : DMA_CTL_ARM) | DMA_CTL_AUTO_REPEAT | DMA_CTL_HIGH_WATER(448) |
                         DMA_CTL_PORCHES_SYNCS);

    /* Writing the address starts it; later writes take effect at the next frame */
    WR(dma, DMA_STRIDE, stride);
    WR(dma, DMA_ADDR_H, bus_addr >> 32);
    WR(dma, DMA_ADDR_L, bus_addr & 0xffffffffU);
}

static void dma_stop(void)
{
    WR(dma, DMA_CONTROL, RD(dma, DMA_CONTROL) & ~(DMA_CTL_ARM | DMA_CTL_AUTO_REPEAT));
    for (unsigned i = 0; (i < 100U) && ((RD(dma, DMA_STATUS) & DMA_STATUS_BUSY) != 0U); i++) {
        msleep(1);
    }
    WR(dma, DMA_IRQ_EN, 0);
}

/* ------------------------------------------------------------------ frame buffer */

static uint32_t *fb_open(const struct mode *m, uint64_t *phys)
{
    const size_t size = (size_t)m->hdisplay * m->vdisplay * 4U;
    off64_t      offset = 0;
    size_t       contig = 0;
    struct stat  st;

    int fd = shm_open(FB_NAME, O_RDWR, 0);
    if ((fd != -1) && ((fstat(fd, &st) != 0) || ((size_t)st.st_size < size))) {
        (void)close(fd);
        (void)shm_unlink(FB_NAME);
        fd = -1;
    }
    if (fd == -1) {
        fd = shm_open(FB_NAME, O_RDWR | O_CREAT, 0666);
        /* physically contiguous: the DMA takes one address and a stride */
        if ((fd == -1) || (shm_ctl(fd, SHMCTL_ANON | SHMCTL_PHYS, 0, size) != 0)) {
            fprintf(stderr, "dsi-rpi5: frame buffer %s: %s\n", FB_NAME, strerror(errno));
            return NULL;
        }
    }
    void * const p = mmap(NULL, size, PROT_READ | PROT_WRITE | PROT_NOCACHE, MAP_SHARED, fd, 0);
    (void)close(fd);
    if (p == MAP_FAILED) {
        fprintf(stderr, "dsi-rpi5: cannot map the frame buffer: %s\n", strerror(errno));
        return NULL;
    }
    if ((mem_offset64(p, NOFD, size, &offset, &contig) != 0) || (contig < size)) {
        fprintf(stderr, "dsi-rpi5: frame buffer is not contiguous\n");
        return NULL;
    }
    *phys = (uint64_t)offset;
    return p;
}

static void fb_bars(uint32_t *fb, const struct mode *m)
{
    static const uint32_t colours[8] = {
        0xffffff, 0xffff00, 0x00ffff, 0x00ff00, 0xff00ff, 0xff0000, 0x0000ff, 0x000000,
    };
    for (unsigned y = 0; y < m->vdisplay; y++) {
        for (unsigned x = 0; x < m->hdisplay; x++) {
            uint32_t c = colours[(x * 8U) / m->hdisplay];
            if ((x == 0U) || (y == 0U) || (x == (m->hdisplay - 1U)) || (y == (m->vdisplay - 1U))) {
                c = 0xffffff;       /* white frame: shows whether the edges are where they should be */
            }
            fb[(y * m->hdisplay) + x] = c;
        }
    }
}

/* ------------------------------------------------------------------ commands */

static void status(void)
{
    printf("MIPI%d  DSI host version 0x%08x, power %u, mode %s\n", port, RD(host, DSI_VERSION),
           RD(host, DSI_PWR_UP) & 1U, (RD(host, DSI_MODE_CFG) & 1U) ? "command" : "video");
    const uint32_t phy = RD(host, DSI_PHY_STATUS);
    printf("PHY status 0x%x: PLL %s, clock lane %s, data lane 0 %s\n", phy,
           (phy & PHY_STATUS_LOCK) ? "locked" : "not locked",
           (phy & (1U << 2)) ? "stopped" : "running",
           (phy & PHY_STATUS_STOP_D0) ? "stopped" : "running");
    printf("Host errors 0x%x 0x%x, command status 0x%x\n", RD(host, DSI_INT_ST0), RD(host, DSI_INT_ST1),
           RD(host, DSI_CMD_PKT_STATUS));
    const uint32_t flags = RD(dma, DMA_IRQ_FLAGS);
    printf("Pixel DMA control 0x%x, status 0x%x, flags 0x%x%s, address 0x%x%08x, stride %u\n",
           RD(dma, DMA_CONTROL), RD(dma, DMA_STATUS), flags, (flags & DMA_IRQ_UNDERFLOW) ? " (underflow)" : "",
           RD(dma, DMA_ADDR_H), RD(dma, DMA_ADDR_L), RD(dma, DMA_STRIDE));
    const unsigned cctl = CLK_MIPI0_CFG_CTRL + ((unsigned)port * 0x10U);
    const unsigned dctl = CLK_MIPI0_DPI_CTRL + ((unsigned)port * 0x10U);
    printf("Clocks: cfg ctrl 0x%x div %u, pixel ctrl 0x%x div %u\n", RD(clk, cctl), RD(clk, cctl + CLK_DIV_INT),
           RD(clk, dctl), RD(clk, dctl + CLK_DIV_INT));
}

int main(int argc, char **argv)
{
    const struct mode * const m = &panel_mode;
    const char  *i2c_path = NULL;
    const char  *cmd = "start";
    uint64_t    bmstr = 0, phys = 0;
    unsigned    brightness = 255;
    int         opt, bars = 0, panel = 1;

    while ((opt = getopt(argc, argv, "p:d:B:b:tnv")) != -1) {
        switch (opt) {
        case 'p': port = (int)strtol(optarg, NULL, 0); break;
        case 'd': i2c_path = optarg; break;
        case 'B': bmstr = strtoull(optarg, NULL, 0); break;
        case 'b': brightness = (unsigned)strtoul(optarg, NULL, 0); break;
        case 't': bars = 1; break;
        case 'n': panel = 0; break;
        case 'v': verbose++; break;
        default:  return EXIT_FAILURE;
        }
    }
    if (optind < argc) {
        cmd = argv[optind];
    }
    if ((port != 0) && (port != 1)) {
        fprintf(stderr, "dsi-rpi5: port must be 0 or 1\n");
        return EXIT_FAILURE;
    }
    if (brightness > 255U) {
        brightness = 255;
    }
    if (i2c_path == NULL) {
        i2c_path = (port == 1) ? "/dev/i2c4" : "/dev/i2c6";
    }

    const uint64_t step = (uint64_t)port * RP1_MIPI_STEP;
    clk = map(RP1_CLOCKS, RP1_CLOCKS_SIZE);
    dma = map(RP1_MIPI0_DMA + step, 0x1000);
    host = map(RP1_MIPI0_HOST + step, 0x1000);
    cfg = map(RP1_MIPI0_CFG + step, 0x1000);

    if (strcmp(cmd, "status") == 0) {
        status();
        return EXIT_SUCCESS;
    }
    if (panel && (att_open(i2c_path) != 0)) {
        return EXIT_FAILURE;
    }
    if (strcmp(cmd, "backlight") == 0) {
        return (panel && (att_write(ATT_PWM, brightness) == 0)) ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    if (strcmp(cmd, "stop") == 0) {
        if (panel) {
            (void)att_write(ATT_PWM, 0);
        }
        dma_stop();
        host_stop();
        if (panel) {
            panel_power_off();
        }
        return EXIT_SUCCESS;
    }
    if (strcmp(cmd, "start") != 0) {
        fprintf(stderr, "dsi-rpi5: unknown command '%s'\n", cmd);
        return EXIT_FAILURE;
    }

    uint32_t * const fb = fb_open(m, &phys);
    if (fb == NULL) {
        return EXIT_FAILURE;
    }
    if (bars) {
        fb_bars(fb, m);
    }
    VPRINT("frame buffer %s at physical 0x%llx, RP1 address 0x%llx\n", FB_NAME, (unsigned long long)phys,
           (unsigned long long)(phys + bmstr));

    /* Start from a known state when it is already running */
    if ((RD(host, DSI_PWR_UP) & 1U) != 0U) {
        dma_stop();
        host_stop();
    }
    clocks_cfg_on();
    msleep(1);
    if (host_setup(m) != 0) {
        host_stop();
        return EXIT_FAILURE;
    }
    if (panel) {
        if (panel_power_on() != 0) {
            host_stop();
            return EXIT_FAILURE;
        }
        (void)att_portc(PC_RST_BRIDGE_N | PC_RST_LCD_N, 0);
        msleep(10);
        if (bridge_init(m) != 0) {
            fprintf(stderr, "dsi-rpi5: could not set up the display bridge\n");
            host_stop();
            panel_power_off();
            return EXIT_FAILURE;
        }
    }
    WR(host, DSI_MODE_CFG, 0);          /* video mode */
    dma_start(m, phys + bmstr, m->hdisplay * 4U);
    if (panel) {
        (void)att_portc(PC_RST_TP_N, 0);            /* touch controller out of reset (I2C 0x38) */
        (void)att_write(ATT_PWM, brightness);
    }
    msleep(100);
    if (verbose) {
        status();
    }
    if ((RD(dma, DMA_IRQ_FLAGS) & DMA_IRQ_UNDERFLOW) != 0U) {
        fprintf(stderr, "dsi-rpi5: pixel DMA underflow: RP1 cannot read the frame buffer fast enough "
                        "(wrong -B offset?)\n");
    }
    return EXIT_SUCCESS;
}
