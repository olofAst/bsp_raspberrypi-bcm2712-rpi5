/*
 * hci-board_rpi5.so - io-hci board DLL for the Raspberry Pi 5.
 *
 * The Bluetooth half of the Pi 5's CYW43455 radio is held in reset by
 * BT_ON (BT_REG_ON), GPIO 29 of the BCM2712's own GPIO block - not one of
 * RP1's. A rising edge restarts the chip's ROM at 115200 baud. The chip is
 * power-cycled when this DLL is loaded, and again whenever io-hci calls
 * chip_toggle().
 *
 *   io-hci -d ser_generic dev=/dev/ser3 -b board_rpi5 [gpio=29,on_ms=150,off_ms=20] ...
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/slog.h>
#include <sys/slogcodes.h>
#include <hw/io-hci.h>

/* BCM2712 GIO: banks of 32 lines, 0x20 apart; bank 0 has GPIO 0-31 */
#define BCM2712_GIO_BASE        0x107d508500ULL
#define BCM2712_GIO_SIZE        0x40U
#define BCM2712_GIO_BANK_SIZE   0x20U
#define BCM2712_GIO_DATA        0x04U
#define BCM2712_GIO_IODIR       0x08U       /* bit set: input */
#define BCM2712_GIO_LINES       36U

#define BT_ON_GPIO              29U
#define BT_ON_DELAY_MS          150U        /* ROM boot, before the first HCI command */
#define BT_OFF_DELAY_MS         20U

typedef struct {
    volatile uint32_t *gio;
    unsigned gpio;
    unsigned on_ms;
    unsigned off_ms;
} board_rpi5_t;

static void board_log(int severity, const char *fmt, const char *what, int value)
{
    (void)slogf(_SLOG_SETCODE(_SLOGC_CHAR, 0), severity, fmt, what, value);
}

static int board_args(board_rpi5_t *brd, const char *args)
{
    static char *const opts[] = { "gpio", "on_ms", "off_ms", NULL };
    char *copy, *p, *value;
    int rc = EOK;

    if (args == NULL || *args == '\0') {
        return EOK;
    }
    copy = strdup(args);
    if (copy == NULL) {
        return ENOMEM;
    }
    p = copy;
    while (*p != '\0') {
        unsigned *dst;

        switch (getsubopt(&p, opts, &value)) {
        case 0: dst = &brd->gpio; break;
        case 1: dst = &brd->on_ms; break;
        case 2: dst = &brd->off_ms; break;
        default: dst = NULL; break;
        }
        if (dst == NULL || value == NULL) {
            rc = EINVAL;
            break;
        }
        *dst = (unsigned)strtoul(value, NULL, 0);
    }
    free(copy);
    if (rc == EOK && brd->gpio >= BCM2712_GIO_LINES) {
        rc = EINVAL;
    }
    return rc;
}

static void board_drive(const board_rpi5_t *brd, int level)
{
    volatile uint32_t *bank = brd->gio + (brd->gpio / 32U) * (BCM2712_GIO_BANK_SIZE / 4U);
    const uint32_t bit = 1U << (brd->gpio % 32U);
    uint32_t data = bank[BCM2712_GIO_DATA / 4U];

    /* The level first, so the line does not glitch when it becomes an output */
    data = level ? (data | bit) : (data & ~bit);
    bank[BCM2712_GIO_DATA / 4U] = data;
    bank[BCM2712_GIO_IODIR / 4U] &= ~bit;
}

int chip_toggle(void *hdl, int state);
int board_fini(void *hdl);

void *board_init(void *param)
{
    iohci_ctrl_t *iohci = param;
    board_rpi5_t *brd = calloc(1, sizeof(*brd));

    if (brd == NULL) {
        return NULL;
    }
    brd->gpio = BT_ON_GPIO;
    brd->on_ms = BT_ON_DELAY_MS;
    brd->off_ms = BT_OFF_DELAY_MS;
    if (board_args(brd, iohci != NULL ? iohci->brddll_args : NULL) != EOK) {
        board_log(_SLOG_ERROR, "hci-board_rpi5: bad option in \"%s\" (gpio=,on_ms=,off_ms=) %d",
                  iohci->brddll_args, EINVAL);
        free(brd);
        return NULL;
    }
    brd->gio = mmap_device_memory(NULL, BCM2712_GIO_SIZE, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                                  0, BCM2712_GIO_BASE);
    if (brd->gio == MAP_FAILED) {
        board_log(_SLOG_ERROR, "hci-board_rpi5: cannot map the GPIO block: %s (%d)",
                  strerror(errno), errno);
        free(brd);
        return NULL;
    }
    board_log(_SLOG_INFO, "hci-board_rpi5: %s on GPIO %d", "BT_ON", (int)brd->gpio);

    /*
     * io-hci looks up board_init() only. The other two entry points have to
     * be put into its board DLL control structure here; without that it finds
     * no chip_toggle() and never power-cycles the chip around a reset.
     */
    if ((iohci != NULL) && (iohci->brddll_ctrl != NULL)) {
        iohci->brddll_ctrl->chip_toggle = chip_toggle;
        iohci->brddll_ctrl->board_fini = board_fini;
    }

    return brd;
}

int chip_toggle(void *hdl, int state)
{
    const board_rpi5_t *brd = hdl;

    if (brd == NULL) {
        return EINVAL;
    }
    board_log(_SLOG_INFO, "hci-board_rpi5: chip_toggle %s (%d)",
              (state == IOHCI_BT_CHIP_ON) ? "on" : "off", state);
    if (state == IOHCI_BT_CHIP_ON) {
        board_drive(brd, 1);
        (void)usleep(brd->on_ms * 1000U);
    } else {
        board_drive(brd, 0);
        (void)usleep(brd->off_ms * 1000U);
    }
    return EOK;
}

int board_fini(void *hdl)
{
    board_rpi5_t *brd = hdl;

    if (brd == NULL) {
        return EINVAL;
    }
    /* Leave the chip as it is: its host stack may outlive io-hci's restart */
    (void)munmap_device_memory((void *)brd->gio, BCM2712_GIO_SIZE);
    free(brd);
    return EOK;
}
