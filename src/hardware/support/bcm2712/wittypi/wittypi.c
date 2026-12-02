/*
 * wittypi: state of a Witty Pi 5 HAT, read over I2C.
 *
 * Register numbers from UUGear's firmware, src/i2c.h in
 * https://github.com/uugear/Witty-Pi-5-Firmware . The HAT returns one
 * register per read: the register number is written, then one byte read.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <devctl.h>
#include <hw/i2c.h>

#define REG_FW_ID               0
#define REG_FW_VERSION_MAJOR    1
#define REG_FW_VERSION_MINOR    2
#define REG_VUSB_MV             3       /* two bytes, most significant first */
#define REG_VIN_MV              5
#define REG_VOUT_MV             7
#define REG_IOUT_MA             9
#define REG_POWER_MODE          11
#define REG_MISSED_HEARTBEAT    12
#define REG_RPI_STATE           13
#define REG_ACTION_REASON       14
#define REG_CONF_POWER_CUT_DELAY 18
#define REG_CONF_WATCHDOG       29
#define REG_RTC_SEC             80
#define REG_TEMP_MSB            96
#define REG_LAST                103

static int fd = -1;
static unsigned addr = 0x51;

static int rd(unsigned reg)
{
    struct {
        i2c_sendrecv_t  hdr;
        uint8_t         data[4];
    } msg;

    memset(&msg, 0, sizeof(msg));
    msg.hdr.slave.addr = addr;
    msg.hdr.slave.fmt = I2C_ADDRFMT_7BIT;
    msg.hdr.send_len = 1;
    msg.hdr.recv_len = 1;
    msg.hdr.stop = 1;
    msg.data[0] = (uint8_t)reg;
    const int err = devctl(fd, DCMD_I2C_SENDRECV, &msg, sizeof(msg), NULL);
    if (err != EOK) {
        fprintf(stderr, "wittypi: register %u: %s\n", reg, strerror(err));
        exit(EXIT_FAILURE);
    }
    return msg.data[0];
}

static unsigned rd16(unsigned reg)
{
    const unsigned msb = (unsigned)rd(reg);
    return (msb << 8) | (unsigned)rd(reg + 1U);
}

static unsigned bcd(int v)
{
    return (((unsigned)v >> 4) * 10U) + ((unsigned)v & 0x0fU);
}

int main(int argc, char **argv)
{
    const char  *path = "/dev/i2c1";
    int         opt, raw = 0;
    static const char *const states[] = { "off", "starting", "on", "stopping" };

    while ((opt = getopt(argc, argv, "d:a:r")) != -1) {
        switch (opt) {
        case 'd': path = optarg; break;
        case 'a': addr = (unsigned)strtoul(optarg, NULL, 0); break;
        case 'r': raw = 1; break;
        default:  return EXIT_FAILURE;
        }
    }
    fd = open(path, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "wittypi: %s: %s\n", path, strerror(errno));
        return EXIT_FAILURE;
    }

    const int id = rd(REG_FW_ID);
    printf("Firmware id 0x%02x, version %d.%d%s\n", id, rd(REG_FW_VERSION_MAJOR), rd(REG_FW_VERSION_MINOR),
           (id == 0x51) ? "" : "  (0x51 expected: is this a Witty Pi 5?)");
    printf("Vusb %u mV, Vin %u mV, Vout %u mV, Iout %u mA\n",
           rd16(REG_VUSB_MV), rd16(REG_VIN_MV), rd16(REG_VOUT_MV), rd16(REG_IOUT_MA));
    printf("Powered from %s\n", (rd(REG_POWER_MODE) == 0) ? "Vusb" : "Vin");
    const int state = rd(REG_RPI_STATE);
    const int reason = rd(REG_ACTION_REASON);
    printf("Raspberry Pi state: %s (%d); last action reasons: startup %d, shutdown %d\n",
           ((state >= 0) && (state <= 3)) ? states[state] : "?", state, reason >> 4, reason & 0x0f);
    printf("Watchdog: %d missed heartbeats allowed (0 = off), %d missed; power cut %d s after shutdown\n",
           rd(REG_CONF_WATCHDOG), rd(REG_MISSED_HEARTBEAT), rd(REG_CONF_POWER_CUT_DELAY));

    int t[7];
    for (unsigned i = 0; i < 7U; i++) {
        t[i] = rd(REG_RTC_SEC + i);         /* sec min hour weekday day month year */
    }
    printf("Clock: 20%02u-%02u-%02u %02u:%02u:%02u (weekday %d)\n",
           bcd(t[6]), bcd(t[5]), bcd(t[4]), bcd(t[2]), bcd(t[1]), bcd(t[0]), t[3]);

    /* TMP112: 12 bits, 0.0625 degrees a step */
    const int16_t temp = (int16_t)(((unsigned)rd(REG_TEMP_MSB) << 8) | (unsigned)rd(REG_TEMP_MSB + 1));
    printf("Temperature: %.1f C\n", (double)(temp >> 4) * 0.0625);

    if (raw) {
        for (unsigned reg = 0; reg <= REG_LAST; reg++) {
            if ((reg % 8U) == 0U) printf("%3u:", reg);
            printf(" %3d", rd(reg));
            if ((reg % 8U) == 7U) printf("\n");
        }
    }
    (void)close(fd);
    return EXIT_SUCCESS;
}
