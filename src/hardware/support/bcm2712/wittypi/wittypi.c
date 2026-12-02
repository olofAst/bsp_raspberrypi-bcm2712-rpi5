/*
 * wittypi: state of a Witty Pi 5 HAT, read over I2C, and its clock.
 *
 * Register numbers from UUGear's firmware, src/i2c.h in
 * https://github.com/uugear/Witty-Pi-5-Firmware . The HAT returns one
 * register per read: the register number is written, then one byte read.
 * A write is the register number followed by one byte.
 *
 * Registers 80 to 86 are passed through to the HAT's RX8025 clock chip: BCD,
 * except the weekday which is one bit per day (bit 0 = Sunday). The clock is
 * kept in UTC here.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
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
#define REG_ADMIN_SHUTDOWN       71      /* reading it is also the watchdog heartbeat */
#define ADMIN_TURN_RPI_OFF      1       /* the HAT asks for a shutdown, power is cut after the delay */
#define REG_CONF_WATCHDOG       29
#define REG_RTC_SEC             80
#define REG_TEMP_MSB            96
#define REG_LAST                103

static int fd = -1;
static unsigned addr = 0x51;

/* Read one register; -1 if the HAT does not answer. */
static int rd_try(unsigned reg)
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
    errno = devctl(fd, DCMD_I2C_SENDRECV, &msg, sizeof(msg), NULL);
    return (errno == EOK) ? msg.data[0] : -1;
}

static int rd(unsigned reg)
{
    const int v = rd_try(reg);
    if (v == -1) {
        fprintf(stderr, "wittypi: register %u: %s\n", reg, strerror(errno));
        exit(EXIT_FAILURE);
    }
    return v;
}

static void wr(unsigned reg, unsigned value)
{
    struct {
        i2c_send_t  hdr;
        uint8_t     data[4];
    } msg;

    memset(&msg, 0, sizeof(msg));
    msg.hdr.slave.addr = addr;
    msg.hdr.slave.fmt = I2C_ADDRFMT_7BIT;
    msg.hdr.len = 2;
    msg.hdr.stop = 1;
    msg.data[0] = (uint8_t)reg;
    msg.data[1] = (uint8_t)value;
    const int err = devctl(fd, DCMD_I2C_SEND, &msg, sizeof(msg), NULL);
    if (err != EOK) {
        fprintf(stderr, "wittypi: write register %u: %s\n", reg, strerror(err));
        exit(EXIT_FAILURE);
    }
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

static unsigned to_bcd(int v)
{
    return (((unsigned)v / 10U) << 4) | ((unsigned)v % 10U);
}

/* Read the HAT's clock; returns 0 if it does not hold a valid time. */
static int clock_read(struct tm *tm, int *wbits)
{
    int t[7];
    for (unsigned i = 0; i < 7U; i++) {
        t[i] = rd(REG_RTC_SEC + i);         /* sec min hour weekday day month year */
    }
    memset(tm, 0, sizeof(*tm));
    tm->tm_sec = (int)bcd(t[0]);
    tm->tm_min = (int)bcd(t[1]);
    tm->tm_hour = (int)bcd(t[2]);
    tm->tm_mday = (int)bcd(t[4]);
    tm->tm_mon = (int)bcd(t[5]) - 1;
    tm->tm_year = (int)bcd(t[6]) + 100;
    *wbits = t[3];
    return (tm->tm_sec < 60) && (tm->tm_min < 60) && (tm->tm_hour < 24) && (tm->tm_mday >= 1) &&
           (tm->tm_mday <= 31) && (tm->tm_mon >= 0) && (tm->tm_mon < 12);
}

/* Set the HAT's clock from the system time (UTC). */
static int clock_to_hat(void)
{
    struct timespec ts;
    struct tm       tm;

    /* start right after a second changes, so that the seven writes fit in it */
    do {
        (void)clock_gettime(CLOCK_REALTIME, &ts);
    } while (ts.tv_nsec > 100000000L);
    (void)gmtime_r(&ts.tv_sec, &tm);
    if ((tm.tm_year < 100) || (tm.tm_year > 199)) {
        fprintf(stderr, "wittypi: the system time is not in 2000..2099, set it first (date)\n");
        return EXIT_FAILURE;
    }
    wr(REG_RTC_SEC + 6U, to_bcd(tm.tm_year - 100));
    wr(REG_RTC_SEC + 5U, to_bcd(tm.tm_mon + 1));
    wr(REG_RTC_SEC + 4U, to_bcd(tm.tm_mday));
    wr(REG_RTC_SEC + 3U, 1U << (unsigned)tm.tm_wday);
    wr(REG_RTC_SEC + 2U, to_bcd(tm.tm_hour));
    wr(REG_RTC_SEC + 1U, to_bcd(tm.tm_min));
    wr(REG_RTC_SEC, to_bcd(tm.tm_sec));
    return EXIT_SUCCESS;
}

/* Set the system time from the HAT's clock (UTC). */
static int clock_from_hat(void)
{
    struct tm       tm;
    struct timespec ts;
    int             wbits;

    if (!clock_read(&tm, &wbits) || (tm.tm_year < 125)) {
        fprintf(stderr, "wittypi: the HAT's clock is not set (20%02d-%02d-%02d), system time left alone\n",
                tm.tm_year - 100, tm.tm_mon + 1, tm.tm_mday);
        return EXIT_FAILURE;
    }
    ts.tv_sec = timegm(&tm);
    ts.tv_nsec = 0;
    if (clock_settime(CLOCK_REALTIME, &ts) == -1) {
        perror("wittypi: clock_settime");
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}

/*
 * Wait for the HAT to ask for a shutdown (button, alarm, supply voltage,
 * temperature) and shut the system down before the HAT cuts the power.
 * Returns at once, without a message, if there is no Witty Pi 5.
 */
static int watch(void)
{
    unsigned failures = 0;

    if (rd_try(REG_FW_ID) != 0x51) {
        return EXIT_SUCCESS;
    }
    for (;;) {
        const int req = rd_try(REG_ADMIN_SHUTDOWN);
        if (req == ADMIN_TURN_RPI_OFF) {
            printf("wittypi: the HAT asks for a shutdown (power is cut in %d s)\n", rd_try(REG_CONF_POWER_CUT_DELAY));
            (void)fflush(stdout);
            sync();
            return system("shutdown -b");
        }
        /* one failed read is not a reason to stop: the bus is shared */
        failures = (req == -1) ? (failures + 1U) : 0U;
        if (failures >= 30U) {
            fprintf(stderr, "wittypi: the HAT stopped answering, not watching it any more\n");
            return EXIT_FAILURE;
        }
        (void)sleep(1);
    }
}

int main(int argc, char **argv)
{
    const char  *path = "/dev/i2c1";
    int         opt, raw = 0, set_hat = 0, set_sys = 0, quiet = 0, do_watch = 0;
    static const char *const states[] = { "off", "starting", "on", "stopping" };

    while ((opt = getopt(argc, argv, "d:a:rsgqw")) != -1) {
        switch (opt) {
        case 'd': path = optarg; break;
        case 'a': addr = (unsigned)strtoul(optarg, NULL, 0); break;
        case 'r': raw = 1; break;
        case 's': set_hat = 1; break;
        case 'g': set_sys = 1; break;
        case 'q': quiet = 1; break;
        case 'w': do_watch = 1; break;
        default:  return EXIT_FAILURE;
        }
    }
    fd = open(path, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "wittypi: %s: %s\n", path, strerror(errno));
        return EXIT_FAILURE;
    }

    if (set_hat && (clock_to_hat() != EXIT_SUCCESS)) {
        return EXIT_FAILURE;
    }
    if (set_sys && (clock_from_hat() != EXIT_SUCCESS)) {
        return EXIT_FAILURE;
    }
    if (do_watch) {
        return watch();
    }
    if (quiet) {
        return EXIT_SUCCESS;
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

    struct tm tm;
    int       wbits;
    static const char *const days[] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };
    const char *day = "?";
    const int valid = clock_read(&tm, &wbits);
    for (unsigned i = 0; i < 7U; i++) {
        if (wbits == (1 << i)) day = days[i];
    }
    printf("Clock: 20%02d-%02d-%02d %02d:%02d:%02d UTC (%s)%s\n",
           tm.tm_year - 100, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec, day,
           !valid ? "  (not a valid time)" : (tm.tm_year < 125) ? "  (not set)" : "");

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
