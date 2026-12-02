/*
 * i2c-scan: which addresses answer on an I2C bus.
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

int main(int argc, char **argv)
{
    const char  *path = "/dev/i2c1";
    int         opt, show = 0, found = 0, verbose = 0;
    int         errors[4] = { 0, 0, 0, 0 };      /* EIO (no acknowledge), ETIMEDOUT, EBUSY/EAGAIN, other */
    int         last_other = 0;

    while ((opt = getopt(argc, argv, "rv")) != -1) {
        if (opt == 'r') show = 1;
        else if (opt == 'v') verbose = 1;
        else return EXIT_FAILURE;
    }
    if (optind < argc) {
        path = argv[optind];
    }
    const int fd = open(path, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "i2c-scan: %s: %s\n", path, strerror(errno));
        return EXIT_FAILURE;
    }

    printf("     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\n");
    uint8_t answers[128] = { 0 };
    uint8_t values[128] = { 0 };
    for (unsigned addr = 0; addr < 0x80U; addr++) {
        struct {
            i2c_recv_t  hdr;
            uint8_t     data[1];
        } msg;

        if ((addr % 16U) == 0U) {
            printf("%02x: ", addr);
        }
        if ((addr < 0x08U) || (addr > 0x77U)) {
            printf("   ");              /* reserved addresses are left alone */
        }
        else {
            memset(&msg, 0, sizeof(msg));
            msg.hdr.slave.addr = addr;
            msg.hdr.slave.fmt = I2C_ADDRFMT_7BIT;
            msg.hdr.len = 1;
            msg.hdr.stop = 1;
            const int err = devctl(fd, DCMD_I2C_RECV, &msg, sizeof(msg), NULL);
            if (err == EIO) errors[0]++;
            else if (err == ETIMEDOUT) errors[1]++;
            else if ((err == EBUSY) || (err == EAGAIN)) errors[2]++;
            else if (err != EOK) { errors[3]++; last_other = err; }
            if (err == EOK) {
                printf("%02x ", addr);
                answers[addr] = 1;
                values[addr] = msg.data[0];
                found++;
            }
            else {
                printf("-- ");
            }
        }
        if ((addr % 16U) == 15U) {
            printf("\n");
        }
    }
    printf("%d device%s on %s\n", found, (found == 1) ? "" : "s", path);
    if (verbose) {
        printf("no acknowledge: %d, timed out: %d, bus busy: %d, other errors: %d",
               errors[0], errors[1], errors[2], errors[3]);
        if (errors[3] > 0) printf(" (last: %s)", strerror(last_other));
        printf("\n");
    }
    if (show) {
        for (unsigned addr = 0; addr < 0x80U; addr++) {
            if (answers[addr]) {
                printf("  0x%02x returned 0x%02x\n", addr, values[addr]);
            }
        }
    }
    (void)close(fd);
    return (found > 0) ? EXIT_SUCCESS : 2;
}
