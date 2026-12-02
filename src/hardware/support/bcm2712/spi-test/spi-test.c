/*
 * spi-test: one exchange on an spi-master device.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <hw/spi-master.h>

int main(int argc, char **argv)
{
    const char  *path = "/dev/spi0";
    unsigned    cs = 0, mode = 0, bits = 8, count = 16;
    uint32_t    hz = 1000000;
    int         opt;

    while ((opt = getopt(argc, argv, "d:c:s:m:b:n:")) != -1) {
        switch (opt) {
        case 'd': path = optarg; break;
        case 'c': cs = strtoul(optarg, NULL, 0); break;
        case 's': hz = strtoul(optarg, NULL, 0); break;
        case 'm': mode = strtoul(optarg, NULL, 0); break;
        case 'b': bits = strtoul(optarg, NULL, 0); break;
        case 'n': count = strtoul(optarg, NULL, 0); break;
        default:  return EXIT_FAILURE;
        }
    }
    const unsigned bytes = (bits <= 8U) ? 1U : ((bits <= 16U) ? 2U : 4U);
    if (optind < argc) {
        count = (unsigned)(argc - optind);
    }
    if ((count == 0U) || (count > 4096U) || ((count % bytes) != 0U)) {
        fprintf(stderr, "spi-test: %u bytes cannot be sent as words of %u bits\n", count, bits);
        return EXIT_FAILURE;
    }
    uint8_t *tx = malloc(count), *rx = malloc(count);
    for (unsigned i = 0; i < count; i++) {
        tx[i] = (optind < argc) ? (uint8_t)strtoul(argv[optind + i], NULL, 16) : (uint8_t)(0xa0U + i);
    }

    const int fd = spi_open(path);
    if (fd < 0) {
        fprintf(stderr, "spi-test: %s: %s\n", path, strerror(errno));
        return EXIT_FAILURE;
    }
    spi_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.mode = (bits & SPI_MODE_CHAR_LEN_MASK) | SPI_MODE_BODER_MSB;
    if (mode & 2U) cfg.mode |= SPI_MODE_CKPOL_HIGH;
    if (mode & 1U) cfg.mode |= SPI_MODE_CKPHASE_HALF;
    cfg.clock_rate = hz;
    int ret = spi_setcfg(fd, cs, &cfg);
    if (ret != EOK) {
        fprintf(stderr, "spi-test: cannot configure device %u: %s\n", cs, strerror(ret));
        return EXIT_FAILURE;
    }
    ret = spi_xchange(fd, cs, tx, rx, (int)count);
    if (ret != (int)count) {
        fprintf(stderr, "spi-test: exchange failed (%d)\n", ret);
        return EXIT_FAILURE;
    }
    printf("sent    :");
    for (unsigned i = 0; i < count; i++) printf(" %02x", tx[i]);
    printf("\nreceived:");
    for (unsigned i = 0; i < count; i++) printf(" %02x", rx[i]);
    printf("\n%s (device %u, mode %u, %u bits, %u Hz)\n",
           (memcmp(tx, rx, count) == 0) ? "received what was sent" : "received something else",
           cs, mode, bits, hz);
    (void)spi_close(fd);
    return (memcmp(tx, rx, count) == 0) ? EXIT_SUCCESS : 2;
}
