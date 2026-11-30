/*
 * Polled SDIO host for the BCM2712's second SDHCI controller (the one the
 * Raspberry Pi 5's CYW43455 is wired to).
 */
#ifndef SDHC_H
#define SDHC_H

#include <stdint.h>
#include <stddef.h>

extern int sdhc_verbose;
extern int sdhc_1v8;          /* set before sdhc_init(): 1.8 V signalling in the host */

/* Map the controller, enumerate the SDIO card, 4-bit bus, hz clock. 0 = ok */
int sdhc_init(uint32_t hz);
void sdhc_fini(void);

int sdio_read_1(unsigned fn, uint32_t addr, uint8_t *val);
int sdio_write_1(unsigned fn, uint32_t addr, uint8_t val);
int sdio_set_blocklen(unsigned fn, unsigned len);
int sdio_function_enable(unsigned fn);
int sdio_function_disable(unsigned fn);

/* CMD53. incr: the register address increases (memory) or stays (FIFO) */
int sdio_read_ext(unsigned fn, uint32_t addr, void *buf, size_t len, int incr);
int sdio_write_ext(unsigned fn, uint32_t addr, const void *buf, size_t len, int incr);

uint64_t sdhc_now_ms(void);

#endif
