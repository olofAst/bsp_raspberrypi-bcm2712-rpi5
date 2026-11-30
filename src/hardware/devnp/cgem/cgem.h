/*
 * Cadence GEM io-pkt driver for the Raspberry Pi 5 (RP1) on-board Ethernet.
 * Structure follows the BCM2711 GENET driver of the Raspberry Pi 4 BSP.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */
#ifndef CGEM_H_
#define CGEM_H_
#include <sys/io-pkt.h>
#include <net/if_ether.h>
#include <netdrvr/mdi.h>
#include <netdrvr/nicsupport.h>
#include <hw/nicinfo.h>
#include <sys/callout.h>
#include <sys/cache.h>
#include <hw/inout.h>
#include <sys/device.h>
#include <net/if_media.h>
#include <dev/mii/miivar.h>
#include <sys/syslog.h>
#include <sys/slogcodes.h>

#include "cgem_reg.h"

#define CGEM_ERROR(fmt, ...)   \
    do { slogf(_SLOGC_NETWORK, _SLOG_ERROR,"cgem:%s():%d: "fmt, \
            __func__, __LINE__, ##__VA_ARGS__); } while(0)
#define CGEM_WARNING(fmt, ...) \
    do { slogf(_SLOGC_NETWORK, _SLOG_WARNING,"cgem:%s():%d: "fmt, \
            __func__, __LINE__, ##__VA_ARGS__); } while(0)
#define CGEM_INFO(fmt, ...)    \
    do { slogf(_SLOGC_NETWORK, _SLOG_INFO,"cgem:%s():%d: "fmt, \
            __func__, __LINE__, ##__VA_ARGS__); } while(0)
#define CGEM_DEBUG(fmt, ...)   \
    do { slogf(_SLOGC_NETWORK, _SLOG_DEBUG1,"cgem:%s():%d: "fmt, \
            __func__, __LINE__, ##__VA_ARGS__); } while(0)

#define IS_BROADCAST(dptr) \
        ((dptr)[0] == 0xff && (dptr)[1] == 0xff && \
        (dptr)[2] == 0xff && (dptr)[3] == 0xff && \
        (dptr)[4] == 0xff && (dptr)[5] == 0xff)

#define CGEM_DEFAULT_PRIO       21
#define CGEM_NUM_RX             256
#define CGEM_NUM_TX             256
#define CGEM_RX_BUF_SIZE        1536        /* multiple of 64, fits a cluster */
#define CGEM_RX_OFFSET          2           /* aligns the IP header */
#define MDIO_MAX_PORT           31

typedef struct Cgem_t
{
    /* Do not change the order of the first three elements */
    struct device       sc_dev; /* common device */
    struct ethercom     sc_ec;  /* common ethernet */
    nic_config_t        cfg;    /* nic information */

    nic_stats_t         stats;
    struct cache_ctrl   cachectl;
    struct callout      mii_callout;
    struct mii_data     bsd_mii;

    struct _iopkt_self  *iopkt;
    struct _iopkt_inter inter;
    mdi_t               *mdi;

    uintptr_t           base;           /* GEM registers */
    uintptr_t           msix_cfg;       /* RP1 MSI-X configuration registers */
    uint64_t            bmstr;          /* bus (PCI) address = physical + bmstr */

    /* descriptor rings: one uncached, physically contiguous block */
    void                *ring_mem;
    size_t              ring_size;
    off64_t             ring_phys;
    unsigned            dwords;         /* 32-bit words per descriptor: 2, or 4 with 64-bit addressing */
    uint32_t            *rxd;
    uint32_t            *txd;
    struct mbuf         *rx_mb[CGEM_NUM_RX];
    struct mbuf         *tx_mb[CGEM_NUM_TX];
    uint8_t             tx_last[CGEM_NUM_TX];   /* slot ends a frame */

    unsigned            rx_idx;         /* next receive descriptor to look at */
    volatile unsigned   tx_head;        /* next free slot; written by cgem_start() only */
    volatile unsigned   tx_tail;        /* oldest slot in use; written by the interrupt handler only */

    volatile uint32_t   isr_status;
    int                 iid;
    int                 dma64;
    int                 probe_phy;
    int                 force_link;
    void                *sc_sdhook;
}Cgem;

/* Function prototypes */
int cgem_attach(struct device *, struct device *, void *);
int cgem_detach(struct device *, int);
int cgem_entry(void *dll_hdl, struct _iopkt_self *iopkt, char *options);
int cgem_init(struct ifnet *);
void cgem_stop(struct ifnet *, int);
void cgem_start(struct ifnet *);
void cgem_shutdown(void *);
int cgem_ioctl(struct ifnet *, unsigned long, caddr_t);

const struct sigevent * cgem_isr(void *, int);
int cgem_process_interrupt(void *, struct nw_work_thread *);
void cgem_rx_process(Cgem *, struct nw_work_thread *);
void cgem_tx_reap(Cgem *);
int cgem_rx_fill(Cgem *);
void cgem_rx_free(Cgem *);
void cgem_tx_free(Cgem *);
void cgem_set_link(Cgem *, int speed, int duplex);

int cgem_ext_phy_init(struct ifnet *, Cgem *);
void cgem_phy_rgmii_delays(Cgem *);
void cgem_phy_disable_eee(Cgem *);
int bsd_mii_mediachange(struct ifnet *);
void bsd_mii_initmedia(Cgem *);
void bsd_mii_finimedia(Cgem *);
void cgem_mdi_finiphy(Cgem *);

static inline uint32_t cgem_rd(Cgem *cgem, uint32_t reg)
{
    return in32(cgem->base + reg);
}

static inline void cgem_wr(Cgem *cgem, uint32_t reg, uint32_t val)
{
    out32(cgem->base + reg, val);
}

/* descriptor i of a ring */
static inline uint32_t *cgem_desc(Cgem *cgem, uint32_t *ring, unsigned i)
{
    return ring + (i * cgem->dwords);
}

static inline void cgem_desc_set_addr(Cgem *cgem, uint32_t *d, uint64_t bus, uint32_t flags)
{
    if (cgem->dma64) {
        d[2] = (uint32_t)(bus >> 32);
    }
    d[0] = (uint32_t)bus | flags;
}

#endif /* CGEM_H_ */
