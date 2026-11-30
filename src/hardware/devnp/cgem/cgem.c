/*
 * Cadence GEM io-pkt driver for the Raspberry Pi 5 (RP1) on-board Ethernet.
 * Structure follows the BCM2711 GENET driver of the Raspberry Pi 4 BSP.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */

#include <io-pkt/iopkt_driver.h>

#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_types.h>
#include <netinet/ip.h>

#include <sys/io-pkt.h>
#include <sys/syspage.h>
#include <device_qnx.h>

#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/netbyte.h>

#include <drvr/hwinfo.h>

#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/netmgr.h>

#include <net/ifdrvcom.h>
#include <sys/sockio.h>

#include "cgem.h"
#include <atomic.h>

static void cgem_cleanup(Cgem *, int);
static void cgem_hw_stop(Cgem *);

struct _iopkt_drvr_entry IOPKT_DRVR_ENTRY_SYM(cgem) = IOPKT_DRVR_ENTRY_SYM_INIT(cgem_entry);

#ifdef VARIANT_a
#include <nw_dl.h>
/* This is what gets specified in the stack's dl.c */
struct nw_dll_syms cgem_syms[] = {
        {"iopkt_drvr_entry", &IOPKT_DRVR_ENTRY_SYM(cgem)},
        {NULL, NULL}
};
#endif

CFATTACH_DECL(cgem,
    sizeof(Cgem),
    NULL,
    cgem_attach,
    cgem_detach,
    NULL);

struct attach_args {
    char *options;
    struct _iopkt_self *iopkt;
};

static int cgem_detect(void)
{
    int                   ret;
    struct ifnet          *ifp;
    struct drvcom_config  *dcon;

    /* Check if the driver is already mounted by doing a "nicinfo" on each interface */
    dcon = (malloc)(sizeof(*dcon));
    if (dcon == NULL) {
        return ENOMEM;
    }

    IFNET_FOREACH(ifp) {
        dcon->dcom_cmd.ifdc_cmd = DRVCOM_CONFIG;
        dcon->dcom_cmd.ifdc_len = sizeof(dcon->dcom_config);
        ret = ifp->if_ioctl(ifp, SIOCGDRVCOM, (caddr_t)dcon);
        if ((ret == EOK) && !strcmp(ifp->if_xname, "cgem0")) {
            CGEM_ERROR("Driver already loaded for %s", ifp->if_xname);
            (free)(dcon);
            return EBUSY;
        }
    }
    (free)(dcon);

    return EOK;
}

int cgem_entry(void *dll_hdl, struct _iopkt_self *iopkt, char *options)
{
    struct device      *dev;
    struct attach_args attach_args;
    int32_t            single = 1;

    if (cgem_detect() != EOK) {
        return EBUSY;
    }

    memset(&attach_args, 0x00, sizeof(attach_args));
    attach_args.iopkt = iopkt;
    attach_args.options = options;

    dev = NULL; /* No Parent */
    if (dev_attach("cgem", options, &cgem_ca, &attach_args,
                &single, &dev, NULL) != EOK) {
        return ENODEV;
    }

    dev->dv_dll_hdl = dll_hdl;

    return EOK;
}

/* Called by io-pkt once cgem_process_interrupt() is done: let the MAC interrupt again */
static int cgem_enable_interrupt(void *arg)
{
    Cgem *cgem = arg;

    cgem_wr(cgem, CGEM_IER, INT_ALL);
    return 1;
}

static int cgem_get_board_mac_addr(uchar_t *mac)
{
    unsigned hwi_off = hwi_find_device("cgem", 0);

    if (hwi_off == HWI_NULL_OFF) {
        return ENODEV;
    }
    if (hwitag_find_nicaddr(hwi_off, NULL, mac) == -1) {
        return ENOENT;
    }
    return EOK;
}

static void cgem_parse_options(Cgem *cgem, char *options)
{
    static char *opts[] = { "bmstr", "verbose", "mac", NULL };
    char *value, *restore;
    int  i;

    while ((options != NULL) && (*options != '\0')) {
        restore = strchr(options, ',');
        switch (getsubopt(&options, opts, &value)) {
            case 0:
                if (value != NULL) {
                    cgem->bmstr = strtoull(value, NULL, 0);
                }
                break;
            case 1:
                cgem->cfg.verbose = (value != NULL) ? (int)strtoul(value, NULL, 0) : 1;
                break;
            case 2:
                if ((value != NULL) && (strlen(value) == 12)) {
                    for (i = 0; i < 6; i++) {
                        char b[3] = { value[i * 2], value[(i * 2) + 1], '\0' };
                        cgem->cfg.current_address[i] = (uint8_t)strtoul(b, NULL, 16);
                    }
                }
                break;
            default:
                /* not ours (dev_attach() options such as "unit=") */
                break;
        }
        /* getsubopt() cuts the string up; io-pkt still wants it whole */
        if (restore != NULL) {
            *restore = ',';
        }
    }
}

/*
 * Descriptor rings. One uncached, physically contiguous block holds the
 * receive ring, the transmit ring and a pair of dummy descriptors for the
 * priority queues this driver does not use (they share the upper address
 * bits with the main rings, so everything has to sit together).
 */
static int cgem_alloc_rings(Cgem *cgem)
{
    const size_t dsz = cgem->dwords * sizeof(uint32_t);
    size_t len;

    cgem->ring_size = (CGEM_NUM_RX + CGEM_NUM_TX + 2) * dsz;
    cgem->ring_mem = mmap(NULL, cgem->ring_size, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                          MAP_SHARED | MAP_ANON | MAP_PHYS, NOFD, 0);
    if (cgem->ring_mem == MAP_FAILED) {
        cgem->ring_mem = NULL;
        CGEM_ERROR("cannot allocate the descriptor rings: %s", strerror(errno));
        return ENOMEM;
    }
    if ((mem_offset64(cgem->ring_mem, NOFD, cgem->ring_size, &cgem->ring_phys, &len) == -1) ||
        (len < cgem->ring_size)) {
        CGEM_ERROR("descriptor rings are not contiguous");
        return ENOMEM;
    }
    if (!cgem->dma64 && (((uint64_t)cgem->ring_phys + cgem->bmstr + cgem->ring_size) > 0x100000000ULL)) {
        CGEM_ERROR("descriptor rings at %#llx are not reachable with 32-bit addressing",
                   (unsigned long long)cgem->ring_phys);
        return ENOMEM;
    }
    memset(cgem->ring_mem, 0, cgem->ring_size);
    cgem->rxd = cgem->ring_mem;
    cgem->txd = cgem->rxd + (CGEM_NUM_RX * cgem->dwords);
    return EOK;
}

static void cgem_set_macaddr(Cgem *cgem)
{
    const uint8_t * const a = cgem->cfg.current_address;

    cgem_wr(cgem, CGEM_SA1B, a[0] | (a[1] << 8) | (a[2] << 16) | ((uint32_t)a[3] << 24));
    cgem_wr(cgem, CGEM_SA1T, a[4] | (a[5] << 8));
}

static void cgem_hw_stop(Cgem *cgem)
{
    if (cgem->base == 0) {
        return;
    }
    cgem_wr(cgem, CGEM_IDR, ~0U);
    /* keep the management port alive for the PHY, stop everything else */
    cgem_wr(cgem, CGEM_NCR, NCR_MPE);
    (void)cgem_rd(cgem, CGEM_ISR);
    cgem_wr(cgem, CGEM_ISR, ~0U);
    cgem_wr(cgem, CGEM_TSR, ~0U);
    cgem_wr(cgem, CGEM_RSR, ~0U);
}

/* Things that never change: MDC clock, bus width, RGMII, MDIO enable */
static void cgem_hw_setup(Cgem *cgem)
{
    uint32_t ncfgr;

    cgem_hw_stop(cgem);
    cgem_wr(cgem, CGEM_NCR, NCR_MPE | NCR_CLRSTAT);
    cgem_wr(cgem, CGEM_NCR, NCR_MPE);

    /* MDC = pclk / 96 (divisor code 5): right for a pclk of up to 240 MHz */
    ncfgr = NCFGR_CLK(5);
    switch (DCFG1_DBWDEF(cgem_rd(cgem, CGEM_DCFG1))) {
        case 4:  ncfgr |= NCFGR_DBW(2); break;      /* 128 bit */
        case 2:  ncfgr |= NCFGR_DBW(1); break;      /* 64 bit */
        default: break;                             /* 32 bit */
    }
    cgem_wr(cgem, CGEM_NCFGR, ncfgr);
    cgem_wr(cgem, CGEM_USRIO, USRIO_RGMII);
}

/* Speed and duplex of the MAC follow what the PHY negotiated */
void cgem_set_link(Cgem *cgem, int speed, int duplex)
{
    uint32_t ncfgr = cgem_rd(cgem, CGEM_NCFGR) & ~(NCFGR_SPD | NCFGR_FD | NCFGR_GBE);

    if (speed == 1000) {
        ncfgr |= NCFGR_GBE;
    } else if (speed == 100) {
        ncfgr |= NCFGR_SPD;
    }
    if (duplex) {
        ncfgr |= NCFGR_FD;
    }
    cgem_wr(cgem, CGEM_NCFGR, ncfgr);
}

static void cgem_set_filter(Cgem *cgem)
{
    struct ifnet *ifp = &cgem->sc_ec.ec_if;
    uint32_t ncfgr = cgem_rd(cgem, CGEM_NCFGR) & ~(NCFGR_CAF | NCFGR_MTI);

    /*
     * Multicast: no attempt is made to compute the hash, every multicast
     * frame is accepted and the stack filters. Unicast is filtered by the
     * MAC unless the interface is promiscuous.
     */
    ifp->if_flags |= IFF_ALLMULTI;
    cgem_wr(cgem, CGEM_HRB, ~0U);
    cgem_wr(cgem, CGEM_HRT, ~0U);
    ncfgr |= NCFGR_MTI;
    if (ifp->if_flags & IFF_PROMISC) {
        ncfgr |= NCFGR_CAF;
    }
    cgem_wr(cgem, CGEM_NCFGR, ncfgr);
}

/* Bring the MAC up with fresh rings. Called with the interface stopped. */
static int cgem_hw_start(Cgem *cgem)
{
    const uint64_t rx_bus = (uint64_t)cgem->ring_phys + cgem->bmstr;
    const uint64_t tx_bus = rx_bus + ((uint64_t)CGEM_NUM_RX * cgem->dwords * sizeof(uint32_t));
    const uint64_t dummy_bus = tx_bus + ((uint64_t)CGEM_NUM_TX * cgem->dwords * sizeof(uint32_t));
    uint32_t * const dummy_tx = cgem_desc(cgem, cgem->txd, CGEM_NUM_TX);
    uint32_t * const dummy_rx = cgem_desc(cgem, cgem->txd, CGEM_NUM_TX + 1);
    uint32_t queues, dmacfg, ncfgr;
    unsigned i, q;

    cgem_hw_stop(cgem);

    cgem_tx_free(cgem);
    cgem_rx_free(cgem);
    for (i = 0; i < CGEM_NUM_TX; i++) {
        uint32_t * const d = cgem_desc(cgem, cgem->txd, i);
        cgem_desc_set_addr(cgem, d, 0, 0);
        d[1] = TXD_USED | ((i == CGEM_NUM_TX - 1) ? TXD_WRAP : 0);
    }
    cgem->tx_head = cgem->tx_tail = 0;
    cgem->rx_idx = 0;
    if (cgem_rx_fill(cgem) != EOK) {
        return ENOMEM;
    }

    /* unused priority queues: a ring of one descriptor that is never ready */
    cgem_desc_set_addr(cgem, dummy_tx, 0, 0);
    dummy_tx[1] = TXD_USED | TXD_WRAP;
    cgem_desc_set_addr(cgem, dummy_rx, 0, RXD_USED | RXD_WRAP);
    dummy_rx[1] = 0;
    queues = cgem_rd(cgem, CGEM_DCFG6) & DCFG6_QUEUE_MASK;
    for (q = 1; q < 8; q++) {
        if (queues & (1U << q)) {
            cgem_wr(cgem, CGEM_TBQP_Q(q), (uint32_t)dummy_bus);
            cgem_wr(cgem, CGEM_RBQP_Q(q), (uint32_t)(dummy_bus + (cgem->dwords * sizeof(uint32_t))));
        }
    }

    dmacfg = DMACFG_FBLDO(16) | DMACFG_RXBMS_FULL | DMACFG_TXPBMS | DMACFG_RXBS(CGEM_RX_BUF_SIZE / 64);
    if (cgem->dma64) {
        dmacfg |= DMACFG_ADDR64;
        cgem_wr(cgem, CGEM_RBQPH, (uint32_t)(rx_bus >> 32));
        cgem_wr(cgem, CGEM_TBQPH, (uint32_t)(tx_bus >> 32));
    }
    cgem_wr(cgem, CGEM_DMACFG, dmacfg);
    cgem_wr(cgem, CGEM_RBQP, (uint32_t)rx_bus);
    cgem_wr(cgem, CGEM_TBQP, (uint32_t)tx_bus);

    ncfgr = cgem_rd(cgem, CGEM_NCFGR) & (NCFGR_CLK_MASK | NCFGR_DBW_MASK | NCFGR_SPD | NCFGR_FD | NCFGR_GBE);
    ncfgr |= NCFGR_RBOF(CGEM_RX_OFFSET) | NCFGR_DRFCS;
    cgem_wr(cgem, CGEM_NCFGR, ncfgr);
    cgem_set_macaddr(cgem);
    cgem_set_filter(cgem);

    cgem_wr(cgem, CGEM_NCR, NCR_MPE | NCR_RE | NCR_TE);
    cgem_wr(cgem, CGEM_IER, INT_ALL);
    return EOK;
}

int cgem_attach(struct device *parent, struct device *self, void *aux)
{
    Cgem *cgem;
    struct ifnet *ifp;
    struct attach_args *attach_args;
    unsigned char board_mac[6];
    int err;

    attach_args = aux;
    cgem = (Cgem *)self;
    cgem->iopkt = attach_args->iopkt;

    ifp = &cgem->sc_ec.ec_if;
    ifp->if_softc = cgem;
    cgem->iid = -1;
    cgem->probe_phy = 1;

    strcpy(ifp->if_xname, cgem->sc_dev.dv_xname);
    strcpy((char *) cgem->cfg.uptype, "en");
    strcpy((char *) cgem->cfg.device_description, "cgem");

    cgem_parse_options(cgem, attach_args->options);

    cgem->inter.func   = cgem_process_interrupt;
    cgem->inter.enable = cgem_enable_interrupt;
    cgem->inter.arg    = cgem;
    if ((err = interrupt_entry_init(&cgem->inter, 0, NULL, IRUPT_PRIO_DEFAULT)) != EOK) {
        return err;
    }

    ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
    ifp->if_ioctl = cgem_ioctl;
    ifp->if_start = cgem_start;
    ifp->if_init = cgem_init;
    ifp->if_stop = cgem_stop;
    IFQ_SET_READY(&ifp->if_snd);

    cgem->cachectl.fd = NOFD;
    if (cache_init(0, &cgem->cachectl, NULL) == -1) {
        CGEM_ERROR("cache_init failed");
        cgem_cleanup(cgem, 0);
        return EINVAL;
    }

    if (ThreadCtl(_NTO_TCTL_IO_PRIV, 0) == -1) {
        CGEM_ERROR("ThreadCtl failed");
        cgem_cleanup(cgem, 0);
        return EINVAL;
    }

    cgem->base = (uintptr_t)mmap_device_memory(0, CGEM_REG_SIZE,
            PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, CGEM_BASE_ADDR);
    if (cgem->base == (uintptr_t)MAP_FAILED) {
        cgem->base = 0;
        CGEM_ERROR("cannot map the GEM registers");
        cgem_cleanup(cgem, 0);
        return EIO;
    }
    cgem->msix_cfg = (uintptr_t)mmap_device_memory(0, RP1_MSIX_CFG_SIZE,
            PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, RP1_MSIX_CFG_ADDR);
    if (cgem->msix_cfg == (uintptr_t)MAP_FAILED) {
        cgem->msix_cfg = 0;
        CGEM_ERROR("cannot map the RP1 MSI-X configuration");
        cgem_cleanup(cgem, 1);
        return EIO;
    }

    /*
     * RP1 not set up (msix-rp1 not run, or pciex4_reset=0 missing) reads as
     * 0xdeaddead or all ones; a GEM identifies itself in the module ID register.
     */
    {
        const uint32_t mid = cgem_rd(cgem, CGEM_MID);
        if ((mid == 0xdeaddeadU) || (mid == 0xffffffffU) || (mid == 0U)) {
            CGEM_ERROR("no Cadence GEM at %#llx (module id %#x): is RP1 configured?",
                       (unsigned long long)CGEM_BASE_ADDR, mid);
            cgem_cleanup(cgem, 1);
            return ENODEV;
        }
        cgem->dma64 = (cgem_rd(cgem, CGEM_DCFG6) & DCFG6_DAW64) ? 1 : 0;
        cgem->dwords = cgem->dma64 ? 4 : 2;
        CGEM_INFO("GEM module id %#x, %s-bit DMA addressing, DMA offset %#llx",
                  mid, cgem->dma64 ? "64" : "32", (unsigned long long)cgem->bmstr);
    }

    if ((cgem->sc_sdhook = shutdownhook_establish(cgem_shutdown, cgem)) == NULL) {
        CGEM_ERROR("shutdownhook_establish failed");
        cgem_cleanup(cgem, 1);
        return ENOMEM;
    }

    cgem->stats.un.estats.valid_stats = NIC_ETHER_STAT_INTERNAL_TX_ERRORS
            | NIC_ETHER_STAT_INTERNAL_RX_ERRORS;
    cgem->stats.valid_stats = NIC_STAT_TX_FAILED_ALLOCS
            | NIC_STAT_RX_FAILED_ALLOCS | NIC_STAT_RXED_MULTICAST
            | NIC_STAT_RXED_BROADCAST | NIC_STAT_TXED_BROADCAST
            | NIC_STAT_TXED_MULTICAST;

    cgem->cfg.priority = CGEM_DEFAULT_PRIO;
    cgem->cfg.lan = cgem->sc_dev.dv_unit;
    cgem->cfg.media_rate = -1;
    cgem->cfg.duplex = -1;
    cgem->force_link = -1;
    cgem->cfg.flags |= NIC_FLAG_LINK_DOWN | NIC_FLAG_MULTICAST;
    cgem->cfg.num_mem_windows = 1;
    cgem->cfg.mem_window_base[0] = CGEM_BASE_ADDR;
    cgem->cfg.mem_window_size[0] = CGEM_REG_SIZE;
    cgem->cfg.num_irqs = 1;
    cgem->cfg.irq[0] = CGEM_IRQ;
    cgem->cfg.mtu = (ETHER_MAX_LEN - ETHER_CRC_LEN);
    cgem->cfg.mru = (ETHER_MAX_LEN - ETHER_CRC_LEN);
    cgem->cfg.mac_length = ETHER_ADDR_LEN;

    if ((err = cgem_alloc_rings(cgem)) != EOK) {
        cgem_cleanup(cgem, 3);
        return err;
    }

    cgem_hw_setup(cgem);

    if (cgem_get_board_mac_addr(board_mac) == EOK) {
        memcpy(cgem->cfg.permanent_address, board_mac, ETHER_ADDR_LEN);
        if (memcmp(cgem->cfg.current_address, "\0\0\0\0\0\0", 6) == 0) {
            memcpy(cgem->cfg.current_address, board_mac, ETHER_ADDR_LEN);
        }
    }
    if (memcmp(cgem->cfg.current_address, "\0\0\0\0\0\0", 6) == 0) {
        CGEM_ERROR("no MAC address: none in the system page and no mac= option");
        cgem_cleanup(cgem, 3);
        return EINVAL;
    }

    err = cgem_ext_phy_init(ifp, cgem);
    if (err != EOK) {
        CGEM_ERROR("Failed to initialize the PHY");
        cgem_cleanup(cgem, 3);
        return EINVAL;
    }

    bsd_mii_initmedia(cgem);

    strcpy(ifp->if_xname, cgem->sc_dev.dv_xname);
    if_attach(ifp);
    ether_ifattach(ifp, cgem->cfg.current_address);

    return EOK;
}

int cgem_init(struct ifnet *ifp)
{
    Cgem *cgem = ifp->if_softc;
    int ret;

    cgem->cfg.mtu = ifp->if_mtu;
    cgem->cfg.mru = ifp->if_mtu;

    /* the stack may have been given a new address (ifconfig link ...) */
    memcpy(cgem->cfg.current_address, LLADDR(ifp->if_sadl), ETHER_ADDR_LEN);

    if ((ifp->if_flags & IFF_RUNNING) != 0) {
        /* already up: only the filter (promiscuous, multicast) can have changed */
        cgem_set_macaddr(cgem);
        cgem_set_filter(cgem);
        return EOK;
    }

    if ((ret = cgem_hw_start(cgem)) != EOK) {
        return ret;
    }

    if (cgem->iid == -1) {
        if ((ret = InterruptAttach_r(CGEM_IRQ, cgem_isr,
                   cgem, sizeof(*cgem), _NTO_INTR_FLAGS_TRK_MSK)) < 0) {
            CGEM_ERROR("Attaching interrupt %d failed", CGEM_IRQ);
            cgem_hw_stop(cgem);
            return -ret;
        }
        cgem->iid = ret;
    }
    /* make sure RP1 is not still waiting for an acknowledge from an earlier run */
    out32(cgem->msix_cfg + RP1_MSIX_CFG_SET(RP1_IRQ_ETH), RP1_MSIX_CFG_IACK);

    NW_SIGLOCK(&ifp->if_snd_ex, cgem->iopkt);
    ifp->if_flags_tx |= IFF_RUNNING;
    ifp->if_flags_tx &= ~IFF_OACTIVE;
    NW_SIGUNLOCK(&ifp->if_snd_ex, cgem->iopkt);
    ifp->if_flags |= IFF_RUNNING;
    bsd_mii_mediachange(ifp);

    return EOK;
}

void cgem_stop(struct ifnet *ifp, int disable)
{
    Cgem *cgem = ifp->if_softc;
    struct nw_work_thread *wtp = WTP;

    callout_stop(&cgem->mii_callout);
    MDI_DisableMonitor(cgem->mdi);

    cgem->cfg.flags |= NIC_FLAG_LINK_DOWN;
    if_link_state_change(ifp, LINK_STATE_DOWN);

    NW_SIGLOCK_P(&ifp->if_snd_ex, cgem->iopkt, wtp);
    ifp->if_flags &= ~IFF_RUNNING;
    ifp->if_flags_tx &= ~(IFF_OACTIVE | IFF_RUNNING);
    NW_SIGUNLOCK_P(&ifp->if_snd_ex, cgem->iopkt, wtp);

    cgem_hw_stop(cgem);
    MDI_PowerdownPhy(cgem->mdi, cgem->cfg.phy_addr);
}

int cgem_ioctl(struct ifnet *ifp, unsigned long cmd, caddr_t data)
{
    Cgem *cgem = ifp->if_softc;
    struct drvcom_config *dcfgp;
    struct drvcom_stats *dstp;
    struct ifdrv_com *ifdc;
    int error = 0;

    switch (cmd) {
        case SIOCGDRVCOM:
            ifdc = (struct ifdrv_com *) data;
            switch (ifdc->ifdc_cmd) {
                case DRVCOM_CONFIG:
                    dcfgp = (struct drvcom_config *) ifdc;
                    if (ifdc->ifdc_len != sizeof(nic_config_t)) {
                        error = EINVAL;
                        break;
                    }
                    memcpy(&dcfgp->dcom_config, &cgem->cfg, sizeof(cgem->cfg));
                    break;
                case DRVCOM_STATS:
                    dstp = (struct drvcom_stats *) ifdc;
                    if (ifdc->ifdc_len != sizeof(nic_stats_t)) {
                        error = EINVAL;
                        break;
                    }
                    memcpy(&dstp->dcom_stats, &cgem->stats, sizeof(cgem->stats));
                    break;
                default:
                    error = ENOTTY;
            }
            break;

        case SIOCSIFMEDIA:
        case SIOCGIFMEDIA:
        {
            struct ifreq *ifr = (struct ifreq *) data;
            error = ifmedia_ioctl(ifp, ifr, &cgem->bsd_mii.mii_media, cmd);
            break;
        }

        default:
            error = ether_ioctl(ifp, cmd, data);
            if (error == ENETRESET) {
                /* multicast list or flags changed */
                if ((ifp->if_flags & IFF_RUNNING) != 0) {
                    cgem_set_filter(cgem);
                }
                error = 0;
            }
            break;
    }
    return error;
}

static void cgem_cleanup(Cgem *cgem, int level)
{
    struct ifnet *ifp = &cgem->sc_ec.ec_if;

    switch (level) {
        case 5:
            ether_ifdetach(ifp);
            if_detach(ifp);
            /* Fallthrough */
        case 4:
            if (cgem->iid != -1) {
                InterruptDetach(cgem->iid);
                cgem->iid = -1;
            }
            bsd_mii_finimedia(cgem);
            cgem_mdi_finiphy(cgem);
            /* Fallthrough */
        case 3:
            shutdownhook_disestablish(cgem->sc_sdhook);
            cgem_tx_free(cgem);
            cgem_rx_free(cgem);
            if (cgem->ring_mem != NULL) {
                munmap(cgem->ring_mem, cgem->ring_size);
                cgem->ring_mem = NULL;
            }
            /* Fallthrough */
        case 1:
            if (cgem->msix_cfg) {
                munmap_device_memory((void *)cgem->msix_cfg, RP1_MSIX_CFG_SIZE);
                cgem->msix_cfg = 0;
            }
            if (cgem->base) {
                munmap_device_memory((void *)cgem->base, CGEM_REG_SIZE);
                cgem->base = 0;
            }
            /* Fallthrough */
        case 0:
            interrupt_entry_remove(&cgem->inter, NULL);
            break;
        default:
            break;
    }
}

int cgem_detach(struct device *dev, int flags)
{
    Cgem *cgem = (struct Cgem_t *)dev;
    struct ifnet *ifp = &cgem->sc_ec.ec_if;

    callout_stop(&cgem->mii_callout);
    cgem_stop(ifp, 1);
    cgem_cleanup(cgem, 5);
    cache_fini(&cgem->cachectl);

    return EOK;
}

void cgem_shutdown(void *arg)
{
    Cgem *cgem = arg;

    /* quiesce the hardware so that it does not write into memory after a reboot */
    cgem_hw_stop(cgem);
}

/*
 * Interrupt handler. The MAC interrupt is level triggered, RP1 turns the
 * level into one MSI-X message and then waits for an acknowledge:
 *   - latch and clear the cause, mask the MAC so that the line drops,
 *   - acknowledge to RP1, which re-arms the message,
 *   - let io-pkt run cgem_process_interrupt(); cgem_enable_interrupt()
 *     unmasks the MAC afterwards, and anything that arrived in between
 *     raises the line, and with it a new message, right then.
 */
const struct sigevent *
cgem_isr(void *arg, int iid)
{
    Cgem *cgem = arg;
    uint32_t status;

    status = cgem_rd(cgem, CGEM_ISR);
    cgem_wr(cgem, CGEM_ISR, status);        /* for a MAC configured write-one-to-clear */
    cgem_wr(cgem, CGEM_IDR, ~0U);
    out32(cgem->msix_cfg + RP1_MSIX_CFG_SET(RP1_IRQ_ETH), RP1_MSIX_CFG_IACK);

    if ((status & INT_ALL) == 0) {
        /* nothing for us: do not leave the MAC masked */
        cgem_wr(cgem, CGEM_IER, INT_ALL);
        return NULL;
    }
    atomic_set(&cgem->isr_status, status);
    return interrupt_queue(cgem->iopkt, &cgem->inter);
}
