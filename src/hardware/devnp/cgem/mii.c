/*
 * Cadence GEM io-pkt driver: MDIO access and PHY handling.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */
#include "cgem.h"

static int cgem_mdio_wait(Cgem *cgem)
{
    int i;

    for (i = 0; i < 2000; i++) {
        if (cgem_rd(cgem, CGEM_NSR) & NSR_IDLE) {
            return 0;
        }
        nanospin_ns(1000);
    }
    return -1;
}

static void cgem_mdi_write(void *hdl, uint8_t phyid, uint8_t reg, uint16_t data)
{
    Cgem *cgem = hdl;

    cgem_wr(cgem, CGEM_MAN, MAN_SOF | MAN_WRITE | MAN_PHYA(phyid) | MAN_REGA(reg) | MAN_CODE | data);
    if (cgem_mdio_wait(cgem) != 0) {
        CGEM_ERROR("MDIO write timeout (phy %u reg %u)", phyid, reg);
    }
}

static uint16_t cgem_mdi_read(void *hdl, uint8_t phyid, uint8_t reg)
{
    Cgem *cgem = hdl;

    cgem_wr(cgem, CGEM_MAN, MAN_SOF | MAN_READ | MAN_PHYA(phyid) | MAN_REGA(reg) | MAN_CODE);
    if (cgem_mdio_wait(cgem) != 0) {
        CGEM_ERROR("MDIO read timeout (phy %u reg %u)", phyid, reg);
        return 0xffff;
    }
    return (uint16_t)cgem_rd(cgem, CGEM_MAN);
}

/*
 * Energy-Efficient Ethernet has to stay off. The MAC is not told about low
 * power idle, so with EEE negotiated the link sleeps between packets and the
 * first frame after every pause is lost (seen on a Pi 5: pings 2 ms apart get
 * through, pings 50 ms apart mostly do not). Raspberry Pi's Linux device tree
 * marks EEE as broken on this port for the same reason.
 *
 * The advertisement is register 7.60, reached through the clause 22 MMD
 * access registers 13 and 14. Call this before auto-negotiation is started.
 */
void cgem_phy_disable_eee(Cgem *cgem)
{
    const uint8_t phy = (uint8_t)cgem->cfg.phy_addr;

    cgem_mdi_write(cgem, phy, 13, 0x0007);      /* MMD 7: auto-negotiation */
    cgem_mdi_write(cgem, phy, 14, 0x003c);      /* register 60: EEE advertisement */
    cgem_mdi_write(cgem, phy, 13, 0x4007);      /* data, no post increment */
    cgem_mdi_write(cgem, phy, 14, 0x0000);      /* advertise no EEE mode */
}

/*
 * The Pi 5 wires its BCM54213PE in "rgmii-id" mode: the PHY has to add the
 * clock delays in both directions. This is what Linux's bcm54xx driver
 * programs for that mode. It is only done for a Broadcom PHY.
 */
void cgem_phy_rgmii_delays(Cgem *cgem)
{
    const uint8_t phy = (uint8_t)cgem->cfg.phy_addr;
    uint16_t val;

    if (cgem_mdi_read(cgem, phy, 2) != PHY_ID1_BROADCOM) {
        return;
    }

    /* RXC delay: auxiliary control register, "miscellaneous" shadow */
    cgem_mdi_write(cgem, phy, BCM54XX_AUXCTL, BCM54XX_AUXCTL_MISC_READ);
    val = cgem_mdi_read(cgem, phy, BCM54XX_AUXCTL);
    val |= BCM54XX_AUXCTL_MISC_SKEW;
    cgem_mdi_write(cgem, phy, BCM54XX_AUXCTL, BCM54XX_AUXCTL_MISC_WREN | BCM54XX_AUXCTL_MISC | val);

    /* TXC delay: clock alignment control shadow */
    cgem_mdi_write(cgem, phy, BCM54XX_SHD, BCM54XX_SHD_VAL(BCM54810_SHD_CLK_CTL));
    val = cgem_mdi_read(cgem, phy, BCM54XX_SHD) & 0x03ff;
    val |= BCM54810_SHD_CLK_CTL_GTXCLK_EN;
    cgem_mdi_write(cgem, phy, BCM54XX_SHD, BCM54XX_SHD_WRITE | BCM54XX_SHD_VAL(BCM54810_SHD_CLK_CTL) | val);

    if (cgem->cfg.verbose) {
        CGEM_INFO("Broadcom PHY: RGMII clock delays enabled");
    }
}

/* Called by the MDI library when the link state changes */
static void cgem_mdi_callback(void *handle, uint8_t phyaddr, uint8_t linkstate)
{
    Cgem *cgem        = handle;
    nic_config_t *cfg = &cgem->cfg;
    struct ifnet *ifp = &cgem->sc_ec.ec_if;
    const char *s;
    int mode;

    if (phyaddr != cfg->phy_addr) {
        return;
    }

    switch (linkstate) {
        case MDI_LINK_UP:
            if (MDI_GetActiveMedia(cgem->mdi, cfg->phy_addr, &mode) != MDI_LINK_UP) {
                mode = 0;
            }
            switch (mode) {
                case MDI_10bTFD:   s = "10 BaseT Full Duplex";   cfg->media_rate = 10 * 1000L;   cfg->duplex = 1; break;
                case MDI_10bT:     s = "10 BaseT Half Duplex";   cfg->media_rate = 10 * 1000L;   cfg->duplex = 0; break;
                case MDI_100bTFD:  s = "100 BaseT Full Duplex";  cfg->media_rate = 100 * 1000L;  cfg->duplex = 1; break;
                case MDI_100bT:    s = "100 BaseT Half Duplex";  cfg->media_rate = 100 * 1000L;  cfg->duplex = 0; break;
                case MDI_100bT4:   s = "100 BaseT4";             cfg->media_rate = 100 * 1000L;  cfg->duplex = 0; break;
                case MDI_1000bT:   s = "1000 BaseT Half Duplex"; cfg->media_rate = 1000 * 1000L; cfg->duplex = 0; break;
                case MDI_1000bTFD: s = "1000 BaseT Full Duplex"; cfg->media_rate = 1000 * 1000L; cfg->duplex = 1; break;
                default:           s = "Unknown";                cfg->media_rate = 0L;           cfg->duplex = 0; break;
            }
            cgem_set_link(cgem, (int)(cfg->media_rate / 1000L), cfg->duplex);
            CGEM_INFO("if=%s: Link up (%s)", cgem->sc_dev.dv_xname, s);
            if ((cfg->media_rate != 0) && (cfg->media_rate != 1000 * 1000L)) {
                /*
                 * RP1 feeds the MAC's transmit clock from its own clock
                 * generator (125 MHz for 1000BASE-T). Reprogramming it for
                 * 25 / 2.5 MHz is not implemented.
                 */
                CGEM_WARNING("link is not 1000 Mbit/s: the RP1 transmit clock is not changed, transmit may not work");
            }
            cfg->flags &= ~NIC_FLAG_LINK_DOWN;
            if_link_state_change(ifp, LINK_STATE_UP);
            break;

        case MDI_LINK_DOWN:
            cfg->media_rate = cfg->duplex = -1;
            cfg->flags |= NIC_FLAG_LINK_DOWN;
            CGEM_INFO("if=%s: Link down", cgem->sc_dev.dv_xname);
            MDI_AutoNegotiate(cgem->mdi, cfg->phy_addr, NoWait);
            if_link_state_change(ifp, LINK_STATE_DOWN);
            break;

        default:
            break;
    }
}

int cgem_ext_phy_init(struct ifnet *ifp, Cgem *cgem)
{
    nic_config_t *cfg = &cgem->cfg;
    int phy_idx, rc;

    rc = MDI_Register_Extended(cgem, cgem_mdi_write, cgem_mdi_read,
            cgem_mdi_callback, (mdi_t **)&cgem->mdi, NULL, 0, 0);
    if (rc != MDI_SUCCESS) {
        cgem->mdi = NULL;
        CGEM_ERROR("Failed to register with MDI");
        return ENODEV;
    }

    for (phy_idx = 0; phy_idx <= MDIO_MAX_PORT; phy_idx++) {
        if (MDI_FindPhy(cgem->mdi, phy_idx) == MDI_SUCCESS) {
            break;
        }
    }
    if (phy_idx > MDIO_MAX_PORT) {
        CGEM_ERROR("PHY not found (is it held in reset? gpio-rp1 set 32 op pd dh)");
        MDI_DeRegister(&cgem->mdi);
        return ENODEV;
    }
    cfg->phy_addr = phy_idx;
    cfg->connector = NIC_CONNECTOR_MII;

    rc = MDI_InitPhy(cgem->mdi, cfg->phy_addr);
    if (rc != MDI_SUCCESS) {
        CGEM_ERROR("Failed to initialize the PHY: %d", rc);
        MDI_DeRegister(&cgem->mdi);
        return ENODEV;
    }

    MDI_ResetPhy(cgem->mdi, phy_idx, WaitBusy);
    cgem_phy_rgmii_delays(cgem);
    cgem_phy_disable_eee(cgem);

    CGEM_INFO("PHY at address %d, vendor OUI %#x", phy_idx, cgem->mdi->PhyData[cfg->phy_addr]->VendorOUI);

    /* Start off down */
    MDI_PowerdownPhy(cgem->mdi, phy_idx);
    cfg->flags |= NIC_FLAG_LINK_DOWN;
    if_link_state_change(ifp, LINK_STATE_DOWN);

    callout_init(&cgem->mii_callout);

    return EOK;
}

void cgem_mdi_finiphy(Cgem *cgem)
{
    if (cgem->mdi != NULL) {
        MDI_DeRegister(&cgem->mdi);
    }
}
