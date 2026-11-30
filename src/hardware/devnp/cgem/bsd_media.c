/*
 * $QNXLicenseC:
 * Copyright 2020, QNX Software Systems.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" basis,
 * WITHOUT WARRANTIES OF ANY KIND, either express or implied.
 *
 * This file may contain contributions from others, either as
 * contributors under the License or as licensors under other terms.
 * Please review this entire file for other proprietary rights or license
 * notices, as well as the QNX Development Suite License Guide at
 * http://licensing.qnx.com/license-guide/ for other information.
 * $
 */

#include "cgem.h"

static void cgem_MDI_MonitorPhy (void *arg)
{
    Cgem* cgem;
    cgem = arg;

    nic_config_t* cfg;
    cfg = &cgem->cfg;

    /*
     * We will probe the PHY if:
     *   probe_phy is set in cgem_attach()
     *   or the link is considered down
     */
    if (cgem->probe_phy || cfg->media_rate <= 0 || cfg->flags
            & NIC_FLAG_LINK_DOWN) {

        /*
         * Directly call drvr lib to probe PHY link state which in turn
         * will call cgem_mdi_callback() above if link state changes
         */
        MDI_MonitorPhy(cgem->mdi);
    }

    // restart timer to call us again in 2 seconds
    callout_msec(&cgem->mii_callout, 2 * 1000, cgem_MDI_MonitorPhy, cgem);
}

/*
 * This is a callback, made by the bsd media code.  We passed
 * a pointer to this function during the ifmedia_init() call
 * in bsd_mii_initmedia().  This function is called when
 * someone makes an ioctl into us, we call into the generic
 * ifmedia source, and it make this callback to actually
 * force the speed and duplex, just as if the user had
 * set the cmd line options
 */
int bsd_mii_mediachange (struct ifnet *ifp)
{
    Cgem *cgem        = ifp->if_softc;
    struct ifmedia *ifm = &cgem->bsd_mii.mii_media;
    nic_config_t *cfg   = &cgem->cfg;
    int user_duplex     = ifm->ifm_media & IFM_FDX ? 1 : 0;
    int user_media      = ifm->ifm_media & IFM_TMASK;
    int auto_neg;

    if (!(ifp->if_flags & IFF_UP)) {
    CGEM_WARNING("%s: cgem interface isn't up, ioctl ignored", __FUNCTION__);
    return EOK;
    }

    if (!(ifm->ifm_media & IFM_ETHER)) {
        return EOK;
    }

    /* Media is changing so link will be down until autoneg completes */
    cfg->flags |= NIC_FLAG_LINK_DOWN;
    if_link_state_change(ifp, LINK_STATE_DOWN);

    switch (user_media) {
        case IFM_NONE:      /* disable media */
            cfg->media_rate = 0;
            cfg->duplex = 0;

            /* Special case, shut down the PHY and bail out */
            // callout_stop(&cgem->mii_callout);
            MDI_DisableMonitor(cgem->mdi);
            MDI_PowerdownPhy(cgem->mdi, cfg->phy_addr);
            cfg->flags |= NIC_FLAG_LINK_DOWN;
            cgem->force_link = 0;
            if_link_state_change(ifp, LINK_STATE_DOWN);
            return EOK;
            break;

        case IFM_AUTO:      /* auto-select media */
            cfg->media_rate = -1;
            cfg->duplex = -1;
            cgem->force_link = -1;
            MDI_GetMediaCapable(cgem->mdi, cfg->phy_addr, &auto_neg);
            cgem->force_link = auto_neg;
            break;

        case IFM_10_T:      /* force 10baseT */
            cfg->media_rate = 10 * 1000L;
            cfg->duplex = user_duplex;
            cgem->force_link = (user_duplex > 0) ? MDI_10bTFD : MDI_10bT;
            break;

        case IFM_100_TX:    /* force 100baseTX */
            cfg->media_rate = 100 * 1000L;
            cfg->duplex = user_duplex;
            cgem->force_link = (user_duplex > 0) ? MDI_100bTFD : MDI_100bT;
            break;

        case IFM_1000_T:    /* force 1000baseT */
            cfg->media_rate = 1000 * 1000L;
            cfg->duplex = user_duplex;
            cgem->force_link = (user_duplex > 0) ? MDI_1000bTFD : MDI_1000bT;
            break;

        default:
            // should never happen
            CGEM_WARNING("network interface - unknown media:0x%X\n", user_media);
            return EOK;
            break;
    }

    MDI_PowerupPhy(cgem->mdi, cfg->phy_addr);
    cgem_phy_rgmii_delays(cgem);
    cgem_phy_disable_eee(cgem);
    MDI_EnableMonitor(cgem->mdi, 0);
    MDI_SetAdvert(cgem->mdi, cfg->phy_addr, cgem->force_link);
    MDI_AutoNegotiate(cgem->mdi, cfg->phy_addr, NoWait);

    callout_msec(&cgem->mii_callout, 3 * 1000, cgem_MDI_MonitorPhy, cgem);

    return EOK;
}

/*
 * This is a callback, made by the bsd media code.  We passed
 * a pointer to this function during the ifmedia_init() call
 * in bsd_mii_initmedia()
 */
static void bsd_mii_mediastatus (struct ifnet *ifp, struct ifmediareq *ifmr)
{
    Cgem   *cgem = ifp->if_softc;
    nic_config_t *cfg = &cgem->cfg;

    cgem->bsd_mii.mii_media_active = IFM_ETHER;
    cgem->bsd_mii.mii_media_status = IFM_AVALID;

    if (cfg->flags & NIC_FLAG_LINK_DOWN) {
        cgem->bsd_mii.mii_media_active |= IFM_NONE;
    } else {
        cgem->bsd_mii.mii_media_status |= IFM_ACTIVE;

        switch (cfg->media_rate) {
            case 10 * 1000L:
                cgem->bsd_mii.mii_media_active |= (cfg->duplex > 0) ? (IFM_10_T | IFM_FDX) : IFM_10_T;
                break;

            case 100 * 1000L:
                cgem->bsd_mii.mii_media_active |= (cfg->duplex > 0) ? (IFM_100_TX | IFM_FDX) : IFM_100_TX;
                break;

            case 1000 * 1000L:
                cgem->bsd_mii.mii_media_active |= (cfg->duplex > 0) ? (IFM_1000_T | IFM_FDX) : IFM_1000_T;
                break;

            case 0:
                cgem->bsd_mii.mii_media_active |= IFM_NONE;
                break;

            /* Fallthrough */
            default:
                CGEM_WARNING("unknown media:%X, forcing none.\n", cfg->media_rate);
        }
    }

    /* Stuff parameter values with hoked-up bsd values */
    ifmr->ifm_status = cgem->bsd_mii.mii_media_status;
    ifmr->ifm_active = cgem->bsd_mii.mii_media_active;
}

/*
 * This is called from cgem_attach() in cgem.c to hook up
 * to the bsd media structure.
 *
 * NOTE: Must call bsd_mii_finimedia() to free resources.
 */
void bsd_mii_initmedia(Cgem *cgem)
{
    nic_config_t *cfg = &cgem->cfg;
    struct ifmedia    *ifm = &cgem->bsd_mii.mii_media;
    cgem->bsd_mii.mii_ifp = &cgem->sc_ec.ec_if;

    ifmedia_init(&cgem->bsd_mii.mii_media, IFM_IMASK, bsd_mii_mediachange,
                                                       bsd_mii_mediastatus);

    /* No flow control is advertised: we do
     * NOT support flow control on all the media types
     */

    /* ifconfig cgem0 none  */
    ifmedia_add(ifm, IFM_ETHER|IFM_NONE, 0, NULL);

    /* ifconfig cgem0 auto */
    ifmedia_add(ifm, IFM_ETHER|IFM_AUTO, 0, NULL);

    /* ifconfig cgem0 10baseT (half duplex) */
    ifmedia_add(ifm, IFM_ETHER|IFM_10_T, 0, NULL);

    /* ifconfig cgem0 10baseT mediaopt full-duplex */
    ifmedia_add(ifm, IFM_ETHER|IFM_10_T|IFM_FDX, 0, NULL);

    /* ifconfig cgem0 100baseTX (half duplex) */
    ifmedia_add(ifm, IFM_ETHER|IFM_100_TX, 0, NULL);

    /* ifconfig cgem0 100baseTX mediaopt full-duplex (full duplex) */
    ifmedia_add(ifm, IFM_ETHER|IFM_100_TX|IFM_FDX, 0, NULL);

    /* ifconfig cgem0 1000baseT mediaopt full-duplex (full duplex) */
    ifmedia_add(ifm, IFM_ETHER|IFM_1000_T|IFM_FDX, 0, NULL);

    ifm->ifm_media = IFM_ETHER;

    switch (cfg->media_rate) {
        case -1:
            ifm->ifm_media = IFM_ETHER | IFM_AUTO;
            break;

        case 10*1000:
            ifm->ifm_media = IFM_ETHER | IFM_10_T;
            break;

        case 100*1000:
            ifm->ifm_media = IFM_ETHER | IFM_100_TX;
            break;

        case 1000*1000:
            ifm->ifm_media = IFM_ETHER | IFM_1000_T;
            break;

        case 0:
            ifm->ifm_media = IFM_ETHER | IFM_NONE;
            break;

        /* Fallthrough */
        default:
            CGEM_WARNING("unknown initial media forcing none.");
    }

    ifmedia_set(ifm, ifm->ifm_media);

}

/*
 * Free any memory associated with the bsd mii.
 * ifmedia_add() allocates memory and must be freed by
 * ifmedia_delete_instance().
 */
void bsd_mii_finimedia(Cgem *cgem)
{
    ifmedia_delete_instance(&cgem->bsd_mii.mii_media, IFM_INST_ANY);
}


#if defined(__QNXNTO__) && defined(__USESRCVERSION)
#include <sys/srcversion.h>
__SRCVERSION("$URL$ $Rev$")
#endif
