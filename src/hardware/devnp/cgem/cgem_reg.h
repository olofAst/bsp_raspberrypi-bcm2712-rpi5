/*
 * Cadence GEM (GXL) register definitions, as used in the Raspberry Pi RP1.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */
#ifndef CGEM_REG_H_
#define CGEM_REG_H_

/* Where the BSP puts RP1 (see msix-rp1) */
#define CGEM_BASE_ADDR          0x1f00100000ULL
#define CGEM_REG_SIZE           0x4000
#define CGEM_IRQ                166             /* RP1 irq 6 -> GIC 160 + 6 */

/* RP1 MSI-X configuration: the Ethernet interrupt is a level source that
 * has to be acknowledged before RP1 sends the next message */
#define RP1_MSIX_CFG_ADDR       0x1f00108000ULL
#define RP1_MSIX_CFG_SIZE       0x1000
#define RP1_MSIX_CFG_SET(irq)   (0x800 + 0x008 + ((irq) * 4))
#define RP1_MSIX_CFG_IACK       (1U << 2)
#define RP1_IRQ_ETH             6

#define CGEM_NCR                0x000   /* network control */
#define  NCR_RE                 (1U << 2)
#define  NCR_TE                 (1U << 3)
#define  NCR_MPE                (1U << 4)   /* management port (MDIO) enable */
#define  NCR_CLRSTAT            (1U << 5)
#define  NCR_TSTART             (1U << 9)
#define CGEM_NCFGR              0x004   /* network configuration */
#define  NCFGR_SPD              (1U << 0)   /* 100 Mbit/s */
#define  NCFGR_FD               (1U << 1)
#define  NCFGR_CAF              (1U << 4)   /* copy all frames (promiscuous) */
#define  NCFGR_MTI              (1U << 6)   /* multicast hash enable */
#define  NCFGR_GBE              (1U << 10)  /* 1000 Mbit/s */
#define  NCFGR_RBOF(n)          ((n) << 14) /* receive buffer offset */
#define  NCFGR_DRFCS            (1U << 17)  /* do not store the FCS */
#define  NCFGR_CLK(n)           ((n) << 18) /* MDC clock divisor */
#define  NCFGR_CLK_MASK         (7U << 18)
#define  NCFGR_DBW(n)           ((n) << 21) /* data bus width */
#define  NCFGR_DBW_MASK         (3U << 21)
#define CGEM_NSR                0x008   /* network status */
#define  NSR_IDLE               (1U << 2)   /* PHY management idle */
#define CGEM_DMACFG             0x010
#define  DMACFG_FBLDO(n)        ((n) << 0)
#define  DMACFG_RXBMS_FULL      (3U << 8)
#define  DMACFG_TXPBMS          (1U << 10)
#define  DMACFG_RXBS(n)         ((n) << 16) /* receive buffer size / 64 */
#define  DMACFG_ADDR64          (1U << 30)
#define CGEM_TSR                0x014
#define CGEM_RBQP               0x018
#define CGEM_TBQP               0x01c
#define CGEM_RSR                0x020
#define CGEM_ISR                0x024
#define CGEM_IER                0x028
#define CGEM_IDR                0x02c
#define CGEM_IMR                0x030
#define  INT_RCOMP              (1U << 1)
#define  INT_RXUBR              (1U << 2)
#define  INT_TXUBR              (1U << 3)
#define  INT_TUND               (1U << 4)
#define  INT_RLEX               (1U << 5)
#define  INT_TXERR              (1U << 6)
#define  INT_TCOMP              (1U << 7)
#define  INT_ROVR               (1U << 10)
#define  INT_HRESP              (1U << 11)
#define  INT_RX                 (INT_RCOMP | INT_RXUBR | INT_ROVR)
#define  INT_TX                 (INT_TCOMP | INT_TUND | INT_RLEX | INT_TXERR)
#define  INT_ALL                (INT_RX | INT_TX | INT_HRESP)
#define CGEM_MAN                0x034   /* PHY maintenance */
#define  MAN_SOF                (1U << 30)
#define  MAN_WRITE              (1U << 28)
#define  MAN_READ               (2U << 28)
#define  MAN_PHYA(n)            ((n) << 23)
#define  MAN_REGA(n)            ((n) << 18)
#define  MAN_CODE               (2U << 16)
#define CGEM_HRB                0x080   /* multicast hash */
#define CGEM_HRT                0x084
#define CGEM_SA1B               0x088   /* specific address 1 */
#define CGEM_SA1T               0x08c
#define CGEM_USRIO              0x0c0
#define  USRIO_RGMII            (1U << 0)
#define CGEM_MID                0x0fc
#define CGEM_DCFG1              0x280
#define  DCFG1_DBWDEF(v)        (((v) >> 25) & 7U)
#define CGEM_DCFG6              0x294
#define  DCFG6_DAW64            (1U << 23)
#define  DCFG6_QUEUE_MASK       0xfeU       /* priority queues 1..7 present */
#define CGEM_TBQP_Q(q)          (0x440 + (((q) - 1) * 4))
#define CGEM_RBQP_Q(q)          (0x480 + (((q) - 1) * 4))
#define CGEM_TBQPH              0x4c8
#define CGEM_RBQPH              0x4d4

/* Receive descriptor: word 0 = buffer address and ownership, word 1 = status */
#define RXD_USED                (1U << 0)   /* set by the MAC when a frame was stored */
#define RXD_WRAP                (1U << 1)
#define RXD_LEN(ctrl)           ((ctrl) & 0x1fffU)
#define RXD_SOF                 (1U << 14)
#define RXD_EOF                 (1U << 15)

/* Transmit descriptor: word 0 = buffer address, word 1 = control and status */
#define TXD_LEN_MASK            0x3fffU
#define TXD_LAST                (1U << 15)
#define TXD_ERR_MASK            (7U << 27)  /* late collision, AHB error, underrun */
#define TXD_WRAP                (1U << 30)
#define TXD_USED                (1U << 31)  /* owned by software */

/* Broadcom BCM54xx PHY (the Pi 5 has a BCM54213PE at address 1) */
#define PHY_OUI_BROADCOM        0x00AF37        /* as reported by the MDI library ... */
#define PHY_ID1_BROADCOM        0x600d          /* ... and as read from MII register 2 */
#define BCM54XX_AUXCTL          0x18
#define  BCM54XX_AUXCTL_MISC_READ   0x7007
#define  BCM54XX_AUXCTL_MISC_WREN   0x8000
#define  BCM54XX_AUXCTL_MISC_SKEW   0x0100      /* RGMII RXC delay */
#define  BCM54XX_AUXCTL_MISC        0x0007
#define BCM54XX_SHD                 0x1c
#define  BCM54XX_SHD_WRITE          0x8000
#define  BCM54XX_SHD_VAL(x)         (((x) & 0x1f) << 10)
#define  BCM54810_SHD_CLK_CTL       0x03
#define  BCM54810_SHD_CLK_CTL_GTXCLK_EN 0x0200  /* RGMII TXC delay */

#endif
