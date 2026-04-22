/** @file

  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved. <BR>

  SPDX-License-Identifier: BSD-2-Clause-Patent

**/

#ifndef PHY_DXE_H__
#define PHY_DXE_H__

#include <S5Base.h>

#include <Library/DebugLib.h>
#include <Library/EmacPhyLib.h>
#include <Library/TimerLib.h>

/* Advertisement Control Register */
#define PHY_AD_SLCT_MSK           0x001F  /* Selector bits                  */
#define PHY_AD_CSMA_MSK           BIT0    /* Only selector supported        */
#define PHY_AD_10HALF_MSK         BIT5    /* Try for 10mbps half-duplex     */
#define PHY_AD_1000XFULL_MSK      BIT5    /* Try for 1000BASE-X full-duplex */
#define PHY_AD_10FULL_MSK         BIT6    /* Try for 10mbps full-duplex     */
#define PHY_AD_1000XHALF_MSK      BIT6    /* Try for 1000BASE-X half-duplex */
#define PHY_AD_100HALF_MSK        BIT7    /* Try for 100mbps half-duplex    */
#define PHY_AD_1000XPAUSE_MSK     BIT7    /* Try for 1000BASE-X pause       */
#define PHY_AD_100FULL_MSK        BIT8    /* Try for 100mbps full-duplex    */
#define PHY_AD_1000XPSE_ASYM_MSK  BIT8    /* Try for 1000BASE-X asym pause  */
#define PHY_AD_100BASE4_MSK       BIT9    /* Try for 100mbps 4k packets     */
#define PHY_AD_PAUSE_CAP_MSK      BIT10   /* Try for pause                  */
#define PHY_AD_PAUSE_ASYM_MSK     BIT11   /* Try for asymetric pause        */
#define PHY_AD_RESV_MSK           BIT12   /* Unused...                      */
#define PHY_AD_RFAULT_MSK         BIT13   /* Say we can detect faults       */
#define PHY_AD_LPACK_MSK          BIT14   /* Ack link partners response     */
#define PHY_AD_NPAGE_MSK          BIT15   /* Next page bit                  */

#define ADVERTISE_FULL_MSK (PHY_AD_100FULL_MSK | PHY_AD_10FULL_MSK | PHY_AD_CSMA)
#define PHY_AD_ALL_MSK (PHY_AD_10HALF_MSK | PHY_AD_10FULL_MSK | \
                    PHY_AD_100HALF_MSK | PHY_AD_100FULL_MSK)

/* 1000BASE-T Control register */
#define PHY_AD_1000HALF_MSK BIT8  /* Advertise 1000BASE-T half duplex */
#define PHY_AD_1000FULL_MSK BIT9  /* Advertise 1000BASE-T full duplex */

/* Indicates what features are advertised or supported by the interface */
#define PHY_AD_10_BASE_T_HALF_MSK      BIT0
#define PHY_AD_10_BASE_T_FULL_MSK      BIT1
#define PHY_AD_100_BASE_T_HALF_MSK     BIT2
#define PHY_AD_100_BASE_T_FULL_MSK     BIT3
#define PHY_AD_1000_BASE_T_HALF_MSK    BIT4
#define PHY_AD_1000_BASE_T_FULL_MSK    BIT5
#define PHY_AD_AUTONEGO_MSK            BIT6
#define PHY_AD_TP_MSK                  BIT7
#define PHY_AD_AUI_MSK                 BIT8
#define PHY_AD_MII_MSK                 BIT9
#define PHY_AD_FIBRE_MSK               BIT10
#define PHY_AD_BNC_MSK                 BIT11
#define PHY_AD_10000_BASE_T_FULL_MSK   BIT12
#define PHY_AD_PAUSE_MSK               BIT13
#define PHY_AD_ASYM_PAUSE_MSK          BIT14
#define PHY_AD_250_BASE_X_FULL_MSK     BIT15
#define PHY_AD_Backplane_MSK           BIT16
#define PHY_AD_100_BASE_KX_FULL_MSK    BIT17
#define PHY_AD_1000_BASE_KX4_FULL_MSK  BIT18
#define PHY_AD_1000_BASE_KR_FULL_MSK   BIT19
#define PHY_AD_1000_BASE_R_FEC_MSK     BIT20
#define PHY_AD_100_BASE_X_HALF_MSK     BIT21
#define PHY_AD_100_BASE_X_FULL_MSK     BIT22

#define PHY_DEFAULT_FEATURES_MSK (PHY_AD_AUTONEGO_MSK | \
                              PHY_AD_TP_MSK | \
                              PHY_AD_MII_MSK)

#define PHY_10BT_FEATURES_MSK (PHY_AD_10_BASE_T_HALF_MSK | \
                           PHY_AD_10_BASE_T_FULL_MSK)

#define PHY_100BT_FEATURES_MSK (PHY_AD_100_BASE_T_HALF_MSK | \
                             PHY_AD_100_BASE_T_FULL_MSK)

#define PHY_1000BT_FEATURES_MSK (PHY_AD_1000_BASE_T_HALF_MSK | \
                             PHY_AD_1000_BASE_T_FULL_MSK)

#define PHY_BASIC_FEATURES_MSK (PHY_10BT_FEATURES_MSK | \
                            PHY_100BT_FEATURES_MSK | \
                            PHY_DEFAULT_FEATURES_MSK)

#define PHY_100BT1_FEATURES_MSK (PHY_AD_TP_MSK | \
                             PHY_AD_MII_MSK | \
                             PHY_AD_100_BASE_T_FULL_MSK)

#define PHY_GBIT_FEATURES_MSK (PHY_BASIC_FEATURES_MSK | \
                           PHY_1000BT_FEATURES_MSK)

#define PHY_10G_FEATURES_MSK (PHY_GBIT_FEATURES_MSK | \
                         PHY_AD_10000_BASE_T_FULL_MSK)

/* Basic Mode Status Register */
#define PHY_BSMR_ERCAP_MSK         BIT0  /* Ext-reg capability          */
#define PHY_BSMR_JCD_MSK           BIT1  /* Jabber detected             */
#define PHY_BSMR_LSTATUS_MSK       BIT2  /* Link status                 */
#define PHY_BSMR_ANEGCAPABLE_MSK   BIT3  /* Able to do auto-negotiation */
#define PHY_BSMR_RFAULT_MSK        BIT4  /* Remote fault detected       */
#define PHY_BSMR_ANEGCOMPLETE_MSK  BIT5  /* Auto-negotiation complete   */
#define PHY_BSMR_ESTATEN_MSK       BIT8  /* Extended Status in R15      */
#define PHY_BSMR_100HALF2_MSK      BIT9  /* Can do 100BASE-T2 HDX       */
#define PHY_BSMR_100FULL2_MSK      BIT10 /* Can do 100BASE-T2 FDX       */
#define PHY_BSMR_10HALF_MSK        BIT11 /* Can do 10mbps, half-duplex  */
#define PHY_BSMR_10FULL_MSK        BIT12 /* Can do 10mbps, full-duplex  */
#define PHY_BSMR_100HALF_MSK       BIT13 /* Can do 100mbps, half-duplex */
#define PHY_BSMR_100FULL_MSK       BIT14 /* Can do 100mbps, full-duplex */
#define PHY_BSMR_100BASE4_MSK      BIT15 /* Can do 100mbps, 4k packets  */

/* Generic MII Registers */
#define PHY_MII_BMCR         0x0000 /* Basic mode control register */
#define PHY_MII_BMSR         0x0001 /* Basic mode status register  */
#define PHY_MII_PHYSID1      0x0002 /* PHYS ID 1                   */
#define PHY_MII_PHYSID2      0x0003 /* PHYS ID 2                   */
#define PHY_MII_ADVERTISE    0x0004 /* Advertisement control reg   */
#define PHY_MII_LPA          0x0005 /* Link partner ability reg    */
#define PHY_MII_EXPANSION    0x0006 /* Expansion register          */
#define PHY_MII_CTRL1000     0x0009 /* 1000BASE-T control          */
#define PHY_MII_STAT1000     0x000A /* 1000BASE-T status           */
#define PHY_MII_MMD_CTRL     0x000D /* MMD Access Control Register */
#define PHY_MII_MMD_DATA     0x000E /* MMD Access Data Register    */
#define PHY_MII_ESTATUS      0x000F /* Extended Status             */
#define PHY_MII_DCOUNTER     0x0012 /* Disconnect counter          */
#define PHY_MII_FCSCOUNTER   0x0013 /* False carrier counter       */
#define PHY_MII_NWAYTEST     0x0014 /* N-way auto-neg test reg     */
#define PHY_MII_RERRCOUNTER  0x0015 /* Receive error counter       */
#define PHY_MII_SREVISION    0x0016 /* Silicon revision            */
#define PHY_MII_RESV1        0x0017 /* Unused...                   */
#define PHY_MII_LBRERROR     0x0018 /* Lpback, rx, bypass error    */
#define PHY_MII_PHYADDR      0x0019 /* PHY address                 */
#define PHY_MII_RESV2        0x001A /* Unused...                   */
#define PHY_MII_TPISTATUS    0x001B /* TPI status for 10mbps       */
#define PHY_MII_NCONFIG      0x001C /* Network interface config    */

/* Basic Mode Control Register */
#define PHY_BMCR_RESV_MSK       0x003F  /* Unused...                   */
#define PHY_BMCR_SPD1000_MSK    0x0040  /* MSB of Speed (1000)         */
#define PHY_BMCR_CTST_MSK       0x0080  /* Collision test              */
#define PHY_BMCR_FULLDPLX_MSK   0x0100  /* Full duplex                 */
#define PHY_BMCR_ANRESTART_MSK  0x0200  /* Auto negotiation restart    */
#define PHY_BMCR_ISOLATE_MSK    0x0400  /* Isolate data paths from MII */
#define PHY_BMCR_PDOWN_MSK      0x0800  /* Enable low power state      */
#define PHY_BMCR_ANENABLE_MSK   0x1000  /* Enable auto negotiation     */
#define PHY_BMCR_SPD100_MSK     0x2000  /* Select 100Mbps              */
#define PHY_BMCR_LOOPBACK_MSK   0x4000  /* TXD loopback bits           */
#define PHY_BMCR_RST_MSK        0x8000  /* Reset to default state      */
#define PHY_BMCR_SPD10_MSK      0x0000  /* Select 10Mbps               */

#define PHY_REG_PHY_SPEC_STS       0x0011
#define PHY_REG_DEBUG_ADDR_OFFSET  0x001E
#define PHY_REG_DEBUG_DATA         0x001F
#define PHY_EXTREG_CHIP_CFG        0xA001
#define PHY_EXTREG_RGPHY_MII_CFG1  0xA003
#define PHY_PAD_DRV_STRENGTH_CFG   0xA010
#define PHY_SYNCE_CFG              0xA012

#define PHY_DUPLEX_MSK        0x2000
#define PHY_DUPLEX_SHIFT      13
#define PHY_SPEED_MODE_MSK    0xc000
#define PHY_SPEED_MODE_SHIFT  14

#define PHY_RGPHY_MII_SW_DR_MSK   0x0030
#define PHY_RGPHY_MII_RXC_DR_MSK  0xE000

#endif /* PHY_DXE_H__ */
