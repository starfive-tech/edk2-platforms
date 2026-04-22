/** @file

  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved. <BR>

  SPDX-License-Identifier: BSD-2-Clause-Patent

**/

#include "EmacPhyYT8531Lib.h"

#define PHY_INVALID_ID           0xFFFF
#define PHY_SOFT_RST_TIMEOUT_MS  200000
#define PHY_AUTONEGO_TIMEOUT_MS  5000

typedef struct {
  CONST UINT8 Size;    /* Size of the bitfield, in bits */
  CONST UINT8 OffSet;  /* Offset from bit 0 */
  CONST UINT8 Default; /* Default value */
}PHY_REG_FIELD;

STATIC CONST PHY_REG_FIELD PhyDrGrp[] = {
  { 2, 4,  0x3 }, /* rgmii_sw_dr */
  { 1, 12, 0x1 }, /* rgmii_sw_dr_2 */
  { 3, 13, 0x6 }  /* rgmii_sw_dr_rxc */
};

STATIC CONST PHY_REG_FIELD PhyRxTcdGrp[] = {
  { 4, 10, 0x9 }, /* rx_delay_sel */
  { 4, 4,  0xf }, /* tx_delay_sel_fe */
  { 4, 0,  0xb }  /* tx_delay_sel */
};

STATIC CONST PHY_REG_FIELD PhyTxInvGrp[] = {
  { 1, 14, 0x0 }, /* tx_inverted_1000 */
  { 1, 14, 0x0 }, /* tx_inverted_100 */
  { 1, 14, 0x0 }  /* tx_inverted_10 */
};

STATIC CONST PHY_REG_FIELD PhyRxDEnGrp[] = {
  { 1, 8, 0x0 } /* rxc_dly_en */
};

STATIC CONST PHY_REG_FIELD SyncECfg[] = {
  { 1, 6, 0x0 }, /* en_sync_e */
};

STATIC
EFI_STATUS
EFIAPI
EmacPhyReadId (
  IN  PHY_INTERFACE  *PhyMdioInter,
  IN  UINT32         PhyAddr
  )
{
  EFI_STATUS    Status;
  UINT32        PhyId1;
  UINT32        PhyId2;

  Status = PhyMdioInter->PhyMdioRead (PhyAddr, PHY_MII_PHYSID1, &PhyId1,
                                      PhyMdioInter);
  if (EFI_ERROR (Status)) {
      return Status;
  }

  Status = PhyMdioInter->PhyMdioRead (PhyAddr, PHY_MII_PHYSID2, &PhyId2,
                                      PhyMdioInter);
  if (EFI_ERROR (Status)) {
      return Status;
  }

  if (PhyId1 == PHY_INVALID_ID || PhyId2 == PHY_INVALID_ID) {
    return EFI_NOT_FOUND;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyDetectDevice (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;
  UINT32      PhyAddr;

  for (PhyAddr = 0; PhyAddr < 32; PhyAddr++) {
    Status = EmacPhyReadId (PhyDev->PhyMdioInter, PhyAddr);
    if (EFI_ERROR(Status)) {
      continue;
    }

    PhyDev->PhyAddr = PhyAddr;
    return EFI_SUCCESS;
  }

  DEBUG ((DEBUG_INFO, "%a(): Fail to Detect Ethernet PHY!\n", __func__));
  return EFI_NOT_FOUND;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyCfgAdvert (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;
  UINT32      Advertise;
  UINT32      Adv;
  UINT32      Bmsr;
  UINT32      PrevAdv;
  UINT32      Supported;

  /* Advertise supported features */
  Advertise = PHY_GBIT_FEATURES_MSK;
  Supported = PHY_GBIT_FEATURES_MSK;

  /* Setup basic ethernet advertisement */
  Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_MII_ADVERTISE, &Adv, PhyDev->PhyMdioInter);
  if (EFI_ERROR (Status)) {
    return Status;
  }
  PrevAdv = Adv;

  Adv &= ~(PHY_AD_ALL_MSK | PHY_AD_100BASE4_MSK | PHY_AD_PAUSE_CAP_MSK |
     PHY_AD_PAUSE_ASYM_MSK);
  if (Advertise & PHY_AD_10_BASE_T_HALF_MSK) {
    Adv |= PHY_AD_10HALF_MSK;
  }
  if (Advertise & PHY_AD_10_BASE_T_FULL_MSK) {
    Adv |= PHY_AD_10FULL_MSK;
  }
  if (Advertise & PHY_AD_100_BASE_T_HALF_MSK) {
    Adv |= PHY_AD_100HALF_MSK;
  }
  if (Advertise & PHY_AD_100_BASE_T_FULL_MSK) {
    Adv |= PHY_AD_100FULL_MSK;
  }
  if (Advertise & PHY_AD_PAUSE_MSK) {
    Adv |= PHY_AD_PAUSE_CAP_MSK;
  }
  if (Advertise & PHY_AD_ASYM_PAUSE_MSK) {
    Adv |= PHY_AD_PAUSE_ASYM_MSK;
  }
  if (Advertise & PHY_AD_100_BASE_X_HALF_MSK) {
    Adv |= PHY_AD_1000XHALF_MSK;
  }
  if (Advertise & PHY_AD_100_BASE_X_FULL_MSK) {
    Adv |= PHY_AD_1000XFULL_MSK;
  }

  if (Adv != PrevAdv) {
    Status = PhyDev->PhyMdioInter->PhyMdioWrite (PhyDev->PhyAddr,
                     PHY_MII_ADVERTISE, Adv, PhyDev->PhyMdioInter);
    if (EFI_ERROR (Status)) {
      return Status;
    }
  }

  Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_MII_BMSR, &Bmsr, PhyDev->PhyMdioInter);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  /* Per 802.3-2008, Section 22.2.4.2.16 Extended status all
   * 1000Mbits/sec capable PHYs shall have the PHY_BSMR_ESTATEN_MSK bit set to a
   * logical 1.
   */
  if (!(Bmsr & PHY_BSMR_ESTATEN_MSK)) {
    return EFI_NOT_STARTED;
  }

  /* Setup gigabit ethernet advertisement */
  Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_MII_CTRL1000, &Adv, PhyDev->PhyMdioInter);
  if (EFI_ERROR (Status)) {
    return Status;
  }
  PrevAdv = Adv;

  Adv &= ~(PHY_AD_1000FULL_MSK | PHY_AD_1000HALF_MSK);

  if (Supported & (PHY_AD_1000_BASE_T_HALF_MSK |
        PHY_AD_1000_BASE_T_FULL_MSK)) {
    if (Advertise & PHY_AD_1000_BASE_T_HALF_MSK)
      Adv |= PHY_AD_1000HALF_MSK;
    if (Advertise & PHY_AD_1000_BASE_T_FULL_MSK)
      Adv |= PHY_AD_1000FULL_MSK;
  }

  /* Advertise gigabit ethernet */
  Status = PhyDev->PhyMdioInter->PhyMdioWrite (PhyDev->PhyAddr,
                   PHY_MII_CTRL1000, Adv, PhyDev->PhyMdioInter);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyRestartAutoNeg (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;
  UINT32      Reg;

  Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_MII_BMCR, &Reg, PhyDev->PhyMdioInter);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Reg |= (PHY_BMCR_ANENABLE_MSK | PHY_BMCR_ANRESTART_MSK);

  /* If negotiating, disable PHY isolation */
  Reg &= ~(PHY_BMCR_ISOLATE_MSK);

  Status = PhyDev->PhyMdioInter->PhyMdioWrite (PhyDev->PhyAddr,
                   PHY_MII_BMCR, Reg, PhyDev->PhyMdioInter);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyCfgAutoNego (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;

  Status = EmacPhyCfgAdvert (PhyDev);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = EmacPhyRestartAutoNeg (PhyDev);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyYt8531ReadExt (
  IN   PHY_DEVICE  *PhyDev,
  IN   UINT32      RegNum,
  OUT  UINT32      *Val
  )
{
  EFI_STATUS Status;

  Status = PhyDev->PhyMdioInter->PhyMdioWrite (PhyDev->PhyAddr,
                   PHY_REG_DEBUG_ADDR_OFFSET, RegNum, PhyDev->PhyMdioInter);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_REG_DEBUG_DATA, Val, PhyDev->PhyMdioInter);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyYt8531WriteExt (
  IN  PHY_DEVICE  *PhyDev,
  IN  UINT32      RegNum,
  IN  UINT16      Val
  )
{
  EFI_STATUS Status;

  Status = PhyDev->PhyMdioInter->PhyMdioWrite (PhyDev->PhyAddr,
                   PHY_REG_DEBUG_ADDR_OFFSET, RegNum, PhyDev->PhyMdioInter);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  Status = PhyDev->PhyMdioInter->PhyMdioWrite (PhyDev->PhyAddr,
                   PHY_REG_DEBUG_DATA, Val, PhyDev->PhyMdioInter);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyOfConfig (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;
  UINT32      Cfg;
  UINT32      Val;
  UINTN       Idx;

  /* Read en_ldo config */
  Cfg = SyncECfg[0].Default;
  if (Cfg != -1) {

    Status = EmacPhyYt8531ReadExt (PhyDev, PHY_SYNCE_CFG, &Val);
    if (EFI_ERROR(Status)) {
      return Status;
    }

    /* Check overflow in config */
    Cfg = (Cfg > ((1 << SyncECfg[0].Size) - 1)) ?
      ((1 << SyncECfg[0].Size) - 1) : Cfg;

    Val = BitFieldReplace(Val, SyncECfg[0].OffSet,
      SyncECfg[0].Size, Cfg);

    Status = EmacPhyYt8531WriteExt (PhyDev, PHY_SYNCE_CFG, Val);
    if (EFI_ERROR(Status)) {
      return Status;
    }
  }

  /* Read rxc_dly_en config */
  Cfg = PhyRxDEnGrp[0].Default;
  if (Cfg != -1) {

    Status = EmacPhyYt8531ReadExt (PhyDev, PHY_EXTREG_CHIP_CFG, &Val);
    if (EFI_ERROR(Status)) {
      return Status;
    }

    /* Check overflow in config */
    Cfg = (Cfg > ((1 << PhyRxDEnGrp[0].Size) - 1)) ?
      ((1 << PhyRxDEnGrp[0].Size) - 1) : Cfg;

    Val = BitFieldReplace(Val, PhyRxDEnGrp[0].OffSet,
      PhyRxDEnGrp[0].Size, Cfg);

    Status = EmacPhyYt8531WriteExt (PhyDev, PHY_EXTREG_CHIP_CFG, Val);
    if (EFI_ERROR(Status)) {
      return Status;
    }
  }

  Status = EmacPhyYt8531ReadExt (PhyDev, PHY_PAD_DRV_STRENGTH_CFG, &Val);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  for (Idx = 0; Idx < ARRAY_SIZE(PhyDrGrp); Idx++) {

    Cfg = PhyDrGrp[Idx].Default;

    /* Check overflow in config */
    Cfg = (Cfg > ((1 << PhyDrGrp[Idx].Size) - 1)) ?
      ((1 << PhyDrGrp[Idx].Size) - 1) : Cfg;

    Val = BitFieldReplace(Val, PhyDrGrp[Idx].OffSet,
        PhyDrGrp[Idx].Size, Cfg);
  }

  DEBUG((DEBUG_INFO, "%a(): Set Pad Drive Strength - Reg=0x%08x\n", __func__, Val));

  Status = EmacPhyYt8531WriteExt (PhyDev, PHY_PAD_DRV_STRENGTH_CFG, Val);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  Status = EmacPhyYt8531ReadExt (PhyDev, PHY_EXTREG_RGPHY_MII_CFG1, &Val);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  for (Idx = 0; Idx < ARRAY_SIZE(PhyRxTcdGrp); Idx++) {

    Cfg = PhyRxTcdGrp[Idx].Default;

    /* Check overflow in config */
    Cfg = (Cfg > ((1 << PhyRxTcdGrp[Idx].Size) - 1)) ?
      ((1 << PhyRxTcdGrp[Idx].Size) - 1) : Cfg;

    Val = BitFieldReplace(Val, PhyRxTcdGrp[Idx].OffSet,
        PhyRxTcdGrp[Idx].Size, Cfg);
  }

  DEBUG((DEBUG_INFO, "%a(): Set RGMII delay - Reg=0x%08x\n", __func__, Val));

  Status = EmacPhyYt8531WriteExt (PhyDev, PHY_EXTREG_RGPHY_MII_CFG1, Val);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyConfig (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;

  /* Configure autonegotiation */
  Status = EmacPhyCfgAutoNego (PhyDev);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  /* Set delay configuration */
  Status = EmacPhyOfConfig (PhyDev);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}


STATIC
EFI_STATUS
EFIAPI
EmacPhyCheckLinkStatus (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;
  UINT32      Reg;
  UINT32      Timeout;

  /*
   * Wait if the link is up, and autonegotiation is in progress
   * (ie - we're capable and it's not done)
   */
  Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_MII_BMSR, &Reg, PhyDev->PhyMdioInter);

  if (EFI_ERROR (Status)) {
    return Status;
  }

  /*
   * If we already saw the link up, and it hasn't gone down, then
   * we don't need to wait for autoneg again
   */
  if (PhyDev->PhyCurLink && (Reg & PHY_BSMR_LSTATUS_MSK)) {
    return EFI_SUCCESS;
  }

  if (!(Reg & PHY_BSMR_ANEGCOMPLETE_MSK)) {
    Timeout = PHY_AUTONEGO_TIMEOUT_MS;
    do {
      Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_MII_BMSR, &Reg, PhyDev->PhyMdioInter);
      if (EFI_ERROR (Status)) {
        return Status;
      }

      if (Reg & PHY_BSMR_ANEGCOMPLETE_MSK) {
        PhyDev->PhyCurLink = PHY_LINK_UP;
        return EFI_SUCCESS;
      }

      Timeout--;
      MicroSecondDelay (1000);
    } while(Timeout);

    if (!Timeout) {
      DEBUG ((DEBUG_INFO, "%a(): Auto negotiation TIMEOUT !\n", __func__));
      PhyDev->PhyCurLink = PHY_LINK_DOWN;
      return EFI_TIMEOUT;
    }
  } else {
    /* Read the link a second time to clear the latched state */
    Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_MII_BMSR, &Reg, PhyDev->PhyMdioInter);
    if (EFI_ERROR (Status)) {
      return Status;
    }

    PhyDev->PhyCurLink = (Reg & PHY_BSMR_LSTATUS_MSK) ? PHY_LINK_UP : PHY_LINK_DOWN;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyReadCapability (
  IN   PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;
  UINT32      Reg;
  UINT32      SpeedMode;

  Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                   PHY_REG_PHY_SPEC_STS, &Reg, PhyDev->PhyMdioInter);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  PhyDev->Duplex = (Reg & PHY_DUPLEX_MSK) >> PHY_DUPLEX_SHIFT;
  SpeedMode = (Reg & PHY_SPEED_MODE_MSK) >> PHY_SPEED_MODE_SHIFT;
  switch (SpeedMode) {
  case 2:
    PhyDev->Speed = PHY_SPD_1000;
    break;
  case 1:
    PhyDev->Speed = PHY_SPD_100;
    break;
  default:
    PhyDev->Speed = PHY_SPD_10;
    break;
  }

  return EFI_SUCCESS;
}


STATIC
EFI_STATUS
EFIAPI
EmacPhyYt8531Invert (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;
  UINT32      Inv10;
  UINT32      Inv100;
  UINT32      Inv1000;
  UINT32      Reg;

  Status = EmacPhyYt8531ReadExt (PhyDev, PHY_EXTREG_RGPHY_MII_CFG1, &Reg);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Inv10 = PhyTxInvGrp[2].Default;
  Inv100 = PhyTxInvGrp[1].Default;
  Inv1000 = PhyTxInvGrp[0].Default;

  switch (PhyDev->Speed) {
  case PHY_SPD_1000:
    Reg = BitFieldReplace(Reg, PhyTxInvGrp[0].OffSet,
        PhyTxInvGrp[0].Size, Inv1000);
    break;
  case PHY_SPD_100:
    Reg = BitFieldReplace(Reg, PhyTxInvGrp[1].OffSet,
        PhyTxInvGrp[1].Size, Inv100);
    break;
  case PHY_SPD_10:
    Reg = BitFieldReplace(Reg, PhyTxInvGrp[2].OffSet,
        PhyTxInvGrp[2].Size, Inv10);
    break;
  default:
    DEBUG ((DEBUG_INFO, "%a(): Invalid Speed!\n", __func__));
    break;
  }


  DEBUG((DEBUG_INFO, "%a(): Invert Tx for Speed %dMbps - Reg=0x%08x\n", __func__,
                        (PhyDev->Speed == PHY_SPD_1000) ? 1000 :
                        ((PhyDev->Speed == PHY_SPD_100) ? 100 : 10), Reg));

  Status = EmacPhyYt8531WriteExt (PhyDev, PHY_EXTREG_RGPHY_MII_CFG1, Reg);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
EmacPhyDxeInitialization (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;

  DEBUG ((DEBUG_INFO, "%a(): Started EMAC PHY initialization\n", __func__));

  /* Initialize PHY Link Status */
  PhyDev->PhyCurLink = PHY_LINK_DOWN;
  PhyDev->PhyPrevLink = PHY_LINK_DOWN;

  Status = EmacPhyDetectDevice (PhyDev);
  if (EFI_ERROR (Status)) {
    return EFI_NOT_FOUND;
  }

  /* PHY Reset */
  Status = EmacPhySoftReset (PhyDev);
  if (EFI_ERROR (Status)) {
    return EFI_DEVICE_ERROR;
  }

  /* PHY Config */
  Status = EmacPhyConfig (PhyDev);
  if (EFI_ERROR (Status)) {
    return EFI_DEVICE_ERROR;
  }

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
EmacPhyCheckLink (
  IN  PHY_DEVICE  *PhyDev,
  OUT BOOLEAN     *LinkChanged
  )
{
  EFI_STATUS  Status;

  Status = EmacPhyCheckLinkStatus (PhyDev);
  if (EFI_ERROR (Status)) {
    PhyDev->PhyCurLink = PHY_LINK_DOWN;
  } else {
    PhyDev->PhyCurLink = PHY_LINK_UP;
  }

  if (PhyDev->PhyPrevLink != PhyDev->PhyCurLink) {
    if (PhyDev->PhyCurLink == PHY_LINK_UP) {
      DEBUG ((DEBUG_INFO, "%a(): Link is up - Network Cable is Plugged\n",
                           __func__));

      Status = EmacPhyReadCapability (PhyDev);
      if (EFI_ERROR (Status)) {
        return Status;
      }

      Status = EmacPhyYt8531Invert (PhyDev);
      if (EFI_ERROR (Status)) {
        return Status;
      }
    } else {
      DEBUG ((DEBUG_INFO, "%a(): Link is Down - Network Cable is Unplugged?\n",
                            __func__));
      return EFI_NOT_READY;
    }
    *LinkChanged = TRUE;
  } else if (PhyDev->PhyCurLink == PHY_LINK_DOWN) {
    return EFI_NOT_READY;
  }

  PhyDev->PhyPrevLink = PhyDev->PhyCurLink;

  return EFI_SUCCESS;
}


EFI_STATUS
EFIAPI
EmacPhySoftReset (
  IN  PHY_DEVICE  *PhyDev
  )
{
  EFI_STATUS  Status;
  UINT32      Reg;
  UINT32      Timeout;

  /* PHY Basic Control Register reset */
  Status = PhyDev->PhyMdioInter->PhyMdioWrite (PhyDev->PhyAddr,
                   PHY_MII_BMCR, PHY_BMCR_RST_MSK, PhyDev->PhyMdioInter);
  if (EFI_ERROR(Status)) {
    return Status;
  }

  Timeout = PHY_SOFT_RST_TIMEOUT_MS;
  do {
    Status = PhyDev->PhyMdioInter->PhyMdioRead (PhyDev->PhyAddr,
                     PHY_MII_BMCR, &Reg, PhyDev->PhyMdioInter);

    if (EFI_ERROR(Status)) {
      return Status;
    }
    if ((Reg & PHY_BMCR_RST_MSK) == 0) {
      break;
    }
    MicroSecondDelay (1000);
    Timeout--;
  } while (Timeout);

  if (!Timeout) {
    DEBUG ((DEBUG_INFO, "%a(): Phy soft reset timeout\n", __func__));
    return EFI_TIMEOUT;
  }

  return EFI_SUCCESS;
}
