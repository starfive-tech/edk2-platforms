/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#ifndef __EMAC_PHY_LIBRARY_H__
#define __EMAC_PHY_LIBRARY_H__

#include <Base.h>
#include <Uefi/UefiBaseType.h>

typedef struct _PHY_INTERFACE PHY_INTERFACE;

#define PHY_FULL_DUPLEX  1
#define PHY_HALF_DUPLEX  0
#define PHY_LINK_UP      1
#define PHY_LINK_DOWN    0

#define PHY_SPD_10      10
#define PHY_SPD_100     100
#define PHY_SPD_1000    1000
#define PHY_SPD_2500    2500
#define PHY_SPD_5000    5000
#define PHY_SPD_10000   10000
#define PHY_SPD_14000   14000
#define PHY_SPD_20000   20000
#define PHY_SPD_25000   25000
#define PHY_SPD_40000   40000
#define PHY_SPD_50000   50000
#define PHY_SPD_56000   56000
#define PHY_SPD_100000  100000
#define PHY_SPD_200000  200000
#define PHY_SPD_400000  400000

typedef struct {
  PHY_INTERFACE  *PhyMdioInter;
  UINT32         Duplex;
  UINT32         Speed;
  UINT32         PhyAddr;
  UINT32         PhyCurLink;
  UINT32         PhyPrevLink;
} PHY_DEVICE;

EFI_STATUS
EFIAPI
EmacPhyDxeInitialization (
  IN  PHY_DEVICE  *PhyDriver
  );

EFI_STATUS
EFIAPI
EmacPhyCheckLink (
  IN  PHY_DEVICE  *PhyDriver,
  OUT BOOLEAN     *LinkChanged
  );

EFI_STATUS
EFIAPI
EmacPhySoftReset (
  IN  PHY_DEVICE  *PhyDriver
  );

typedef
  EFI_STATUS
(EFIAPI *PHY_MDIO_WRITE) (
  IN  UINT32         Addr,
  IN  UINT32         Rda,
  IN  UINT32         Data,
  IN  PHY_INTERFACE  *PhyInter
);

typedef
  EFI_STATUS
(EFIAPI *PHY_MDIO_READ) (
  IN   UINT32         Addr,
  IN   UINT32         Rda,
  OUT  UINT32         *Data,
  IN   PHY_INTERFACE  *PhyInter
);

struct _PHY_INTERFACE {
  PHY_MDIO_WRITE  PhyMdioWrite;
  PHY_MDIO_READ   PhyMdioRead;
  UINT32          *PhyMdioAddr;
  UINT32          *PhyMdioData;
};

#endif //__EMAC_PHY_LIBRARY_H__
