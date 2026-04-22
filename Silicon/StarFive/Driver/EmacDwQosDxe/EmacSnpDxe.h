/** @file

  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved. <BR>

  SPDX-License-Identifier: BSD-2-Clause-Patent

**/


#ifndef __EMAC_SNP_DXE_H__
#define __EMAC_SNP_DXE_H__

#include <Library/BaseMemoryLib.h>
#include <Library/EmacPhyLib.h>
#include <Library/UefiLib.h>

#include <Protocol/ComponentName2.h>
#include <Protocol/DevicePath.h>
#include <Protocol/NonDiscoverableDevice.h>
#include <Protocol/SimpleNetwork.h>

#include "EmacDwQosDxe.h"

/*------------------------------------------------------------------------------
  Information Structure
------------------------------------------------------------------------------*/

extern EFI_COMPONENT_NAME_PROTOCOL   gSnpComponentName;
extern EFI_COMPONENT_NAME2_PROTOCOL  gSnpComponentName2;

#define EMAC_SNP_DRIVER_SIGNATURE   SIGNATURE_32('A', 'S', 'N', 'P')
#define INSTANCE_FROM_SNP_PROTO(a)  CR(a, SIMPLE_NETWORK_DRIVER_INSTANCE, \
                                       SnpProto, EMAC_SNP_DRIVER_SIGNATURE)

#define EMAC_SNP_TX_BUF_INCREMENT  32
#define EMAC_SNP_MAX_TX_BUF_NUM    (EMAC_SNP_TX_BUF_INCREMENT * \
                                    EMAC_DQ_ETH_BUFSIZE)

typedef struct {
  MAC_ADDR_DEVICE_PATH      MacAddrDP;
  EFI_DEVICE_PATH_PROTOCOL  End;
} SIMPLE_NETWORK_DEVICE_PATH;

typedef struct {
  UINT32                       Signature;
  EFI_HANDLE                   ControllerHandle;

  EFI_SIMPLE_NETWORK_PROTOCOL  SnpProto;
  EFI_SIMPLE_NETWORK_MODE      SnpMode;
  EFI_NETWORK_STATISTICS       NetStats;

  EMAC_DQ_DEVICE               EmacDev;
  PHY_DEVICE                   PhyDev;

  NON_DISCOVERABLE_DEVICE      *NonDisDev;

  EFI_LOCK                     Lock;

  /* Array of the recycled transmit buffer address */
  UINT64                       *RecycledTxBuf;

  /* The maximum number of recycled buffer pointers in RecycledTxBuf */
  UINT32                       MaxRecycledTxBuf;

  /* Current number of recycled buffer pointers in RecycledTxBuf0 */
  UINT32                       RecycledTxBufCount;

} SIMPLE_NETWORK_DRIVER_INSTANCE;


/*------------------------------------------------------------------------------

  UEFI-Compliant functions for EFI_SIMPLE_NETWORK_PROTOCOL

  Refer to the Simple Network Protocol section (24.1) in the UEFI 2.10
  Specification for related definitions

------------------------------------------------------------------------------*/

EFI_STATUS
EFIAPI
EmacSnpStart (
  IN  EFI_SIMPLE_NETWORK_PROTOCOL  *Snp
  );

EFI_STATUS
EFIAPI
EmacSnpStop (
  IN  EFI_SIMPLE_NETWORK_PROTOCOL  *Snp
  );

EFI_STATUS
EFIAPI
EmacSnpInitialize (
  IN  EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
  IN  UINTN                        ExtraRxBufferSize OPTIONAL,
  IN  UINTN                        ExtraTxBufferSize OPTIONAL
  );

EFI_STATUS
EFIAPI
EmacSnpReset (
  IN  EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
  IN  BOOLEAN                      ExtendedVerification
  );

EFI_STATUS
EFIAPI
EmacSnpShutdown (
  IN  EFI_SIMPLE_NETWORK_PROTOCOL  *Snp
  );

EFI_STATUS
EFIAPI
EmacSnpReceiveFilters (
  IN  EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
  IN  UINT32                       Enable,
  IN  UINT32                       Disable,
  IN  BOOLEAN                      ResetMCastFilter,
  IN  UINTN                        MCastFilterCnt  OPTIONAL,
  IN  EFI_MAC_ADDRESS              *MCastFilter    OPTIONAL
  );

EFI_STATUS
EFIAPI
EmacSnpStationAddress (
  IN  EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
  IN  BOOLEAN                      Reset,
  IN  EFI_MAC_ADDRESS              *NewMac
);

EFI_STATUS
EFIAPI
EmacSnpStatistics (
  IN       EFI_SIMPLE_NETWORK_PROTOCOL *Snp,
  IN       BOOLEAN                     Reset,
  IN  OUT  UINTN                       *StatSize,
      OUT  EFI_NETWORK_STATISTICS      *Statistics
  );

EFI_STATUS
EFIAPI
EmacSnpMcastIptoMac (
  IN       EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
  IN       BOOLEAN                      IsIpv6,
  IN       EFI_IP_ADDRESS               *Ip,
      OUT  EFI_MAC_ADDRESS              *McastMac
  );

EFI_STATUS
EFIAPI
EmacSnpNvData (
  IN       EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
  IN       BOOLEAN                      ReadWrite,
  IN       UINTN                        Offset,
  IN       UINTN                        BufferSize,
  IN  OUT  VOID                         *Buffer
  );

EFI_STATUS
EFIAPI
EmacSnpGetStatus (
  IN       EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
      OUT  UINT32                       *IrqStat  OPTIONAL,
      OUT  VOID                         **TxBuff  OPTIONAL
  );

EFI_STATUS
EFIAPI
EmacSnpTransmit (
  IN  EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
  IN  UINTN                        HdrSize,
  IN  UINTN                        BuffSize,
  IN  VOID                         *Data,
  IN  EFI_MAC_ADDRESS              *SrcAddr  OPTIONAL,
  IN  EFI_MAC_ADDRESS              *DstAddr  OPTIONAL,
  IN  UINT16                       *Protocol OPTIONAL
  );

EFI_STATUS
EFIAPI
EmacSnpReceive (
  IN       EFI_SIMPLE_NETWORK_PROTOCOL  *Snp,
      OUT  UINTN                        *HdrSize   OPTIONAL,
  IN  OUT  UINTN                        *BuffSize,
      OUT  VOID                         *Data,
      OUT  EFI_MAC_ADDRESS              *SrcAddr   OPTIONAL,
      OUT  EFI_MAC_ADDRESS              *DstAddr   OPTIONAL,
      OUT  UINT16                       *Protocol  OPTIONAL
  );

#endif /* __EMAC_SNP_DXE_H__ */
