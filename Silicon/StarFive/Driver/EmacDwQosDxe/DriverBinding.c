/** @file

  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved. <BR>

  SPDX-License-Identifier: BSD-2-Clause-Patent

**/

#include <Library/DebugLib.h>
#include <Library/DevicePathLib.h>
#include <Library/DmaLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/NetLib.h>
#include <Library/UefiBootServicesTableLib.h>

#include "EmacSnpDxe.h"


STATIC
EFI_STATUS
EFIAPI
DriverSupported (
  IN  EFI_DRIVER_BINDING_PROTOCOL *This,
  IN  EFI_HANDLE                  Controller,
  IN  EFI_DEVICE_PATH_PROTOCOL    *RemainingDevicePath
  );

STATIC
EFI_STATUS
EFIAPI
DriverStart (
  IN  EFI_DRIVER_BINDING_PROTOCOL *This,
  IN  EFI_HANDLE                  Controller,
  IN  EFI_DEVICE_PATH_PROTOCOL    *RemainingDevicePath
  );

STATIC
EFI_STATUS
EFIAPI
DriverStop (
  IN  EFI_DRIVER_BINDING_PROTOCOL *This,
  IN  EFI_HANDLE                  Controller,
  IN  UINTN                       NumberOfChildren,
  IN  EFI_HANDLE                  *ChildHandleBuffer
  );

STATIC
EFI_DRIVER_BINDING_PROTOCOL mDriverBinding = {
  DriverSupported,
  DriverStart,
  DriverStop,
  0xa,
  NULL,
  NULL
};

STATIC
SIMPLE_NETWORK_DEVICE_PATH PathTemplate = {
  {
    {
      MESSAGING_DEVICE_PATH, MSG_MAC_ADDR_DP,
      {(UINT8)(sizeof (MAC_ADDR_DEVICE_PATH)), (UINT8)((sizeof
        (MAC_ADDR_DEVICE_PATH)) >> 8)}
    },
    {{ 0 }},
    0
  },
  {
    END_DEVICE_PATH_TYPE,
    END_ENTIRE_DEVICE_PATH_SUBTYPE,
    {sizeof (EFI_DEVICE_PATH_PROTOCOL), 0}
  }
};

STATIC
EFI_STATUS
EFIAPI
DriverSupported (
  IN  EFI_DRIVER_BINDING_PROTOCOL *This,
  IN  EFI_HANDLE                  Controller,
  IN  EFI_DEVICE_PATH_PROTOCOL    *RemainingDevicePath
  )
{
  NON_DISCOVERABLE_DEVICE  *NonDisDev;
  EFI_STATUS               Status;

  /* Connect to the non-discoverable device */
  Status = gBS->OpenProtocol (Controller,
                              &gEdkiiNonDiscoverableDeviceProtocolGuid,
                              (VOID **)&NonDisDev,
                              This->DriverBindingHandle,
                              Controller,
                              EFI_OPEN_PROTOCOL_BY_DRIVER);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if (CompareGuid (NonDisDev->Type, &gStarFiveEmacNetNonDiscoverableDeviceGuid)) {
    Status = EFI_SUCCESS;
  } else {
    Status = EFI_UNSUPPORTED;
  }

  /* Close protocol after successful discovery */
  gBS->CloseProtocol (Controller,
                      &gEdkiiNonDiscoverableDeviceProtocolGuid,
                      This->DriverBindingHandle,
                      Controller);

  return Status;
}

STATIC
EFI_STATUS
EFIAPI
DriverStart (
  IN  EFI_DRIVER_BINDING_PROTOCOL *This,
  IN  EFI_HANDLE                  Controller,
  IN  EFI_DEVICE_PATH_PROTOCOL    *RemainingDevicePath
  )
{
  EFI_STATUS                      Status;
  SIMPLE_NETWORK_DRIVER_INSTANCE  *SnpInst;
  EFI_SIMPLE_NETWORK_MODE         *SnpMode;
  SIMPLE_NETWORK_DEVICE_PATH      *DevicePath;

  /* Allocate resources for driver private data */
  SnpInst = AllocatePages (EFI_SIZE_TO_PAGES (sizeof
                           (SIMPLE_NETWORK_DRIVER_INSTANCE)));
  if (SnpInst == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  Status = gBS->OpenProtocol (Controller,
                              &gEdkiiNonDiscoverableDeviceProtocolGuid,
                              (VOID **)&SnpInst->NonDisDev,
                              This->DriverBindingHandle,
                              Controller,
                              EFI_OPEN_PROTOCOL_BY_DRIVER);

  DevicePath = (SIMPLE_NETWORK_DEVICE_PATH*)AllocateCopyPool
                (sizeof (SIMPLE_NETWORK_DEVICE_PATH), &PathTemplate);
  if (DevicePath == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  SnpInst->Signature = EMAC_SNP_DRIVER_SIGNATURE;

  EfiInitializeLock (&SnpInst->Lock, TPL_CALLBACK);

  /* Initialize pointers */
  SnpMode = &SnpInst->SnpMode;
  SnpInst->SnpProto.Mode = SnpMode;

  /* Initialize MAC controller base address */
  SnpInst->EmacDev.MacBase = (EMAC_DQ_MAC_REGS*)
         (SnpInst->NonDisDev->Resources[0].AddrRangeMin + EMAC_DQ_MAC_REGS_OFF);
  SnpInst->EmacDev.MtlBase = (EMAC_DQ_MTL_REGS*)
         (SnpInst->NonDisDev->Resources[0].AddrRangeMin + EMAC_DQ_MTL_REGS_OFF);
  SnpInst->EmacDev.DmaBase = (EMAC_DQ_DMA_REGS*)
         (SnpInst->NonDisDev->Resources[0].AddrRangeMin + EMAC_DQ_DMA_REGS_OFF);

  /* Assign fields and function pointers */
  SnpInst->SnpProto.Revision = EFI_SIMPLE_NETWORK_PROTOCOL_REVISION;
  SnpInst->SnpProto.Start = EmacSnpStart;
  SnpInst->SnpProto.Stop = EmacSnpStop;
  SnpInst->SnpProto.WaitForPacket = NULL;
  SnpInst->SnpProto.Initialize = EmacSnpInitialize;
  SnpInst->SnpProto.Reset = EmacSnpReset;
  SnpInst->SnpProto.Shutdown = EmacSnpShutdown;
  SnpInst->SnpProto.ReceiveFilters = EmacSnpReceiveFilters;
  SnpInst->SnpProto.StationAddress = EmacSnpStationAddress;
  SnpInst->SnpProto.Statistics = EmacSnpStatistics;
  SnpInst->SnpProto.MCastIpToMac = EmacSnpMcastIptoMac;
  SnpInst->SnpProto.NvData = EmacSnpNvData;
  SnpInst->SnpProto.GetStatus = EmacSnpGetStatus;
  SnpInst->SnpProto.Transmit = EmacSnpTransmit;
  SnpInst->SnpProto.Receive = EmacSnpReceive;
  SnpInst->RecycledTxBuf = AllocatePool (sizeof (UINT64) * EMAC_SNP_TX_BUF_INCREMENT);
  if (SnpInst->RecycledTxBuf == NULL) {
    Status = EFI_OUT_OF_RESOURCES;
  }
  SnpInst->MaxRecycledTxBuf = EMAC_SNP_TX_BUF_INCREMENT;
  SnpInst->RecycledTxBufCount = 0;

  /* Populate Simple Network Protocol */
  SnpMode->State = EfiSimpleNetworkStopped;
  SnpMode->HwAddressSize = NET_ETHER_ADDR_LEN;
  SnpMode->MediaHeaderSize = sizeof (ETHER_HEAD);
  SnpMode->MaxPacketSize = EFI_PAGE_SIZE; /* Preamble + SOF + Ether Frame (with VLAN tag + 4bytes) */
  SnpMode->NvRamSize = 0;       /* NVRAM device is not attached to the network interface */
  SnpMode->NvRamAccessSize = 0; /* NVRAM device is not attached to the network interface */

  /* Update network mode information */
  SnpMode->ReceiveFilterMask = EFI_SIMPLE_NETWORK_RECEIVE_UNICAST     |
                               EFI_SIMPLE_NETWORK_RECEIVE_MULTICAST   |
                               EFI_SIMPLE_NETWORK_RECEIVE_BROADCAST   |
                               EFI_SIMPLE_NETWORK_RECEIVE_PROMISCUOUS |
                               EFI_SIMPLE_NETWORK_RECEIVE_PROMISCUOUS_MULTICAST;

  /* Receive filter is not use */
  SnpMode->ReceiveFilterSetting = 0;

  /* EMAC has 64bit hash table, can filter 64 MCast MAC Addresses */
  SnpMode->MaxMCastFilterCount = MAX_MCAST_FILTER_CNT;
  SnpMode->MCastFilterCount = 0;
  ZeroMem (&SnpMode->MCastFilter, MAX_MCAST_FILTER_CNT * sizeof (EFI_MAC_ADDRESS));

  /* Set current address: HW MAC address for the network interface */
  SnpMode->CurrentAddress.Addr[0] = 0xc6;
  SnpMode->CurrentAddress.Addr[1] = 0x00;
  SnpMode->CurrentAddress.Addr[2] = 0x4c;
  SnpMode->CurrentAddress.Addr[3] = 0xb3;
  SnpMode->CurrentAddress.Addr[4] = 0x22;
  SnpMode->CurrentAddress.Addr[5] = 0xe7;

  /* Set broadcast address: HW MAC address for broadcast packets */
  SetMem (&SnpMode->BroadcastAddress, sizeof (EFI_MAC_ADDRESS), 0xFF);

  /* Set permanent addess: HW MAC address for the network interface */
  CopyMem (&SnpMode->PermanentAddress, &SnpMode->CurrentAddress, NET_ETHER_ADDR_LEN);

  /* Set the interface type (1: Ethernet or 6: IEEE 802 Networks) */
  SnpMode->IfType = NET_IFTYPE_ETHERNET;

  /* Mac address is changeable as it is loaded from erasable memory */
  SnpMode->MacAddressChangeable = TRUE;

  /* Can only transmit one packet at a time */
  SnpMode->MultipleTxSupported = FALSE;

  /* MediaPresent checks for cable connection and partner link */
  SnpMode->MediaPresentSupported = TRUE;
  SnpMode->MediaPresent = FALSE;

  /* Assign fields for device path */
  CopyMem (&DevicePath->MacAddrDP.MacAddress,
           &SnpInst->SnpProto.Mode->CurrentAddress, NET_ETHER_ADDR_LEN);
  DevicePath->MacAddrDP.IfType = SnpInst->SnpProto.Mode->IfType;

  Status = gBS->InstallMultipleProtocolInterfaces (
                  &Controller,
                  &gEfiSimpleNetworkProtocolGuid, &(SnpInst->SnpProto),
                  &gEfiDevicePathProtocolGuid, DevicePath,
                  NULL
                  );

  if (EFI_ERROR(Status)) {
    gBS->CloseProtocol (Controller,
                        &gEdkiiNonDiscoverableDeviceProtocolGuid,
                        This->DriverBindingHandle,
                        Controller);

    FreePages (SnpInst, EFI_SIZE_TO_PAGES (sizeof (SIMPLE_NETWORK_DRIVER_INSTANCE)));
  } else {
    SnpInst->ControllerHandle = Controller;
  }

  return Status;
}

STATIC
EFI_STATUS
EFIAPI
DriverStop (
  IN  EFI_DRIVER_BINDING_PROTOCOL *This,
  IN  EFI_HANDLE                  Controller,
  IN  UINTN                       NumberOfChildren,
  IN  EFI_HANDLE                  *ChildHandleBuffer
  )
{
  EFI_STATUS                   Status;
  EFI_SIMPLE_NETWORK_PROTOCOL  *SnpProtocol;
  SIMPLE_NETWORK_DRIVER_INSTANCE        *SnpInst;

  Status = gBS->HandleProtocol (
                  Controller,
                  &gEfiSimpleNetworkProtocolGuid,
                  (VOID **)&SnpProtocol
                );
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "%a: HandleProtocol: %r\n", __func__, Status));
    return Status;
  }

  SnpInst = INSTANCE_FROM_SNP_PROTO(SnpProtocol);

  Status = gBS->UninstallMultipleProtocolInterfaces (
                  Controller,
                  &gEfiSimpleNetworkProtocolGuid,
                  &SnpInst->SnpProto,
                  NULL);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "%a: UninstallMultipleProtocolInterfaces: %r\n",
            __func__, Status));
    return Status;
  }

  FreePool (SnpInst->RecycledTxBuf);
  FreePages (SnpInst, EFI_SIZE_TO_PAGES (sizeof (SIMPLE_NETWORK_DRIVER_INSTANCE)));

  return Status;
}

EFI_STATUS
EFIAPI
EmacDwQosDxeEntry (
  IN  EFI_HANDLE ImageHandle,
  IN  EFI_SYSTEM_TABLE *SystemTable
  )
{
  EFI_STATUS        Status;

  Status = EfiLibInstallDriverBindingComponentName2 (
             ImageHandle,
             SystemTable,
             &mDriverBinding,
             ImageHandle,
             &gSnpComponentName,
             &gSnpComponentName2
             );

  return Status;
}
