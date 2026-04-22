/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
**/

#include <Base.h>
#include <Uefi/UefiBaseType.h>

#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/IoLib.h>
#include <Library/NonDiscoverableDeviceRegistrationLib.h>

#include <Protocol/FdtClient.h>
#include <Protocol/NonDiscoverableDevice.h>
#include <Protocol/RamDisk.h>
#include <Protocol/RiscVBootProtocol.h>

#include "PfClockReset.h"
#include "PfGpio.h"
#include "PfRamDisk.h"

#define EXTRACT_BYTE(x, n)  ((UINT64)((UINT8 *)&x)[n])
#define CPU_TO_FDT32(x) ((EXTRACT_BYTE(x, 0) << 24) | \
                         (EXTRACT_BYTE(x, 1) << 16) | \
                         (EXTRACT_BYTE(x, 2) << 8)  | \
                          EXTRACT_BYTE(x, 3))

STATIC PF_CLK_REG_PARAMS Clock[] = {
  // /* sys_crg */
  // {PF_SYS_REG(PF_GMAC_SRC_OFFSET), 0, 2},
  // {PF_SYS_REG(PF_GMAC_PHY_OFFSET), 0, 10},
  // // {PF_SYS_REG(PF_GMAC1_AHB_OFFSET), 31, 1},
  // // {PF_SYS_REG(PF_GMAC1_AXI_OFFSET), 31, 1},
  // // {PF_SYS_REG(PF_GMAC1_GTX_CLK), 0, 0},
  // // {PF_SYS_REG(PF_GMAC1_RMII_TX), 0, 0},
  // // {PF_SYS_REG(PF_GMAC1_CLK_PTP), 31, 1},
  // // {PF_SYS_REG(PF_GMAC1_CLK_PTP), 0, 0},
  // // {PF_SYS_REG(PF_GMAC1_CLK_RX),  0, 0},
  // // {PF_SYS_REG(PF_GMAC1_RX_INV), 30, 1},
  // // {PF_SYS_REG(PF_GMAC1_CLK_TX),  31, 1},
  // // {PF_SYS_REG(PF_GMAC1_CLK_TX),  24, 0},
  // // {PF_SYS_REG(PF_GMAC1_TX_INV), 30, 0},
  // // {PF_SYS_REG(PF_GMAC1_GTXC), 0, 0},
  // {PF_SYS_REG(PF_GMAC0_GTX_CLK), 31, 1},
  // {PF_SYS_REG(PF_GMAC0_GTX_CLK), 0, 8},
  // {PF_SYS_REG(PF_GMAC0_CLK_PTP), 31, 1},
  // {PF_SYS_REG(PF_GMAC0_CLK_PTP), 0, 10},
  // {PF_SYS_REG(PF_GMAC0_GTXC), 0, 32},
  // /* arn_crg */
  // {PF_AON_REG(PF_GMAC0_AHB_OFFSET), 31, 1},
  // {PF_AON_REG(PF_GMAC0_AXI_OFFSET), 31, 1},
  // {PF_AON_REG(PF_GMAC0_RMII_TX), 0, 2},
  // {PF_AON_REG(PF_GMAC0_CLK_TX), 31, 1},
  // {PF_AON_REG(PF_GMAC0_CLK_TX), 24, 1},
  // {PF_AON_REG(PF_GMAC0_TX_INV), 30, 1},
  // {PF_AON_REG(PF_GMAC0_CLK_RX), 0, 32},
  // {PF_AON_REG(PF_GMAC0_RX_INV), 30, 1}
};

STATIC PF_RST_REG_PARAMS Reset[] = {
  {PF_PER2_REG(PF_SW_RESET_ASSERT0), BIT7, PF_DEASSERT},
};

/* This template is retrive by:
 * $ mkfs.msdos -C linux.iso 100000
 * Open linux.iso with hex editor
 * Map hex address 0x00000000 ~ 0x00000059
 */
STATIC
PF_FAT16_HDR BootSectorTemplate = {
  {0xEB,0x3C,0x90}, /* Ia32Jump */
  {0x6D, 0x6B, 0x66, 0x73, 0x2E, 0x66, 0x61, 0x74}, /* OemId */
  {0x00, 0x02}, /* SectorSize */
  0x04, /* SectorsPerCluster */
  {0x04, 0x00}, /* ReservedSectors */
  0x02,/* NumFats */
  {0x00, 0x02}, /* RootEntries */
  {0x00, 0x00}, /* Sectors */
  0xF8, /* Media */
  {0xC4, 0x00}, /* SectorsPerFat */
  {0x20, 0x00}, /* SectorsPerTrack */
  {0x08, 0x00}, /* Heads */
  {0x00, 0x00, 0x00, 0x00}, /* HiddenSectors */
  {0x40, 0x0D, 0x03, 0x00}, /* LargeSectors */
  {0x80, 0x00, 0x29, 0xAB}, /* LargeSectorsPerFat */
  {0x88, 0x35}, /* ExtendedFlags */
  {0xB9, 0x4E}, /* FsVersion */
  {0x4F, 0x20, 0x4E, 0x41}, /* RootDirFirstCluster */
  {0x4D, 0x45}, /* FsInfoSector */
  {0x20, 0x20}, /* BackupBootSector */
  {0x20, 0x20, 0x46, 0x41, 0x54, 0x31,
  0x36, 0x20, 0x20, 0x20, 0x0E, 0x1F}, /* Reserved */
  0xBE, /* PhysicalDriveNumber */
  0x5B, /* CurrentHead */
  0x7C, /* Signature */
  {0xAC, 0x22, 0xC0, 0x74}, /* Id */
  {0x0B, 0x56, 0xB4, 0x0E, 0xBB, 0x07, 0x00, 0xCD, 0x10, 0x5E, 0xEB}, /* FatLabel */
  {0xF0, 0x32, 0xE4, 0xCD, 0x16, 0xCD, 0x19, 0xEB} /* SystemId */
};

STATIC EFI_ACPI_ADDRESS_SPACE_DESCRIPTOR mDwEmacNetDesc[] = {
 {
    ACPI_ADDRESS_SPACE_DESCRIPTOR,                    /* Desc */
    sizeof (EFI_ACPI_ADDRESS_SPACE_DESCRIPTOR) - 3,   /* Len */
    ACPI_ADDRESS_SPACE_TYPE_MEM,                      /* ResType */
    0,                                                /* GenFlag */
    0,                                                /* SpecificFlag */
    32,                                               /* AddrSpaceGranularity */
    0x11b80000,                                       /* AddrRangeMin */
    0x11b80000 +
    SIZE_64KB - 1,                                    /* AddrRangeMax */
    0,                                                /* AddrTranslationOffset */
    SIZE_4KB,                                         /* AddrLen */
  }, {
    ACPI_END_TAG_DESCRIPTOR                           /* Desc */
  }
};

STATIC
EFI_STATUS
EFIAPI
InitDevice (
  VOID
  )
{
  UINTN  ClkCount;
  UINTN  Idx;
  UINTN  Reg;
  UINTN  RstCount;

  /* Set device clock */
  ClkCount = sizeof(Clock) / sizeof(Clock[0]);
  for (Idx = 0; Idx < ClkCount; Idx++) {
    Reg = MmioRead32 (Clock[Idx].Address);
    MmioWrite32 (Clock[Idx].Address, PF_CLK_SET(
      Reg, Clock[Idx].Val, Clock[Idx].Shift
    ));
  }

  /* Assert device reset */
  RstCount = sizeof(Reset) / sizeof(Reset[0]);
  for (Idx = 0; Idx < RstCount; Idx++) {
    Reg = MmioRead32 (Reset[Idx].Address);
    Reg |= Reset[Idx].Mask; /* PF_ASSERT */
    MmioWrite32 (Reset[Idx].Address, Reg);
  }

  /* Deassert device reset */
  RstCount = sizeof(Reset) / sizeof(Reset[0]);
  for (Idx = 0; Idx < RstCount; Idx++) {
    Reg = MmioRead32 (Reset[Idx].Address);
    if (Reset[Idx].Set == PF_DEASSERT) {
      Reg &= ~Reset[Idx].Mask;
    }
    MmioWrite32 (Reset[Idx].Address, Reg);
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
InitGpio (
  VOID
  )
{

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
RegisterEthernetDevice (
  IN EFI_HANDLE  *Handle
 )
{
  EFI_STATUS               Status;
  NON_DISCOVERABLE_DEVICE  *Device;

  Device = (NON_DISCOVERABLE_DEVICE *)AllocateZeroPool (sizeof (*Device));
  if (Device == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  Device->Type = &gStarFiveEmacNetNonDiscoverableDeviceGuid;
  Device->DmaType = NonDiscoverableDeviceDmaTypeNonCoherent;
  Device->Resources = mDwEmacNetDesc;

  Status = gBS->InstallMultipleProtocolInterfaces (Handle,
                  &gEdkiiNonDiscoverableDeviceProtocolGuid, Device,
                  NULL);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "%a: fail to install gEdkiiNonDiscoverableDeviceProtocolGuid\n", __func__));
    goto FreeDevice;
  }

  return EFI_SUCCESS;

FreeDevice:
  FreePool (Device);

  return Status;
}

STATIC
EFI_STATUS
EFIAPI
InitEthernetDevice (
  IN EFI_HANDLE  ImageHandle
 )
{
  EFI_STATUS  Status;

  Status = RegisterEthernetDevice(&ImageHandle);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
InitRamDisk (
  VOID
 )
{
  EFI_STATUS                Status;
  EFI_DEVICE_PATH_PROTOCOL  *DevicePath;
  EFI_RAM_DISK_PROTOCOL     *RamDisk;
  UINT8                     *Buffer;
  UINTN                     BufferSize;

  BufferSize = PR_RAMDISK_SIZE;

  /* Allocate memory for RAM disk */
  Status = gBS->AllocatePool (
                  EfiBootServicesData,
                  BufferSize,
                  (VOID **) &Buffer
                  );
  if (EFI_ERROR (Status)) {
    return Status;
  }

  /* Clear and write filesystem header into buffer */
  SetMem ((VOID *)Buffer, BufferSize, 0);
  CopyMem ((VOID *)Buffer, &BootSectorTemplate, sizeof (PF_FAT16_HDR));

  Status = gBS->LocateProtocol (&gEfiRamDiskProtocolGuid, NULL, (VOID**) &RamDisk);
  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, "%a: Couldn't find the RAM Disk protocol - %r\n", __func__, Status));
    gBS->FreePool (Buffer);
    return Status;
  }

  /* Register virtual disk */
  Status = RamDisk->Register (
             (UINTN)Buffer,
             (UINT64)BufferSize,
             &gEfiVirtualDiskGuid,
             NULL,
             &DevicePath
             );
  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, "%a: Failed to register RAM Disk - %r\n", __func__, Status));
  }

  return Status;
}

EFI_STATUS
EFIAPI
PlatformDxeEntryPoint (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS Status;

  Status = InitDevice ();
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = InitGpio ();
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = InitEthernetDevice (ImageHandle);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = InitRamDisk ();
  if (EFI_ERROR (Status)) {
    return Status;
  }

  // /*  Required for Kernel 5.15 else EFIStub stage will fail
  //  *  to look for boot-hartid. CPU0 need to disable, cannot
  //  *  be use to load Linux.
  //  */
  // Status = FixUpDeviceTree ();
  // if (EFI_ERROR (Status)) {
  //   return Status;
  // }

  return EFI_SUCCESS;
}
