/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#ifndef __SPI_FLASH_PROTOCOL_H__
#define __SPI_FLASH_PROTOCOL_H__

#include <Base.h>
#include <Uefi/UefiBaseType.h>

typedef struct _SPI_FLASH_PROTOCOL SPI_FLASH_PROTOCOL;

typedef
  EFI_STATUS
(EFIAPI *SPI_FLASH_INIT) (
  IN SPI_FLASH_PROTOCOL  *This
);

typedef
  VOID
(EFIAPI *SPI_FLASH_FREE) (
  IN SPI_FLASH_PROTOCOL  *This
);

typedef
  EFI_STATUS
(EFIAPI *SPI_FLASH_READ_ID) (
  IN SPI_FLASH_PROTOCOL  *This
);

typedef
  EFI_STATUS
(EFIAPI *SPI_FLASH_READ) (
  IN SPI_FLASH_PROTOCOL  *This,
  IN UINT32              Offset,
  IN UINTN               Length,
  OUT VOID               *Buffer
);

typedef
  EFI_STATUS
(EFIAPI *SPI_FLASH_WRITE) (
  IN SPI_FLASH_PROTOCOL  *This,
  IN UINT32              Offset,
  IN UINTN               Length,
  IN VOID                *Buffer
);

typedef
  EFI_STATUS
(EFIAPI *SPI_FLASH_ERASE) (
  IN SPI_FLASH_PROTOCOL  *This,
  IN UINT32              Offset,
  IN UINTN               Length
);

typedef
  EFI_STATUS
(EFIAPI *SPI_FLASH_UPDATE) (
  IN SPI_FLASH_PROTOCOL  *This,
  IN UINT32              Address,
  IN UINTN               DataByteCount,
  IN UINT8               *Buffer
);

typedef
  UINT32
(EFIAPI *SPI_FLASH_SECTOR) (
  IN  SPI_FLASH_PROTOCOL  *This
);

struct _SPI_FLASH_PROTOCOL {
  SPI_FLASH_INIT     Init;
  SPI_FLASH_FREE     Free;
  SPI_FLASH_READ_ID  ReadId;
  SPI_FLASH_READ     Read;
  SPI_FLASH_WRITE    Write;
  SPI_FLASH_ERASE    Erase;
  SPI_FLASH_UPDATE   Update;
  SPI_FLASH_SECTOR   GetSectorSize;
};

#endif // __SPI_FLASH_PROTOCOL_H__
