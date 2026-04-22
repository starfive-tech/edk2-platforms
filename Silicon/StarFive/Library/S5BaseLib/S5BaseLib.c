/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#include <S5Base.h>

VOID
EFIAPI
WriteLong (
  IN VOID        *Addr,
  IN CONST VOID  *Data,
  IN INTN        LongLen
  )
{
  UINT32  *AddrPtr;
  UINT32  *DataPtr;

  AddrPtr  = (UINT32 *)Addr;
  DataPtr = (UINT32 *)Data;

  while (LongLen) {
    *AddrPtr = *DataPtr;
    DataPtr++;
    LongLen--;
  }

  return;
}

VOID
EFIAPI
WriteByte (
  IN VOID        *Addr,
  IN CONST VOID  *Data,
  IN INTN        ByteLen
  )
{
  UINT8  *AddrPtr;
  UINT8  *DataPtr;

  AddrPtr = (UINT8 *)Addr;
  DataPtr = (UINT8 *)Data;

  while (ByteLen) {
    *AddrPtr = *DataPtr;
    DataPtr++;
    ByteLen--;
  }

  return;
}

VOID
EFIAPI
ReadByte (
  IN VOID    *Addr,
  IN VOID    *Data,
  IN UINT16  ByteLen
  )
{
  UINT8  *AddrPtr;
  UINT8  *DataPtr;

  AddrPtr = (UINT8 *)Addr;
  DataPtr = (UINT8 *)Data;

  while (ByteLen) {
    *DataPtr = *AddrPtr;
    DataPtr++;
    ByteLen--;
  }

  return;
}

VOID
EFIAPI
ReadLong (
  VOID    *Addr,
  VOID    *Data,
  UINT16  LongLen
  )
{
  UINT32  *AddrPtr;
  UINT32  *DataPtr;

  AddrPtr = (UINT32 *)Addr;
  DataPtr = (UINT32 *)Data;

  while (LongLen) {
    *DataPtr = *AddrPtr;
    DataPtr++;
    LongLen--;
  }

  return;
}
