/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#ifndef __STARFIVE_BASE_H__
#define __STARFIVE_BASE_H__

#include <Base.h>
#include <Uefi/UefiBaseType.h>

#define ARCH_DMA_MINALIGN  64

#define ALIGN(x,a)            __ALIGN_MASK((x),(typeof(x))(a)-1)
#define ALIGN_DOWN(x, a)      ALIGN((x) - ((a) - 1), (a))
#define __ALIGN_MASK(x,mask)  (((x)+(mask))&~(mask))

#define BitFieldReplace(Val, Shift, Width, BitField) \
                        (Val & ~((((1 << Width) - 1) << Shift))) \
                        | ((BitField << Shift) & ((((1 << Width) - 1) \
                        << Shift)))

VOID
EFIAPI
WriteLong (
  IN VOID        *Addr,
  IN CONST VOID  *Data,
  IN INTN        LongLen
  );

VOID
EFIAPI
WriteByte (
  IN VOID        *Addr,
  IN CONST VOID  *Data,
  IN INTN        ByteLen
  );

VOID
EFIAPI
ReadByte (
  IN VOID    *Addr,
  IN VOID    *Data,
  IN UINT16  ByteLen
  );

VOID
EFIAPI
ReadLong (
  VOID    *Addr,
  VOID    *Data,
  UINT16  LongLen
  );


#endif //__STARFIVE_BASE_H__
