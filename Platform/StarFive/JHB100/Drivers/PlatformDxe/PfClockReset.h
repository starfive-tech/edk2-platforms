/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
**/

#ifndef PF_CLOCK_RESET_H__
#define PF_CLOCK_RESET_H__

#include <Library/BaseMemoryLib.h>

#define PF_DEASSERT 0
#define PF_ASSERT 1

#define PF_PER_BASE 0x11bc0000

/* sys_crg */
#define PF_SW_RESET_ASSERT0 0x11C

#define PF_PER2_REG(x) (PF_PER_BASE + x)


#define PF_CLK_SET(Val, Set, Shift) (Val|(Set<<Shift))

typedef struct {
  UINTN Address;
  UINTN Shift;
  UINTN Val;
} PF_CLK_REG_PARAMS;

typedef struct {
  UINTN Address;
  UINTN Mask;
  UINTN Set;
} PF_RST_REG_PARAMS;

#endif /* PF_CLOCK_RESET_H__ */
