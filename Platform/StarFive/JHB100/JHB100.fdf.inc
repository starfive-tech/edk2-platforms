# @file
#  Definitions of Flash definition file on StarFive JHB100 RISC-V platform
#
#  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
#
#  SPDX-License-Identifier: BSD-2-Clause-Patent
#
##
[Defines]
DEFINE BLOCK_SIZE                  = 0x1000

# JHB100 firmware base address and size
# Firmware is typically located in flash/ROM at a platform-specific address
# Adjust these based on your actual SoC memory map
DEFINE FW_BASE_ADDRESS             = 0x40200000
DEFINE FW_SIZE                     = 0x00800000
DEFINE FW_BLOCKS                   = 0x800

DEFINE CODE_BASE_ADDRESS           = $(FW_BASE_ADDRESS)
DEFINE CODE_SIZE                   = 0x00740000
DEFINE CODE_BLOCKS                 = 0x740

DEFINE VARS_SIZE                    = 0x000C0000
DEFINE VARS_BLOCK_SIZE              = 0x40000
DEFINE VARS_BLOCKS                  = 0x3

#
# EFI Variable memory region.
# The total size of EFI Variable FD must include
# all of sub regions of EFI Variable
#
DEFINE VARS_OFFSET                   = 0x00740000
DEFINE VARS_LIVE_SIZE                = 0x00040000
DEFINE VARS_FTW_WORKING_OFFSET       = 0x00780000
DEFINE VARS_FTW_WORKING_SIZE         = 0x00040000
DEFINE VARS_FTW_SPARE_OFFSET         = 0x007C0000
DEFINE VARS_FTW_SPARE_SIZE           = 0x00040000

SET gUefiCpuPkgTokenSpaceGuid.PcdPeiTemporaryRamStackSize = 0x10000
SET gUefiRiscVPlatformPkgTokenSpaceGuid.PcdTemporaryRamBase64 = 0x44FF0000 #DOUBLE CHECK ON THIS
SET gUefiRiscVPlatformPkgTokenSpaceGuid.PcdTemporaryRamSize = 0x02000000
