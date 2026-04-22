/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#ifndef __IS_SPI_NORFLASH_H__
#define __IS_SPI_NORFLASH_H__

#define SPINOR_SR_WIP_MSK             BIT0  // Write in progress
#define SPINOR_FSR_READY_MSK          BIT7  // Flag Status Register: ready

/* SPI Flash command set */
#define SPINOR_OP_WREN                0x06  // Write enable
#define SPINOR_OP_WRDIS               0x04  // Write enable
#define SPINOR_OP_RDSR                0x05  // Read status register
#define SPINOR_OP_WRSR                0x01  // Write status register 1 byte
#define SPINOR_OP_RDSR2               0x3F  // Read status register 2
#define SPINOR_OP_WRSR2               0x3E  // Write status register 2
#define SPINOR_OP_READ                0x03  // Read data bytes (low frequency)
#define SPINOR_OP_READ_FAST           0x0B  // Read data bytes (high frequency)
#define SPINOR_OP_READ_1_1_2          0x3B  // Read data bytes (Dual Output SPI)
#define SPINOR_OP_READ_1_2_2          0xBB  // Read data bytes (Dual I/O SPI)
#define SPINOR_OP_READ_1_1_4          0x6B  // Read data bytes (Quad Output SPI)
#define SPINOR_OP_READ_1_4_4          0xEB  // Read data bytes (Quad I/O SPI)
#define SPINOR_OP_PP                  0x02  // Page program (up to 256 bytes)
#define SPINOR_OP_PP_1_1_4            0x32  // Quad page program
#define SPINOR_OP_PP_1_4_4            0x38  // Quad page program
#define SPINOR_OP_BE_4K               0x20  // Erase 4KiB block
#define SPINOR_OP_BE_4K_PMC           0xD7  // Erase 4KiB block on PMC chips
#define SPINOR_OP_BE_32K              0x52  // Erase 32KiB block
#define SPINOR_OP_CHIP_ERASE          0xC7  // Erase whole flash chip
#define SPINOR_OP_BE                  0xD8  // Block erase (usually 64KiB)
#define SPINOR_OP_RDID                0x9F  // Read JEDEC ID
#define SPINOR_OP_RDSFDP              0x5A  // Read SFDP
#define SPINOR_OP_RDCR                0x35  // Read configuration register
#define SPINOR_OP_RDFSR               0x70  // Read flag status register
#define SPINOR_OP_READ_4B             0x13  // Read data bytes (low frequency)
#define SPINOR_OP_READ_FAST_4B        0x0C  // Read data bytes (high frequency)
#define SPINOR_OP_READ_1_1_2_4B       0x3C  // Read data bytes (Dual Output SPI)
#define SPINOR_OP_READ_1_2_2_4B       0xBC  // Read data bytes (Dual I/O SPI)
#define SPINOR_OP_READ_1_1_4_4B       0x6C  // Read data bytes (Quad Output SPI)
#define SPINOR_OP_READ_1_4_4_4B       0xEC  // Read data bytes (Quad I/O SPI)
#define SPINOR_OP_PP_4B               0x12  // Page program (up to 256 bytes)
#define SPINOR_OP_PP_1_1_4_4B         0x34  // Quad page program
#define SPINOR_OP_PP_1_4_4_4B         0x3E  // Quad page program
#define SPINOR_OP_BE_4K_4B            0x21  // Erase 4KiB block
#define SPINOR_OP_BE_32K_4B           0x5C  // Erase 32KiB block
#define SPINOR_OP_BE_4B               0xDC  // Block erase (usually 64KiB)
#define SPINOR_OP_RD_ARRAY            0xE8  // Read array
#define SPINOR_OP_RD_NVCFG            0xB5  // Read non-volatile config register
#define SPINOR_OP_RD_VCR              0x85  // Read VCR register
#define SPINOR_OP_RD_EVCR             0x65  // Read EVCR register
#define SPINOR_OP_4BYTE_ADD_EN        0xB7  // Enable 4 Byte Address

#endif //__IS_SPI_NORFLASH_H__
