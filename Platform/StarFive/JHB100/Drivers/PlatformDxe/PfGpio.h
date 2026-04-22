/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
**/

#ifndef PF_GPIO_H__
#define PF_GPIO_H__

/* sys_iomux_cfg */
// #define GPIO_SYS_IOMUX_BASE     0x13040000
// #define GPIO_SYS_IOMUX_FMUX_26  (GPIO_SYS_IOMUX_BASE + 0x0068)
// #define GPIO_SYS_IOMUX_FMUX_10  (GPIO_SYS_IOMUX_BASE + 0x0028)
// #define GPIO_SYS_IOMUX_680      (GPIO_SYS_IOMUX_BASE + 0x02A8)
// #define GPIO_SYS_IOMUX_IOIRQ_71 (GPIO_SYS_IOMUX_BASE + 0x011C)
// #define GPIO_SYS_IOMUX_452      (GPIO_SYS_IOMUX_BASE + 0x01C4)
// #define GPIO_SYS_IOMUX_IOIRQ_64 (GPIO_SYS_IOMUX_BASE + 0x0100)
// #define GPIO_SYS_IOMUX_IOIRQ_65 (GPIO_SYS_IOMUX_BASE + 0x0104)
// #define GPIO_SYS_IOMUX_IOIRQ_58 (GPIO_SYS_IOMUX_BASE + 0x00E8)
// #define GPIO_SYS_IOMUX_IOIRQ_59 (GPIO_SYS_IOMUX_BASE + 0x00EC)
// #define GPIO_SYS_IOMUX_IOIRQ_55 (GPIO_SYS_IOMUX_BASE + 0x00DC)

// #define GPIO_41_DOUT_CFG_MSK     0x7F00
// #define GPIO_41_DOEN_CFG_MSK     0x3F00
// #define GPIO_PAD_41_FUNC_SEL_MSK 0x0003
// #define GPIO_41_DOEN_CFG_VAL     0x0100

/* GPIO Directions */
#define GPIO_OUTPUT 0
#define GPIO_INPUT  1

/* Pad Control Bits */
// #define STARFIVE_PADCFG_IE    BIT0
// #define STARFIVE_PADCFG_PU    BIT3
// #define STARFIVE_PADCFG_PD    BIT4
// #define STARFIVE_PADCFG_SLEW  BIT5
// #define STARFIVE_PADCFG_SMT   BIT6
// #define STARFIVE_PADCFG_POS   BIT7

#endif /* PF_GPIO_H__ */