/** @file

  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved. <BR>

  SPDX-License-Identifier: BSD-2-Clause-Patent

**/


#ifndef __EMAC_DW_QOS_DXE_H__
#define __EMAC_DW_QOS_DXE_H__

#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/DmaLib.h>
#include <Library/EmacPhyLib.h>
#include <Library/IoLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>

#include <Protocol/SimpleNetwork.h>

#include <S5Base.h>

typedef struct _EMAC_DQ_HW_DESCRIPTOR EMAC_DQ_HW_DESCRIPTOR;

#define EMAC_DQ_Q0_TX_FLOW_CTRL_PT_SHIFT      16
#define EMAC_DQ_Q0_TX_FLOW_CTRL_PT_MSK        0xFFFF
#define EMAC_DQ_Q0_TX_FLOW_CTRL_TFE           BIT1

#define EMAC_DQ_TXQ_PRTY_MAP0_PSTQ0_SHIFT     0
#define EMAC_DQ_TXQ_PRTY_MAP0_PSTQ0           0xFF
#define EMAC_DQ_RXQ_CTRL0_RXQ0EN_SHIFT        0
#define EMAC_DQ_RXQ_CTRL0_RXQ0EN              3
#define EMAC_DQ_RXQ_CTRL0_RXQ0EN_NOT_ENABLED  0
#define EMAC_DQ_RXQ_CTRL0_RXQ0EN_ENABLED_DCB  2
#define EMAC_DQ_RXQ_CTRL0_RXQ0EN_ENABLED_AV   1
#define EMAC_DQ_RXQ_CTRL2_PSRQ0_SHIFT         0
#define EMAC_DQ_RXQ_CTRL2_PSRQ0               0xFF
#define EMAC_DQ_RX_FLOW_CTRL_RFE              BIT0

#define EMAC_DQ_CONFIGURATION_GPSLCE          BIT23
#define EMAC_DQ_CONFIGURATION_CST             BIT21
#define EMAC_DQ_CONFIGURATION_ACS             BIT20
#define EMAC_DQ_CONFIGURATION_WD              BIT19
#define EMAC_DQ_CONFIGURATION_JD              BIT17
#define EMAC_DQ_CONFIGURATION_JE              BIT16
#define EMAC_DQ_CONFIGURATION_PS              BIT15
#define EMAC_DQ_CONFIGURATION_FES             BIT14
#define EMAC_DQ_CONFIGURATION_DM              BIT13
#define EMAC_DQ_CONFIGURATION_LM              BIT12
#define EMAC_DQ_CONFIGURATION_TE              BIT1
#define EMAC_DQ_CONFIGURATION_RE              BIT0

#define EMAC_DQ_INT_EN_TXSTSIE                BIT13
#define EMAC_DQ_INT_EN_RXSTSIE                BIT14
#define EMAC_DQ_INT_EN_TXSTSIS_SHIFT          13
#define EMAC_DQ_INT_EN_TXSTSIS_MSK            0x0010
#define EMAC_DQ_INT_EN_RXSTSIS_SHIFT          14
#define EMAC_DQ_INT_EN_RXSTSIS_MSK            0x0010

#define EMAC_DQ_HW_FEATURE1_TXFIFOSIZE_SHIFT  6
#define EMAC_DQ_HW_FEATURE1_TXFIFOSIZE_MSK    0x001F
#define EMAC_DQ_HW_FEATURE1_RXFIFOSIZE_SHIFT  0
#define EMAC_DQ_HW_FEATURE1_RXFIFOSIZE_MSK    0x001F

#define EMAC_DQ_DESC3_OWN                     BIT31
#define EMAC_DQ_DESC3_FD                      BIT29
#define EMAC_DQ_DESC3_LD                      BIT28
#define EMAC_DQ_DESC3_BUF2V                   BIT25
#define EMAC_DQ_DESC3_BUF1V                   BIT24

#define EMAC_DQ_ETH_BUFSIZE       2048
#define EMAC_DQ_DESCRIPTORS_TX    64
#define EMAC_DQ_DESCRIPTORS_RX    64
#define EMAC_DQ_DESCRIPTORS_SIZE  64
#define EMAC_DQ_TX_TOTAL_BUFSIZE  (EMAC_DQ_ETH_BUFSIZE * EMAC_DQ_DESCRIPTORS_TX)
#define EMAC_DQ_RX_TOTAL_BUFSIZE  (EMAC_DQ_ETH_BUFSIZE * EMAC_DQ_DESCRIPTORS_RX)

#define EMAC_DQ_MAX_PACKET_SIZE  ALIGN(EMAC_DQ_ETH_BUFSIZE, ARCH_DMA_MINALIGN)
#define EMAC_DQ_DESCRIPTOR_SIZE  ALIGN(sizeof(EMAC_DQ_HW_DESCRIPTOR), \
                                       ARCH_DMA_MINALIGN)

/* MAC Registers */
typedef struct{
  UINT32 Config;                        /* 0x000 */
  UINT32 ExtConfig;                     /* 0x004 */
  UINT32 PktFltr;                       /* 0x008 */
  UINT32 Reserved1[(0x070 - 0x00c) / 4];
  UINT32 Q0TxFlowCtrl;                  /* 0x070 */
  UINT32 Reserved2[(0x090 - 0x074) / 4];
  UINT32 RxFlowCtrl;                    /* 0x090 */
  UINT32 Reserved3;                     /* 0x094 */
  UINT32 TxQPrtyMap0;                   /* 0x098 */
  UINT32 Reserved4;                     /* 0x09C */
  UINT32 RxQCtrl0;                      /* 0x0A0 */
  UINT32 RxQCtrl1;                      /* 0x0A4 */
  UINT32 RxQCtrl2;                      /* 0x0A8 */
  UINT32 RxQCtrl3;                      /* 0x0AC */
  UINT32 IntSts;                        /* 0x0B0 */
  UINT32 IntEn;                         /* 0x0B4 */
  UINT32 Reserved6[(0x0c0 - 0x0b8) / 4];
  UINT32 PwrDwn;                        /* 0x0C0 */
  UINT32 Reserved7[(0x0dc - 0x0c4) / 4];
  UINT32 UsTicCntr;                     /* 0x0DC */
  UINT32 Reserved8[(0x11c - 0x0e0) / 4];
  UINT32 HwFeature0;                    /* 0x11C */
  UINT32 HwFeature1;                    /* 0x120 */
  UINT32 HwFeature2;                    /* 0x124 */
  UINT32 Reserved10[(0x200 - 0x128) / 4];
  UINT32 MdioAdd;                       /* 0x200 */
  UINT32 MdioData;                      /* 0x204 */
  UINT32 Reserved11[(0x300 - 0x208) / 4];
  UINT32 Add0High;                      /* 0x300 */
  UINT32 Add0Low;                       /* 0x304 */
  UINT32 Reserved12[(0x714 - 0x308) / 4];
  UINT32 TxOctetCntGdBd;                /* 0x714 */
  UINT32 TxPktCntGdBd;                  /* 0x718 */
  UINT32 TxBroadcastPktGd;              /* 0x71C */
  UINT32 TxMultiPktGd;                  /* 0x720 */
  UINT32 Reserved13[(0x74c - 0x724) / 4];
  UINT32 TxSingleColGdPkt;              /* 0x74C */
  UINT32 TxMulColGdPkt;                 /* 0x750 */
  UINT32 TxDeferPkt;                    /* 0x754 */
  UINT32 TxLateColPkt;                  /* 0x758 */
  UINT32 TxExtensiveColPkt;             /* 0x75C */
  UINT32 Reserved14[(0x768 - 0x760) / 4];
  UINT32 TxPktCntGd;                    /* 0x768 */
  UINT32 TxExcessiveDefErr;             /* 0x76C */
  UINT32 Reserved15[(0x778 - 0x770) / 4];
  UINT32 TxOverSzPktGd;                 /* 0x778 */
  UINT32 RxPktCntGdBd;                  /* 0x780 */
  UINT32 RxOctetCntGdBd;                /* 0x784 */
  UINT32 Reserved16[(0x78c - 0x788) / 4];
  UINT32 RxBroadcastPktGd;              /* 0x78C */
  UINT32 RxMultiPktGd;                  /* 0x790 */
  UINT32 RxCrcErrPkt;                   /* 0x794 */
  UINT32 RxAlignErrPkt;                 /* 0x798 */
  UINT32 Reserved17[(0x7a4 - 0x79c) / 4];
  UINT32 RxUnderSizePktGd;              /* 0x7A4 */
  UINT32 RxOverSizePktGd;               /* 0x7A8 */
  UINT32 Reserved18[(0x7c4 - 0x7ac) / 4];
  UINT32 RxUnicastPktGd;                /* 0x7C4 */
  UINT32 RxLenErrPkt;                   /* 0x7D4 */
}EMAC_DQ_MAC_REGS;

#define EMAC_DQ_MAC_REGS_OFF              0x0000

#define EMAC_DQ_MAC_MDIO_ADDRESS_PA_SHIFT    21
#define EMAC_DQ_MAC_MDIO_ADDRESS_RDA_SHIFT   16
#define EMAC_DQ_MAC_MDIO_ADDRESS_CR_SHIFT    8
#define EMAC_DQ_MAC_MDIO_ADDRESS_CR_20_35    2
#define EMAC_DQ_MAC_MDIO_ADDRESS_CR_250_300  5
#define EMAC_DQ_MAC_MDIO_ADDRESS_SKAP        BIT4
#define EMAC_DQ_MAC_MDIO_ADDRESS_GOC_SHIFT   2
#define EMAC_DQ_MAC_MDIO_ADDRESS_GOC_READ    3
#define EMAC_DQ_MAC_MDIO_ADDRESS_GOC_WRITE   1
#define EMAC_DQ_MAC_MDIO_ADDRESS_C45E        BIT1
#define EMAC_DQ_MAC_MDIO_ADDRESS_GB          BIT0

#define EMAC_DQ_MAC_MDIO_DATA_GD_MSK        0xFFFF

#define EMAC_DQ_MAC_CONFIGURATION_GPSLC     BIT23
#define EMAC_DQ_MAC_CONFIGURATION_CST       BIT21
#define EMAC_DQ_MAC_CONFIGURATION_ACS       BIT20
#define EMAC_DQ_MAC_CONFIGURATION_WD        BIT19
#define EMAC_DQ_MAC_CONFIGURATION_JD        BIT17
#define EMAC_DQ_MAC_CONFIGURATION_JE        BIT16
#define EMAC_DQ_MAC_CONFIGURATION_PS        BIT15
#define EMAC_DQ_MAC_CONFIGURATION_FES       BIT14
#define EMAC_DQ_MAC_CONFIGURATION_DM        BIT13
#define EMAC_DQ_MAC_CONFIGURATION_LM        BIT12
#define EMAC_DQ_MAC_CONFIGURATION_TE        BIT1
#define EMAC_DQ_MAC_CONFIGURATION_RE        BIT0

/* MTL Registers */
typedef struct {
  UINT32 TxQ0OperationMode;            /* 0xD00 */
  UINT32 Reserved1;                    /* 0xD04 */
  UINT32 TxQ0Debug;                    /* 0xD08 */
  UINT32 Reserved2[(0xd18 - 0xd0c) / 4];
  UINT32 TxQ0QuantumWeight;            /* 0xD18 */
  UINT32 Reserved3[(0xd30 - 0xd1c) / 4];
  UINT32 RxQ0OperationMode;            /* 0xD30 */
  UINT32 Reserved4;                    /* 0xD34 */
  UINT32 RxQ0Debug;                    /* 0xD38 */
}EMAC_DQ_MTL_REGS;

#define EMAC_DQ_MTL_REGS_OFF                           0x0D00

#define EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TQS_SHIFT      16
#define EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TQS_MSK        0x01FF
#define EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TXQEN_SHIFT    2
#define EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TXQEN_MSK      3
#define EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TXQEN_ENABLED  2
#define EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TSF            BIT1
#define EMAC_DQ_MTL_TXQ0_OPERATION_MODE_FTQ            BIT0

#define EMAC_DQ_MTL_TXQ0_DEBUG_TXQSTS                  BIT4
#define EMAC_DQ_MTL_TXQ0_DEBUG_TRCSTS_SHIFT            1
#define EMAC_DQ_MTL_TXQ0_DEBUG_TRCSTS_MSK              3

#define EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RQS_SHIFT      20
#define EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RQS_MSK        0x03FF
#define EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFD_SHIFT      14
#define EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFD_MSK        0x003F
#define EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFA_SHIFT      8
#define EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFA_MSK        0x003F
#define EMAC_DQ_MTL_RXQ0_OPERATION_MODE_EHFC           BIT7
#define EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RSF            BIT5

#define EMAC_DQ_MTL_RXQ0_DEBUG_PRXQ_SHIFT              16
#define EMAC_DQ_MTL_RXQ0_DEBUG_PRXQ_MSK                0x7FFF
#define EMAC_DQ_MTL_RXQ0_DEBUG_RXQSTS_SHIFT            4
#define EMAC_DQ_MTL_RXQ0_DEBUG_RXQSTS_MSK              3

/* DMA Registers */
typedef struct {
  UINT32 Mode;                           /* 0x1000 */
  UINT32 SysBusMode;                     /* 0x1004 */
  UINT32 Reserved1[(0x1100 - 0x1008) / 4];
  UINT32 Ch0Ctrl;                        /* 0x1100 */
  UINT32 Ch0TxCtrl;                      /* 0x1104 */
  UINT32 Ch0RxCtrl;                      /* 0x1108 */
  UINT32 Reserved2;                      /* 0x110C */
  UINT32 Ch0TxDescListHighAdd;           /* 0x1110 */
  UINT32 Ch0TxDescListAdd;               /* 0x1114 */
  UINT32 Ch0RxDescListHighAdd;           /* 0x1118 */
  UINT32 Ch0RxDescListAdd;               /* 0x111C */
  UINT32 Ch0TxDescTailPtr;               /* 0x1120 */
  UINT32 Reserved3;                      /* 0x1124 */
  UINT32 Ch0RxDescTailPtr;               /* 0x1128 */
  UINT32 Ch0TxDescRingLen;               /* 0x112C */
  UINT32 Ch0RxDescRingLen;               /* 0x1130 */
}EMAC_DQ_DMA_REGS;

#define EMAC_DQ_DMA_REGS_OFF                      0x1000

#define EMAC_DQ_DMA_MODE_SWR                      BIT0
#define EMAC_DQ_DMA_SYSBUS_MODE_RD_OSR_LMT_SHIFT  16
#define EMAC_DQ_DMA_SYSBUS_MODE_RD_OSR_LMT_MSK    0x000F
#define EMAC_DQ_DMA_SYSBUS_MODE_EAME              BIT11
#define EMAC_DQ_DMA_SYSBUS_MODE_BLEN16            BIT3
#define EMAC_DQ_DMA_SYSBUS_MODE_BLEN8             BIT2
#define EMAC_DQ_DMA_SYSBUS_MODE_BLEN4             BIT1
#define EMAC_DQ_DMA_CH0_CONTROL_DSL_SHIFT         18
#define EMAC_DQ_DMA_CH0_CONTROL_PBLX8             BIT16
#define EMAC_DQ_DMA_CH0_TX_CONTROL_TXPBL_SHIFT    16
#define EMAC_DQ_DMA_CH0_TX_CONTROL_TXPBL_MSK      0x003F
#define EMAC_DQ_DMA_CH0_TX_CONTROL_OSP            BIT4
#define EMAC_DQ_DMA_CH0_TX_CONTROL_ST             BIT0
#define EMAC_DQ_DMA_CH0_RX_CONTROL_RXPBL_SHIFT    16
#define EMAC_DQ_DMA_CH0_RX_CONTROL_RXPBL_MSK      0x003F
#define EMAC_DQ_DMA_CH0_RX_CONTROL_RBSZ_SHIFT     1
#define EMAC_DQ_DMA_CH0_RX_CONTROL_RBSZ_MSK       0x3FFF
#define EMAC_DQ_DMA_CH0_RX_CONTROL_SR             BIT0

struct _EMAC_DQ_HW_DESCRIPTOR {
  UINT32  Des0;
  UINT32  Des1;
  UINT32  Des2;
  UINT32  Des3;
};

typedef struct {
  EFI_PHYSICAL_ADDRESS  AddrMap;
  VOID                  *Mapping;
} MAP_INFO;

typedef struct {
  EMAC_DQ_MAC_REGS  *MacBase;
  EMAC_DQ_MTL_REGS  *MtlBase;
  EMAC_DQ_DMA_REGS  *DmaBase;
  VOID              *TxdescRing;
  VOID              *RxdescRing;
  VOID              *TxBuffer;
  VOID              *RxBuffer;
  MAP_INFO          TxdescRingMap[EMAC_DQ_DESCRIPTORS_TX];
  MAP_INFO          RxdescRingMap[EMAC_DQ_DESCRIPTORS_RX];
  MAP_INFO          TxBufferMap[EMAC_DQ_DESCRIPTORS_TX];
  MAP_INFO          RxBufferMap[EMAC_DQ_DESCRIPTORS_RX];
  UINT32            TxCurrentDescriptorNum;
  UINT32            TxNextDescriptorNum;
  UINT32            RxCurrentDescriptorNum;
  UINT32            RxNextDescriptorNum;
} EMAC_DQ_DEVICE;

VOID
EFIAPI
EmacSetMacAddress (
  IN  EFI_MAC_ADDRESS   *MacAddress,
  IN  EMAC_DQ_MAC_REGS  *MacBaseAddress
  );

VOID
EFIAPI
EmacReadMacAddress (
  OUT  EFI_MAC_ADDRESS   *MacAddress,
  IN   EMAC_DQ_MAC_REGS  *MacBaseAddress
  );

EFI_STATUS
EFIAPI
EmacInitialization (
  IN  EMAC_DQ_DEVICE   *EmacDev,
  IN  PHY_DEVICE       *PhyDev,
  IN  EFI_MAC_ADDRESS  *EmacAddr
  );

EFI_STATUS
EFIAPI
EmacReset (
  IN  EMAC_DQ_DEVICE  *EmacDev,
  IN  PHY_DEVICE      *PhyDev
);

EFI_STATUS
EFIAPI
EmacIsLinkAlive (
  IN  EMAC_DQ_DEVICE  *EmacDev,
  IN  PHY_DEVICE      *PhyDev
);

VOID
EFIAPI
EmacStopTxRx (
  IN  EMAC_DQ_DEVICE  *EmacDev
  );

VOID
EFIAPI
EmacGetIntStatus (
  OUT UINT32            *IrqStat  OPTIONAL,
  IN  EMAC_DQ_MAC_REGS  *MacBaseAddress
  );

VOID
EFIAPI
EmacGetStatistic (
  IN  EFI_NETWORK_STATISTICS  *Stats,
  IN  EMAC_DQ_MAC_REGS        *MacBaseAddress
  );

EFI_STATUS
EFIAPI
EmacRxFilters (
  IN  EMAC_DQ_DEVICE  *EmacDev
  );

#endif /* __EMAC_DQ_DW_QOS_DXE_H__ */
