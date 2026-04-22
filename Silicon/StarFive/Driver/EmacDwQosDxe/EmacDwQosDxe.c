/** @file

  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved. <BR>

  SPDX-License-Identifier: BSD-2-Clause-Patent

**/

#include "EmacDwQosDxe.h"

#define EMAC_DQ_PHY_WAIT_IDLE_TIMEOUT_MS  1000
#define EMAC_DQ_DMA_MODE_SWR_TIMEOUT_MS   100
#define EMAC_DQ_TX_MTL_DRAIN_TIMEOUT_MS   1000
#define EMAC_DQ_RX_MTL_DRAIN_TIMEOUT_MS   1000

#define EMAC_DQ_AXI_WIDTH_32   4
#define EMAC_DQ_AXI_WIDTH_64   8
#define EMAC_DQ_AXI_WIDTH_128  16

STATIC
EFI_STATUS
EFIAPI
EmacMtlInit (
 IN  EMAC_DQ_MAC_REGS  *MacBaseAddress,
 IN  EMAC_DQ_MTL_REGS  *MtlBaseAddress
 )
{
  UINT32 Reg;
  UINT32 Rfa;
  UINT32 Rfd;
  UINT32 Rqs;
  UINT32 RxFifoSize;
  UINT32 Tqs;
  UINT32 TxFifoSize;

  /* Enable Store and Forward mode for TX */
  /* Program Tx operating mode */
  MmioOr32 ((UINTN)&MtlBaseAddress->TxQ0OperationMode,
            EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TSF |
            (EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TXQEN_ENABLED <<
            EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TXQEN_SHIFT));

  /* Transmit Queue weight */
  MmioWrite32 ((UINTN)&MtlBaseAddress->TxQ0QuantumWeight, 0x10);

  /* Enable Store and Forward mode for RX, since no jumbo frame */
  MmioOr32 ((UINTN)&MtlBaseAddress->RxQ0OperationMode,
            EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RSF);

  /* Transmit/Receive queue fifo size; use all RAM for 1 queue */
  Reg = MmioRead32 ((UINTN)&MacBaseAddress->HwFeature1);
  TxFifoSize = (Reg >> EMAC_DQ_HW_FEATURE1_TXFIFOSIZE_SHIFT) &
                EMAC_DQ_HW_FEATURE1_TXFIFOSIZE_MSK;
  RxFifoSize = (Reg >> EMAC_DQ_HW_FEATURE1_RXFIFOSIZE_SHIFT) &
                EMAC_DQ_HW_FEATURE1_RXFIFOSIZE_MSK;

  /*
   * r/TxFifoSize is encoded as log2 (n / 128). Undo that by shifting.
   * r/Tqs is encoded as (n / 256) - 1.
   */
  Tqs = (128 << TxFifoSize) / 256 - 1;
  Rqs = (128 << RxFifoSize) / 256 - 1;

  MmioAndThenOr32 ((UINTN)&MtlBaseAddress->TxQ0OperationMode,
                   ~(EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TQS_MSK <<
                   EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TQS_SHIFT),
                   Tqs << EMAC_DQ_MTL_TXQ0_OPERATION_MODE_TQS_SHIFT);

  MmioAndThenOr32 ((UINTN)&MtlBaseAddress->RxQ0OperationMode,
                   ~(EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RQS_MSK <<
                   EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RQS_SHIFT),
                   Rqs << EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RQS_SHIFT);

  /* Flow control used only if each channel gets 4KB or more FIFO */
  if (Rqs >= ((4096 / 256) - 1)) {

    MmioOr32 ((UINTN)&MtlBaseAddress->RxQ0OperationMode,
              EMAC_DQ_MTL_RXQ0_OPERATION_MODE_EHFC);

    /*
     * Set Threshold for Activating Flow Contol space for min 2
     * frames ie, (1500 * 1) = 1500 bytes.
     *
     * Set Threshold for Deactivating Flow Contol for space of
     * min 1 frame (frame size 1500bytes) in receive fifo
     */
    if (Rqs == ((4096 / 256) - 1)) {
      /*
       * This violates the above formula because of FIFO size
       * limit therefore overflow may occur inspite of this.
       */
      Rfd = 0x3;  /* Full-3K */
      Rfa = 0x1;  /* Full-1.5K */
    } else if (Rqs == ((8192 / 256) - 1)) {
      Rfd = 0x6;  /* Full-4K */
      Rfa = 0xa;  /* Full-6K */
    } else if (Rqs == ((16384 / 256) - 1)) {
      Rfd = 0x6;  /* Full-4K */
      Rfa = 0x12; /* Full-10K */
    } else {
      Rfd = 0x6;  /* Full-4K */
      Rfa = 0x1E; /* Full-16K */
    }

    MmioAndThenOr32 ((UINTN)&MtlBaseAddress->RxQ0OperationMode,
        ~((EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFD_MSK <<
         EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFD_SHIFT) |
        (EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFA_MSK <<
         EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFA_SHIFT)),
        (Rfd << EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFD_SHIFT) |
        (Rfa << EMAC_DQ_MTL_RXQ0_OPERATION_MODE_RFA_SHIFT));
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacMacInit (
 IN  EMAC_DQ_MAC_REGS  *MacBaseAddress
 )
{
  MmioAndThenOr32 ((UINTN)&MacBaseAddress->RxQCtrl0,
                  ~(EMAC_DQ_RXQ_CTRL0_RXQ0EN << EMAC_DQ_RXQ_CTRL0_RXQ0EN_SHIFT),
                  EMAC_DQ_RXQ_CTRL0_RXQ0EN_ENABLED_DCB <<
                  EMAC_DQ_RXQ_CTRL0_RXQ0EN_SHIFT);

  /* Multicast and Broadcast Queue Enable */
  MmioOr32 ((UINTN)&MacBaseAddress->RxQCtrl1, 0x00100000);
  /* Enable Promiscuous mode */
  MmioOr32 ((UINTN)&MacBaseAddress->PktFltr, 0x1);

  /* Set TX flow control parameters */
  /* Set Pause Time */
  MmioOr32 ((UINTN)&MacBaseAddress->Q0TxFlowCtrl,
            0xFFFF << EMAC_DQ_Q0_TX_FLOW_CTRL_PT_SHIFT);
  /* Assign priority for TX flow control */
  MmioAnd32 ((UINTN)&MacBaseAddress->TxQPrtyMap0,
             ~(EMAC_DQ_TXQ_PRTY_MAP0_PSTQ0 << EMAC_DQ_TXQ_PRTY_MAP0_PSTQ0_SHIFT));
  /* Assign priority for RX flow control */
  MmioAnd32 ((UINTN)&MacBaseAddress->RxQCtrl2, ~(EMAC_DQ_RXQ_CTRL2_PSRQ0 <<
             EMAC_DQ_RXQ_CTRL2_PSRQ0_SHIFT));
  /* Enable flow control */
  MmioOr32 ((UINTN)&MacBaseAddress->Q0TxFlowCtrl, EMAC_DQ_Q0_TX_FLOW_CTRL_TFE);
  MmioOr32 ((UINTN)&MacBaseAddress->RxFlowCtrl, EMAC_DQ_RX_FLOW_CTRL_RFE);

  MmioAndThenOr32 ((UINTN)&MacBaseAddress->Config,
                  ~(EMAC_DQ_CONFIGURATION_GPSLCE | EMAC_DQ_CONFIGURATION_WD |
                  EMAC_DQ_CONFIGURATION_JD | EMAC_DQ_CONFIGURATION_JE),
                  EMAC_DQ_CONFIGURATION_CST | EMAC_DQ_CONFIGURATION_ACS);

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacDmaInit (
  IN  EMAC_DQ_MAC_REGS  *MacBaseAddress,
  IN  EMAC_DQ_DMA_REGS  *DmaBaseAddress
  )
{
  UINT32  Pbl;
  UINT32  Tqs;
  UINT32  Reg;
  UINT32  TxFifoSize;
  UINT64  DescPad;

  /* Transmit/Receive queue fifo size; use all RAM for 1 queue */
  Reg = MmioRead32 ((UINTN)&MacBaseAddress->HwFeature1);
  TxFifoSize = (Reg >> EMAC_DQ_HW_FEATURE1_TXFIFOSIZE_SHIFT) &
               EMAC_DQ_HW_FEATURE1_TXFIFOSIZE_MSK;

  /* Enable OSP mode */
  MmioOr32 ((UINTN)&DmaBaseAddress->Ch0TxCtrl, EMAC_DQ_DMA_CH0_TX_CONTROL_OSP);

  /* RX buffer size. Must be a multiple of bus width */
  MmioAndThenOr32 ((UINTN)&DmaBaseAddress->Ch0RxCtrl,
                  ~(EMAC_DQ_DMA_CH0_RX_CONTROL_RBSZ_MSK <<
                  EMAC_DQ_DMA_CH0_RX_CONTROL_RBSZ_SHIFT),
                  EMAC_DQ_MAX_PACKET_SIZE <<
                  EMAC_DQ_DMA_CH0_RX_CONTROL_RBSZ_SHIFT);

  DescPad = (EMAC_DQ_DESCRIPTOR_SIZE - sizeof(EMAC_DQ_HW_DESCRIPTOR)) /
             EMAC_DQ_AXI_WIDTH_128;

  MmioOr32 ((UINTN)&DmaBaseAddress->Ch0Ctrl,
            EMAC_DQ_DMA_CH0_CONTROL_PBLX8 |
            (DescPad << EMAC_DQ_DMA_CH0_CONTROL_DSL_SHIFT));

  /*
   * Burst length must be < 1/2 FIFO size.
   * FIFO size in Tqs is encoded as (n / 256) - 1.
   * Each burst is n * 8 (PBLX8) * 16 (AXI width) == 128 bytes.
   * Half of n * 256 is n * 128, so pbl == Tqs, modulo the -1.
   */
  Tqs = (128 << TxFifoSize) / 256 - 1;
  Pbl = ((Tqs + 1) > 32) ? 32 : (Tqs + 1);

  MmioAndThenOr32 ((UINTN)&DmaBaseAddress->Ch0TxCtrl,
                  ~(EMAC_DQ_DMA_CH0_TX_CONTROL_TXPBL_MSK <<
                  EMAC_DQ_DMA_CH0_TX_CONTROL_TXPBL_SHIFT),
                  Pbl << EMAC_DQ_DMA_CH0_TX_CONTROL_TXPBL_SHIFT);

  MmioAndThenOr32 ((UINTN)&DmaBaseAddress->Ch0RxCtrl,
                  ~(EMAC_DQ_DMA_CH0_RX_CONTROL_RXPBL_MSK <<
                  EMAC_DQ_DMA_CH0_RX_CONTROL_RXPBL_SHIFT),
                  8 << EMAC_DQ_DMA_CH0_RX_CONTROL_RXPBL_SHIFT);

  /* DMA performance configuration */
  Reg = (2 << EMAC_DQ_DMA_SYSBUS_MODE_RD_OSR_LMT_SHIFT) |
        EMAC_DQ_DMA_SYSBUS_MODE_EAME | EMAC_DQ_DMA_SYSBUS_MODE_BLEN16 |
        EMAC_DQ_DMA_SYSBUS_MODE_BLEN8 | EMAC_DQ_DMA_SYSBUS_MODE_BLEN4;
  MmioWrite32 ((UINTN)&DmaBaseAddress->SysBusMode, Reg);

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacSetupTxdesc (
  IN  EMAC_DQ_DEVICE    *EmacDev,
  IN  EMAC_DQ_DMA_REGS  *DmaBaseAddress
 )
{
  EFI_STATUS             Status;
  EMAC_DQ_HW_DESCRIPTOR  *TxDescriptor;
  UINTN                  Index;

  UINTN DescriptorSize = EMAC_DQ_DESCRIPTORS_SIZE;
  UINTN BufferSize = EMAC_DQ_ETH_BUFSIZE;

  /* Allocate descriptor memory */
  Status = DmaAllocateBuffer (EfiBootServicesData,
                              EFI_SIZE_TO_PAGES(EMAC_DQ_DESCRIPTORS_SIZE),
                              &EmacDev->TxdescRing);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "%a(): Failed to allocate TX descriptor: %r\n",
            __func__, Status));
    return Status;
  }

  /* Allocate buffer memory */
  Status = DmaAllocateBuffer (EfiBootServicesData,
                              EFI_SIZE_TO_PAGES (EMAC_DQ_TX_TOTAL_BUFSIZE),
                              &EmacDev->TxBuffer);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "%a(): Failed to allocate TX buffer: %r\n",
           __func__, Status));
  }

  for (Index = 0; Index < EMAC_DQ_DESCRIPTORS_TX; Index++) {
    /* Map descriptor */
    Status = DmaMap (MapOperationBusMasterWrite,
                    EmacDev->TxdescRing + (DescriptorSize * Index),
                    &DescriptorSize,
                    &EmacDev->TxdescRingMap[Index].AddrMap,
                    &EmacDev->TxdescRingMap[Index].Mapping);
    if (EFI_ERROR (Status)) {
      DEBUG ((DEBUG_ERROR, "%a(): Failed to map TX descriptor: %r\n",
              __func__, Status));
      return Status;
    }

    /* Map buffer */
    Status = DmaMap (MapOperationBusMasterWrite,
                    EmacDev->TxBuffer + (EMAC_DQ_ETH_BUFSIZE * Index),
                    &BufferSize,
                    &EmacDev->TxBufferMap[Index].AddrMap,
                    &EmacDev->TxBufferMap[Index].Mapping);
    if (EFI_ERROR (Status)) {
      DEBUG ((DEBUG_ERROR, "%a():Failed to map TX buffer: %r\n",
             __func__, Status));
      return Status;
    }

    /* Assign TX buffer to descriptor */
    TxDescriptor = (EMAC_DQ_HW_DESCRIPTOR *)EmacDev->TxdescRingMap[Index].AddrMap;
    TxDescriptor->Des0 = (UINT32)((UINTN)EmacDev->TxBuffer +
                                  (Index * EMAC_DQ_ETH_BUFSIZE));
    TxDescriptor->Des1 = 0;
    TxDescriptor->Des2 = 0;
    TxDescriptor->Des3 = 0;
  }

  /* Write the address of TX descriptor list */
  MmioWrite32 ((UINTN)&DmaBaseAddress->Ch0TxDescListHighAdd, 0);
  MmioWrite32 ((UINTN)&DmaBaseAddress->Ch0TxDescListAdd,
               (UINT32)EmacDev->TxdescRingMap[0].AddrMap);
  MmioWrite32 ((UINTN)&DmaBaseAddress->Ch0TxDescRingLen,
               EMAC_DQ_DESCRIPTORS_TX - 1);

  DEBUG((DEBUG_INFO,
    "TxDescRingMap[0].AddrMap = 0x%lx\n",
    (UINT64)EmacDev->TxdescRingMap[0].AddrMap
  ));

  /* Initialize the descriptor number */
  EmacDev->TxCurrentDescriptorNum = 0;
  EmacDev->TxNextDescriptorNum = 0;

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacSetupRxdesc (
  IN  EMAC_DQ_DEVICE    *EmacDev,
  IN  EMAC_DQ_DMA_REGS  *DmaBaseAddress
  )
{
  EFI_STATUS             Status;
  EMAC_DQ_HW_DESCRIPTOR  *RxDescriptor;
  INTN                   Index;

  UINTN DescriptorSize = EMAC_DQ_DESCRIPTORS_SIZE;
  UINTN BufferSize = EMAC_DQ_ETH_BUFSIZE;

  /* Allocate descriptor memory */
  Status = DmaAllocateBuffer (EfiBootServicesData,
                              EFI_SIZE_TO_PAGES(EMAC_DQ_DESCRIPTORS_SIZE),
                              &EmacDev->RxdescRing);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "%a(): Failed to allocate RX descriptor: %r\n",
           __func__, Status));
    return Status;
  }

  /* Allocate buffer memory */
  Status = DmaAllocateBuffer (EfiBootServicesData,
                              EFI_SIZE_TO_PAGES (EMAC_DQ_RX_TOTAL_BUFSIZE),
                              &EmacDev->RxBuffer);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "%a(): Failed to allocate RX buffer: %r\n",
           __func__, Status));
  }

  for (Index = 0; Index < EMAC_DQ_DESCRIPTORS_RX; Index++) {
    /* Map descriptor */
    Status = DmaMap (MapOperationBusMasterWrite,
                     EmacDev->RxdescRing + (DescriptorSize * Index),
                     &DescriptorSize,
                     &EmacDev->RxdescRingMap[Index].AddrMap,
                     &EmacDev->RxdescRingMap[Index].Mapping);
    if (EFI_ERROR (Status)) {
      DEBUG ((DEBUG_ERROR, "%a(): Failed to map RX descriptor: %r\n",
            __func__, Status));
      return Status;
    }

    /* Map buffer */
    Status = DmaMap (MapOperationBusMasterWrite,
                     EmacDev->RxBuffer + (EMAC_DQ_ETH_BUFSIZE * Index),
                     &BufferSize,
                     &EmacDev->RxBufferMap[Index].AddrMap,
                     &EmacDev->RxBufferMap[Index].Mapping);
    if (EFI_ERROR (Status)) {
      DEBUG ((DEBUG_ERROR, "%a(): Failed to map RX buffer: %r\n",
             __func__, Status));
      return Status;
    }

    /* Assign RX buffer to descriptor */
    RxDescriptor = (EMAC_DQ_HW_DESCRIPTOR *)EmacDev->RxdescRingMap[Index].AddrMap;
    RxDescriptor->Des0 = (UINT32)((UINTN)EmacDev->RxBuffer +
                                  (Index * EMAC_DQ_ETH_BUFSIZE));
    RxDescriptor->Des1 = 0;
    RxDescriptor->Des2 = 0;
    RxDescriptor->Des3 = EMAC_DQ_DESC3_OWN | EMAC_DQ_DESC3_BUF1V;
  }

  /* Write the address of RX descriptor list */
  MmioWrite32 ((UINTN)&DmaBaseAddress->Ch0RxDescListHighAdd, 0);
  MmioWrite32 ((UINTN)&DmaBaseAddress->Ch0RxDescListAdd,
               (UINT32)EmacDev->RxdescRingMap[0].AddrMap);
  MmioWrite32 ((UINTN)&DmaBaseAddress->Ch0RxDescRingLen,
               EMAC_DQ_DESCRIPTORS_RX - 1);

  /* Initialize the descriptor number */
  EmacDev->RxCurrentDescriptorNum = 0;
  EmacDev->RxNextDescriptorNum = 0;

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacDescriptorInit (
 IN  EMAC_DQ_DEVICE    *EmacDev,
 IN  EMAC_DQ_MAC_REGS  *MacBaseAddress,
 IN  EMAC_DQ_DMA_REGS  *DmaBaseAddress
 )
{
  EFI_STATUS  Status;

  Status = EmacSetupTxdesc (EmacDev, DmaBaseAddress);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = EmacSetupRxdesc (EmacDev, DmaBaseAddress);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  /* Enable everything */
  MmioOr32 ((UINTN)&DmaBaseAddress->Ch0RxCtrl, EMAC_DQ_DMA_CH0_RX_CONTROL_SR);
  MmioOr32 ((UINTN)&DmaBaseAddress->Ch0TxCtrl, EMAC_DQ_DMA_CH0_TX_CONTROL_ST);
  MmioOr32 ((UINTN)&MacBaseAddress->Config, EMAC_DQ_CONFIGURATION_TE |
            EMAC_DQ_CONFIGURATION_RE);

  /* TX tail pointer not written until we need to TX a packet */
  /*
   * Point RX tail pointer at last descriptor. Ideally, we'd point at the
   * first descriptor, implying all descriptors were available. However,
   * that's not distinguishable from none of the descriptors being
   * available.
   */
  MmioWrite32 ((UINTN)&DmaBaseAddress->Ch0RxDescTailPtr,
              (UINT32)EmacDev->RxdescRingMap[EMAC_DQ_DESCRIPTORS_RX-1].AddrMap);

  return EFI_SUCCESS;
}

VOID
EFIAPI
EmacSetMacAddress (
  IN  EFI_MAC_ADDRESS   *MacAddress,
  IN  EMAC_DQ_MAC_REGS  *MacBaseAddress
  )
{
  /* Note: This MAC_ADDR0 registers programming sequence cannot be swap:
   * Must program HIGH Offset first before LOW Offset
   * because synchronization is triggered when MAC Address0 Low Register are written.
   */
  MmioWrite32 ((UINTN)&MacBaseAddress->Add0High,
               (UINT32)(MacAddress->Addr[4] & 0xFF) |
               ((MacAddress->Addr[5] & 0xFF) << 8));
  /* MacAddress->Addr[0,1,2] is the 3 bytes OUI */
  MmioWrite32 ((UINTN)&MacBaseAddress->Add0Low,
               (MacAddress->Addr[0] & 0xFF) |
               ((MacAddress->Addr[1] & 0xFF) << 8) |
               ((MacAddress->Addr[2] & 0xFF) << 16) |
               ((MacAddress->Addr[3] & 0xFF) << 24));

  DEBUG ((DEBUG_INFO, "%a(): Add0Low = 0x%08X \n", __func__,
          MmioRead32 ((UINTN)&MacBaseAddress->Add0Low)));
  DEBUG ((DEBUG_INFO, "%a(): Add0High = 0x%08X \n", __func__,
          MmioRead32 ((UINTN)&MacBaseAddress->Add0High)));

  return;
}

VOID
EFIAPI
EmacReadMacAddress (
  OUT  EFI_MAC_ADDRESS   *MacAddress,
  IN   EMAC_DQ_MAC_REGS  *MacBaseAddress
  )
{
  UINT32  MacAddrHighValue;
  UINT32  MacAddrLowValue;

  /* Read the Mac Addr high register */
  MacAddrHighValue = (MmioRead32 ((UINTN)&MacBaseAddress->Add0High) & 0xFFFF);
  /* Read the Mac Addr low register */
  MacAddrLowValue = MmioRead32 ((UINTN)&MacBaseAddress->Add0Low);

  SetMem (MacAddress, sizeof(*MacAddress), 0);
  MacAddress->Addr[0] = (MacAddrLowValue & 0xFF);
  MacAddress->Addr[1] = (MacAddrLowValue & 0xFF00) >> 8;
  MacAddress->Addr[2] = (MacAddrLowValue & 0xFF0000) >> 16;
  MacAddress->Addr[3] = (MacAddrLowValue & 0xFF000000) >> 24;
  MacAddress->Addr[4] = (MacAddrHighValue & 0xFF);
  MacAddress->Addr[5] = (MacAddrHighValue & 0xFF00) >> 8;

  DEBUG ((DEBUG_INFO, "%a(): MAC Address = %02X:%02X:%02X:%02X:%02X:%02X\n",
         __func__,
         MacAddress->Addr[0], MacAddress->Addr[1], MacAddress->Addr[2],
         MacAddress->Addr[3], MacAddress->Addr[4], MacAddress->Addr[5]
  ));

  return;
}

STATIC
EFI_STATUS
EFIAPI
EmacPhyWaitIdle (
  IN  UINT32  *MdioAddr
 )
{
  UINT32  Reg;
  UINT32  Timeout;

  Timeout = EMAC_DQ_PHY_WAIT_IDLE_TIMEOUT_MS;
  do {
    Reg = ~MmioRead32 ((UINTN)MdioAddr);
    if ((Reg & EMAC_DQ_MAC_MDIO_ADDRESS_GB) == EMAC_DQ_MAC_MDIO_ADDRESS_GB) {
      break;
    }
    MicroSecondDelay (1000);
    Timeout--;
  } while (Timeout);

  if (!Timeout) {
    DEBUG ((DEBUG_INFO, "SNP:PHY: %a: Wait Idle Timeout %dms\n", __func__, Timeout));
    return EFI_TIMEOUT;
  }

  return EFI_SUCCESS;
}


STATIC
EFI_STATUS
EFIAPI
EmacMdioWrite (
  IN  UINT32         Addr,
  IN  UINT32         Rda,
  IN  UINT32         Data,
  IN  PHY_INTERFACE  *PhyInter
  )
{
  EFI_STATUS  Status;
  UINT32      Reg;

  Status = EmacPhyWaitIdle (PhyInter->PhyMdioAddr);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "SNP:PHY: %a: Not Idle at Entry\n", __func__));
    return Status;
  }

  MmioWrite32 ((UINTN)PhyInter->PhyMdioData, Data);

  Reg = MmioRead32 ((UINTN)PhyInter->PhyMdioAddr);
  Reg &= EMAC_DQ_MAC_MDIO_ADDRESS_SKAP | EMAC_DQ_MAC_MDIO_ADDRESS_C45E;
  Reg |= (Addr << EMAC_DQ_MAC_MDIO_ADDRESS_PA_SHIFT) |
         (Rda << EMAC_DQ_MAC_MDIO_ADDRESS_RDA_SHIFT) |
         (EMAC_DQ_MAC_MDIO_ADDRESS_CR_250_300 <<
         EMAC_DQ_MAC_MDIO_ADDRESS_CR_SHIFT) |
         (EMAC_DQ_MAC_MDIO_ADDRESS_GOC_WRITE <<
         EMAC_DQ_MAC_MDIO_ADDRESS_GOC_SHIFT) |
         EMAC_DQ_MAC_MDIO_ADDRESS_GB;
  MmioWrite32 ((UINTN)PhyInter->PhyMdioAddr, Reg);

  Status = EmacPhyWaitIdle (PhyInter->PhyMdioAddr);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "SNP:PHY: %a: Write Not Complete\n", __func__));
    return Status;
  }

  return EFI_SUCCESS;
}


STATIC
EFI_STATUS
EFIAPI
EmacMdioRead (
  IN      UINT32         Addr,
  IN      UINT32         Rda,
     OUT  UINT32         *Data,
  IN      PHY_INTERFACE  *PhyInter
  )
{
  EFI_STATUS  Status;
  UINT32      Reg;

  Status = EmacPhyWaitIdle (PhyInter->PhyMdioAddr);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "SNP:PHY: %a: Not Idle at Entry\n", __func__));
    return Status;
  }

  Reg = MmioRead32 ((UINTN)PhyInter->PhyMdioAddr);
  Reg &= EMAC_DQ_MAC_MDIO_ADDRESS_SKAP | EMAC_DQ_MAC_MDIO_ADDRESS_C45E;
  Reg |= (Addr << EMAC_DQ_MAC_MDIO_ADDRESS_PA_SHIFT) |
          (Rda << EMAC_DQ_MAC_MDIO_ADDRESS_RDA_SHIFT) |
          (EMAC_DQ_MAC_MDIO_ADDRESS_CR_250_300 <<
          EMAC_DQ_MAC_MDIO_ADDRESS_CR_SHIFT) |
          (EMAC_DQ_MAC_MDIO_ADDRESS_GOC_READ <<
          EMAC_DQ_MAC_MDIO_ADDRESS_GOC_SHIFT) |
          EMAC_DQ_MAC_MDIO_ADDRESS_GB;
  MmioWrite32 ((UINTN)PhyInter->PhyMdioAddr, Reg);

  Status = EmacPhyWaitIdle (PhyInter->PhyMdioAddr);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "SNP:PHY: %a: Read Not Complete\n", __func__));
    return Status;
  }

  Reg = MmioRead32 ((UINTN)PhyInter->PhyMdioData);
  Reg &= EMAC_DQ_MAC_MDIO_DATA_GD_MSK;
  *Data = Reg;

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacAdjustPhyLink (
  IN  EMAC_DQ_MAC_REGS  *MacBaseAddress,
  IN  EMAC_DQ_MTL_REGS  *MtlBaseAddress,
  IN  UINT32            *PhySpeed,
  IN  UINT32            *PhyDuplex
  )
{
  EFI_STATUS  Status;

  if (*PhyDuplex ==  PHY_FULL_DUPLEX) {
    Status = MmioOr32 ((UINTN)&MacBaseAddress->Config,
                        EMAC_DQ_MAC_CONFIGURATION_DM);
    if (EFI_ERROR (Status)) {
      return Status;
    }
  } else { /* PHY_HALF_DUPLEX */
    Status = MmioAnd32 ((UINTN)&MacBaseAddress->Config,
                        ~EMAC_DQ_MAC_CONFIGURATION_DM);
    if (EFI_ERROR (Status)) {
      return Status;
    }

    /* Flush TX queue when switching to half-duplex */
    Status = MmioOr32 ((UINTN)&MtlBaseAddress->TxQ0OperationMode,
                       EMAC_DQ_MTL_TXQ0_OPERATION_MODE_FTQ);
    if (EFI_ERROR (Status)) {
      return Status;
    }
  }

  switch (*PhySpeed) {
  case PHY_SPD_1000:
    Status = MmioAnd32 ((UINTN)&MacBaseAddress->Config,
                        ~(EMAC_DQ_MAC_CONFIGURATION_PS |
                        EMAC_DQ_MAC_CONFIGURATION_FES));
    break;
  case PHY_SPD_100:
    Status = MmioOr32 ((UINTN)&MacBaseAddress->Config,
                        EMAC_DQ_MAC_CONFIGURATION_PS);
    Status = MmioOr32 ((UINTN)&MacBaseAddress->Config,
                        EMAC_DQ_MAC_CONFIGURATION_FES);
    break;
  case PHY_SPD_10:
    Status = MmioAndThenOr32 ((UINTN)&MacBaseAddress->Config,
                              ~EMAC_DQ_MAC_CONFIGURATION_FES,
                              EMAC_DQ_MAC_CONFIGURATION_PS);
    break;
  default:
    DEBUG ((DEBUG_INFO, "SNP:PHY: Invalid Speed %d!\n", *PhySpeed));
    return EFI_INVALID_PARAMETER;
  }
  if (EFI_ERROR (Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
EmacInitPhyInterface (
  IN  EMAC_DQ_MAC_REGS  *MacBaseAddress,
  IN  PHY_DEVICE     *PhyDev
  )
{
  EFI_STATUS Status;

  Status = gBS->AllocatePool (
                  EfiBootServicesData,
                  sizeof(PHY_INTERFACE),
                  (VOID **)&PhyDev->PhyMdioInter
                  );
  if (EFI_ERROR (Status)) {
    return Status;
  }

  PhyDev->PhyMdioInter->PhyMdioWrite = EmacMdioWrite;
  PhyDev->PhyMdioInter->PhyMdioRead = EmacMdioRead;
  PhyDev->PhyMdioInter->PhyMdioAddr = (UINT32 *)&MacBaseAddress->MdioAdd;
  PhyDev->PhyMdioInter->PhyMdioData = (UINT32 *)&MacBaseAddress->MdioData;

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
EmacInitialization (
  IN  EMAC_DQ_DEVICE   *EmacDev,
  IN  PHY_DEVICE       *PhyDev,
  IN  EFI_MAC_ADDRESS  *EmacAddr
  )
{
  BOOLEAN     LinkChanged;
  EFI_STATUS  Status;
  UINTN       Reg;
  UINTN       Timeout;

  DEBUG ((DEBUG_INFO, "%a(): Started EMAC Initialization\n", __func__));

  Status = EmacInitPhyInterface(EmacDev->MacBase, PhyDev);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  /* Wait for EMAC_DQ_DMA_MODE_SWR */
  Timeout = EMAC_DQ_DMA_MODE_SWR_TIMEOUT_MS;
  while(1) {
    Reg = MmioRead32 ((UINTN)&EmacDev->DmaBase->Mode);
    if ((Reg & EMAC_DQ_DMA_MODE_SWR) == 0) {
      break;
    } else if (Timeout == 0) {
      return EFI_DEVICE_ERROR;
    }
    MicroSecondDelay(1000);
    Timeout--;
  }

  /* Set tick counter */
  MmioWrite32 ((UINTN)&EmacDev->MacBase->UsTicCntr, 124);

  /* Configure PHY */
  Status = EmacPhyDxeInitialization (PhyDev);
  if (EFI_ERROR (Status)) {
    return EFI_DEVICE_ERROR;
  }

  /* Initialize Link (Auto Negotiate) */
  DEBUG ((DEBUG_INFO, "SNP:DXE: Auto-Negotiating Ethernet PHY Link ...\n"));
  Status = EmacPhyCheckLink (PhyDev, &LinkChanged);
  if (EFI_ERROR(Status)) {
    return EFI_DEVICE_ERROR;
  }

  /* Adjust link if negotiation success */
  if ((LinkChanged) && (PhyDev->PhyCurLink == PHY_LINK_UP)) {
    Status = EmacAdjustPhyLink (EmacDev->MacBase, EmacDev->MtlBase,
                                &PhyDev->Speed, &PhyDev->Duplex);
    if (EFI_ERROR (Status)) {
      return Status;
    }
  }

  EmacSetMacAddress (EmacAddr, EmacDev->MacBase);

  /* Init MTL Registers */
  Status = EmacMtlInit (EmacDev->MacBase, EmacDev->MtlBase);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  /* Init MAC Registers */
  Status = EmacMacInit (EmacDev->MacBase);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  /* Init DMA Registers */
  Status = EmacDmaInit (EmacDev->MacBase, EmacDev->DmaBase);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  /*  Init Descriptors */
  Status = EmacDescriptorInit (EmacDev, EmacDev->MacBase, EmacDev->DmaBase);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
EmacReset (
  IN  EMAC_DQ_DEVICE  *EmacDev,
  IN  PHY_DEVICE      *PhyDev
  )
{
  EFI_STATUS  Status;

  /* Initiate PHY reset */
  Status = EmacPhySoftReset (PhyDev);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
EmacIsLinkAlive (
  IN  EMAC_DQ_DEVICE  *EmacDev,
  IN  PHY_DEVICE      *PhyDev
  )
{
  EFI_STATUS  Status;
  BOOLEAN     LinkChanged;

  Status = EmacPhyCheckLink (PhyDev, &LinkChanged);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if ((LinkChanged) && (PhyDev->PhyCurLink == PHY_LINK_UP)) {
    Status = EmacAdjustPhyLink (EmacDev->MacBase, EmacDev->MtlBase,
                                &PhyDev->Speed, &PhyDev->Duplex);
    if (EFI_ERROR (Status)) {
      return Status;
    }
  }

  return EFI_SUCCESS;
}

VOID
EFIAPI
EmacStopTxRx (
  IN  EMAC_DQ_DEVICE  *EmacDev
  )
{
  UINT32 Prxq;
  UINT32 Reg;
  UINT32 RxqSts;
  UINT32 Timeout;
  UINT32 TrcSts;
  UINT32 TxqSts;

  DEBUG ((DEBUG_INFO, "%a(): Stopped EMAC TX RX\n", __func__));

  /* Disable TX DMA */
  MmioAnd32 ((UINTN)EmacDev->DmaBase->Ch0TxCtrl,
         ~EMAC_DQ_DMA_CH0_TX_CONTROL_ST);

  /* Wait for TX all packets to drain out of MTL */
  Timeout = EMAC_DQ_TX_MTL_DRAIN_TIMEOUT_MS;
  do {
    Reg = MmioRead32 ((UINTN)EmacDev->MtlBase->TxQ0Debug);
    TrcSts = (Reg >> EMAC_DQ_MTL_TXQ0_DEBUG_TRCSTS_SHIFT) &
      EMAC_DQ_MTL_TXQ0_DEBUG_TRCSTS_MSK;
    TxqSts = Reg & EMAC_DQ_MTL_TXQ0_DEBUG_TXQSTS;
    if ((TrcSts != 1) && (!TxqSts)) {
      break;
    }
    MicroSecondDelay(1000);
    Timeout--;
  } while (Timeout);

  /* Turn off MAC TX and RX */
  MmioAnd32 ((UINTN)EmacDev->MacBase->Config,
         ~(EMAC_DQ_CONFIGURATION_TE | EMAC_DQ_CONFIGURATION_RE));

  /* Wait for all RX packets to drain out of MTL */
  Timeout = EMAC_DQ_RX_MTL_DRAIN_TIMEOUT_MS;
  do {
    Reg = MmioRead32 ((UINTN)EmacDev->MtlBase->RxQ0Debug);
    Prxq = (Reg >> EMAC_DQ_MTL_RXQ0_DEBUG_PRXQ_SHIFT) &
      EMAC_DQ_MTL_RXQ0_DEBUG_PRXQ_MSK;
    RxqSts = (Reg >> EMAC_DQ_MTL_RXQ0_DEBUG_RXQSTS_SHIFT) &
      EMAC_DQ_MTL_RXQ0_DEBUG_RXQSTS_MSK;
    if ((!Prxq) && (!RxqSts)) {
      break;
    }
    MicroSecondDelay(1000);
    Timeout--;
  } while (Timeout);

  /* Turn off RX DMA */
  MmioAnd32 ((UINTN)EmacDev->DmaBase->Ch0RxCtrl,
         ~EMAC_DQ_DMA_CH0_RX_CONTROL_SR);

  return;
}

VOID
EFIAPI
EmacGetIntStatus (
  OUT  UINT32            *IrqStat  OPTIONAL,
  IN   EMAC_DQ_MAC_REGS  *MacBaseAddress
  )
{
  UINT32  Reg;

  Reg = MmioRead32 ((UINTN)&MacBaseAddress->IntSts);

  if ((Reg >> EMAC_DQ_INT_EN_TXSTSIS_SHIFT) & EMAC_DQ_INT_EN_TXSTSIS_MSK) {
      *IrqStat |= EFI_SIMPLE_NETWORK_TRANSMIT_INTERRUPT;
  }

  if ((Reg >> EMAC_DQ_INT_EN_RXSTSIS_SHIFT) & EMAC_DQ_INT_EN_RXSTSIS_MSK) {
      *IrqStat |= EFI_SIMPLE_NETWORK_RECEIVE_INTERRUPT;
  }

  return;
}

VOID
EFIAPI
EmacGetStatistic (
  OUT  EFI_NETWORK_STATISTICS  *Statistic,
  IN   EMAC_DQ_MAC_REGS        *MacBaseAddress
  )
{
  EFI_NETWORK_STATISTICS  *Stats;

  DEBUG ((DEBUG_INFO, "%a(): EMAC Get Statistic\n", __func__));

  Stats = AllocateZeroPool (sizeof (EFI_NETWORK_STATISTICS));
  if (Stats == NULL) {
    return;
  }

  /* Total number of frames received. Includes frames with errors and dropped frames */
  Stats->RxTotalFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxPktCntGdBd);
  /* Number of valid frames received and copied into receive buffers */
  Stats->RxGoodFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxUnicastPktGd) +
                        MmioRead32 ((UINTN)&MacBaseAddress->RxBroadcastPktGd) +
                        MmioRead32 ((UINTN)&MacBaseAddress->RxMultiPktGd);
  /* Number of frames below the minimum length for the communications device */
  Stats->RxUndersizeFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxUnderSizePktGd);
  /* Number of frames longer than the maximum length for the communications device */
  Stats->RxOversizeFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxOverSizePktGd);
  /* Valid frames that were dropped because receive buffers were full */
  Stats->RxDroppedFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxLenErrPkt);
  /* Number of valid unicast frames received and not dropped */
  Stats->RxUnicastFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxUnicastPktGd);
  /* Number of valid broadcast frames received and not dropped */
  Stats->RxBroadcastFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxBroadcastPktGd);
  /* Number of valid multicast frames received and not dropped */
  Stats->RxMulticastFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxMultiPktGd);
  /* Number of frames with CRC or alignment errors */
  Stats->RxCrcErrorFrames = MmioRead32 ((UINTN)&MacBaseAddress->RxCrcErrPkt);
  /*Total number of bytes received. Includes frames with errors and dropped frames */
  Stats->RxTotalBytes = MmioRead32 ((UINTN)&MacBaseAddress->RxOctetCntGdBd);

  /* Total number of frames transmitted. Includes frames with errors and dropped frames */
  Stats->TxTotalFrames = MmioRead32 ((UINTN)&MacBaseAddress->TxPktCntGdBd);
  /* Number of valid frames transmitted and copied into receive buffers */
  Stats->TxGoodFrames = MmioRead32 ((UINTN)&MacBaseAddress->TxPktCntGd);
  /* Number of frames below the minimum length for the media. This would be less than 64 for Ethernet */
  Stats->TxUndersizeFrames = 0; /* no data available */
  /* Number of frames longer than the maximum length for the media. This would be greater than 1500 for Ethernet */
  Stats->TxOversizeFrames = MmioRead32 ((UINTN)&MacBaseAddress->TxOverSzPktGd);
  /* Valid frames that were dropped because receive buffers were full */
  Stats->TxDroppedFrames = 0; /* no data available */
  /* Number of valid unicast frames transmitted and not dropped */
  Stats->TxUnicastFrames = MmioRead32 ((UINTN)&MacBaseAddress->TxOverSzPktGd) -
                           MmioRead32 ((UINTN)&MacBaseAddress->TxBroadcastPktGd) -
                           MmioRead32 ((UINTN)&MacBaseAddress->TxMultiPktGd);
  /* Number of valid broadcast frames transmitted and not dropped */
  Stats->TxBroadcastFrames = MmioRead32 ((UINTN)&MacBaseAddress->TxBroadcastPktGd);
  /* Number of valid multicast frames transmitted and not dropped */
  Stats->TxMulticastFrames = MmioRead32 ((UINTN)&MacBaseAddress->TxMultiPktGd);
  /* Number of frames with CRC or alignment errors */
  Stats->TxCrcErrorFrames = 0; /* no data available */
  /* Total number of bytes transmitted. Includes frames with errors and dropped frames */
  Stats->TxTotalBytes = MmioRead32 ((UINTN)&MacBaseAddress->TxOctetCntGdBd);

  /* Number of collisions detected on this subnet */
  Stats->Collisions = MmioRead32 ((UINTN)&MacBaseAddress->TxSingleColGdPkt) +
                      MmioRead32 ((UINTN)&MacBaseAddress->TxMulColGdPkt) +
                      MmioRead32 ((UINTN)&MacBaseAddress->TxLateColPkt) +
                      MmioRead32 ((UINTN)&MacBaseAddress->TxExtensiveColPkt);
  /* Number of frames destined for unsupported protocol */
  Stats->UnsupportedProtocol = 0; /* no data available */
  /* Number of valid frames received that were duplicated */
  Stats->RxDuplicatedFrames = 0; /* no data available */
  /* Number of encrypted frames received that failed to decrypt */
  Stats->RxDecryptErrorFrames = 0; /* no data available */
  /* Number of frames that failed to transmit after exceeding the retry limit */
  Stats->TxErrorFrames = MmioRead32 ((UINTN)&MacBaseAddress->TxExcessiveDefErr);
  /* Number of frames transmitted successfully after more than one attempt */
  Stats->TxRetryFrames = 0; /* no data available */

  /* Populate the statistics */
  CopyMem (Statistic, Stats, sizeof (EFI_NETWORK_STATISTICS));

  return;
}

EFI_STATUS
EFIAPI
EmacRxFilters (
  IN  EMAC_DQ_DEVICE  *EmacDev
  )
{
  /* Feature not implemented */
  return EFI_SUCCESS;
}
