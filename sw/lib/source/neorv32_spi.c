// ================================================================================ //
// The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              //
// Copyright (c) NEORV32 contributors.                                              //
// Copyright (c) Stephan Nolting. All rights reserved.                              //
// Licensed under the BSD-3-Clause license, see LICENSE for details.                //
// SPDX-License-Identifier: BSD-3-Clause                                            //
// ================================================================================ //

/**
 * @file neorv32_spi.c
 * @brief Serial peripheral interface controller (SPI) HW driver source file.
 */

#include <neorv32.h>

/**********************************************************************//**
 * Check if SPI unit was synthesized.
 * @return 0 if SPI was not synthesized, non-zero if SPI is available.
 **************************************************************************/
int neorv32_spi_available(void) {

  return (int)((NEORV32_SYSINFO->SOC >> SYSINFO_SOC_IO_SPI) & 1U);
}

/**********************************************************************//**
 * Enable and configure SPI controller. The SPI control register bits are listed in #NEORV32_SPI_CTRL_enum.
 * @param[in] prsc Clock prescaler select (0..7).  See #NEORV32_CLOCK_PRSC_enum.
 * @param[in] cdiv Clock divider (0..15).
 * @param[in] clk_phase Clock phase (0=sample on rising edge, 1=sample on falling edge).
 * @param[in] clk_polarity Clock polarity (when idle).
 **************************************************************************/
void neorv32_spi_setup(int prsc, int cdiv, int clk_phase, int clk_polarity) {

  NEORV32_SPI->CTRL = 0; // reset

  uint32_t tmp = 0;
  tmp |= (uint32_t)(1U           & 0x1U) << SPI_CTRL_EN;
  tmp |= (uint32_t)(clk_phase    & 0x1U) << SPI_CTRL_CPHA;
  tmp |= (uint32_t)(clk_polarity & 0x1U) << SPI_CTRL_CPOL;
  tmp |= (uint32_t)(prsc         & 0x7U) << SPI_CTRL_PRSC0;
  tmp |= (uint32_t)(cdiv         & 0xfU) << SPI_CTRL_CDIV0;

  NEORV32_SPI->CTRL = tmp;
}

/**********************************************************************//**
 * Get configured clock speed in Hz.
 * @return Actual configured SPI clock speed in Hz.
 **************************************************************************/
uint32_t neorv32_spi_get_clock_speed(void) {

  const uint16_t PRSC_LUT[8] = {2, 4, 8, 64, 128, 1024, 2048, 4096};

  uint32_t ctrl      = NEORV32_SPI->CTRL;
  uint32_t prsc_sel  = (ctrl >> SPI_CTRL_PRSC0) & 0x7U;
  uint32_t clock_div = (ctrl >> SPI_CTRL_CDIV0) & 0xfU;

  uint32_t tmp = 2 * PRSC_LUT[prsc_sel] * (1 + clock_div);
  return neorv32_sysinfo_get_clk() / tmp;
}

/**********************************************************************//**
 * Get SPI FIFO depth.
 * @return FIFO depth (number of entries), zero if no FIFO implemented
 **************************************************************************/
int neorv32_spi_get_fifo_depth(void) {

  uint32_t tmp = (NEORV32_SPI->CTRL >> SPI_CTRL_FIFO0) & 0x0fU;
  return (int)(1U << tmp);
}

/**********************************************************************//**
 * Activate single SPI chip select signal.
 * @note This function is blocking.
 * @param cs Chip select line to activate (0..7).
 **************************************************************************/
void neorv32_spi_cs_en(int cs) {

  while (neorv32_spi_tx_full()); // wait for free space in TX FIFO
  neorv32_spi_cs_en_nonblocking(cs);
}

/**********************************************************************//**
 * Deactivate currently active SPI chip select signal.
 * @note The SPI chip select output lines are HIGH when deactivated.
 * @note This function is blocking.
 **************************************************************************/
void neorv32_spi_cs_dis(void) {

  while (neorv32_spi_tx_full()); // wait for free space in TX FIFO
  neorv32_spi_cs_dis_nonblocking();
}

/**********************************************************************//**
 * Perform a single SPI data transfer (send a byte while receiving a byte).
 * @note This function is blocking.
 * @param tx_data Transmit data (8-bit, LSB-aligned).
 * @return Receive data (8-bit, LSB-aligned).
 **************************************************************************/
uint8_t neorv32_spi_transfer(uint8_t data) {

  while (neorv32_spi_tx_full()); // wait for free space in TX FIFO
  neorv32_spi_put_rtx_nonblocking(data);
  while (neorv32_spi_busy()); // wait for current transfer to finish
  return neorv32_spi_get_rx_nonblocking();
}

/**********************************************************************//**
 * Send byte via SPI and discard received data.
 * @note This function is blocking.
 * @param data Transmit data (8-bit, LSB-aligned).
 **************************************************************************/
void neorv32_spi_send(uint8_t data) {

  while (neorv32_spi_tx_full()); // wait for free space in TX FIFO
  neorv32_spi_put_tx_nonblocking(data);
  while (neorv32_spi_busy()); // wait for current transfer to finish
}

/**********************************************************************//**
 * Check if RX FIFO data is available.
 * @return Zero if no data available, non-zero if RX FIFO data is available.
 **************************************************************************/
int neorv32_spi_rx_avail(void) {

  return (int)((NEORV32_SPI->CTRL >> SPI_CTRL_RX_AVAIL) & 1U);
}

/**********************************************************************//**
 * Check if TX FIFO is empty.
 * @return Zero if RX FIFO is not empty, non-zero if RX FIFO is empty.
 **************************************************************************/
int neorv32_spi_tx_empty(void) {

  return (int)((NEORV32_SPI->CTRL >> SPI_CTRL_TX_EMPTY) & 1U);
}

/**********************************************************************//**
 * Check if TX FIFO is full.
 * @return Zero if TX FIFO is not full, non-zero if TX FIFO is full.
 **************************************************************************/
int neorv32_spi_tx_full(void) {

  return (int)((NEORV32_SPI->CTRL >> SPI_CTRL_TX_FULL) & 1U);
}

/**********************************************************************//**
 * Check if SPI transceiver is busy or TX FIFO not empty.
 * @return 0 if idle, non-zero if busy
 **************************************************************************/
int neorv32_spi_busy(void) {

  return (int)((NEORV32_SPI->CTRL >> SPI_CTRL_TX_BUSY) & 1U);
}
