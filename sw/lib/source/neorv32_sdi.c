// ================================================================================ //
// The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              //
// Copyright (c) NEORV32 contributors.                                              //
// Copyright (c) Stephan Nolting. All rights reserved.                              //
// Licensed under the BSD-3-Clause license, see LICENSE for details.                //
// SPDX-License-Identifier: BSD-3-Clause                                            //
// ================================================================================ //

/**
 * @file neorv32_sdi.c
 * @brief Serial data interface controller (SDI) HW driver source file.
 */

#include <neorv32.h>

/**********************************************************************//**
 * Check if SDI unit was synthesized.
 * @return 0 if SDI was not synthesized, non-zero if SPI is available.
 **************************************************************************/
int neorv32_sdi_available(void) {

  return (int)((NEORV32_SYSINFO->SOC >> SYSINFO_SOC_IO_SDI) & 1U);
}

/**********************************************************************//**
 * Reset and configure SDI controller.
 * @param[in] rx_enable Enable receiver.
 * @param[in] tx_enable Enable transmitter.
 * @param[in] irq_select Interrupt trigger select (#NEORV32_SDI_IRQ_SEL_enum).
 **************************************************************************/
void neorv32_sdi_setup(int rx_enable, int tx_enable, int irq_select) {

  NEORV32_SDI->CTRL = 0; // reset

  uint32_t tmp = 0;
  tmp |= (uint32_t)(rx_enable  & 1U) << SDI_CTRL_RX_EN;    // enable receiver
  tmp |= (uint32_t)(tx_enable  & 1U) << SDI_CTRL_TX_EN;    // enable transmitter
  tmp |= (uint32_t)(irq_select & 3U) << SDI_CTRL_IRQ_SEL0; // interrupt trigger select

  NEORV32_SDI->CTRL = tmp;
}

/**********************************************************************//**
 * Get SDI FIFO depth.
 * @return FIFO depth (number of entries).
 **************************************************************************/
int neorv32_sdi_get_fifo_depth(void) {

  uint32_t tmp = (NEORV32_SDI->CTRL >> SDI_CTRL_FIFO0) & 0xfU;
  return (int)(1U << tmp);
}

/**********************************************************************//**
 * Push data to SDI output FIFO.
 * @note Blocking function (block until TX space available).
 * @param[in] data Byte to push into TX FIFO.
 **************************************************************************/
void neorv32_sdi_put(uint8_t data) {

  while (neorv32_sdi_tx_full());
  neorv32_sdi_put_nonblocking(data);
}

/**********************************************************************//**
 * Get data from SDI input FIFO.
 * @note Blocking function (block until RX data available).
 * @return Data byte read from RX FIFO.
 **************************************************************************/
uint8_t neorv32_sdi_get(void) {

  while (neorv32_sdi_rx_empty());
  return neorv32_sdi_get_nonblocking();
}
