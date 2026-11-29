// ================================================================================ //
// The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              //
// Copyright (c) NEORV32 contributors.                                              //
// Copyright (c) Stephan Nolting. All rights reserved.                              //
// Licensed under the BSD-3-Clause license, see LICENSE for details.                //
// SPDX-License-Identifier: BSD-3-Clause                                            //
// ================================================================================ //

/**
 * @file neorv32_sdi.h
 * @brief Serial data interface controller (SDI) HW driver header file.
 */

#ifndef NEORV32_SDI_H
#define NEORV32_SDI_H

#include <neorv32.h>
#include <stdint.h>

/**********************************************************************//**
 * @name IO Device: Serial Data Interface (SDI)
 **************************************************************************/
/**@{*/
/** SDI module prototype */
typedef volatile struct __attribute__((packed,aligned(4))) {
  uint32_t CTRL; /**< control register (#NEORV32_SDI_CTRL_enum) */
  uint32_t DATA; /**< data register */
} neorv32_sdi_t;

/** SDI module hardware handle (#neorv32_sdi_t) */
#define NEORV32_SDI ((neorv32_sdi_t*) (NEORV32_SDI_BASE))

/** SDI control register bits */
enum NEORV32_SDI_CTRL_enum {
  SDI_CTRL_RX_EN    =  0, /**< SDI control register(0) (r/w): Enable receiver */
  SDI_CTRL_TX_EN    =  1, /**< SDI control register(1) (r/w): Enable transmitter */
  SDI_CTRL_IRQ_SEL0 =  2, /**< SDI control register(2) (r/w): Interrupt select, bit 0 (LSB) */
  SDI_CTRL_IRQ_SEL1 =  3, /**< SDI control register(3) (r/w): Interrupt select, bit 1 (MSB) */

  SDI_CTRL_RX_EMPTY = 16, /**< SDI control register(16) (r/-): RX FIFO empty */
  SDI_CTRL_RX_HALF  = 17, /**< SDI control register(17) (r/-): RX FIFO at least half full */
  SDI_CTRL_RX_FULL  = 18, /**< SDI control register(18) (r/-): RX FIFO full */
  SDI_CTRL_RX_OVER  = 19, /**< SDI control register(19) (r/-): RX FIFO overflow */
  SDI_CTRL_TX_EMPTY = 20, /**< SDI control register(20) (r/-): TX FIFO empty */
  SDI_CTRL_TX_HALF  = 21, /**< SDI control register(21) (r/-): TX FIFO at least half full */
  SDI_CTRL_TX_FULL  = 22, /**< SDI control register(22) (r/-): TX FIFO full */
  SDI_CTRL_TX_UNDER = 23, /**< SDI control register(23) (r/-): TX FIFO underflow */

  SDI_CTRL_CS_EN    = 27, /**< SDI control register(27) (r/-): Chip-select is active when set */
  SDI_CTRL_FIFO0    = 28, /**< SDI control register(28) (r/-): log2 of SDI FIFO size, bit 0 (LSB) */
  SDI_CTRL_FIFO3    = 31  /**< SDI control register(31) (r/-): log2 of SDI FIFO size, bit 3 (MSB) */
};

/** Interrupt select */
enum NEORV32_SDI_IRQ_SEL_enum {
  SDI_IRQ_RX_AVAIL = 0, /**< 0: interrupt if RX FIFO not empty (data available) */
  SDI_IRQ_RX_HALF  = 1, /**< 1: interrupt if RX FIFO at least half full */
  SDI_IRQ_TX_EMPTY = 2, /**< 2: interrupt if TX FIFO empty */
  SDI_IRQ_TX_NHALF = 3  /**< 3: interrupt if TX FIFO less than half full */
};
/**@}*/

/**********************************************************************//**
 * @name Prototypes
 **************************************************************************/
/**@{*/
int     neorv32_sdi_available(void);
void    neorv32_sdi_setup(int rx_enable, int tx_enable, int irq_select);
int     neorv32_sdi_fifo_depth(void);
void    neorv32_sdi_put(uint8_t data);
uint8_t neorv32_sdi_get(void);
/**@}*/

/**********************************************************************//**
 * Check if RX FIFO is empty.
 * @return Non-zero if RX FIFO is empty, zero if data available.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_sdi_rx_empty(void) {
  return (int)((NEORV32_SDI->CTRL >> SDI_CTRL_RX_EMPTY) & 1U);
}

/**********************************************************************//**
 * Check if RX FIFO is full.
 * @return Non-zero if RX FIFO is full, zero if free space left.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_sdi_rx_full(void) {
  return (int)((NEORV32_SDI->CTRL >> SDI_CTRL_RX_FULL) & 1U);
}

/**********************************************************************//**
 * Check for RX overflow. Must be executed before reading from RX FIFO.
 * @return Non-zero if RX overflow, zero if no RX overflow.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_sdi_rx_overflow(void) {
  return (int)((NEORV32_SDI->CTRL >> SDI_CTRL_RX_OVER) & 1U);
}

/**********************************************************************//**
 * Check if TX FIFO is empty.
 * @return Non-zero if TX FIFO is empty, zero if data available.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_sdi_tx_empty(void) {
  return (int)((NEORV32_SDI->CTRL >> SDI_CTRL_TX_EMPTY) & 1U);
}

/**********************************************************************//**
 * Check if TX FIFO is full.
 * @return Non-zero if TX FIFO is full, zero if free space left.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_sdi_tx_full(void) {
  return (int)((NEORV32_SDI->CTRL >> SDI_CTRL_TX_FULL) & 1U);
}

/**********************************************************************//**
 * Check for TX underflow. Must be executed before writing to TX FIFO.
 * @return Non-zero if TX underflow, zero if no TX underflow.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_sdi_tx_underflow(void) {
  return (int)((NEORV32_SDI->CTRL >> SDI_CTRL_TX_UNDER) & 1U);
}

/**********************************************************************//**
 * Get byte from RX FIFO.
 * @note Non-blocking function.
 * @return Received byte.
 **************************************************************************/
static inline uint8_t __attribute__((always_inline)) neorv32_sdi_get_nonblocking(void) {
  return (uint8_t)(NEORV32_SDI->DATA);
}

/**********************************************************************//**
 * Put byte to TX FIFO.
 * @note Non-blocking function.
 **************************************************************************/
static inline void __attribute__((always_inline)) neorv32_sdi_put_nonblocking(char data) {
  NEORV32_SDI->DATA = data;
}

#endif // NEORV32_SDI_H
