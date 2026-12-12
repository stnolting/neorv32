// ================================================================================ //
// The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              //
// Copyright (c) NEORV32 contributors.                                              //
// Copyright (c) Stephan Nolting. All rights reserved.                              //
// Licensed under the BSD-3-Clause license, see LICENSE for details.                //
// SPDX-License-Identifier: BSD-3-Clause                                            //
// ================================================================================ //

/**
 * @file neorv32_neoled.h
 * @brief Smart LED Interface (NEOLED) HW driver header file.
 */

#ifndef NEORV32_NEOLED_H
#define NEORV32_NEOLED_H

#include <neorv32.h>
#include <stdint.h>

/**********************************************************************//**
 * @name IO Device: Smart LED Hardware Interface (NEOLED)
 **************************************************************************/
/**@{*/
/** NEOLED module prototype */
typedef volatile struct __attribute__((packed,aligned(4))) {
  uint32_t CTRL;   /**< control register (#NEORV32_NEOLED_CTRL_enum) */
  uint32_t DATA24; /**< send 24-bit LED data */
  uint32_t DATA32; /**< send 32-bit LED data */
  uint32_t STROBE; /**< send STROBE command */
} neorv32_neoled_t;

/** NEOLED module hardware handle (#neorv32_neoled_t) */
#define NEORV32_NEOLED ((neorv32_neoled_t*) (NEORV32_NEOLED_BASE))

/** NEOLED control register bits */
enum NEORV32_NEOLED_CTRL_enum {
  NEOLED_CTRL_EN      =  0, /**< NEOLED control register(0) (r/w): global enable */
  NEOLED_CTRL_IRQ_SEL =  1, /**< NEOLED control register(1) (r/w): interrupt trigger select (#NEORV32_NEOLED_IRQ_SEL_enum) */

  NEOLED_CTRL_PRSC0   =  4, /**< NEOLED control register(4)  (r/w): Clock prescaler select bit, 0 */
  NEOLED_CTRL_PRSC2   =  6, /**< NEOLED control register(6)  (r/w): Clock prescaler select bit, 2 */
  NEOLED_CTRL_T_TOT0  =  7, /**< NEOLED control register(7)  (r/w): pulse-clock ticks per total period, bit 0 */
  NEOLED_CTRL_T_TOT4  = 11, /**< NEOLED control register(11) (r/w): pulse-clock ticks per total period, bit 4 */
  NEOLED_CTRL_T_0H0   = 12, /**< NEOLED control register(12) (r/w): pulse-clock ticks per ZERO high-time, bit 0 */
  NEOLED_CTRL_T_0H4   = 16, /**< NEOLED control register(16) (r/w): pulse-clock ticks per ZERO high-time, bit 4 */
  NEOLED_CTRL_T_1H0   = 17, /**< NEOLED control register(17) (r/w): pulse-clock ticks per ONE high-time, bit 0 */
  NEOLED_CTRL_T_1H4   = 21, /**< NEOLED control register(21) (r/w): pulse-clock ticks per ONE high-time, bit 4 */

  NEOLED_CTRL_EMPTY   = 24, /**< NEOLED control register(24) (r/-): FIFO is empty */
  NEOLED_CTRL_HALF    = 25, /**< NEOLED control register(25) (r/-): FIFO is at least half-full */
  NEOLED_CTRL_FULL    = 26, /**< NEOLED control register(26) (r/-): FIFO is full */
  NEOLED_CTRL_BUSY    = 27, /**< NEOLED control register(27) (r/-): serial engine busy or FIFO not empty */
  NEOLED_CTRL_FIFO0   = 28, /**< NEOLED control register(28) (r/-): log2(FIFO size), bit 0 */
  NEOLED_CTRL_FIFO3   = 31  /**< NEOLED control register(31) (r/-): log2(FIFO size), bit 3 */
};

/** interrupt select */
enum NEORV32_NEOLED_IRQ_SEL_enum {
  NEOLED_IRQ_EMPTY = 0, /**< 0: interrupt if FIFO is empty */
  NEOLED_IRQ_NHALF = 1  /**< 1: interrupt if FIFO is less than half full */
};
/**@}*/

/**********************************************************************//**
 * @name Prototypes
 **************************************************************************/
/**@{*/
int  neorv32_neoled_available(void);
void neorv32_neoled_setup(uint32_t prsc, uint32_t t_total, uint32_t t_high_zero, uint32_t t_high_one, int irq_sel);
void neorv32_neoled_setup_ws2812(int irq_sel);
int  neorv32_neoled_fifo_depth(void);
void neorv32_neoled_strobe(void);
void neorv32_neoled_send24(uint32_t data);
void neorv32_neoled_send32(uint32_t data);
/**@}*/

/**********************************************************************//**
 * Send strobe command ("RESET").
 * @note Non-blocking function.
 **************************************************************************/
static inline void __attribute__((always_inline)) neorv32_neoled_strobe_nonblocking(void) {
  NEORV32_NEOLED->STROBE = 0; // just write any data
}

/**********************************************************************//**
 * Send single RGBW data word to NEOLED module.
 * @note Non-blocking function.
 * @param[in] 32-bit RGBW data
 **************************************************************************/
static inline void __attribute__((always_inline)) neorv32_neoled_send24_nonblocking(uint32_t data) {
  NEORV32_NEOLED->DATA24 = data;
}

/**********************************************************************//**
 * Send single RGB data word to NEOLED module.
 * @note Non-blocking function.
 * @param[in] LSB-aligned 24-bit RGBW data (LSB-aligned).
 **************************************************************************/
static inline void __attribute__((always_inline)) neorv32_neoled_send32_nonblocking(uint32_t data) {
  NEORV32_NEOLED->DATA32 = data;
}

/**********************************************************************//**
 * Check if FIFO is empty.
 * @return Non-zero if FIFO is empty, zero if FIFO is not empty.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_neoled_empty(void) {
  return (int)((NEORV32_NEOLED->CTRL >> NEOLED_CTRL_EMPTY) & 1U);
}

/**********************************************************************//**
 * Check if FIFO is at least half full.
 * @return Non-zero if FIFO is at least half full, zero if FIFO is not.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_neoled_half(void) {
  return (int)((NEORV32_NEOLED->CTRL >> NEOLED_CTRL_HALF) & 1U);
}

/**********************************************************************//**
 * Check if FIFO is full.
 * @return Non-zero if FIFO is full, zero if FIFO is not full.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_neoled_full(void) {
  return (int)((NEORV32_NEOLED->CTRL >> NEOLED_CTRL_FULL) & 1U);
}

/**********************************************************************//**
 * Check if serial engine is busy.
 * @return Non-zero if busy, zero if not busy.
 **************************************************************************/
static inline int __attribute__((always_inline)) neorv32_neoled_busy(void) {
  return (int)((NEORV32_NEOLED->CTRL >> NEOLED_CTRL_BUSY) & 1U);
}

#endif // NEORV32_NEOLED_H
