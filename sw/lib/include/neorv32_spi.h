// ================================================================================ //
// The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              //
// Copyright (c) NEORV32 contributors.                                              //
// Copyright (c) Stephan Nolting. All rights reserved.                              //
// Licensed under the BSD-3-Clause license, see LICENSE for details.                //
// SPDX-License-Identifier: BSD-3-Clause                                            //
// ================================================================================ //

/**
 * @file neorv32_spi.h
 * @brief Serial peripheral interface controller (SPI) HW driver header file.
 */

#ifndef NEORV32_SPI_H
#define NEORV32_SPI_H

#include <neorv32.h>
#include <stdint.h>

/**********************************************************************//**
 * @name IO Device: Serial Peripheral Interface Controller (SPI)
 **************************************************************************/
/**@{*/
/** SPI module prototype */
typedef volatile struct __attribute__((packed,aligned(4))) {
  uint32_t CTRL;  /**< control register (#NEORV32_SPI_CTRL_enum) */
  uint32_t DCMD;  /**< data/command register */
} neorv32_spi_t;

/** SPI module hardware handle (#neorv32_spi_t) */
#define NEORV32_SPI ((neorv32_spi_t*) (NEORV32_SPI_BASE))

/** SPI control register bits */
enum NEORV32_SPI_CTRL_enum {
  SPI_CTRL_EN       =  0, /**< SPI control register(0)  (r/w): SPI unit enable */
  SPI_CTRL_CPHA     =  1, /**< SPI control register(1)  (r/w): Clock phase */
  SPI_CTRL_CPOL     =  2, /**< SPI control register(2)  (r/w): Clock polarity */
  SPI_CTRL_PRSC0    =  3, /**< SPI control register(3)  (r/w): Clock prescaler select bit 0, LSB */
  SPI_CTRL_PRSC1    =  4, /**< SPI control register(4)  (r/w): Clock prescaler select bit 1 */
  SPI_CTRL_PRSC2    =  5, /**< SPI control register(5)  (r/w): Clock prescaler select bit 2, MSB */
  SPI_CTRL_CDIV0    =  6, /**< SPI control register(6)  (r/w): Clock divider bit 0, LSB */
  SPI_CTRL_CDIV1    =  7, /**< SPI control register(7)  (r/w): Clock divider bit 1 */
  SPI_CTRL_CDIV2    =  8, /**< SPI control register(8)  (r/w): Clock divider bit 2 */
  SPI_CTRL_CDIV3    =  9, /**< SPI control register(9)  (r/w): Clock divider bit 3, MSB */

  SPI_CTRL_RX_AVAIL = 16, /**< SPI control register(16) (r/-): RX FIFO data available (RX FIFO not empty) */
  SPI_CTRL_TX_EMPTY = 17, /**< SPI control register(17) (r/-): TX FIFO empty */
  SPI_CTRL_TX_FULL  = 18, /**< SPI control register(18) (r/-): TX FIFO full */
  SPI_CTRL_TX_BUSY  = 19, /**< SPI control register(19) (r/-): Serial engine busy or TX FIFO not empty */

  SPI_CTRL_CS_EN    = 24, /**< SPI control register(24) (r/-): Active chip-select */
  SPI_CTRL_CS_SEL0  = 25, /**< SPI control register(25) (r/-): Active chip-select line bit 0, LSB */
  SPI_CTRL_CS_SEL1  = 26, /**< SPI control register(26) (r/-): Active chip-select line bit 1 */
  SPI_CTRL_CS_SEL2  = 27, /**< SPI control register(27) (r/-): Active chip-select line bit 2, MSB */
  SPI_CTRL_FIFO0    = 28, /**< SPI control register(28) (r/-): log2(FIFO size) bit 0, LSB */
  SPI_CTRL_FIFO1    = 29, /**< SPI control register(29) (r/-): log2(FIFO size) bit 1 */
  SPI_CTRL_FIFO2    = 30, /**< SPI control register(30) (r/-): log2(FIFO size) bit 2 */
  SPI_CTRL_FIFO3    = 31  /**< SPI control register(31) (r/-): log2(FIFO size) bit 3, MSB */
};

/** SPI DCMD command masks */
#define SPI_DCMD_CS_DIS ((uint32_t)(0b00U << 8))
#define SPI_DCMD_CS_EN  ((uint32_t)(0b01U << 8))
#define SPI_DCMD_TX     ((uint32_t)(0b10U << 8))
#define SPI_DCMD_RTX    ((uint32_t)(0b11U << 8))
/**@}*/

/**********************************************************************//**
 * @name Prototypes
 **************************************************************************/
/**@{*/
int      neorv32_spi_available(void);
void     neorv32_spi_setup(int prsc, int cdiv, int clk_phase, int clk_polarity);
uint32_t neorv32_spi_get_clock_speed(void);
int      neorv32_spi_get_fifo_depth(void);
void     neorv32_spi_cs_en(int cs);
void     neorv32_spi_cs_dis(void);
uint8_t  neorv32_spi_transfer(uint8_t data);
void     neorv32_spi_send(uint8_t data);
int      neorv32_spi_rx_avail(void);
int      neorv32_spi_tx_empty(void);
int      neorv32_spi_tx_full(void);
int      neorv32_spi_busy(void);
/**@}*/

/**********************************************************************//**
 * Activate single chip select signal.
 * @note Non-blocking function.
 * @param cs Chip select line to activate (0..7).
 **************************************************************************/
static inline void __attribute__((always_inline)) neorv32_spi_cs_en_nonblocking(int cs) {
  NEORV32_SPI->DCMD = SPI_DCMD_CS_EN | (uint32_t)(cs & 7U);
}

/**********************************************************************//**
 * Deactivate currently active chip select signal.
 * @note Non-blocking function.
 **************************************************************************/
static inline void __attribute__((always_inline)) neorv32_spi_cs_dis_nonblocking(void) {
  NEORV32_SPI->DCMD = SPI_DCMD_CS_DIS;
}

/**********************************************************************//**
 * Put byte for TX-only transmission into TX FIFO.
 * @note Non-blocking function.
 * @param[in] data Data byte to send.
 **************************************************************************/
static inline void __attribute__((always_inline)) neorv32_spi_put_tx_nonblocking(uint8_t data) {
  NEORV32_SPI->DCMD = SPI_DCMD_TX | (uint32_t)data;
}

/**********************************************************************//**
 * Put byte for TX/RX transmission into TX FIFO.
 * @note Non-blocking function.
 * @param[in] data Data byte to send.
 **************************************************************************/
static inline void __attribute__((always_inline)) neorv32_spi_put_rtx_nonblocking(uint8_t data) {
  NEORV32_SPI->DCMD = SPI_DCMD_RTX | (uint32_t)data;
}

/**********************************************************************//**
 * Get byte from RX FIFO.
 * @note Non-blocking function.
 **************************************************************************/
static inline uint8_t __attribute__((always_inline)) neorv32_spi_get_rx_nonblocking(void) {
  return (uint8_t)(NEORV32_SPI->DCMD);
}

#endif // NEORV32_SPI_H
