// ================================================================================ //
// The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              //
// Copyright (c) NEORV32 contributors.                                              //
// Copyright (c) Stephan Nolting. All rights reserved.                              //
// Licensed under the BSD-3-Clause license, see LICENSE for details.                //
// SPDX-License-Identifier: BSD-3-Clause                                            //
// ================================================================================ //

/**
 * @file neorv32_neoled.c
 * @brief Smart LED Interface (NEOLED) HW driver source file.
 */

#include <neorv32.h>

/**********************************************************************//**
 * Check if NEOLED unit was synthesized.
 * @return 0 if NEOLED was not synthesized, non-zero if NEOLED is available.
 **************************************************************************/
int neorv32_neoled_available(void) {

  return (int)((NEORV32_SYSINFO->SOC >> SYSINFO_SOC_IO_NEOLED) & 1U);
}

/**********************************************************************//**
 * Enable and configure NEOLED controller.
 *
 * This function performs a "raw" configuration (just configuring the according control register bit).
 * @param[in] prsc Clock prescaler select (0..7). See #NEORV32_CLOCK_PRSC_enum.
 * @param[in] t_total Number of pre-scaled clock ticks for total bit period (0..31).
 * @param[in] t_high_zero Number of pre-scaled clock ticks to generate high-time for sending a '0' (0..31).
 * @param[in] t_high_one Number of pre-scaled clock ticks to generate high-time for sending a '1' (0..31).
 * @param[in] irq_sel Interrupt trigger select (#NEORV32_NEOLED_IRQ_SEL_enum).
 **************************************************************************/
void neorv32_neoled_setup(uint32_t prsc, uint32_t t_total, uint32_t t_high_zero, uint32_t t_high_one, int irq_sel) {

  NEORV32_NEOLED->CTRL = 0; // reset

  uint32_t tmp = 0;
  tmp |= (uint32_t)((1U          & 0x01U) << NEOLED_CTRL_EN);      // module enable
  tmp |= (uint32_t)((irq_sel     & 0x01U) << NEOLED_CTRL_IRQ_SEL); // interrupt trigger select
  tmp |= (uint32_t)((prsc        & 0x07U) << NEOLED_CTRL_PRSC0);   // clock prescaler
  tmp |= (uint32_t)((t_total     & 0x1fU) << NEOLED_CTRL_T_TOT0);  // serial data output: total period length for one bit
  tmp |= (uint32_t)((t_high_zero & 0x1fU) << NEOLED_CTRL_T_0H0);   // serial data output: high-time for sending a '0'
  tmp |= (uint32_t)((t_high_one  & 0x1fU) << NEOLED_CTRL_T_1H0);   // serial data output: high-time for sending a '1'
  NEORV32_NEOLED->CTRL = tmp;
}

/**********************************************************************//**
 * Configure NEOLED controller for using WS2812 LEDs (NeoPixel-compatible). This function computes
 * all the required timings and finally calls #neorv32_neoled_setup.
 *
 * @note WS2812 timing: T_period = 1.2us, T_high_zero = 0.4us, T_high_one = 0.8us. Change the constants if required.
 * @note This function uses the SYSINFO_CLK value (from the SYSINFO HW module) to do the timing computations.
 * @param[in] irq_sel Interrupt trigger select (#NEORV32_NEOLED_IRQ_SEL_enum).
 **************************************************************************/
void neorv32_neoled_setup_ws2812(int irq_sel) {

  // WS2812 timing
  const uint32_t T_TOTAL_C  = 1200; // ns
  const uint32_t T_H_ZERO_C =  400; // ns
  const uint32_t T_H_ONE_C  =  800; // ns

  // processor clock pre-scalers
  const uint32_t CLK_PRSC_FACTOR_LUT[8] = {2, 4, 8, 64, 128, 1024, 2048, 4096};

  // get base clock period in multiples of 0.5ns
  uint32_t t_clock_x500ps = (2 * 1000 * 1000 * 1000) / neorv32_sysinfo_clockspeed();

  // compute LED interface timing parameters
  uint32_t t_base       = 0;
  uint32_t t_total      = 0;
  uint32_t t_high_zero  = 0;
  uint32_t t_high_one   = 0;
  uint32_t clk_prsc_sel = CLK_PRSC_2; // initial prsc = CLK/2

  while (clk_prsc_sel < 7) {
    t_base = t_clock_x500ps * CLK_PRSC_FACTOR_LUT[clk_prsc_sel & 7U];

    // compute bit period and high-times for sending a 0 or 1
    t_total     = (2*T_TOTAL_C)  / t_base;
    t_high_zero = (2*T_H_ZERO_C) / t_base;
    t_high_one  = (2*T_H_ONE_C)  / t_base;

    if ((t_base == 0) || (t_total >= 32) || (t_high_zero == 0) || (t_high_one == 0)) { // out of range or invalid resolution
      clk_prsc_sel++; // try next-higher clock prescaler
    }
    else {
      break;
    }
  }

  // set raw configuration
  neorv32_neoled_setup(clk_prsc_sel, t_total, t_high_zero, t_high_one, irq_sel);
}

/**********************************************************************//**
 * Get NEOLED FIFO depth.
 * @return Number of entries in NEOLED TX buffer.
 **************************************************************************/
int neorv32_neoled_fifo_depth(void) {

  uint32_t tmp = (NEORV32_NEOLED->CTRL >> NEOLED_CTRL_FIFO0) & 0xfU;
  return (int)(1U << tmp);
}

/**********************************************************************//**
 * Send strobe command ("RESET").
 **************************************************************************/
void neorv32_neoled_strobe(void) {

  while (neorv32_neoled_full()); // wait for FIFO full flag to clear
  neorv32_neoled_strobe_nonblocking();
}

/**********************************************************************//**
 * Send single RGB data word to NEOLED module.
 * @param[in] LSB-aligned 24-bit RGBW data
 **************************************************************************/
void neorv32_neoled_send24(uint32_t data) {

  while (neorv32_neoled_full()); // wait for FIFO full flag to clear
  neorv32_neoled_send24_nonblocking(data);
}


/**********************************************************************//**
 * Send single RGBW data word to NEOLED module.
 * @param[in] 32-bit RGBW data
 **************************************************************************/
void neorv32_neoled_send32(uint32_t data) {

  while (neorv32_neoled_full()); // wait for FIFO full flag to clear
  neorv32_neoled_send32_nonblocking(data);
}
