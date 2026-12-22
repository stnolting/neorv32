// ================================================================================ //
// The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              //
// Copyright (c) NEORV32 contributors.                                              //
// Copyright (c) 2Stephan Nolting. All rights reserved.                             //
// Licensed under the BSD-3-Clause license, see LICENSE for details.                //
// SPDX-License-Identifier: BSD-3-Clause                                            //
// ================================================================================ //

/**
 * @file neorv32_tracebuf.c
 * @brief Execution trace buffer (TRACEBUF) HW driver source file.
 */

#include <neorv32.h>

/**********************************************************************//**
 * Check if TRACEBUF module was synthesized.
 * @return 0 if TRACER was not synthesized, non-zero if TRACER is available.
 **************************************************************************/
int neorv32_tracebuf_available(void) {

  return (int)((NEORV32_SYSINFO->SOC >> SYSINFO_SOC_IO_TRACEBUF) & 1U);
}

/**********************************************************************//**
 * Reset, enable and configure trace buffer.
 * @param[in] hsel Hart ID of the CPU that is traced (0/1).
 * @param[in] stop_addr Stop tracing at this address. Use -1 to disable auto-stopping.
 **************************************************************************/
void neorv32_tracebuf_enable(int hsel, uint32_t stop_addr) {

  NEORV32_TRACEBUF->CTRL = 0; // reset

  NEORV32_TRACEBUF->STOP_ADDR = stop_addr;

  uint32_t tmp = 0;
  tmp |= (uint32_t)(1U           << TRACEBUF_CTRL_EN);
  tmp |= (uint32_t)((hsel & 1U)) << TRACEBUF_CTRL_HSEL;
  NEORV32_TRACEBUF->CTRL = tmp;
}

/**********************************************************************//**
 * Reset and disable trace buffer.
 **************************************************************************/
void neorv32_tracebuf_disable(void) {

  NEORV32_TRACEBUF->CTRL = 0;
}

/**********************************************************************//**
 * Get trace buffer depth.
 * @return Trace buffer depth (number of entries)
 **************************************************************************/
int neorv32_tracebuf_buffer_depth(void) {

  uint32_t tmp = (NEORV32_TRACEBUF->CTRL >> TRACEBUF_CTRL_TBM0) & 0x0fU;
  return (int)(1U << tmp);
}

/**********************************************************************//**
 * Check if trace buffer is running.
 * @return Non-zero if tracing in progress, zero if tracing is stopped/halted.
 **************************************************************************/
int neorv32_tracebuf_run(void) {

  return (int)((NEORV32_TRACEBUF->CTRL >> TRACEBUF_CTRL_RUN) & 1U);
}

/**********************************************************************//**
 * Acknowledge/clear pending trace buffer interrupt.
 **************************************************************************/
void neorv32_tracebuf_irq_ack(void) {

  NEORV32_TRACEBUF->CTRL |= (uint32_t)(1U << TRACEBUF_CTRL_IRQ_CLR);
}

/**********************************************************************//**
 * Check if trace buffer data is available.
 * @return Non-zero if trace data available, zero if no trace data available.
 **************************************************************************/
int neorv32_tracebuf_data_avail(void) {

  return (int)((NEORV32_TRACEBUF->CTRL >> TRACEBUF_CTRL_AVAIL) & 1U);
}

/**********************************************************************//**
 * Get trace data: delta-source.
 * @important Check if data is available before with #neorv32_tracer_data_avail().
 * @return 32-bit delta-source address + first-packet flag (in LSB).
 **************************************************************************/
uint32_t neorv32_tracebuf_data_get_src(void) {

  return NEORV32_TRACEBUF->DELTA_SRC;
}

/**********************************************************************//**
 * Get trace data: delta-destination.
 * @important Use AFTER #neorv32_tracer_data_get_src().
 * @return 32-bit delta-destination address + trap-entry flag (in LSB).
 **************************************************************************/
uint32_t neorv32_tracebuf_data_get_dst(void) {

  return NEORV32_TRACEBUF->DELTA_DST;
}

/**********************************************************************//**
 * Print trace log via UART0.
 **************************************************************************/
void neorv32_tracebuf_print_log(void) {

  uint32_t delta_src, delta_dst;
  int i = 0;

  if (neorv32_uart0_available() == 0) {
    return; // cannot print anything
  }

  neorv32_uart0_printf("\n[TRACEBUF] trace log:\n");
  while (1) {
    // terminate if no (more) trace data is available
    if (neorv32_tracebuf_data_avail() == 0) {
      neorv32_uart0_printf("[TRACEBUF] no (more) trace data available\n\n");
      return;
    }

    // read trace buffer entry
    delta_src = neorv32_tracebuf_data_get_src();
    delta_dst = neorv32_tracebuf_data_get_dst();
    // print branch source and destination (same format as the GDB output)
    neorv32_uart0_printf(" [%d] SRC: 0x%x -> DST: 0x%x", i, delta_src & 0xFFFFFFFEU, delta_dst & 0xFFFFFFFEU);
    i++;
    // first trace packet?
    if (delta_src & 1U) {
      neorv32_uart0_printf(" <TRACE_START>");
    }
    // branch due to exception?
    if (delta_dst & 1U) {
      neorv32_uart0_printf(" <TRAP_ENTRY>");
    }
    neorv32_uart0_printf("\n");
  }
}
