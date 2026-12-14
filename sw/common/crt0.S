// ================================================================================ //
// NEORV32 start-up code (crt0.S; for C/C++ runtime)                                //
// -------------------------------------------------------------------------------- //
// The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              //
// Copyright (c) NEORV32 contributors.                                              //
// Copyright (c) Stephan Nolting. All rights reserved.                              //
// Licensed under the BSD-3-Clause license, see LICENSE for details.                //
// SPDX-License-Identifier: BSD-3-Clause                                            //
// ================================================================================ //

.file "crt0.S"
.section .text.crt0,"ax",@progbits
.type _start,@function
.balign 4
.global _start
_start:
.global __crt0_entry
__crt0_entry:
.cfi_startproc
.cfi_undefined ra

// ************************************************************************************************
// Register setup.
// ************************************************************************************************
.option push
.option norelax
.option norvc                           // make sure setup code is uncompressed (if executing RVC on non-RVC core)
  csrr  x1, mhartid                     // get ID of this core

  la    x4, __crt0_stack_top            // first address after last RAM byte, stack pointer (sp) starts here
  andi  x2, x4, -16                     // align stack to 16-bytes according to the RISC-V ABI (#1021)
  la    x3, __global_pointer$           // global pointer "gp"

  li    x5, 0x00003800                  // mstatus.mpp = machine-mode, FS = initial
  csrw  mstatus, x5
  la    x6, __crt0_panic                // configure early-boot trap handler
  csrw  mtvec, x6
  csrw  mie, zero                       // disable all interrupt sources

  la    x7,  __crt0_copy_data_src_begin // .data start of copy-source (in .rodata)
  la    x8,  __crt0_copy_data_dst_begin // .data start of actual data region
  la    x9,  __crt0_copy_data_dst_end   // .data end of actual data region
  la    x10, __crt0_bss_start           // .bss start address
  la    x11, __crt0_bss_end             // .bss end address (not part of bss)
.option pop

  // initialize remaining registers
  addi  x12, zero, 0
  addi  x13, zero, 0
  addi  x14, zero, 0
  addi  x15, zero, 0
#ifndef __riscv_32e
  addi  x16, zero, 0
  addi  x17, zero, 0
  addi  x18, zero, 0
  addi  x19, zero, 0
  addi  x20, zero, 0
  addi  x21, zero, 0
  addi  x22, zero, 0
  addi  x23, zero, 0
  addi  x24, zero, 0
  addi  x25, zero, 0
  addi  x26, zero, 0
  addi  x27, zero, 0
  addi  x28, zero, 0
  addi  x29, zero, 0
  addi  x30, zero, 0
  addi  x31, zero, 0
#endif

// ************************************************************************************************
// FPU setup (F ISA extension only)
// ************************************************************************************************
#ifdef __riscv_flen
  fmv.w.x f0,  zero
  fmv.w.x f1,  zero
  fmv.w.x f2,  zero
  fmv.w.x f3,  zero
  fmv.w.x f4,  zero
  fmv.w.x f5,  zero
  fmv.w.x f6,  zero
  fmv.w.x f7,  zero
  fmv.w.x f8,  zero
  fmv.w.x f9,  zero
  fmv.w.x f10, zero
  fmv.w.x f11, zero
  fmv.w.x f12, zero
  fmv.w.x f13, zero
  fmv.w.x f14, zero
  fmv.w.x f15, zero
  fmv.w.x f16, zero
  fmv.w.x f17, zero
  fmv.w.x f18, zero
  fmv.w.x f19, zero
  fmv.w.x f20, zero
  fmv.w.x f21, zero
  fmv.w.x f22, zero
  fmv.w.x f23, zero
  fmv.w.x f24, zero
  fmv.w.x f25, zero
  fmv.w.x f26, zero
  fmv.w.x f27, zero
  fmv.w.x f28, zero
  fmv.w.x f29, zero
  fmv.w.x f30, zero
  fmv.w.x f31, zero
  csrw    fcsr, zero
  li      x5, 0x00003800 // mstatus.mpp = machine-mode, FS = initial
  csrw    mstatus, x5
#endif

// ************************************************************************************************
// SMP setup - wait for configuration if we are not core 0 (max two cores are supported).
// ************************************************************************************************
__crt0_smp_check:
  beqz  x1, __crt0_smp_primary // proceed with normal boot-up if we are core 0

  // setup machine software interrupt
__crt0_smp_setup:
  la    x15,     __crt0_smp_wakeup
  csrw  mtvec,   x15           // install interrupt handler
  csrwi mie,     1 << 3        // only enable software interrupt source
  csrsi mstatus, 1 << 3        // enable machine-level interrupts

  // wait for interrupt in sleep mode
__crt0_smp_sleep:
  wfi
  j __crt0_smp_sleep

  // machine software interrupt handler
.balign 4
__crt0_smp_wakeup:
  la    x15,   __crt0_panic    // panic if we encounter another trap
  csrw  mtvec, x15
  csrwi mie,   0               // disable all interrupt sources

  li    x14, 0xfff44000        // CLINT.MTIMECMP base address
  lw    x2,  8(x14)            // MTIMECMP[1].lo = stack top (sp)
  lw    x12, 12(x14)           // MTIMECMP[1].hi = entry point

  li    x14,  0xfff40000       // CLINT.MSWI base address
  sw    zero, 4(x14)           // clear MSWI[1]

  j     __crt0_main_entry      // start at entry point

__crt0_smp_primary:

// ************************************************************************************************
// Copy .data section from ROM to RAM.
// ************************************************************************************************
__crt0_data_copy:
  beq   x7, x8, __crt0_data_copy_end  // skip if src == dst
  bgeu  x8, x9, __crt0_data_copy_end  // skip if empty section

__crt0_data_copy_loop:
  lw    x15, 0(x7)
  sw    x15, 0(x8)                    // word-wise operations; section begins and ends on word boundary
  addi  x7, x7, 4
  addi  x8, x8, 4
  bltu  x8, x9, __crt0_data_copy_loop
__crt0_data_copy_end:

// ************************************************************************************************
// Clear .bss section.
// ************************************************************************************************
__crt0_bss_clear:
  bgeu  x10, x11, __crt0_bss_clear_end

__crt0_bss_clear_loop:
  sw    zero, 0(x10)
  addi  x10, x10, 4 // word-wise operations; section begins and ends on word boundary
  bltu  x10, x11, __crt0_bss_clear_loop
__crt0_bss_clear_end:

// ************************************************************************************************
// Call constructors (not supported for bootloader).
// [NOTE] Constructor/destructor calls may clobber caller-saved registers
// (t0-t6, a0-a7, ra). Loop counters use s0/s1 (callee-saved), which are
// preserved by the called functions according to the RISC-V calling convention.
// ************************************************************************************************
#ifndef MAKE_BOOTLOADER
__crt0_constructors_primary:
  la    x8, __init_array_start
  la    x9, __init_array_end

__crt0_constructors:
  bgeu  x8, x9, __crt0_constructors_end  // skip if empty

__crt0_constructors_loop:
  lw    x1, 0(x8)
  jalr  x1, 0(x1) // call constructor function; put return address in ra
  addi  x8, x8, 4
  bltu  x8, x9, __crt0_constructors_loop
__crt0_constructors_end:
#endif

// ************************************************************************************************
// Setup arguments and call main function.
// ************************************************************************************************
__crt0_main_primary:
  la    x12, main         // primary core's (core0) entry point (#1169)
__crt0_main_entry:
  fence                   // synchronize loads/stores
  fence.i                 // synchronize instruction fetch
  li    x10, 0            // x10 = a0 = argc = 0
  li    x11, 0            // x11 = a1 = argv = 0
  jalr  x1, x12           // call actual main function

.global __crt0_main_exit
__crt0_main_exit:         // main's "return" and "exit" will arrive here
  csrci mstatus, 1 << 3   // disable machine-level interrupts
  csrw  mie, zero         // disable all interrupt sources
  la    x11, __crt0_panic // re-install default crt0 trap handler
  csrw  mtvec, x11
  csrw  mscratch, x10     // backup main's return code to mscratch (for debugger or destructors)

// ************************************************************************************************
// Call destructors (not supported for bootloader).
// [NOTE] Constructor/destructor calls may clobber caller-saved registers
// (t0-t6, a0-a7, ra). Loop counters use s0/s1 (callee-saved), which are
// preserved by the called functions according to the RISC-V calling convention.
// ************************************************************************************************
#ifndef MAKE_BOOTLOADER
__crt0_destructors_primary:
  csrr  x8, mhartid
  bnez  x8, __crt0_destructors_end // execute destructors only on core 0

  la    x8, __fini_array_end       // execute destructors in REVERSE order
  la    x9, __fini_array_start

__crt0_destructors_loop:
  beq   x8, x9, __crt0_destructors_end
  addi  x8, x8, -4
  lw    x5, 0(x8)
  jalr  x1, 0(x5)                  // call destructor function; put return address in ra
  j     __crt0_destructors_loop

__crt0_destructors_end:
#endif

// ************************************************************************************************
// Halt CPU. Bootloader should never return; if it does -> panic.
// ************************************************************************************************
#ifndef MAKE_BOOTLOADER
__crt0_halting:
  csrr x8, mhartid
  bnez x8, __crt0_halt

.global __crt0_halt_primary
__crt0_halt_primary:
  ebreak // main returned; try to transfer control to external debugger; otherwise -> panic

.global __crt0_halt
__crt0_halt: // same code as trap handler but with different label/address to track origin
  wfi
  j __crt0_halt
#endif

// ************************************************************************************************
// CRT0 trap handler. Panic: halt and catch fire.
// ************************************************************************************************
.balign 4     // trap handler has to be 32-bit aligned
.option norvc // no compressed instruction to make this valid code on any platform configuration
.global __crt0_panic
__crt0_panic:
  wfi
  j __crt0_panic

.cfi_endproc
.end
