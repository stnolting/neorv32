## NEORV32 Processor/SoC Test Program

[![processor](https://img.shields.io/github/actions/workflow/status/stnolting/neorv32/processor.yml?branch=main&longCache=true&style=flat-square&label=processor%20Check&logo=Github%20Actions&logoColor=fff)](https://github.com/stnolting/neorv32/actions/workflows/processor.yml)

In contrast to the low-level riscv-arch-test test framework (ACT),
this test program is intended to check the _higher-level_ functions of the CPU core and the SoC:

* all CPU traps and (SoC) interrupts
* NEORV32 software runtime environment
* data/instruction memory layout
* basic function tests of the peripheral/IO devices
* basic software library features

> [!NOTE]
> This test program is meant to be run in simulation using the default testbench that enables all optional functions/modules/extensions.
