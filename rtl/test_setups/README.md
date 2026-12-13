## Test Setups

This folder contains exemplary test setups that are intended for project beginners
to setup a minimal NEORV32 SoC. These setups are also used for illustration in the
[NEORV32 User Guide](https://stnolting.github.io/neorv32/ug/).

> [!NOTE]
> These setups provides a minimal configuration to keep things at a simple level at first.
> Additional CPU ISA extensions, performance options and optional peripheral modules can be
> enabled by the according configuration generics.

#### Clocking and Reset

All test setups require an external clock (`clk_i` signal) and an external low-active reset (`rstn_i` signal).

#### Configuration

Each setup provides three elementary generics that should be adapted to fit your FPGA/board.

* The clock speed in Hz **has to be specified** via the `CLOCK_SPEED` generic to fit your clock source.
* The processor-internal instruction memory (IMEM) size _can be modified_ via the `IMEM_SIZE` generic.
* The processor-internal data memory (DMEM) size _can be modified_ via the `DMEM_SIZE` generic.

> [!WARNING]
> Modifying the memory sizes might require adaption of the [application makefile](https://stnolting.github.io/neorv32/#_application_makefile).

By default, all example setups use a simple `rv32imc_Zicsr_Zicntr_Zifencei` CPU configuration
and internal memories (IMEM & DMEM) to make most example programs run. Note that only the required
configuration generics are included while the remaining ones use the default configuration (=disabled).

### > [`neorv32_test_setup_approm.vhd`](neorv32_test_setup_approm.vhd)

The setup uses the ["direct boot"](https://stnolting.github.io/neorv32/#_direct_boot)
configuration, so software applications are "installed" directly into the
processor-internal IMEM (via the bitstream) during synthesis.

> [!TIP]
> See User Guide section [Installing an Executable Directly Into Memory](https://stnolting.github.io/neorv32/ug/#_installing_an_executable_directly_into_memory).

### > [`neorv32_test_setup_bootloader.vhd`](neorv32_test_setup_bootloader.vhd)

The setup uses the ["indirect boot"](https://stnolting.github.io/neorv32/#_indirect_boot)
configuration, so software applications can be uploaded and run at any timer via the bootloader
and a serial terminal.

> [!TIP]
> See User Guide section [Uploading and Starting of a Binary Executable Image via UART](https://stnolting.github.io/neorv32/ug/#_uploading_and_starting_of_a_binary_executable_image_via_uart).

### > [`neorv32_test_setup_on_chip_debugger.vhd`](neorv32_test_setup_on_chip_debugger.vhd)

The setup uses the ["indirect boot"](https://stnolting.github.io/neorv32/#_indirect_boot)
configuration, so software applications can be uploaded and run at any timer via the bootloader
and a serial terminal and also via the on-chip debugger.

> [!TIP]
> See User Guide section [Debugging using the On-Chip Debugger](https://stnolting.github.io/neorv32/ug/#_debugging_using_the_on_chip_debugger).
