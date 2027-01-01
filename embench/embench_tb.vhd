-- ================================================================================ --
-- NEORV32 - Embench-IoT Testbench                                                  --
-- -------------------------------------------------------------------------------- --
-- The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              --
-- Copyright (c) NEORV32 contributors.                                              --
-- Licensed under the BSD-3-Clause license, see LICENSE for details.                --
-- SPDX-License-Identifier: BSD-3-Clause                                            --
-- ================================================================================ --

library ieee;
use ieee.std_logic_1164.all;

library neorv32;
use neorv32.neorv32_package.all;

entity embench_tb is
end entity;

architecture embench_tb_rtl of embench_tb is

  signal clk, rstn : std_ulogic := '0';
  signal gpio      : std_ulogic_vector(31 downto 0);

begin

  clk  <= not clk after 5 ns;
  rstn <= '1' after 100 ns;

  neorv32_top_inst: neorv32_top
  generic map (
    CLOCK_FREQUENCY  => 100_000_000,
    BOOT_MODE_SELECT => 2, -- boot from pre-initialized IMEM
    RISCV_ISA_C      => true,
    RISCV_ISA_M      => true,
    IMEM_EN          => true,
    IMEM_SIZE        => 256*1024,
    DMEM_EN          => true,
    DMEM_SIZE        => 64*1024,
    IO_GPIO_NUM      => 2,
    IO_UART0_EN      => true
  )
  port map (
    clk_i  => clk,
    rstn_i => rstn,
    gpio_o => gpio
  );

  -- wait for the program to report its result --
  check: process
  begin
    wait until rstn = '1';
    wait until gpio(1 downto 0) /= "00" for 1500 ms;
    assert gpio(1 downto 0) /= "00" report "TEST TIMEOUT!" severity failure;
    assert gpio(1 downto 0) = "01" report "TEST FAIL!" severity failure;
    report "TEST PASS! Cycles: " & integer'image(now / 10 ns);
    std.env.finish;
  end process;

end architecture;
