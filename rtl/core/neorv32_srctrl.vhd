-- ================================================================================ --
-- NEORV32 SoC - Static RAM controller (srctrl)                                     --
-- -------------------------------------------------------------------------------- --
-- Delays for read/write can be specified for two bus inputs                        --
-- Counter can be disabled to remove any delays                                     --
-- -------------------------------------------------------------------------------- --
-- The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              --
-- Copyright (c) NEORV32 contributors.                                              --
-- Copyright (c) Stephan Nolting. All rights reserved.                              --
-- Licensed under the BSD-3-Clause license, see LICENSE for details.                --
-- SPDX-License-Identifier: BSD-3-Clause                                            --
-- ================================================================================ --

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library neorv32;
use neorv32.neorv32_package.all;

entity neorv32_srctrl is
  generic (
    ADDR_MASK : natural := 0;
    CNT_WIDTH : natural := 4
  );
  port (
    clk_i     : in  std_ulogic; -- global clock line
    rstn_i    : in  std_ulogic; -- async reset, low-active
    bus1_req_i: in  bus_req_t;  -- bus 1 request
    bus1_rsp_o: out bus_rsp_t;  -- bus 1 response
    bus2_req_i: in  bus_req_t;  -- bus 2 request
    bus2_rsp_o: out bus_rsp_t;  -- bus 2 response
    addr_sr   : out std_ulogic_vector(31 downto 0);
    data_sr   : inout std_logic_vector(31 downto 0);
    we_sr     : out std_ulogic;
    cs1_sr    : out std_ulogic_vector(3 downto 0);
    cs2_sr    : out std_ulogic_vector(3 downto 0);
    set_req_i : in  bus_req_t;  -- settings bus request
    set_rsp_o : out bus_rsp_t   -- settings bus response
  );
end neorv32_srctrl;

architecture neorv32_srctrl_rtl of neorv32_srctrl is

  -- setup signals --
  signal rd       : std_ulogic;
  signal data_set : std_ulogic_vector(31 downto 0);

  -- local signals --
  type state_type is (idle, cycle, final);
  signal state    : state_type;
  signal side_sel : std_ulogic;
  signal wren     : std_ulogic;
  signal rden     : std_ulogic;
  signal not_we_1 : std_ulogic;
  signal not_cs_1 : std_ulogic;
  signal not_we_2 : std_ulogic;
  signal not_cs_2 : std_ulogic;
  signal cs       : std_ulogic_vector(3 downto 0);

  -- counter logic --
  signal delay_rd1: unsigned(CNT_WIDTH-1 downto 0);
  signal delay_wr1: unsigned(CNT_WIDTH-1 downto 0);
  signal delay_rd2: unsigned(CNT_WIDTH-1 downto 0);
  signal delay_wr2: unsigned(CNT_WIDTH-1 downto 0);
  signal counter  : unsigned(CNT_WIDTH-1 downto 0);
  signal cnt_fin  : std_ulogic;
  signal is_cnt   : std_ulogic;
  signal fin_set  : std_ulogic;

  -- counter status --
  signal cnt1_en  : std_ulogic;
  signal cnt2_en  : std_ulogic;

begin
  -- Setup Interface ------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  setup_interface: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      cnt1_en   <= '1';
      not_we_1  <= '0';
      not_cs_1  <= '0';
      cnt2_en   <= '1';
      not_we_2  <= '0';
      not_cs_2  <= '0';
      rd        <= '0';
      data_set  <= (others => '0');
      delay_wr1(0)  <= '1';
      delay_wr1(CNT_WIDTH-1 downto 1) <= (others => '0');
      delay_rd1(0)  <= '1';
      delay_rd1(CNT_WIDTH-1 downto 1) <= (others => '0');
      delay_wr2(0)  <= '1';
      delay_wr2(CNT_WIDTH-1 downto 1) <= (others => '0');
      delay_rd2(0)  <= '1';
      delay_rd2(CNT_WIDTH-1 downto 1) <= (others => '0');
    elsif rising_edge(clk_i) then
      rd  <= set_req_i.stb;
      -- input
      if (set_req_i.stb = '1' and set_req_i.rw = '1') then
        case(set_req_i.addr(4 downto 2)) is
          when "000" =>
            cnt1_en   <= set_req_i.data(0);
            not_cs_1  <= set_req_i.data(1);
            not_we_2  <= set_req_i.data(2);
          when "001" =>
            if (or_reduce_f(set_req_i.data) /= '0') then
              delay_wr1 <= unsigned(set_req_i.data(CNT_WIDTH-1 downto 0));
            end if;
          when "010" =>
            if (or_reduce_f(set_req_i.data) /= '0') then
              delay_rd1 <= unsigned(set_req_i.data(CNT_WIDTH-1 downto 0));
            end if;
          when "011" =>
            cnt2_en   <= set_req_i.data(0);
            not_cs_2  <= set_req_i.data(1);
            not_we_2  <= set_req_i.data(2);
          when "100" =>
            if (or_reduce_f(set_req_i.data) /= '0') then
              delay_wr2 <= unsigned(set_req_i.data(CNT_WIDTH-1 downto 0));
            end if;
          when "101" =>
            if (or_reduce_f(set_req_i.data) /= '0') then
              delay_rd2 <= unsigned(set_req_i.data(CNT_WIDTH-1 downto 0));
            end if;
          when others =>
        end case;
      end if;
      -- output
      case(set_req_i.addr(4 downto 2)) is
        when "000" =>
          data_set(0) <= cnt1_en;
          data_set(1) <= not_cs_1;
          data_set(2) <= not_we_1;
          data_set(31 downto 3) <= (others => '0');
        when "001" =>
          data_set(CNT_WIDTH-1 downto 0)  <= std_ulogic_vector(delay_wr1);
          data_set(31 downto CNT_WIDTH)   <= (others => '0');
        when "010" =>
          data_set(CNT_WIDTH-1 downto 0)  <= std_ulogic_vector(delay_rd1);
          data_set(31 downto CNT_WIDTH)   <= (others => '0');
        when "011" =>
          data_set(0) <= cnt2_en;
          data_set(1) <= not_cs_2;
          data_set(2) <= not_we_2;
          data_set(31 downto 3) <= (others => '0');
        when "100" =>
          data_set(CNT_WIDTH-1 downto 0)  <= std_ulogic_vector(delay_wr2);
          data_set(31 downto CNT_WIDTH)   <= (others => '0');
        when "101" =>
          data_set(CNT_WIDTH-1 downto 0)  <= std_ulogic_vector(delay_rd2);
          data_set(31 downto CNT_WIDTH)   <= (others => '0');
        when others =>
          data_set  <= (others => '0');
      end case;
    end if;
  end process setup_interface;

  -- Setup output --
  set_rsp_o.data  <= data_set when rd = '1' else (others => '0');
  set_rsp_o.err   <= '0';
  set_rsp_o.ack   <= rd;

  -- Bus Delays Counter and SRAM logic ------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  fsm: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      addr_sr <= (others => '0');
      data_sr <= (others => 'L');
      we_sr   <= '0';
      cs1_sr  <= (others => '0');
      cs2_sr  <= (others => '0');
      cnt_fin <= '0';
      side_sel<= '0';
    elsif rising_edge(clk_i) then
      case state is
        when idle =>
          addr_sr <= (others => '0');
          data_sr <= (others => 'L');
          we_sr   <= '0';
          cs1_sr  <= (others => '0');
          cs2_sr  <= (others => '0');
          cnt_fin <= '0';
          side_sel<= '0';

          if bus1_req_i.stb = '1' then
            addr_sr(31 downto 31-ADDR_MASK+1) <= (others => '0');
            addr_sr(31-ADDR_MASK downto 0)    <= bus1_req_i.addr(31-ADDR_MASK downto 0);
            we_sr     <= not_we_1 xor bus1_req_i.rw;
            if (bus1_req_i.rw = '1') then
              data_sr <= std_logic_vector(bus1_req_i.data);
            end if;
            if (not_cs_1 = '1') then
              cs1_sr  <= not bus1_req_i.ben;
            else
              cs1_sr  <= bus1_req_i.ben;
            end if;
            if (bus1_req_i.rw = '1') then
              counter <= delay_wr1;
            else
              counter <= delay_rd1;
            end if;
            state     <= cycle;
          end if;

          if bus2_req_i.stb = '1' then
            addr_sr(31 downto 31-ADDR_MASK+1) <= (others => '0');
            addr_sr(31-ADDR_MASK downto 0)    <= bus2_req_i.addr(31-ADDR_MASK downto 0);
            we_sr     <= not_we_2 xor bus2_req_i.rw;
            if (bus2_req_i.rw = '1') then
              data_sr <= std_logic_vector(bus2_req_i.data);
            end if;
            if (not_cs_2 = '1') then
              cs2_sr  <= not bus2_req_i.ben;
            else
              cs2_sr  <= bus2_req_i.ben;
            end if;
            if (bus2_req_i.rw = '1') then
              counter <= delay_wr2;
            else
              counter <= delay_rd2;
            end if;
            side_sel  <= '1';
            state     <= cycle;
          end if;

        when cycle =>
          counter     <= counter - 1;
          if (counter = 1) then
            state     <= final;
            cnt_fin   <= '1';
          end if;

        when final =>
          cnt_fin     <= '0';
          state       <= idle;

        when others =>
      end case;
    end if;
  end process fsm;

  -- Output Bus Signals --
  bus1_rsp_o.data <= std_ulogic_vector(data_sr) when (side_sel = '0' and cnt_fin = '1') else (others => '0');
  bus1_rsp_o.err  <= '0';
  bus1_rsp_o.ack  <= cnt_fin when side_sel = '0' else '0';
  bus2_rsp_o.data <= std_ulogic_vector(data_sr) when (side_sel = '1' and cnt_fin = '1') else (others => '0');
  bus2_rsp_o.err  <= '0';
  bus2_rsp_o.ack  <= cnt_fin when side_sel = '1' else '0';

end neorv32_srctrl_rtl;
