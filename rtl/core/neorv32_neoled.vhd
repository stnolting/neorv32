-- ================================================================================ --
-- NEORV32 SoC - Smart LED "NeoPixel(TM)" Interface (NEOLED)                        --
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

entity neorv32_neoled is
  generic (
    FIFO_DEPTH : natural range 1 to 32768 -- FIFO depth, has to be a power of two, min 1
  );
  port (
    clk_i     : in  std_ulogic;                    -- global clock line
    rstn_i    : in  std_ulogic;                    -- global reset line, low-active
    bus_req_i : in  bus_req_t;                     -- bus request
    bus_rsp_o : out bus_rsp_t;                     -- bus response
    clkgen_i  : in  std_ulogic_vector(7 downto 0); -- prescaled clock enables
    irq_o     : out std_ulogic;                    -- interrupt request
    neoled_o  : out std_ulogic                     -- serial async data line
  );
end entity;

architecture neorv32_neoled_rtl of neorv32_neoled is

  -- control register bits --
  constant ctrl_en_c      : natural :=  0; -- r/w: module enable
  constant ctrl_irq_sel_c : natural :=  1; -- r/w: interrupt select
  --
  constant ctrl_clksel0_c : natural :=  4; -- r/w: prescaler select bit 0
  constant ctrl_clksel2_c : natural :=  6; -- r/w: prescaler select bit 2
  constant ctrl_t_tot0_c  : natural :=  7; -- r/w: pulse-clock ticks per total period bit 0
  constant ctrl_t_tot4_c  : natural := 11; -- r/w: pulse-clock ticks per total period bit 4
  constant ctrl_t_0h0_c   : natural := 12; -- r/w: pulse-clock ticks per ZERO high-time bit 0
  constant ctrl_t_0h4_c   : natural := 16; -- r/w: pulse-clock ticks per ZERO high-time bit 4
  constant ctrl_t_1h0_c   : natural := 17; -- r/w: pulse-clock ticks per ONE high-time bit 0
  constant ctrl_t_1h4_c   : natural := 21; -- r/w: pulse-clock ticks per ONE high-time bit 4
  --
  constant ctrl_empty_c   : natural := 24; -- r/-: FIFO is empty
  constant ctrl_half_c    : natural := 25; -- r/-: FIFO is at least half full
  constant ctrl_full_c    : natural := 26; -- r/-: FIFO is full
  constant ctrl_busy_c    : natural := 27; -- r/-: serial PHY busy or TX FIFO not empty yet
  constant ctrl_fifo0_c   : natural := 28; -- r/-: log2(FIFO_DEPTH) bit 0
  constant ctrl_fifo3_c   : natural := 31; -- r/-: log2(FIFO_DEPTH) bit 3

  -- helpers --
  constant fifo_awidth_c : natural := index_size_f(FIFO_DEPTH);

  -- bus interface --
  signal bus_ack, bus_rden : std_ulogic;
  signal bus_rdata : std_ulogic_vector(31 downto 0);

  -- control register --
  type ctrl_t is record
    enable   : std_ulogic;
    irq_sel  : std_ulogic;
    clk_prsc : std_ulogic_vector(2 downto 0);
    t_total  : std_ulogic_vector(4 downto 0);
    t0_high  : std_ulogic_vector(4 downto 0);
    t1_high  : std_ulogic_vector(4 downto 0);
  end record;
  signal ctrl : ctrl_t;

  -- FIFO interface --
  type fifo_t is record
    clr   : std_ulogic;
    we    : std_ulogic;
    re    : std_ulogic;
    wdata : std_ulogic_vector(33 downto 0);
    rdata : std_ulogic_vector(33 downto 0);
    avail : std_ulogic;
    free  : std_ulogic;
    half  : std_ulogic;
    level : std_ulogic_vector(fifo_awidth_c downto 0);
  end record;
  signal fifo : fifo_t;

  -- serial engine --
  type state_t is (S_IDLE, S_GETBIT, S_PULSE, S_STROBE);
  type serial_t is record
    state : state_t; -- FSM state
    mode  : std_ulogic; -- 24-bit / 32-bit mode
    bcnt  : std_ulogic_vector(5 downto 0); -- bit counter
    sreg  : std_ulogic_vector(31 downto 0); -- data shift register
    pcnt  : std_ulogic_vector(4 downto 0); -- pulse counter
    thigh : std_ulogic_vector(4 downto 0); -- number of clock pulses for high-time
    scnt  : std_ulogic_vector(6 downto 0); -- strobe counter
  end record;
  signal serial : serial_t;
  signal busy : std_ulogic; -- serial engine busy
  signal sclk : std_ulogic; -- serial engine clock enable
  signal sbit : std_ulogic; -- next data bit to send

begin

  -- Bus Access -----------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  bus_handshake: process(clk_i)
  begin
    if rising_edge(clk_i) then
      bus_ack  <= bus_req_i.stb;
      bus_rden <= bus_req_i.stb and (not bus_req_i.rw);
    end if;
  end process;

  -- write access --
  bus_write: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      ctrl.enable   <= '0';
      ctrl.irq_sel  <= '0';
      ctrl.clk_prsc <= (others => '0');
      ctrl.t_total  <= (others => '0');
      ctrl.t0_high  <= (others => '0');
      ctrl.t1_high  <= (others => '0');
    elsif rising_edge(clk_i) then
      if (bus_req_i.stb = '1') and (bus_req_i.rw = '1') then
        if (bus_req_i.addr(3 downto 2) = "00") then
          ctrl.enable   <= bus_req_i.data(ctrl_en_c);
          ctrl.irq_sel  <= bus_req_i.data(ctrl_irq_sel_c);
          ctrl.clk_prsc <= bus_req_i.data(ctrl_clksel2_c downto ctrl_clksel0_c);
          ctrl.t_total  <= bus_req_i.data(ctrl_t_tot4_c downto ctrl_t_tot0_c);
          ctrl.t0_high  <= bus_req_i.data(ctrl_t_0h4_c downto ctrl_t_0h0_c);
          ctrl.t1_high  <= bus_req_i.data(ctrl_t_1h4_c downto ctrl_t_1h0_c);
        end if;
      end if;
    end if;
  end process;

  -- read access (asynchronous) --
  bus_read: process(bus_rden, ctrl, fifo, busy)
  begin
    bus_rdata <= (others => '0');
    if (bus_rden = '1') then -- output gating
      bus_rdata(ctrl_en_c)      <= ctrl.enable;
      bus_rdata(ctrl_irq_sel_c) <= ctrl.irq_sel;
      --
      bus_rdata(ctrl_clksel2_c downto ctrl_clksel0_c) <= ctrl.clk_prsc;
      bus_rdata(ctrl_t_tot4_c downto ctrl_t_tot0_c)   <= ctrl.t_total;
      bus_rdata(ctrl_t_0h4_c downto ctrl_t_0h0_c)     <= ctrl.t0_high;
      bus_rdata(ctrl_t_1h4_c downto ctrl_t_1h0_c)     <= ctrl.t1_high;
      --
      bus_rdata(ctrl_empty_c)                     <= not fifo.avail;
      bus_rdata(ctrl_half_c)                      <= fifo.half;
      bus_rdata(ctrl_full_c)                      <= not fifo.free;
      bus_rdata(ctrl_busy_c)                      <= fifo.avail or busy;
      bus_rdata(ctrl_fifo3_c downto ctrl_fifo0_c) <= std_ulogic_vector(to_unsigned(fifo_awidth_c, 4));
    end if;
  end process;

  -- bus response --
  bus_rsp_o.ack  <= bus_ack;
  bus_rsp_o.err  <= '0'; -- no access errors supported
  bus_rsp_o.data <= bus_rdata;

  -- TX Buffer ------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  data_buffer: entity neorv32.neorv32_prim_fifo
  generic map (
    AWIDTH  => fifo_awidth_c,
    DWIDTH  => 34,
    OUTGATE => false,
    ASYNCRD => false
  )
  port map (
    -- global control --
    clk_i   => clk_i,
    rstn_i  => '1', -- not required as we have a sync reset
    clear_i => fifo.clr,
    level_o => fifo.level,
    -- write port --
    wdata_i => fifo.wdata,
    we_i    => fifo.we,
    free_o  => fifo.free,
    -- read port --
    re_i    => fifo.re,
    rdata_o => fifo.rdata,
    avail_o => fifo.avail
  );

  fifo.clr   <= not ctrl.enable;
  fifo.we    <= bus_req_i.stb and bus_req_i.rw and or_reduce_f(bus_req_i.addr(3 downto 2));
  fifo.wdata <= (bus_req_i.addr(3) and bus_req_i.addr(2)) & bus_req_i.addr(3) & bus_req_i.data;
  fifo.re    <= '1' when (serial.state = S_IDLE) else '0';

  fifo_small:
  if (fifo_awidth_c = 0) generate
    fifo.half <= fifo.avail;
  end generate;

  fifo_large:
  if (fifo_awidth_c > 0) generate
    fifo.half <= fifo.level(fifo_awidth_c) or fifo.level(fifo_awidth_c-1);
  end generate;

  -- interrupt trigger --
  irq_gen: process(clk_i)
  begin
    if rising_edge(clk_i) then
      if (ctrl.enable = '0') then -- disabled
        irq_o <= '0';
      elsif (ctrl.irq_sel = '0') then -- IRQ if FIFO empty
        irq_o <= not fifo.avail;
      else -- IRQ if FIFO less than half full
        irq_o <= not fifo.half;
      end if;
    end if;
  end process;

  -- Serial TX Engine -----------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  serial_engine: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      serial.state <= S_IDLE;
      serial.mode  <= '0';
      serial.bcnt  <= (others => '0');
      serial.sreg  <= (others => '0');
      serial.pcnt  <= (others => '0');
      serial.thigh <= (others => '0');
      serial.scnt  <= (others => '0');
      neoled_o     <= '0';
    elsif rising_edge(clk_i) then
      case serial.state is

        when S_IDLE => -- waiting for new TX data, prepare transmission
        -- ------------------------------------------------------------
          neoled_o    <= '0';
          serial.pcnt <= (others => '0');
          serial.scnt <= (others => '0');
          if (fifo.rdata(32) = '0') then -- "RGB" mode (24-bit)
            serial.mode <= '0';
            serial.bcnt <= "011000";
          else -- "RGBW" mode (32-bit)
            serial.mode <= '1';
            serial.bcnt <= "100000";
          end if;
          if (ctrl.enable = '1') and (fifo.avail = '1') then
            serial.sreg <= fifo.rdata(31 downto 0);
            if (fifo.rdata(33) = '0') then -- send data
              serial.state <= S_GETBIT;
            else -- send RESET command
              serial.state <= S_STROBE;
            end if;
          else
            serial.state <= S_IDLE;
          end if;

        when S_GETBIT => -- get next TX bit
        -- ------------------------------------------------------------
          serial.sreg <= serial.sreg(serial.sreg'left-1 downto 0) & '0';
          serial.bcnt <= std_ulogic_vector(unsigned(serial.bcnt) - 1);
          serial.pcnt <= (others => '0');
          if (sbit = '0') then -- send zero-bit
            serial.thigh <= ctrl.t0_high;
          else -- send one-bit
            serial.thigh <= ctrl.t1_high;
          end if;
          if (ctrl.enable = '0') or (serial.bcnt = "000000") then -- all done
            serial.state <= S_IDLE;
          else -- send next bit
            neoled_o     <= '1';
            serial.state <= S_PULSE;
          end if;

        when S_PULSE => -- send pulse with specific duty cycle
        -- ------------------------------------------------------------
          -- total pulse length = ctrl.t_total
          -- pulse high length  = serial.thigh
          if (ctrl.enable = '0') then
            serial.state <= S_IDLE;
          elsif (sclk = '1') then
            serial.pcnt <= std_ulogic_vector(unsigned(serial.pcnt) + 1);
            if (serial.pcnt = serial.thigh) then -- thigh reached?
              neoled_o <= '0';
            end if;
            if (serial.pcnt = ctrl.t_total) then -- T_total reached?
              serial.state <= S_GETBIT; -- get next bit to send
            end if;
          end if;

        when S_STROBE => -- strobe LED data ("RESET" command)
        -- ------------------------------------------------------------
          -- wait for 127 * T_total to ensure RESET
          if (sclk = '1') then
            if (serial.pcnt = ctrl.t_total) then -- T_total reached?
              serial.pcnt <= (others => '0');
              serial.scnt <= std_ulogic_vector(unsigned(serial.scnt) + 1);
            else
              serial.pcnt <= std_ulogic_vector(unsigned(serial.pcnt) + 1);
            end if;
          end if;
          -- number of LOW periods reached for RESET? --
          if (ctrl.enable = '0') or (and_reduce_f(serial.scnt) = '1') then
            serial.state <= S_IDLE;
          end if;

        when others => -- undefined
        -- ------------------------------------------------------------
          serial.state <= S_IDLE;

      end case;
    end if;
  end process;

  -- clock generator --
  sclk <= clkgen_i(to_integer(unsigned(ctrl.clk_prsc)));

  -- serial engine busy --
  busy <= '0' when (serial.state = S_IDLE) else '1';

  -- SREG's TX data: bit 23 for RGB mode (24-bit), bit 31 for RGBW mode (32-bit) --
  sbit <= serial.sreg(23) when (serial.mode = '0') else serial.sreg(31);

end architecture;
