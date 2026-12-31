-- ================================================================================ --
-- NEORV32 SoC - Serial Data Interface (SDI)                                        --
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

entity neorv32_sdi is
  generic (
    FIFO_DEPTH : natural range 1 to 32768 -- RX/TX FIFO depth, has to be a power of two, min 1
  );
  port (
    clk_i     : in  std_ulogic; -- global clock line
    rstn_i    : in  std_ulogic; -- global reset line, low-active, async
    bus_req_i : in  bus_req_t;  -- bus request
    bus_rsp_o : out bus_rsp_t;  -- bus response
    sdi_csn_i : in  std_ulogic; -- low-active chip-select
    sdi_clk_i : in  std_ulogic; -- serial clock
    sdi_dat_i : in  std_ulogic; -- serial data input
    sdi_dat_o : out std_ulogic; -- serial data output
    irq_o     : out std_ulogic  -- CPU interrupt
  );
end entity;

architecture neorv32_sdi_rtl of neorv32_sdi is

  -- control register --
  constant ctrl_rx_en_c    : natural :=  0; -- r/w: RX enable
  constant ctrl_tx_en_c    : natural :=  1; -- r/w: TX enable
  constant ctrl_irq_sel0_c : natural :=  2; -- r/w: interrupt select, bit 0 (LSB)
  constant ctrl_irq_sel1_c : natural :=  3; -- r/w: interrupt select, bit 1 (MSB)
  --
  constant ctrl_rx_empty_c : natural := 16; -- r/-: RX FIFO empty
  constant ctrl_rx_half_c  : natural := 17; -- r/-: RX FIFO at least half full
  constant ctrl_rx_full_c  : natural := 18; -- r/-: RX FIFO full
  constant ctrl_rx_over_c  : natural := 19; -- r/-: RX FIFO overflow
  constant ctrl_tx_empty_c : natural := 20; -- r/-: TX FIFO empty
  constant ctrl_tx_half_c  : natural := 21; -- r/-: TX FIFO at least half full
  constant ctrl_tx_full_c  : natural := 22; -- r/-: TX FIFO full
  constant ctrl_tx_under_c : natural := 23; -- r/-: TX FIFO underflow
  --
  constant ctrl_cs_en_c    : natural := 27; -- r/-: chip-select is active when set
  constant ctrl_fifo0_c    : natural := 28; -- r/-: log2(FIFO size), bit 0 (LSB)
  constant ctrl_fifo3_c    : natural := 31; -- r/-: log2(FIFO size), bit 3 (MSB)

  -- helpers --
  constant fifo_awidth_c : natural := index_size_f(FIFO_DEPTH);

  -- bus interface --
  signal bus_ack, bus_rden : std_ulogic;
  signal bus_rdata : std_ulogic_vector(31 downto 0);

  -- control register --
  type ctrl_t is record
    rx_en   : std_ulogic;
    tx_en   : std_ulogic;
    irq_sel : std_ulogic_vector(1 downto 0);
  end record;
  signal ctrl : ctrl_t;

  -- input synchronizer --
  signal sync_sck_ff : std_ulogic_vector(2 downto 0);
  signal sync_csn_ff, sync_sdi_ff : std_ulogic_vector(1 downto 0);
  signal sync_sck, sync_csn, sync_sdi : std_ulogic;

  -- serial engine --
  type state_t is (S_IDLE, S_PHASE0, S_PHASE1);
  type serial_t is record
    state : state_t;
    bcnt  : std_ulogic_vector(2 downto 0);
    sreg  : std_ulogic_vector(7 downto 0);
    sdi   : std_ulogic;
    push  : std_ulogic;
    pop   : std_ulogic;
  end record;
  signal serial : serial_t;

  -- RX/TX FIFO interface --
  type fifo_t is record
    clr   : std_ulogic;
    we    : std_ulogic;
    re    : std_ulogic;
    wdata : std_ulogic_vector(7 downto 0);
    rdata : std_ulogic_vector(7 downto 0);
    avail : std_ulogic;
    free  : std_ulogic;
    half  : std_ulogic;
    level : std_ulogic_vector(fifo_awidth_c downto 0);
  end record;
  signal tx_fifo, rx_fifo : fifo_t;
  signal rx_over, tx_under : std_ulogic;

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
      ctrl.rx_en   <= '0';
      ctrl.tx_en   <= '0';
      ctrl.irq_sel <= (others => '0');
    elsif rising_edge(clk_i) then
      if (bus_req_i.stb = '1') and (bus_req_i.rw = '1') then
        if (bus_req_i.addr(2) = '0') then -- control register
          ctrl.rx_en   <= bus_req_i.data(ctrl_rx_en_c);
          ctrl.tx_en   <= bus_req_i.data(ctrl_tx_en_c);
          ctrl.irq_sel <= bus_req_i.data(ctrl_irq_sel1_c downto ctrl_irq_sel0_c);
        end if;
      end if;
    end if;
  end process;

  -- read access (asynchronous) --
  bus_read: process(bus_rden, bus_req_i.addr, ctrl, rx_fifo, rx_over, tx_fifo, tx_under, sync_csn)
  begin
    bus_rdata <= (others => '0');
    if (bus_rden = '1') then -- output gating
      if (bus_req_i.addr(2) = '0') then -- control register
        bus_rdata(ctrl_rx_en_c)                           <= ctrl.rx_en;
        bus_rdata(ctrl_tx_en_c)                           <= ctrl.tx_en;
        bus_rdata(ctrl_irq_sel1_c downto ctrl_irq_sel0_c) <= ctrl.irq_sel;
        bus_rdata(ctrl_rx_empty_c)                        <= not rx_fifo.avail;
        bus_rdata(ctrl_rx_half_c)                         <= rx_fifo.half;
        bus_rdata(ctrl_rx_full_c)                         <= not rx_fifo.free;
        bus_rdata(ctrl_rx_over_c)                         <= rx_over;
        bus_rdata(ctrl_tx_empty_c)                        <= not tx_fifo.avail;
        bus_rdata(ctrl_tx_half_c)                         <= tx_fifo.half;
        bus_rdata(ctrl_tx_full_c)                         <= not tx_fifo.free;
        bus_rdata(ctrl_tx_under_c)                        <= tx_under;
        bus_rdata(ctrl_cs_en_c)                           <= not sync_csn;
        bus_rdata(ctrl_fifo3_c downto ctrl_fifo0_c)       <= std_ulogic_vector(to_unsigned(fifo_awidth_c, 4));
      else -- data register
        bus_rdata(7 downto 0) <= rx_fifo.rdata;
      end if;
    end if;
  end process;

  -- bus response --
  bus_rsp_o.ack  <= bus_ack;
  bus_rsp_o.err  <= '0'; -- no access errors supported
  bus_rsp_o.data <= bus_rdata;

  -- TX FIFO --------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  tx_fifo_inst: entity neorv32.neorv32_prim_fifo
  generic map (
    AWIDTH  => fifo_awidth_c,
    DWIDTH  => 8,
    OUTGATE => true, -- send zero if no data available
    ASYNCRD => false
  )
  port map (
    -- global control --
    clk_i   => clk_i,
    rstn_i  => '1', -- not required as we have a sync reset
    clear_i => tx_fifo.clr,
    level_o => tx_fifo.level,
    -- write port --
    wdata_i => tx_fifo.wdata,
    we_i    => tx_fifo.we,
    free_o  => tx_fifo.free,
    -- read port --
    re_i    => tx_fifo.re,
    rdata_o => tx_fifo.rdata,
    avail_o => tx_fifo.avail
  );

  tx_fifo.clr   <= not ctrl.tx_en;
  tx_fifo.wdata <= bus_req_i.data(7 downto 0);
  tx_fifo.we    <= bus_req_i.stb and bus_req_i.rw and bus_req_i.addr(2);
  tx_fifo.re    <= serial.pop;

  tx_fifo_small:
  if (fifo_awidth_c = 0) generate
    tx_fifo.half <= tx_fifo.avail;
  end generate;

  tx_fifo_large:
  if (fifo_awidth_c > 0) generate
    tx_fifo.half <= tx_fifo.level(fifo_awidth_c) or tx_fifo.level(fifo_awidth_c-1);
  end generate;

  -- RX overflow --
  rx_overflow: process(clk_i)
  begin
    if rising_edge(clk_i) then
      if (ctrl.rx_en = '0') or (rx_fifo.free = '1') then -- clear: disabled or FIFO space available
        rx_over <= '0';
      elsif (rx_fifo.we = '1') and (rx_fifo.free = '0') then -- set: writing to full FIFO
        rx_over <= '1';
      end if;
    end if;
  end process;

  -- RX FIFO --------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  rx_fifo_inst: entity neorv32.neorv32_prim_fifo
  generic map (
    AWIDTH  => fifo_awidth_c,
    DWIDTH  => 8,
    OUTGATE => true, -- read zero if no data available
    ASYNCRD => false
  )
  port map (
    -- global control --
    clk_i   => clk_i,
    rstn_i  => '1', -- not required as we have a sync reset
    clear_i => rx_fifo.clr,
    level_o => rx_fifo.level,
    -- write port --
    wdata_i => rx_fifo.wdata,
    we_i    => rx_fifo.we,
    free_o  => rx_fifo.free,
    -- read port --
    re_i    => rx_fifo.re,
    rdata_o => rx_fifo.rdata,
    avail_o => rx_fifo.avail
  );

  rx_fifo.clr   <= not ctrl.rx_en;
  rx_fifo.wdata <= serial.sreg;
  rx_fifo.we    <= serial.push;
  rx_fifo.re    <= bus_rden and bus_req_i.addr(2);

  rx_fifo_small:
  if (fifo_awidth_c = 0) generate
    rx_fifo.half <= rx_fifo.avail;
  end generate;

  rx_fifo_large:
  if (fifo_awidth_c > 0) generate
    rx_fifo.half <= rx_fifo.level(fifo_awidth_c) or rx_fifo.level(fifo_awidth_c-1);
  end generate;

  -- TX underflow --
  tx_underflow: process(clk_i)
  begin
    if rising_edge(clk_i) then
      if (ctrl.tx_en = '0') or (tx_fifo.avail = '1') then -- clear: disabled or data space available
        tx_under <= '0';
      elsif (serial.state = S_IDLE) and (sync_csn = '0') then -- set: starting without TX data
        tx_under <= '1';
      end if;
    end if;
  end process;

  -- Interrupt Trigger ----------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  irq_gen: process(clk_i)
  begin
    if rising_edge(clk_i) then
      case ctrl.irq_sel is
        when "00"   => irq_o <= ctrl.rx_en and rx_fifo.avail;       -- RX FIFO not empty (data available)
        when "01"   => irq_o <= ctrl.rx_en and rx_fifo.half;        -- RX FIFO at least half full
        when "10"   => irq_o <= ctrl.tx_en and (not tx_fifo.avail); -- TX FIFO empty
        when "11"   => irq_o <= ctrl.tx_en and (not tx_fifo.half);  -- TX FIFO less than half full
        when others => irq_o <= '0';
      end case;
    end if;
  end process;

  -- Input Synchronizer ---------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  synchronizer: process(clk_i)
  begin
    if rising_edge(clk_i) then
      sync_sck_ff <= sync_sck_ff(1 downto 0) & sdi_clk_i;
      sync_csn_ff <= sync_csn_ff(0) & sdi_csn_i;
      sync_sdi_ff <= sync_sdi_ff(0) & sdi_dat_i;
    end if;
  end process;

  sync_sck <= sync_sck_ff(1) xor sync_sck_ff(2); -- edge detect (rising or falling)
  sync_csn <= sync_csn_ff(1);
  sync_sdi <= sync_sdi_ff(1);

  -- Serial Engine --------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  serial_engine: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      serial.state <= S_IDLE;
      serial.bcnt  <= (others => '0');
      serial.sreg  <= (others => '0');
      serial.sdi   <= '0';
      serial.push  <= '0';
      serial.pop   <= '0';
    elsif rising_edge(clk_i) then
      serial.push <= '0'; -- default
      serial.pop  <= '0'; -- default
      case serial.state is

        when S_IDLE => -- enabled but idle, waiting for new transmission trigger
        -- ------------------------------------------------------------
          serial.bcnt <= (others => '0');
          if (ctrl.rx_en = '0') and (ctrl.tx_en = '0') then -- disabled
            serial.sreg <= (others => '0');
          elsif (sync_csn = '0') then -- start new transmission if CS is low
            serial.sreg  <= tx_fifo.rdata;
            serial.pop   <= tx_fifo.avail;
            serial.state <= S_PHASE0;
          end if;

        when S_PHASE0 => -- bit phase 0: sample
        -- ------------------------------------------------------------
          serial.sdi <= sync_sdi; -- sample data input
          if (sync_csn = '1') or ((ctrl.rx_en = '0') and (ctrl.tx_en = '0')) then -- terminate
            serial.state <= S_IDLE;
          elsif (sync_sck = '1') then
            serial.state <= S_PHASE1;
          end if;

        when S_PHASE1 => -- bit phase 1: shift
        -- ------------------------------------------------------------
          if (sync_csn = '1') or ((ctrl.rx_en = '0') and (ctrl.tx_en = '0')) then -- terminate
            serial.state <= S_IDLE;
          elsif (sync_sck = '1') then
            serial.sreg <= serial.sreg(6 downto 0) & serial.sdi;
            serial.bcnt <= std_ulogic_vector(unsigned(serial.bcnt) + 1);
            if (serial.bcnt = "111") then -- done?
              serial.push  <= '1';
              serial.state <= S_IDLE;
            else
              serial.state <= S_PHASE0;
            end if;
          end if;

        when others => -- undefined
        -- ------------------------------------------------------------
          serial.state <= S_IDLE;

      end case;
    end if;
  end process;

  -- serial data output --
  sdi_dat_o <= serial.sreg(7);

end architecture;
