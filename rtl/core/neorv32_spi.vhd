-- ================================================================================ --
-- NEORV32 SoC - Serial Peripheral Interface Controller (SPI)                       --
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

entity neorv32_spi is
  generic (
    FIFO_DEPTH : natural range 1 to 32768 -- RX/TX FIFO depth, has to be a power of two, min 1
  );
  port (
    clk_i     : in  std_ulogic;                    -- global clock line
    rstn_i    : in  std_ulogic;                    -- global reset line, low-active, async
    bus_req_i : in  bus_req_t;                     -- bus request
    bus_rsp_o : out bus_rsp_t;                     -- bus response
    clkgen_i  : in  std_ulogic_vector(7 downto 0); -- prescaled clock enables
    spi_clk_o : out std_ulogic;                    -- serial clock
    spi_dat_o : out std_ulogic;                    -- controller data out, peripheral data in
    spi_dat_i : in  std_ulogic;                    -- controller data in, peripheral data out
    spi_csn_o : out std_ulogic_vector(7 downto 0); -- chip-select lines, low-active
    irq_o     : out std_ulogic                     -- CPU interrupt
  );
end entity;

architecture neorv32_spi_rtl of neorv32_spi is

  -- control register layout --
  constant ctrl_en_c       : natural :=  0; -- r/w: module enable
  constant ctrl_cpha_c     : natural :=  1; -- r/w: clock phase
  constant ctrl_cpol_c     : natural :=  2; -- r/w: clock polarity
  constant ctrl_prsc0_c    : natural :=  3; -- r/w: prescaler select, bit 0 (LSB)
  constant ctrl_prsc2_c    : natural :=  5; -- r/w: prescaler select, bit 2 (MSB)
  constant ctrl_cdiv0_c    : natural :=  6; -- r/w: clock divider, bit 0 (LSB)
  constant ctrl_cdiv3_c    : natural :=  9; -- r/w: clock divider, bit 3 (MSB)
  --
  constant ctrl_rx_avail_c : natural := 16; -- r/-: RX FIFO not empty (data available)
  constant ctrl_tx_empty_c : natural := 17; -- r/-: TX FIFO empty
  constant ctrl_tx_full_c  : natural := 18; -- r/-: TX FIFO full
  constant ctrl_tx_busy_c  : natural := 19; -- r/-: TX FIFO not empty or serial engine busy
  --
  constant ctrl_cs_en_c    : natural := 24; -- r/-: active chip-select
  constant ctrl_cs_sel0_c  : natural := 25; -- r/-: active chip-select when, bit 1 (LSB)
  constant ctrl_cs_sel2_c  : natural := 27; -- r/-: active chip-select line, bit 2 (MSB)
  constant ctrl_fifo0_c    : natural := 28; -- r/-: log2(FIFO sizes), bit 0 (LSB)
  constant ctrl_fifo3_c    : natural := 31; -- r/-: log2(FIFO sizes), bit 3 (MSB)

  -- helpers --
  constant fifo_awidth_c : natural := index_size_f(FIFO_DEPTH);

  -- bus interface --
  signal bus_ack, bus_rden : std_ulogic;
  signal bus_rdata : std_ulogic_vector(31 downto 0);

  -- control register --
  type ctrl_t is record
    en   : std_ulogic;
    cpha : std_ulogic;
    cpol : std_ulogic;
    prsc : std_ulogic_vector(2 downto 0);
    cdiv : std_ulogic_vector(3 downto 0);
  end record;
  signal ctrl : ctrl_t;

  -- clock generator --
  signal cdiv_cnt : std_ulogic_vector(3 downto 0);
  signal clk_en   : std_ulogic;

  -- serial engine --
  type state_t is (S_IDLE, S_NEXT, S_SYNC, S_PHASE0, S_PHASE1);
  type serial_t is record
    state : state_t; -- FSM state
    sreg  : std_ulogic_vector(7 downto 0); -- data sift register
    bcnt  : std_ulogic_vector(2 downto 0); -- bit counter
    rxen  : std_ulogic; -- RX transmission; push to RX FIFO at the end
    sck   : std_ulogic; -- serial clock
    sdi   : std_ulogic; -- input synchronizer
    cs    : std_ulogic_vector(3 downto 0); -- chip-select control
    push  : std_ulogic; -- push to RX FIFO
  end record;
  signal serial : serial_t;
  signal busy : std_ulogic;

  -- FIFO interface --
  type fifo_t is record
    tx_we,    rx_we    : std_ulogic; -- write enable
    tx_re,    rx_re    : std_ulogic; -- read enable
    tx_wdata, tx_rdata : std_ulogic_vector(9 downto 0); -- TX read/write data
    rx_wdata, rx_rdata : std_ulogic_vector(7 downto 0); -- RX read/write data
    tx_avail, rx_avail : std_ulogic; -- data available
    tx_free            : std_ulogic; -- free entry available
  end record;
  signal fifo : fifo_t;
  signal clear : std_ulogic;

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
      ctrl.en   <= '0';
      ctrl.cpha <= '0';
      ctrl.cpol <= '0';
      ctrl.prsc <= (others => '0');
      ctrl.cdiv <= (others => '0');
    elsif rising_edge(clk_i) then
      if (bus_req_i.stb = '1') and (bus_req_i.rw = '1') then
        if (bus_req_i.addr(2) = '0') then -- control register
          ctrl.en   <= bus_req_i.data(ctrl_en_c);
          ctrl.cpha <= bus_req_i.data(ctrl_cpha_c);
          ctrl.cpol <= bus_req_i.data(ctrl_cpol_c);
          ctrl.prsc <= bus_req_i.data(ctrl_prsc2_c downto ctrl_prsc0_c);
          ctrl.cdiv <= bus_req_i.data(ctrl_cdiv3_c downto ctrl_cdiv0_c);
        end if;
      end if;
    end if;
  end process;

  -- FIFO clear --
  clear <= not ctrl.en;

  -- read access (asynchronous) --
  bus_read: process(bus_rden, bus_req_i.addr, ctrl, fifo, busy, serial.cs)
  begin
    bus_rdata <= (others => '0');
    if (bus_rden = '1') then -- output gating
      if (bus_req_i.addr(2) = '0') then -- control register
        bus_rdata(ctrl_en_c)                            <= ctrl.en;
        bus_rdata(ctrl_cpha_c)                          <= ctrl.cpha;
        bus_rdata(ctrl_cpol_c)                          <= ctrl.cpol;
        bus_rdata(ctrl_prsc2_c downto ctrl_prsc0_c)     <= ctrl.prsc;
        bus_rdata(ctrl_cdiv3_c downto ctrl_cdiv0_c)     <= ctrl.cdiv;
        bus_rdata(ctrl_rx_avail_c)                      <= fifo.rx_avail;
        bus_rdata(ctrl_tx_empty_c)                      <= not fifo.tx_avail;
        bus_rdata(ctrl_tx_full_c)                       <= not fifo.tx_free;
        bus_rdata(ctrl_tx_busy_c)                       <= fifo.tx_avail or busy;
        bus_rdata(ctrl_cs_en_c)                         <= serial.cs(3);
        bus_rdata(ctrl_cs_sel2_c downto ctrl_cs_sel0_c) <= serial.cs(2 downto 0);
        bus_rdata(ctrl_fifo3_c downto ctrl_fifo0_c)     <= std_ulogic_vector(to_unsigned(fifo_awidth_c, 4));
      else -- RX data FIFO
        bus_rdata(7 downto 0) <= fifo.rx_rdata;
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
    DWIDTH  => 10,
    OUTGATE => false,
    ASYNCRD => false
  )
  port map (
    -- global control --
    clk_i   => clk_i,
    rstn_i  => '1', -- not required as we have a sync reset
    clear_i => clear,
    level_o => open,
    -- write port --
    wdata_i => fifo.tx_wdata,
    we_i    => fifo.tx_we,
    free_o  => fifo.tx_free,
    -- read port --
    re_i    => fifo.tx_re,
    rdata_o => fifo.tx_rdata,
    avail_o => fifo.tx_avail
  );

  fifo.tx_we    <= bus_req_i.stb and bus_req_i.rw and bus_req_i.addr(2);
  fifo.tx_wdata <= bus_req_i.data(9 downto 0); -- command & command/data byte
  fifo.tx_re    <= not busy;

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
    clear_i => clear,
    level_o => open,
    -- write port --
    wdata_i => fifo.rx_wdata,
    we_i    => fifo.rx_we,
    free_o  => open,
    -- read port --
    re_i    => fifo.rx_re,
    rdata_o => fifo.rx_rdata,
    avail_o => fifo.rx_avail
  );

  fifo.rx_we    <= serial.push;
  fifo.rx_wdata <= serial.sreg;
  fifo.rx_re    <= bus_rden and bus_req_i.addr(2);

  -- Clock Generator ------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  clock_generator: process(clk_i)
  begin
    if rising_edge(clk_i) then
      clk_en <= '0'; -- default
      if (ctrl.en = '0') or (serial.state = S_IDLE) then -- reset/disabled or idle
        cdiv_cnt <= (others => '0');
      elsif (clkgen_i(to_integer(unsigned(ctrl.prsc))) = '1') then -- pre-scaled clock
        if (cdiv_cnt = ctrl.cdiv) then -- clock divider for fine-tuning
          clk_en   <= '1';
          cdiv_cnt <= (others => '0');
        else
          cdiv_cnt <= std_ulogic_vector(unsigned(cdiv_cnt) + 1);
        end if;
      end if;
    end if;
  end process;

  -- Serial Engine --------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  transceiver: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      serial.state <= S_IDLE;
      serial.sreg  <= (others => '0');
      serial.bcnt  <= (others => '0');
      serial.rxen  <= '0';
      serial.sck   <= '0';
      serial.sdi   <= '0';
      serial.cs    <= (others => '0');
      serial.push  <= '0';
    elsif rising_edge(clk_i) then
      serial.push <= '0';
      case serial.state is

        when S_IDLE => -- idle: waiting for new transmission trigger
        -- ------------------------------------------------------------
          serial.sck  <= ctrl.cpol;
          serial.bcnt <= (others => '0');
          if (ctrl.en = '0') then
            serial.cs   <= (others => '0');
            serial.sreg <= (others => '0');
          elsif (fifo.tx_avail = '1') then -- command available
            serial.rxen <= fifo.tx_rdata(8); -- push to RX FIFO?
            if (fifo.tx_rdata(9) = '0') then -- chip-select control
              serial.cs    <= fifo.tx_rdata(8) & fifo.tx_rdata(2 downto 0); -- CS enable & select
              serial.state <= S_NEXT;
            else -- data transmission
              serial.sreg  <= fifo.tx_rdata(7 downto 0);
              serial.state <= S_SYNC;
            end if;
          end if;

        when S_NEXT => -- wait until the TX FIFO outputs the next command
        -- ------------------------------------------------------------
          serial.state <= S_IDLE;

        when S_SYNC => -- synchronize to clock generator
        -- ------------------------------------------------------------
          if (ctrl.en = '0') then
            serial.state <= S_IDLE;
          elsif (clk_en = '1') then
            serial.sck   <= ctrl.cpol xor ctrl.cpha;
            serial.state <= S_PHASE0;
          end if;

        when S_PHASE0 => -- first phase of bit transmission
        -- ------------------------------------------------------------
          serial.sdi <= spi_dat_i; -- sample data input
          if (ctrl.en = '0') then
            serial.state <= S_IDLE;
          elsif (clk_en = '1') then
            serial.sck   <= not (ctrl.cpol xor ctrl.cpha);
            serial.state <= S_PHASE1;
          end if;

        when S_PHASE1 => -- second phase of bit transmission
        -- ------------------------------------------------------------
          if (ctrl.en = '0') then
            serial.state <= S_IDLE;
          elsif (clk_en = '1') then
            serial.sreg <= serial.sreg(6 downto 0) & serial.sdi; -- shift and set output
            serial.bcnt <= std_ulogic_vector(unsigned(serial.bcnt) + 1);
            if (serial.bcnt = "111") then -- 8 bits done?
              serial.sck   <= ctrl.cpol;
              serial.push  <= serial.rxen;
              serial.state <= S_IDLE;
            else
              serial.sck   <= ctrl.cpol xor ctrl.cpha;
              serial.state <= S_PHASE0;
            end if;
          end if;

        when others => -- undefined
        -- ------------------------------------------------------------
          serial.state <= S_IDLE;

      end case;
    end if;
  end process;

  -- SPI output --
  spi_dat_o <= serial.sreg(7); -- MSB first
  spi_clk_o <= serial.sck;

  -- operation in progress --
  busy <= '0' when (serial.state = S_IDLE) else '1';

  -- interrupt if TX FIFO is empty and serial engine is idle --
  irq_gen: process(clk_i)
  begin
    if rising_edge(clk_i) then
      irq_o <= ctrl.en and (not fifo.tx_avail) and (not busy);
    end if;
  end process;

  -- Chip-Select Control --------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  chip_select: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      spi_csn_o <= (others => '1');
    elsif rising_edge(clk_i) then
      spi_csn_o <= (others => '1'); -- default: all disabled (low-active)
      if (serial.cs(3) = '1') then
        spi_csn_o(to_integer(unsigned(serial.cs(2 downto 0)))) <= '0';
      end if;
    end if;
  end process;

end architecture;
