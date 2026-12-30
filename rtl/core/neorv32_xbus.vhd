-- ================================================================================ --
-- NEORV32 SoC - External Bus Interface (XBUS)                                      --
-- -------------------------------------------------------------------------------- --
-- Converts processor-internal bus transactions into "registered feedback"          --
-- Wishbone-compatible bus accesses.                                                --
-- -------------------------------------------------------------------------------- --
-- The NEORV32 RISC-V Processor - https://github.com/stnolting/neorv32              --
-- Copyright (c) NEORV32 contributors.                                              --
-- Copyright (c) Stephan Nolting. All rights reserved.                              --
-- Licensed under the BSD-3-Clause license, see LICENSE for details.                --
-- SPDX-License-Identifier: BSD-3-Clause                                            --
-- ================================================================================ --

library ieee;
use ieee.std_logic_1164.all;

library neorv32;
use neorv32.neorv32_package.all;

entity neorv32_xbus is
  generic (
    REGSTAGE_EN : boolean -- enable XBUS in/out register stages
  );
  port (
    clk_i      : in  std_ulogic;                     -- global clock line
    rstn_i     : in  std_ulogic;                     -- global reset line, low-active
    bus_term_i : in  std_ulogic;                     -- terminate current bus access
    bus_req_i  : in  bus_req_t;                      -- bus request
    bus_rsp_o  : out bus_rsp_t;                      -- bus response
    xbus_adr_o : out std_ulogic_vector(31 downto 0); -- address
    xbus_dat_i : in  std_ulogic_vector(31 downto 0); -- read data
    xbus_dat_o : out std_ulogic_vector(31 downto 0); -- write data
    xbus_cti_o : out std_ulogic_vector(2 downto 0);  -- cycle type
    xbus_tag_o : out std_ulogic_vector(2 downto 0);  -- access tag
    xbus_we_o  : out std_ulogic;                     -- read/write
    xbus_sel_o : out std_ulogic_vector(3 downto 0);  -- byte enable
    xbus_stb_o : out std_ulogic;                     -- strobe
    xbus_cyc_o : out std_ulogic;                     -- valid cycle
    xbus_ack_i : in  std_ulogic;                     -- transfer acknowledge
    xbus_err_i : in  std_ulogic                      -- transfer error
  );
end entity;

architecture neorv32_xbus_rtl of neorv32_xbus is

  signal bus_req : bus_req_t;
  signal bus_rsp : bus_rsp_t;
  signal stb, pending, locked : std_ulogic;

begin

  -- Optional Register Stage ----------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  reg_stage_enabled:
  if REGSTAGE_EN generate
    reg_stage_inst: entity neorv32.neorv32_bus_reg
    port map (
      clk_i        => clk_i,
      rstn_i       => rstn_i,
      host_req_i   => bus_req_i,
      host_rsp_o   => bus_rsp_o,
      device_req_o => bus_req,
      device_rsp_i => bus_rsp
    );
  end generate;

  -- pass-through --
  reg_stage_disabled:
  if not REGSTAGE_EN generate
    bus_req   <= bus_req_i;
    bus_rsp_o <= bus_rsp;
  end generate;

  -- Bus Arbiter ----------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  arbiter: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      pending <= '0';
      locked  <= '0';
    elsif rising_edge(clk_i) then
      if (pending = '0') then -- idle, waiting for request
        pending <= stb;
        locked  <= stb and bus_req.lock;
      else -- access in progress
        if (locked = '0') then -- single access
          if (bus_term_i = '1') or (xbus_err_i = '1') or (xbus_ack_i = '1') then
            pending <= '0';
          end if;
        else -- multiple accesses
          if (bus_term_i = '1') or (bus_req.lock = '0') then
            pending <= '0';
          end if;
        end if;
      end if;
    end if;
  end process;

  -- access request --
  stb <= bus_req.stb and (not bus_term_i); -- no (further) requests while access is being terminated

  -- XBUS Interface -------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  xbus_adr_o <= bus_req.addr;
  xbus_dat_o <= bus_req.data;
  xbus_we_o  <= bus_req.rw;
  xbus_sel_o <= bus_req.ben;
  xbus_stb_o <= stb;
  xbus_cyc_o <= stb or (pending and (not bus_term_i)); -- no (further) requests while access is being terminated

  -- cycle type identifier (for the ENTIRE access - Wishbone-burst-termination type is not supported!) --
  xbus_cti_o <= "001" when (bus_req.lock = '1') and (bus_req.amo   = '1') else -- constant address burst
                "010" when (bus_req.lock = '1') and (bus_req.burst = '1') else -- incrementing address burst
                "000"; -- single access / end-of-burst

  -- access meta data (compatible to AXI4 "xPROT") --
  xbus_tag_o(2) <= bus_req.meta(0); -- 0 = data access, 1 = instruction fetch
  xbus_tag_o(1) <= '0'; -- always "secure" access
  xbus_tag_o(0) <= bus_req.meta(1); -- 0 = unprivileged access, 1 = privileged access

  -- response gating --
  bus_rsp.data <= xbus_dat_i when (pending = '1') else (others => '0'); -- output gating
  bus_rsp.ack  <= pending and (xbus_err_i or xbus_ack_i);
  bus_rsp.err  <= pending and xbus_err_i;

end architecture;
