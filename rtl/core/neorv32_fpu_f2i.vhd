-- ================================================================================ --
-- NEORV32 FPU - Single-Precision Float-To-Int Converter                            --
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

entity neorv32_fpu_f2i is
  port (
    -- control --
    clk_i    : in  std_ulogic;                     -- global clock, rising edge
    rstn_i   : in  std_ulogic;                     -- global reset, low-active, async
    start_i  : in  std_ulogic;                     -- trigger operation
    abort_i  : in  std_ulogic;                     -- abort current operation
    rmode_i  : in  std_ulogic_vector(2 downto 0);  -- rounding mode
    funct_i  : in  std_ulogic;                     -- 0=signed, 1=unsigned
    -- input --
    sign_i   : in  std_ulogic;                     -- sign
    exp_i    : in  std_ulogic_vector(7 downto 0);  -- exponent
    man_i    : in  std_ulogic_vector(22 downto 0); -- mantissa
    class_i  : in  std_ulogic_vector(9 downto 0);  -- operand class
    -- output --
    result_o : out std_ulogic_vector(31 downto 0); -- integer result
    flags_o  : out std_ulogic_vector(4 downto 0);  -- exception flags
    done_o   : out std_ulogic                      -- operation done
  );
end entity;

architecture neorv32_fpu_f2i_rtl of neorv32_fpu_f2i is

  -- controller --
  type ctrl_engine_state_t is (S_IDLE, S_PREPARE_F2I, S_NORMALIZE_BUSY, S_ROUND, S_FINALIZE);
  type ctrl_t is record
    state   : ctrl_engine_state_t; -- current state
    unsign  : std_ulogic;
    cnt     : std_ulogic_vector(7 downto 0); -- iteration counter/exponent
    sign    : std_ulogic;
    class   : std_ulogic_vector(9 downto 0);
    rounded : std_ulogic; -- output rounded
    over    : std_ulogic; -- output overflow
    under   : std_ulogic; -- output underflow
    tmp     : std_ulogic_vector(31 downto 0);
    result  : std_ulogic_vector(31 downto 0);
    flags   : std_ulogic_vector(4 downto 0);
  end record;
  signal ctrl : ctrl_t;

  -- conversion shift register --
  type sreg_t is record
    int   : std_ulogic_vector(31 downto 0); -- including hidden-zero
    mant  : std_ulogic_vector(22 downto 0);
    ext_g : std_ulogic; -- guard bit
    ext_r : std_ulogic; -- round bit
    ext_s : std_ulogic; -- sticky bit
  end record;
  signal sreg : sreg_t;

  -- rounding unit --
  signal rnd_en     : std_ulogic; -- enable rounding
  signal rnd_sub    : std_ulogic; -- 0=decrement, 1=increment
  signal rnd_output : std_ulogic_vector(32 downto 0); -- result + overflow

begin

  -- Control Engine -------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  ctrl_engine: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      ctrl.state   <= S_IDLE;
      ctrl.cnt     <= (others => '0');
      ctrl.sign    <= '0';
      ctrl.class   <= (others => '0');
      ctrl.rounded <= '0';
      ctrl.over    <= '0';
      ctrl.under   <= '0';
      ctrl.unsign  <= '0';
      ctrl.result  <= (others => '0');
      ctrl.tmp     <= (others => '0');
      ctrl.flags   <= (others => '0');
      sreg.int     <= (others => '0');
      sreg.mant    <= (others => '0');
      sreg.ext_g   <= '0';
      sreg.ext_r   <= '0';
      sreg.ext_s   <= '0';
      done_o       <= '0';
    elsif rising_edge(clk_i) then
      done_o <= '0';
      case ctrl.state is

        when S_IDLE => -- wait for operation trigger
        -- ------------------------------------------------------------
          ctrl.rounded <= '0';
          ctrl.over    <= '0';
          ctrl.under   <= '0';
          ctrl.unsign  <= funct_i;
          sreg.ext_g   <= '0';
          sreg.ext_r   <= '0';
          sreg.ext_s   <= '0';
          if (start_i = '1') then
            ctrl.cnt   <= exp_i;
            ctrl.sign  <= sign_i;
            ctrl.class <= class_i;
            sreg.mant  <= man_i;
            ctrl.state <= S_PREPARE_F2I;
            ctrl.flags <= (others => '0');
          end if;

        when S_PREPARE_F2I => -- prepare float-to-integer conversion
        -- ------------------------------------------------------------
          -- if the exponent is small enough only S will be set, assuming the number is not 0
          -- (this also covers subnormal numbers, which are always smaller than 0.5)
          if (unsigned(ctrl.cnt) < 125) then -- less than 0.5
            sreg.int    <= (others => '0');
            sreg.mant   <= "001" & sreg.mant(sreg.mant'left downto 3);
            ctrl.under  <= '1'; -- this is an underflow!
            ctrl.cnt    <= (others => '0');
          elsif (unsigned(ctrl.cnt) = 125) then -- less than 0.5
            sreg.int    <= (others => '0');
            sreg.mant   <= "01" & sreg.mant(sreg.mant'left downto 2);
            ctrl.under  <= '1'; -- this is an underflow!
            ctrl.cnt    <= (others => '0');
          elsif (unsigned(ctrl.cnt) = 126) then -- num < 1.0 but num >= 0.5
            sreg.int    <= (others => '0');
            sreg.mant   <= '1' & sreg.mant(sreg.mant'left downto 1);
            sreg.ext_s  <= sreg.mant(0); -- keep the shifted-out LSB as sticky bit (otherwise 0.5+ulp looks like a tie)
            ctrl.under  <= '1'; -- as the number cannot be represented correctly it will be an underflow
            ctrl.cnt    <= (others => '0');
          else
            sreg.int    <= (others => '0');
            sreg.int(0) <= '1'; -- hidden one
            ctrl.cnt    <= std_ulogic_vector(unsigned(ctrl.cnt) - 127); -- remove bias to get raw number of left shifts
          end if;
          -- check terminal cases --
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          elsif ((ctrl.class(fp_class_neg_inf_c)  or ctrl.class(fp_class_pos_inf_c)  or
                  ctrl.class(fp_class_neg_zero_c) or ctrl.class(fp_class_pos_zero_c) or
                  ctrl.class(fp_class_snan_c)     or ctrl.class(fp_class_qnan_c)) = '1') then
            ctrl.state <= S_FINALIZE;
          else
            -- Trip: If the float exponent is to large to fit in an integer we are
            -- shifting the float mantissa out of the integer causing an overflow.
            -- We detect this when the exponent is larger than 127 + XLEN + 1.
            -- Catch: When the exponent is larger than XLEN + 1 set the overflow flag and go to the next stage.
            -- Note: We use 127 as that is an exponent of 0, XLEN for the integer width and + 1 for safety.
            -- In principle the +1 shouldn't be needed.
            if (unsigned(ctrl.cnt) > (127+32+1)) then
              ctrl.over <= '1';
              ctrl.state <= S_FINALIZE;
            else
              ctrl.state <= S_NORMALIZE_BUSY;
            end if;
          end if;

        when S_NORMALIZE_BUSY => -- running normalization cycle
        -- ------------------------------------------------------------
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          elsif (or_reduce_f(ctrl.cnt(ctrl.cnt'left-1 downto 0)) = '0') then -- if we are at the last step of a normal shift right update the G, R and S
            sreg.ext_g <= sreg.mant(sreg.mant'left);
            sreg.ext_r <= sreg.mant(sreg.mant'left-1);
            if (or_reduce_f(sreg.mant(sreg.mant'left-2 downto 0)) = '1') then
              sreg.ext_s <= '1'; -- sticky bit
            end if;
            if (ctrl.unsign = '0') then -- signed conversion
              ctrl.over <= ctrl.over or sreg.int(sreg.int'left); -- update overrun flag again to check for numerical overflow into sign bit
            end if;
            ctrl.state <= S_ROUND;
          else -- shift left
            ctrl.cnt  <= std_ulogic_vector(unsigned(ctrl.cnt) - 1);
            sreg.int  <= sreg.int(sreg.int'left-1 downto 0) & sreg.mant(sreg.mant'left);
            sreg.mant <= sreg.mant(sreg.mant'left-1 downto 0) & '0';
            ctrl.over <= ctrl.over or sreg.int(sreg.int'left);
            sreg.ext_g <= '0'; -- as we are shifting left these will always be 0
            sreg.ext_r <= '0'; -- as we are shifting left these will always be 0
            sreg.ext_s <= '0'; -- sticky bit
          end if;

        when S_ROUND => -- rounding cycle
        -- ------------------------------------------------------------
          ctrl.rounded <= ctrl.rounded or rnd_en;
          ctrl.over    <= ctrl.over or rnd_output(rnd_output'left); -- overflow after rounding
          ctrl.tmp     <= rnd_output(rnd_output'left-1 downto 0);
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          else
            ctrl.state      <= S_FINALIZE;
          end if;
          -- If after the round we get bits in the guard band
          -- the end result will be inexact as we are truncating away information
          ctrl.flags(fp_exc_nx_c) <= ctrl.flags(fp_exc_nx_c) or sreg.ext_g or sreg.ext_r or sreg.ext_s;

        when S_FINALIZE => -- check for corner cases and finalize result
        -- ------------------------------------------------------------
          -- per RISCV specification the resulting flags can only be: Not Valid (NV) and Not Exact (NX).
          -- "All floating-point conversion instructions set the Inexact exception flag if the rounded result differs from
          -- the operand value and the Invalid exception flag is not set."
          -- Both flags cannot be set concurrently.
          -- Overflow and Underflow flags are never set.
          -- "If the rounded result is not representable in the destination format, it is clipped to the nearest value and
          -- the invalid flag is set. Table 15 gives the range of valid inputs for FCVT.int.S and the behavior for invalid inputs."
          if (ctrl.unsign = '1') then -- unsigned conversion
            if (ctrl.class(fp_class_snan_c) = '1') or (ctrl.class(fp_class_qnan_c) = '1') or (ctrl.class(fp_class_pos_inf_c) = '1') or -- NaN or +inf
               ((ctrl.sign = '0') and (ctrl.over = '1')) then -- positive out-of-range
              ctrl.result <= x"ffffffff";
              ctrl.flags(fp_exc_nv_c) <= '1'; -- as we are saturating the result is also NV but never NX
              ctrl.flags(fp_exc_nx_c) <= '0';
            elsif (ctrl.class(fp_class_neg_inf_c) = '1') then -- -inf
              ctrl.result <= x"00000000";
              ctrl.flags(fp_exc_nv_c) <= '1'; -- as we are saturating the result is also NV but never NX
              ctrl.flags(fp_exc_nx_c) <= '0';
            elsif (ctrl.class(fp_class_neg_zero_c) = '1') or (ctrl.class(fp_class_pos_zero_c) = '1') then -- zero
              ctrl.result <= x"00000000";
            elsif (ctrl.under = '1') and (ctrl.tmp(0) = '0') then -- +/- underflow (includes subnormal numbers)
              ctrl.result <= x"00000000";
              -- if we had an underflow we are inexact
              ctrl.flags(fp_exc_nx_c) <= '1';
            elsif (ctrl.sign = '1') then -- negative out-of-range
              ctrl.result <= x"00000000";
              -- As we are saturating the result is also NV but never NX
              ctrl.flags(fp_exc_nv_c) <= '1';
              ctrl.flags(fp_exc_nx_c) <= '0';
            -- if underflow is set the number is too small, but the rounding mode can cause the LSB to be
            -- set and thus we still have a valid result
            else
              ctrl.result <= ctrl.tmp;
            end if;
          else -- signed conversion
            if (ctrl.class(fp_class_snan_c) = '1') or (ctrl.class(fp_class_qnan_c) = '1') then -- NaN
              -- Split up the potential causes for +MAX to better manage flags
              ctrl.result <= x"7fffffff";
              ctrl.flags(fp_exc_nv_c) <= '1'; -- if NAN the number is not-valid but never inexact
              ctrl.flags(fp_exc_nx_c) <= '0';
            elsif (ctrl.class(fp_class_pos_inf_c) = '1') then -- +inf
              ctrl.result <= x"7fffffff";
              ctrl.flags(fp_exc_nv_c) <= '1'; -- if INF the number is not-valid but never inexact
              ctrl.flags(fp_exc_nx_c) <= '0';
            elsif (ctrl.class(fp_class_neg_inf_c) = '1') then -- -inf
              ctrl.result <= x"80000000";
              ctrl.flags(fp_exc_nv_c) <= '1';
              ctrl.flags(fp_exc_nx_c) <= '0';
            elsif (ctrl.sign = '0') and (ctrl.over = '1') then -- positive out-of-range
              ctrl.result <= x"7fffffff";
              ctrl.flags(fp_exc_nv_c) <= '1'; -- if we had are out of range we are not-valid but never inexact
              ctrl.flags(fp_exc_nx_c) <= '0';
            elsif (ctrl.sign = '1') and (ctrl.over = '1') then -- negative out-of-range
              ctrl.result <= x"80000000";
              ctrl.flags(fp_exc_nv_c) <= '1'; -- if we had a negative out of range we are not valid but never inexact
              ctrl.flags(fp_exc_nx_c) <= '0';
            elsif (ctrl.class(fp_class_neg_zero_c) = '1') or (ctrl.class(fp_class_pos_zero_c) = '1') then -- zero
              ctrl.result <= x"00000000";
            elsif (ctrl.under = '1') and (ctrl.tmp(0) = '0') then -- underflow (includes subnormal numbers)
              -- if underflow is set the number is too small, but the rounding mode can cause the LSB to be
              -- set and thus we still have a valid result
              ctrl.result <= x"00000000";
              -- if we had an underflow we are inexact as we are still within the legal range
              ctrl.flags(fp_exc_nx_c) <= '1';
            else -- result is OK, make sign adaption
              -- if we rounded we are inexact, but need to remember if we had remainders in the guard bits
              ctrl.flags(fp_exc_nx_c) <= ctrl.flags(fp_exc_nx_c) or ctrl.rounded;
              if (ctrl.sign = '1') then
                ctrl.result <= std_ulogic_vector(0 - unsigned(ctrl.tmp)); -- abs()
              else
                ctrl.result <= ctrl.tmp;
              end if;
            end if;
          end if;
          done_o     <= not abort_i;
          ctrl.state <= S_IDLE;

        when others => -- undefined
        -- ------------------------------------------------------------
          ctrl.state <= S_IDLE;

      end case;
    end if;
  end process;

  -- result --
  result_o <= ctrl.result;

  -- exception flags --
  flags_o(fp_exc_nv_c) <= ctrl.flags(fp_exc_nv_c); -- invalid operation
  flags_o(fp_exc_dz_c) <= '0'; -- divide by zero - not possible here
  flags_o(fp_exc_of_c) <= '0'; -- overflow not possible as overflow is flagged as NV
  flags_o(fp_exc_uf_c) <= '0'; -- underflow is not possible as it will either be NV if out of range or inexact
  flags_o(fp_exc_nx_c) <= ctrl.flags(fp_exc_nx_c); -- inexact if result was rounded

  -- Rounding -------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  rounding_ctrl: process(rmode_i, sreg, sign_i)
  begin
    rnd_en  <= '0';
    rnd_sub <= '0';
    case rmode_i(2 downto 0) is
      when "000" => -- round to nearest, ties to even
        if (sreg.ext_g = '0') then
          rnd_en <= '0'; -- round down (do nothing)
        else
          if (sreg.ext_r = '0') and (sreg.ext_s = '0') then -- tie
            rnd_en <= sreg.int(0); -- round up if LSB of integer is set
          else
            rnd_en <= '1'; -- round up
          end if;
        end if;
        rnd_sub <= '0'; -- increment
      when "001" => -- round towards zero: no rounding -> just truncate
        rnd_en <= '0';
      when "010" => -- round down (towards -infinity)
        if (sign_i = '0') then -- if the number is positive truncate to round down towards -inf
          rnd_en <= '0';
        else -- if the number is negative and we have a remainder increment to round up towards -inf
          rnd_en  <= sreg.ext_g or sreg.ext_r or sreg.ext_s;
          rnd_sub <= '0'; -- increment magnitude
        end if;
      when "011" => -- round up (towards +infinity)
        if (sign_i = '1') then -- if the number is negative truncate to round down towards +inf
          rnd_en <= '0';
        else -- if the number is positive and we have a remainder increment to round up towards +inf
          rnd_en  <= sreg.ext_g or sreg.ext_r or sreg.ext_s;
          rnd_sub <= '0';
        end if;
      when "100" => -- round to nearest, ties to max magnitude
        if (sreg.ext_g = '0') then -- if the remainder is <0.5 (g = 0) we truncate
          rnd_en <= '0';
        else -- the remainder is >= 0.5 (g = 1) we round up
          rnd_en <= '1';
        end if;
        rnd_sub <= '0';
      when others => -- undefined
        rnd_en <= '0';
    end case;
  end process;

  -- increment/decrement --
  rounding_incdec: process(rnd_en, rnd_sub, sreg)
  begin
    if (rnd_en = '1') then
      if (rnd_sub = '0') then -- increment
        rnd_output <= std_ulogic_vector(unsigned('0' & sreg.int) + 1);
      else -- decrement
        rnd_output <= std_ulogic_vector(unsigned('0' & sreg.int) - 1);
      end if;
    else -- do nothing
      rnd_output <= '0' & sreg.int;
    end if;
  end process;

end architecture;
