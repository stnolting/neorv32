-- ================================================================================ --
-- NEORV32 FPU - Single-Precision Normalizer, Rounding and Int-to-Float Unit        --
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

entity neorv32_fpu_norm is
  port (
    -- control --
    clk_i   : in  std_ulogic;                     -- global clock, rising edge
    rstn_i  : in  std_ulogic;                     -- global reset, low-active, async
    start_i : in  std_ulogic;                     -- trigger operation
    abort_i : in  std_ulogic;                     -- abort current operation
    rmode_i : in  std_ulogic_vector(2 downto 0);  -- rounding mode
    funct_i : in  std_ulogic;                     -- operating mode (0=norm&round, 1=int-to-float)
    -- input --
    sign_i  : in  std_ulogic;                     -- sign
    exp_i   : in  std_ulogic_vector(9 downto 0);  -- extended exponent (signed, biased)
    man_i   : in  std_ulogic_vector(51 downto 0); -- extended mantissa
    int_i   : in  std_ulogic_vector(31 downto 0); -- integer input
    class_i : in  std_ulogic_vector(9 downto 0);  -- input number class
    flags_i : in  std_ulogic_vector(4 downto 0);  -- exception flags input
    -- output --
    res_o   : out std_ulogic_vector(31 downto 0); -- result
    flags_o : out std_ulogic_vector(4 downto 0);  -- exception flags output
    done_o  : out std_ulogic                      -- operation done
  );
end entity;

architecture neorv32_fpu_norm_rtl of neorv32_fpu_norm is

  -- rounding decision: increment mantissa? --
  function round_up_f(rm : std_ulogic_vector(2 downto 0); sign, lsb, g, s : std_ulogic) return std_ulogic is
  begin
    case rm is
      when "000"  => return g and (lsb or s); -- round to nearest, ties to even
      when "010"  => return sign and (g or s); -- round down (towards -infinity)
      when "011"  => return (not sign) and (g or s); -- round up (towards +infinity)
      when "100"  => return g; -- round to nearest, ties to max magnitude
      when others => return '0'; -- round towards zero (truncate) or undefined
    end case;
  end function;

  -- controller --
  type ctrl_engine_state_t is (S_IDLE, S_PREPARE_I2F, S_CHECK_I2F, S_PREPARE_NORM, S_NORMALIZE_BUSY, S_ROUND, S_CHECK, S_FINALIZE);
  type ctrl_t is record
    state   : ctrl_engine_state_t; -- current state
    norm_r  : std_ulogic; -- normalization round 0 or 1
    cnt     : std_ulogic_vector(9 downto 0); -- iteration counter/exponent (signed, biased)
    tiny    : std_ulogic; -- result is tiny (detected after rounding)
    res_sgn : std_ulogic;
    res_exp : std_ulogic_vector(7 downto 0);
    res_man : std_ulogic_vector(22 downto 0);
    class   : std_ulogic_vector(9 downto 0);
    flags   : std_ulogic_vector(4 downto 0);
  end record;
  signal ctrl : ctrl_t;

  -- normalization shift register --
  type sreg_t is record
    upper : std_ulogic_vector(31 downto 0);
    lower : std_ulogic_vector(22 downto 0);
    ext   : std_ulogic_vector(25 downto 0); -- [25] guard bit, [24:0] remaining bits (right shifts accumulate the sticky bit in [0])
  end record;
  signal sreg : sreg_t;
  signal shift_r, shift_l : std_ulogic; -- shift direction

  -- rounding unit --
  signal rnd_en     : std_ulogic; -- enable rounding 23-bit precision
  signal rnd_en24   : std_ulogic; -- enable rounding 24-bit precision
  signal rnd_output : std_ulogic_vector(24 downto 0); -- mantissa size + hidden one + 1

begin

  -- Control Engine -------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  ctrl_engine: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      ctrl.state   <= S_IDLE;
      ctrl.norm_r  <= '0';
      ctrl.cnt     <= (others => '0');
      ctrl.tiny    <= '0';
      ctrl.res_sgn <= '0';
      ctrl.res_exp <= (others => '0');
      ctrl.res_man <= (others => '0');
      ctrl.class   <= (others => '0');
      ctrl.flags   <= (others => '0');
      sreg.upper   <= (others => '0');
      sreg.lower   <= (others => '0');
      sreg.ext     <= (others => '0');
      done_o       <= '0';
    elsif rising_edge(clk_i) then
      done_o <= '0';
      case ctrl.state is

        when S_IDLE => -- wait for operation trigger
        -- ------------------------------------------------------------
          ctrl.norm_r <= '0'; -- start with first normalization
          ctrl.tiny   <= '0';
          if (start_i = '1') then
            ctrl.cnt     <= exp_i;
            ctrl.res_sgn <= sign_i;
            ctrl.class   <= class_i;
            ctrl.flags   <= flags_i;
            if (funct_i = '0') then -- float -> float
              ctrl.state <= S_PREPARE_NORM;
            else -- integer -> float
              ctrl.state <= S_PREPARE_I2F;
            end if;
          end if;

        when S_PREPARE_I2F => -- prepare integer-to-float conversion
        -- ------------------------------------------------------------
          sreg.upper <= int_i;
          sreg.lower <= (others => '0');
          sreg.ext   <= (others => '0');
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          else
            ctrl.state <= S_CHECK_I2F;
          end if;

        when S_CHECK_I2F => -- check if converting zero
        -- ------------------------------------------------------------
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          elsif (or_reduce_f(sreg.upper) = '0') then -- all zero including hidden bit
            ctrl.class(fp_class_pos_zero_c) <= '1';
            ctrl.state <= S_FINALIZE;
          else
            ctrl.state <= S_NORMALIZE_BUSY;
          end if;

        when S_PREPARE_NORM => -- prepare "normal" normalization & rounding
        -- ------------------------------------------------------------
          sreg.upper(31 downto 3) <= (others => '0');
          sreg.upper(2 downto 0)  <= man_i(51 downto 49);
          sreg.lower <= man_i(48 downto 26);
          sreg.ext   <= man_i(25 downto 0);
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          elsif ((ctrl.class(fp_class_snan_c)     or ctrl.class(fp_class_qnan_c)     or -- NaN
                  ctrl.class(fp_class_neg_zero_c) or ctrl.class(fp_class_pos_zero_c) or -- zero
                  ctrl.class(fp_class_neg_inf_c)  or ctrl.class(fp_class_pos_inf_c)  or -- infinity
                  ctrl.flags(fp_exc_nv_c)) = '1') then -- invalid
            ctrl.state <= S_FINALIZE;
          -- The normalizer only checks the class of the inputs and not the result.
          -- Check whether adder result is 0.0 which can happen if eg. 1.0 - 1.0.
          -- The all-zero shift register generates a zero result (exponent field = 0).
          -- Do not change sign as that should be the right sign from the add/sub.
          elsif (or_reduce_f(man_i) = '0') then
            ctrl.state <= S_FINALIZE;
          else
            ctrl.state <= S_NORMALIZE_BUSY;
          end if;

        when S_NORMALIZE_BUSY => -- running normalization cycle
        -- ------------------------------------------------------------
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          elsif (shift_r = '1') then -- shift right (mantissa overflow or denormalization)
            ctrl.cnt   <= std_ulogic_vector(unsigned(ctrl.cnt) + 1);
            sreg.upper <= '0' & sreg.upper(sreg.upper'left downto 1);
            sreg.lower <= sreg.upper(0) & sreg.lower(sreg.lower'left downto 1);
            sreg.ext   <= sreg.lower(0) & sreg.ext(sreg.ext'left downto 2) & (sreg.ext(1) or sreg.ext(0)); -- sticky bit
          elsif (shift_l = '1') then -- shift left
            ctrl.cnt   <= std_ulogic_vector(unsigned(ctrl.cnt) - 1);
            sreg.upper <= sreg.upper(sreg.upper'left-1 downto 0) & sreg.lower(sreg.lower'left);
            sreg.lower <= sreg.lower(sreg.lower'left-1 downto 0) & sreg.ext(sreg.ext'left);
            sreg.ext   <= sreg.ext(sreg.ext'left-1 downto 0) & '0';
          else -- normalized or minimal exponent reached (subnormal)
            ctrl.norm_r <= '1';
            if (ctrl.norm_r = '0') then -- first normalization cycle done
              ctrl.state <= S_ROUND;
            else -- second normalization cycle done
              ctrl.state <= S_CHECK;
            end if;
          end if;

        when S_ROUND => -- rounding cycle (after first normalization)
        -- ------------------------------------------------------------
          -- Tininess is detected after rounding: a subnormal result is not tiny if the result rounded to
          -- 24-bit precision (unbounded exponent range) already reaches the minimal normal number.
          ctrl.tiny <= (not sreg.upper(0)) and (not (and_reduce_f(sreg.lower) and sreg.ext(sreg.ext'left) and rnd_en24));
          -- If after the first shift we get a bit in any of the guard bits then independent of rounding mode
          -- the end result will be inexact as we are truncating away information
          ctrl.flags(fp_exc_nx_c) <= or_reduce_f(sreg.ext);
          sreg.upper(31 downto 2) <= (others => '0');
          sreg.upper(1 downto 0)  <= rnd_output(24 downto 23);
          sreg.lower <= rnd_output(22 downto 0);
          sreg.ext   <= (others => '0');
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          else
            ctrl.state <= S_NORMALIZE_BUSY;
          end if;

        when S_CHECK => -- check for overflow/underflow
        -- ------------------------------------------------------------
          if (ctrl.cnt(ctrl.cnt'left) = '0') and ((ctrl.cnt(8) = '1') or (and_reduce_f(ctrl.cnt(7 downto 0)) = '1')) then -- overflow
            ctrl.flags(fp_exc_of_c) <= '1';
            -- As is defined in '754, under default exception handling, overflow is
            -- only signalled when the result is large and inexact. In such a case,
            -- both the overflow and inexact flags are raised.
            ctrl.flags(fp_exc_nx_c) <= '1';
          elsif (ctrl.tiny = '1') and (ctrl.flags(fp_exc_nx_c) = '1') then -- underflow
            -- As is defined in '754, under default exception handling, underflow is
            -- only signalled when the result is tiny and inexact. In such a case,
            -- both the underflow and inexact flags are raised.
            ctrl.flags(fp_exc_uf_c) <= '1';
          end if;
          if (abort_i = '1') then
            ctrl.state <= S_IDLE;
          else
            ctrl.state <= S_FINALIZE;
          end if;

        when S_FINALIZE => -- result finalization
        -- ------------------------------------------------------------
          -- generate result word (the ORDER of checks is important here!) --
          if (ctrl.class(fp_class_snan_c) = '1') or (ctrl.class(fp_class_qnan_c) = '1') then -- sNaN / qNaN
            ctrl.res_sgn <= fp_single_qnan_c(31);
            ctrl.res_exp <= fp_single_qnan_c(30 downto 23);
            ctrl.res_man <= fp_single_qnan_c(22 downto 0);
          elsif (ctrl.class(fp_class_neg_inf_c) = '1') or (ctrl.class(fp_class_pos_inf_c) = '1') then -- infinity
            ctrl.res_sgn <= ctrl.class(fp_class_neg_inf_c);
            ctrl.res_exp <= fp_single_pos_inf_c(30 downto 23);
            ctrl.res_man <= fp_single_pos_inf_c(22 downto 0);
          elsif (ctrl.flags(fp_exc_of_c) = '1') then -- overflow
            -- if rounding mode is towards 0 we cannot generate an infinity instead we need to generate +/-MAX
            -- if rounding mode is towards -inf we cannot generate a positive infinity instead we need to generate +MAX
            -- if rounding mode is towards +inf we cannot generate a negative infinity instead we need to generate -MAX
            if (rmode_i = "001") or ((rmode_i = "010") and (ctrl.res_sgn = '0')) or ((rmode_i = "011") and (ctrl.res_sgn = '1')) then
              ctrl.res_exp <= fp_single_pos_max_c(30 downto 23); -- keep original sign
              ctrl.res_man <= fp_single_pos_max_c(22 downto 0);
            else
              ctrl.res_exp <= fp_single_pos_inf_c(30 downto 23); -- keep original sign
              ctrl.res_man <= fp_single_pos_inf_c(22 downto 0);
            end if;
          elsif (ctrl.class(fp_class_neg_zero_c) = '1') or (ctrl.class(fp_class_pos_zero_c) = '1') then -- zero
            ctrl.res_sgn <= ctrl.class(fp_class_neg_zero_c);
            ctrl.res_exp <= fp_single_pos_zero_c(30 downto 23);
            ctrl.res_man <= fp_single_pos_zero_c(22 downto 0);
          else -- finite result: normal number if the hidden one is set, otherwise subnormal number or zero
            if (sreg.upper(0) = '1') then
              ctrl.res_exp <= ctrl.cnt(7 downto 0);
            else
              ctrl.res_exp <= (others => '0');
            end if;
            ctrl.res_man <= sreg.lower;
          end if;
          -- generate exception flags --
          ctrl.flags(fp_exc_nv_c) <= ctrl.flags(fp_exc_nv_c) or ctrl.class(fp_class_snan_c); -- invalid if input is SIGNALING NaN
          -- processing done --
          done_o     <= not abort_i;
          ctrl.state <= S_IDLE;

        when others => -- undefined
        -- ------------------------------------------------------------
          ctrl.state <= S_IDLE;

      end case;
    end if;
  end process;

  -- shift right: exponent below minimum (denormalized) or mantissa overflow (value >= 2.0) --
  shift_r <= '1' when (ctrl.cnt(ctrl.cnt'left) = '1') or (or_reduce_f(ctrl.cnt) = '0') or
                      (or_reduce_f(sreg.upper(sreg.upper'left downto 1)) = '1') else '0';

  -- shift left: not normalized yet (hidden one not set) but minimal exponent not reached yet --
  shift_l <= '1' when (shift_r = '0') and (sreg.upper(0) = '0') and (ctrl.cnt /= "0000000001") else '0';

  -- result --
  res_o <= ctrl.res_sgn & ctrl.res_exp & ctrl.res_man;

  -- exception flags --
  flags_o(fp_exc_nv_c) <= ctrl.flags(fp_exc_nv_c); -- invalid operation
  flags_o(fp_exc_dz_c) <= ctrl.flags(fp_exc_dz_c); -- divide by zero
  flags_o(fp_exc_of_c) <= ctrl.flags(fp_exc_of_c); -- overflow
  flags_o(fp_exc_uf_c) <= ctrl.flags(fp_exc_uf_c); -- underflow
  flags_o(fp_exc_nx_c) <= ctrl.flags(fp_exc_nx_c); -- inexact

  -- Rounding -------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------

  -- round up decision for the actual result --
  rnd_en <= round_up_f(rmode_i, ctrl.res_sgn, sreg.lower(0), sreg.ext(sreg.ext'left), or_reduce_f(sreg.ext(sreg.ext'left-1 downto 0)));

  -- round up decision for 24-bit precision --
  rnd_en24 <= round_up_f(rmode_i, ctrl.res_sgn, sreg.ext(sreg.ext'left), sreg.ext(sreg.ext'left-1), or_reduce_f(sreg.ext(sreg.ext'left-2 downto 0)));

  -- increment --
  rounding_incdec: process(rnd_en, sreg)
    variable tmp_v : std_ulogic_vector(24 downto 0);
  begin
    tmp_v := '0' & sreg.upper(0) & sreg.lower;
    if (rnd_en = '1') then -- increment
      rnd_output <= std_ulogic_vector(unsigned(tmp_v) + 1);
    else -- do nothing
      rnd_output <= tmp_v;
    end if;
  end process;

end architecture;
