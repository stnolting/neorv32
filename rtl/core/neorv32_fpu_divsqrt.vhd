-- ================================================================================ --
-- NEORV32 FPU - Single-Precision Division/Square Root Unit                         --
-- -------------------------------------------------------------------------------- --
-- Shared bit-serial restoring unit for FDIV and FSQRT.                             --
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

entity neorv32_fpu_divsqrt is
  port (
    -- control --
    clk_i       : in  std_ulogic;                     -- global clock, rising edge
    rstn_i      : in  std_ulogic;                     -- global reset, low-active, async
    start_i     : in  std_ulogic;                     -- trigger operation
    abort_i     : in  std_ulogic;                     -- abort current operation
    sqrt_i      : in  std_ulogic;                     -- operation select: 0 = FDIV, 1 = FSQRT
    -- input --
    rs1_i       : in  std_ulogic_vector(31 downto 0); -- source 1 (dividend / radicand)
    rs2_i       : in  std_ulogic_vector(31 downto 0); -- source 2 (divisor, unused by FSQRT)
    rs1_class_i : in  std_ulogic_vector(9 downto 0);  -- class of source 1
    rs2_class_i : in  std_ulogic_vector(9 downto 0);  -- class of source 2
    -- output --
    sign_o      : out std_ulogic;                     -- result sign
    exp_o       : out std_ulogic_vector(9 downto 0);  -- extended exponent (signed, biased)
    man_o       : out std_ulogic_vector(51 downto 0); -- extended mantissa
    class_o     : out std_ulogic_vector(9 downto 0);  -- result class (special cases only)
    flags_o     : out std_ulogic_vector(4 downto 0);  -- exception flags
    done_o      : out std_ulogic                      -- operation done
  );
end entity;

architecture neorv32_fpu_divsqrt_rtl of neorv32_fpu_divsqrt is

  -- effective biased exponent: zero and subnormal numbers use the minimal exponent --
  function exp_eff_f(e : std_ulogic_vector(7 downto 0)) return std_ulogic_vector is
  begin
    return e(7 downto 1) & (e(0) or (not or_reduce_f(e(7 downto 1))));
  end function;

  -- helpers --
  signal opx     : std_ulogic_vector(28 downto 0); -- minuend
  signal opy     : std_ulogic_vector(28 downto 0); -- subtrahend
  signal diff    : std_ulogic_vector(29 downto 0); -- difference
  signal ge      : std_ulogic;                     -- minuend >= subtrahend
  signal rem_nxt : std_ulogic_vector(28 downto 0); -- new remainder
  signal class   : std_ulogic_vector(9 downto 0);  -- result classification
  signal flags   : std_ulogic_vector(4 downto 0);  -- exception flags

  -- division/square root unit --
  type state_t is (S_IDLE, S_NORMALIZE, S_ITERATE);
  type dsq_t is record
    state : state_t;
    done  : std_ulogic;
    opa   : std_ulogic_vector(23 downto 0); -- mantissa A (dividend or radicand), normalized
    opb   : std_ulogic_vector(25 downto 0); -- mantissa B (divisor) or shifting radicand
    exp_a : std_ulogic_vector(9 downto 0);  -- exponent A (signed), result exponent after setup
    exp_b : std_ulogic_vector(9 downto 0);  -- exponent B (signed)
    rmn   : std_ulogic_vector(27 downto 0); -- remainder
    quot  : std_ulogic_vector(25 downto 0); -- q0 + 25 fraction bits
    cnt   : std_ulogic_vector(4 downto 0);  -- remaining iterations
  end record;
  signal dsq : dsq_t;

begin

  -- Result Class and Exceptions ------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  classify: process(rs1_i, rs2_i, rs1_class_i, rs2_class_i, sqrt_i)
    variable a_zero_v, a_inf_v, a_snan_v, a_qnan_v, a_sgn_v : std_ulogic;
    variable b_zero_v, b_inf_v, b_snan_v, b_qnan_v, b_sgn_v : std_ulogic;
    variable inv_v, nan_v, inf_v, zero_v, dz_v, sgn_v       : std_ulogic;
  begin
    -- operand A: rs1 --
    a_zero_v := rs1_class_i(fp_class_pos_zero_c) or rs1_class_i(fp_class_neg_zero_c);
    a_inf_v  := rs1_class_i(fp_class_pos_inf_c)  or rs1_class_i(fp_class_neg_inf_c);
    a_snan_v := rs1_class_i(fp_class_snan_c);
    a_qnan_v := rs1_class_i(fp_class_qnan_c);
    a_sgn_v  := rs1_i(31);

    -- operand B: rs2 --
    b_zero_v := (rs2_class_i(fp_class_pos_zero_c) or rs2_class_i(fp_class_neg_zero_c)) and (not sqrt_i);
    b_inf_v  := (rs2_class_i(fp_class_pos_inf_c)  or rs2_class_i(fp_class_neg_inf_c))  and (not sqrt_i);
    b_snan_v := rs2_class_i(fp_class_snan_c) and (not sqrt_i);
    b_qnan_v := rs2_class_i(fp_class_qnan_c) and (not sqrt_i);
    b_sgn_v  := rs2_i(31) and (not sqrt_i);

    if (sqrt_i = '0') then -- FDIV
      -- invalid: any sNaN, inf / inf, zero / zero --
      inv_v  := a_snan_v or b_snan_v or (a_inf_v and b_inf_v) or (a_zero_v and b_zero_v);
      nan_v  := a_qnan_v or b_qnan_v or inv_v;
      inf_v  := (a_inf_v or b_zero_v) and (not nan_v); -- inf / x or x / zero
      zero_v := (a_zero_v or b_inf_v) and (not nan_v); -- zero / x or x / inf
      dz_v   := b_zero_v and (not a_inf_v) and (not nan_v); -- finite non-zero / zero
      sgn_v  := a_sgn_v xor b_sgn_v;
    else -- FSQRT
      -- invalid: sNaN or any negative number except -0 (a qNaN is not invalid) --
      inv_v  := a_snan_v or (a_sgn_v and (not a_zero_v) and (not a_qnan_v));
      nan_v  := a_qnan_v or inv_v;
      inf_v  := a_inf_v and (not nan_v); -- sqrt(+inf) = +inf
      zero_v := a_zero_v; -- sqrt(+/-0) = +/-0
      dz_v   := '0';
      sgn_v  := a_sgn_v;
    end if;

    -- class results --
    class(fp_class_neg_inf_c)    <= inf_v  and sgn_v;
    class(fp_class_pos_inf_c)    <= inf_v  and (not sgn_v);
    class(fp_class_neg_zero_c)   <= zero_v and sgn_v;
    class(fp_class_pos_zero_c)   <= zero_v and (not sgn_v);
    class(fp_class_snan_c)       <= a_snan_v or b_snan_v; -- any input is sNaN
    class(fp_class_qnan_c)       <= nan_v;
    class(fp_class_neg_norm_c)   <= '0';
    class(fp_class_pos_norm_c)   <= '0';
    class(fp_class_neg_denorm_c) <= '0';
    class(fp_class_pos_denorm_c) <= '0';

    -- exception flags --
    flags(fp_exc_nv_c) <= inv_v;
    flags(fp_exc_dz_c) <= dz_v;
    flags(fp_exc_of_c) <= '0'; -- generated by normalizer
    flags(fp_exc_uf_c) <= '0'; -- generated by normalizer
    flags(fp_exc_nx_c) <= '0'; -- generated by normalizer
  end process;

  -- Shared Subtractor ----------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  opx     <= ('0' & dsq.rmn) when (sqrt_i = '0') else (dsq.rmn(26 downto 0) & dsq.opb(25 downto 24));
  opy     <= ("00000" & dsq.opb(23 downto 0)) when (sqrt_i = '0') else ('0' & dsq.quot(25 downto 0) & "01");
  diff    <= std_ulogic_vector(unsigned('0' & opx) - unsigned('0' & opy));
  ge      <= not diff(29); -- opx >= opy
  rem_nxt <= diff(28 downto 0) when (ge = '1') else opx; -- "restoring"

  -- Processing Engine ----------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  arbiter: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      dsq.state <= S_IDLE;
      dsq.done  <= '0';
      dsq.opa   <= (others => '0');
      dsq.opb   <= (others => '0');
      dsq.exp_a <= (others => '0');
      dsq.exp_b <= (others => '0');
      dsq.rmn   <= (others => '0');
      dsq.quot  <= (others => '0');
      dsq.cnt   <= (others => '0');
    elsif rising_edge(clk_i) then
      dsq.done <= '0';
      case dsq.state is

        when S_IDLE => -- wait for operation trigger
        -- ------------------------------------------------------------
          dsq.opa   <= or_reduce_f(rs1_i(30 downto 23)) & rs1_i(22 downto 0);
          dsq.opb   <= "00" & or_reduce_f(rs2_i(30 downto 23)) & rs2_i(22 downto 0);
          dsq.exp_a <= "00" & exp_eff_f(rs1_i(30 downto 23));
          dsq.exp_b <= "00" & exp_eff_f(rs2_i(30 downto 23));
          if (start_i = '1') then
            if (or_reduce_f(class) = '1') then -- NaN/infinity/zero: no iteration required
              dsq.done  <= '1';
              dsq.state <= S_IDLE;
            else
              dsq.state <= S_NORMALIZE;
            end if;
          end if;

        when S_NORMALIZE => -- normalize subnormal operands, then set up the iteration
        -- ------------------------------------------------------------
          if (abort_i = '1') then
            dsq.state <= S_IDLE;
          elsif (dsq.opa(23) = '0') or (((not sqrt_i) and (not dsq.opb(23))) = '1') then -- normalization required?
            if (dsq.opa(23) = '0') then
              dsq.opa   <= dsq.opa(22 downto 0) & '0';
              dsq.exp_a <= std_ulogic_vector(signed(dsq.exp_a) - 1);
            end if;
            if (((not sqrt_i) and (not dsq.opb(23))) = '1') then
              dsq.opb(23 downto 0) <= dsq.opb(22 downto 0) & '0';
              dsq.exp_b            <= std_ulogic_vector(signed(dsq.exp_b) - 1);
            end if;
          else -- both operands are normalized (hidden bit is set)
            dsq.quot <= (others => '0');
            dsq.cnt  <= "11001"; -- 26 iterations
            dsq.state <= S_ITERATE;
            if (sqrt_i = '0') then -- FDIV: remainder = dividend, result exponent = exp_a-exp_b+bias
              dsq.rmn <= "0000" & dsq.opa;
              dsq.exp_a <= std_ulogic_vector(signed(dsq.exp_a) - signed(dsq.exp_b) + 127);
            else -- SQRT: radicand = mantissa (x2 if the unbiased exponent is odd), result exponent = (exp_a+bias)/2
              dsq.rmn <= (others => '0');
              if (dsq.exp_a(0) = '0') then -- unbiased exponent is odd
                dsq.opb <= dsq.opa & "00";
              else
                dsq.opb <= '0' & dsq.opa & '0';
              end if;
              dsq.exp_a <= std_ulogic_vector(shift_right(signed(dsq.exp_a) + 127, 1));
            end if;
          end if;

        when S_ITERATE => -- one result bit per cycle
        -- ------------------------------------------------------------
          dsq.quot <= dsq.quot(24 downto 0) & ge;
          if (sqrt_i = '0') then
            dsq.rmn <= rem_nxt(26 downto 0) & '0';
          else
            dsq.rmn <= rem_nxt(27 downto 0);
            dsq.opb <= dsq.opb(23 downto 0) & "00"; -- next radicand pair
          end if;
          dsq.cnt <= std_ulogic_vector(unsigned(dsq.cnt) - 1);
          if (abort_i = '1') or (or_reduce_f(dsq.cnt) = '0') then -- last iteration
            dsq.done  <= not abort_i;
            dsq.state <= S_IDLE;
          end if;

        when others => -- undefined
        -- ------------------------------------------------------------
          dsq.state <= S_IDLE;

      end case;
    end if;
  end process;

  -- output --
  sign_o  <= rs1_i(31) xor (rs2_i(31) and (not sqrt_i)); -- result sign of finite results (FSQRT: always positive)
  exp_o   <= dsq.exp_a;
  man_o   <= "00" & dsq.quot & '0' & replicate_f('0', 22) & or_reduce_f(dsq.rmn);
  class_o <= class;
  flags_o <= flags;
  done_o  <= dsq.done;

end architecture;
