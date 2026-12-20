-- ================================================================================ --
-- NEORV32 FPU - Single-Precision Fused Multiply-Add Unit                           --
-- -------------------------------------------------------------------------------- --
-- Computes (a * b) + c with an exact not-rounded 48-bit product:                   --
-- * FADD/FSUB:         (rs1 * 1.0) +/- rs2                                         --
-- * FMUL:              (rs1 * rs2) +/- 0                                           --
-- * F[N]MADD/F[N]MSUB: +/-(rs1 * rs2) +/- rs3                                      --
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

entity neorv32_fpu_fma is
  port (
    -- control --
    clk_i     : in  std_ulogic;                     -- global clock, rising edge
    rstn_i    : in  std_ulogic;                     -- global reset, low-active, async
    start_i   : in  std_ulogic;                     -- trigger operation
    abort_i   : in  std_ulogic;                     -- abort current operation
    rmode_i   : in  std_ulogic_vector(2 downto 0);  -- rounding mode
    addsub_i  : in  std_ulogic;                     -- FADD/FSUB operation (b = 1.0, c = rs2)
    fused_i   : in  std_ulogic;                     -- F[N]MADD/F[N]MSUB operation (c = rs3)
    neg_p_i   : in  std_ulogic;                     -- negate product
    neg_c_i   : in  std_ulogic;                     -- negate addend
    -- input --
    rs1_i     : in  std_ulogic_vector(31 downto 0); -- source 1
    rs2_i     : in  std_ulogic_vector(31 downto 0); -- source 2
    rs3_i     : in  std_ulogic_vector(31 downto 0); -- source 3
    rs1_cls_i : in  std_ulogic_vector(9 downto 0);  -- class of source 1
    rs2_cls_i : in  std_ulogic_vector(9 downto 0);  -- class of source 2
    rs3_cls_i : in  std_ulogic_vector(9 downto 0);  -- class of source 3
    -- output --
    sign_o    : out std_ulogic;                     -- result sign
    exp_o     : out std_ulogic_vector(9 downto 0);  -- extended exponent (signed, biased)
    man_o     : out std_ulogic_vector(51 downto 0); -- extended mantissa
    cls_o     : out std_ulogic_vector(9 downto 0);  -- result class (special cases only)
    flags_o   : out std_ulogic_vector(4 downto 0);  -- exception flags
    done_o    : out std_ulogic                      -- operation done
  );
end entity;

architecture neorv32_fpu_fma_rtl of neorv32_fpu_fma is

  -- effective biased exponent: zero and subnormal numbers use the minimal exponent --
  function exp_eff_f(e : std_ulogic_vector(7 downto 0)) return std_ulogic_vector is
  begin
    return e(7 downto 1) & (e(0) or (not or_reduce_f(e(7 downto 1))));
  end function;

  -- mantissa including hidden bit (hidden bit is zero for zero and subnormal numbers) --
  function man_f(x : std_ulogic_vector(31 downto 0)) return std_ulogic_vector is
  begin
    return or_reduce_f(x(30 downto 23)) & x(22 downto 0);
  end function;

  -- arbiter --
  type state_t is (S_IDLE, S_MULTIPLY, S_PREPARE, S_ALIGN, S_ADD, S_SIGN);
  signal state : state_t;

  -- operands --
  signal opa     : std_ulogic_vector(23 downto 0); -- mantissa A plus hidden bit
  signal opb     : std_ulogic_vector(23 downto 0); -- mantissa B plus hidden bit (1.0 for FADD/FSUB)
  signal addend  : std_ulogic_vector(47 downto 0); -- mantissa C plus hidden bit in product format (zero for FMUL)
  signal product : std_ulogic_vector(47 downto 0); -- exact product
  signal sign_b  : std_ulogic; -- sign of operand B
  signal sign_p  : std_ulogic; -- sign of product
  signal sign_ad : std_ulogic; -- sign of addend
  signal eff_sub : std_ulogic; -- effective subtraction

  -- exponents (biased) --
  signal exp_b    : std_ulogic_vector(7 downto 0); -- effective exponent of operand B
  signal exp_ad   : std_ulogic_vector(7 downto 0); -- effective exponent of addend
  signal exp_ads  : std_ulogic_vector(9 downto 0); -- addend exponent (signed)
  signal exp_sum  : std_ulogic_vector(8 downto 0); -- sum of effective exponents of A and B
  signal exp_p    : std_ulogic_vector(9 downto 0); -- product exponent (signed)
  signal p_zero   : std_ulogic; -- product is zero

  -- exponent pre-computation, stage A (valid in S_MULTIPLY) --
  signal d_pa  : std_ulogic_vector(9 downto 0);
  signal d_ap  : std_ulogic_vector(9 downto 0);
  signal exp_q : std_ulogic_vector(9 downto 0); -- registered product exponent
  signal p_nz  : std_ulogic;                    -- product is non-zero
  signal c_nz  : std_ulogic;                    -- addend is non-zero

  -- exponent pre-computation, stage B (valid in S_PREPARE and later) --
  signal p_ge_ad  : std_ulogic;                    -- product exponent >= addend exponent
  signal exp_sel  : std_ulogic_vector(9 downto 0); -- exponent of the operand with the larger exponent
  signal exp_diff : std_ulogic_vector(8 downto 0); -- absolute exponent difference
  signal small_nz : std_ulogic;                    -- operand to be aligned is non-zero

  -- alignment of operand with smaller exponent --
  signal sum       : std_ulogic_vector(52 downto 0);
  signal large_sel : std_ulogic_vector(47 downto 0);
  signal small_sel : std_ulogic_vector(47 downto 0);
  signal sreg      : std_ulogic_vector(47 downto 0);
  signal sreg_g    : std_ulogic;
  signal sreg_r    : std_ulogic;
  signal sreg_s    : std_ulogic;
  signal large_x   : std_ulogic_vector(50 downto 0); -- larger exponent operand + GRS
  signal sreg_x    : std_ulogic_vector(50 downto 0); -- aligned operand + GRS
  signal cnt       : std_ulogic_vector(5 downto 0);  -- remaining alignment shifts

  -- adder stage --
  signal add_stage : std_ulogic_vector(51 downto 0); -- sum/difference incl. carry/sign + GRS bits

  -- result --
  signal res_sign : std_ulogic;
  signal res_cls  : std_ulogic_vector(9 downto 0);
  signal flags    : std_ulogic_vector(4 downto 0);

begin

  -- Operation Control ----------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  arbiter: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      state  <= S_IDLE;
      done_o <= '0';
    elsif rising_edge(clk_i) then
      done_o <= '0'; -- default
      case state is

        when S_IDLE => -- wait for operation trigger
          if (start_i = '1') then
            state <= S_MULTIPLY;
          end if;

        when S_MULTIPLY => -- wait for multiplier / exponent pre-computation
          if (abort_i = '1') then
            state <= S_IDLE;
          else
            state <= S_PREPARE;
          end if;

        when S_PREPARE => -- load alignment register
          if (abort_i = '1') then
            state <= S_IDLE;
          else
            state <= S_ALIGN;
          end if;

        when S_ALIGN => -- shift right until radix points are aligned
          if (abort_i = '1') then
            state <= S_IDLE;
          elsif (or_reduce_f(cnt) = '0') then
            state <= S_ADD;
          end if;

        when S_ADD => -- actual addition/subtraction
          if (abort_i = '1') then
            state <= S_IDLE;
          else
            state <= S_SIGN;
          end if;

        when S_SIGN => -- result sign / magnitude correction
          done_o <= '1';
          state  <= S_IDLE;

        when others => -- undefined
          state <= S_IDLE;

      end case;
    end if;
  end process;

  -- Operands -------------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  -- mantissas --
  opa    <= man_f(rs1_i);
  opb    <= x"800000" when (addsub_i = '1') else man_f(rs2_i); -- b=1.0 for FADD/FSUB
  addend <= ('0' & man_f(rs3_i) & replicate_f('0', 23)) when (fused_i  = '1') else
            ('0' & man_f(rs2_i) & replicate_f('0', 23)) when (addsub_i = '1') else (others => '0'); -- FMUL: c=0

  -- signs --
  sign_b  <= '0' when (addsub_i = '1') else rs2_i(31);
  sign_p  <= rs1_i(31) xor sign_b xor neg_p_i;
  sign_ad <= (rs3_i(31) xor neg_c_i) when (fused_i = '1') else (rs2_i(31) xor neg_c_i) when (addsub_i = '1') else sign_p;
  eff_sub <= sign_p xor sign_ad;

  -- effective exponents --
  exp_b   <= "01111111" when (addsub_i = '1') else exp_eff_f(rs2_i(30 downto 23));
  exp_ad  <= exp_eff_f(rs3_i(30 downto 23)) when (fused_i  = '1') else
             exp_eff_f(rs2_i(30 downto 23)) when (addsub_i = '1') else "00000001"; -- FMUL: c=0
  exp_ads <= "00" & exp_ad;
  exp_sum <= std_ulogic_vector(unsigned('0' & exp_eff_f(rs1_i(30 downto 23))) + unsigned('0' & exp_b));

  -- product exponent (signed, biased) --
  p_zero <= '1' when (or_reduce_f(opa) = '0') or (or_reduce_f(opb) = '0') else '0';
  exp_p  <= std_ulogic_vector(to_signed(-127, 10)) when (p_zero = '1') else std_ulogic_vector(unsigned('0' & exp_sum) - 127);

  -- Exponent Pre-Computation ---------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  exp_stage: process(clk_i)
  begin
    if rising_edge(clk_i) then
      exp_q <= exp_p;
      p_nz  <= not p_zero;
      c_nz  <= or_reduce_f(addend);
      if (d_pa(9) = '0') then -- product exponent >= addend exponent
        p_ge_ad  <= '1';
        exp_diff <= d_pa(8 downto 0);
        exp_sel  <= exp_q;
        small_nz <= c_nz; -- addend is shifted
      else
        p_ge_ad  <= '0';
        exp_diff <= d_ap(8 downto 0);
        exp_sel  <= exp_ads;
        small_nz <= p_nz; -- product is shifted
      end if;
    end if;
  end process;

  -- find larger exponent --
  d_pa <= std_ulogic_vector(signed(exp_q) - signed(exp_ads));
  d_ap <= std_ulogic_vector(signed(exp_ads) - signed(exp_q));

  -- operand with the larger exponent is kept; the other one is aligned --
  large_sel <= product when (p_ge_ad = '1') else addend;
  small_sel <= addend  when (p_ge_ad = '1') else product;

  -- operands including guard, round and sticky bits --
  large_x <= large_sel & "000";
  sreg_x  <= sreg & sreg_g & sreg_r & sreg_s;

  -- Multiplier Core ------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  multiplier_inst: entity neorv32.neorv32_prim_mul
  generic map (
    DWIDTH   => 24, -- operand width
    NUM_REGS => 1   -- number of multiplier register stages
  )
  port map (
    -- global control --
    clk_i  => clk_i,   -- clock, rising edge
    -- data path --
    en_i   => start_i, -- enable input operand registers
    opa_i  => opa,     -- operand A
    opas_i => '0',     -- operand A is a signed number
    opb_i  => opb,     -- operand B
    opbs_i => '0',     -- operand B is a signed number
    res_o  => product  -- resulting product
  );

  -- Alignment and Addition -----------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  align_add: process(clk_i)
  begin
    if rising_edge(clk_i) then
      case state is

        when S_PREPARE => -- select operand to be aligned
          sreg_g <= '0';
          sreg_r <= '0';
          -- if the exponent difference is larger than the width of the operand (+ GRS bits) or if there is
          -- nothing to shift only the sticky bit remains --
          if (unsigned(exp_diff) > 50) or (small_nz = '0') then
            sreg   <= (others => '0');
            sreg_s <= small_nz;
            cnt    <= (others => '0');
          else
            sreg   <= small_sel;
            sreg_s <= '0';
            cnt    <= exp_diff(5 downto 0);
          end if;

        when S_ALIGN => -- shift right until radix points are aligned
          cnt <= std_ulogic_vector(unsigned(cnt) - 1);
          if (or_reduce_f(cnt) = '1') then
            sreg   <= '0' & sreg(sreg'left downto 1);
            sreg_g <= sreg(0);
            sreg_r <= sreg_g;
            sreg_s <= sreg_s or sreg_r; -- sticky bit
          end if;

        when S_ADD => -- large +/- small using a single adder: a + (b xor sub) + sub
          add_stage <= std_ulogic_vector(sum(52 downto 1)); -- bit 51: carry (add) / sign (sub)

        when S_SIGN => -- result sign and magnitude correction
          if ((eff_sub and add_stage(51)) = '1') then
            add_stage <= std_ulogic_vector(0 - unsigned(add_stage));
          end if;
          if (eff_sub = '0') then -- identical signs
            res_sign <= sign_p;
          elsif (or_reduce_f(add_stage) = '1') then -- different signs: sign of the larger magnitude
            if (p_ge_ad /= (eff_sub and add_stage(51))) then -- product has the larger magnitude
              res_sign <= sign_p;
            else
              res_sign <= sign_ad;
            end if;
          elsif (rmode_i = "010") then -- exact zero: round toward negative generates -0
            res_sign <= '1';
          else -- exact zero: all other rounding modes generate +0
            res_sign <= '0';
          end if;

        when others => -- S_IDLE, S_MULTIPLY
          null;

      end case;
    end if;
  end process;

  -- crazy helper --
  sum <= std_ulogic_vector(unsigned('0' & large_x & '1') + unsigned((('0' & sreg_x) xor replicate_f(eff_sub, 52)) & eff_sub));

  -- result --
  sign_o <= res_sign;
  exp_o  <= exp_sel;
  man_o  <= add_stage;

  -- Result Class and Exceptions ------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  classify: process(clk_i)
    variable a_zero_v, a_inf_v, a_snan_v, a_qnan_v : std_ulogic;
    variable b_zero_v, b_inf_v, b_snan_v, b_qnan_v : std_ulogic;
    variable c_zero_v, c_inf_v, c_snan_v, c_qnan_v : std_ulogic;
    variable any_nan_v, p_inf_v                    : std_ulogic;
    variable inv_mul_v, inv_add_v, nan_v           : std_ulogic;
    variable inf_v, zero_v, sinf_v, sneg_v, rdn_v  : std_ulogic;
  begin
    if rising_edge(clk_i) then
      -- round down (towards -infinity): exact zero sum is -0 --
      if (rmode_i = "010") then
        rdn_v := '1';
      else
        rdn_v := '0';
      end if;

      -- operand A: rs1 --
      a_zero_v := rs1_cls_i(fp_cls_pos_zero_c) or rs1_cls_i(fp_cls_neg_zero_c);
      a_inf_v  := rs1_cls_i(fp_cls_pos_inf_c)  or rs1_cls_i(fp_cls_neg_inf_c);
      a_snan_v := rs1_cls_i(fp_cls_snan_c);
      a_qnan_v := rs1_cls_i(fp_cls_qnan_c);

      -- operand B: rs2 (constant 1.0 for FADD/FSUB) --
      b_zero_v := (rs2_cls_i(fp_cls_pos_zero_c) or rs2_cls_i(fp_cls_neg_zero_c)) and (not addsub_i);
      b_inf_v  := (rs2_cls_i(fp_cls_pos_inf_c)  or rs2_cls_i(fp_cls_neg_inf_c))  and (not addsub_i);
      b_snan_v := rs2_cls_i(fp_cls_snan_c) and (not addsub_i);
      b_qnan_v := rs2_cls_i(fp_cls_qnan_c) and (not addsub_i);

      -- addend C: rs3 (F[N]MADD/F[N]MSUB), rs2 (FADD/FSUB) or zero (FMUL) --
      if (fused_i = '1') then
        c_zero_v := rs3_cls_i(fp_cls_pos_zero_c) or rs3_cls_i(fp_cls_neg_zero_c);
        c_inf_v  := rs3_cls_i(fp_cls_pos_inf_c)  or rs3_cls_i(fp_cls_neg_inf_c);
        c_snan_v := rs3_cls_i(fp_cls_snan_c);
        c_qnan_v := rs3_cls_i(fp_cls_qnan_c);
      elsif (addsub_i = '1') then
        c_zero_v := rs2_cls_i(fp_cls_pos_zero_c) or rs2_cls_i(fp_cls_neg_zero_c);
        c_inf_v  := rs2_cls_i(fp_cls_pos_inf_c)  or rs2_cls_i(fp_cls_neg_inf_c);
        c_snan_v := rs2_cls_i(fp_cls_snan_c);
        c_qnan_v := rs2_cls_i(fp_cls_qnan_c);
      else
        c_zero_v := '1';
        c_inf_v  := '0';
        c_snan_v := '0';
        c_qnan_v := '0';
      end if;

      -- invalid operations --
      any_nan_v := a_snan_v or a_qnan_v or b_snan_v or b_qnan_v or c_snan_v or c_qnan_v;
      p_inf_v   := a_inf_v or b_inf_v; -- product is infinity
      inv_mul_v := (a_inf_v and b_zero_v) or (a_zero_v and b_inf_v); -- +/-inf * +/-zero is invalid --
      inv_add_v := p_inf_v and c_inf_v and eff_sub and (not any_nan_v); -- +inf + -inf is invalid --

      -- special results (finite results including subnormal is handled by the normalizer) --
      nan_v  := any_nan_v or inv_mul_v or inv_add_v;
      inf_v  := (p_inf_v or c_inf_v) and (not nan_v);
      zero_v := (a_zero_v or b_zero_v) and c_zero_v and (not nan_v); -- product and addend are +/-zero
      sinf_v := (sign_p and p_inf_v) or ((not p_inf_v) and sign_ad); -- sign of the infinite operand
      sneg_v := (sign_p and sign_ad) or (eff_sub and rdn_v); -- zero result: -0 if both negative or different signs and round down

      res_cls(fp_cls_neg_inf_c)  <= inf_v  and sinf_v;
      res_cls(fp_cls_pos_inf_c)  <= inf_v  and (not sinf_v);
      res_cls(fp_cls_neg_zero_c) <= zero_v and sneg_v;
      res_cls(fp_cls_pos_zero_c) <= zero_v and (not sneg_v);
      res_cls(fp_cls_snan_c)     <= a_snan_v or b_snan_v or c_snan_v; -- any sNaN
      res_cls(fp_cls_qnan_c)     <= nan_v;

      -- finite results are evaluated by the normalizer --
      res_cls(fp_cls_neg_norm_c)   <= '0';
      res_cls(fp_cls_pos_norm_c)   <= '0';
      res_cls(fp_cls_neg_denorm_c) <= '0';
      res_cls(fp_cls_pos_denorm_c) <= '0';

      -- exception flags (overflow/underflow/inexact are generated by the normalizer) --
      flags(fp_exc_nv_c) <= a_snan_v or b_snan_v or c_snan_v or inv_mul_v or inv_add_v;
      flags(fp_exc_dz_c) <= '0'; -- division by zero: not possible here
      flags(fp_exc_of_c) <= '0';
      flags(fp_exc_uf_c) <= '0';
      flags(fp_exc_nx_c) <= '0';
    end if;
  end process;

  -- output --
  cls_o   <= res_cls;
  flags_o <= flags;

end architecture;
