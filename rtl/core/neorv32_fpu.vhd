-- ================================================================================ --
-- NEORV32 FPU - Single-Precision Floating-Point Unit (RISC-V F/Zfinx ISA Ext.)     --
-- -------------------------------------------------------------------------------- --
-- The Zfinx floating-point extension uses the integer register file (x) for all    --
-- operations. The F extension uses a dedicated floating-point register file (f).   --
-- [NOTE] The FPU was designed for area and RISC-V compliance, not for performance. --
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

entity neorv32_fpu is
  generic (
    RVF_EN      : boolean := false;         -- false: Zfinx only, true: full F ISA extension
    RF_ARCH_SEL : natural range 0 to 3 := 0 -- register file architecture style select
  );
  port (
    -- global control --
    clk_i       : in  std_ulogic;                     -- global clock, rising edge
    rstn_i      : in  std_ulogic;                     -- global reset, low-active, async
    ctrl_i      : in  ctrl_bus_t;                     -- main control bus
    -- CSR interface --
    csr_we_i    : in  std_ulogic;                     -- write enable
    csr_addr_i  : in  std_ulogic_vector(1 downto 0);  -- address
    csr_wdata_i : in  std_ulogic_vector(31 downto 0); -- write data
    csr_rdata_o : out std_ulogic_vector(31 downto 0); -- read data
    -- data input --
    rs1_i       : in  std_ulogic_vector(31 downto 0); -- rf source 1
    rs2_i       : in  std_ulogic_vector(31 downto 0); -- rf source 2
    rs3_i       : in  std_ulogic_vector(31 downto 0); -- rf source 3
    lsu_i       : in  std_ulogic_vector(31 downto 0); -- memory read data
    -- result and status --
    status_o    : out std_ulogic_vector(1 downto 0);  -- context status
    res_o       : out std_ulogic_vector(31 downto 0); -- operation result
    valid_o     : out std_ulogic;                     -- data output valid
    -- F register data --
    frs1_o      : out std_ulogic_vector(31 downto 0); -- frs1 read data
    frs2_o      : out std_ulogic_vector(31 downto 0); -- frs2 read data
    frs3_o      : out std_ulogic_vector(31 downto 0); -- frs3 read data
    frd_o       : out std_ulogic_vector(31 downto 0); -- frd write data
    frdwe_o     : out std_ulogic                      -- frd write enable
  );
end entity;

architecture neorv32_fpu_rtl of neorv32_fpu is

  -- core functions --
  constant op_class_c  : std_ulogic_vector(3 downto 0) := "0000";
  constant op_comp_c   : std_ulogic_vector(3 downto 0) := "0001";
  constant op_i2f_c    : std_ulogic_vector(3 downto 0) := "0010";
  constant op_f2i_c    : std_ulogic_vector(3 downto 0) := "0011";
  constant op_sgnj_c   : std_ulogic_vector(3 downto 0) := "0100";
  constant op_minmax_c : std_ulogic_vector(3 downto 0) := "0101";
  constant op_addsub_c : std_ulogic_vector(3 downto 0) := "0110";
  constant op_mul_c    : std_ulogic_vector(3 downto 0) := "0111";
  constant op_mov_c    : std_ulogic_vector(3 downto 0) := "1000";
  constant op_fma_c    : std_ulogic_vector(3 downto 0) := "1001";
  constant op_div_c    : std_ulogic_vector(3 downto 0) := "1010";
  constant op_sqrt_c   : std_ulogic_vector(3 downto 0) := "1011";

  -- CSRs --
  signal csr_frm    : std_ulogic_vector(2 downto 0);
  signal csr_fflags : std_ulogic_vector(4 downto 0);
  signal flags      : std_ulogic_vector(4 downto 0);

  -- commands --
  type cmd_t is record
    class, sgnj, comp, i2f, f2i, minmax, addsub, mul, fma, div, sqrt, mov : std_ulogic; -- one-hot
    funct : std_ulogic_vector(3 downto 0);
    frm   : std_ulogic_vector(2 downto 0); -- effective rounding mode
    valid : std_ulogic;
  end record;
  signal cmd : cmd_t;
  signal funct : std_ulogic_vector(3 downto 0);

  -- co-processor control engine --
  signal busy, start, valid, abort : std_ulogic;

  -- internal operands and result --
  signal op_rs1, op_rs2, op_rs3, frs1, frs2, frs3, frd, res : std_ulogic_vector(31 downto 0);
  signal fwe : std_ulogic;

  -- operands (data + classification) --
  type op_class_t is array (2 downto 0) of std_ulogic_vector(9 downto 0);
  type ops_t is record
    rs1, rs2, rs3 : std_ulogic_vector(31 downto 0);
    rs1_class, rs2_class, rs3_class : std_ulogic_vector(9 downto 0);
    frm : std_ulogic_vector(2 downto 0);
  end record;
  signal op_class : op_class_t;
  signal ops : ops_t;

  -- floating-point comparator --
  signal equal, less, comp_equal_ff, comp_less_ff : std_ulogic;

  -- functional units interface --
  type fu_interface_t is record
    result : std_ulogic_vector(31 downto 0);
    flags  : std_ulogic_vector(4 downto 0);
    start  : std_ulogic;
    done   : std_ulogic;
  end record;
  signal fu_classify, fu_compare, fu_sign_inject, fu_min_max, fu_conv_f2i : fu_interface_t;
  signal fu_core_done : std_ulogic;

  -- integer-to-float --
  type fu_i2f_interface_t is record
    result : std_ulogic_vector(31 downto 0);
    sign   : std_ulogic;
    start  : std_ulogic;
    done   : std_ulogic;
  end record;
  signal fu_conv_i2f : fu_i2f_interface_t; -- float result

  -- fused multiply-add unit interface --
  type fu_fma_t is record
    start  : std_ulogic;
    addsub : std_ulogic; -- FADD/FSUB operation
    fused  : std_ulogic; -- fused operation
    neg_p  : std_ulogic; -- negate product
    neg_c  : std_ulogic; -- negate addend
    sign   : std_ulogic;
    xexp   : std_ulogic_vector(9 downto 0);
    xman   : std_ulogic_vector(51 downto 0);
    class  : std_ulogic_vector(9 downto 0);
    flags  : std_ulogic_vector(4 downto 0);
    done   : std_ulogic;
  end record;
  signal fu_fma : fu_fma_t;

  -- division and square root unit interface --
  type fu_divsqrt_t is record
    start : std_ulogic;
    sqrt  : std_ulogic; -- 0=DIV, 1=SQRT
    sign  : std_ulogic;
    xexp  : std_ulogic_vector(9 downto 0);
    xman  : std_ulogic_vector(51 downto 0);
    class : std_ulogic_vector(9 downto 0);
    flags : std_ulogic_vector(4 downto 0);
    done  : std_ulogic;
  end record;
  signal fu_divsqrt : fu_divsqrt_t;

  -- normalizer/rounding/int-to-float unit interface --
  type fu_norm_t is record
    start     : std_ulogic;
    mode      : std_ulogic;
    sign      : std_ulogic;
    xexp      : std_ulogic_vector(9 downto 0);
    xman      : std_ulogic_vector(51 downto 0);
    result    : std_ulogic_vector(31 downto 0);
    class     : std_ulogic_vector(9 downto 0);
    flags_in  : std_ulogic_vector(4 downto 0);
    flags_out : std_ulogic_vector(4 downto 0);
    done      : std_ulogic;
  end record;
  signal fu_norm : fu_norm_t;

begin

-- ****************************************************************************************************************************
-- Control and Status Registers
-- ****************************************************************************************************************************

  -- write access --
  csr_write: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      csr_frm    <= (others => '0');
      csr_fflags <= (others => '0');
    elsif rising_edge(clk_i) then
      if (csr_we_i = '1') then
        -- rounding mode --
        if (csr_addr_i = csr_frm_c(1 downto 0)) then
          csr_frm <= csr_wdata_i(2 downto 0);
        elsif (csr_addr_i = csr_fcsr_c(1 downto 0)) then
          csr_frm <= csr_wdata_i(7 downto 5);
        end if;
        -- exception flags --
        if (csr_addr_i = csr_fflags_c(1 downto 0)) or (csr_addr_i = csr_fcsr_c(1 downto 0)) then
          csr_fflags <= csr_wdata_i(4 downto 0);
        end if;
      else -- accumulate processing flags
        csr_fflags <= csr_fflags or flags;
      end if;
    end if;
  end process;

  -- read access --
  csr_read: process(csr_addr_i, csr_fflags, csr_frm)
  begin
    csr_rdata_o <= (others => '0'); -- default
    case csr_addr_i is
      when "01"   => csr_rdata_o(4 downto 0) <= csr_fflags; -- fflags
      when "10"   => csr_rdata_o(2 downto 0) <= csr_frm; -- frm
      when "11"   => csr_rdata_o(7 downto 0) <= csr_frm & csr_fflags; -- fcsr
      when others => null;
    end case;
  end process;

-- ****************************************************************************************************************************
-- Register File
-- ****************************************************************************************************************************

  -- F: dedicated f-registers --
  -- [NOTE] Use component instantiation here to allow easy replacement by external (Verilog) IP.
  f_regfile_enabled:
  if RVF_EN generate
    f_regfile_inst: neorv32_cpu_regfile -- component declaration in package file
    generic map (
      AWIDTH  => 5,           -- 32 registers
      DWIDTH  => 32,          -- 32-bit
      ARCHSEL => RF_ARCH_SEL, -- architecture style select
      RS3_EN  => true,        -- rs3 for fused operation
      R0_ZERO => false        -- r0 is a normal read/write register
    )
    port map (
      -- global control --
      clk_i      => clk_i,         -- global clock, rising edge
      rstn_i     => rstn_i,        -- global reset, low-active, async
      zero_i     => '0',           -- force write to x0 (for SRAM memory only)
      -- write port (rd) --
      rd_we_i    => fwe,           -- write-enable
      rd_addr_i  => ctrl_i.rf_rd,  -- address
      rd_data_i  => frd,           -- write data
      -- read port 1 (rs1) --
      rs1_addr_i => ctrl_i.rf_rs1, -- address
      rs1_data_o => frs1,          -- read data
      -- read port 2 (rs2) --
      rs2_addr_i => ctrl_i.rf_rs2, -- address
      rs2_data_o => frs2,          -- read data
      -- read port 3 (rs3) --
      rs3_addr_i => ctrl_i.rf_rs3, -- address
      rs3_data_o => frs3           -- read data
    );

    -- data mux --
    op_rs1 <= rs1_i when (ctrl_i.ir_opcode = opcode_fpu_c) and ((ctrl_i.ir_funct12(11 downto 7) = "11010") or (ctrl_i.ir_funct12(11 downto 7) = "11110")) else frs1;
    op_rs2 <= frs2;
    op_rs3 <= frs3;
    frd    <= rs1_i when (ctrl_i.ir_opcode = opcode_fpu_c) and (ctrl_i.ir_funct12(11 downto 8) = "1111") else (res or lsu_i);
    fwe    <= ctrl_i.rf_wb_en when (ctrl_i.alu_fpu_op = '1') and (ctrl_i.alu_fpu_rdx = '0') else '0';

    -- outputs --
    frs1_o  <= frs1;
    frs2_o  <= frs2;
    frs3_o  <= frs3;
    frd_o   <= frd;
    frdwe_o <= fwe;
  end generate;

  -- Zfinx: use x-registers --
  f_regfile_disabled:
  if not RVF_EN generate
    op_rs1  <= rs1_i;
    op_rs2  <= rs2_i;
    op_rs3  <= rs3_i;
    frs1    <= (others => '0');
    frs2    <= (others => '0');
    frs3    <= (others => '0');
    frd     <= (others => '0');
    fwe     <= '0';
    frs1_o  <= (others => '0');
    frs2_o  <= (others => '0');
    frs3_o  <= (others => '0');
    frd_o   <= (others => '0');
    frdwe_o <= '0';
  end generate;

-- ****************************************************************************************************************************
-- Operation Control
-- ****************************************************************************************************************************

  -- Instruction Decoding -------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  cmd.class  <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "11100") and (ctrl_i.ir_funct12(4 downto 0) = "00000") and (ctrl_i.ir_funct3 = "001") else '0'; -- FCLASS
  cmd.comp   <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "10100") and (ctrl_i.ir_funct3(2) = '0') and (ctrl_i.ir_funct3(1 downto 0) /= "11")   else '0'; -- FEQ/FLT/FLE
  cmd.i2f    <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "11010") and (ctrl_i.ir_funct12(4 downto 1) = "0000")                                 else '0'; -- FCVT.S.W[U]
  cmd.f2i    <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "11000") and (ctrl_i.ir_funct12(4 downto 1) = "0000")                                 else '0'; -- FCVT.W[U].S
  cmd.sgnj   <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "00100") and (ctrl_i.ir_funct3(2) = '0') and (ctrl_i.ir_funct3(1 downto 0) /= "11")   else '0'; -- FSGNJ
  cmd.minmax <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "00101") and (ctrl_i.ir_funct3(2 downto 1) = "00")                                    else '0'; -- FMIN/FMAX
  cmd.addsub <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 8) = "0000")                                                                               else '0'; -- FADD/FSUB
  cmd.mul    <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "00010")                                                                              else '0'; -- FMUL
  cmd.fma    <= '1' when (ctrl_i.ir_opcode(6 downto 4) = "100")                                                                                                                               else '0'; -- F[N]MADD / F[N]MSUB
  cmd.div    <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "00011")                                                                              else '0'; -- FDIV
  cmd.sqrt   <= '1' when (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(11 downto 7) = "01011") and (ctrl_i.ir_funct12(4 downto 0) = "00000")                                else '0'; -- FSQRT
  cmd.mov    <= '1' when RVF_EN and (ctrl_i.ir_opcode(6 downto 2) = "10100") and (ctrl_i.ir_funct12(4 downto 0) = "00000") and (ctrl_i.ir_funct3 = "000") and
                                    ((ctrl_i.ir_funct12(11 downto 7) = "11100") or (ctrl_i.ir_funct12(11 downto 7) = "11110"))                                                                else '0'; -- FMV.X.W / FMV.W.X (not available in Zfinx)

  -- valid FPU operation? --
  cmd.valid <= '1' when (ctrl_i.alu_cp_fpu = '1') and (ctrl_i.ir_funct12(6 downto 5) = "00") and -- single-precision format only
                        ((cmd.class  = '1') or (cmd.comp = '1') or (cmd.i2f = '1') or (cmd.f2i = '1') or (cmd.sgnj = '1') or (cmd.minmax = '1') or
                         (cmd.addsub = '1') or (cmd.mul  = '1') or (cmd.fma = '1') or (cmd.div = '1') or (cmd.sqrt = '1') or (cmd.mov    = '1')) else '0';

  -- binary re-encoding --
  cmd.funct <= op_fma_c    when (cmd.fma    = '1') else
               op_mul_c    when (cmd.mul    = '1') else
               op_addsub_c when (cmd.addsub = '1') else
               op_div_c    when (cmd.div    = '1') else
               op_sqrt_c   when (cmd.sqrt   = '1') else
               op_minmax_c when (cmd.minmax = '1') else
               op_sgnj_c   when (cmd.sgnj   = '1') else
               op_f2i_c    when (cmd.f2i    = '1') else
               op_i2f_c    when (cmd.i2f    = '1') else
               op_comp_c   when (cmd.comp   = '1') else
               op_class_c  when (cmd.class  = '1') else
               op_mov_c;

  -- effective rounding mode (static or dynamic) --
  cmd.frm <= csr_frm when (ctrl_i.ir_funct3 = "111") else ctrl_i.ir_funct3;

  -- Operands Classifier --------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  op_classifier: process(op_rs1, op_rs2, op_rs3)
    variable data_v : std_ulogic_vector(31 downto 0);
    variable op_m_all_zero_v, op_e_all_zero_v, op_e_all_one_v : std_ulogic;
    variable op_is_zero_v, op_is_inf_v, op_is_denorm_v, op_is_nan_v, op_is_norm_v : std_ulogic;
  begin
    for i in 0 to 2 loop -- rs1, rs2, rs3
      if (i = 0) then
        data_v := op_rs1;
      elsif (i = 1) then
        data_v := op_rs2;
      else
        data_v := op_rs3;
      end if;

      -- check for all-zero/all-one --
      op_m_all_zero_v := not or_reduce_f(data_v(22 downto 0));
      op_e_all_zero_v := not or_reduce_f(data_v(30 downto 23));
      op_e_all_one_v  :=    and_reduce_f(data_v(30 downto 23));

      -- check special cases --
      op_is_zero_v   := op_e_all_zero_v and op_m_all_zero_v;            -- zero
      op_is_denorm_v := op_e_all_zero_v and (not op_m_all_zero_v);      -- subnormal number
      op_is_inf_v    := op_e_all_one_v  and op_m_all_zero_v;            -- infinity
      op_is_nan_v    := op_e_all_one_v  and (not op_m_all_zero_v);      -- NaN
      op_is_norm_v   := (not op_e_all_zero_v) and (not op_e_all_one_v); -- normal number

      -- actual attributes --
      op_class(i)(fp_class_neg_inf_c)    <= data_v(31) and op_is_inf_v;          -- negative infinity
      op_class(i)(fp_class_neg_norm_c)   <= data_v(31) and op_is_norm_v;         -- negative normal number
      op_class(i)(fp_class_neg_denorm_c) <= data_v(31) and op_is_denorm_v;       -- negative subnormal number
      op_class(i)(fp_class_neg_zero_c)   <= data_v(31) and op_is_zero_v;         -- negative zero
      op_class(i)(fp_class_pos_zero_c)   <= (not data_v(31)) and op_is_zero_v;   -- positive zero
      op_class(i)(fp_class_pos_denorm_c) <= (not data_v(31)) and op_is_denorm_v; -- positive subnormal number
      op_class(i)(fp_class_pos_norm_c)   <= (not data_v(31)) and op_is_norm_v;   -- positive normal number
      op_class(i)(fp_class_pos_inf_c)    <= (not data_v(31)) and op_is_inf_v;    -- positive infinity
      op_class(i)(fp_class_snan_c)       <= op_is_nan_v and (not data_v(22));    -- signaling NaN
      op_class(i)(fp_class_qnan_c)       <= op_is_nan_v and (    data_v(22));    -- quiet NaN
    end loop;
  end process;

  -- Co-Processor Control Engine ------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  control_engine_fsm: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      status_o      <= (others => '0');
      busy          <= '0';
      valid         <= '0';
      start         <= '0';
      ops.frm       <= (others => '0');
      ops.rs1       <= (others => '0');
      ops.rs1_class <= (others => '0');
      ops.rs2       <= (others => '0');
      ops.rs2_class <= (others => '0');
      ops.rs3       <= (others => '0');
      ops.rs3_class <= (others => '0');
      funct         <= (others => '0');
      equal         <= '0';
      less          <= '0';
    elsif rising_edge(clk_i) then
      -- context state: make dirty if CSR write or completed operation --
      status_o <= (others => (csr_we_i or valid or fwe));
      -- state machine --
      valid <= '0';
      start <= '0';
      if (busy = '0') then -- waiting for operation trigger
        if (cmd.valid = '1') then
          -- operands --
          ops.frm       <= cmd.frm;
          ops.rs1       <= op_rs1;
          ops.rs1_class <= op_class(0);
          ops.rs2       <= op_rs2;
          ops.rs2_class <= op_class(1);
          ops.rs3       <= op_rs3;
          ops.rs3_class <= op_class(2);
          funct         <= cmd.funct;
          -- comparator --
          if (op_rs1 = op_rs2) then
            equal <= '1';
          else
            equal <= '0';
          end if;
          if (signed(op_rs1) < signed(op_rs2)) then
            less <= '1';
          else
            less <= '0';
          end if;
          -- execute --
          if (cmd.mov = '1') then -- done immediately
            valid <= '1';
            busy  <= '0';
          else
            start <= '1';
            busy  <= '1';
          end if;
        end if;
      else -- operation in progress (multi-cycle)
        if (ctrl_i.cpu_trap = '1') then -- abort if trap
          busy <= '0';
        elsif (fu_core_done = '1') then -- processing done
          valid <= '1';
          busy  <= '0';
        end if;
      end if;
    end if;
  end process;

  -- operation done / valid output --
  valid_o <= valid;

  -- abort when not busy ("sync reset") --
  abort <= not busy;

  -- functional unit interface (operation-start trigger) --
  fu_classify.start    <= start and cmd.class;
  fu_compare.start     <= start and cmd.comp;
  fu_sign_inject.start <= start and cmd.sgnj;
  fu_min_max.start     <= start and cmd.minmax;
  fu_conv_i2f.start    <= start and cmd.i2f;
  fu_conv_f2i.start    <= start and cmd.f2i;
  fu_fma.start         <= start and (cmd.addsub or cmd.mul or cmd.fma);
  fu_divsqrt.start     <= start and (cmd.div or cmd.sqrt);

  -- operation done --
  fu_core_done <= fu_compare.done or fu_classify.done or fu_sign_inject.done or fu_min_max.done or fu_norm.done or fu_conv_f2i.done;

-- ****************************************************************************************************************************
-- Compute Units
-- ****************************************************************************************************************************

  -- Number Classifier ----------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  fu_classify.flags                <= (others => '0'); -- does not generate flags at all
  fu_classify.result(31 downto 10) <= (others => '0');
  fu_classify.result(9 downto 0)   <= ops.rs1_class;
  fu_classify.done                 <= fu_classify.start;

  -- Comparator -----------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  comparator: process(rstn_i, clk_i)
    variable cond_v : std_ulogic_vector(1 downto 0);
    variable zero_v : std_ulogic; -- both operands are +/-zero
  begin
    if (rstn_i = '0') then
      comp_equal_ff   <= '0';
      comp_less_ff    <= '0';
      fu_compare.done <= '0';
    elsif rising_edge(clk_i) then
      zero_v := (ops.rs1_class(fp_class_pos_zero_c) or ops.rs1_class(fp_class_neg_zero_c)) and (ops.rs2_class(fp_class_pos_zero_c) or ops.rs2_class(fp_class_neg_zero_c));

      -- equal = identical --
      comp_equal_ff <= equal or zero_v;

      -- less than --
      cond_v := ops.rs1(31) & ops.rs2(31);
      if (zero_v = '1') then -- +/-zero !< +/-zero
        comp_less_ff <= '0';
      else
        case cond_v is
          when "10"   => comp_less_ff <= '1'; -- rs1 negative, rs2 positive
          when "01"   => comp_less_ff <= '0'; -- rs1 positive, rs2 negative
          when "00"   => comp_less_ff <= less; -- both positive (comparator result from main ALU)
          when "11"   => comp_less_ff <= (not less) and (not equal); -- both negative (comparator result from main ALU)
          when others => comp_less_ff <= '0'; -- undefined
        end case;
      end if;

      -- comparator latency --
      fu_compare.done <= fu_compare.start; -- for actual comparison operation
    end if;
  end process;

  -- comparator flags --
  comparator_flags: process(ops, ctrl_i, comp_equal_ff, comp_less_ff)
    variable snan_v, qnan_v : std_ulogic; -- at least one input is sNaN / qNaN
  begin
    -- check for NaN --
    snan_v := ops.rs1_class(fp_class_snan_c) or ops.rs2_class(fp_class_snan_c);
    qnan_v := ops.rs1_class(fp_class_qnan_c) or ops.rs2_class(fp_class_qnan_c);
    -- condition evaluation --
    fu_compare.flags  <= (others => '0');
    fu_compare.result <= (others => '0');
    case ctrl_i.ir_funct3(1 downto 0) is
      when "00" => -- FLE: less than or equal
        fu_compare.result(0) <= (comp_less_ff or comp_equal_ff) and (not (snan_v or qnan_v)); -- result is zero if either input is NaN
        if ((snan_v or qnan_v) = '1') then
          fu_compare.flags(fp_exc_nv_c) <= '1'; -- if one of the operands is unordered (q/sNAN) the compare is NV
        end if;
      when "01" => -- FLT: less than
        fu_compare.result(0) <= comp_less_ff and (not (snan_v or qnan_v)); -- result is zero if either input is NaN
        if ((snan_v or qnan_v) = '1') then
          fu_compare.flags(fp_exc_nv_c) <= '1'; -- if one of the operands is unordered (q/sNAN) the compare is NV
        end if;
      when "10" => -- FEQ: equal
        fu_compare.result(0) <= comp_equal_ff and (not (snan_v or qnan_v)); -- result is zero if either input is NaN
        if (snan_v = '1') then
          fu_compare.flags(fp_exc_nv_c) <= '1';-- if one of the operands in the compare operation is a sNAN we get NV
        end if;
      when others => -- undefined
        fu_compare.result(0) <= '0';
    end case;
  end process;

  -- Min/Max Select -------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  min_max_select: process(ops, comp_less_ff, ctrl_i)
    variable cond_v : std_ulogic_vector(2 downto 0);
  begin
    -- comparison result - check for special cases: -0 is less than +0
    if ((ops.rs1_class(fp_class_neg_zero_c) = '1') and (ops.rs2_class(fp_class_pos_zero_c) = '1')) then
      cond_v(0) := ctrl_i.ir_funct3(0);
    elsif ((ops.rs1_class(fp_class_pos_zero_c) = '1') and (ops.rs2_class(fp_class_neg_zero_c) = '1')) then
      cond_v(0) := not ctrl_i.ir_funct3(0);
    else -- "normal" comparison
      cond_v(0) := not (comp_less_ff xor ctrl_i.ir_funct3(0)); -- min/max select
    end if;

    -- number NaN check --
    cond_v(2) := ops.rs1_class(fp_class_snan_c) or ops.rs1_class(fp_class_qnan_c);
    cond_v(1) := ops.rs2_class(fp_class_snan_c) or ops.rs2_class(fp_class_qnan_c);

    -- exceptions --
    fu_min_max.flags <= (others => '0');
    if ((ops.rs1_class(fp_class_snan_c) or ops.rs2_class(fp_class_snan_c)) = '1') then
      fu_min_max.flags(fp_exc_nv_c) <= '1'; -- if one of the operands is sNAN the compare operation must signal NV
    end if;

    -- data output --
    case cond_v is
      when "000" | "010" | "011" => fu_min_max.result <= ops.rs1; -- if one input is NaN output the non-NaN one
      when "001" | "100" | "101" => fu_min_max.result <= ops.rs2; -- if one input is NaN output the non-NaN one
      when others                => fu_min_max.result <= fp_single_qnan_c; -- output quiet NaN if both inputs are NaN
    end case;
  end process;

  -- latency --
  min_max_latency: process(clk_i)
  begin
    if rising_edge(clk_i) then
      fu_min_max.done <= fu_min_max.start;
    end if;
  end process;

  -- Convert: Float to [unsigned] Integer ---------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  f2i_inst: entity neorv32.neorv32_fpu_f2i
  port map (
    -- control --
    clk_i    => clk_i,                 -- global clock, rising edge
    rstn_i   => rstn_i,                -- global reset, low-active, async
    start_i  => fu_conv_f2i.start,     -- trigger operation
    abort_i  => abort,                 -- abort current operation
    rmode_i  => ops.frm,               -- rounding mode
    funct_i  => ctrl_i.ir_funct12(0),  -- 0=signed, 1=unsigned
    -- input --
    sign_i   => ops.rs1(31),           -- sign
    exp_i    => ops.rs1(30 downto 23), -- exponent
    man_i    => ops.rs1(22 downto 0),  -- mantissa
    class_i  => ops.rs1_class,         -- operand class
    -- output --
    result_o => fu_conv_f2i.result,    -- integer result
    flags_o  => fu_conv_f2i.flags,     -- exception flags
    done_o   => fu_conv_f2i.done       -- operation done
  );

  -- Sign-Injection -------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  sign_injector: process(ctrl_i, ops)
  begin
    case ctrl_i.ir_funct3(1 downto 0) is
      when "00"   => fu_sign_inject.result(31) <= ops.rs2(31); -- FSGNJ
      when "01"   => fu_sign_inject.result(31) <= not ops.rs2(31); -- FSGNJN
      when "10"   => fu_sign_inject.result(31) <= ops.rs1(31) xor ops.rs2(31); -- FSGNJX
      when others => fu_sign_inject.result(31) <= ops.rs2(31); -- undefined
    end case;
    fu_sign_inject.result(30 downto 0) <= ops.rs1(30 downto 0);
    fu_sign_inject.flags <= (others => '0'); -- does not generate flags
  end process;

  -- latency --
  fu_sign_inject.done <= fu_sign_inject.start;

  -- Convert: Integer to Float --------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  convert_i2f: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      fu_conv_i2f.result <= (others => '0');
      fu_conv_i2f.sign   <= '0';
      fu_conv_i2f.done   <= '0';
    elsif rising_edge(clk_i) then
      if (ctrl_i.ir_funct12(0) = '0') and (op_rs1(31) = '1') then -- convert signed integer
        fu_conv_i2f.result <= std_ulogic_vector(0 - unsigned(op_rs1));
        fu_conv_i2f.sign   <= op_rs1(31); -- original sign
      else -- convert unsigned integer
        fu_conv_i2f.result <= op_rs1;
        fu_conv_i2f.sign   <= '0';
      end if;
      fu_conv_i2f.done <= fu_conv_i2f.start; -- actual conversion is done by the normalizer unit
    end if;
  end process;

  -- Fused Multiply-Add Unit ----------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  fma_inst: entity neorv32.neorv32_fpu_fma
  port map (
    -- control --
    clk_i       => clk_i,         -- global clock, rising edge
    rstn_i      => rstn_i,        -- global reset, low-active, async
    start_i     => fu_fma.start,  -- trigger operation
    abort_i     => abort,         -- abort current operation
    rmode_i     => ops.frm,       -- rounding mode
    addsub_i    => fu_fma.addsub, -- FADD/FSUB operation (b = 1.0, c = rs2)
    fused_i     => fu_fma.fused,  -- F[N]MADD/F[N]MSUB operation (c = rs3)
    neg_p_i     => fu_fma.neg_p,  -- negate product
    neg_c_i     => fu_fma.neg_c,  -- negate addend
    -- input --
    rs1_i       => ops.rs1,       -- source 1
    rs2_i       => ops.rs2,       -- source 2
    rs3_i       => ops.rs3,       -- source 3
    rs1_class_i => ops.rs1_class, -- class of source 1
    rs2_class_i => ops.rs2_class, -- class of source 2
    rs3_class_i => ops.rs3_class, -- class of source 3
    -- output --
    sign_o      => fu_fma.sign,   -- result sign
    exp_o       => fu_fma.xexp,   -- extended exponent (signed, biased)
    man_o       => fu_fma.xman,   -- extended mantissa
    class_o     => fu_fma.class,  -- result class (special cases only)
    flags_o     => fu_fma.flags,  -- exception flags
    done_o      => fu_fma.done    -- operation done
  );

  -- operation select --
  fu_fma.addsub <= '1' when (funct = op_addsub_c) else '0';
  fu_fma.fused  <= '1' when (funct = op_fma_c) else '0';
  fu_fma.neg_p  <= ctrl_i.ir_opcode(3) and fu_fma.fused;  -- FNMSUB/FNMADD: negate the product
  fu_fma.neg_c  <= ctrl_i.ir_opcode(2) when (fu_fma.fused = '1') else (ctrl_i.ir_funct12(7) and fu_fma.addsub); -- FMSUB/FNMADD/FSUB: negate the addend

  -- Division and Square Root Unit ----------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  divsqrt_inst: entity neorv32.neorv32_fpu_divsqrt
  port map (
    -- control --
    clk_i       => clk_i,            -- global clock, rising edge
    rstn_i      => rstn_i,           -- global reset, low-active, async
    start_i     => fu_divsqrt.start, -- trigger operation
    abort_i     => abort,            -- abort current operation
    sqrt_i      => fu_divsqrt.sqrt,  -- operation select: 0 = FDIV, 1 = FSQRT
    -- input --
    rs1_i       => ops.rs1,          -- source 1 (dividend / radicand)
    rs2_i       => ops.rs2,          -- source 2 (divisor, unused by FSQRT)
    rs1_class_i => ops.rs1_class,    -- class of source 1
    rs2_class_i => ops.rs2_class,    -- class of source 2
    -- output --
    sign_o      => fu_divsqrt.sign,  -- result sign
    exp_o       => fu_divsqrt.xexp,  -- extended exponent (signed, biased)
    man_o       => fu_divsqrt.xman,  -- extended mantissa
    class_o     => fu_divsqrt.class, -- result class (special cases only)
    flags_o     => fu_divsqrt.flags, -- exception flags
    done_o      => fu_divsqrt.done   -- operation done
  );

  -- operation select --
  fu_divsqrt.sqrt <= '1' when (funct = op_sqrt_c) else '0';

-- ****************************************************************************************************************************
-- Normalize, Round and Output
-- ****************************************************************************************************************************

  -- Normalizer & Rounding Unit -------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  normalizer_input: process(funct, fu_fma, fu_divsqrt, fu_conv_i2f)
  begin
    case funct is
      when op_addsub_c | op_mul_c | op_fma_c =>
        fu_norm.mode     <= '0'; -- normalization
        fu_norm.sign     <= fu_fma.sign;
        fu_norm.xexp     <= fu_fma.xexp;
        fu_norm.xman     <= fu_fma.xman;
        fu_norm.class    <= fu_fma.class;
        fu_norm.flags_in <= fu_fma.flags;
        fu_norm.start    <= fu_fma.done;
      when op_div_c | op_sqrt_c =>
        fu_norm.mode     <= '0'; -- normalization
        fu_norm.sign     <= fu_divsqrt.sign;
        fu_norm.xexp     <= fu_divsqrt.xexp;
        fu_norm.xman     <= fu_divsqrt.xman;
        fu_norm.class    <= fu_divsqrt.class;
        fu_norm.flags_in <= fu_divsqrt.flags;
        fu_norm.start    <= fu_divsqrt.done;
      when others => -- op_i2f_c
        fu_norm.mode     <= '1'; -- conversion
        fu_norm.sign     <= fu_conv_i2f.sign;
        fu_norm.xexp     <= "0001111111";
        fu_norm.xman     <= (others => '0'); -- don't care
        fu_norm.class    <= (others => '0'); -- don't care
        fu_norm.flags_in <= (others => '0'); -- no flags yet
        fu_norm.start    <= fu_conv_i2f.done;
    end case;
  end process;

  -- normalizer / rounding / float-to-int --
  norm_inst: entity neorv32.neorv32_fpu_norm
  port map (
    -- control --
    clk_i   => clk_i,              -- global clock, rising edge
    rstn_i  => rstn_i,             -- global reset, low-active, async
    start_i => fu_norm.start,      -- trigger operation
    abort_i => abort,              -- abort current operation
    rmode_i => ops.frm,            -- rounding mode
    funct_i => fu_norm.mode,       -- operating mode (0=norm&round, 1=int-to-float)
    -- input --
    sign_i  => fu_norm.sign,       -- sign
    exp_i   => fu_norm.xexp,       -- extended exponent (signed, biased)
    man_i   => fu_norm.xman,       -- extended mantissa
    int_i   => fu_conv_i2f.result, -- integer input
    class_i => fu_norm.class,      -- input number class
    flags_i => fu_norm.flags_in,   -- exception flags input
    -- output --
    res_o   => fu_norm.result,     -- result
    flags_o => fu_norm.flags_out,  -- exception flags output
    done_o  => fu_norm.done        -- operation done
  );

  -- Output Stage ---------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  output_gate: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      res   <= (others => '0');
      flags <= (others => '0');
    elsif rising_edge(clk_i) then
      res   <= (others => '0');
      flags <= (others => '0');
      if (valid = '1') then
        case funct is
          when op_mov_c =>
            if RVF_EN then
              res <= op_rs1;
            end if;
            flags <= (others => '0');
          when op_class_c =>
            res   <= fu_classify.result;
            flags <= fu_classify.flags;
          when op_comp_c =>
            res   <= fu_compare.result;
            flags <= fu_compare.flags;
          when op_f2i_c =>
            res   <= fu_conv_f2i.result;
            flags <= fu_conv_f2i.flags;
          when op_sgnj_c =>
            res   <= fu_sign_inject.result;
            flags <= fu_sign_inject.flags;
          when op_minmax_c =>
            res   <= fu_min_max.result;
            flags <= fu_min_max.flags;
          when others => -- op_mul_c, op_addsub_c, op_fma_c, op_div_c, op_sqrt_c, op_i2f_c, ...
            res   <= fu_norm.result;
            flags <= fu_norm.flags_out;
        end case;
      end if;
    end if;
  end process;

  -- result output --
  res_o <= res;

end architecture;
