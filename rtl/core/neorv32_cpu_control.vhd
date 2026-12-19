-- ================================================================================ --
-- NEORV32 CPU - Central Control Unit                                               --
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

entity neorv32_cpu_control is
  generic (
    -- General --
    HART_ID             : natural range 0 to 1;           -- hardware thread ID
    VENDOR_ID           : std_ulogic_vector(31 downto 0); -- vendor ID
    BOOT_ADDR           : std_ulogic_vector(31 downto 0); -- boot address
    DEBUG_PARK_ADDR     : std_ulogic_vector(31 downto 0); -- debug-mode parking loop entry address, 4-byte aligned
    DEBUG_EXC_ADDR      : std_ulogic_vector(31 downto 0); -- debug-mode exception entry address, 4-byte aligned
    -- RISC-V ISA Extensions --
    RISCV_ISA_A         : boolean; -- atomic memory operations extension
    RISCV_ISA_B         : boolean; -- bit-manipulation extension
    RISCV_ISA_C         : boolean; -- compressed extension
    RISCV_ISA_E         : boolean; -- embedded-class register file extension
    RISCV_ISA_F         : boolean; -- 32-bit floating-point full extension
    RISCV_ISA_M         : boolean; -- mul/div extension
    RISCV_ISA_U         : boolean; -- user mode extension
    RISCV_ISA_Zaamo     : boolean; -- atomic read-modify-write extension
    RISCV_ISA_Zalrsc    : boolean; -- atomic reservation-set operations extension
    RISCV_ISA_Zba       : boolean; -- shifted-add bit-manipulation extension
    RISCV_ISA_Zbb       : boolean; -- basic bit-manipulation extension
    RISCV_ISA_Zbc       : boolean; -- carry-less multiplication instructions
    RISCV_ISA_Zbkb      : boolean; -- bit-manipulation instructions for cryptography
    RISCV_ISA_Zbkc      : boolean; -- carry-less multiplication instructions
    RISCV_ISA_Zbkx      : boolean; -- cryptography crossbar permutation extension
    RISCV_ISA_Zbs       : boolean; -- single-bit bit-manipulation extension
    RISCV_ISA_Zcb       : boolean; -- additional code size reduction instructions
    RISCV_ISA_Zcf       : boolean; -- compressed floating-point instructions
    RISCV_ISA_Zcmop     : boolean; -- compressed may-be-operations
    RISCV_ISA_Zfinx     : boolean; -- 32-bit floating-point extension
    RISCV_ISA_Zibi      : boolean; -- branch with immediate
    RISCV_ISA_Zicntr    : boolean; -- base counters
    RISCV_ISA_Zicond    : boolean; -- integer conditional operations
    RISCV_ISA_Zihpm     : boolean; -- hardware performance monitors
    RISCV_ISA_Zimop     : boolean; -- may-be-operations
    RISCV_ISA_Zkn       : boolean; -- NIST algorithm suite
    RISCV_ISA_Zknd      : boolean; -- cryptography NIST AES decryption extension
    RISCV_ISA_Zkne      : boolean; -- cryptography NIST AES encryption extension
    RISCV_ISA_Zknh      : boolean; -- cryptography NIST hash extension
    RISCV_ISA_Zks       : boolean; -- ShangMi algorithm suite
    RISCV_ISA_Zksed     : boolean; -- ShangMi block cipher extension
    RISCV_ISA_Zksh      : boolean; -- ShangMi hash extension
    RISCV_ISA_Zkt       : boolean; -- data-independent execution time (for cryptography operations)
    RISCV_ISA_Zmmul     : boolean; -- multiply-only M sub-extension
    RISCV_ISA_Sdext     : boolean; -- external debug mode extension
    RISCV_ISA_Sdtrig    : boolean; -- trigger module extension
    RISCV_ISA_Smcntrpmf : boolean; -- counter privilege-mode filtering
    RISCV_ISA_Smpmp     : boolean; -- physical memory protection
    RISCV_ISA_Xcfu      : boolean; -- custom (instr.) functions unit
    -- Tuning Options --
    CPU_CONSTT_BR_EN    : boolean  -- constant-time branches
  );
  port (
    -- global control --
    clk_i         : in  std_ulogic;                     -- global clock, rising edge
    rstn_i        : in  std_ulogic;                     -- global reset, low-active, async
    ctrl_o        : out ctrl_bus_t;                     -- main control bus
    -- misc --
    frontend_i    : in  if_bus_t;                       -- front-end status and data
    hwtrig_i      : in  std_ulogic;                     -- hardware trigger
    fenced_i      : in  std_ulogic;                     -- fence operation completed
    ic_miss_i     : in  std_ulogic;                     -- instruction cache miss
    dc_miss_i     : in  std_ulogic;                     -- data cache miss
    ctx_fs_i      : in  std_ulogic_vector(1 downto 0);  -- F extension context status
    ctx_xs_i      : in  std_ulogic_vector(1 downto 0);  -- custom extensions context status
    -- data path interface --
    alu_cp_done_i : in  std_ulogic;                     -- ALU iterative operation done
    alu_cmp_i     : in  std_ulogic_vector(1 downto 0);  -- comparator status
    alu_add_i     : in  std_ulogic_vector(31 downto 0); -- ALU address result
    rf_rs1_i      : in  std_ulogic_vector(31 downto 0); -- register file source 1
    csr_rdata_o   : out std_ulogic_vector(31 downto 0); -- CSR read data
    xcsr_rdata_i  : in  std_ulogic_vector(31 downto 0); -- external CSR read data
    -- interrupts --
    irq_debug_i   : in  std_ulogic;                     -- debug mode (halt) request
    irq_machine_i : in  std_ulogic_vector(2 downto 0);  -- RISC-V interrupts
    irq_fast_i    : in  std_ulogic_vector(15 downto 0); -- fast interrupts
    -- load/store unit interface --
    lsu_wait_i    : in  std_ulogic;                     -- wait for data bus
    lsu_mar_i     : in  std_ulogic_vector(31 downto 0); -- memory address register
    lsu_err_i     : in  std_ulogic_vector(3 downto 0)   -- alignment/access errors
  );
end entity;

architecture neorv32_cpu_control_rtl of neorv32_cpu_control is

  -- execution micro sequencer --
  type exec_state_t is (S_RESTART, S_DISPATCH, S_TRAP_ENTER, S_TRAP_EXIT, S_EXECUTE, S_FENCE,
                        S_ALU_WAIT, S_BRANCH, S_MEM_REQ, S_MEM_RSP, S_SYSTEM, S_SLEEP);
  type exec_t is record
    state : exec_state_t;
    ir    : std_ulogic_vector(31 downto 0); -- instruction word being executed right now
    irc   : std_ulogic_vector(15 downto 0); -- original 16-bit format of "ir"
    ci    : std_ulogic;                     -- current instruction is decompressed instruction
    pc    : std_ulogic_vector(31 downto 0); -- current PC (current instruction)
    pc2   : std_ulogic_vector(31 downto 0); -- next PC (next linear instruction)
  end record;
  signal exec, exec_nxt : exec_t; -- FSM
  signal ctrl, ctrl_nxt : ctrl_bus_t; -- CPU control bus

  -- trap logic --
  signal exc_buf    : std_ulogic_vector(exc_width_c-1 downto 0); -- synchronous exception buffer (one bit per exception)
  signal exc_fire   : std_ulogic;                                -- set if there is a valid source in the exception buffer
  signal irq_pnd    : std_ulogic_vector(irq_width_c-1 downto 0); -- pending interrupt
  signal irq_buf    : std_ulogic_vector(irq_width_c-1 downto 0); -- asynchronous exception/interrupt buffer (one bit per interrupt)
  signal irq_fire   : std_ulogic_vector(1 downto 0);             -- set if an interrupt is actually kicking in
  signal trap_pend  : std_ulogic; -- pending start of trap environment
  signal trap_enter : std_ulogic; -- enter trap environment
  signal trap_exit  : std_ulogic; -- leave trap environment
  signal instr_be   : std_ulogic; -- instruction fetch bus error
  signal instr_ma   : std_ulogic; -- instruction fetch misaligned address
  signal instr_il   : std_ulogic; -- illegal instruction
  signal ecall      : std_ulogic; -- ecall instruction
  signal ebreak     : std_ulogic; -- ebreak instruction
  signal epc        : std_ulogic_vector(31 downto 0); -- trap program counter
  signal ecause     : std_ulogic_vector(6 downto 0);  -- trap ID for cause CSRs

  -- control and status registers (CSR) --
  type csr_t is record
    prv_level    : std_ulogic; -- current privilege level
    mstatus_mie  : std_ulogic; -- machine-mode IRQ enable
    mstatus_mpie : std_ulogic; -- previous machine-mode IRQ enable
    mstatus_mpp  : std_ulogic; -- machine previous privilege mode
    mstatus_mprv : std_ulogic; -- effective privilege level for load/stores
    mstatus_fs   : std_ulogic_vector(1 downto 0); -- F ISA extension state
    mstatus_tw   : std_ulogic; -- do not allow user mode to execute WFI instruction when set
    mie_msi      : std_ulogic; -- machine software interrupt enable
    mie_mei      : std_ulogic; -- machine external interrupt enable
    mie_mti      : std_ulogic; -- machine timer interrupt enable
    mie_firq     : std_ulogic_vector(15 downto 0); -- fast interrupt enable
    mepc         : std_ulogic_vector(31 downto 0); -- machine exception PC
    mcause       : std_ulogic_vector(5 downto 0);  -- machine trap cause
    mtvec        : std_ulogic_vector(31 downto 0); -- machine trap-handler base address
    mtval        : std_ulogic_vector(31 downto 0); -- machine bad address or instruction
    mscratch     : std_ulogic_vector(31 downto 0); -- machine scratch register
    mcounteren   : std_ulogic_vector(31 downto 0); -- machine counter access enable
    dcsr_ebreakm : std_ulogic; -- behavior of ebreak instruction in m-mode
    dcsr_ebreaku : std_ulogic; -- behavior of ebreak instruction in u-mode
    dcsr_step    : std_ulogic; -- single-step mode
    dcsr_prv     : std_ulogic; -- current privilege level when entering debug mode
    dcsr_cause   : std_ulogic_vector(2 downto 0);  -- why was debug mode entered
    dpc          : std_ulogic_vector(31 downto 0); -- mode program counter
    dscratch0    : std_ulogic_vector(31 downto 0); -- debug mode scratch register 0
  end record;
  signal csr : csr_t; -- register set
  signal csr_wdata, csr_rdata, dcsr_rdata : std_ulogic_vector(31 downto 0); -- read/write data

  -- debug-mode controller --
  type debug_ctrl_t is record
    run    : std_ulogic; -- set when CPU is in debug mode
    hwtrig : std_ulogic; -- enter debug: hardware trigger request
    ebreak : std_ulogic; -- enter debug: break instruction
    step   : std_ulogic; -- enter debug: single-step completion
  end record;
  signal debug_ctrl : debug_ctrl_t;

  -- misc/helpers --
  signal branch_taken : std_ulogic; -- branch condition true or unconditional jump
  signal monitor_cnt  : std_ulogic_vector(alu_cp_tmo_c downto 0); -- execution monitor cycle counter
  signal csr_valid    : std_ulogic_vector(2 downto 0); -- CSR access: [2] implemented, [1] r/w access, [0] privilege
  signal illegal_cmd  : std_ulogic; -- illegal instruction check
  signal illegal_reg  : std_ulogic; -- illegal register check
  signal cnt_event    : std_ulogic_vector(cnt_event_width_c-1 downto 0); -- counter events
  signal ebreak_exc   : std_ulogic; -- environment break exception trigger
  signal step_done    : std_ulogic; -- debug-entry due to single-step completion
  signal trap_env     : std_ulogic_vector(6 downto 0); -- environment call cause-value helper
  signal retire_start : std_ulogic; -- start of instruction retire tracking
  signal retire_done  : std_ulogic; -- end of instruction retire tracking
  signal retired      : std_ulogic; -- tracked instruction has retired
  signal fenced       : std_ulogic; -- fence operation completed
  signal cache_miss   : std_ulogic_vector(1 downto 0); -- cache miss input synchronizer

  -- MISA CSR: machine ISA extensions --
  constant misa_c : std_ulogic_vector(31 downto 0) :=
    "01"                              & -- [31:30] MXL: 32-bit
    "000000"                          & -- [29:24] reserved
    '1'                               & -- [23]    X: non-standard extensions (NEORV32-specific)
    "00"                              & -- [22:21] reserved
    bool_to_ulogic_f(RISCV_ISA_U)     & -- [20]    U: user mode
    "0000000"                         & -- [19:13] reserved
    bool_to_ulogic_f(RISCV_ISA_M)     & -- [12]    M: integer multiply/divide
    "000"                             & -- [11:9]  reserved
    bool_to_ulogic_f(not RISCV_ISA_E) & -- [8]     I: base integer ISA (RV32I, if not RV32E)
    "00"                              & -- [7:6]   reserved
    bool_to_ulogic_f(RISCV_ISA_F)     & -- [5]     F: single-precision floating-point
    bool_to_ulogic_f(RISCV_ISA_E)     & -- [4]     E: embedded base ISA (RV32E)
    '0'                               & -- [3]     reserved
    bool_to_ulogic_f(RISCV_ISA_C)     & -- [2]     C: compressed instructions
    bool_to_ulogic_f(RISCV_ISA_B)     & -- [1]     B: bit-manipulation
    bool_to_ulogic_f(RISCV_ISA_A);      -- [0]     A: atomic instructions

  -- MXISA CSR: machine extended ISA extensions (NEORV32-specific), low word --
  constant mxisa_c : std_ulogic_vector(31 downto 0) :=
    bool_to_ulogic_f(RISCV_ISA_Smcntrpmf) & -- [31] Smcntrpmf: counter privilege-mode filtering
    bool_to_ulogic_f(RISCV_ISA_Zimop)     & -- [30] Zimop: may-be-operations
    bool_to_ulogic_f(RISCV_ISA_Zibi)      & -- [29] Zibi: branch with immediate-comparison
    bool_to_ulogic_f(RISCV_ISA_C)         & -- [28] Zca: C without floating-point
    bool_to_ulogic_f(RISCV_ISA_Zcb)       & -- [27] Zcb: additional code size reduction instructions
    bool_to_ulogic_f(RISCV_ISA_Zalrsc)    & -- [26] Zalrsc: reservation-set operations
    bool_to_ulogic_f(RISCV_ISA_Zaamo)     & -- [25] Zaamo: atomic memory operations
    bool_to_ulogic_f(RISCV_ISA_Zbs)       & -- [24] Zbs: single-bit bit-manipulation
    bool_to_ulogic_f(RISCV_ISA_Zbb)       & -- [23] Zbb: basic bit-manipulation
    bool_to_ulogic_f(RISCV_ISA_Zba)       & -- [22] Zba: shifted-add bit-manipulation
    bool_to_ulogic_f(RISCV_ISA_Zks)       & -- [21] Zks: ShangMi algorithm suite
    bool_to_ulogic_f(RISCV_ISA_Zksed)     & -- [20] Zksed: ShangMi block ciphers
    bool_to_ulogic_f(RISCV_ISA_Zksh)      & -- [19] Zksh: ShangMi hash functions
    bool_to_ulogic_f(RISCV_ISA_Zkn)       & -- [18] Zkn: NIST algorithm suite
    bool_to_ulogic_f(RISCV_ISA_Zbkc)      & -- [17] Zbkc: carry-less multiplication for cryptography
    bool_to_ulogic_f(RISCV_ISA_Zbkb)      & -- [16] Zbkb: bit manipulation for cryptography
    bool_to_ulogic_f(RISCV_ISA_Zknh)      & -- [15] Zknh: NIST hash functions
    bool_to_ulogic_f(RISCV_ISA_Zkne)      & -- [14] Zkne: NIST AES encryption
    bool_to_ulogic_f(RISCV_ISA_Zknd)      & -- [13] Zknd: NIST AES decryption
    bool_to_ulogic_f(RISCV_ISA_Zbkx)      & -- [12] Zbkx: crossbar permutation
    bool_to_ulogic_f(RISCV_ISA_Sdtrig)    & -- [11] Sdtrig: trigger module
    bool_to_ulogic_f(RISCV_ISA_Sdext)     & -- [10] Sdext: external debug
    bool_to_ulogic_f(RISCV_ISA_Zihpm)     & -- [9]  Zihpm: hardware performance monitors
    bool_to_ulogic_f(RISCV_ISA_Smpmp)     & -- [8]  Smpmp: physical memory protection
    bool_to_ulogic_f(RISCV_ISA_Zicntr)    & -- [7]  Zicntr: base counters
    bool_to_ulogic_f(RISCV_ISA_Zicond)    & -- [6]  Zicond: integer conditional operations
    bool_to_ulogic_f(RISCV_ISA_Zfinx)     & -- [5]  Zfinx: FPU using x registers
    bool_to_ulogic_f(RISCV_ISA_Zkt)       & -- [4]  Zkt: data-independent execution latency
    bool_to_ulogic_f(RISCV_ISA_Xcfu)      & -- [3]  Xcfu: custom functions unit
    bool_to_ulogic_f(RISCV_ISA_Zmmul)     & -- [2]  Zmmul: multiply-only M sub-extension
    '1'                                   & -- [1]  Zifencei: instruction stream sync. (always enabled)
    '1';                                    -- [0]  Zicsr: CSR access (always enabled)

  -- MXISAH CSR: machine extended ISA extensions (NEORV32-specific), high word --
  constant mxisah_c : std_ulogic_vector(31 downto 0) :=
    "00000000000000000000000000000"   & -- [31:3] reserved
    bool_to_ulogic_f(RISCV_ISA_Zcf)   & -- [2]    Zcf: compressed F instructions
    bool_to_ulogic_f(RISCV_ISA_Zcmop) & -- [1]    Zcmop: compressed may-be-operations
    bool_to_ulogic_f(RISCV_ISA_Zbc);    -- [0]    Zbc: carry-less multiplication

begin

  -- ****************************************************************************************************************************
  -- Instruction Execution
  -- ****************************************************************************************************************************

  -- Branch Condition Check -----------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  branch_check: process(exec.ir, alu_cmp_i)
  begin
    if (exec.ir(instr_opcode_lsb_c+2) = '0') then -- conditional branch
      if (exec.ir(instr_funct3_msb_c) = '0') then -- beq / bne
        branch_taken <= alu_cmp_i(0) xor exec.ir(instr_funct3_lsb_c);
      else -- blt(u) / bge(u)
        branch_taken <= alu_cmp_i(1) xor exec.ir(instr_funct3_lsb_c);
      end if;
    else -- unconditional branch are always taken
      branch_taken <= '1';
    end if;
  end process;

  -- Execution Micro Sequencer Sync ---------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  exec_sync: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      ctrl       <= ctrl_bus_terminate_c;
      exec.state <= S_RESTART;
      exec.ir    <= (others => '0');
      exec.irc   <= (others => '0');
      exec.ci    <= '0';
      exec.pc    <= BOOT_ADDR(31 downto 2) & "00"; -- 32-bit-aligned boot address
      exec.pc2   <= BOOT_ADDR(31 downto 2) & "00";
      fenced     <= '1';
    elsif rising_edge(clk_i) then
      ctrl   <= ctrl_nxt;
      exec   <= exec_nxt;
      fenced <= fenced_i;
    end if;
  end process;

  -- Execution Micro Sequencer Comb ---------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  exec_comb: process(exec, fenced, trap_pend, exc_fire, ecause, exc_buf, irq_buf, debug_ctrl, hwtrig_i,
                     frontend_i, csr, ctrl, alu_cp_done_i, lsu_wait_i, alu_add_i, branch_taken)
    variable opcode_v : std_ulogic_vector(6 downto 0);
    variable funct7_v : std_ulogic_vector(6 downto 0);
    variable funct3_v : std_ulogic_vector(2 downto 0);
  begin
    -- shortcuts --
    opcode_v := exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c+2) & "11"; -- simplified rv32 opcode
    funct7_v := exec.ir(instr_funct7_msb_c downto instr_funct7_lsb_c);
    funct3_v := exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c);

    -- defaults --
    exec_nxt          <= exec;
    trap_enter        <= '0';
    trap_exit         <= '0';
    instr_be          <= '0';
    instr_ma          <= '0';
    ecall             <= '0';
    ebreak            <= '0';
    ctrl_nxt          <= ctrl_bus_terminate_c; -- all zero/off by default (ALU operation = ZERO, ALU.adder_out = ADD)
    ctrl_nxt.csr_addr <= ctrl.csr_addr; -- keep previous CSR address
    ctrl_nxt.lsu_rd   <= ctrl.lsu_rd; -- keep memory read access type
    ctrl_nxt.lsu_wr   <= ctrl.lsu_wr; -- keep memory write access type

    -- immediate --
    case opcode_v is
      when opcode_store_c | opcode_fstore_c => ctrl_nxt.alu_imm <= replicate_f(exec.ir(31), 21) & exec.ir(30 downto 25) & exec.ir(11 downto 7); -- S-type
      when opcode_branch_c                  => ctrl_nxt.alu_imm <= replicate_f(exec.ir(31), 20) & exec.ir(7) & exec.ir(30 downto 25) & exec.ir(11 downto 8) & '0'; -- B-type
      when opcode_lui_c | opcode_auipc_c    => ctrl_nxt.alu_imm <= exec.ir(31 downto 12) & x"000"; -- U-type
      when opcode_jal_c                     => ctrl_nxt.alu_imm <= replicate_f(exec.ir(31), 12) & exec.ir(19 downto 12) & exec.ir(20) & exec.ir(30 downto 21) & '0'; -- J-type
      when opcode_amo_c                     => ctrl_nxt.alu_imm <= (others => '0'); -- atomic memory access
      when others                           => ctrl_nxt.alu_imm <= replicate_f(exec.ir(31), 21) & exec.ir(30 downto 21) & exec.ir(20); -- I-type
    end case;

    -- ALU sign control --
    if (opcode_v(4) = '1') then -- ALU ops
      ctrl_nxt.alu_unsigned <= funct3_v(0); -- unsigned ALU operation? (SLTIU, SLTU)
    else -- branches
      ctrl_nxt.alu_unsigned <= funct3_v(1); -- unsigned branch? (BLTU, BGEU)
    end if;

    -- ALU operands --
    if (opcode_v = opcode_auipc_c) or (opcode_v = opcode_jal_c) or (opcode_v = opcode_branch_c) then -- operand A = PC?
      ctrl_nxt.alu_opa_mux <= '1';
    end if;
    if (opcode_v /= opcode_alu_c) then -- operand B = immediate?
      ctrl_nxt.alu_opb_mux <= '1';
    end if;

    -- is FPU operation --
    if RISCV_ISA_F and
       ((exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c+2) = opcode_fload_c(6 downto 2)) or -- load float
        (exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c+2) = opcode_fstore_c(6 downto 2)) or -- store float
        (exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c+2) = opcode_fpu_c(6 downto 2)) or -- FPU operation
        (exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c+4) = opcode_fmadd_c(6 downto 4))) then -- fused FPU operations
      ctrl_nxt.alu_fpu_op <= '1';
    end if;

    -- F-ISA: FPU writes to X register file  --
    if RISCV_ISA_F and (exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c+2) = opcode_fpu_c(6 downto 2)) and
       ((exec.ir(31 downto 28) = "1100") or -- FCVT.W[U]
        (exec.ir(31 downto 28) = "1110") or -- FMV.X.W / FCLASS
        (exec.ir(31 downto 28) = "1010")) then -- FEQ/FLT/FLE
      ctrl_nxt.alu_fpu_rdx <= '1';
    end if;

    -- state machine --
    case exec.state is

      when S_RESTART => -- reset and restart instruction fetch at next-PC
      -- ------------------------------------------------------------
        ctrl_nxt.rf_zero  <= '1'; -- [house keeping] force writing zero to x0 in case it is an array register
        ctrl_nxt.if_reset <= '1';
        exec_nxt.state    <= S_DISPATCH;

      when S_DISPATCH => -- wait for ISSUE ENGINE to emit a valid instruction word
      -- ------------------------------------------------------------
        -- prepare PC increment (pc2 in S_EXECUTE state) --
        ctrl_nxt.alu_opa_mux <= '1'; -- opa = current PC
        ctrl_nxt.alu_opb_mux <= '1'; -- opb = immediate = +2/4
        if RISCV_ISA_C and (frontend_i.compr = '1') then
          ctrl_nxt.alu_imm <= x"00000002";
        else
          ctrl_nxt.alu_imm <= x"00000004";
        end if;
        -- dispatch instruction --
        if (trap_pend = '1') or (exc_fire = '1') then -- pending trap or pending exception (fast)
          exec_nxt.state <= S_TRAP_ENTER;
        elsif (frontend_i.valid = '1') and (hwtrig_i = '0') then -- new instruction word available and no pending HW trigger
          instr_be       <= frontend_i.fault; -- access fault during instruction fetch
          exec_nxt.ci    <= frontend_i.compr; -- this is a decompressed instruction
          exec_nxt.ir    <= frontend_i.i32; -- actual instruction word
          exec_nxt.irc   <= frontend_i.i16; -- original instruction word
          exec_nxt.pc    <= exec.pc2(31 downto 1) & '0';
          exec_nxt.state <= S_EXECUTE; -- start executing new instruction
        end if;
        -- buffer CSR address for SYSTEM instructions to reduce switching activity on csr_addr net --
        if (frontend_i.i32(instr_opcode_msb_c downto instr_opcode_lsb_c+2) = opcode_system_c(6 downto 2)) then
          ctrl_nxt.csr_addr <= frontend_i.i32(instr_imm12_msb_c downto instr_imm12_lsb_c);
        end if;

      when S_TRAP_ENTER => -- enter trap and jump to trap vector
      -- ------------------------------------------------------------
        if (ecause(5) = '1') and RISCV_ISA_Sdext then -- debug mode entry
          exec_nxt.pc2 <= DEBUG_PARK_ADDR(31 downto 2) & "00"; -- start at "parking loop" <normal_entry>
        elsif (debug_ctrl.run = '1') and RISCV_ISA_Sdext then -- any other trap INSIDE debug mode
          exec_nxt.pc2 <= DEBUG_EXC_ADDR(31 downto 2) & "00"; -- start at "parking loop" <exception_entry>
        elsif (csr.mtvec(0) = '1') and (ecause(6) = '1') then -- M-mode trap: vectored mode and interrupt
          exec_nxt.pc2 <= csr.mtvec(31 downto 7) & ecause(4 downto 0) & "00"; -- PC = mtvec + 4 * mcause
        else -- M-mode trap: direct mode
          exec_nxt.pc2 <= csr.mtvec(31 downto 2) & "00"; -- PC = mtvec
        end if;
        trap_enter     <= '1';
        exec_nxt.state <= S_RESTART; -- restart instruction fetch

      when S_TRAP_EXIT => -- return from trap and jump to trap PC
      -- ------------------------------------------------------------
        if (debug_ctrl.run = '1') and RISCV_ISA_Sdext then -- debug mode exit
          exec_nxt.pc2 <= csr.dpc(31 downto 1) & '0';
        else -- normal end of trap
          exec_nxt.pc2 <= csr.mepc(31 downto 1) & '0';
        end if;
        trap_exit      <= '1';
        exec_nxt.state <= S_RESTART; -- restart instruction fetch

      when S_EXECUTE => -- decode and prepare execution (FSM will be here for exactly 1 cycle in any case)
      -- ------------------------------------------------------------
        exec_nxt.pc2 <= alu_add_i(31 downto 1) & '0'; -- next PC = PC + immediate
        case opcode_v is

          -- register/immediate ALU operation --
          when opcode_alu_c | opcode_alui_c =>

            -- ALU core operation --
            case funct3_v is
              when funct3_sadd_c => ctrl_nxt.alu_op <= alu_op_add_c;
              when funct3_slt_c  => ctrl_nxt.alu_op <= alu_op_slt_c;
              when funct3_sltu_c => ctrl_nxt.alu_op <= alu_op_slt_c;
              when funct3_xor_c  => ctrl_nxt.alu_op <= alu_op_xor_c;
              when funct3_or_c   => ctrl_nxt.alu_op <= alu_op_or_c;
              when funct3_and_c  => ctrl_nxt.alu_op <= alu_op_and_c;
              when others        => ctrl_nxt.alu_op <= alu_op_zero_c;
            end case;

            -- addition/subtraction control --
            if (funct3_v(2 downto 1) = funct3_slt_c(2 downto 1)) or -- SLT(I), SLTU(I)
               ((funct3_v = funct3_sadd_c) and (opcode_v(5) = '1') and (exec.ir(instr_funct7_msb_c-1) = '1')) then -- SUB
              ctrl_nxt.alu_sub <= '1';
            end if;

            -- base rv32 ALU[I] instruction (excluding shifts) --
            if ((opcode_v(5) = '0') and (funct3_v /= funct3_sll_c) and (funct3_v /= funct3_sr_c)) or -- base ALUI instruction (excluding SLLI, SRLI, SRAI)
               ((opcode_v(5) = '1') and (((funct3_v = funct3_sadd_c) and (funct7_v = "0000000")) or ((funct3_v = funct3_sadd_c) and (funct7_v = "0100000")) or
                                         ((funct3_v = funct3_slt_c)  and (funct7_v = "0000000")) or ((funct3_v = funct3_sltu_c) and (funct7_v = "0000000")) or
                                         ((funct3_v = funct3_xor_c)  and (funct7_v = "0000000")) or ((funct3_v = funct3_or_c)   and (funct7_v = "0000000")) or
                                         ((funct3_v = funct3_and_c)  and (funct7_v = "0000000")))) then -- base ALU instruction (excluding SLL, SRL, SRA)
              ctrl_nxt.rf_wb_en <= '1'; -- valid RF write-back (won't happen if exception)
              exec_nxt.state    <= S_DISPATCH;
            else -- [NOTE] illegal ALU[I] instructions are handled as multi-cycle operations that will time-out if no ALU co-processor responds
              ctrl_nxt.alu_cp_alu <= '1'; -- trigger ALU[I] co-processor
              exec_nxt.state      <= S_ALU_WAIT;
            end if;

          -- load upper immediate --
          when opcode_lui_c =>
            ctrl_nxt.alu_op   <= alu_op_movb_c; -- pass immediate
            ctrl_nxt.rf_wb_en <= '1'; -- valid RF write-back (won't happen if exception)
            exec_nxt.state    <= S_DISPATCH;

          -- add upper immediate to PC --
          when opcode_auipc_c =>
            ctrl_nxt.alu_op   <= alu_op_add_c; -- add PC and immediate
            ctrl_nxt.rf_wb_en <= '1'; -- valid RF write-back (won't happen if exception)
            exec_nxt.state    <= S_DISPATCH;

          -- memory access --
          when opcode_load_c | opcode_store_c | opcode_amo_c | opcode_fload_c | opcode_fstore_c =>
            if RISCV_ISA_Zaamo and (opcode_v(3) = opcode_amo_c(3)) and (exec.ir(instr_funct5_lsb_c+1) = '0') then -- atomic read-modify-write operation
              ctrl_nxt.lsu_rd <= '1';
              ctrl_nxt.lsu_wr <= '1';
            elsif RISCV_ISA_Zalrsc and (opcode_v(3) = opcode_amo_c(3)) and (exec.ir(instr_funct5_lsb_c+1) = '1') then -- atomic reservation-set operation
              ctrl_nxt.lsu_rd <= '1';
              ctrl_nxt.lsu_wr <= exec.ir(instr_funct5_lsb_c);
            else -- normal load/store
              ctrl_nxt.lsu_rd <= not exec.ir(instr_opcode_lsb_c+5);
              ctrl_nxt.lsu_wr <= exec.ir(instr_opcode_lsb_c+5);
            end if;
            exec_nxt.state <= S_MEM_REQ;

          -- branch / jump-and-link (with register) --
          when opcode_branch_c | opcode_jal_c | opcode_jalr_c =>
            exec_nxt.state <= S_BRANCH;

          -- memory fence operations --
          when opcode_fence_c =>
            if (exec.ir(instr_funct3_lsb_c) = '1') then -- fence.i
              ctrl_nxt.fence_x <= '1'; -- instruction execute/fetch fence
              exec_nxt.state   <= S_FENCE;
            elsif (or_reduce_f(exec.ir(25 downto 24) or exec.ir(21 downto 20)) = '1') then -- fence with any PRED.rw/SUCC.rw
              ctrl_nxt.fence_r <= exec.ir(25) or exec.ir(21); -- PRED.r or SUCC.r: data read/load (acquire) fence
              ctrl_nxt.fence_w <= exec.ir(24) or exec.ir(20); -- PRED.w or SUCC.w: data write/store (release) fence
              exec_nxt.state   <= S_FENCE;
            else -- NOP
              exec_nxt.state <= S_DISPATCH;
            end if;

          -- FPU: floating-point operations --
          when opcode_fpu_c | opcode_fmadd_c | opcode_fmsub_c | opcode_fnmadd_c | opcode_fnmsub_c =>
            ctrl_nxt.alu_cp_fpu <= '1';
            exec_nxt.state      <= S_ALU_WAIT; -- will be aborted by monitor timeout if FPU is not implemented

          -- CFU: custom / extended RISC-V instructions --
          when opcode_cust0_c | opcode_cust1_c | opcode_op32_c | opcode_op32i_c =>
            ctrl_nxt.alu_cp_cfu <= '1';
            exec_nxt.state      <= S_ALU_WAIT; -- will be aborted by monitor timeout if CFU is not implemented

          -- environment/CSR operation or ILLEGAL opcode --
          when others =>
            if (funct3_v /= funct3_env_c) and (funct3_v /= funct3_zimop_c) then -- no CSR read if environment or may-be operation
              ctrl_nxt.csr_re <= '1';
            end if;
            exec_nxt.state <= S_SYSTEM;

        end case;

      when S_FENCE => -- wait for fences to complete
      -- ------------------------------------------------------------
        if (fenced = '1') then
          if (exec.ir(instr_funct3_lsb_c) = '1') then -- fence.i
            exec_nxt.state <= S_RESTART; -- reset instruction fetch & IPB via branch to next-PC
          else -- fence
            exec_nxt.state <= S_DISPATCH;
          end if;
        end if;

      when S_ALU_WAIT => -- wait for multi-cycle ALU co-processor operation to finish or trap
      -- ------------------------------------------------------------
        ctrl_nxt.alu_op   <= alu_op_cp_c;
        ctrl_nxt.rf_wb_en <= alu_cp_done_i; -- valid RF write-back (won't happen if exception)
        if (alu_cp_done_i = '1') or (or_reduce_f(exc_buf(exc_ialign_c downto exc_iaccess_c)) = '1') then
          exec_nxt.state <= S_DISPATCH;
        end if;

      when S_BRANCH => -- update next-PC on taken branches and jumps
      -- ------------------------------------------------------------
        if CPU_CONSTT_BR_EN or (branch_taken = '1') then
          ctrl_nxt.if_reset <= '1'; -- reset instruction fetch to restart at next-PC (pc2)
        end if;
        if (branch_taken = '1') then -- taken/unconditional branch
          instr_ma     <= alu_add_i(1) and bool_to_ulogic_f(not RISCV_ISA_C); -- branch destination misaligned?
          exec_nxt.pc2 <= alu_add_i(31 downto 1) & '0';
        end if;
        if (exec.ir(instr_opcode_lsb_c+2) = '1') then -- is link operation
          ctrl_nxt.pc_ret   <= exec.pc2(31 downto 1) & '0'; -- output return address
          ctrl_nxt.rf_wb_en <= '1'; -- save return address (won't happen if exception)
        end if;
        exec_nxt.state <= S_DISPATCH;

      when S_MEM_REQ => -- trigger memory request
      -- ------------------------------------------------------------
        if (or_reduce_f(exc_buf(exc_ialign_c downto exc_iaccess_c)) = '0') then -- memory request if no instruction exception
          ctrl_nxt.lsu_req <= '1';
          exec_nxt.state   <= S_MEM_RSP;
        else
          exec_nxt.state <= S_DISPATCH;
        end if;

      when S_MEM_RSP => -- wait for memory response
      -- ------------------------------------------------------------
        if (lsu_wait_i = '0') or (or_reduce_f(exc_buf(exc_laccess_c downto exc_salign_c)) = '1') then -- bus response or load/store exception
          ctrl_nxt.rf_wb_en <= ctrl.lsu_rd; -- write to RF if read operation (won't happen in case of exception)
          exec_nxt.state    <= S_DISPATCH;
        end if;

      when S_SYSTEM => -- CSR/ENVIRONMENT operation; no effect if illegal instruction
      -- ------------------------------------------------------------
        exec_nxt.state <= S_RESTART; -- default: issue restart to let side-effects kick in (#1685)
        if (or_reduce_f(exc_buf(exc_ialign_c downto exc_iaccess_c)) = '0') then -- non-illegal instruction
          if (funct3_v = funct3_env_c) then -- environment instruction
            case exec.ir(instr_imm12_lsb_c+2 downto instr_imm12_lsb_c) is -- three LSBs are sufficient here
              when "000"  => ecall          <= '1';         -- ecall
              when "001"  => ebreak         <= '1';         -- ebreak
              when "010"  => exec_nxt.state <= S_TRAP_EXIT; -- xret
              when "101"  => exec_nxt.state <= S_SLEEP;     -- wfi
              when others => exec_nxt.state <= S_DISPATCH;  -- unknown
            end case;
          elsif (funct3_v /= funct3_zimop_c) and -- write to CSR if not may-be-operation
                ((funct3_v = funct3_csrrw_c) or (funct3_v = funct3_csrrwi_c) or (exec.ir(instr_rs1_msb_c downto instr_rs1_lsb_c) /= "00000")) then
            ctrl_nxt.csr_we <= '1'; -- CSRRW[I]: always write CSR; CSRR[S/C][I]: write CSR if rs1/imm5 is NOT zero
          end if;
        end if;
        -- always write to register file; environment/MOP have rd = zero so this does not hurt --
        ctrl_nxt.rf_wb_en <= '1'; -- won't happen if exception

      when others => -- S_SLEEP / undefined state: halt CPU
      -- ------------------------------------------------------------
        if (or_reduce_f(irq_buf) = '1') or (exc_fire = '1') then -- wake up on enabled pending IRQ or on pending exception
          exec_nxt.state <= S_DISPATCH;
        end if;

    end case;
  end process;

  -- CPU Control Bus Output -----------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  -- machine configuration --
  ctrl_o.misa         <= misa_c;
  ctrl_o.mxisa        <= mxisa_c;
  ctrl_o.mxisah       <= mxisah_c;
  -- instruction fetch --
  ctrl_o.if_reset     <= ctrl_nxt.if_reset; -- this is an ASYNC control signal!
  ctrl_o.if_ready     <= '1' when (exec.state = S_DISPATCH) else '0';
  -- program counter --
  ctrl_o.pc_cur       <= exec.pc(31 downto 1) & '0';
  ctrl_o.pc_nxt       <= exec.pc2(31 downto 1) & '0';
  ctrl_o.pc_ret       <= ctrl.pc_ret(31 downto 1) & '0';
  -- register file --
  ctrl_o.rf_wb_en     <= ctrl.rf_wb_en and (not or_reduce_f(exc_buf(exc_laccess_c downto exc_iaccess_c))); -- write if no sync exception
  ctrl_o.rf_rs1       <= exec.ir(instr_rs1_msb_c downto instr_rs1_lsb_c);
  ctrl_o.rf_rs2       <= exec.ir(instr_rs2_msb_c downto instr_rs2_lsb_c);
  ctrl_o.rf_rs3       <= exec.ir(instr_rs3_msb_c downto instr_rs3_lsb_c);
  ctrl_o.rf_rd        <= exec.ir(instr_rd_msb_c downto instr_rd_lsb_c);
  ctrl_o.rf_zero      <= ctrl.rf_zero;
  -- alu --
  ctrl_o.alu_op       <= ctrl.alu_op;
  ctrl_o.alu_sub      <= ctrl.alu_sub;
  ctrl_o.alu_opa_mux  <= ctrl.alu_opa_mux;
  ctrl_o.alu_opb_mux  <= ctrl.alu_opb_mux;
  ctrl_o.alu_unsigned <= ctrl.alu_unsigned;
  ctrl_o.alu_imm      <= ctrl.alu_imm;
  ctrl_o.alu_cp_alu   <= ctrl.alu_cp_alu and (not or_reduce_f(exc_buf(exc_ialign_c downto exc_iaccess_c))); -- trigger if no instruction exception
  ctrl_o.alu_cp_cfu   <= ctrl.alu_cp_cfu and (not or_reduce_f(exc_buf(exc_ialign_c downto exc_iaccess_c))); -- trigger if no instruction exception
  ctrl_o.alu_cp_fpu   <= ctrl.alu_cp_fpu and (not or_reduce_f(exc_buf(exc_ialign_c downto exc_iaccess_c))); -- trigger if no instruction exception
  ctrl_o.alu_fpu_op   <= ctrl.alu_fpu_op;
  ctrl_o.alu_fpu_rdx  <= ctrl.alu_fpu_rdx;
  -- load/store unit --
  ctrl_o.lsu_req      <= ctrl.lsu_req;
  ctrl_o.lsu_rd       <= ctrl.lsu_rd;
  ctrl_o.lsu_wr       <= ctrl.lsu_wr;
  ctrl_o.lsu_mo_en    <= '1' when (exec.state = S_MEM_REQ) else '0'; -- write memory output registers
  ctrl_o.lsu_mi_en    <= '1' when (exec.state = S_MEM_RSP) else '0'; -- write memory input registers
  ctrl_o.lsu_priv     <= csr.mstatus_mpp when (csr.mstatus_mprv = '1') else csr.prv_level; -- effective privilege level for loads/stores in M-mode
  -- memory ordering --
  ctrl_o.fence_r      <= ctrl.fence_r;
  ctrl_o.fence_w      <= ctrl.fence_w;
  ctrl_o.fence_x      <= ctrl.fence_x;
  -- control and status registers --
  ctrl_o.csr_we       <= ctrl.csr_we;
  ctrl_o.csr_re       <= ctrl.csr_re;
  ctrl_o.csr_addr     <= ctrl.csr_addr;
  ctrl_o.csr_wdata    <= csr_wdata;
  -- counter events --
  ctrl_o.cnt_event    <= cnt_event;
  -- instruction word bit fields --
  ctrl_o.ir_funct3    <= exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c);
  ctrl_o.ir_funct12   <= exec.ir(instr_imm12_msb_c downto instr_imm12_lsb_c);
  ctrl_o.ir_opcode    <= exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c);
  ctrl_o.ir_rvc       <= exec.irc;
  -- status --
  ctrl_o.cpu_exec     <= '1' when (exec.state = S_EXECUTE) else '0';
  ctrl_o.cpu_priv     <= csr.prv_level;
  ctrl_o.cpu_trap     <= trap_enter;
  ctrl_o.cpu_sync_exc <= exc_fire;
  ctrl_o.cpu_debug    <= debug_ctrl.run;

  -- Counter Events -------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  cnt_event(cnt_event_cy_c)       <= '0' when (exec.state = S_SLEEP)                                     else '1'; -- active cycle
  cnt_event(cnt_event_ir_c)       <= '1' when (retired = '1')                                            else '0'; -- retired instr.
  cnt_event(cnt_event_ci_c)       <= '1' when (retired = '1') and (exec.ci = '1')                        else '0'; -- retired compressed instr.
  cnt_event(cnt_event_wait_dis_c) <= '1' when (exec.state = S_DISPATCH) and (frontend_i.valid = '0')     else '0'; -- instruction dispatch wait
  cnt_event(cnt_event_wait_alu_c) <= '1' when (exec.state = S_ALU_WAIT)                                  else '0'; -- multi-cycle ALU wait
  cnt_event(cnt_event_wait_lsu_c) <= '1' when (ctrl.lsu_req = '0') and (exec.state = S_MEM_RSP)          else '0'; -- load/store memory wait
  cnt_event(cnt_event_delta_c)    <= '1' when (ctrl.if_reset = '1') and (exec.ir(6 downto 2) /= "00011") else '0'; -- control flow transfer
  cnt_event(cnt_event_load_c)     <= '1' when (ctrl.lsu_req = '1') and (ctrl.lsu_rd = '1')               else '0'; -- memory load
  cnt_event(cnt_event_store_c)    <= '1' when (ctrl.lsu_req = '1') and (ctrl.lsu_wr = '1')               else '0'; -- memory store
  cnt_event(cnt_event_icmiss_c)   <= '1' when (cache_miss(0) = '1')                                      else '0'; -- i-cache miss
  cnt_event(cnt_event_dcmiss_c)   <= '1' when (cache_miss(1) = '1')                                      else '0'; -- d-cache miss

  -- cache miss event synchronizer --
  cache_misses: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      cache_miss <= (others => '0');
    elsif rising_edge(clk_i) then
      cache_miss <= dc_miss_i & ic_miss_i;
    end if;
  end process;

  -- retire tracking --
  retire_tracking: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      retire_start <= '0';
    elsif rising_edge(clk_i) then
      if (retire_done = '1') then -- instruction completed
        retire_start <= '0';
      elsif (exec.state = S_EXECUTE) and (debug_ctrl.run = '0') then -- instruction started
        retire_start <= '1';
      end if;
    end if;
  end process;

  -- end of tracking --
  retire_done <= '1' when (exec.state = S_DISPATCH) or (exec.state = S_RESTART) else '0';

  -- instruction has retired: execution completed without any sync. exception and without debug-entering breakpoint --
  retired <= '1' when (retire_start = '1') and (retire_done = '1') and (exc_buf(exc_db_brkp_c) = '0') and
             (or_reduce_f(exc_buf(exc_laccess_c downto exc_iaccess_c)) = '0') else '0';

  -- ****************************************************************************************************************************
  -- Illegal Instruction Detection
  -- ****************************************************************************************************************************

  -- CSR Access Check -----------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  csr_check: process(ctrl, exec, csr, debug_ctrl)
  begin
    -- --------------------------------------------------------------------
    -- Available at all
    -- --------------------------------------------------------------------
    case ctrl.csr_addr is

      -- floating-point-unit CSRs --
      when csr_fflags_c | csr_frm_c | csr_fcsr_c =>
        csr_valid(2) <= (or_reduce_f(csr.mstatus_fs) and bool_to_ulogic_f(RISCV_ISA_F)) or bool_to_ulogic_f(RISCV_ISA_Zfinx);

      -- machine trap setup/handling, environment/information registers, etc. --
      when csr_mstatus_c       | csr_mstatush_c  | csr_misa_c    | csr_mie_c    | csr_mtvec_c | csr_mhartid_c    |
           csr_mscratch_c      | csr_mepc_c      | csr_mcause_c  | csr_mip_c    | csr_mtval_c | csr_mconfigptr_c |
           csr_mcountinhibit_c | csr_mvendorid_c | csr_marchid_c | csr_mimpid_c | csr_mxisa_c | csr_mxisah_c =>
        csr_valid(2) <= '1';

      -- machine-controlled user-mode CSRs --
      when csr_mcounteren_c | csr_menvcfg_c | csr_menvcfgh_c =>
        csr_valid(2) <= bool_to_ulogic_f(RISCV_ISA_U);

      -- physical memory protection (PMP) --
      when csr_pmpcfg0_c   | csr_pmpcfg1_c   | csr_pmpcfg2_c   | csr_pmpcfg3_c   | -- lowest 4 configuration registers only
           csr_pmpaddr0_c  | csr_pmpaddr1_c  | csr_pmpaddr2_c  | csr_pmpaddr3_c  | -- lowest 16 address registers only
           csr_pmpaddr4_c  | csr_pmpaddr5_c  | csr_pmpaddr6_c  | csr_pmpaddr7_c  |
           csr_pmpaddr8_c  | csr_pmpaddr9_c  | csr_pmpaddr10_c | csr_pmpaddr11_c |
           csr_pmpaddr12_c | csr_pmpaddr13_c | csr_pmpaddr14_c | csr_pmpaddr15_c =>
        csr_valid(2) <= bool_to_ulogic_f(RISCV_ISA_Smpmp);

      when csr_hpmcounter3_c    | csr_hpmcounter4_c    | csr_hpmcounter5_c    | csr_hpmcounter6_c    |
           csr_hpmcounter7_c    | csr_hpmcounter8_c    | csr_hpmcounter9_c    | csr_hpmcounter10_c   |
           csr_hpmcounter11_c   | csr_hpmcounter12_c   | csr_hpmcounter13_c   | csr_hpmcounter14_c   |
           csr_hpmcounter15_c   | csr_hpmcounter16_c   | csr_hpmcounter17_c   | csr_hpmcounter18_c   |
           csr_hpmcounter19_c   | csr_hpmcounter20_c   | csr_hpmcounter21_c   | csr_hpmcounter22_c   |
           csr_hpmcounter23_c   | csr_hpmcounter24_c   | csr_hpmcounter25_c   | csr_hpmcounter26_c   |
           csr_hpmcounter27_c   | csr_hpmcounter28_c   | csr_hpmcounter29_c   | csr_hpmcounter30_c   |
           csr_hpmcounter31_c   | -- user counters LOW
           csr_hpmcounter3h_c   | csr_hpmcounter4h_c   | csr_hpmcounter5h_c   | csr_hpmcounter6h_c   |
           csr_hpmcounter7h_c   | csr_hpmcounter8h_c   | csr_hpmcounter9h_c   | csr_hpmcounter10h_c  |
           csr_hpmcounter11h_c  | csr_hpmcounter12h_c  | csr_hpmcounter13h_c  | csr_hpmcounter14h_c  |
           csr_hpmcounter15h_c  | csr_hpmcounter16h_c  | csr_hpmcounter17h_c  | csr_hpmcounter18h_c  |
           csr_hpmcounter19h_c  | csr_hpmcounter20h_c  | csr_hpmcounter21h_c  | csr_hpmcounter22h_c  |
           csr_hpmcounter23h_c  | csr_hpmcounter24h_c  | csr_hpmcounter25h_c  | csr_hpmcounter26h_c  |
           csr_hpmcounter27h_c  | csr_hpmcounter28h_c  | csr_hpmcounter29h_c  | csr_hpmcounter30h_c  |
           csr_hpmcounter31h_c  | -- user counters HIGH
           csr_mhpmcounter3_c   | csr_mhpmcounter4_c   | csr_mhpmcounter5_c   | csr_mhpmcounter6_c   |
           csr_mhpmcounter7_c   | csr_mhpmcounter8_c   | csr_mhpmcounter9_c   | csr_mhpmcounter10_c  |
           csr_mhpmcounter11_c  | csr_mhpmcounter12_c  | csr_mhpmcounter13_c  | csr_mhpmcounter14_c  |
           csr_mhpmcounter15_c  | csr_mhpmcounter16_c  | csr_mhpmcounter17_c  | csr_mhpmcounter18_c  |
           csr_mhpmcounter19_c  | csr_mhpmcounter20_c  | csr_mhpmcounter21_c  | csr_mhpmcounter22_c  |
           csr_mhpmcounter23_c  | csr_mhpmcounter24_c  | csr_mhpmcounter25_c  | csr_mhpmcounter26_c  |
           csr_mhpmcounter27_c  | csr_mhpmcounter28_c  | csr_mhpmcounter29_c  | csr_mhpmcounter30_c  |
           csr_mhpmcounter31_c  | -- machine counters LOW
           csr_mhpmcounter3h_c  | csr_mhpmcounter4h_c  | csr_mhpmcounter5h_c  | csr_mhpmcounter6h_c  |
           csr_mhpmcounter7h_c  | csr_mhpmcounter8h_c  | csr_mhpmcounter9h_c  | csr_mhpmcounter10h_c |
           csr_mhpmcounter11h_c | csr_mhpmcounter12h_c | csr_mhpmcounter13h_c | csr_mhpmcounter14h_c |
           csr_mhpmcounter15h_c | csr_mhpmcounter16h_c | csr_mhpmcounter17h_c | csr_mhpmcounter18h_c |
           csr_mhpmcounter19h_c | csr_mhpmcounter20h_c | csr_mhpmcounter21h_c | csr_mhpmcounter22h_c |
           csr_mhpmcounter23h_c | csr_mhpmcounter24h_c | csr_mhpmcounter25h_c | csr_mhpmcounter26h_c |
           csr_mhpmcounter27h_c | csr_mhpmcounter28h_c | csr_mhpmcounter29h_c | csr_mhpmcounter30h_c |
           csr_mhpmcounter31h_c | -- machine counters HIGH
           csr_mhpmevent3_c     | csr_mhpmevent4_c     | csr_mhpmevent5_c     | csr_mhpmevent6_c     |
           csr_mhpmevent7_c     | csr_mhpmevent8_c     | csr_mhpmevent9_c     | csr_mhpmevent10_c    |
           csr_mhpmevent11_c    | csr_mhpmevent12_c    | csr_mhpmevent13_c    | csr_mhpmevent14_c    |
           csr_mhpmevent15_c    | csr_mhpmevent16_c    | csr_mhpmevent17_c    | csr_mhpmevent18_c    |
           csr_mhpmevent19_c    | csr_mhpmevent20_c    | csr_mhpmevent21_c    | csr_mhpmevent22_c    |
           csr_mhpmevent23_c    | csr_mhpmevent24_c    | csr_mhpmevent25_c    | csr_mhpmevent26_c    |
           csr_mhpmevent27_c    | csr_mhpmevent28_c    | csr_mhpmevent29_c    | csr_mhpmevent30_c    |
           csr_mhpmevent31_c => -- machine event configuration (LOW-word only for RV32 without Sscofpmf)
        csr_valid(2) <= bool_to_ulogic_f(RISCV_ISA_Zihpm);

      -- counter and timer CSRs --
      when csr_cycle_c  | csr_time_c  | csr_instret_c  | csr_mcycle_c  | csr_minstret_c |
           csr_cycleh_c | csr_timeh_c | csr_instreth_c | csr_mcycleh_c | csr_minstreth_c =>
        csr_valid(2) <= bool_to_ulogic_f(RISCV_ISA_Zicntr);

      -- counter privilege-mode filtering CSRs --
      when csr_mcyclecfg_c | csr_minstretcfg_c | csr_mcyclecfgh_c | csr_minstretcfgh_c =>
        csr_valid(2) <= bool_to_ulogic_f(RISCV_ISA_Smcntrpmf);

      -- debug-mode CSRs --
      when csr_dcsr_c | csr_dpc_c | csr_dscratch0_c =>
        csr_valid(2) <= bool_to_ulogic_f(RISCV_ISA_Sdext);

      -- trigger module CSRs --
      when csr_tselect_c | csr_tdata1_c | csr_tdata2_c | csr_tdata3_c | csr_tinfo_c =>
        csr_valid(2) <= bool_to_ulogic_f(RISCV_ISA_Sdtrig);

      -- undefined / not implemented --
      when others =>
        csr_valid(2) <= '0';

    end case;

    -- --------------------------------------------------------------------
    -- R/W capabilities
    -- --------------------------------------------------------------------
    if (ctrl.csr_addr(11 downto 10) = "11") and -- CSR is read-only
       ((exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) = funct3_csrrw_c)  or -- will always write to CSR
        (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) = funct3_csrrwi_c) or -- will always write to CSR
        (exec.ir(instr_rs1_msb_c downto instr_rs1_lsb_c) /= "00000")) then -- clear/set instructions: write to CSR only if rs1/imm5 is NOT zero
      csr_valid(1) <= '0'; -- invalid access
    else
      csr_valid(1) <= '1'; -- access granted
    end if;

    -- --------------------------------------------------------------------
    -- Privilege level
    -- --------------------------------------------------------------------
    if (ctrl.csr_addr(11 downto 4) = csr_dcsr_c(11 downto 4)) and -- debug-mode-only CSR?
       RISCV_ISA_Sdext and (debug_ctrl.run = '0') then -- debug-mode implemented and not running?
      csr_valid(0) <= '0'; -- invalid access
    elsif (RISCV_ISA_Zicntr or RISCV_ISA_Zihpm) and RISCV_ISA_U and (csr.prv_level = '0') and -- any user-mode counters available and in U-mode?
          (ctrl.csr_addr(11 downto 8) = "1100") and (ctrl.csr_addr(6 downto 5) = "00") and -- U-mode counter CSRs
          (csr.mcounteren(to_integer(unsigned(ctrl.csr_addr(4 downto 0)))) = '0') then -- U-mode counter access not permitted by mcounteren
      csr_valid(0) <= '0'; -- invalid access
    elsif (ctrl.csr_addr(9 downto 8) /= "00") and (csr.prv_level = '0') then -- invalid privilege level
      csr_valid(0) <= '0'; -- invalid access
    else
      csr_valid(0) <= '1'; -- access granted
    end if;
  end process;

  -- Illegal Instruction Check --------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  inst_check: process(exec, csr, csr_valid, debug_ctrl)
  begin
    illegal_cmd <= '1'; -- default: illegal
    case exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c) is -- check entire opcode

      -- U-type instructions --
      when opcode_lui_c | opcode_auipc_c | opcode_jal_c =>
        illegal_cmd <= '0'; -- all encodings are valid

      -- jump-and-link with register --
      when opcode_jalr_c =>
        if (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) = "000") then
          illegal_cmd <= '0';
        end if;

      -- conditional branch --
      when opcode_branch_c =>
        if (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c+1) /= "01") or RISCV_ISA_Zibi then
          illegal_cmd <= '0';
        end if;

      -- memory load --
      when opcode_load_c =>
        case exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) is
          when funct3_lb_c | funct3_lh_c | funct3_lw_c | funct3_lbu_c | funct3_lhu_c => illegal_cmd <= '0';
          when others => illegal_cmd <= '1';
        end case;

      -- memory store --
      when opcode_store_c =>
        case exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) is
          when funct3_sb_c | funct3_sh_c | funct3_sw_c => illegal_cmd <= '0';
          when others => illegal_cmd <= '1';
        end case;

      -- FPU memory load/store --
      when opcode_fload_c | opcode_fstore_c =>
        if RISCV_ISA_F and (csr.mstatus_fs /= "00") and (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) = "010") then -- word-quantity only
          illegal_cmd <= '0';
        end if;

      -- atomic memory operation --
      when opcode_amo_c =>
        if (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) = "010") then -- word-quantity only
          case exec.ir(instr_funct5_msb_c downto instr_funct5_lsb_c) is
            when "00001" | "00000" | "00100" | "01100" | "01000" | "10000" | "10100" | "11000" | "11100" => illegal_cmd <= not bool_to_ulogic_f(RISCV_ISA_Zaamo);
            when "00010" => illegal_cmd <= (not bool_to_ulogic_f(RISCV_ISA_Zalrsc)) or or_reduce_f(exec.ir(instr_rs2_msb_c downto instr_rs2_lsb_c)); -- LR
            when "00011" => illegal_cmd <= not bool_to_ulogic_f(RISCV_ISA_Zalrsc); -- SC
            when others  => illegal_cmd <= '1';
          end case;
        end if;

      -- FPU operations --
      when opcode_fpu_c | opcode_fmadd_c | opcode_fmsub_c | opcode_fnmadd_c | opcode_fnmsub_c =>
        if ((csr.mstatus_fs /= "00") and RISCV_ISA_F) or RISCV_ISA_Zfinx then
          illegal_cmd <= '0';
        end if;

      -- ALU[I] / OP32 / custom operations --
      when opcode_alu_c | opcode_alui_c | opcode_op32_c | opcode_op32i_c | opcode_cust0_c | opcode_cust1_c =>
        illegal_cmd <= '0'; -- [NOTE] valid if not terminated/invalidated by the "instruction execution monitor"

      -- memory ordering --
      when opcode_fence_c =>
        if (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c+1) = funct3_fence_c(2 downto 1)) then
          illegal_cmd <= '0';
        end if;

      -- system instruction / may-be-operations / CSR access --
      when opcode_system_c =>
        if (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) = funct3_env_c) then -- system environment
          if (exec.ir(instr_rs1_msb_c downto instr_rs1_lsb_c) = "00000") and (exec.ir(instr_rd_msb_c downto instr_rd_lsb_c) = "00000") then
            case exec.ir(instr_imm12_msb_c downto instr_imm12_lsb_c) is
              when funct12_ecall_c  => illegal_cmd <= '0'; -- ecall is always allowed
              when funct12_ebreak_c => illegal_cmd <= '0'; -- ebreak is always allowed
              when funct12_mret_c   => illegal_cmd <= (not csr.prv_level) or debug_ctrl.run; -- mret allowed in (real/non-debug) M-mode only
              when funct12_dret_c   => illegal_cmd <= not debug_ctrl.run; -- dret allowed in debug mode only
              when funct12_wfi_c    => illegal_cmd <= (not csr.prv_level) and csr.mstatus_tw; -- wfi allowed in M-mode or if TW is zero
              when others           => illegal_cmd <= '1'; -- undefined
            end case;
          end if;
        elsif (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) = funct3_zimop_c) then
          if RISCV_ISA_Zimop and (exec.ir(31) = '1') and (exec.ir(29 downto 28) = "00") and ((exec.ir(25) = '1') or (exec.ir(25 downto 22) = "0111")) then
            illegal_cmd <= '0';
          else
            illegal_cmd <= '1';
          end if;
        elsif (csr_valid = "111") then -- valid CSR operation
          illegal_cmd <= '0';
        end if;

      -- undefined/unimplemented/illegal opcode --
      when others =>
        illegal_cmd <= '1';

    end case;
  end process;

  -- Illegal Register Check -----------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  reg_check_enabled:
  if RISCV_ISA_E generate
    reg_check: process(exec.ir)
      variable xreg_v : std_ulogic_vector(3 downto 0); -- used x-registers: rs3, rs2, rs1, rd
    begin
      -- determine usage of x registers --
      xreg_v := (others => '0'); -- default: no registers used
      case exec.ir(instr_opcode_msb_c downto instr_opcode_lsb_c) is
        when opcode_lui_c | opcode_auipc_c | opcode_jal_c => -- U/J-type
          xreg_v := "0001";
        when opcode_jalr_c | opcode_load_c | opcode_alui_c => -- I-type
          xreg_v := "0011";
        when opcode_fload_c | opcode_fstore_c =>
          xreg_v := "0010";
        when opcode_store_c =>
          xreg_v := "0110";
        when opcode_branch_c =>
          xreg_v(1) := '1';
          xreg_v(2) := not bool_to_ulogic_f(RISCV_ISA_Zibi and (exec.ir(instr_funct3_msb_c) = '0') and (exec.ir(instr_funct3_msb_c-1) = '1')); -- Zibi: rs2 field = imm
        when opcode_alu_c | opcode_amo_c => -- R-type
          xreg_v := "0111";
        when opcode_fpu_c => -- FPU operation
          if RISCV_ISA_Zfinx then -- all operands are x-registers
            xreg_v := "0111";
          elsif RISCV_ISA_F then
            if (exec.ir(31 downto 28) = "1100") or (exec.ir(31 downto 28) = "1110") or (exec.ir(31 downto 28) = "1010") then -- fcvt.w, fmv.x, fclass, feq/flt/fle
              xreg_v(0) := '1'; -- rd is x-register
            end if;
            if (exec.ir(31 downto 28) = "1101") or (exec.ir(31 downto 28) = "1111") then -- fcvt.s, fmv.w
              xreg_v(1) := '1'; -- rs1 is x-register
            end if;
          end if;
        when opcode_fmadd_c | opcode_fmsub_c | opcode_fnmadd_c | opcode_fnmsub_c => -- fused FPU operations
          if RISCV_ISA_Zfinx then
            xreg_v := "1111";
          end if;
        when opcode_system_c =>
          xreg_v(0) := '1';
          if RISCV_ISA_Zimop and (exec.ir(instr_funct3_msb_c downto instr_funct3_lsb_c) = funct3_zimop_c) then
            xreg_v(1) := '1';
            xreg_v(2) := exec.ir(25); -- mop.rr uses rs2
          else -- CSR: rs1 is a register for csrrw/s/c, uimm for csrrwi/si/ci (and unused for env)
            xreg_v(1) := not exec.ir(instr_funct3_msb_c);
          end if;
        when others => null;
      end case;
      -- any access above x15? --
      illegal_reg <= (xreg_v(3) and exec.ir(instr_rs3_msb_c)) or -- rs3
                     (xreg_v(2) and exec.ir(instr_rs2_msb_c)) or -- rs2
                     (xreg_v(1) and exec.ir(instr_rs1_msb_c)) or -- rs1
                     (xreg_v(0) and exec.ir(instr_rd_msb_c));    -- rd
    end process;
  end generate;

  reg_check_disabled:
  if not RISCV_ISA_E generate
    illegal_reg <= '0';
  end generate;

  -- Instruction Execution Monitor ----------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  multi_cycle_monitor: process(clk_i)
  begin -- trap if multi-cycle instruction does not complete within a bound time
    if rising_edge(clk_i) then
      if (exec.state = S_ALU_WAIT) then
        monitor_cnt <= std_ulogic_vector(unsigned(monitor_cnt) + 1);
      else
        monitor_cnt <= (others => '0');
      end if;
    end if;
  end process;

  -- Illegal Operation Check ----------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  instr_il <= '1' when ((exec.state = S_EXECUTE) or (exec.state = S_ALU_WAIT)) and -- check execution states
                       ((monitor_cnt(alu_cp_tmo_c) = '1') or (illegal_cmd = '1') or (illegal_reg = '1')) else '0'; -- timeout or illegal

  -- ****************************************************************************************************************************
  -- Trap Control
  -- ****************************************************************************************************************************

  -- Trap Buffer ----------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  trap_buffer: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      irq_pnd <= (others => '0');
      irq_buf <= (others => '0');
      exc_buf <= (others => '0');
    elsif rising_edge(clk_i) then
      -- interrupt pending: synchronize requests --
      irq_pnd(irq_db_halt_c)                      <= irq_debug_i;
      irq_pnd(irq_firq15_c downto irq_firq0_c)    <= irq_fast_i;
      irq_pnd(irq_mei_irq_c downto irq_msi_irq_c) <= irq_machine_i;
      -- interrupt buffer: local feedback to ensure requests stay active until trap has started --
      irq_buf(irq_db_halt_c) <= (irq_pnd(irq_db_halt_c) and (not debug_ctrl.run)) or (trap_pend and irq_buf(irq_db_halt_c));
      irq_buf(irq_msi_irq_c) <= (irq_pnd(irq_msi_irq_c) and csr.mie_msi)          or (trap_pend and irq_buf(irq_msi_irq_c));
      irq_buf(irq_mei_irq_c) <= (irq_pnd(irq_mei_irq_c) and csr.mie_mei)          or (trap_pend and irq_buf(irq_mei_irq_c));
      irq_buf(irq_mti_irq_c) <= (irq_pnd(irq_mti_irq_c) and csr.mie_mti)          or (trap_pend and irq_buf(irq_mti_irq_c));
      for i in 0 to 15 loop
        irq_buf(irq_firq0_c+i) <= (irq_pnd(irq_firq0_c+i) and csr.mie_firq(i)) or (trap_pend and irq_buf(irq_firq0_c+i));
      end loop;
      -- exception buffer: accumulate exception requests; clear all requests at once when trap starts --
      exc_buf(exc_iaccess_c) <= (exc_buf(exc_iaccess_c) or instr_be)          and (not trap_enter);
      exc_buf(exc_illegal_c) <= (exc_buf(exc_illegal_c) or instr_il)          and (not trap_enter);
      exc_buf(exc_ialign_c)  <= (exc_buf(exc_ialign_c)  or instr_ma)          and (not trap_enter);
      exc_buf(exc_ecall_c)   <= (exc_buf(exc_ecall_c)   or ecall)             and (not trap_enter);
      exc_buf(exc_ebreak_c)  <= (exc_buf(exc_ebreak_c)  or ebreak_exc)        and (not trap_enter);
      exc_buf(exc_salign_c)  <= (exc_buf(exc_salign_c)  or lsu_err_i(2))      and (not trap_enter);
      exc_buf(exc_lalign_c)  <= (exc_buf(exc_lalign_c)  or lsu_err_i(0))      and (not trap_enter);
      exc_buf(exc_saccess_c) <= (exc_buf(exc_saccess_c) or lsu_err_i(3))      and (not trap_enter);
      exc_buf(exc_laccess_c) <= (exc_buf(exc_laccess_c) or lsu_err_i(1))      and (not trap_enter);
      exc_buf(exc_db_brkp_c) <= (exc_buf(exc_db_brkp_c) or debug_ctrl.ebreak) and (not trap_enter);
      exc_buf(exc_db_trig_c) <= (exc_buf(exc_db_trig_c) or debug_ctrl.hwtrig) and (not trap_enter);
      exc_buf(exc_db_step_c) <= (exc_buf(exc_db_step_c) or debug_ctrl.step)   and (not step_done); -- keep active until we're in debug-mode
    end if;
  end process;

  -- environment break exception trigger --
  ebreak_exc <= (ebreak and (    csr.prv_level) and (not csr.dcsr_ebreakm) and (not debug_ctrl.run)) or -- M-mode trap on M-ebreak
                (ebreak and (not csr.prv_level) and (not csr.dcsr_ebreaku) and (not debug_ctrl.run));   -- M-mode trap on U-ebreak

  -- debug-mode entry due to single-step completion --
  step_done <= (debug_ctrl.run or (trap_enter and ecause(5))) when RISCV_ISA_Sdext else '1';

  -- Trap Triggers --------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  trap_pending: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      trap_pend <= '0';
    elsif rising_edge(clk_i) then
      if (trap_enter = '1') then -- start of trap acknowledged by execute engine
        trap_pend <= '0';
      elsif (exc_fire = '1') or (or_reduce_f(irq_fire) = '1') then -- trap trigger
        trap_pend <= '1';
      end if;
    end if;
  end process;

  -- any sync. exception? --
  exc_fire <= or_reduce_f(exc_buf); -- cannot be masked

  -- any system interrupt? --
  irq_fire(0) <= '1' when
    (or_reduce_f(irq_buf(irq_firq15_c downto irq_msi_irq_c)) = '1') and -- pending system IRQ
    ((csr.mstatus_mie = '1') or (csr.prv_level = priv_mode_u_c)) and -- IRQ only when in M-mode and MIE=1 OR when in U-mode
    (debug_ctrl.run = '0') and (csr.dcsr_step = '0') else '0'; -- no system IRQs when in debug-mode / during single-stepping

  -- debug halt request interrupt? --
  irq_fire(1) <= (irq_buf(irq_db_halt_c) and (not debug_ctrl.run)) when RISCV_ISA_Sdext else '0'; -- block when already in debug mode

  -- Trap Priority Encoder ------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  ecause <=
    -- standard RISC-V synchronous exceptions --
    trap_iaf_c     when (exc_buf(exc_iaccess_c) = '1') else -- instruction access fault
    trap_iil_c     when (exc_buf(exc_illegal_c) = '1') else -- illegal instruction
    trap_ima_c     when (exc_buf(exc_ialign_c)  = '1') else -- instruction address misaligned
    trap_env       when (exc_buf(exc_ecall_c)   = '1') else -- environment call from U/M-mode
    trap_brk_c     when (exc_buf(exc_ebreak_c)  = '1') else -- environment breakpoint
    trap_sma_c     when (exc_buf(exc_salign_c)  = '1') else -- store address misaligned
    trap_lma_c     when (exc_buf(exc_lalign_c)  = '1') else -- load address misaligned
    trap_saf_c     when (exc_buf(exc_saccess_c) = '1') else -- store access fault
    trap_laf_c     when (exc_buf(exc_laccess_c) = '1') else -- load access fault
    -- standard RISC-V debug-mode traps --
    trap_db_halt_c when (irq_buf(irq_db_halt_c) = '1') and RISCV_ISA_Sdext  else -- external halt request
    trap_db_trig_c when (exc_buf(exc_db_trig_c) = '1') and RISCV_ISA_Sdtrig else -- hardware trigger
    trap_db_brkp_c when (exc_buf(exc_db_brkp_c) = '1') and RISCV_ISA_Sdext  else -- breakpoint
    trap_db_step_c when (exc_buf(exc_db_step_c) = '1') and RISCV_ISA_Sdext  else -- single stepping
    -- NEORV32-specific fast interrupts --
    trap_firq0_c   when (irq_buf(irq_firq0_c)   = '1') else -- fast interrupt channel 0
    trap_firq1_c   when (irq_buf(irq_firq1_c)   = '1') else -- fast interrupt channel 1
    trap_firq2_c   when (irq_buf(irq_firq2_c)   = '1') else -- fast interrupt channel 2
    trap_firq3_c   when (irq_buf(irq_firq3_c)   = '1') else -- fast interrupt channel 3
    trap_firq4_c   when (irq_buf(irq_firq4_c)   = '1') else -- fast interrupt channel 4
    trap_firq5_c   when (irq_buf(irq_firq5_c)   = '1') else -- fast interrupt channel 5
    trap_firq6_c   when (irq_buf(irq_firq6_c)   = '1') else -- fast interrupt channel 6
    trap_firq7_c   when (irq_buf(irq_firq7_c)   = '1') else -- fast interrupt channel 7
    trap_firq8_c   when (irq_buf(irq_firq8_c)   = '1') else -- fast interrupt channel 8
    trap_firq9_c   when (irq_buf(irq_firq9_c)   = '1') else -- fast interrupt channel 9
    trap_firq10_c  when (irq_buf(irq_firq10_c)  = '1') else -- fast interrupt channel 10
    trap_firq11_c  when (irq_buf(irq_firq11_c)  = '1') else -- fast interrupt channel 11
    trap_firq12_c  when (irq_buf(irq_firq12_c)  = '1') else -- fast interrupt channel 12
    trap_firq13_c  when (irq_buf(irq_firq13_c)  = '1') else -- fast interrupt channel 13
    trap_firq14_c  when (irq_buf(irq_firq14_c)  = '1') else -- fast interrupt channel 14
    trap_firq15_c  when (irq_buf(irq_firq15_c)  = '1') else -- fast interrupt channel 15
    -- standard RISC-V interrupts --
    trap_mei_c     when (irq_buf(irq_mei_irq_c) = '1') else -- machine external interrupt (MEI)
    trap_msi_c     when (irq_buf(irq_msi_irq_c) = '1') else -- machine software interrupt (MSI)
    trap_mti_c;  --when (irq_buf(irq_mti_irq_c) = '1') else -- machine timer interrupt (MTI)

  -- environment call helper --
  trap_env <= trap_env_c(6 downto 2) & csr.prv_level & csr.prv_level;

  -- exception program counter: async. interrupt or sync. exception? --
  epc <= exec.pc2 when (ecause(6) = '1') else exec.pc;

  -- ****************************************************************************************************************************
  -- On-Chip Debugger: CPU Debug-Mode
  -- ****************************************************************************************************************************

  -- Debug-Mode Control ---------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  debug_mode_enabled:
  if RISCV_ISA_Sdext generate

    -- debug mode active? --
    debug_control: process(rstn_i, clk_i)
    begin
      if (rstn_i = '0') then
        debug_ctrl.run <= '0';
      elsif rising_edge(clk_i) then
        if (trap_enter = '1') and (ecause(5) = '1') then -- entry event
          debug_ctrl.run <= '1';
        elsif (trap_exit = '1') then -- exit event
          debug_ctrl.run <= '0';
        end if;
      end if;
    end process;

    -- debug mode entry triggers --
    debug_ctrl.step   <= (csr.dcsr_step and (not debug_ctrl.run)) when (exec.state = S_EXECUTE) else '0'; -- single-step mode
    debug_ctrl.hwtrig <= hwtrig_i and (not debug_ctrl.run); -- enter debug-mode by HW trigger module
    debug_ctrl.ebreak <= ebreak and (debug_ctrl.run or ((    csr.prv_level) and csr.dcsr_ebreakm) or -- debug on M-ebreak
                                                       ((not csr.prv_level) and csr.dcsr_ebreaku));  -- debug on U-ebreak

  end generate;

  -- Sdext ISA extension not enabled --
  debug_mode_disabled:
  if not RISCV_ISA_Sdext generate
    debug_ctrl.run    <= '0';
    debug_ctrl.step   <= '0';
    debug_ctrl.hwtrig <= '0';
    debug_ctrl.ebreak <= '0';
  end generate;

  -- Debug Control and Status Register (dcsr) - Read-Back -----------------------------------
  -- -------------------------------------------------------------------------------------------
  dcsr_rdata(31 downto 28) <= "0100"; -- xdebugver: external debug support compatible to spec. version 1.0
  dcsr_rdata(27 downto 16) <= (others => '0'); -- not implemented
  dcsr_rdata(15)           <= csr.dcsr_ebreakm; -- ebreakm: normal trap or debug-enter on M-ebreak
  dcsr_rdata(14)           <= '0'; -- reserved
  dcsr_rdata(13)           <= '0'; -- ebreaks: supervisor mode not implemented
  dcsr_rdata(12)           <= csr.dcsr_ebreaku when RISCV_ISA_U else '0'; -- ebreaku: normal trap or debug-enter on U-ebreak
  dcsr_rdata(11)           <= '0'; -- stepie: interrupts are disabled during single-stepping
  dcsr_rdata(10)           <= '1'; -- stopcount: standard counters and HPMs are stopped when in debug mode
  dcsr_rdata(9)            <= '0'; -- stoptime: timers increment as usual
  dcsr_rdata(8 downto 6)   <= csr.dcsr_cause; -- debug mode entry cause
  dcsr_rdata(5)            <= '0'; -- v: virtualization not supported
  dcsr_rdata(4)            <= '1'; -- mprven: mstatus.mprv is also evaluated in debug mode
  dcsr_rdata(3)            <= '0'; -- nmip: no pending non-maskable interrupt
  dcsr_rdata(2)            <= csr.dcsr_step; -- step: single-step mode
  dcsr_rdata(1 downto 0)   <= (others => csr.dcsr_prv); -- prv: privilege level when debug mode was entered

  -- ****************************************************************************************************************************
  -- Control and Status Registers (CSRs)
  -- ****************************************************************************************************************************

  -- CSR Write-Data ALU ---------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  csr_alu: process(exec.ir, rf_rs1_i, csr_rdata)
    variable opb_v : std_ulogic_vector(31 downto 0);
  begin
    if (exec.ir(instr_funct3_msb_c) = '0') then
      opb_v := rf_rs1_i;
    else
      opb_v := replicate_f('0', 32-5) & exec.ir(19 downto 15);
    end if;
    case exec.ir(instr_funct3_msb_c-1 downto instr_funct3_lsb_c) is
      when "10"   => csr_wdata <= csr_rdata or opb_v; -- set
      when "11"   => csr_wdata <= csr_rdata and (not opb_v); -- clear
      when others => csr_wdata <= opb_v; -- write
    end case;
  end process;

  -- CSR Write Access -----------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  csr_write_access: process(rstn_i, clk_i)
  begin
    if (rstn_i = '0') then
      csr.prv_level    <= priv_mode_m_c;
      csr.mstatus_mie  <= '0';
      csr.mstatus_mpie <= '0';
      csr.mstatus_mpp  <= '0';
      csr.mstatus_mprv <= '0';
      csr.mstatus_fs   <= (others => '0');
      csr.mstatus_tw   <= '0';
      csr.mie_msi      <= '0';
      csr.mie_mei      <= '0';
      csr.mie_mti      <= '0';
      csr.mie_firq     <= (others => '0');
      csr.mepc         <= (others => '0');
      csr.mcause       <= (others => '0');
      csr.mtvec        <= (others => '0');
      csr.mtval        <= (others => '0');
      csr.mscratch     <= (others => '0');
      csr.mcounteren   <= (others => '0');
      csr.dcsr_ebreakm <= '0';
      csr.dcsr_ebreaku <= '0';
      csr.dcsr_step    <= '0';
      csr.dcsr_prv     <= '0';
      csr.dcsr_cause   <= (others => '0');
      csr.dpc          <= (others => '0');
      csr.dscratch0    <= (others => '0');
    elsif rising_edge(clk_i) then
      -- --------------------------------------------------------------------
      -- Automatic CSR update
      -- --------------------------------------------------------------------
      csr.mstatus_fs <= csr.mstatus_fs or ctx_fs_i;

      -- --------------------------------------------------------------------
      -- Software CSR access
      -- --------------------------------------------------------------------
      if (ctrl.csr_we = '1') then
        case ctrl.csr_addr is
          when csr_mstatus_c => -- machine status register (low word)
            csr.mstatus_mie  <= csr_wdata(3);
            csr.mstatus_mpie <= csr_wdata(7);
            csr.mstatus_mpp  <= and_reduce_f(csr_wdata(12 downto 11)); -- everything != M will fall back to U
            csr.mstatus_mprv <= csr_wdata(17);
            csr.mstatus_fs   <= csr_wdata(14 downto 13);
            csr.mstatus_tw   <= csr_wdata(21);
          when csr_mie_c => -- machine interrupt enable
            csr.mie_msi  <= csr_wdata(3);
            csr.mie_mti  <= csr_wdata(7);
            csr.mie_mei  <= csr_wdata(11);
            csr.mie_firq <= csr_wdata(31 downto 16);
          when csr_mtvec_c => -- machine trap-handler base + mode
            if (csr_wdata(1 downto 0) = "01") then -- vectored mode
              csr.mtvec <= csr_wdata(31 downto 7) & "00000" & "01"; -- enforce alignment
            else -- direct mode (fallback for reserved modes)
              csr.mtvec <= csr_wdata(31 downto 2) & "00";
            end if;
          when csr_mcounteren_c => -- machine counter access enable
            csr.mcounteren <= csr_wdata;
          when csr_mscratch_c => -- machine scratch
            csr.mscratch <= csr_wdata;
          when csr_mepc_c => -- machine exception program counter
            csr.mepc <= csr_wdata(31 downto 1) & '0';
          when csr_mcause_c => -- machine trap cause
            csr.mcause <= csr_wdata(31) & csr_wdata(4 downto 0);
          when csr_mtval_c => -- machine trap value
            csr.mtval <= csr_wdata;
          when csr_dcsr_c => -- debug mode control and status
            csr.dcsr_step    <= csr_wdata(2);
            csr.dcsr_ebreaku <= csr_wdata(12);
            csr.dcsr_ebreakm <= csr_wdata(15);
            csr.dcsr_prv     <= and_reduce_f(csr_wdata(1 downto 0)); -- everything != M will fall back to U
          when csr_dpc_c => -- debug mode program counter
            csr.dpc <= csr_wdata(31 downto 1) & '0';
          when csr_dscratch0_c => -- debug mode scratch register 0
            csr.dscratch0 <= csr_wdata;
          when others => -- undefined or implemented somewhere else
            null;
        end case;

      -- --------------------------------------------------------------------
      -- Hardware CSR access: trap enter
      -- --------------------------------------------------------------------
      elsif (trap_enter = '1') then
        if (debug_ctrl.run = '0') then -- no CSR update when in debug-mode
          if RISCV_ISA_Sdext and (ecause(5) = '1') then -- trap to debug-mode
            csr.prv_level  <= priv_mode_m_c;
            csr.dcsr_cause <= ecause(2 downto 0);
            csr.dcsr_prv   <= csr.prv_level;
            csr.dpc        <= epc(31 downto 1) & '0';
          else -- trap to machine-mode
            csr.prv_level    <= priv_mode_m_c;
            csr.mstatus_mpp  <= csr.prv_level;
            csr.mstatus_mie  <= '0';
            csr.mstatus_mpie <= csr.mstatus_mie;
            csr.mcause       <= ecause(6) & ecause(4 downto 0);
            csr.mepc         <= epc(31 downto 1) & '0';
            if (ecause(6) = '0') then -- sync. exception
              if (ecause(2) = '1') then -- load/store misaligned/access fault
                csr.mtval <= lsu_mar_i;
              elsif (ecause(1 downto 0) = "10") then -- illegal instruction
                if RISCV_ISA_C and (exec.ci = '1') then
                  csr.mtval <= x"0000" & exec.irc;
                else
                  csr.mtval <= exec.ir;
                end if;
              elsif (not RISCV_ISA_C) and (ecause(1 downto 0) = "00") then -- instruction address misaligned
                csr.mtval <= exec.pc2;
              else -- everything else
                csr.mtval <= (others => '0');
              end if;
            else -- interrupt
              csr.mtval <= (others => '0');
            end if;
          end if;
        end if;

      -- --------------------------------------------------------------------
      -- Hardware CSR access: trap exit
      -- --------------------------------------------------------------------
      elsif (trap_exit = '1') then
        if RISCV_ISA_Sdext and (debug_ctrl.run = '1') then -- return from debug-mode
          csr.prv_level <= csr.dcsr_prv;
          if (csr.dcsr_prv /= priv_mode_m_c) then
            csr.mstatus_mprv <= '0'; -- clear if return to priv. level less than M
          end if;
        else -- return from machine-mode trap
          csr.prv_level <= csr.mstatus_mpp;
          if (csr.mstatus_mpp /= priv_mode_m_c) then
            csr.mstatus_mprv <= '0'; -- clear if return to priv. level less than M
          end if;
          csr.mstatus_mpp  <= priv_mode_u_c; -- set to least-privileged level that is supported
          csr.mstatus_mie  <= csr.mstatus_mpie;
          csr.mstatus_mpie <= '1';
        end if;
      end if;

      -- --------------------------------------------------------------------
      -- Override: terminate unavailable registers and bits
      -- --------------------------------------------------------------------
      -- no base counters --
      if not RISCV_ISA_Zicntr then
        csr.mcounteren(2 downto 0) <= (others => '0');
      end if;
      -- no HPM counters --
      if not RISCV_ISA_Zihpm then
        csr.mcounteren(31 downto 3) <= (others => '0');
      end if;
      -- no user mode --
      if not RISCV_ISA_U then
        csr.prv_level    <= priv_mode_m_c;
        csr.mstatus_mpp  <= priv_mode_m_c;
        csr.mstatus_mprv <= '0';
        csr.mstatus_tw   <= '0';
        csr.dcsr_ebreaku <= '0';
        csr.dcsr_prv     <= priv_mode_m_c;
        csr.mcounteren   <= (others => '0');
      end if;
      -- no debug mode --
      if not RISCV_ISA_Sdext then
        csr.dcsr_ebreakm <= '0';
        csr.dcsr_step    <= '0';
        csr.dcsr_ebreaku <= '0';
        csr.dcsr_prv     <= priv_mode_m_c;
        csr.dcsr_cause   <= (others => '0');
        csr.dpc          <= (others => '0');
        csr.dscratch0    <= (others => '0');
      end if;
      -- no compressed instructions --
      if not RISCV_ISA_C then
        csr.mepc(1) <= '0'; -- xPC[1] is masked when IALIGN == 32
        csr.dpc(1)  <= '0';
      end if;
      -- no F extension --
      if not RISCV_ISA_F then
        csr.mstatus_fs <= (others => '0');
      end if;

    end if;
  end process;

  -- CSR Read Access ------------------------------------------------------------------------
  -- -------------------------------------------------------------------------------------------
  csr_read_access: process(clk_i)
  begin
    if rising_edge(clk_i) then
      csr_rdata <= (others => '0'); -- output all-zero if there is no CSR read operation
      if (ctrl.csr_re = '1') then
        case ctrl.csr_addr is
          -- --------------------------------------------------------------------
          -- machine trap setup
          -- --------------------------------------------------------------------
          when csr_mstatus_c => -- machine status register, low word
            csr_rdata(3)  <= csr.mstatus_mie;
            csr_rdata(7)  <= csr.mstatus_mpie;
            csr_rdata(11) <= csr.mstatus_mpp;
            csr_rdata(12) <= csr.mstatus_mpp;
            csr_rdata(13) <= csr.mstatus_fs(0) and bool_to_ulogic_f(RISCV_ISA_F);
            csr_rdata(14) <= csr.mstatus_fs(1) and bool_to_ulogic_f(RISCV_ISA_F);
            csr_rdata(15) <= ctx_xs_i(0) and bool_to_ulogic_f(RISCV_ISA_Xcfu);
            csr_rdata(16) <= ctx_xs_i(1) and bool_to_ulogic_f(RISCV_ISA_Xcfu);
            csr_rdata(17) <= csr.mstatus_mprv;
            csr_rdata(21) <= csr.mstatus_tw and bool_to_ulogic_f(RISCV_ISA_U);
            csr_rdata(31) <= (and_reduce_f(ctx_xs_i) and bool_to_ulogic_f(RISCV_ISA_Xcfu)) or (and_reduce_f(csr.mstatus_fs) and bool_to_ulogic_f(RISCV_ISA_F));
          when csr_misa_c => -- ISA and extensions
            csr_rdata <= misa_c;
          when csr_mie_c => -- machine interrupt-enable register
            csr_rdata(3)  <= csr.mie_msi;
            csr_rdata(7)  <= csr.mie_mti;
            csr_rdata(11) <= csr.mie_mei;
            csr_rdata(31 downto 16) <= csr.mie_firq;
          when csr_mtvec_c => -- machine trap-handler base address
            csr_rdata <= csr.mtvec;
          when csr_mcounteren_c => -- machine counter enable register
            if RISCV_ISA_U and (RISCV_ISA_Zicntr or RISCV_ISA_Zihpm) then
              csr_rdata <= csr.mcounteren;
            end if;
          -- --------------------------------------------------------------------
          -- machine trap handling
          -- --------------------------------------------------------------------
          when csr_mscratch_c => -- machine scratch register
            csr_rdata <= csr.mscratch;
          when csr_mepc_c => -- machine exception program counter
            csr_rdata <= csr.mepc(31 downto 1) & '0';
          when csr_mcause_c => -- machine trap cause
            csr_rdata(4 downto 0) <= csr.mcause(4 downto 0);
            csr_rdata(31) <= csr.mcause(5);
          when csr_mtval_c => -- machine trap value
            csr_rdata <= csr.mtval;
          when csr_mip_c => -- machine interrupt pending
            csr_rdata(3)  <= irq_pnd(irq_msi_irq_c);
            csr_rdata(7)  <= irq_pnd(irq_mti_irq_c);
            csr_rdata(11) <= irq_pnd(irq_mei_irq_c);
            csr_rdata(31 downto 16) <= irq_pnd(irq_firq15_c downto irq_firq0_c);
          -- --------------------------------------------------------------------
          -- machine information
          -- --------------------------------------------------------------------
          when csr_mvendorid_c => csr_rdata <= VENDOR_ID; -- vendor ID
          when csr_marchid_c   => csr_rdata <= x"00000013"; -- architecture ID
          when csr_mimpid_c    => csr_rdata <= hw_version_c; -- implementation ID
          when csr_mhartid_c   => csr_rdata <= std_ulogic_vector(to_unsigned(HART_ID, 32)); -- hardware thread ID
          -- --------------------------------------------------------------------
          -- debug-mode
          -- --------------------------------------------------------------------
          when csr_dcsr_c      => if RISCV_ISA_Sdext then csr_rdata <= dcsr_rdata;    end if; -- control and status
          when csr_dpc_c       => if RISCV_ISA_Sdext then csr_rdata <= csr.dpc;       end if; -- program counter
          when csr_dscratch0_c => if RISCV_ISA_Sdext then csr_rdata <= csr.dscratch0; end if; -- scratch register 0
          -- --------------------------------------------------------------------
          -- NEORV32-specific
          -- --------------------------------------------------------------------
          when csr_mxisa_c  => csr_rdata <= mxisa_c;  -- machine extended ISA extensions information, low-word
          when csr_mxisah_c => csr_rdata <= mxisah_c; -- machine extended ISA extensions information, high-word
          -- --------------------------------------------------------------------
          -- undefined/unavailable or implemented externally
          -- --------------------------------------------------------------------
          when others => -- FPU, PMP, HPM, base counters, etc.
            csr_rdata <= xcsr_rdata_i;
        end case;
      end if;
    end if;
  end process;

  -- CSR read data output (to register file mux) --
  csr_rdata_o <= csr_rdata;

end architecture;
