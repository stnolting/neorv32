.file "instructions.S"
.text
.global TEST_FP_OP_S_INTERNAL_fclass
.global TEST_FP_OP_S_INTERNAL_fsgnj
.global TEST_FP_OP_S_INTERNAL_fsgnjn
.global TEST_FP_OP_S_INTERNAL_fsgnjx
.global TEST_FP_OP_S_INTERNAL_feq
.global TEST_FP_OP_S_INTERNAL_fle
.global TEST_FP_OP_S_INTERNAL_flt
.global TEST_FP_OP_S_INTERNAL_fcvt_w_s
.global TEST_FP_OP_S_INTERNAL_fcvt_wu_s
.global TEST_FP_OP_S_INTERNAL_fcvt_s_w
.global TEST_FP_OP_S_INTERNAL_fcvt_s_wu
.global TEST_FP_OP_S_INTERNAL_fadd
.global TEST_FP_OP_S_INTERNAL_fsub
.global TEST_FP_OP_S_INTERNAL_fmul
.global TEST_FP_OP_S_INTERNAL_fdiv
.global TEST_FP_OP_S_INTERNAL_fmax
.global TEST_FP_OP_S_INTERNAL_fmin
.global TEST_FP_OP_S_INTERNAL_fsqrt
.global TEST_FP_OP_S_INTERNAL_fmadd
.global TEST_FP_OP_S_INTERNAL_fmsub
.global TEST_FP_OP_S_INTERNAL_fnmadd
.global TEST_FP_OP_S_INTERNAL_fnmsub

TEST_FP_OP_S_INTERNAL_fclass:
#  fclass.s a0, fa0
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  
  fmv.w.x ft0, a0
  fclass.s a0, ft0
  
  flw ft0, 8(sp)
  addi sp, sp, 48
  ret
  
TEST_FP_OP_S_INTERNAL_fsgnj:
#  fsgnj.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fsgnj.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret
  
TEST_FP_OP_S_INTERNAL_fsgnjn:
#  fsgnjn.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fsgnjn.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fsgnjx:
#  fsgnjx.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fsgnjx.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_feq:
#  feq.s a0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  feq.s a0, ft0, ft1
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fle:
#  fle.s a0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fle.s a0, ft0, ft1
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_flt:
#  flt.s a0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  flt.s a0, ft0, ft1
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fcvt_w_s:
#  fcvt.w.s a0, fa0
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  
  fmv.w.x ft0, a0
  fcvt.w.s a0, ft0
  
  flw ft0, 8(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fcvt_wu_s:
#  fcvt.wu.s a0, fa0
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  
  fmv.w.x ft0, a0
  fcvt.wu.s a0, ft0
  
  flw ft0, 8(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fcvt_s_w:
#  fcvt.s.w fa0, a0
#  ret
  addi sp, sp, -48
  fsw ft3, 24(sp)
  
  fcvt.s.w ft3, a0
  fmv.x.w a0, ft3
  
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fcvt_s_wu:
#  fcvt.s.wu fa0, a0
#  ret
  addi sp, sp, -48
  fsw ft3, 24(sp)
  
  fcvt.s.wu ft3, a0
  fmv.x.w a0, ft3
  
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fadd:
#  fadd.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fadd.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fsub:
#  fsub.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fsub.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret
  
TEST_FP_OP_S_INTERNAL_fmul:
#  fmul.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fmul.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret
  
TEST_FP_OP_S_INTERNAL_fdiv:
#  fdiv.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fdiv.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fmax:
#  fmax.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fmax.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret
  
TEST_FP_OP_S_INTERNAL_fmin:
#  fmin.s fa0, fa0, fa1
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fmin.s ft3, ft0, ft1
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fsqrt:
#  fsqrt.s fa0, fa0
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft3, 24(sp)
  
  fmv.w.x ft0, a0
  fsqrt.s ft3, ft0
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft3, 24(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fmadd:
#  fmadd.s fa0, fa0, fa1, fa2
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft2, 24(sp)
  fsw ft3, 32(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fmv.w.x ft2, a2
  fmadd.s ft3, ft0, ft1, ft2
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft2, 24(sp)
  flw ft3, 32(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fmsub:
#  fmsub.s fa0, fa0, fa1, fa2
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft2, 24(sp)
  fsw ft3, 32(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fmv.w.x ft2, a2
  fmsub.s ft3, ft0, ft1, ft2
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft2, 24(sp)
  flw ft3, 32(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fnmadd:
#  fnmadd.s fa0, fa0, fa1, fa2
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft2, 24(sp)
  fsw ft3, 32(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fmv.w.x ft2, a2
  fnmadd.s ft3, ft0, ft1, ft2
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft2, 24(sp)
  flw ft3, 32(sp)
  addi sp, sp, 48
  ret

TEST_FP_OP_S_INTERNAL_fnmsub:
#  fnmsub.s fa0, fa0, fa1, fa2
#  ret
  addi sp, sp, -48
  fsw ft0, 8(sp)
  fsw ft1, 16(sp)
  fsw ft2, 24(sp)
  fsw ft3, 32(sp)
  
  fmv.w.x ft0, a0
  fmv.w.x ft1, a1
  fmv.w.x ft2, a2
  fnmsub.s ft3, ft0, ft1, ft2
  fmv.x.w a0, ft3
  
  flw ft0, 8(sp)
  flw ft1, 16(sp)
  flw ft2, 24(sp)
  flw ft3, 32(sp)
  addi sp, sp, 48
  ret

#TEST_FP_OP_S_INTERNAL_fclass:
#  fclass.s a0, fa0
#  ret
#
#TEST_FP_OP_S_INTERNAL_fsgnj:
#  fsgnj.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fsgnjn:
#  fsgnjn.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fsgnjx:
#  fsgnjx.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_feq:
#  feq.s a0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fle:
#  fle.s a0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_flt:
#  flt.s a0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fcvt_w_s:
#  fcvt.w.s a0, fa0
#  ret
#
#TEST_FP_OP_S_INTERNAL_fcvt_wu_s:
#  fcvt.wu.s a0, fa0
#  ret
#
#TEST_FP_OP_S_INTERNAL_fcvt_s_w:
#  fcvt.s.w fa0, a0
#  ret
#
#TEST_FP_OP_S_INTERNAL_fcvt_s_wu:
#  fcvt.s.wu fa0, a0
#  ret
#
#TEST_FP_OP_S_INTERNAL_fadd:
#  fadd.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fsub:
#  fsub.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fmul:
#  fmul.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fdiv:
#  fdiv.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fmax:
#  fmax.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fmin:
#  fmin.s fa0, fa0, fa1
#  ret
#
#TEST_FP_OP_S_INTERNAL_fsqrt:
#  fsqrt.s fa0, fa0
#  ret
#
#TEST_FP_OP_S_INTERNAL_fmadd:
#  fmadd.s fa0, fa0, fa1, fa2
#  ret
#
#TEST_FP_OP_S_INTERNAL_fmsub:
#  fmsub.s fa0, fa0, fa1, fa2
#  ret
#
#TEST_FP_OP_S_INTERNAL_fnmadd:
#  fnmadd.s fa0, fa0, fa1, fa2
#  ret
#
#TEST_FP_OP_S_INTERNAL_fnmsub:
#  fnmsub.s fa0, fa0, fa1, fa2
#  ret
