# Bootloader (for BOOTROM) makefile.

# Minimal RISC-V ISA (E!) only
MARCH = rv32imfac_zicsr_zifencei
MABI = ilp32

# Optimize for minimal size
EFFORT = -Os

# Hardware abstraction layer
APP_SRC += $(wildcard ./*.S) $(wildcard ./hal/source/*.S)
APP_SRC += $(wildcard ./*.c) $(wildcard ./hal/source/*.c)
APP_INC += -I . -I ./hal/include

# Set path to NEORV32 root directory
NEORV32_HOME ?= ../../..

# Include the main NEORV32 makefile
include $(NEORV32_HOME)/sw/common/common.mk
