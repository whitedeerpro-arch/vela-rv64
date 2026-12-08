# SPDX-License-Identifier: MIT
# Vela-RV64 Portable Open-Source Toolchain Configuration
# Override variables via environment, command line, or git-ignored config/local.mk.

ROOT_DIR  ?= $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/..)
BUILD_DIR ?= $(ROOT_DIR)/build

-include $(ROOT_DIR)/config/local.mk

VERILATOR ?= verilator
CXX       ?= g++
PYTHON    ?= python3
JOBS      ?= 2

# Auto-detect RISC-V 64-bit bare-metal/ELF GCC prefix from PATH (override with RISCV_PREFIX=...)
RISCV_PREFIX ?= $(if $(shell command -v riscv64-unknown-elf-gcc 2>/dev/null),riscv64-unknown-elf-,$(if $(shell command -v riscv-none-elf-gcc 2>/dev/null),riscv-none-elf-,$(if $(shell command -v riscv64-linux-gnu-gcc 2>/dev/null),riscv64-linux-gnu-,riscv64-unknown-elf-)))

# Optional DRAMSim3 cycle-accurate external DRAM model for sim-soc
USE_DRAMSIM3 ?= 0
DRAMSIM3_DIR ?=

SIM_SOC_CFLAGS  := -std=c++17 -O1 -frounding-math -fno-fast-math
SIM_SOC_LDFLAGS := -lm

ifeq ($(USE_DRAMSIM3),1)
  ifeq ($(strip $(DRAMSIM3_DIR)),)
    $(error DRAMSIM3_DIR must be set when USE_DRAMSIM3=1)
  endif
  SIM_SOC_CFLAGS  += -DUSE_DRAMSIM3 -I$(DRAMSIM3_DIR)/src
  SIM_SOC_LDFLAGS += -L$(DRAMSIM3_DIR) -ldramsim3 -Wl,-rpath,$(DRAMSIM3_DIR)
endif
