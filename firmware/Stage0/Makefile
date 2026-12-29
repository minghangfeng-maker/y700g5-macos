# SPDX-License-Identifier: BSD-2-Clause-Patent
# Build TB323FU (baldur, SM8850P) Stage 0 into a flat, position-independent,
# zero-relocation binary in .text, and run the host unit test suite.

OUT ?= ../../out/stage0
HOST_CC ?= gcc

ifeq ($(origin CC),default)
  ifneq ($(shell command -v aarch64-linux-gnu-gcc 2>/dev/null),)
    CC      := aarch64-linux-gnu-gcc
    OBJCOPY := aarch64-linux-gnu-objcopy
    OBJDUMP := aarch64-linux-gnu-objdump
    TARGET_FLAGS :=
  else
    CC      := clang
    OBJCOPY := llvm-objcopy
    OBJDUMP := llvm-objdump
    TARGET_FLAGS := --target=aarch64-none-elf
  endif
else
  OBJCOPY ?= llvm-objcopy
  OBJDUMP ?= llvm-objdump
  TARGET_FLAGS ?= --target=aarch64-none-elf
endif

# MMU off = Device-nGnRnE: strict alignment, general registers only, single .text section, no relocations.
CFLAGS := $(TARGET_FLAGS) -O2 -std=c11 -ffreestanding -fno-builtin -fno-stack-protector \
	-fno-unwind-tables -fno-asynchronous-unwind-tables -fno-pic -fno-pie -fno-jump-tables \
	-fno-zero-initialized-in-bss -mgeneral-regs-only -mstrict-align -mcmodel=tiny \
	-Wall -Wextra -Werror

HOST_CFLAGS := -O2 -g -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined

all: $(OUT)/stage0.bin

$(OUT):
	mkdir -p $@

$(OUT)/stage0.o: stage0.c handoff.h stage0_fdt.h | $(OUT)
	$(CC) $(CFLAGS) -c $< -o $@
	@if $(OBJDUMP) -r $@ | grep -q R_AARCH64; then \
		$(OBJDUMP) -r $@ >&2; \
		echo "ERROR: stage0.o contains relocations" >&2; \
		rm -f $@; exit 1; \
	fi
	@alloc=$$($(OBJDUMP) -h $@ | awk '$$3 ~ /^[0-9a-fA-F]+$$/ && $$3 !~ /^0+$$/ { sz=1; name=$$2 } \
		sz && ($$0 ~ /ALLOC/ || $$NF=="TEXT" || $$NF=="DATA" || $$NF=="BSS") { print name; sz=0 } \
		$$0 !~ /^\s/ && $$3 !~ /^[0-9a-fA-F]+$$/ { sz=0 }'); \
	if [ "$$alloc" != ".text" ]; then \
		$(OBJDUMP) -h $@ >&2; \
		echo "ERROR: stage0.o non-empty allocated sections: '$$alloc' (expected '.text')" >&2; \
		rm -f $@; exit 1; \
	fi
	@if $(OBJDUMP) -d $@ | grep -E '\s(ldr|str|ldp|stp)\s+q|\sv[0-9]+\.' >/dev/null; then \
		echo "ERROR: stage0.o uses FP/SIMD registers" >&2; \
		rm -f $@; exit 1; \
	fi

$(OUT)/stage0.bin: $(OUT)/stage0.o
	$(OBJCOPY) -O binary -j .text $< $@

test: $(OUT)/test_stage0
	$(OUT)/test_stage0

$(OUT)/test_stage0: test_stage0.c stage0.c handoff.h stage0_fdt.h | $(OUT)
	$(HOST_CC) $(HOST_CFLAGS) $< -o $@

clean:
	rm -rf $(OUT)

.PHONY: all test clean
