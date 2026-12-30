.DEFAULT_GOAL := run
CORE := ../core
FW := ../firmware
LOCAL_ARM := $(HOME)/.local/share/acs/arm-gnu-15.2.1/bin
CROSS_COMPILE ?= $(if $(shell command -v arm-none-eabi-gcc),,$(LOCAL_ARM)/)arm-none-eabi-
QEMU ?= qemu-system-arm
PYTHON ?= python3
LD_SCRIPT := $(FW)/linker/stm32f405.ld
SOURCES := $(wildcard $(CORE)/src/*.c) $(FW)/startup/stm32f405.c
HEADERS := $(wildcard $(CORE)/include/*.h $(CORE)/src/*.h)
CFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -std=c11 -O2 -g3 -Wall -Wextra -Werror \
          -I$(CORE)/include -ffunction-sections -fdata-sections -fstack-usage -UNDEBUG
LDFLAGS := -nostdlib -T $(LD_SCRIPT) -Wl,--gc-sections
LIBS := -Wl,--start-group -lm -lc -lgcc -Wl,--end-group

.PHONY: run test suite
run: build/demo.elf
	$(PYTHON) run.py "$(QEMU)" $<

suite: build/suite.elf
	$(PYTHON) run.py "$(QEMU)" $<

test: run suite integration

build/demo.elf build/suite.elf: semihost.c
build/demo.elf: $(FW)/src/demo.c
build/suite.elf: $(wildcard $(CORE)/tests/*.c)
build/demo.elf build/suite.elf build/board.elf: $(SOURCES) $(HEADERS) $(LD_SCRIPT) Makefile
	@mkdir -p build
	$(CROSS_COMPILE)gcc $(CFLAGS) $(filter %.c,$^) $(LDFLAGS) -Wl,-Map,$(@:.elf=.map) $(LIBS) -o $@
	$(CROSS_COMPILE)size $@

PORT ?= 8765
.PHONY: panel integration
panel: build/board.elf
	$(PYTHON) panel.py --qemu "$(QEMU)" --port $(PORT)

integration: build/board.elf
	QEMU="$(QEMU)" $(PYTHON) -m unittest -v test_bench

build/board.elf: $(FW)/src/board.c $(FW)/src/serial.c $(FW)/src/serial.h
