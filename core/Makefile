CC ?= cc
ZIG ?= zig
WASM ?= ../../simulation/rig/src/acs.wasm
FLAGS = -std=c11 -Wall -Wextra -Werror -Iinclude
SOURCES = $(wildcard src/*.c)
TESTS = $(wildcard tests/*.c)
COVERAGE ?= coverage
XCRUN := $(if $(filter Darwin,$(shell uname)),xcrun)
LLVM_COV ?= $(XCRUN) llvm-cov
LLVM_PROFDATA ?= $(XCRUN) llvm-profdata

.PHONY: test sanitize coverage wasm wasm-test
test:
	@set -e; t=$$(mktemp -d); trap 'rm -rf "$$t"' EXIT; \
	$(CC) $(FLAGS) $(CFLAGS) -UNDEBUG $(SOURCES) $(TESTS) -o "$$t/test" -lm; "$$t/test"

sanitize:
	$(MAKE) test CFLAGS="-O2 -g -fsanitize=address,undefined -fno-sanitize-recover=all"

coverage:
	@set -e; t=$$(mktemp -d); trap 'rm -rf "$$t"' EXIT; \
	clang $(FLAGS) -O0 -fprofile-instr-generate -fcoverage-mapping $(SOURCES) $(TESTS) -lm -o "$$t/test"; \
	LLVM_PROFILE_FILE="$$t/run.profraw" "$$t/test"; \
	$(LLVM_PROFDATA) merge -sparse "$$t/run.profraw" -o "$$t/run.profdata"; \
	$(LLVM_COV) report "$$t/test" -instr-profile="$$t/run.profdata" src; \
	$(LLVM_COV) show "$$t/test" -instr-profile="$$t/run.profdata" -show-branches=count \
	    -format=html -output-dir="$(COVERAGE)" src

# Standalone reactor. The simulator still uses the four scalar entry points.
wasm:
	$(ZIG) cc -target wasm32-wasi -mexec-model=reactor $(FLAGS) -Oz \
		-Wl,--export=acs_init -Wl,--export=acs_rebind -Wl,--export=acs_step -Wl,--export=acs_reset \
		-Wl,--export=acs_height -Wl,--export=acs_distance \
		-Wl,--export=acs_valid -Wl,--export=acs_check -Wl,--strip-all $(SOURCES) -o "$(WASM)"

# Exercise the C suite in WASI without writing into the simulator.
wasm-test:
	@set -e; t=$$(mktemp -d); trap 'rm -rf "$$t"' EXIT; \
	$(ZIG) cc -target wasm32-wasi $(FLAGS) -O2 -UNDEBUG $(SOURCES) $(TESTS) -o "$$t/test.wasm"; \
	node tests/run-wasi.cjs "$$t/test.wasm"
