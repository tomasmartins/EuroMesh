# Host tests for the EuroMesh shared code.  Run: make -C tests check
# Each *.mk file adds its test targets to CHECKS.

CC       ?= gcc
ROOT     := ..
BUILD    := build
CFLAGS   := -std=c99 -Wall -Wextra -Wpedantic -g -O1 \
            -fsanitize=address,undefined -fno-sanitize-recover=all
CHECKS   :=

.DEFAULT_GOAL := check

include $(wildcard *.mk)

.PHONY: check clean

check: $(CHECKS)
	@echo "all checks passed"

$(BUILD):
	mkdir -p $@

clean:
	$(RM) -r $(BUILD)
