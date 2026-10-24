# SPDX-License-Identifier: Apache-2.0
# DRM+ (robustness mode E) transmitter, host build. Regenerate src/drm_tables.h with tools/gen_drm_tables.py.
CC      ?= gcc
CFLAGS  ?= -O2 -g -Wall -Wextra -std=gnu11
LDLIBS  += -lm
BUILD   := build
SRC     := src/drm_e.c

all: $(BUILD)/test_drm_e $(BUILD)/drm_tx_file

$(BUILD)/test_drm_e: tests/test_drm_e.c $(SRC) src/drm_e.h src/drm_tables.h | $(BUILD)
	$(CC) $(CFLAGS) tests/test_drm_e.c $(SRC) -o $@ $(LDLIBS)

$(BUILD)/drm_tx_file: tools/drm_tx_file.c $(SRC) src/drm_e.h src/drm_tables.h | $(BUILD)
	$(CC) $(CFLAGS) tools/drm_tx_file.c $(SRC) -o $@ $(LDLIBS)

$(BUILD):
	mkdir -p $(BUILD)

test: all
	$(BUILD)/test_drm_e

clean:
	rm -rf $(BUILD)

.PHONY: all test clean
