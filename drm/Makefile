# SPDX-License-Identifier: Apache-2.0
# DRM+ (robustness mode E) transmitter, host build. Regenerate src/drm_tables.h with tools/gen_drm_tables.py.
CC      ?= gcc
CFLAGS  ?= -O2 -g -Wall -Wextra -std=gnu11
LDLIBS  += -lm
BUILD   := build
SRC     := src/drm_e.c src/drm_code.c src/drm_text.c

AAC     := ../dab/src/aac_enc.c ../dab/src/aac_mdct.c ../dab/src/aac_huff_tab.c
FAAD_INC ?= $(HOME)/dablocal/include
FAAD_LIB ?= $(HOME)/dablocal/lib

all: $(BUILD)/test_drm_e $(BUILD)/drm_tx_file $(BUILD)/drm_tx_audio $(BUILD)/skypluto-drm drm30

$(BUILD)/test_drm_e: tests/test_drm_e.c $(SRC) src/drm_e.h src/drm_tables.h | $(BUILD)
	$(CC) $(CFLAGS) tests/test_drm_e.c $(SRC) -o $@ $(LDLIBS)

$(BUILD)/drm_tx_file: tools/drm_tx_file.c $(SRC) src/drm_e.h src/drm_tables.h | $(BUILD)
	$(CC) $(CFLAGS) tools/drm_tx_file.c $(SRC) -o $@ $(LDLIBS)

$(BUILD)/drm_tx_audio: tools/drm_tx_audio.c src/drm_audio.c $(SRC) $(AAC) src/drm_e.h src/drm_audio.h | $(BUILD)
	$(CC) $(CFLAGS) tools/drm_tx_audio.c src/drm_audio.c $(SRC) $(AAC) -o $@ $(LDLIBS)

$(BUILD)/skypluto-drm: app/skypluto_drm.c src/drm_audio.c $(SRC) $(AAC) src/drm_e.h src/drm_audio.h | $(BUILD)
	$(CC) $(CFLAGS) app/skypluto_drm.c src/drm_audio.c $(SRC) $(AAC) -o $@ $(LDFLAGS) $(LDLIBS) -lpthread

# DRM30 (robustness modes A..D)
SRC30   := src/drm30.c src/drm30_mod.c src/drm30_ofdm.c src/drm_e.c src/drm_code.c
drm30: $(BUILD)/test_drm30_grid $(BUILD)/drm30_tx_cells $(BUILD)/skypluto-drm30

$(BUILD)/skypluto-drm30: app/skypluto_drm30.c src/drm_audio.c src/drm_text.c $(SRC30) $(AAC) | $(BUILD)
	$(CC) $(CFLAGS) app/skypluto_drm30.c src/drm_audio.c src/drm_text.c $(SRC30) $(AAC) -o $@ $(LDFLAGS) $(LDLIBS) -lpthread

$(BUILD)/test_drm30_grid: tests/test_drm30_grid.c src/drm30.c src/drm30_tables.h | $(BUILD)
	$(CC) $(CFLAGS) tests/test_drm30_grid.c src/drm30.c -o $@ $(LDLIBS)

$(BUILD)/drm30_tx_cells: tools/drm30_tx_cells.c $(SRC30) src/drm30.h src/drm30_mod.h | $(BUILD)
	$(CC) $(CFLAGS) tools/drm30_tx_cells.c $(SRC30) -o $@ $(LDLIBS)

# test tool with a DRM-capable libfaad (not part of the product): make audio_dec
audio_dec: tests/drm_audio_dec.c src/drm_audio.c src/drm_text.c src/drm_e.c src/drm_code.c $(AAC) | $(BUILD)
	$(CC) $(CFLAGS) -I$(FAAD_INC) tests/drm_audio_dec.c src/drm_audio.c src/drm_text.c src/drm_e.c src/drm_code.c $(AAC) -o $(BUILD)/drm_audio_dec -L$(FAAD_LIB) -lfaad_drm $(LDLIBS)

$(BUILD):
	mkdir -p $(BUILD)

test: all
	$(BUILD)/test_drm_e

clean:
	rm -rf $(BUILD)

.PHONY: all test clean audio_dec
