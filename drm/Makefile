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

all: $(BUILD)/test_drm_e $(BUILD)/drm_tx_file $(BUILD)/drm_tx_audio $(BUILD)/skypluto-drm

$(BUILD)/test_drm_e: tests/test_drm_e.c $(SRC) src/drm_e.h src/drm_tables.h | $(BUILD)
	$(CC) $(CFLAGS) tests/test_drm_e.c $(SRC) -o $@ $(LDLIBS)

$(BUILD)/drm_tx_file: tools/drm_tx_file.c $(SRC) src/drm_e.h src/drm_tables.h | $(BUILD)
	$(CC) $(CFLAGS) tools/drm_tx_file.c $(SRC) -o $@ $(LDLIBS)

$(BUILD)/drm_tx_audio: tools/drm_tx_audio.c src/drm_audio.c $(SRC) $(AAC) src/drm_e.h src/drm_audio.h | $(BUILD)
	$(CC) $(CFLAGS) tools/drm_tx_audio.c src/drm_audio.c $(SRC) $(AAC) -o $@ $(LDLIBS)

$(BUILD)/skypluto-drm: app/skypluto_drm.c src/drm_audio.c $(SRC) $(AAC) src/drm_e.h src/drm_audio.h | $(BUILD)
	$(CC) $(CFLAGS) app/skypluto_drm.c src/drm_audio.c $(SRC) $(AAC) -o $@ $(LDFLAGS) $(LDLIBS) -lpthread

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
