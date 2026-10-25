# SPDX-License-Identifier: Apache-2.0
# Host build (gcc). Cross build for the Pluto: tools/build_arm.sh (CC = the devkit's arm-linux-gnueabihf-gcc, BUILD=build-arm).
CC      ?= gcc
CFLAGS  ?= -O2 -g -Wall -Wextra -std=gnu11
LDLIBS  += -lm -lpthread
BUILD   := build
SRC     := src/dab_crc.c src/dab_rs.c src/dabplus_sf.c src/aac_mdct.c src/aac_huff_tab.c src/aac_enc.c src/dabplus_enc.c src/dab_mod.c src/dab_pad.c src/dab_mot.c src/dab_spi.c src/epg_plan.c src/mp2_enc.c src/zmtp_sub.c src/ext_stream.c src/mux_conf.c src/edi_in.c
OBJ     := $(patsubst src/%.c,$(BUILD)/%.o,$(SRC))
PY      ?= python3

all: $(BUILD)/test_sf $(BUILD)/test_spi $(BUILD)/test_label $(BUILD)/test_edi $(BUILD)/test_mdct $(BUILD)/enc_file $(BUILD)/dab_tx_file $(BUILD)/skypluto-dab

$(BUILD)/skypluto-dab: app/skypluto_dab.c $(wildcard src/*.h) $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter %.c %.o,$^) -o $@ $(LDLIBS) -lpthread

$(BUILD)/dab_tx_file: tests/dab_tx_file.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

$(BUILD)/test_mdct: tests/test_mdct.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

$(BUILD)/enc_file: tests/enc_file.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

$(BUILD)/%.o: src/%.c | $(BUILD)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

-include $(OBJ:.o=.d)   # an object is rebuilt when a header it uses changes (a struct size, say)

$(BUILD)/test_spi: tests/test_spi.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

$(BUILD)/test_edi: tests/test_edi.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS) -lpthread

$(BUILD)/edi_file: tests/edi_file.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS) -lpthread

$(BUILD)/mp2_file: tests/mp2_file.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

$(BUILD)/test_label: tests/test_label.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

$(BUILD)/test_sf: tests/test_sf.c $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

$(BUILD):
	mkdir -p $(BUILD)/out

test: all
	$(BUILD)/test_mdct
	$(BUILD)/test_sf $(BUILD)/out
	$(PY) tests/check_sf.py $(BUILD)/out
	$(BUILD)/test_label
	$(BUILD)/test_edi
	$(BUILD)/test_spi $(BUILD)/epg
	$(PY) tests/check_spi.py $(BUILD)/epg

clean:
	rm -rf $(BUILD)

.PHONY: all test clean
