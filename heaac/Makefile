# SPDX-License-Identifier: Apache-2.0
# HE-AAC add-on (AAC + SBR for DRM): host build; tools/build_arm.sh for the Pluto. The test tools need a DRM-capable fdk-aac (FDK=<dir>).
CC      ?= gcc
CFLAGS  ?= -O2 -g -Wall -Wextra -std=gnu11
LDLIBS  += -lm
BUILD   := build
AAC     := ../dab/src/aac_enc.c ../dab/src/aac_mdct.c ../dab/src/aac_huff_tab.c
SRC     := src/heaac_audio.c src/sbr_enc.c ../drm/src/drm_audio.c ../drm/src/drm_text.c ../drm/src/drm_code.c ../drm/src/drm_e.c $(AAC)

all: $(BUILD)/skypluto-heaac

$(BUILD)/skypluto-heaac: app/skypluto_heaac.c $(SRC) $(wildcard src/*.h) | $(BUILD)
	$(CC) $(CFLAGS) app/skypluto_heaac.c $(SRC) -o $@ $(LDFLAGS) $(LDLIBS)

$(BUILD):
	mkdir -p $(BUILD)

# test tools (a local DRM-capable fdk-aac decoder is used as the independent receiver)
FDK ?= $(HOME)/dablocal/src/fdk-aac
FDKINC := -I $(FDK)/cpp/libAACdec/include -I $(FDK)/cpp/libSYS/include -I $(FDK)/cpp/libFDK/include -I $(FDK)/cpp/libMpegTPDec/include -I $(FDK)/cpp/libSBRdec/include -I $(FDK)/cpp/libPCMutils/include
$(BUILD)/test_heaac_super: tests/test_heaac_super.c $(SRC) $(wildcard src/*.h) | $(BUILD)
	$(CC) $(CFLAGS) $(FDKINC) tests/test_heaac_super.c $(SRC) -o $@ $(FDK)/build/libfdk-aac.a $(LDLIBS) -lstdc++
$(BUILD)/test_sbr_fdk: tests/test_sbr_fdk.c src/sbr_enc.c $(AAC) | $(BUILD)
	$(CC) $(CFLAGS) $(FDKINC) -I ../dab/src tests/test_sbr_fdk.c src/sbr_enc.c $(AAC) -o $@ $(FDK)/build/libfdk-aac.a $(LDLIBS) -lstdc++

clean:
	rm -rf $(BUILD)
.PHONY: all clean
