// SPDX-License-Identifier: Apache-2.0
// PCM (float32 stereo, 48 kHz, interleaved) -> MPEG-1 Layer II frames for DAB, one after the other (the input of ODR-DabMux)
//   mp2_file <in.f32> <kbit/s> <out.mp2>
#include "../src/mp2_enc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv){
    if (argc < 4) return 2;
    const int kbps = atoi(argv[2]);
    mp2enc *e = mp2enc_open(kbps);
    FILE *fi = fopen(argv[1], "rb"), *fo = fopen(argv[3], "wb");
    if (!e || !fi || !fo) return 2;
    float pcm[MP2_FRAME * 2];
    uint8_t out[3 * 192];
    for (;;){
        size_t n = fread(pcm, sizeof(float), MP2_FRAME * 2, fi);
        if (n == 0) break;
        if (n < MP2_FRAME * 2) memset(pcm + n, 0, sizeof(float) * (MP2_FRAME * 2 - n));
        int len = mp2enc_frame(e, pcm, NULL, 0, out);
        if (len < 0) return 1;
        fwrite(out, 1, (size_t)len, fo);
    }
    fclose(fo);
    return 0;
}
