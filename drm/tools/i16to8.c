// SPDX-License-Identifier: Apache-2.0
// Capture helper for the Pluto: raw int16 I/Q on stdin -> unsigned 8-bit I/Q on stdout (value >> shift, offset 128), to keep a long
// capture within the RAM. i16to8 [shift=4]
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv){
    const int sh = argc > 1 ? atoi(argv[1]) : 4;
    static int16_t in[65536];
    static uint8_t out[65536];
    size_t n;
    while ((n = fread(in, sizeof in[0], 65536, stdin)) > 0){
        for (size_t i = 0; i < n; i++){
            int v = (in[i] >> sh) + 128;
            out[i] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
        }
        fwrite(out, 1, n, stdout);
    }
    return 0;
}
