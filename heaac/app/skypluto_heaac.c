// SPDX-License-Identifier: Apache-2.0
// skypluto-heaac: the HE-AAC encoder add-on for the DRM30 transmitter. It reads audio from stdin and writes DRM audio super frames
// (AAC core + SBR, ES 201 980 5.3.1 / 5.4.2) to stdout; skypluto-drm30 starts it when it is on the SD card (see heaac/README.md).
//   skypluto-heaac -S <super frame bytes> [-m] [-k start_freq] [-K stop_freq]
// stdin:  per super frame 19200 stereo samples of 48 kHz, float32 interleaved (153600 bytes)
// stdout: per super frame the super frame (the number of bytes given with -S)
#include "../src/heaac_audio.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int read_all(int fd, void *buf, size_t n){
    size_t got = 0;
    while (got < n){
        ssize_t r = read(fd, (char *)buf + got, n - got);
        if (r <= 0) return -1;
        got += (size_t)r;
    }
    return 0;
}
static int write_all(int fd, const void *buf, size_t n){
    size_t put = 0;
    while (put < n){
        ssize_t r = write(fd, (const char *)buf + put, n - put);
        if (r <= 0) return -1;
        put += (size_t)r;
    }
    return 0;
}

int main(int argc, char **argv){
    int super = 0, mono = 0, ks = 13, kf = 8, c;
    while ((c = getopt(argc, argv, "S:mk:K:")) != -1){
        switch (c){
        case 'S': super = atoi(optarg); break;
        case 'm': mono = 1; break;
        case 'k': ks = atoi(optarg); break;
        case 'K': kf = atoi(optarg); break;
        default: fprintf(stderr, "skypluto-heaac -S <super frame bytes> [-m] [-k start_freq] [-K stop_freq]\n"); return 2;
        }
    }
    heaac_audio *a = super > 0 ? heaac_audio_open(super, mono, ks, kf) : NULL;
    if (!a){
        fprintf(stderr, "skypluto-heaac: bad configuration (super frame %d bytes)\n", super);
        return 2;
    }
    float *pcm = malloc(sizeof(float) * HEAAC_SUPER_SAMPLES * 2);
    uint8_t *out = malloc((size_t)super);
    if (!pcm || !out) return 1;
    while (read_all(0, pcm, sizeof(float) * HEAAC_SUPER_SAMPLES * 2) == 0){
        if (heaac_audio_superframe(a, pcm, out) != 0){
            fprintf(stderr, "skypluto-heaac: encoding failed\n");
            return 1;
        }
        if (write_all(1, out, (size_t)super) != 0) return 1;
    }
    heaac_audio_close(a);
    return 0;
}
