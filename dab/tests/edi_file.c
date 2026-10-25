// SPDX-License-Identifier: Apache-2.0
// EDI in, IQ out: takes the EDI stream of an external multiplexer (ODR-DabMux, say) like skypluto-dab does and writes the OFDM
// signal as complex float32 at 2.048 MS/s (name it *.cf32.iq for welle-cli).
//   edi_file <tcp://host:port | tcp://:port | port> <seconds of signal> <out.cf32.iq>
#include "../src/dab_mod.h"
#include "../src/edi_in.h"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

int main(int argc, char **argv){
    if (argc < 4){
        fprintf(stderr, "usage: edi_file spec seconds out.cf32.iq\n");
        return 2;
    }
    edi_in *e = edi_open(argv[1]);
    dab_mod *m = dab_mod_open_edi();
    FILE *fo = fopen(argv[3], "wb");
    if (!e || !m || !fo){
        fprintf(stderr, "cannot open\n");
        return 2;
    }
    const int want = (int)(atof(argv[2]) / 0.096);
    int frames = 0, idle = 0;
    edi_frame *f = malloc(sizeof *f);
    while (frames < want && idle < 3000){ // 15 s without a frame: give up
        if (!edi_pop(e, f)){
            usleep(5000);
            idle++;
            continue;
        }
        idle = 0;
        if (edi_feed(m, f) == 1){
            fwrite(dab_mod_frame(m), sizeof(dab_cf), DAB_FRAME_SAMPLES, fo);
            frames++;
        }
    }
    edi_stats st;
    edi_get_stats(e, &st);
    printf("%d transmission frames (%.1f s), %d CU used; EDI: %lu frames, %lu bad CRC, %lu bad, %lu gaps, %lu resync, %lu unusable "
           "sub-channels\n",
           frames, frames * 0.096, dab_mod_cu_used(m), st.frames, st.bad_crc, st.bad_frame, st.gaps, st.resync,
           dab_mod_edi_unusable(m));
    fclose(fo);
    edi_close(e);
    dab_mod_close(m);
    free(f);
    return frames >= want ? 0 : 1;
}
