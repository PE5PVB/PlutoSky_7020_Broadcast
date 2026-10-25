// SPDX-License-Identifier: Apache-2.0
// Test of the EDI input: the internal multiplexer and modulator (A) run on random logical frames; what it feeds the modulator
// (the 96 bytes of FIBs of every CIF, the sub-channels with their address and protection) is written as an EDI stream (AF
// packets with the TAG items *ptr, deti and est<n>), parsed by edi_in and fed to a modulator without an ensemble (B). Every
// transmission frame of B must equal that of A bit for bit. Then the damage cases: garbage between the packets, a packet with a
// wrong CRC, a repeated frame, and the same stream through a real TCP connection.
//   test_edi
#include "../src/dab_crc.h"
#include "../src/dab_mod.h"
#include "../src/edi_in.h"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define NCIF 64 // 16 transmission frames

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)){ fails++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static void put32(uint8_t *o, unsigned long v) { o[0] = v >> 24; o[1] = v >> 16; o[2] = v >> 8; o[3] = (uint8_t)v; }

static size_t put_tag(uint8_t *o, const char *name, const uint8_t *v, size_t bytes){
    memcpy(o, name, 4);
    put32(o + 4, bytes * 8);
    memcpy(o + 8, v, bytes);
    return 8 + bytes;
}

typedef struct {
    int kbps, prot; // prot 1..4 = 1A..4A, 5..8 = 1B..4B
    int sad, cu, tpl, stl;
} svc;

// one AF packet for CIF number n (random logical frames in lf[i])
static size_t make_af(uint8_t *o, unsigned n, unsigned seq, const uint8_t fic[96], const svc *sv, int ns, uint8_t *const lf[]){
    uint8_t *t = o + 10;
    size_t len = 0;
    static const uint8_t ptr[8] = { 'D', 'E', 'T', 'I', 0, 0, 0, 0 };
    len += put_tag(t + len, "*ptr", ptr, 8);
    uint8_t deti[2 + 4 + 96];
    unsigned dlfc = n % 5000;
    deti[0] = 0x40 | (dlfc / 250); // FICF, FCTH
    deti[1] = (uint8_t)(dlfc % 250);
    deti[2] = 0xFF;                // STAT
    deti[3] = (uint8_t)(1 << 6 | (dlfc % 4) << 3); // MID = 1 (mode I), FP
    deti[4] = deti[5] = 0;
    memcpy(deti + 6, fic, 96);
    len += put_tag(t + len, "deti", deti, sizeof deti);
    for (int i = 0; i < ns; i++){
        uint8_t est[3 + 1536];
        est[0] = (uint8_t)(i << 2 | sv[i].sad >> 8);
        est[1] = (uint8_t)sv[i].sad;
        est[2] = (uint8_t)(sv[i].tpl << 2);
        memcpy(est + 3, lf[i], (size_t)sv[i].stl * 8);
        char name[4] = { 'e', 's', 't', (char)(i + 1) };
        len += put_tag(t + len, name, est, 3 + (size_t)sv[i].stl * 8);
    }
    static const uint8_t dmy[5] = { 1, 2, 3, 4, 5 };
    len += put_tag(t + len, "*dmy", dmy, 5); // a tag that is to be skipped
    o[0] = 'A';
    o[1] = 'F';
    put32(o + 2, len);
    o[6] = (uint8_t)(seq >> 8);
    o[7] = (uint8_t)seq;
    o[8] = 0x90; // CF = 1, MAJ = 1, MIN = 0
    o[9] = 'T';
    unsigned crc = dab_crc16(o, 10 + len);
    o[10 + len] = (uint8_t)(crc >> 8);
    o[11 + len] = (uint8_t)crc;
    return 12 + len;
}

static int eep_cu(int kbps, int prot){
    if (prot > 4) {
        static const int c[4] = { 27, 21, 18, 15 };
        return c[prot - 5] * (kbps / 32);
    }
    const int n = kbps / 8;
    static const int m[4] = { 12, 8, 6, 4 };
    return m[prot - 1] * n;
}

typedef struct {
    edi_frame f[NCIF + 8];
    int n;
} collected;
static void on_frame(void *ctx, const edi_frame *f){
    collected *c = ctx;
    if (c->n < NCIF + 8) c->f[c->n++] = *f;
}

int main(void){
    const svc layout[3] = { { .kbps = 64, .prot = 3 }, { .kbps = 96, .prot = 6 }, { .kbps = 32, .prot = 4 } }; // 3A, 2B, 4A
    svc sv[3];
    dab_ensemble ens;
    memset(&ens, 0, sizeof ens);
    ens.eid = 0x8FED;
    snprintf(ens.label, sizeof ens.label, "EDI test");
    ens.ecc = 0xE3;
    ens.nsvc = 3;
    int cu = 0;
    for (int i = 0; i < 3; i++){
        sv[i] = layout[i];
        sv[i].cu = eep_cu(sv[i].kbps, sv[i].prot);
        sv[i].sad = cu;
        cu += sv[i].cu;
        sv[i].tpl = sv[i].prot > 4 ? 0x20 | 4 | (sv[i].prot - 5) : 0x20 | (sv[i].prot - 1);
        sv[i].stl = sv[i].kbps * 3 / 8;
        ens.svc[i].sid = (uint16_t)(0x8F01 + i);
        snprintf(ens.svc[i].label, sizeof ens.svc[i].label, "Service %d", i + 1);
        ens.svc[i].bitrate = sv[i].kbps;
        ens.svc[i].prot_level = sv[i].prot;
    }
    dab_mod *A = dab_mod_open(&ens), *B = dab_mod_open_edi();
    if (!A || !B){
        printf("FAIL: open\n");
        return 1;
    }
    dab_mod_set_phases_only(A, 1);
    dab_mod_set_phases_only(B, 1);
    CHECK(dab_mod_cu_used(A) == cu, "cu %d != %d", dab_mod_cu_used(A), cu);

    // ---- A runs; the EDI stream and A's phase words are recorded --------------------------------------------------------------
    static uint8_t stream[NCIF][3000];
    size_t slen[NCIF];
    static uint32_t phA[NCIF / 4][DAB_PHASE_WORDS];
    static uint8_t lfd[NCIF][3][1536];
    srand(12345);
    for (int n = 0; n < NCIF; n++){
        const uint8_t *lf[3];
        uint8_t *lfw[3];
        for (int i = 0; i < 3; i++){
            lfw[i] = lfd[n][i];
            for (int k = 0; k < sv[i].stl * 8; k++) lfd[n][i][k] = (uint8_t)rand();
            lf[i] = lfd[n][i];
        }
        int done = dab_mod_push_cif(A, lf);
        uint8_t fic[96];
        dab_mod_last_fic(A, fic);
        slen[n] = make_af(stream[n], (unsigned)n, (unsigned)n, fic, sv, 3, lfw);
        if (done) memcpy(phA[n / 4], dab_mod_phase_words(A), sizeof phA[0]);
    }

    // ---- 1. the stream, in odd chunks, with garbage in front and a damaged and a repeated packet -------------------------------
    {
        collected *c = calloc(1, sizeof *c);
        edi_parser *p = edi_parser_new(on_frame, c);
        static uint8_t all[NCIF * 3100 + 100];
        size_t tot = 0;
        const uint8_t junk[7] = { 0x41, 0x00, 0x13, 0x37, 0x41, 0x46, 0x00 }; // includes a false "AF" with a silly length
        memcpy(all, junk, sizeof junk);
        tot += sizeof junk;
        for (int n = 0; n < NCIF; n++){
            if (n == 20){ // a packet with one byte wrong: its CRC fails, the frame is lost
                memcpy(all + tot, stream[n], slen[n]);
                all[tot + 300] ^= 0x10;
                tot += slen[n];
                continue;
            }
            memcpy(all + tot, stream[n], slen[n]);
            tot += slen[n];
            if (n == 40){ // the same frame again
                memcpy(all + tot, stream[n], slen[n]);
                tot += slen[n];
            }
        }
        for (size_t o = 0; o < tot;){
            size_t k = 1 + (size_t)rand() % 700;
            if (k > tot - o) k = tot - o;
            edi_parser_feed(p, all + o, k);
            o += k;
        }
        edi_stats st;
        edi_parser_stats(p, &st);
        CHECK(c->n == NCIF - 1, "frames %d != %d", c->n, NCIF - 1);
        CHECK(st.bad_crc == 1, "bad_crc %lu", st.bad_crc);
        CHECK(st.dup == 1, "dup %lu", st.dup);
        CHECK(st.gaps == 1, "gaps %lu", st.gaps);
        int gapframes = 0;
        for (int i = 0; i < c->n; i++) gapframes += c->f[i].gap;
        CHECK(gapframes == 2, "gap flags %d (first frame and the one after the loss)", gapframes); // the first frame counts as a gap
        // the frames that did arrive carry the right count, sub-channels and data
        for (int i = 0; i < c->n; i++){
            const int n = i < 20 ? i : i + 1;
            const edi_frame *f = &c->f[i];
            CHECK(f->dlfc == (unsigned)n, "dlfc %u != %d", f->dlfc, n);
            CHECK(f->nsub == 3, "nsub %d", f->nsub);
            for (int s = 0; s < f->nsub && f->nsub == 3; s++){
                CHECK(f->sub[s].scid == s && f->sub[s].sad == sv[s].sad && f->sub[s].tpl == sv[s].tpl && f->sub[s].stl == sv[s].stl,
                      "frame %d sub %d: scid %d sad %d tpl %02x stl %d", n, s, f->sub[s].scid, f->sub[s].sad, f->sub[s].tpl,
                      f->sub[s].stl);
                CHECK(!memcmp(f->data + f->off[s], lfd[n][s], (size_t)sv[s].stl * 8), "frame %d sub %d data", n, s);
            }
        }
        free(c);
        edi_parser_free(p);
    }

    // ---- 2. a clean stream through the modulator: bit for bit the same transmission frames ---------------------------------------
    {
        collected *c = calloc(1, sizeof *c);
        edi_parser *p = edi_parser_new(on_frame, c);
        for (int n = 0; n < NCIF; n++) edi_parser_feed(p, stream[n], slen[n]);
        CHECK(c->n == NCIF, "clean stream: %d frames", c->n);
        int frames = 0, same = 0;
        for (int i = 0; i < c->n; i++){
            const edi_frame *f = &c->f[i];
            const uint8_t *mst[DAB_EDI_MAX_SUB];
            for (int s = 0; s < f->nsub; s++) mst[s] = f->data + f->off[s];
            if (dab_mod_push_eti(B, f->fic, f->nsub, f->sub, mst)){
                frames++;
                same += !memcmp(dab_mod_phase_words(B), phA[i / 4], sizeof phA[0]);
            }
        }
        CHECK(frames == NCIF / 4 && same == frames, "modulator: %d frames, %d equal to the internal ones", frames, same);
        CHECK(dab_mod_edi_unusable(B) == 0, "unusable %lu", dab_mod_edi_unusable(B));
        free(c);
        edi_parser_free(p);
    }

    // ---- 3. the same stream through TCP (listen mode) --------------------------------------------------------------------------
    {
        const int port = 20000 + getpid() % 20000;
        char spec[32];
        snprintf(spec, sizeof spec, "tcp://:%d", port);
        edi_in *e = edi_open(spec);
        CHECK(e != NULL, "edi_open");
        if (e){
            usleep(300000);
            int s = socket(AF_INET, SOCK_STREAM, 0);
            struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port) };
            a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            CHECK(connect(s, (struct sockaddr *)&a, sizeof a) == 0, "connect");
            for (int n = 0; n < NCIF; n++)
                if (write(s, stream[n], slen[n]) != (ssize_t)slen[n]) CHECK(0, "write");
            int got = 0;
            for (int t = 0; t < 50 && got < NCIF; t++){
                edi_frame *f = malloc(sizeof *f);
                while (edi_pop(e, f)) got++;
                free(f);
                usleep(100000);
            }
            CHECK(got == NCIF, "tcp: %d frames", got);
            edi_stats st;
            edi_get_stats(e, &st);
            CHECK(st.connected && st.frames == NCIF, "tcp stats: connected %d frames %lu", st.connected, st.frames);
            close(s);
            usleep(500000);
            edi_get_stats(e, &st);
            CHECK(!st.connected && st.frames == NCIF, "after close: connected %d frames %lu", st.connected, st.frames);
            edi_close(e);
        }
    }
    dab_mod_close(A);
    dab_mod_close(B);
    printf(fails ? "test_edi: %d FAILED\n" : "test_edi: ok\n", fails);
    return fails != 0;
}
