// SPDX-License-Identifier: Apache-2.0
// EDI input over TCP: see edi_in.h.
#include "edi_in.h"
#include "dab_crc.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define AF_MAX_PAYLOAD 65536
#define QLEN           128 // frames (3 s)

// ---------------------------------------------------------------------------------------------------------------------
// the parser: byte stream -> AF packets -> TAG items -> frames

struct edi_parser {
    edi_frame_cb cb;
    void *ctx;
    uint8_t *buf;
    size_t fill;
    long last;     // frame count of the last frame passed on, -1 = none yet
    edi_stats st;
    edi_frame *f;  // scratch
};

edi_parser *edi_parser_new(edi_frame_cb cb, void *ctx){
    edi_parser *p = calloc(1, sizeof *p);
    if (!p) return NULL;
    p->buf = malloc(AF_MAX_PAYLOAD + 64);
    p->f = malloc(sizeof *p->f);
    if (!p->buf || !p->f){
        edi_parser_free(p);
        return NULL;
    }
    p->cb = cb;
    p->ctx = ctx;
    p->last = -1;
    return p;
}

void edi_parser_free(edi_parser *p){
    if (!p) return;
    free(p->buf);
    free(p->f);
    free(p);
}

void edi_parser_stats(const edi_parser *p, edi_stats *s) { *s = p->st; }

static unsigned be16(const uint8_t *b) { return (unsigned)b[0] << 8 | b[1]; }
static unsigned long be32(const uint8_t *b) { return (unsigned long)b[0] << 24 | (unsigned long)b[1] << 16 | (unsigned)b[2] << 8 | b[3]; }

// the TAG items of one AF payload
static void parse_tags(edi_parser *p, const uint8_t *b, size_t n){
    edi_frame *f = p->f;
    int have_deti = 0, bad = 0, ptr_ok = 1;
    memset(f->sub, 0, sizeof f->sub);
    f->nsub = 0;
    uint32_t used = 0;
    size_t pos = 0;
    while (pos + 8 <= n){
        const uint8_t *name = b + pos;
        size_t len = (be32(b + pos + 4) + 7) / 8; // the length is in bits
        pos += 8;
        if (len > n - pos){
            bad = 1;
            break;
        }
        const uint8_t *v = b + pos;
        pos += len;
        if (!memcmp(name, "*ptr", 4)){
            if (len < 8 || memcmp(v, "DETI", 4)) ptr_ok = 0; // another protocol type: not for us
        } else if (!memcmp(name, "deti", 4)){
            if (len < 6){
                bad = 1;
                continue;
            }
            unsigned fl = be16(v);
            const int atstf = fl >> 15 & 1, ficf = fl >> 14 & 1, rfudf = fl >> 13 & 1;
            f->dlfc = ((fl >> 8) & 0x1F) * 250u + (fl & 0xFF);
            const int mid = v[3] >> 6 & 3; // ETI header: STAT, then MID(2) FP(3) rfa(2) rfu(1), then MNSC(2)
            size_t o = 6;                  // after the 2 flag bytes and the 4 header bytes
            if (atstf) o += 8;
            if (!ficf || mid != 1 || o + 96 > len || f->dlfc >= 5000){ // mode I only: MID 1
                bad = 1;
                continue;
            }
            memcpy(f->fic, v + o, 96);
            (void)rfudf;
            have_deti = 1;
        } else if (name[0] == 'e' && name[1] == 's' && name[2] == 't' && name[3] >= 1 && name[3] <= 64){
            if (len < 3 || (len - 3) % 8 || f->nsub >= DAB_EDI_MAX_SUB){
                bad = 1;
                continue;
            }
            const size_t bytes = len - 3;
            if (!bytes) continue; // STL 0: nothing transmitted
            if (used + bytes > EDI_DATA_MAX){
                bad = 1;
                continue;
            }
            dab_edi_sub *s = &f->sub[f->nsub];
            s->scid = v[0] >> 2;
            s->sad = (v[0] & 3) << 8 | v[1];
            s->tpl = v[2] >> 2;
            s->stl = (int)(bytes / 8);
            memcpy(f->data + used, v + 3, bytes);
            f->off[f->nsub] = used;
            used += (uint32_t)bytes;
            f->nsub++;
        }
        // other items (info, nasc, frpd, *dmy ...) are of no use here
    }
    if (!ptr_ok) return;
    if (!have_deti || bad){
        p->st.bad_frame++;
        return;
    }
    if (p->last >= 0 && (unsigned)p->last == f->dlfc){ // a repeat
        p->st.dup++;
        return;
    }
    f->gap = p->last < 0 || (unsigned)((p->last + 1) % 5000) != f->dlfc;
    if (f->gap && p->last >= 0) p->st.gaps++;
    p->last = f->dlfc;
    p->st.frames++;
    p->cb(p->ctx, f);
}

void edi_parser_feed(edi_parser *p, const uint8_t *buf, size_t n){
    p->st.bytes += n;
    while (n){
        size_t room = AF_MAX_PAYLOAD + 64 - p->fill, k = n < room ? n : room;
        memcpy(p->buf + p->fill, buf, k);
        p->fill += k;
        buf += k;
        n -= k;
        size_t pos = 0;
        for (;;){
            if (p->fill - pos < 12) break; // the smallest AF packet: header 10 + CRC 2
            const uint8_t *a = p->buf + pos;
            // an AF header: "AF", the length, then AR with major revision 1 and the packet type T (the only one defined); the
            // checks keep a stray "AF" in the data from making the parser wait for 64 kB
            if (a[0] != 'A' || a[1] != 'F' || ((a[8] >> 4) & 7) != 1 || a[9] != 'T'){ // lost sync: look for the next one
                pos++;
                p->st.resync++;
                continue;
            }
            size_t len = be32(a + 2);
            if (len > AF_MAX_PAYLOAD - 12){
                pos++;
                p->st.resync++;
                continue;
            }
            if (p->fill - pos < 12 + len) break; // not all of it yet
            const int cf = a[8] >> 7 & 1;
            int ok = 1;
            if (cf) ok = dab_crc16(a, 10 + len) == be16(a + 10 + len);
            if (!ok){ // the length may be what is wrong: do not trust it, look on from the next byte
                p->st.bad_crc++;
                pos++;
                p->st.resync++;
                continue;
            }
            parse_tags(p, a + 10, len);
            pos += 12 + len;
        }
        if (pos){
            memmove(p->buf, p->buf + pos, p->fill - pos);
            p->fill -= pos;
        }
        if (p->fill == AF_MAX_PAYLOAD + 64){ // cannot happen with the checks above; do not wedge
            p->fill = 0;
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// the connection and the queue

struct edi_in {
    pthread_t th;
    atomic_int stop;
    char host[96];
    int port, listen_mode;
    pthread_mutex_t lk;
    edi_frame *q;
    unsigned qw, qr;
    edi_stats st; // the counters of the parser are added in get_stats
    edi_parser *parser;
    int connected;
    char peer[48];
};

static void on_frame(void *ctx, const edi_frame *f){
    edi_in *e = ctx;
    pthread_mutex_lock(&e->lk);
    if (e->qw - e->qr >= QLEN){
        e->qr++;
        e->st.dropped++;
    }
    e->q[e->qw % QLEN] = *f;
    e->qw++;
    pthread_mutex_unlock(&e->lk);
}

static int open_listener(int port){
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return -1;
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons((uint16_t)port);
    if (bind(s, (struct sockaddr *)&a, sizeof a) || listen(s, 2)){
        close(s);
        return -1;
    }
    return s;
}

static int open_client(const char *host, int port, atomic_int *stop){
    char ps[16];
    snprintf(ps, sizeof ps, "%d", port);
    struct addrinfo hints, *res = NULL;
    memset(&hints, 0, sizeof hints);
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host, ps, &hints, &res) || !res) return -1;
    int s = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (s < 0){
        freeaddrinfo(res);
        return -1;
    }
    fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK);
    int r = connect(s, res->ai_addr, res->ai_addrlen);
    freeaddrinfo(res);
    if (r && errno == EINPROGRESS){
        for (int i = 0; i < 20 && !atomic_load(stop); i++){ // up to 4 s, in steps that notice a stop
            struct pollfd pf = { s, POLLOUT, 0 };
            if (poll(&pf, 1, 200) > 0){
                int err = 0;
                socklen_t el = sizeof err;
                getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &el);
                r = err ? -1 : 0;
                break;
            }
            r = -1;
        }
    }
    if (r){
        close(s);
        return -1;
    }
    fcntl(s, F_SETFL, fcntl(s, F_GETFL) & ~O_NONBLOCK);
    return s;
}

static void add_stats(edi_stats *t, const edi_parser *p){
    edi_stats ps;
    edi_parser_stats(p, &ps);
    t->frames += ps.frames;
    t->bad_crc += ps.bad_crc;
    t->bad_frame += ps.bad_frame;
    t->resync += ps.resync;
    t->dup += ps.dup;
    t->gaps += ps.gaps;
    t->bytes += ps.bytes;
}

static void serve(edi_in *e, int s, int ls){ // ls: the listening socket (-1 when connecting): a new caller replaces this one
    int one = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    setsockopt(s, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
    int idle = 10, intvl = 3, cnt = 3; // a dead peer is noticed in about 20 s
    setsockopt(s, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
    setsockopt(s, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof intvl);
    setsockopt(s, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof cnt);
    edi_parser *np = edi_parser_new(on_frame, e);
    if (!np){
        close(s);
        return;
    }
    pthread_mutex_lock(&e->lk);
    e->parser = np; // a new connection starts a new parser (frame count unknown); the counters of the old one were added
    e->connected = 1;
    pthread_mutex_unlock(&e->lk);
    uint8_t buf[8192];
    while (!atomic_load(&e->stop)){
        struct pollfd pf[2] = { { s, POLLIN, 0 }, { ls, POLLIN, 0 } };
        int r = poll(pf, 2, 200);
        if (r < 0 && errno != EINTR) break;
        if (r <= 0) continue;
        if (pf[1].revents & POLLIN) break;
        if (!(pf[0].revents & (POLLIN | POLLHUP | POLLERR))) continue;
        ssize_t n = read(s, buf, sizeof buf);
        if (n <= 0) break;
        edi_parser_feed(np, buf, (size_t)n);
    }
    pthread_mutex_lock(&e->lk);
    e->connected = 0;
    e->parser = NULL;
    add_stats(&e->st, np);
    pthread_mutex_unlock(&e->lk);
    edi_parser_free(np);
    close(s);
}

static void *edi_thread(void *arg){
    edi_in *e = arg;
    int ls = e->listen_mode ? open_listener(e->port) : -1;
    while (!atomic_load(&e->stop)){
        if (e->listen_mode){
            if (ls < 0){ // port in use or not yet free: try again
                usleep(500000);
                ls = open_listener(e->port);
                continue;
            }
            struct pollfd pf = { ls, POLLIN, 0 };
            if (poll(&pf, 1, 200) <= 0) continue;
            struct sockaddr_in pa;
            socklen_t pl = sizeof pa;
            int s = accept(ls, (struct sockaddr *)&pa, &pl);
            if (s < 0) continue;
            pthread_mutex_lock(&e->lk);
            snprintf(e->peer, sizeof e->peer, "%s", inet_ntoa(pa.sin_addr));
            pthread_mutex_unlock(&e->lk);
            serve(e, s, ls);
        } else {
            int s = open_client(e->host, e->port, &e->stop);
            if (s < 0){
                for (int i = 0; i < 10 && !atomic_load(&e->stop); i++) usleep(200000); // 2 s
                continue;
            }
            pthread_mutex_lock(&e->lk);
            snprintf(e->peer, sizeof e->peer, "%.40s:%d", e->host, e->port);
            pthread_mutex_unlock(&e->lk);
            serve(e, s, -1);
            for (int i = 0; i < 5 && !atomic_load(&e->stop); i++) usleep(200000); // 1 s before the next attempt
        }
    }
    if (ls >= 0) close(ls);
    return NULL;
}

edi_in *edi_open(const char *spec){
    if (!spec || !*spec) return NULL;
    edi_in *e = calloc(1, sizeof *e);
    if (!e) return NULL;
    const char *s = spec;
    if (!strncmp(s, "tcp://", 6)) s += 6;
    const char *colon = strrchr(s, ':');
    const char *portstr = colon ? colon + 1 : s;
    char *end;
    long port = strtol(portstr, &end, 10);
    if (*end || port < 1 || port > 65535){
        free(e);
        return NULL;
    }
    e->port = (int)port;
    if (colon) snprintf(e->host, sizeof e->host, "%.*s", (int)(colon - s), s);
    e->listen_mode = !colon || colon == s || !strncmp(s, "*:", 2) || !strncmp(s, "0.0.0.0:", 8);
    pthread_mutex_init(&e->lk, NULL);
    e->q = calloc(QLEN, sizeof *e->q);
    if (!e->q){
        free(e);
        return NULL;
    }
    atomic_init(&e->stop, 0);
    if (pthread_create(&e->th, NULL, edi_thread, e)){
        free(e->q);
        free(e);
        return NULL;
    }
    return e;
}

void edi_close(edi_in *e){
    if (!e) return;
    atomic_store(&e->stop, 1);
    pthread_join(e->th, NULL);
    free(e->q);
    free(e);
}

int edi_pop(edi_in *e, edi_frame *f){
    pthread_mutex_lock(&e->lk);
    int r = e->qw != e->qr;
    if (r){
        *f = e->q[e->qr % QLEN];
        e->qr++;
    }
    pthread_mutex_unlock(&e->lk);
    return r;
}

unsigned edi_fill(edi_in *e){
    pthread_mutex_lock(&e->lk);
    unsigned n = e->qw - e->qr;
    pthread_mutex_unlock(&e->lk);
    return n;
}

void edi_drop(edi_in *e, unsigned n){
    pthread_mutex_lock(&e->lk);
    if (n > e->qw - e->qr) n = e->qw - e->qr;
    e->qr += n;
    if (n && e->qw != e->qr) e->q[e->qr % QLEN].gap = 1; // the next one does not follow the one before
    pthread_mutex_unlock(&e->lk);
}

void edi_get_stats(edi_in *e, edi_stats *s){
    pthread_mutex_lock(&e->lk);
    *s = e->st;
    if (e->parser) add_stats(s, e->parser);
    s->connected = e->connected;
    snprintf(s->peer, sizeof s->peer, "%s", e->connected ? e->peer : "-");
    s->fill = e->qw - e->qr;
    pthread_mutex_unlock(&e->lk);
}

int edi_feed(dab_mod *m, const edi_frame *f){
    int phase = dab_mod_edi_cif_phase(m);
    if (f->gap && phase){
        dab_mod_edi_restart(m);
        phase = 0;
    }
    if (!phase && f->dlfc % 4) return -1;
    const uint8_t *mst[DAB_EDI_MAX_SUB];
    for (int i = 0; i < f->nsub; i++) mst[i] = f->data + f->off[i];
    return dab_mod_push_eti(m, f->fic, f->nsub, f->sub, mst);
}
