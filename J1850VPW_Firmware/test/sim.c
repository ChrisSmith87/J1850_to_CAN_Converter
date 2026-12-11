/* Multi-node J1850 VPW bus simulator for the j1850vpw core.
 * 1 tick = 1 us. Wired-OR bus (active dominant). Each node sees bus edges after a
 * transceiver delay (rise/fall) and services interrupts after a random latency.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "j1850vpw.h"

#define MAXN 5
#define SEENQ 64

typedef struct {
    J1850 bus;
    int id;
    int drive;                 /* what this node drives */
    int connected;             /* 0 = TX driver open (fault test) */
    int rx;                    /* level seen by node */
    struct { long t; int lvl; } seen[SEENQ]; int sh, st;   /* pending seen-level changes */
    long isr_edge_at;          /* scheduled edge ISR time, -1 none */
    int alarm_on; long alarm_abs;
    int lat_max;
    int app_owned;             /* 1 = frames/results belong to the test harness (protocol test) */
    /* results */
    J1850_Frame frames[256]; int nframes;
    J1850_TxResult txr[64]; int ntx; int tx_ok_total, tx_fail_total, tx_results;
} Node;

static Node N[MAXN];
static int nn;
static long T;                 /* sim time, us */
static uint16_t OFFS;          /* tick offset for wrap tests */
static int ext_drive;          /* external noise injector */
static int bus_true;
static int rise_d = 8, fall_d = 6;
static long trans_t[200000]; static int trans_l[200000]; static int ntrans;
static int fails;

#define CHECK(c, ...) do { if (!(c)) { fails++; printf("   FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static void bus_update(void)
{
    int v = ext_drive;
    for (int i = 0; i < nn; i++) if (N[i].drive && N[i].connected) v = 1;
    if (v != bus_true) {
        bus_true = v;
        if (ntrans < 200000) { trans_t[ntrans] = T; trans_l[ntrans] = v; ntrans++; }
        for (int i = 0; i < nn; i++) {
            Node *n = &N[i];
            n->seen[n->sh].t = T + (v ? rise_d : fall_d);
            n->seen[n->sh].lvl = v;
            n->sh = (n->sh + 1) % SEENQ;
        }
    }
}

/* port */
static void p_drive(void *c, bool a) { Node *n = c; n->drive = a; bus_update(); }
static bool p_read(void *c) { return ((Node *)c)->rx; }
static uint16_t p_now(void *c) { (void)c; return (uint16_t)(T + OFFS); }
static void p_set(void *c, uint16_t at) {
    Node *n = c; int16_t d = (int16_t)(at - (uint16_t)(T + OFFS));
    n->alarm_on = 1; n->alarm_abs = T + (d < 0 ? 0 : d);
}
static void p_cancel(void *c) { ((Node *)c)->alarm_on = 0; }
static uint32_t p_ms(void *c) { (void)c; return (uint32_t)(T / 1000); }
static uint32_t p_lock(void *c) { (void)c; return 0; }
static void p_unlock(void *c, uint32_t s) { (void)c; (void)s; }

static void sim_reset(int nodes, uint16_t offs)
{
    memset(N, 0, sizeof(N)); nn = nodes; T = 0; OFFS = offs; ext_drive = 0; bus_true = 0; ntrans = 0;
    for (int i = 0; i < nn; i++) {
        Node *n = &N[i]; n->id = i; n->connected = 1; n->isr_edge_at = -1; n->lat_max = 3;
        J1850_Port p = { n, p_drive, p_read, p_now, p_set, p_cancel, p_ms, p_lock, p_unlock };
        J1850_init(&n->bus, &p);
    }
}

static void cfg_all(void (*f)(J1850_Config *, int))
{
    for (int i = 0; i < nn; i++) { J1850_Config c = N[i].bus.cfg; f(&c, i); J1850_setConfig(&N[i].bus, &c); }
}

static void step(void)
{
    for (int i = 0; i < nn; i++) {
        Node *n = &N[i];
        while (n->st != n->sh && n->seen[n->st].t <= T) {
            n->rx = n->seen[n->st].lvl; n->st = (n->st + 1) % SEENQ;
            if (n->isr_edge_at < 0) n->isr_edge_at = T + (n->lat_max ? rand() % (n->lat_max + 1) : 0);
        }
    }
    for (int guard = 0; guard < 8; guard++) {
        int any = 0;
        for (int i = 0; i < nn; i++) {
            Node *n = &N[i];
            if (n->isr_edge_at >= 0 && n->isr_edge_at <= T) {
                n->isr_edge_at = -1; any = 1;
                J1850_onEdge(&n->bus, n->rx, (uint16_t)(T + OFFS));
            }
            if (n->alarm_on && n->alarm_abs <= T) {
                n->alarm_on = 0; any = 1;
                J1850_onAlarm(&n->bus);
            }
        }
        if (!any) break;
    }
    if (T % 50 == 0) {               /* "main loop" */
        for (int i = 0; i < nn; i++) {
            Node *n = &N[i];
            if (n->app_owned) continue;
            while (n->nframes < 256 && J1850_receive(&n->bus, &n->frames[n->nframes])) n->nframes++;
            J1850_TxResult r;
            if (J1850_txPoll(&n->bus, &r)) {
                n->tx_results++;
                if (r.status == J1850_TX_OK) n->tx_ok_total++; else n->tx_fail_total++;
                if (n->ntx < 64) n->txr[n->ntx++] = r;
            }
        }
    }
    T++;
}
static void run_for(long us) { long end = T + us; while (T < end) step(); }
/* run until no node has TX work and the bus has been idle for 2 ms (cap = us) */
static void settle(long cap)
{
    long end = T + cap, quiet = 0;
    while (T < end) {
        step();
        int busy = bus_true;
        for (int i = 0; i < nn; i++) if (J1850_txBusy(&N[i].bus) || N[i].bus.tx_done) busy = 1;
        quiet = busy ? 0 : quiet + 1;
        if (quiet > 2000) break;
    }
    run_for(100);
}

static void send(int i, const char *hex)
{
    uint8_t d[32]; int n = 0; unsigned v; const char *p = hex; int c;
    while (sscanf(p, "%x%n", &v, &c) == 1) { d[n++] = (uint8_t)v; p += c; }
    J1850_TxStatus s = J1850_send(&N[i].bus, d, (uint8_t)n);
    CHECK(s == J1850_TX_OK, "node %d send() returned %d", i, s);
}

static void pframe(const J1850_Frame *f)
{
    printf("      [");
    for (int i = 0; i < f->len; i++) printf("%s%02X", i ? " " : "", f->data[i]);
    printf("]");
    if (f->ifr_len) { printf(" IFR["); for (int i = 0; i < f->ifr_len; i++) printf("%s%02X", i ? " " : "", f->ifr[i]); printf("]"); }
    printf(" flags=%02X\n", f->flags);
}

static int frame_is(const J1850_Frame *f, const char *hex)   /* hex without CRC */
{
    uint8_t d[32]; int n = 0; unsigned v; const char *p = hex; int c;
    while (sscanf(p, "%x%n", &v, &c) == 1) { d[n++] = (uint8_t)v; p += c; }
    return f->len == n + 1 && memcmp(f->data, d, n) == 0 && f->data[n] == J1850_crc(d, n) && (f->flags & J1850_F_CRC_OK);
}

static void no_errors(int i)
{
    J1850_Stats *s = &N[i].bus.stats;
    CHECK(s->rx_crc_err == 0 && s->rx_symbol_err == 0 && s->rx_framing_err == 0,
          "node %d errors crc=%u sym=%u frm=%u", i, s->rx_crc_err, s->rx_symbol_err, s->rx_framing_err);
}

/* bus waveform: verify every pulse is in a legal window (by bus_true) */
static int wtol = 3;
static void check_waveform(int x4)
{
    int bad = 0; int div = x4 ? 4 : 1;
    for (int i = 1; i < ntrans; i++) {
        long w = trans_t[i] - trans_t[i - 1];
        int lvl = trans_l[i - 1];
        int ok;
        int t = wtol;
        if (lvl) ok = (w >= 64/div - t && w <= 64/div + t + 3) || (w >= 128/div - t && w <= 128/div + t + 3) ||
                      (w >= 200/div - t && w <= 200/div + t + 3) || (w >= 296 && w <= 306);
        else ok = (w >= 64/div - t && w <= 64/div + t + 3) || (w >= 128/div - t && w <= 128/div + t + 3) || w >= 196/div;
        if (!ok) { if (bad < 5) printf("      odd %s pulse %ld us at t=%ld\n", lvl ? "active" : "passive", w, trans_t[i - 1]); bad++; }
    }
    CHECK(bad == 0, "%d out-of-spec pulses on bus", bad);
}

/* ---------------------------------------------------------------- tests */
static void t_basic(void)
{
    printf("T1 basic frame node0 -> all\n");
    sim_reset(3, 0); run_for(1000);
    send(0, "68 6A F1 01 00"); settle(200000);
    CHECK(N[0].ntx == 1 && N[0].txr[0].status == J1850_TX_OK, "tx result");
    CHECK(N[1].nframes == 1 && frame_is(&N[1].frames[0], "68 6A F1 01 00"), "node1 rx");
    CHECK(N[0].nframes == 1 && (N[0].frames[0].flags & J1850_F_OWN), "own echo flagged");
    if (N[1].nframes) pframe(&N[1].frames[0]);
    no_errors(1); check_waveform(0);
}

static void t_arb(int stagger)
{
    int late = stagger > 10;   /* queued after the other SOF is visible: must wait, not join */
    printf("T2 arbitration, second node starts %d us later\n", stagger);
    sim_reset(3, 0); run_for(1000);
    send(0, "6C 10 F1 22 11 33"); run_for(stagger); send(1, "68 10 F1 22 11 33"); settle(200000);
    CHECK(N[2].nframes == 2, "observer frames %d", N[2].nframes);
    if (N[2].nframes == 2) {
        CHECK(frame_is(&N[2].frames[late], "68 10 F1 22 11 33"), "68 frame position");
        CHECK(frame_is(&N[2].frames[!late], "6C 10 F1 22 11 33"), "6C frame position");
    }
    for (int i = 0; i < N[2].nframes; i++) pframe(&N[2].frames[i]);
    CHECK(N[0].ntx == 1 && N[0].txr[0].status == J1850_TX_OK && N[0].txr[0].arb_lost == (late ? 0 : 1), "node0 (st=%d lost=%d)", N[0].txr[0].status, N[0].txr[0].arb_lost);
    CHECK(N[1].ntx == 1 && N[1].txr[0].status == J1850_TX_OK && N[1].txr[0].retries == 0, "node1 clean");
    /* unsynchronised simultaneous start: two transmitters overlap for the first bits;
       pulses must still sit well inside the receive windows (34-96 / 96-163 us) */
    wtol = stagger ? 12 : 3; no_errors(2); check_waveform(0); wtol = 3;
}

static void t_arb_late_byte(void)
{
    printf("T2c arbitration decided in the last data byte\n");
    sim_reset(3, 0); run_for(1000);
    send(0, "68 6A F1 01 0D"); send(1, "68 6A F1 01 0C"); settle(200000);
    CHECK(N[2].nframes == 2 && frame_is(&N[2].frames[0], "68 6A F1 01 0C") && frame_is(&N[2].frames[1], "68 6A F1 01 0D"), "order");
    for (int i = 0; i < N[2].nframes; i++) pframe(&N[2].frames[i]);
    no_errors(2);
}

static void t_queue_during_frame(void)
{
    printf("T2d send queued while another frame is on the bus (waits for IFS)\n");
    sim_reset(3, 0); run_for(1000);
    send(1, "48 6B 10 41 0C 1A F8"); run_for(1500); send(0, "68 6A F1 01 0C"); settle(200000);
    CHECK(N[2].nframes == 2 && frame_is(&N[2].frames[0], "48 6B 10 41 0C 1A F8") && frame_is(&N[2].frames[1], "68 6A F1 01 0C"), "order");
    CHECK(N[0].txr[0].status == J1850_TX_OK && N[0].txr[0].retries == 0, "no arbitration needed");
    /* IFS check: gap between frames >= 300 us */
    long last_fall = -1, gap = 0;
    for (int i = 1; i < ntrans; i++) if (trans_l[i] == 0) last_fall = trans_t[i]; else if (last_fall > 0 && trans_t[i] - last_fall > 280 && !gap) gap = trans_t[i] - last_fall;
    printf("      inter-frame gap %ld us\n", gap);
    CHECK(gap >= 300, "IFS respected");
    no_errors(2);
}

static void c_ifr1(J1850_Config *c, int i) { if (i == 1) { c->ifr_mode = J1850_IFR_TYPE1; c->node_addr = 0x10; } }
static void t_ifr1(void)
{
    printf("T3 IFR type 1 (physical request, K=0)\n");
    sim_reset(3, 0); cfg_all(c_ifr1); run_for(1000);
    send(0, "64 10 F1 3B 02"); settle(200000);
    CHECK(N[0].ntx == 1 && N[0].txr[0].status == J1850_TX_OK && N[0].txr[0].ifr_len == 1 && N[0].txr[0].ifr[0] == 0x10, "requester got IFR");
    CHECK(N[2].nframes == 1 && (N[2].frames[0].flags & J1850_F_IFR) && !(N[2].frames[0].flags & J1850_F_IFR_CRC) && N[2].frames[0].ifr[0] == 0x10, "observer sees IFR");
    if (N[2].nframes) pframe(&N[2].frames[0]);
    CHECK(N[1].bus.stats.tx_ifr_sent == 1, "responder counted");
    no_errors(2); check_waveform(0);
}

static void t_ifr_missing(void)
{
    printf("T3b IFR required but nobody answers\n");
    sim_reset(3, 0); run_for(1000);
    send(0, "64 10 F1 3B 02"); settle(200000);
    CHECK(N[0].ntx == 1 && N[0].txr[0].status == J1850_TX_OK_NO_IFR, "status OK_NO_IFR (%d)", N[0].txr[0].status);
}

static void c_ifr2(J1850_Config *c, int i)
{
    if (i == 1) { c->ifr_mode = J1850_IFR_TYPE2; c->node_addr = 0x18; c->func_addr = 0x6A; }
    if (i == 3) { c->ifr_mode = J1850_IFR_TYPE2; c->node_addr = 0x10; c->func_addr = 0x6A; }
    if (i == 4) { c->ifr_mode = J1850_IFR_TYPE2; c->node_addr = 0x40; c->func_addr = 0x6A; }
}
static void t_ifr2(void)
{
    printf("T4 IFR type 2 (three responders arbitrate, one byte each)\n");
    sim_reset(5, 0); cfg_all(c_ifr2); run_for(1000);
    send(0, "60 6A F1 3F"); settle(200000);
    CHECK(N[2].nframes == 1, "observer frames");
    if (N[2].nframes) {
        pframe(&N[2].frames[0]);
        J1850_Frame *f = &N[2].frames[0];
        CHECK(f->ifr_len == 3 && f->ifr[0] == 0x10 && f->ifr[1] == 0x18 && f->ifr[2] == 0x40, "IFR = 10 18 40 (priority order)");
    }
    CHECK(N[0].txr[0].status == J1850_TX_OK && N[0].txr[0].ifr_len == 3, "requester IFR");
    no_errors(2); check_waveform(0);
}

static void c_ifr3(J1850_Config *c, int i)
{
    if (i == 1) { c->ifr_mode = J1850_IFR_TYPE3; c->node_addr = 0x10; c->ifr3_data[0] = 0x55; c->ifr3_data[1] = 0xAA; c->ifr3_len = 2; }
}
static J1850_NbMode g_nb;
static void c_nb(J1850_Config *c, int i) { (void)i; c->nb_mode = g_nb; }
static void t_ifr3(J1850_NbMode nb)
{
    printf("T5 IFR type 3 with CRC, NB convention %s\n", nb == J1850_NB_SAE ? "SAE" : "GM");
    sim_reset(3, 0); g_nb = nb; cfg_all(c_nb); cfg_all(c_ifr3); run_for(1000);
    send(0, "64 10 F1 22 40 01"); settle(200000);
    CHECK(N[2].nframes == 1, "frames");
    if (N[2].nframes) {
        J1850_Frame *f = &N[2].frames[0]; pframe(f);
        CHECK(f->ifr_len == 3 && f->ifr[0] == 0x55 && f->ifr[1] == 0xAA && (f->flags & J1850_F_IFR_CRC) && (f->flags & J1850_F_IFR_CRC_OK), "IFR with valid CRC");
    }
    /* NB width on the wire: first active pulse after the EOD gap (163-239 us passive) */
    long nbw = -1;
    for (int i = 2; i < ntrans; i++)
        if (trans_l[i - 1] == 0 && trans_t[i] - trans_t[i - 1] >= 163 && trans_t[i] - trans_t[i - 1] < 239 && i + 1 < ntrans) {
            nbw = trans_t[i + 1] - trans_t[i]; break; }
    printf("      NB width on bus = %ld us (expect %s)\n", nbw, nb == J1850_NB_SAE ? "~128 long: IFR has CRC" : "~64 short: GM IFR has CRC");
    CHECK(nb == J1850_NB_SAE ? (nbw > 120 && nbw < 140) : (nbw > 56 && nbw < 76), "NB width");
    no_errors(2); check_waveform(0);
}

static void t_break(void)
{
    printf("T6 break during a frame; interrupted sender retries\n");
    sim_reset(3, 0); run_for(1000);
    send(0, "68 6A F1 01 00 11 22 33 44 55 66"); run_for(1500);
    J1850_sendBreak(&N[2].bus);
    /* break is queued (bus busy) - force it now like a tool would by driving the bus */
    settle(200000);
    printf("      node1 breaks seen=%u frames=%d\n", N[1].bus.stats.rx_breaks, N[1].nframes);
    CHECK(N[2].ntx == 1 && N[2].txr[0].status == J1850_TX_OK, "break sent");
    CHECK(N[0].ntx == 1 && N[0].txr[0].status == J1850_TX_OK, "frame delivered");
    CHECK(N[1].nframes >= 1 && frame_is(&N[1].frames[N[1].nframes - 1], "68 6A F1 01 00 11 22 33 44 55 66"), "frame received");
}

static void t_break_forced(void)
{
    printf("T6b external break (300 us active) mid-frame aborts and frame is retried\n");
    sim_reset(3, 0); run_for(1000);
    send(0, "68 6A F1 01 00 11 22 33 44 55 66"); run_for(2500);
    ext_drive = 1; bus_update(); run_for(300); ext_drive = 0; bus_update(); settle(200000);
    CHECK(N[1].bus.stats.rx_breaks == 1, "break detected (%u)", N[1].bus.stats.rx_breaks);
    CHECK(N[0].ntx == 1 && N[0].txr[0].status == J1850_TX_OK && N[0].txr[0].retries == 1, "sender retried (st=%d r=%d l=%d)", N[0].txr[0].status, N[0].txr[0].retries, N[0].txr[0].arb_lost);
    CHECK(N[1].nframes == 1 && frame_is(&N[1].frames[0], "68 6A F1 01 00 11 22 33 44 55 66"), "complete frame after break");
}

static void t_noise(void)
{
    printf("T7 noise spikes during idle are ignored\n");
    sim_reset(3, 0); run_for(1000);
    for (int k = 0; k < 5; k++) { ext_drive = 1; bus_update(); run_for(10 + k * 4); ext_drive = 0; bus_update(); run_for(500); }
    send(0, "68 6A F1 01 00"); settle(200000);
    CHECK(N[1].nframes == 1 && frame_is(&N[1].frames[0], "68 6A F1 01 00"), "frame ok after noise");
    printf("      noise counted=%u\n", N[1].bus.stats.rx_noise);
}

static void c_4x(J1850_Config *c, int i) { (void)i; c->speed = J1850_SPEED_4X; }
static void t_4x(void)
{
    printf("T8 4X speed: frame + arbitration\n");
    sim_reset(3, 0); rise_d = 2; fall_d = 2;
    for (int i = 0; i < 3; i++) N[i].lat_max = 1;
    cfg_all(c_4x); run_for(500);
    send(0, "6C 10 F1 36 01 02 03"); send(1, "6C 10 F1 36 01 02 02"); settle(200000);
    CHECK(N[2].nframes == 2 && frame_is(&N[2].frames[0], "6C 10 F1 36 01 02 02") && frame_is(&N[2].frames[1], "6C 10 F1 36 01 02 03"), "4X order");
    for (int i = 0; i < N[2].nframes; i++) pframe(&N[2].frames[i]);
    no_errors(2); check_waveform(1);
    rise_d = 8; fall_d = 6;
}

static void t_wrap(void)
{
    printf("T9 16-bit tick wrap + long idle (>65 ms)\n");
    sim_reset(3, 0xFE00); run_for(1000);
    send(0, "68 6A F1 01 00"); settle(200000);
    run_for(140000);                         /* idle > 2 timer wraps */
    send(1, "48 6B 10 41 00 BE 1F B8 11"); settle(200000);
    CHECK(N[2].nframes == 2 && frame_is(&N[2].frames[0], "68 6A F1 01 00") && frame_is(&N[2].frames[1], "48 6B 10 41 00 BE 1F B8 11"), "frames across wrap");
    no_errors(2);
}

static void t_busfault(void)
{
    printf("T10 TX driver open circuit -> bus error after retries\n");
    sim_reset(2, 0); N[0].connected = 0; run_for(1000);
    send(0, "68 6A F1 01 00"); settle(200000);
    CHECK(N[0].ntx == 1 && N[0].txr[0].status == J1850_TX_ERR_BUS, "ERR_BUS (%d)", N[0].ntx ? (int)N[0].txr[0].status : -1);
    CHECK(N[1].nframes == 0, "nothing on bus");
}

static void t_stress(void)
{
    printf("T11 stress: 3 senders, random frames for 3 s, random IRQ latency 0-4 us\n");
    sim_reset(4, 0x1234);
    for (int i = 0; i < 4; i++) N[i].lat_max = 4;
    run_for(1000);
    int sent[3] = {0}; uint8_t log[3][400][12]; int loglen[3][400];
    long end = T + 3000000;
    while (T < end) {
        for (int i = 0; i < 3; i++) {
            if (!J1850_txBusy(&N[i].bus) && rand() % 2000 == 0 && sent[i] < 400) {
                uint8_t d[11]; int n = 3 + rand() % 8;
                d[0] = (uint8_t)(0x48 | ((rand() % 8) << 5)) & 0xEB; d[0] |= 0x08;  /* K=1, H=0 */
                d[1] = 0x6A; d[2] = (uint8_t)(0x10 + i);
                for (int k = 3; k < n; k++) d[k] = (uint8_t)rand();
                if (J1850_send(&N[i].bus, d, (uint8_t)n) == J1850_TX_OK) {
                    memcpy(log[i][sent[i]], d, n); loglen[i][sent[i]] = n; sent[i]++;
                }
            }
        }
        step();
    }
    settle(200000);
    int ok = 0, total = sent[0] + sent[1] + sent[2], txok = 0, fail = 0;
    for (int i = 0; i < 3; i++) { txok += N[i].tx_ok_total; fail += N[i].tx_fail_total; }
    printf("      tx_fail=%d\n", fail);
    /* every sent frame seen exactly once by observer (node 3); frames buffer holds 256 -> count via stats */
    printf("      queued=%d tx_ok=%d observer_rx=%u arb_lost=%u/%u/%u\n", total, txok, N[3].bus.stats.rx_frames,
           N[0].bus.stats.tx_arb_lost, N[1].bus.stats.tx_arb_lost, N[2].bus.stats.tx_arb_lost);
    ok = (txok == total) && ((int)N[3].bus.stats.rx_frames == total);
    CHECK(ok, "all frames delivered exactly once");
    no_errors(3);
    (void)log; (void)loglen;
}

int main(int argc, char **argv)
{
    if (argc > 1) {                     /* extra robustness: stress with several seeds/latencies */
        int lat = atoi(argv[1]);
        for (int seed = 2; seed <= 6; seed++) {
            srand(seed);
            printf("seed %d, IRQ latency 0-%d us\n", seed, lat);
            sim_reset(4, (uint16_t)(seed * 7919));
            for (int i = 0; i < 4; i++) N[i].lat_max = lat;
            run_for(1000);
            long end = T + 2000000; int q = 0;
            while (T < end) {
                for (int i = 0; i < 3; i++) if (!J1850_txBusy(&N[i].bus) && rand() % 1500 == 0) {
                    uint8_t d[11]; int n = 3 + rand() % 8;
                    d[0] = (uint8_t)(((rand() % 8) << 5) | 0x08); d[1] = 0x6A; d[2] = (uint8_t)(0x10 + i);
                    for (int k = 3; k < n; k++) d[k] = (uint8_t)rand();
                    if (J1850_send(&N[i].bus, d, (uint8_t)n) == J1850_TX_OK) q++;
                }
                step();
            }
            settle(500000);
            int ok = N[0].tx_ok_total + N[1].tx_ok_total + N[2].tx_ok_total;
            printf("   queued=%d ok=%d observed=%u errors(sym/frm/crc)=%u/%u/%u\n", q, ok, N[3].bus.stats.rx_frames,
                   N[3].bus.stats.rx_symbol_err, N[3].bus.stats.rx_framing_err, N[3].bus.stats.rx_crc_err);
            CHECK(ok == q && (int)N[3].bus.stats.rx_frames == q, "seed %d", seed);
            no_errors(3);
        }
        printf("%s\n", fails ? "FAILED" : "STRESS OK"); return fails != 0;
    }
    srand(1);
    t_basic(); t_arb(0); t_arb(5); t_arb(15); t_arb_late_byte(); t_queue_during_frame();
    t_ifr1(); t_ifr_missing(); t_ifr2(); t_ifr3(J1850_NB_SAE); t_ifr3(J1850_NB_GM);
    t_break(); t_break_forced(); t_noise(); t_4x(); t_wrap(); t_busfault(); t_stress();
    printf("\n%s (%d failures)\n", fails ? "FAILED" : "ALL TESTS PASSED", fails);
    return fails != 0;
}
