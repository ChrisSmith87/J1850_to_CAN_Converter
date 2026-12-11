/* SPI link test: master and slave spi_link cores exchanging 64-byte packets over a
 * faulty channel (bit errors, cut-short transactions, slave not re-armed in time,
 * slow consumers, resets of either side, session-id collisions).
 *
 * Each side writes numbered records; the other side checks that every record arrives
 * intact, in order and exactly once. Gaps are only allowed across a reset of the
 * sender or receiver (data in flight is lost with the side that reset).
 *
 *   gcc -std=c99 -O2 -Wall -Wextra -I ../Core/Inc link_test.c ../Core/Src/spi_link.c -o lt && ./lt
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "spi_link.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("   FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static double frand(void) { return rand() / (RAND_MAX + 1.0); }

/* ---------------- record stream writer / checker ---------------- */
typedef struct {
    uint32_t next_tx;           /* next record number to write                */
    uint8_t  pend[300]; int plen;   /* record that did not fit yet (all-or-nothing writes) */
    /* receiver */
    uint8_t  buf[400]; int blen;
    uint32_t next_rx, got, bad, gaps, dupes;
    int      allow_gap;         /* set when a reset happened */
} Stream;

static int mk_record(uint32_t n, uint8_t *r)
{
    int len = 1 + rand() % 120;
    r[0] = 0xC3; r[1] = (uint8_t)len; r[2] = (uint8_t)(n >> 16); r[3] = (uint8_t)(n >> 8); r[4] = (uint8_t)n;
    uint8_t sum = 0;
    for (int i = 0; i < len; i++) { r[5 + i] = (uint8_t)(n * 7 + i * 13); sum += r[5 + i]; }
    r[5 + len] = (uint8_t)(sum ^ r[2] ^ r[3] ^ r[4] ^ 0x5A);
    return 6 + len;
}

static void writer(Stream *s, SpiLink *l, double rate)
{
    if (s->plen == 0 && frand() < rate) s->plen = mk_record(s->next_tx, s->pend);
    if (s->plen && SpiLink_write(l, s->pend, (uint16_t)s->plen)) { s->plen = 0; s->next_tx++; }
}

static void reader(Stream *s, SpiLink *l, int max)
{
    int c;
    while (max-- > 0 && s->blen < (int)sizeof(s->buf) && (c = SpiLink_read(l)) >= 0) s->buf[s->blen++] = (uint8_t)c;
    for (;;) {
        int i = 0;
        while (i < s->blen && s->buf[i] != 0xC3) i++;
        if (i) { if (!s->allow_gap) s->bad++; memmove(s->buf, s->buf + i, s->blen - i); s->blen -= i; }
        if (s->blen < 6) return;
        int len = s->buf[1], tot = 6 + len;
        if (s->blen < tot) return;
        uint8_t sum = 0; for (int k = 0; k < len; k++) sum += s->buf[5 + k];
        uint32_t n = ((uint32_t)s->buf[2] << 16) | ((uint32_t)s->buf[3] << 8) | s->buf[4];
        bool ok = (uint8_t)(sum ^ s->buf[2] ^ s->buf[3] ^ s->buf[4] ^ 0x5A) == s->buf[5 + len];
        for (int k = 0; ok && k < len; k++) if (s->buf[5 + k] != (uint8_t)(n * 7 + k * 13)) ok = false;
        if (!ok) {                                   /* not a real record start: skip one byte */
            if (!s->allow_gap) s->bad++;
            memmove(s->buf, s->buf + 1, s->blen - 1); s->blen -= 1; continue;
        }
        if (n == s->next_rx) { s->got++; s->next_rx++; }
        else if (n > s->next_rx) { if (!s->allow_gap) s->gaps++; s->got++; s->next_rx = n + 1; }
        else if (s->allow_gap) { s->got++; s->next_rx = n + 1; }   /* receiver reset: replay is expected */
        else s->dupes++;
        s->allow_gap = 0;
        memmove(s->buf, s->buf + tot, s->blen - tot); s->blen -= tot;
    }
}

/* ---------------- the two ends ---------------- */
static SpiLink M, S;
static uint8_t mtx[1024], mrx[512], stx[1024], srx[256];
static uint8_t s_armed[SPILINK_PKT];            /* packet the slave has loaded for the next transaction */
static int s_ready;                             /* slave re-armed in time */
static uint8_t s_sess = 1;
static Stream m2s, s2m;                         /* m2s: master writes, slave reads */

static void slave_boot(void)
{
    s_sess = (uint8_t)(s_sess % 255u + 1u);     /* like the STM32 backup-register counter */
    SpiLink_init(&S, SPILINK_SLAVE, s_sess, stx, sizeof stx, srx, sizeof srx);
    SpiLink_buildPacket(&S, s_armed);
    s_ready = 1;
}

static void master_boot(int collide)
{
    static uint8_t sess = 0;
    uint8_t ns = collide && sess ? sess : (uint8_t)(1 + rand() % 255);
    sess = ns;
    SpiLink_init(&M, SPILINK_MASTER, ns, mtx, sizeof mtx, mrx, sizeof mrx);
}

typedef struct { double ber_pkt, p_short, p_notready; } Chan;

static long txns, false_accept;
static uint8_t s_sent[SPILINK_PKT];
static void transaction(const Chan *c)
{
    uint8_t mpkt[SPILINK_PKT], at_slave[SPILINK_PKT], at_master[SPILINK_PKT];
    SpiLink_buildPacket(&M, mpkt);
    memcpy(at_slave, mpkt, SPILINK_PKT);
    int s_ready_was = s_ready;
    if (s_ready) memcpy(at_master, s_armed, SPILINK_PKT); else memset(at_master, 0, SPILINK_PKT);
    memcpy(s_sent, at_master, SPILINK_PKT);
    if (frand() < c->ber_pkt) at_slave[rand() % SPILINK_PKT] ^= (uint8_t)(1u << (rand() % 8));
    if (frand() < c->ber_pkt) at_master[rand() % SPILINK_PKT] ^= (uint8_t)(1u << (rand() % 8));
    int cut = frand() < c->p_short;
    if (cut) { int k = rand() % SPILINK_PKT; memset(at_master + k, 0xFF, SPILINK_PKT - k); }
    /* slave: end of transaction */
    if (!s_ready || cut) S.st.short_txn++;
    else SpiLink_onPacket(&S, at_slave);
    SpiLink_buildPacket(&S, s_armed);
    s_ready = !(frand() < c->p_notready);        /* next transaction comes before the slave re-armed */
    if (!s_ready) { /* it re-arms a bit later; the packet stays the same */ }
    /* master */
    if (SpiLink_onPacket(&M, at_master) && memcmp(at_master, s_sent, SPILINK_PKT) != 0) {
        false_accept++;
        if (getenv("LT_DEBUG")) { printf("   false accept: ready=%d cut=%d diff at", s_ready_was, cut);
            for (unsigned k = 0; k < SPILINK_PKT; k++) if (at_master[k] != s_sent[k]) printf(" %u:%02X->%02X", k, s_sent[k], at_master[k]);
            printf("\n"); }
    }
    txns++;
}

static void run(const Chan *c, long n, double wrate_m, double wrate_s, int rd_m, int rd_s)
{
    for (long i = 0; i < n; i++) {
        writer(&m2s, &M, wrate_m); writer(&s2m, &S, wrate_s);
        transaction(c);
        if (!s_ready && frand() < 0.9) s_ready = 1;
        reader(&m2s, &S, rd_s); reader(&s2m, &M, rd_m);
    }
}

static void drain(const Chan *c)
{
    for (int i = 0; i < 4000; i++) {
        transaction(c); s_ready = 1;
        reader(&m2s, &S, 1000); reader(&s2m, &M, 1000);
        if (!SpiLink_wantsTransfer(&M) && !SpiLink_wantsTransfer(&S) && i > 4) break;
    }
}

static void report(const char *name)
{
    printf("   %-34s m->s %6u rec (gaps %u bad %u dup %u)   s->m %6u rec (gaps %u bad %u dup %u)\n", name,
           m2s.got, m2s.gaps, m2s.bad, m2s.dupes, s2m.got, s2m.gaps, s2m.bad, s2m.dupes);
}

static void fresh(void)
{
    memset(&m2s, 0, sizeof m2s); memset(&s2m, 0, sizeof s2m);
    master_boot(0); slave_boot();
}

static void expect_clean(const char *name)
{
    report(name);
    CHECK(m2s.gaps == 0 && m2s.bad == 0 && m2s.dupes == 0, "%s: m->s stream damaged", name);
    CHECK(s2m.gaps == 0 && s2m.bad == 0 && s2m.dupes == 0, "%s: s->m stream damaged", name);
    CHECK(m2s.got == m2s.next_tx && s2m.got == s2m.next_tx, "%s: records missing (m->s %u/%u, s->m %u/%u)",
          name, m2s.got, m2s.next_tx, s2m.got, s2m.next_tx);
}

int main(void)
{
    srand(12345);

    /* CRC-32 check value: "123456789" -> 0xCBF43926 */
    CHECK(SpiLink_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926UL, "crc32 check value");

    Chan clean = { 0, 0, 0 }, noisy = { 0.05, 0.02, 0.02 }, awful = { 0.30, 0.10, 0.10 };

    printf("L1 clean channel, both directions busy\n");
    fresh(); run(&clean, 50000, 0.3, 0.3, 1000, 1000); drain(&clean);
    expect_clean("clean");
    printf("   %.2f payloads accepted per transaction (both directions together), %ld transactions\n",
           (double)(M.st.accepted + S.st.accepted) / txns, txns);

    printf("L2 5%% packet corruption, 2%% cut-short, 2%% slave late\n");
    fresh(); run(&noisy, 80000, 0.3, 0.3, 1000, 1000); drain(&clean);
    expect_clean("noisy");
    printf("   master: crc %u magic %u retx %u | slave: crc %u short %u retx %u\n",
           M.st.crc_err, M.st.bad_magic, M.st.retx, S.st.crc_err, S.st.short_txn, S.st.retx);

    printf("   false CRC accepts so far: %ld\n", false_accept);
    printf("L3 30%% corruption, 10%% cut-short, 10%% slave late\n");
    fresh(); run(&awful, 80000, 0.3, 0.3, 1000, 1000); drain(&clean);
    expect_clean("awful");

    printf("L4 slow readers (flow control: full receive buffer stalls the sender, no loss)\n");
    fresh(); run(&noisy, 60000, 0.5, 0.5, 3, 3); drain(&clean);
    expect_clean("slow readers");
    CHECK(S.st.rx_busy > 0 && M.st.rx_busy > 0, "flow control exercised (slave busy %u, master busy %u)", S.st.rx_busy, M.st.rx_busy);

    printf("L5 slave (STM32) resets, master keeps running\n");
    fresh();
    for (int r = 0; r < 40; r++) {
        run(&noisy, 2000, 0.3, 0.3, 1000, 1000);
        slave_boot(); s2m.allow_gap = 1; m2s.allow_gap = 1;
        m2s.blen = 0;                               /* the slave's half-parsed bytes are gone with it */
    }
    run(&noisy, 3000, 0.3, 0.3, 1000, 1000); drain(&clean);
    report("slave resets");
    CHECK(m2s.dupes == 0 && s2m.dupes == 0, "duplicates after slave reset");
    CHECK(m2s.bad == 0 && s2m.bad == 0, "corruption after slave reset");
    CHECK(m2s.next_tx - m2s.got < 40u * 6u && s2m.next_tx - s2m.got < 40u * 25u, "lost too much across resets");
    CHECK(S.st.resync >= 1 && M.st.resync >= 40, "resync counted (slave %u master %u)", S.st.resync, M.st.resync);

    printf("L6 master (ESP32) resets, incl. 50%% with the SAME session id\n");
    fresh();
    for (int r = 0; r < 40; r++) {
        run(&noisy, 2000, 0.3, 0.3, 1000, 1000);
        master_boot(r & 1); m2s.allow_gap = 1; s2m.allow_gap = 1;
        s2m.blen = 0;
    }
    run(&noisy, 3000, 0.3, 0.3, 1000, 1000); drain(&clean);
    report("master resets");
    CHECK(m2s.dupes == 0 && s2m.dupes == 0, "duplicates after master reset");
    CHECK(m2s.bad == 0 && s2m.bad == 0, "corruption after master reset");
    long before = m2s.got + s2m.got;
    run(&noisy, 5000, 0.3, 0.3, 1000, 1000); drain(&clean);
    CHECK((long)(m2s.got + s2m.got) > before + 1000, "link keeps working after resets");

    printf("L7 idle: nothing to send -> neither side asks for transfers\n");
    fresh(); drain(&clean);
    CHECK(!SpiLink_wantsTransfer(&M) && !SpiLink_wantsTransfer(&S), "idle");

    CHECK(false_accept == 0, "packets with errors accepted: %ld", false_accept);
    printf("\n%ld transactions in total\n", txns);
    printf("%s (%d failures)\n", fails ? "FAILED" : "SPI LINK TESTS PASSED", fails);
    return fails != 0;
}
