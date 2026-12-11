/* Protocol end-to-end test through the SPI link:
 *   host (SPI master link core) <-> 64-byte transactions with bit errors <-> STM32 (SPI slave
 *   link core) <-> protocol.c <-> J1850 core on the simulated bus with 2 fake ECUs.
 * The host waits 60 us after each transaction and clocks one whenever either side has data,
 * as the ESP32 driver does (DRDY from the slave).
 */
#define main sim_main
#include "sim.c"
#undef main
#include "protocol.h"
#include "spi_link.h"

static ProtocolParser PP;
static SpiLink HM, DS;                                  /* host master, device slave */
static uint8_t hm_tx[1024], hm_rx[2048], ds_tx[1024], ds_rx[256];
static uint8_t ds_armed[SPILINK_PKT];
static HostLink DL;                                     /* device side HostLink */
static uint8_t out_buf[8192]; static int out_n;          /* bytes the host has read */
static double link_ber = 0.0;                            /* chance a packet is corrupted */
static long link_txns, next_txn_at;
static int host_reads = 1;

static void host_raw(const uint8_t *d, int n) { while (!SpiLink_write(&HM, d, (uint16_t)n)) { } }

static void host_send(uint8_t cmd, const char *hex)
{
    uint8_t d[70]; int n = 0; unsigned v; const char *p = hex; int c;
    uint8_t f[80]; int k = 0;
    while (hex && sscanf(p, "%x%n", &v, &c) == 1) { d[n++] = (uint8_t)v; p += c; }
    f[k++] = 0x02; f[k++] = (uint8_t)(1 + n); f[k++] = cmd;
    for (int i = 0; i < n; i++) f[k++] = d[i];
    f[k++] = 0x03;
    host_raw(f, k);
}

static void link_txn(void)
{
    uint8_t m[SPILINK_PKT], a[SPILINK_PKT], b[SPILINK_PKT];
    SpiLink_buildPacket(&HM, m);
    memcpy(a, m, SPILINK_PKT); memcpy(b, ds_armed, SPILINK_PKT);
    if (rand() < link_ber * RAND_MAX) a[rand() % SPILINK_PKT] ^= (uint8_t)(1u << (rand() % 8));
    if (rand() < link_ber * RAND_MAX) b[rand() % SPILINK_PKT] ^= (uint8_t)(1u << (rand() % 8));
    SpiLink_onPacket(&DS, a); SpiLink_buildPacket(&DS, ds_armed);     /* STM32 end-of-transaction IRQ */
    SpiLink_onPacket(&HM, b);
    link_txns++;
    int c; while (host_reads && out_n < (int)sizeof(out_buf) && (c = SpiLink_read(&HM)) >= 0) out_buf[out_n++] = (uint8_t)c;
}

static void link_init_rx(uint16_t host_rx_size)
{
    static uint8_t sess = 0x70;
    sess++;
    SpiLink_init(&HM, SPILINK_MASTER, sess, hm_tx, sizeof hm_tx, hm_rx, host_rx_size);
    SpiLink_init(&DS, SPILINK_SLAVE, 0x01, ds_tx, sizeof ds_tx, ds_rx, sizeof ds_rx);
    SpiLink_hostLink(&DS, &DL);
    SpiLink_buildPacket(&DS, ds_armed);
    out_n = 0;
}
static void link_init(void) { link_init_rx(sizeof hm_rx); }

/* ECU behaviour on nodes 1, 2: answer mode 01 PID 00 functional request */
static void ecu_poll(int i, uint8_t src, const char *reply)
{
    J1850_Frame f;
    while (J1850_receive(&N[i].bus, &f)) {
        if (f.len >= 5 && f.data[0] == 0x68 && f.data[1] == 0x6A && f.data[3] == 0x01) {
            uint8_t d[16]; int n = 0; unsigned v; const char *p = reply; int c;
            while (sscanf(p, "%x%n", &v, &c) == 1) { d[n++] = (uint8_t)v; p += c; }
            d[2] = src; J1850_send(&N[i].bus, d, (uint8_t)n);
        }
    }
    J1850_TxResult r; J1850_txPoll(&N[i].bus, &r);
}

static void run_proto(long us)
{
    long end = T + us;
    while (T < end) {
        step();
        /* SPI: a 64-byte transaction at 4 MHz takes 128 us, then >= 60 us gap */
        if (T >= next_txn_at && (SpiLink_wantsTransfer(&HM) || SpiLink_wantsTransfer(&DS) || HM.peer_more)) {
            link_txn(); next_txn_at = T + 190;
        }
        if (T % 50 == 0) {
            Protocol_process(&PP, &DL, &N[0].bus);
            Protocol_task(&PP, &DL, &N[0].bus);
            ecu_poll(1, 0x10, "48 6B 10 41 00 BE 1F B8 11");
            ecu_poll(2, 0x18, "48 6B 18 41 00 80 00 00 00");
        }
    }
}

static int quiet;
/* parse device output into frames and print */
static int out_frames(uint8_t cmds[], int lens[], uint8_t data[][64])
{
    int n = 0, i = 0;
    while (i < out_n) {
        if (out_buf[i] != 0x02) { i++; continue; }
        if (i + 1 >= out_n || i + 3 + out_buf[i + 1] > out_n) break;          /* frame not complete yet */
        int len = out_buf[i + 1]; cmds[n] = out_buf[i + 2]; lens[n] = len - 1;
        memcpy(data[n], &out_buf[i + 3], len - 1);
        if (out_buf[i + 2 + len] != 0x03) printf("   bad ETX\n");
        if (!quiet) { printf("      <- %02X:", cmds[n]); for (int k = 0; k < len - 1 && k < 24; k++) printf(" %02X", data[n][k]); printf("\n"); }
        n++; i += 3 + len;
    }
    memmove(out_buf, out_buf + i, out_n - i); out_n -= i;   /* keep an incomplete tail */
    return n;
}

int main(void)
{
    uint8_t cmd[512]; int len[512]; static uint8_t dat[512][64]; int n;
    srand(7);
    sim_reset(3, 0); N[0].app_owned = 1; link_init(); Protocol_init(&PP);
    for (int i = 0; i < 3; i++) N[i].bus.port.ctx = &N[i];   /* (ctx already set) */
    run_proto(2000);

    printf("P1 IDENTIFY\n");
    host_send(0x49, NULL); run_proto(500); n = out_frames(cmd, len, dat);
    CHECK(n == 1 && cmd[0] == 0x06 && len[0] == 1 && dat[0][0] == 0x4A, "identify");

    printf("P2 REQUEST 68 6A F1 01 00 (functional OBD mode 01 PID 00), 100 ms window\n");
    host_send(0x03, "00 64 00 68 6A F1 01 00"); run_proto(150000); n = out_frames(cmd, len, dat);
    int resp = 0, done = -1;
    for (int i = 0; i < n; i++) { if (cmd[i] == 0x11) resp++; if (cmd[i] == 0x12) done = i; }
    CHECK(cmd[0] == 0x06, "ACK first");
    CHECK(resp == 2, "two ECU responses (%d)", resp);
    CHECK(done == n - 1 && dat[done][0] == 0 && dat[done][1] == 2, "REQ_DONE status 0 count 2");

    printf("P3 REQUEST with max_responses = 1 finishes early\n");
    host_send(0x03, "03 E8 01 68 6A F1 01 00"); run_proto(60000); n = out_frames(cmd, len, dat);
    resp = 0; for (int i = 0; i < n; i++) if (cmd[i] == 0x11) resp++;
    CHECK(resp == 1 && cmd[n - 1] == 0x12 && dat[n - 1][1] == 1, "1 response then done");
    run_proto(60000); out_frames(cmd, len, dat);   /* drain the late 2nd reply */

    printf("P4 REQUEST nobody answers -> status 1 after timeout\n");
    host_send(0x03, "00 32 00 68 6A F1 09 02"); run_proto(100000); n = out_frames(cmd, len, dat);
    CHECK(cmd[n - 1] == 0x12 && dat[n - 1][0] == 1 && dat[n - 1][1] == 0, "timeout status");

    printf("P5 SEND (v1 behaviour: ACK after frame is on the bus) + RX_MODE 1 streaming\n");
    host_send(0x01, "01"); run_proto(500); out_frames(cmd, len, dat);
    host_send(0x02, "68 6A F1 01 00"); run_proto(60000); n = out_frames(cmd, len, dat);
    int acks = 0, rx = 0; for (int i = 0; i < n; i++) { if (cmd[i] == 0x06) acks++; if (cmd[i] == 0x10) rx++; }
    CHECK(acks == 1 && rx == 2, "ACK + 2 streamed ECU frames (acks=%d rx=%d)", acks, rx);

    printf("P6 SET_FILTER: only source 0x18\n");
    host_send(0x08, "01 00 00 18 00 00 FF"); run_proto(500); out_frames(cmd, len, dat);
    host_send(0x02, "68 6A F1 01 00"); run_proto(60000); n = out_frames(cmd, len, dat);
    rx = 0; for (int i = 0; i < n; i++) if (cmd[i] == 0x10) { rx++; CHECK(dat[i][2] == 0x18, "filtered src"); }
    CHECK(rx == 1, "one frame passes filter");
    host_send(0x08, "00"); run_proto(500); out_frames(cmd, len, dat);

    printf("P7 RX_MODE 2 extended + TX_RESULT\n");
    host_send(0x01, "02"); run_proto(500); out_frames(cmd, len, dat);
    host_send(0x02, "68 6A F1 01 00"); run_proto(60000); n = out_frames(cmd, len, dat);
    int txr = 0, ext = 0; for (int i = 0; i < n; i++) { if (cmd[i] == 0x13) txr++; if (cmd[i] == 0x20) ext++; }
    CHECK(txr == 1 && ext == 2, "tx_result + 2 ext frames");

    printf("P8 SET_CONFIG + GET_STATUS\n");
    host_send(0x04, "03 F5"); run_proto(500); n = out_frames(cmd, len, dat);
    CHECK(n == 1 && cmd[0] == 0x06 && N[0].bus.cfg.node_addr == 0xF5, "node addr set");
    host_send(0x07, NULL); run_proto(3000); n = out_frames(cmd, len, dat);
    CHECK(n == 1 && cmd[0] == 0x14 && len[0] == 58 && dat[0][0] == 2, "status v2");

    printf("P9 BREAK\n");
    host_send(0x06, NULL); run_proto(5000); n = out_frames(cmd, len, dat);
    CHECK(n >= 1 && cmd[n - 1] == 0x06, "break ACK");

    printf("P10 malformed frame -> NACK, parser recovers\n");
    { const uint8_t bad[] = { 0x02, 0x02, 0x49, 0x00, 0x55 }; host_raw(bad, 5); }
    host_send(0x49, NULL); run_proto(500); n = out_frames(cmd, len, dat);
    CHECK(n == 2 && cmd[0] == 0x15 && cmd[1] == 0x06, "nack then identify");

    printf("P11 LINK_STATS\n");
    host_send(0x0A, NULL); run_proto(2000); n = out_frames(cmd, len, dat);
    CHECK(n == 1 && cmd[0] == 0x16 && dat[0][0] == 11 && len[0] == 1 + 44, "link stats frame");

    printf("P12 every bus frame reaches the host while the SPI link corrupts 20%% of packets\n");
    link_ber = 0.2; quiet = 1;
    host_send(0x01, "02"); run_proto(2000); out_frames(cmd, len, dat);
    int sent = 0;
    for (int r = 0; r < 60; r++) { host_send(0x02, "68 6A F1 01 00"); sent++; run_proto(30000); }
    run_proto(100000);
    n = out_frames(cmd, len, dat);
    ext = 0; acks = 0; for (int i = 0; i < n; i++) { if (cmd[i] == 0x20) ext++; if (cmd[i] == 0x06) acks++; }
    printf("      %d ACKs, %d RX_EXT frames over %ld SPI transactions (host crc errors %u, device crc errors %u)\n",
           acks, ext, link_txns, HM.st.crc_err, DS.st.crc_err);
    CHECK(acks == sent && ext == 2 * sent, "no loss through a noisy link (acks %d/%d, frames %d/%d)", acks, sent, ext, 2 * sent);
    CHECK(PP.evt_dropped == 0, "no events dropped");
    link_ber = 0; quiet = 0;

    printf("P13 host stops reading for 1 s: queues fill, protocol holds frames back, nothing lost\n");
    quiet = 1;
    link_init_rx(128);                       /* small host buffer so the device side has to hold data */
    host_send(0x01, "02"); run_proto(5000); out_frames(cmd, len, dat);
    host_reads = 0;
    uint16_t maxq = 0;
    for (int r = 0; r < 25; r++) {
        host_send(0x02, "68 6A F1 01 00");
        for (int k = 0; k < 40; k++) { run_proto(1000); uint16_t q = (uint16_t)(sizeof ds_tx - 1u - SpiLink_space(&DS)); if (q > maxq) maxq = q; }
    }
    host_reads = 1;
    run_proto(400000);
    n = out_frames(cmd, len, dat);
    if (getenv("PT_DEBUG")) { for (int i = 0; i < n; i++) printf("%02X ", cmd[i]); printf("\n   left: out_n %d host rx %u dev tx %u dev rx %u dev out %d hm out %d pend %d j1850 rxq?\n", out_n,
        SpiLink_available(&HM), (unsigned)(sizeof ds_tx - 1u - SpiLink_space(&DS)), SpiLink_available(&DS), DS.out_valid, HM.out_valid, PP.pend);
        printf("   j1850: tx_state %d tx_done %d busy %d txframes %u arb %u buserr %u rx %u qdrop %u T=%ld\n", N[0].bus.tx_state, N[0].bus.tx_done,
           J1850_txBusy(&N[0].bus), N[0].bus.stats.tx_frames, N[0].bus.stats.tx_arb_lost, N[0].bus.stats.tx_bus_err, N[0].bus.stats.rx_frames, N[0].bus.stats.rx_queue_drop, T); }
    int nacks = 0, txres = 0;
    ext = 0; acks = 0;
    for (int i = 0; i < n; i++) { if (cmd[i] == 0x20) ext++; if (cmd[i] == 0x06) acks++; if (cmd[i] == 0x15) nacks++; if (cmd[i] == 0x13) txres++; }
    printf("      device queue peaked at %u of %u bytes; then %d ACKs, %d NACKs, %d TX_RESULTs, %d RX_EXT frames; host busy refusals %u\n",
           maxq, (unsigned)sizeof ds_tx - 1u, acks, nacks, txres, ext, HM.st.rx_busy);
    /* while the device was stalled, SENDs queued up behind each other: a SEND that arrives
     * while the previous one is still going out is NACKed (v1 rule), so count per outcome */
    CHECK(maxq > 700, "device queue actually filled (%u)", maxq);
    CHECK(acks + nacks == 25 && txres == acks, "every SEND answered (acks %d nacks %d)", acks, nacks);
    CHECK(PP.evt_dropped == 0 && N[0].bus.stats.rx_queue_drop == 0, "nothing dropped (proto %u, j1850 queue %u)",
          PP.evt_dropped, N[0].bus.stats.rx_queue_drop);
    CHECK(ext == 2 * acks, "both ECU replies for every frame sent (%d for %d)", ext, acks);
    quiet = 0;

    printf("\n%s (%d failures)\n", fails ? "FAILED" : "PROTOCOL TESTS PASSED", fails);
    return fails != 0;
}
