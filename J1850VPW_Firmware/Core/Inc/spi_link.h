/**
 * @file spi_link.h
 * @brief Reliable byte-stream link over fixed-size SPI transactions (portable C).
 *
 * The same code runs on both ends: the STM32 (SPI slave) and the ESP32 (SPI master).
 *
 * Every SPI transaction is exactly SPILINK_PKT (64) bytes in each direction, mode 0,
 * MSB first. Each side sends one packet per transaction:
 *
 *   byte 0      magic      0xA5 master->slave, 0x5A slave->master
 *   byte 1      len        payload bytes in this packet (0..SPILINK_PAYLOAD)
 *   byte 2      seq        sequence number of this payload (1, 2, ... 255, 0, 1 ...)
 *   byte 3      session    sender's session id (new after every reset, never 0)
 *   byte 4      ack_seq    last payload seq accepted from the peer
 *   byte 5      ack_sess   peer session that ack_seq belongs to (0 = peer not seen yet)
 *   byte 6      flags      bit0 MORE: sender has more data queued
 *                          bit1 DROP: sender dropped outgoing data (queue full) since last report
 *                          bit2 BUSY: sender could not accept the peer's last payload (no room)
 *   byte 7..59  payload    53 bytes (unused bytes must be 0x00; reserved flag bits must be 0)
 *   byte 60..63 crc32      CRC-32 (IEEE/zlib) over bytes 0..59, big-endian
 *
 * Reliability: stop-and-wait with continuous retransmission. A sender keeps re-sending
 * its current payload (same seq) in every transaction until the peer acknowledges it;
 * the receiver accepts a payload only if seq == last accepted + 1 and it has room, so
 * duplicates are dropped and a full receiver simply stalls the sender (flow control).
 * Bad CRC, wrong magic or a cut-short transaction just loses that packet; the next
 * transaction repeats it. Sessions make both ends resynchronise after either one resets.
 *
 * Per transaction:  slave:  onPacket(rx); buildPacket(tx_for_next_transaction)
 *                   master: buildPacket(tx); <transfer>; onPacket(rx)
 */
#ifndef SPI_LINK_H
#define SPI_LINK_H

#include <stdint.h>
#include <stdbool.h>
#include "host_link.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SPILINK_PKT        64u
#define SPILINK_HDR        7u
#define SPILINK_PAYLOAD    (SPILINK_PKT - SPILINK_HDR - 4u)   /* 53 */
#define SPILINK_MAGIC_M2S  0xA5u
#define SPILINK_MAGIC_S2M  0x5Au

#define SPILINK_F_MORE     0x01u
#define SPILINK_F_DROP     0x02u
#define SPILINK_F_BUSY     0x04u

typedef enum { SPILINK_SLAVE = 0, SPILINK_MASTER = 1 } SpiLinkRole;

typedef struct {
    uint32_t pkts_ok;      /* valid packets received                    */
    uint32_t crc_err;      /* bad CRC                                   */
    uint32_t bad_magic;    /* wrong magic / length (e.g. peer not ready)*/
    uint32_t short_txn;    /* transaction cut short (slave side)        */
    uint32_t accepted;     /* payloads accepted                         */
    uint32_t dup;          /* duplicate payloads ignored                */
    uint32_t retx;         /* payloads sent again                       */
    uint32_t rx_busy;      /* payloads refused for lack of room         */
    uint32_t tx_drop;      /* write() calls refused (queue full)        */
    uint32_t resync;       /* peer reset / session changes seen         */
} SpiLinkStats;

typedef struct {
    uint8_t  role;
    uint8_t  session, peer_session;
    uint8_t  tx_seq, rx_last;
    bool     peer_knows_us;
    bool     out_valid;
    uint8_t  out_len;
    uint8_t  out_sent;          /* times the outstanding payload went out */
    uint8_t  out_buf[SPILINK_PAYLOAD];
    bool     peer_more;         /* peer said it has more queued */
    bool     peer_busy;         /* peer could not take our payload */
    volatile bool drop_flag, busy_flag;
    /* rings: single producer / single consumer, size must be a power of two */
    uint8_t *txr; uint16_t txmask; volatile uint16_t tx_head, tx_tail;
    uint8_t *rxr; uint16_t rxmask; volatile uint16_t rx_head, rx_tail;
    SpiLinkStats st;
} SpiLink;

uint32_t SpiLink_crc32(const uint8_t *d, uint16_t n);

/** session: any non-zero value that differs from the previous run of this side */
void SpiLink_init(SpiLink *l, SpiLinkRole role, uint8_t session,
                  uint8_t *txbuf, uint16_t txsize, uint8_t *rxbuf, uint16_t rxsize);

/* ---- application side (main loop) ---- */
uint16_t SpiLink_available(const SpiLink *l);
int      SpiLink_read(SpiLink *l);
uint16_t SpiLink_space(const SpiLink *l);
bool     SpiLink_write(SpiLink *l, const uint8_t *d, uint16_t n);   /* all or nothing */

/* ---- transaction side (slave: interrupt after each transaction; master: transfer task) ---- */
void SpiLink_buildPacket(SpiLink *l, uint8_t pkt[SPILINK_PKT]);
bool SpiLink_onPacket(SpiLink *l, const uint8_t pkt[SPILINK_PKT]);
/** true while this side has data to deliver (slave: drive DRDY high; master: keep clocking) */
bool SpiLink_wantsTransfer(const SpiLink *l);

/** HostLink adapter so protocol.c can use the link */
void SpiLink_hostLink(SpiLink *l, HostLink *h);

#ifdef __cplusplus
}
#endif
#endif /* SPI_LINK_H */
