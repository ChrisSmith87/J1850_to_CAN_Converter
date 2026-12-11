/**
 * @file protocol.h
 * @brief STX/ETX framed host protocol: host <-> J1850 VPW interface (v2.1)
 *
 * Transport-independent: the frames travel over any reliable byte stream (HostLink).
 * On the rev C board that stream is the SPI link to the ESP32 (spi_link.h).
 *
 * Frame: [ STX 0x02 | LEN | CMD | DATA[LEN-1] | ETX 0x03 ]   (LEN counts CMD + DATA)
 *
 * Host -> device commands
 *   0x01 RX_MODE     [mode]  0 = off, 1 = stream valid frames as 0x10 (v1 format),
 *                            2 = stream every frame as 0x20 (flags, time, IFR)
 *   0x02 SEND        [J1850 bytes, no CRC]  -> ACK when sent / NACK on failure (v1 behaviour)
 *   0x03 REQUEST     [timeout_ms hi, lo, max_responses(0 = until timeout), J1850 bytes]
 *                    -> ACK, then 0x11 per response, then 0x12 REQ_DONE
 *   0x04 SET_CONFIG  [key, value...]   (see PCFG_* below) -> ACK/NACK
 *   0x05 SET_IFR3    [bytes]  payload for type-3 IFR answers (CRC added) -> ACK
 *   0x06 BREAK       -> ACK when sent
 *   0x07 GET_STATUS  -> 0x14
 *   0x08 SET_FILTER  [n, n x (v0 v1 v2 m0 m1 m2)]  stream only frames whose header
 *                    (byte & m) == v for any filter; n = 0 clears -> ACK
 *   0x09 CANCEL      abort an active REQUEST -> ACK (+ 0x12 with status 3)
 *   0x0A LINK_STATS  -> 0x16 (transport counters, diagnostics)
 *   0x49 IDENTIFY    -> ACK frame carrying 0x4A
 *
 * Device -> host
 *   0x06 ACK, 0x15 NACK
 *   0x10 RX          [frame bytes incl. CRC]                         (RX_MODE 1)
 *   0x20 RX_EXT      [flags, time_ms(4), len, frame..., ifr_len, ifr...] (RX_MODE 2)
 *   0x11 RESPONSE    [frame bytes incl. CRC]   reply matched to a REQUEST
 *   0x12 REQ_DONE    [status, count, tx_status, ifr_len, ifr...]
 *                    status 0 = done/max reached, 1 = timeout with no response,
 *                           2 = request could not be sent, 3 = cancelled
 *   0x13 TX_RESULT   [tx_status, arb_lost hi, lo, retries, ifr_len, ifr...] (RX_MODE 2 only)
 *   0x14 STATUS      [ver_major, ver_minor, 14 x uint32 big-endian counters]
 *   0x16 LINK_STATS  [n, n x uint32 big-endian]: link pkts_ok, crc_err, bad_magic, short_txn,
 *                    accepted, dup, retx, rx_busy, tx_drop, resync, then protocol events_dropped
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "host_link.h"
#include "j1850vpw.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S_STX            0x02u
#define S_ETX            0x03u
#define S_ACK            0x06u
#define S_NACK           0x15u

#define CMD_RX_MODE      0x01u
#define CMD_SEND         0x02u
#define CMD_REQUEST      0x03u
#define CMD_SET_CONFIG   0x04u
#define CMD_SET_IFR3     0x05u
#define CMD_BREAK        0x06u
#define CMD_GET_STATUS   0x07u
#define CMD_SET_FILTER   0x08u
#define CMD_CANCEL       0x09u
#define CMD_LINK_STATS   0x0Au
#define CMD_IDENTIFY     0x49u
#define DEVICE_ID        0x4Au

#define EVT_RX           0x10u
#define EVT_RESPONSE     0x11u
#define EVT_REQ_DONE     0x12u
#define EVT_TX_RESULT    0x13u
#define EVT_STATUS       0x14u
#define EVT_RX_EXT       0x20u
#define EVT_LINK_STATS   0x16u

/* SET_CONFIG keys */
#define PCFG_SPEED        0x01u  /* 0 = 1X, 1 = 4X                         */
#define PCFG_NB_MODE      0x02u  /* 0 = SAE, 1 = GM                        */
#define PCFG_NODE_ADDR    0x03u  /* our physical address                   */
#define PCFG_IFR_MODE     0x04u  /* 0 off, 1 type1, 2 type2, 3 type3       */
#define PCFG_FUNC_ADDR    0x05u  /* functional address answered (type 2)   */
#define PCFG_MAX_RETRIES  0x06u
#define PCFG_ARB_TIMEOUT  0x07u  /* 2 bytes, ms                            */
#define PCFG_MAX_TX_LEN   0x08u  /* incl. CRC; 12 = SAE limit              */
#define PCFG_CONSOLIDATED 0x09u  /* 1 = decode H/K header bits             */
#define PCFG_ECHO_OWN     0x0Au  /* 1 = stream our own frames too          */
#define PCFG_PASS_BAD_CRC 0x0Bu  /* 1 = RX_EXT also reports bad-CRC frames */

#define PROTO_VER_MAJOR   2u
#define PROTO_VER_MINOR   1u
#define PROTO_MAX_PAYLOAD 64u
#define PROTO_MAX_FILTERS 4u
#define PROTO_EVT_MAX     72u   /* largest frame the device sends (STATUS = 62 bytes), rounded up */

enum { PEND_NONE = 0, PEND_SEND, PEND_BREAK, PEND_REQ };

typedef struct {
    /* parser */
    uint8_t  inFrame, len, count, cmd, haveCmd;
    uint8_t  buf[PROTO_MAX_PAYLOAD];
    /* behaviour */
    uint8_t  rx_mode;
    bool     echo_own, pass_bad_crc;
    uint8_t  pend;
    /* active request */
    bool     req_active, req_sent;
    uint8_t  req[J1850_MAX_FRAME];
    uint8_t  req_len, req_max, req_count;
    uint16_t req_tmo;
    uint32_t req_deadline;
    J1850_TxResult req_txr;
    /* stream filters */
    uint8_t  nflt;
    uint8_t  flt[PROTO_MAX_FILTERS][6];
    /* events that could not be queued (transport full) */
    uint32_t evt_dropped;
} ProtocolParser;

void Protocol_init(ProtocolParser *p);
/** Parse host commands (call from the main loop). Stops reading while the transmit
 *  side has no room for a reply, so a slow host pushes back instead of losing replies. */
void Protocol_process(ProtocolParser *p, HostLink *port, J1850 *bus);
/** Forward J1850 events to the host (call from the main loop). Leaves frames queued in
 *  the J1850 core while the transport is full. */
void Protocol_task(ProtocolParser *p, HostLink *port, J1850 *bus);

#ifdef __cplusplus
}
#endif
#endif /* PROTOCOL_H */
