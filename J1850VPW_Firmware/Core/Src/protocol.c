/**
 * @file protocol.c
 * @brief Host protocol v2.1 for the J1850 VPW interface. See protocol.h.
 */
#include "protocol.h"
#include <string.h>

static uint32_t now_ms(J1850 *bus) { return bus->port.millis ? bus->port.millis(bus->port.ctx) : 0u; }

static ProtocolParser *g_p;           /* for the drop counter */

static void send_frame(HostLink *port, uint8_t cmd, const uint8_t *d, uint8_t n)
{
    uint8_t f[PROTO_EVT_MAX];
    if ((uint16_t)n + 4u > sizeof(f)) n = (uint8_t)(sizeof(f) - 4u);
    f[0] = S_STX; f[1] = (uint8_t)(1u + n); f[2] = cmd;
    if (n) memcpy(&f[3], d, n);
    f[3 + n] = S_ETX;
    /* one write: a frame is queued whole or not at all */
    if (!port->write(port->ctx, f, (uint16_t)(n + 4u)) && g_p) g_p->evt_dropped++;
}

static void send_ack(HostLink *port)  { send_frame(port, S_ACK, 0, 0); }
static void send_nack(HostLink *port) { send_frame(port, S_NACK, 0, 0); }

static void put32(uint8_t *d, uint32_t v)
{
    d[0] = (uint8_t)(v >> 24); d[1] = (uint8_t)(v >> 16); d[2] = (uint8_t)(v >> 8); d[3] = (uint8_t)v;
}

/* ------------------------------------------------------------------ */
/*  Request / response matching                                        */
/* ------------------------------------------------------------------ */
static bool is_response(const ProtocolParser *p, const J1850 *bus, const J1850_Frame *f)
{
    if (!p->req_active || !p->req_sent) return false;
    if (f->flags & J1850_F_OWN) return false;
    if (!(f->flags & J1850_F_CRC_OK) || f->len < 2u) return false;
    const uint8_t *q = p->req;
    bool three_byte = bus->cfg.consolidated && p->req_len >= 3u && !(q[0] & 0x10u);
    if (!three_byte) return true;                    /* 1-byte headers: next frames are replies */
    if (f->len < 4u) return false;
    if (f->data[1] == q[2]) return true;             /* physically addressed back to the requester */
    if (!(q[0] & 0x04u) && f->data[1] == (uint8_t)(q[1] + 1u)) return true;   /* functional: 6A -> 6B */
    return false;
}

static void req_done(ProtocolParser *p, HostLink *port, uint8_t status)
{
    uint8_t d[4 + J1850_MAX_IFR];
    d[0] = status;
    d[1] = p->req_count;
    d[2] = (uint8_t)p->req_txr.status;
    d[3] = p->req_txr.ifr_len;
    memcpy(&d[4], p->req_txr.ifr, p->req_txr.ifr_len);
    send_frame(port, EVT_REQ_DONE, d, (uint8_t)(4u + p->req_txr.ifr_len));
    p->req_active = false;
    p->req_sent = false;
}

static bool pass_filters(const ProtocolParser *p, const J1850_Frame *f)
{
    if (p->nflt == 0u) return true;
    for (uint8_t i = 0; i < p->nflt; i++) {
        const uint8_t *x = p->flt[i];
        bool ok = true;
        for (uint8_t k = 0; k < 3u; k++) {
            uint8_t b = (k < f->len) ? f->data[k] : 0u;
            if ((b & x[3 + k]) != x[k]) { ok = false; break; }
        }
        if (ok) return true;
    }
    return false;
}

/* ------------------------------------------------------------------ */
/*  Command handlers                                                   */
/* ------------------------------------------------------------------ */
static void cmd_set_config(ProtocolParser *p, HostLink *port, J1850 *bus, const uint8_t *d, uint8_t n)
{
    if (n < 2u || J1850_txBusy(bus)) { send_nack(port); return; }
    J1850_Config c = bus->cfg;
    uint8_t v = d[1];
    switch (d[0]) {
    case PCFG_SPEED:        c.speed = v ? J1850_SPEED_4X : J1850_SPEED_1X; break;
    case PCFG_NB_MODE:      c.nb_mode = v ? J1850_NB_GM : J1850_NB_SAE; break;
    case PCFG_NODE_ADDR:    c.node_addr = v; break;
    case PCFG_IFR_MODE:     if (v > 3u) { send_nack(port); return; } c.ifr_mode = (J1850_IfrMode)v; break;
    case PCFG_FUNC_ADDR:    c.func_addr = v; break;
    case PCFG_MAX_RETRIES:  c.max_retries = v; break;
    case PCFG_ARB_TIMEOUT:  if (n < 3u) { send_nack(port); return; } c.arb_timeout_ms = (uint16_t)((v << 8) | d[2]); break;
    case PCFG_MAX_TX_LEN:   if (v < 2u || v > J1850_MAX_FRAME) { send_nack(port); return; } c.max_tx_len = v; break;
    case PCFG_CONSOLIDATED: c.consolidated = (v != 0u); break;
    case PCFG_ECHO_OWN:     p->echo_own = (v != 0u); send_ack(port); return;
    case PCFG_PASS_BAD_CRC: p->pass_bad_crc = (v != 0u); send_ack(port); return;
    default: send_nack(port); return;
    }
    J1850_setConfig(bus, &c);
    send_ack(port);
}

static void cmd_status(HostLink *port, J1850 *bus)
{
    const J1850_Stats *s = &bus->stats;
    uint32_t v[14] = { s->rx_frames, s->rx_crc_err, s->rx_symbol_err, s->rx_framing_err, s->rx_overflow,
                       s->rx_noise, s->rx_breaks, s->rx_ifr, s->rx_queue_drop,
                       s->tx_frames, s->tx_arb_lost, s->tx_bus_err, s->tx_ifr_sent,
                       ((uint32_t)bus->cfg.speed << 24) | ((uint32_t)bus->cfg.nb_mode << 16) |
                       ((uint32_t)bus->cfg.ifr_mode << 8) | bus->cfg.node_addr };
    uint8_t d[2 + 14 * 4];
    d[0] = PROTO_VER_MAJOR; d[1] = PROTO_VER_MINOR;
    for (uint8_t i = 0; i < 14u; i++) put32(&d[2 + 4 * i], v[i]);
    send_frame(port, EVT_STATUS, d, sizeof(d));
}

static void dispatch(ProtocolParser *p, HostLink *port, J1850 *bus)
{
    const uint8_t *d = p->buf;
    uint8_t n = p->count;

    switch (p->cmd) {
    case CMD_RX_MODE:
        if (n < 1u || d[0] > 2u) { send_nack(port); break; }
        p->rx_mode = d[0];
        send_ack(port);
        break;

    case CMD_SEND:
        if (n == 0u || p->pend != PEND_NONE || J1850_send(bus, d, n) != J1850_TX_OK) { send_nack(port); break; }
        p->pend = PEND_SEND;                 /* ACK/NACK sent when the frame is on the bus */
        break;

    case CMD_BREAK:
        if (p->pend != PEND_NONE || J1850_sendBreak(bus) != J1850_TX_OK) { send_nack(port); break; }
        p->pend = PEND_BREAK;
        break;

    case CMD_REQUEST: {
        if (n < 4u || p->pend != PEND_NONE || p->req_active) { send_nack(port); break; }
        uint8_t fl = (uint8_t)(n - 3u);
        if (fl > J1850_MAX_FRAME - 1u || J1850_send(bus, &d[3], fl) != J1850_TX_OK) { send_nack(port); break; }
        p->req_tmo = (uint16_t)((d[0] << 8) | d[1]);
        p->req_max = d[2];
        memcpy(p->req, &d[3], fl);
        p->req_len = fl;
        p->req_count = 0;
        memset(&p->req_txr, 0, sizeof(p->req_txr));
        p->req_active = true;
        p->req_sent = false;
        p->pend = PEND_REQ;
        send_ack(port);
        break; }

    case CMD_SET_CONFIG:
        cmd_set_config(p, port, bus, d, n);
        break;

    case CMD_SET_IFR3: {
        if (n > J1850_MAX_IFR - 1u || J1850_txBusy(bus)) { send_nack(port); break; }
        J1850_Config c = bus->cfg;
        memcpy(c.ifr3_data, d, n);
        c.ifr3_len = n;
        J1850_setConfig(bus, &c);
        send_ack(port);
        break; }

    case CMD_GET_STATUS:
        cmd_status(port, bus);
        break;

    case CMD_SET_FILTER: {
        if (n < 1u || d[0] > PROTO_MAX_FILTERS || n != (uint8_t)(1u + 6u * d[0])) { send_nack(port); break; }
        p->nflt = d[0];
        for (uint8_t i = 0; i < p->nflt; i++) {
            memcpy(p->flt[i], &d[1 + 6 * i], 6u);
            for (uint8_t k = 0; k < 3u; k++) p->flt[i][k] &= p->flt[i][3 + k];
        }
        send_ack(port);
        break; }

    case CMD_CANCEL:
        send_ack(port);
        if (p->req_active) { p->req_count = 0; req_done(p, port, 3u); }
        break;

    case CMD_LINK_STATS: {
        uint32_t v[12];
        uint8_t k = port->stats ? port->stats(port->ctx, v, 11u) : 0u;
        v[k++] = p->evt_dropped;
        uint8_t d[1 + 12 * 4];
        d[0] = k;
        for (uint8_t i = 0; i < k; i++) put32(&d[1 + 4 * i], v[i]);
        send_frame(port, EVT_LINK_STATS, d, (uint8_t)(1u + 4u * k));
        break; }

    case CMD_IDENTIFY: {
        uint8_t id = DEVICE_ID;
        send_frame(port, S_ACK, &id, 1u);
        break; }

    default:
        send_nack(port);
        break;
    }
}

/* ------------------------------------------------------------------ */
/*  Public API                                                         */
/* ------------------------------------------------------------------ */
void Protocol_init(ProtocolParser *p)
{
    memset(p, 0, sizeof(*p));
}

void Protocol_process(ProtocolParser *p, HostLink *port, J1850 *bus)
{
    g_p = p;
    /* room for the largest reply before taking another byte (a byte can complete a command) */
    while (port->available(port->ctx) && port->space(port->ctx) >= PROTO_EVT_MAX) {
        uint8_t b = (uint8_t)port->read(port->ctx);

        if (!p->inFrame) {
            if (b == S_STX) { p->inFrame = 1; p->len = 0; p->count = 0; p->haveCmd = 0; }
            continue;
        }
        if (p->len == 0u) {
            if (b == 0u || b > PROTO_MAX_PAYLOAD + 1u) { send_nack(port); p->inFrame = 0; }
            else p->len = b;
            continue;
        }
        if (!p->haveCmd) { p->cmd = b; p->haveCmd = 1; continue; }
        if (p->count < (uint8_t)(p->len - 1u)) { p->buf[p->count++] = b; continue; }

        if (b == S_ETX) dispatch(p, port, bus);
        else send_nack(port);
        p->inFrame = 0;
    }
}

void Protocol_task(ProtocolParser *p, HostLink *port, J1850 *bus)
{
    g_p = p;
    /* a pass can emit a TX_RESULT/ACK plus REQ_DONE plus frames: leave everything queued
     * in the J1850 core until the transport has room again */
    if (port->space(port->ctx) < 2u * PROTO_EVT_MAX) return;

    /* ---- transmit completion ---- */
    J1850_TxResult r;
    if (J1850_txPoll(bus, &r)) {
        bool ok = (r.status == J1850_TX_OK || r.status == J1850_TX_OK_NO_IFR);
        if (p->rx_mode == 2u) {
            uint8_t d[5 + J1850_MAX_IFR];
            d[0] = (uint8_t)r.status; d[1] = (uint8_t)(r.arb_lost >> 8); d[2] = (uint8_t)r.arb_lost;
            d[3] = r.retries; d[4] = r.ifr_len; memcpy(&d[5], r.ifr, r.ifr_len);
            send_frame(port, EVT_TX_RESULT, d, (uint8_t)(5u + r.ifr_len));
        }
        if (p->pend == PEND_SEND || p->pend == PEND_BREAK) {
            if (ok) send_ack(port); else send_nack(port);
        } else if (p->pend == PEND_REQ && p->req_active) {
            p->req_txr = r;
            if (ok) { p->req_sent = true; p->req_deadline = now_ms(bus) + p->req_tmo; }
            else    { req_done(p, port, 2u); }
        }
        p->pend = PEND_NONE;
    }

    /* ---- received frames ---- */
    J1850_Frame f;
    while (port->space(port->ctx) >= 2u * PROTO_EVT_MAX && J1850_receive(bus, &f)) {
        if (is_response(p, bus, &f)) {
            send_frame(port, EVT_RESPONSE, f.data, f.len);
            p->req_count++;
            if (p->req_max && p->req_count >= p->req_max) req_done(p, port, 0u);
            continue;
        }
        if ((f.flags & J1850_F_OWN) && !p->echo_own) continue;
        if (!pass_filters(p, &f)) continue;
        if (p->rx_mode == 1u) {
            if (f.flags & J1850_F_CRC_OK) send_frame(port, EVT_RX, f.data, f.len);
        } else if (p->rx_mode == 2u) {
            if (!(f.flags & J1850_F_CRC_OK) && !p->pass_bad_crc) continue;
            uint8_t d[7 + J1850_MAX_FRAME + 1 + J1850_MAX_IFR];
            uint8_t k = 0;
            d[k++] = f.flags;
            put32(&d[k], f.time_ms); k += 4;
            d[k++] = f.len; memcpy(&d[k], f.data, f.len); k += f.len;
            d[k++] = f.ifr_len; memcpy(&d[k], f.ifr, f.ifr_len); k += f.ifr_len;
            send_frame(port, EVT_RX_EXT, d, k);
        }
    }

    /* ---- request timeout ---- */
    if (p->req_active && p->req_sent && (int32_t)(now_ms(bus) - p->req_deadline) >= 0)
        req_done(p, port, p->req_count ? 0u : 1u);
}
