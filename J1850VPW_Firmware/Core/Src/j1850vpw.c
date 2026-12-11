/**
 * @file    j1850vpw.c
 * @brief   SAE J1850 VPW data-link layer (interrupt driven). See j1850vpw.h.
 *
 * Symbol encoding (VPW): after SOF (active) symbols alternate passive/active.
 *   passive short = 0, passive long = 1, active long = 0, active short = 1
 *   -> '0' is dominant on both levels, so lower header values win arbitration.
 *
 * Receive thresholds (SAE J1850, 1X, us):     Transmit nominal (us):
 *   noise   <  34                               short 64, long 128
 *   short   34 .. 96                            SOF/EOD 200, EOF 280
 *   long    96 .. 163                           BRK 300 (always 1X), IFS 300
 *   SOF/EOD 163 .. 239
 *   EOF  >= 239 (passive), BRK >= 239 (active), IFS >= 280
 *
 * Based on the frame/CRC handling of redheadedrod / garnerm91's driver, rebuilt as
 * an edge-timestamp state machine so arbitration, IFR and break can be supported.
 */
#include "j1850vpw.h"
#include <string.h>

/* receiver states */
enum { RS_IDLE, RS_EOFW, RS_SOF, RS_DATA, RS_EOD, RS_NB, RS_IFR, RS_IFREND, RS_SKIP, RS_BREAK };
/* receiver deadline stages */
enum { STG_EOD, STG_EOF, STG_IFS, STG_BRK };
/* transmitter states */
enum { TS_IDLE, TS_PEND, TS_RUN, TS_TAIL, TS_LOST, TS_IFR_WAIT };
/* transmitter sub-states while running */
enum { SUB_WRISE, SUB_ACT, SUB_VREL, SUB_PAS };
/* first-symbol codes */
enum { FIRST_SOF, FIRST_NB_SHORT, FIRST_NB_LONG, FIRST_BRK };

#define DIFF(a, b)   ((int16_t)((uint16_t)(a) - (uint16_t)(b)))

static void rearm(J1850 *b);
static void tx_kick(J1850 *b);
static void tx_frame_end(J1850 *b, bool valid, const J1850_Frame *f);
static void tx_on_break(J1850 *b);
static void tx_ifr_byte_boundary(J1850 *b, uint16_t t);
static void tx_maybe_ifr(J1850 *b);

/* ================================================================== */
/*  Utilities                                                         */
/* ================================================================== */
uint8_t J1850_crc(const uint8_t *p, uint8_t n)
{
    uint8_t crc = 0xFFu;
    while (n--) {
        crc ^= *p++;
        for (uint8_t i = 0; i < 8u; i++)
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x1Du) : (uint8_t)(crc << 1);
    }
    return (uint8_t)~crc;
}

bool J1850_headerIfrRequired(const J1850 *b, const uint8_t *d, uint8_t len)
{
    /* Consolidated header byte 0: P2 P1 P0 H K Y Z1 Z0. K = 0 -> IFR required. */
    return b->cfg.consolidated && len > 0u && (d[0] & 0x08u) == 0u;
}

static void compute_timing(J1850 *b)
{
    const uint16_t u = J1850_TICKS_PER_US;
    J1850_Timing *t = &b->tm;
    if (b->cfg.speed == J1850_SPEED_4X) {
        t->short_min = 9u * u;  t->long_min = 24u * u; t->sof_min = 41u * u;
        t->brk_min = 60u * u;   t->ifs_min = 70u * u;
        t->t_short = 16u * u;   t->t_long = 32u * u;   t->t_sof = 50u * u;
        t->t_eod = 50u * u;     t->t_ifs = 75u * u;
        t->arb_tol = 6u * u;    t->echo_tmo = 12u * u; t->rel_tmo = 8u * u;
    } else {
        t->short_min = 34u * u; t->long_min = 96u * u; t->sof_min = 163u * u;
        t->brk_min = 239u * u;  t->ifs_min = 280u * u;
        t->t_short = 64u * u;   t->t_long = 128u * u;  t->t_sof = 200u * u;
        t->t_eod = 200u * u;    t->t_ifs = 300u * u;
        t->arb_tol = 24u * u;   t->echo_tmo = 40u * u; t->rel_tmo = 30u * u;
    }
    t->t_brk = 300u * u;        /* break is always sent at 1X so every node sees it */
}

void J1850_defaultConfig(J1850_Config *c)
{
    memset(c, 0, sizeof(*c));
    c->speed = J1850_SPEED_1X;
    c->nb_mode = J1850_NB_SAE;
    c->ifr_mode = J1850_IFR_OFF;
    c->node_addr = 0xF1u;            /* off-board tester address */
    c->max_retries = 8u;
    c->arb_timeout_ms = 1000u;
    c->max_tx_len = J1850_MAX_TX_SPEC;
    c->consolidated = true;
}

static void set_rx_dl(J1850 *b, uint16_t at, uint8_t stage) { b->rx_dl = at; b->rx_dl_on = true; b->rx_stage = stage; }
static void set_tx_dl(J1850 *b, uint16_t at) { b->tx_dl = at; b->tx_dl_on = true; }

static void rearm(J1850 *b)
{
    uint16_t now = b->port.now(b->port.ctx);
    bool have = false; uint16_t at = 0; int16_t best = 0;
    if (b->rx_dl_on) { at = b->rx_dl; best = DIFF(b->rx_dl, now); have = true; }
    if (b->tx_dl_on) {
        int16_t d = DIFF(b->tx_dl, now);
        if (!have || d < best) { at = b->tx_dl; best = d; have = true; }
    }
    if (have) b->port.set_alarm(b->port.ctx, at);
    else      b->port.cancel_alarm(b->port.ctx);
}

/* ================================================================== */
/*  Receiver                                                          */
/* ================================================================== */
static void rx_reset_frame(J1850 *b)
{
    b->len = 0; b->nbits = 0; b->cur = 0;
    b->ifr_len = 0; b->ifr_present = false; b->ifr_crc = false;
}

static void rx_error(J1850 *b, uint32_t *counter)
{
    if (counter) (*counter)++;
    b->rx_state = RS_SKIP;
    if (!b->level) set_rx_dl(b, (uint16_t)(b->t_last + b->tm.brk_min), STG_EOF);
}

static void push_bit(J1850 *b, uint8_t bit, uint16_t t)
{
    b->cur = (uint8_t)((b->cur << 1) | bit);
    if (++b->nbits < 8u) return;
    b->nbits = 0;
    if (b->rx_state == RS_DATA) {
        if (b->len >= J1850_MAX_FRAME) { rx_error(b, &b->stats.rx_overflow); return; }
        b->buf[b->len++] = b->cur;
    } else {
        if (b->ifr_len >= J1850_MAX_IFR) { rx_error(b, &b->stats.rx_overflow); return; }
        b->ifr[b->ifr_len++] = b->cur;
        tx_ifr_byte_boundary(b, t);
    }
}

static void deliver(J1850 *b)
{
    J1850_Frame *f;
    uint8_t next = (uint8_t)((b->q_head + 1u) % J1850_RXQ_LEN);
    J1850_Frame tmp;
    bool room = (next != b->q_tail);
    f = room ? &b->q[b->q_head] : &tmp;

    memcpy(f->data, b->buf, b->len);
    f->len = b->len;
    f->flags = 0;
    if (b->len >= 2u && J1850_crc(b->buf, (uint8_t)(b->len - 1u)) == b->buf[b->len - 1u])
        f->flags |= J1850_F_CRC_OK;
    else
        b->stats.rx_crc_err++;
    f->ifr_len = 0;
    if (b->ifr_present) {
        f->flags |= J1850_F_IFR;
        memcpy(f->ifr, b->ifr, b->ifr_len);
        f->ifr_len = b->ifr_len;
        b->stats.rx_ifr++;
        if (b->ifr_crc) {
            f->flags |= J1850_F_IFR_CRC;
            if (b->ifr_len >= 2u && J1850_crc(b->ifr, (uint8_t)(b->ifr_len - 1u)) == b->ifr[b->ifr_len - 1u])
                f->flags |= J1850_F_IFR_CRC_OK;
        }
    }
    if (b->tx_state == TS_TAIL && !b->job_is_ifr && !b->job_is_break) f->flags |= J1850_F_OWN;
    if (b->cfg.speed == J1850_SPEED_4X) f->flags |= J1850_F_4X;
    f->time_ms = b->port.millis ? b->port.millis(b->port.ctx) : 0u;
    b->stats.rx_frames++;

    if (room) b->q_head = next; else b->stats.rx_queue_drop++;
    tx_frame_end(b, true, f);
}

/* passive symbol ended (rising edge) after d ticks */
static void rx_passive_end(J1850 *b, uint16_t d, uint16_t t)
{
    const J1850_Timing *m = &b->tm;
    switch (b->rx_state) {
    case RS_IDLE:
    case RS_EOFW:
        rx_reset_frame(b);
        b->rx_state = RS_SOF;
        break;
    case RS_SKIP:
        if (d >= m->brk_min) { rx_reset_frame(b); b->rx_state = RS_SOF; }
        break;
    case RS_DATA:
    case RS_IFR:
        if (d < m->short_min)      { rx_error(b, &b->stats.rx_symbol_err); }
        else if (d < m->long_min)  { push_bit(b, 0u, t); }
        else if (d < m->sof_min)   { push_bit(b, 1u, t); }
        else if (b->rx_state == RS_DATA && b->nbits == 0u && b->len > 0u) {
            /* EOD seen late (alarm latency) followed by NB */
            b->rx_state = RS_NB;
        } else {
            rx_error(b, &b->stats.rx_framing_err);
        }
        break;
    case RS_EOD:
        b->rx_state = RS_NB;          /* active after EOD = normalization bit -> IFR */
        break;
    default:                          /* RS_IFREND etc: activity where none allowed */
        rx_error(b, &b->stats.rx_framing_err);
        break;
    }
}

/* active symbol ended (falling edge) after d ticks */
static void rx_active_end(J1850 *b, uint16_t d, uint16_t t)
{
    const J1850_Timing *m = &b->tm;
    switch (b->rx_state) {
    case RS_SOF:
        if (d >= m->sof_min) { b->rx_state = RS_DATA; }
        else {
            /* not a SOF: noise spike or garbage. Do not block the bus. */
            if (d < m->short_min) b->stats.rx_noise++; else b->stats.rx_symbol_err++;
            b->rx_state = RS_SKIP;
        }
        break;
    case RS_DATA:
    case RS_IFR:
        if (d < m->short_min)      { rx_error(b, &b->stats.rx_symbol_err); }
        else if (d < m->long_min)  { push_bit(b, 1u, t); }
        else if (d < m->sof_min)   { push_bit(b, 0u, t); }
        else                       { rx_error(b, &b->stats.rx_symbol_err); }
        break;
    case RS_NB: {
        bool is_short = (d >= m->short_min && d < m->long_min);
        bool is_long  = (d >= m->long_min && d < m->sof_min);
        if (!is_short && !is_long) { rx_error(b, &b->stats.rx_symbol_err); break; }
        /* SAE: short NB = IFR without CRC. GM: long NB = IFR without CRC. */
        b->ifr_crc = (b->cfg.nb_mode == J1850_NB_SAE) ? is_long : is_short;
        b->ifr_present = true; b->ifr_len = 0; b->nbits = 0; b->cur = 0;
        b->rx_state = RS_IFR;
        break; }
    case RS_BREAK:
        b->rx_state = RS_SKIP;
        break;
    default:
        break;
    }
    /* schedule passive-side timeouts */
    if (b->rx_state == RS_DATA || b->rx_state == RS_IFR)
        set_rx_dl(b, (uint16_t)(t + m->sof_min), STG_EOD);           /* EOD min = 163 */
    else
        set_rx_dl(b, (uint16_t)(t + m->brk_min), STG_EOF);           /* EOF min = 239 */
}

static void rx_alarm(J1850 *b)
{
    const J1850_Timing *m = &b->tm;
    switch (b->rx_stage) {
    case STG_EOD:
        if (b->rx_state == RS_DATA) {
            if (b->nbits != 0u || b->len == 0u) { rx_error(b, &b->stats.rx_framing_err); return; }
            b->rx_state = RS_EOD;
            set_rx_dl(b, (uint16_t)(b->t_last + m->brk_min), STG_EOF);
            tx_maybe_ifr(b);
        } else if (b->rx_state == RS_IFR) {
            if (b->nbits != 0u || b->ifr_len == 0u) { rx_error(b, &b->stats.rx_framing_err); return; }
            b->rx_state = RS_IFREND;
            set_rx_dl(b, (uint16_t)(b->t_last + m->brk_min), STG_EOF);
        }
        break;
    case STG_EOF:
        if (b->rx_state == RS_EOD || b->rx_state == RS_IFREND) {
            b->rx_state = RS_EOFW;
            set_rx_dl(b, (uint16_t)(b->t_last + m->ifs_min), STG_IFS);
            deliver(b);
        } else if (b->rx_state == RS_SKIP || b->rx_state == RS_BREAK) {
            b->rx_state = RS_EOFW;
            set_rx_dl(b, (uint16_t)(b->t_last + m->ifs_min), STG_IFS);
            tx_frame_end(b, false, 0);
        }
        tx_kick(b);
        break;
    case STG_IFS:
        if (!b->level && b->rx_state == RS_EOFW) { b->rx_state = RS_IDLE; tx_kick(b); }
        break;
    case STG_BRK:
        if (b->level) {
            if (b->rx_state != RS_BREAK) { b->stats.rx_breaks++; tx_on_break(b); }
            b->rx_state = RS_BREAK;
        }
        break;
    }
}

/* ================================================================== */
/*  Transmitter                                                       */
/* ================================================================== */
static uint16_t sym_dur(const J1850 *b, uint16_t k)
{
    const J1850_Timing *m = &b->tm;
    if (k == 0u) {
        switch (b->job.first) {
        case FIRST_NB_SHORT: return m->t_short;
        case FIRST_NB_LONG:  return m->t_long;
        case FIRST_BRK:      return m->t_brk;
        default:             return m->t_sof;
        }
    }
    uint16_t j = (uint16_t)(k - 1u);
    uint8_t bit = (uint8_t)((b->job.buf[j >> 3] >> (7u - (j & 7u))) & 1u);
    if (k & 1u) return bit ? m->t_long : m->t_short;    /* passive symbol */
    return bit ? m->t_short : m->t_long;                 /* active symbol  */
}

static void drive(J1850 *b, bool on) { b->drv = on; b->port.drive(b->port.ctx, on); }

static void job_main(J1850 *b)
{
    b->job.buf = b->tx_buf; b->job.len = b->tx_len;
    b->job.first = FIRST_SOF;
    b->job.nsym = (uint16_t)(1u + 8u * b->tx_len);
    b->job_is_ifr = false;
}

static void job_break(J1850 *b)
{
    b->job.buf = b->tx_buf; b->job.len = 0; b->job.first = FIRST_BRK; b->job.nsym = 1u;
    b->job_is_ifr = false;
}

static void tx_finish(J1850 *b, J1850_TxStatus st)
{
    b->tx_result.status = st;
    b->tx_result.retries = b->tries;
    b->tx_state = TS_IDLE;
    b->job_is_break = false;
    b->tx_dl_on = false;
    b->tx_done = true;
}

/* err_reason: 0 = arbitration, 1 = bus/bit error, 2 = break */
static J1850_TxStatus last_err_status(uint8_t e)
{
    return (e == 1u) ? J1850_TX_ERR_BUS : (e == 2u) ? J1850_TX_ERR_BREAK : J1850_TX_ERR_ARB;
}

static void tx_retry(J1850 *b, uint8_t reason)
{
    drive(b, false);
    b->tx_dl_on = false;
    if (b->job_is_break) { tx_finish(b, J1850_TX_OK); return; }
    if (reason == 0u) {
        /* lost arbitration is normal bus behaviour: retry until the time limit */
        b->tx_result.arb_lost++;
        uint32_t el = b->port.millis ? b->port.millis(b->port.ctx) - b->t_queued_ms : 0u;
        if (el > b->cfg.arb_timeout_ms) { tx_finish(b, J1850_TX_ERR_ARB); return; }
    } else if (++b->tries > b->cfg.max_retries) { tx_finish(b, last_err_status(reason)); return; }
    job_main(b);
    b->tx_state = TS_PEND;
}

/* restore main transmitter after we sent (or tried to send) an IFR */
static void tx_restore(J1850 *b)
{
    b->job_is_ifr = false;
    b->tx_dl_on = false;
    if (b->drv) drive(b, false);
    b->tx_state = b->saved_tx_state;
    if (b->tx_state == TS_PEND || b->tx_state == TS_LOST) {
        if (b->job_is_break) job_break(b); else job_main(b);
    }
}

static void tx_lost(J1850 *b)
{
    drive(b, false);
    b->tx_dl_on = false;
    b->tx_state = TS_LOST;
    b->stats.tx_arb_lost++;
    b->err_reason = 0u;
}

static void tx_bus_error(J1850 *b)
{
    drive(b, false);
    b->tx_dl_on = false;
    b->stats.tx_bus_err++;
    if (b->job_is_ifr) { tx_restore(b); return; }
    b->err_reason = 1u;
    if (!b->level && (b->rx_state == RS_IDLE || b->rx_state == RS_EOFW || b->rx_state == RS_SOF)) {
        tx_retry(b, 1u);             /* nothing on the bus (open driver): retry / give up now */
        tx_kick(b);
    } else {
        b->tx_state = TS_LOST;       /* a frame is in progress: retry after it ends */
    }
}

/* bus is passive and we start symbol 0 ourselves */
static void tx_begin(J1850 *b, uint16_t now)
{
    b->tx_state = TS_RUN;
    b->k = 0;
    drive(b, true);
    b->t_ref = now;
    b->tx_sub = SUB_WRISE;
    set_tx_dl(b, (uint16_t)(now + b->tm.echo_tmo));
}

/* Symbols are timed from the instant the bus was DRIVEN (t_ref), not from the echo,
 * so transceiver delay is not added to every symbol. Edges from other nodes are
 * converted to their drive time using our measured echo delay. */
static void tx_active_from(J1850 *b, uint16_t t_ref)
{
    b->t_ref = t_ref;
    b->t_plan = (uint16_t)(t_ref + sym_dur(b, b->k));
    b->tx_sub = SUB_ACT;
    set_tx_dl(b, b->t_plan);
}

static void learn(uint16_t *est, uint16_t meas)
{
    if (meas > 200u * J1850_TICKS_PER_US) return;
    *est = (*est == 0u) ? meas : (uint16_t)((*est * 3u + meas + 2u) / 4u);
}

/* Inter-frame separation satisfied? (bus passive >= 300 us since last edge) */
static bool ifs_done(const J1850 *b, uint16_t now)
{
    if (b->level || (b->rx_state != RS_IDLE && b->rx_state != RS_EOFW)) return false;
    int16_t el = DIFF(now, b->t_last);
    /* RS_IDLE after a very long idle: the 16-bit difference may have wrapped */
    if (b->rx_state == RS_IDLE && (el < 0 || el >= (int16_t)b->tm.t_ifs)) return true;
    return el >= (int16_t)b->tm.t_ifs;
}

static void tx_kick(J1850 *b)
{
    if (b->tx_state != TS_PEND || b->level) return;
    if (b->rx_state != RS_IDLE && b->rx_state != RS_EOFW) return;
    uint16_t now = b->port.now(b->port.ctx);
    if (ifs_done(b, now)) set_tx_dl(b, now);
    else set_tx_dl(b, (uint16_t)(b->t_last + b->tm.t_ifs));
}

static void tx_on_edge(J1850 *b, bool lvl, uint16_t t, uint8_t rx_before)
{
    switch (b->tx_state) {
    case TS_PEND:
        /* Another node started SOF after EOF: join and arbitrate (J1850 sync rule). */
        if (lvl && (rx_before == RS_EOFW || rx_before == RS_IDLE)) {
            b->tx_state = TS_RUN; b->k = 0;
            drive(b, true);
            tx_active_from(b, (uint16_t)(t - b->d_rise));
        }
        break;
    case TS_IFR_WAIT:
        if (lvl && rx_before == RS_EOD) {       /* another responder's NB: join */
            b->tx_state = TS_RUN; b->k = 0;
            drive(b, true);
            tx_active_from(b, (uint16_t)(t - b->d_rise));
        }
        break;
    case TS_RUN:
        if (lvl) {
            if (b->tx_sub == SUB_WRISE) {                       /* our own echo */
                learn(&b->d_rise, (uint16_t)(t - b->t_ref));
                tx_active_from(b, b->t_ref);
            } else if (b->tx_sub == SUB_PAS) {
                uint16_t their = (uint16_t)(t - b->d_rise);
                if (DIFF(their, b->t_plan) < -(int16_t)b->tm.arb_tol) {
                    tx_lost(b);                                 /* dominant passive-short beat our 1 */
                } else {                                        /* same symbol, slightly early: resync */
                    b->k++;
                    drive(b, true);
                    tx_active_from(b, their);
                }
            }
        } else {
            if (b->tx_sub == SUB_VREL) {                        /* echo of our release */
                uint16_t meas = (uint16_t)(t - b->t_ref);
                uint16_t est = b->d_fall ? b->d_fall : b->d_rise;
                if (est != 0u && meas > est + 2u * J1850_TICKS_PER_US)
                    b->t_ref = (uint16_t)(t - est);             /* bus released later: follow the bus */
                else
                    learn(&b->d_fall, meas);
                if (b->k + 1u >= b->job.nsym) {
                    b->tx_state = TS_TAIL;
                    b->tx_dl_on = false;
                } else {
                    b->k++;
                    b->t_plan = (uint16_t)(b->t_ref + sym_dur(b, b->k));
                    b->tx_sub = SUB_PAS;
                    set_tx_dl(b, b->t_plan);
                }
            } else if (b->tx_sub == SUB_ACT || b->tx_sub == SUB_WRISE) {
                tx_bus_error(b);                                /* bus dropped while we drive */
            }
        }
        break;
    default:
        break;
    }
}

static void tx_alarm(J1850 *b, uint16_t now)
{
    switch (b->tx_state) {
    case TS_PEND:
        if (ifs_done(b, now))
            tx_begin(b, now);
        else
            tx_kick(b);
        break;
    case TS_IFR_WAIT:
        if (!b->level && b->rx_state == RS_EOD) tx_begin(b, now);
        break;
    case TS_RUN:
        switch (b->tx_sub) {
        case SUB_ACT:                                   /* end of our active symbol */
            drive(b, false);
            b->t_ref = b->t_plan;                       /* ideal schedule: latency does not accumulate */
            b->tx_sub = SUB_VREL;
            set_tx_dl(b, (uint16_t)(now + b->tm.rel_tmo));
            break;
        case SUB_PAS:                                   /* end of our passive symbol */
            b->k++;
            drive(b, true);
            b->t_ref = b->t_plan;
            b->tx_sub = SUB_WRISE;
            set_tx_dl(b, (uint16_t)(now + b->tm.echo_tmo));
            break;
        case SUB_VREL:                                  /* bus held active by another node */
            if (b->job_is_break) { tx_bus_error(b); break; }
            tx_lost(b);
            break;
        case SUB_WRISE:                                 /* no echo: open driver / shorted bus */
            tx_bus_error(b);
            break;
        }
        break;
    default:
        break;
    }
}

static void tx_ifr_byte_boundary(J1850 *b, uint16_t t)
{
    /* Type 2 IFR: a responder that lost arbitration retries in the next byte slot. */
    if (b->tx_state == TS_LOST && b->job_is_ifr && b->ifr_type2) {
        b->tx_state = TS_RUN;
        b->k = 1u;                                      /* first (passive) bit of our byte */
        drive(b, false);
        b->t_ref = (uint16_t)(t - b->d_fall);
        b->t_plan = (uint16_t)(b->t_ref + sym_dur(b, 1u));
        b->tx_sub = SUB_PAS;
        set_tx_dl(b, b->t_plan);
    }
}

static void tx_maybe_ifr(J1850 *b)
{
    const J1850_Config *c = &b->cfg;
    if (c->ifr_mode == J1850_IFR_OFF || !c->consolidated) return;
    if (b->tx_state == TS_RUN || b->tx_state == TS_TAIL || b->tx_state == TS_IFR_WAIT) return;
    if (b->len < 4u) return;                                    /* 3-byte header + CRC */
    uint8_t h = b->buf[0];
    if (h & 0x10u) return;                                      /* H=1: 1-byte header */
    if (h & 0x08u) return;                                      /* K=1: no IFR wanted */
    if (h & 0x04u) { if (b->buf[1] != c->node_addr) return; }  /* Y=1 physical  */
    else if (c->func_addr == 0u || b->buf[1] != c->func_addr) return; /* Y=0 functional */
    if (J1850_crc(b->buf, (uint8_t)(b->len - 1u)) != b->buf[b->len - 1u]) return;

    bool with_crc = (c->ifr_mode == J1850_IFR_TYPE3);
    if (with_crc) {
        memcpy(b->ifr_buf, c->ifr3_data, c->ifr3_len);
        b->ifr_buf[c->ifr3_len] = J1850_crc(c->ifr3_data, c->ifr3_len);
        b->ifr_tx_len = (uint8_t)(c->ifr3_len + 1u);
    } else {
        b->ifr_buf[0] = c->node_addr;
        b->ifr_tx_len = 1u;
    }
    b->saved_tx_state = b->tx_state;
    b->job_is_ifr = true;
    b->ifr_type2 = (c->ifr_mode == J1850_IFR_TYPE2);
    b->job.buf = b->ifr_buf; b->job.len = b->ifr_tx_len;
    b->job.nsym = (uint16_t)(1u + 8u * b->ifr_tx_len);
    /* NB: SAE short = no CRC; GM long = no CRC */
    bool nb_long = (c->nb_mode == J1850_NB_SAE) ? with_crc : !with_crc;
    b->job.first = nb_long ? FIRST_NB_LONG : FIRST_NB_SHORT;
    b->tx_state = TS_IFR_WAIT;
    set_tx_dl(b, (uint16_t)(b->t_last + b->tm.t_eod));
}

static void tx_on_break(J1850 *b)
{
    if (b->job_is_break && (b->tx_state == TS_RUN || b->tx_state == TS_TAIL)) return;
    if (b->job_is_ifr) { tx_restore(b); }
    if (b->tx_state == TS_RUN || b->tx_state == TS_TAIL || b->tx_state == TS_LOST) {
        drive(b, false);
        b->tx_dl_on = false;
        b->tx_state = TS_LOST;
        b->err_reason = 2u;          /* frame destroyed by break (not an arbitration loss) */
    }
}

static void tx_frame_end(J1850 *b, bool valid, const J1850_Frame *f)
{
    if (b->job_is_ifr) {
        if (b->tx_state == TS_TAIL && valid) b->stats.tx_ifr_sent++;
        tx_restore(b);
    }
    switch (b->tx_state) {
    case TS_TAIL:
        if (b->job_is_break) { tx_finish(b, J1850_TX_OK); break; }
        if (valid && f && f->len == b->tx_len && memcmp(f->data, b->tx_buf, b->tx_len) == 0) {
            b->stats.tx_frames++;
            memcpy(b->tx_result.ifr, f->ifr, f->ifr_len);
            b->tx_result.ifr_len = f->ifr_len;
            bool need = J1850_headerIfrRequired(b, b->tx_buf, b->tx_len);
            tx_finish(b, (need && f->ifr_len == 0u) ? J1850_TX_OK_NO_IFR : J1850_TX_OK);
        } else {
            b->stats.tx_bus_err++;
            b->err_reason = 1u;
            tx_retry(b, 1u);
        }
        break;
    case TS_LOST:
        tx_retry(b, b->err_reason);
        break;
    default:
        break;
    }
}

/* ================================================================== */
/*  Interrupt entry points                                            */
/* ================================================================== */
void J1850_onEdge(J1850 *b, bool lvl, uint16_t t)
{
    if ((uint8_t)lvl == b->level) { b->stats.rx_noise++; return; }  /* glitch: both edges inside IRQ latency */
    uint16_t d = (uint16_t)(t - b->t_last);
    uint8_t before = b->rx_state;
    b->level = (uint8_t)lvl;
    b->t_last = t;
    b->rx_dl_on = false;

    tx_on_edge(b, lvl, t, before);
    if (lvl) {
        rx_passive_end(b, d, t);
        set_rx_dl(b, (uint16_t)(t + b->tm.brk_min), STG_BRK);   /* active too long = break */
    } else {
        rx_active_end(b, d, t);
    }
    rearm(b);
}

void J1850_onAlarm(J1850 *b)
{
    uint16_t now = b->port.now(b->port.ctx);
    for (uint8_t guard = 0; guard < 4u; guard++) {
        bool any = false;
        if (b->rx_dl_on && DIFF(now, b->rx_dl) >= 0) { b->rx_dl_on = false; rx_alarm(b); any = true; }
        if (b->tx_dl_on && DIFF(now, b->tx_dl) >= 0) { b->tx_dl_on = false; tx_alarm(b, now); any = true; }
        if (!any) break;
    }
    rearm(b);
}

/* ================================================================== */
/*  Main-loop API                                                     */
/* ================================================================== */
void J1850_init(J1850 *b, const J1850_Port *port)
{
    memset(b, 0, sizeof(*b));
    b->port = *port;
    J1850_defaultConfig(&b->cfg);
    compute_timing(b);
    drive(b, false);
    b->level = b->port.read(b->port.ctx) ? 1u : 0u;
    b->t_last = b->port.now(b->port.ctx);
    if (b->level) { b->rx_state = RS_SKIP; set_rx_dl(b, (uint16_t)(b->t_last + b->tm.brk_min), STG_BRK); }
    else          { b->rx_state = RS_EOFW; set_rx_dl(b, (uint16_t)(b->t_last + b->tm.ifs_min), STG_IFS); }
    rearm(b);
}

void J1850_setConfig(J1850 *b, const J1850_Config *cfg)
{
    uint32_t s = b->port.irq_lock(b->port.ctx);
    b->cfg = *cfg;
    if (b->cfg.max_tx_len == 0u || b->cfg.max_tx_len > J1850_MAX_FRAME) b->cfg.max_tx_len = J1850_MAX_FRAME;
    if (b->cfg.ifr3_len > J1850_MAX_IFR - 1u) b->cfg.ifr3_len = J1850_MAX_IFR - 1u;
    compute_timing(b);
    b->port.irq_unlock(b->port.ctx, s);
}

static J1850_TxStatus queue_job(J1850 *b, const uint8_t *d, uint8_t n, bool brk)
{
    uint32_t s = b->port.irq_lock(b->port.ctx);
    uint8_t main_state = b->job_is_ifr ? b->saved_tx_state : b->tx_state;
    if (main_state != TS_IDLE || b->tx_done) {        /* previous result must be read first */ b->port.irq_unlock(b->port.ctx, s); return J1850_TX_BUSY; }
    if (!brk) {
        memcpy(b->tx_buf, d, n);
        b->tx_buf[n] = J1850_crc(d, n);
        b->tx_len = (uint8_t)(n + 1u);
    }
    b->tries = 0;
    b->tx_done = false;
    b->job_is_break = brk;
    memset(&b->tx_result, 0, sizeof(b->tx_result));
    b->t_queued_ms = b->port.millis ? b->port.millis(b->port.ctx) : 0u;
    b->err_reason = 0u;
    if (b->job_is_ifr) {
        b->saved_tx_state = TS_PEND;                 /* resumes after our IFR */
    } else {
        if (brk) job_break(b); else job_main(b);
        b->tx_state = TS_PEND;
        tx_kick(b);
        rearm(b);
    }
    b->port.irq_unlock(b->port.ctx, s);
    return J1850_TX_OK;
}

J1850_TxStatus J1850_send(J1850 *b, const uint8_t *d, uint8_t n)
{
    if (n == 0u || (uint8_t)(n + 1u) > b->cfg.max_tx_len) return J1850_TX_ERR_LEN;
    return queue_job(b, d, n, false);
}

J1850_TxStatus J1850_sendBreak(J1850 *b) { return queue_job(b, 0, 0, true); }

bool J1850_txBusy(J1850 *b)
{
    uint8_t st = b->job_is_ifr ? b->saved_tx_state : b->tx_state;
    return st != TS_IDLE || b->tx_done;
}

bool J1850_txPoll(J1850 *b, J1850_TxResult *r)
{
    if (!b->tx_done) return false;
    uint32_t s = b->port.irq_lock(b->port.ctx);
    *r = b->tx_result;
    b->tx_done = false;
    b->port.irq_unlock(b->port.ctx, s);
    return true;
}

bool J1850_receive(J1850 *b, J1850_Frame *out)
{
    if (b->q_tail == b->q_head) return false;
    *out = b->q[b->q_tail];
    b->q_tail = (uint8_t)((b->q_tail + 1u) % J1850_RXQ_LEN);
    return true;
}
