/**
 * @file    j1850vpw.h
 * @brief   SAE J1850 VPW data-link layer — interrupt driven, hardware independent.
 *
 * Replaces the blocking bit-bang driver. Feature set (SAE J1850 VPW, 10.4 kbps):
 *   - Edge-timestamped receive with full symbol validation (SOF, bits, EOD, EOF, IFS, BRK)
 *   - Bit-wise non-destructive arbitration with read-back on every symbol; automatic retry
 *   - Transmit timing re-synchronised to observed bus edges (as the spec requires)
 *   - Joining another node's SOF after EOF (simultaneous start arbitration)
 *   - In-Frame Response: receive types 1/2/3 (NB decode, IFR CRC check)
 *                        transmit types 1/2 (own address, per-byte retry) and 3 (data + CRC)
 *   - Normalization-bit convention selectable: SAE (short = no CRC) or GM (long = no CRC)
 *   - Break: transmit and detect (aborts frames in progress)
 *   - 1-byte and 3-byte (consolidated) header decoding, K-bit IFR expectation
 *   - 1X (10.4 kbps) and 4X (41.6 kbps) timing
 *   - Bus fault detection (no echo / bus stuck)
 *
 * The core never touches hardware directly. It is driven by two events:
 *   J1850_onEdge(bus, level, tick)  — from the RX pin edge interrupt (both edges)
 *   J1850_onAlarm(bus)              — from a timer compare interrupt it scheduled
 * Both interrupts MUST run at the same NVIC priority (no nesting between them).
 *
 * Bus polarity: level/drive true = ACTIVE (bus high, ~7 V), false = PASSIVE.
 * Ticks: free-running 16-bit timer; J1850_TICKS_PER_US ticks per microsecond.
 */
#ifndef J1850VPW_H
#define J1850VPW_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef J1850_TICKS_PER_US
#define J1850_TICKS_PER_US      1u      /* TIM14 at 1 MHz */
#endif

#define J1850_MAX_TX_SPEC       12u     /* SAE limit: header + data + CRC */
#define J1850_MAX_FRAME         32u     /* RX buffer (accepts long 4X/block frames) */
#define J1850_MAX_IFR           12u
#define J1850_RXQ_LEN           8u      /* frames buffered between ISR and main loop */

/* ----- frame flags ------------------------------------------------ */
#define J1850_F_CRC_OK          0x01u   /* data CRC valid                         */
#define J1850_F_IFR             0x02u   /* frame carried an in-frame response     */
#define J1850_F_IFR_CRC         0x04u   /* IFR included a CRC (from NB)           */
#define J1850_F_IFR_CRC_OK      0x08u   /* ... and it was valid                   */
#define J1850_F_OWN             0x10u   /* this frame was transmitted by us       */
#define J1850_F_4X              0x20u   /* received at 4X speed                   */

/* ----- transmit results ------------------------------------------- */
typedef enum {
    J1850_TX_OK = 0,            /* sent; IFR (if any) in result               */
    J1850_TX_OK_NO_IFR,         /* sent, header asked for IFR but none came   */
    J1850_TX_ERR_ARB,           /* lost arbitration more than max retries     */
    J1850_TX_ERR_BUS,           /* no echo / bus stuck / bit error            */
    J1850_TX_ERR_LEN,           /* bad length                                 */
    J1850_TX_ERR_BREAK,         /* aborted by a break, retries exhausted      */
    J1850_TX_BUSY,              /* a transmission is already queued           */
} J1850_TxStatus;

typedef enum { J1850_NB_SAE = 0, J1850_NB_GM = 1 } J1850_NbMode;
typedef enum { J1850_SPEED_1X = 0, J1850_SPEED_4X = 1 } J1850_Speed;
typedef enum { J1850_IFR_OFF = 0, J1850_IFR_TYPE1 = 1, J1850_IFR_TYPE2 = 2, J1850_IFR_TYPE3 = 3 } J1850_IfrMode;

typedef struct {
    uint8_t  data[J1850_MAX_FRAME];     /* header + data + CRC, as on the bus */
    uint8_t  len;                       /* bytes in data[] (incl. CRC)        */
    uint8_t  ifr[J1850_MAX_IFR];        /* IFR bytes (incl. IFR CRC if any)   */
    uint8_t  ifr_len;
    uint8_t  flags;                     /* J1850_F_*                          */
    uint32_t time_ms;
} J1850_Frame;

typedef struct {
    J1850_TxStatus status;
    uint8_t  ifr[J1850_MAX_IFR];
    uint8_t  ifr_len;
    uint8_t  retries;         /* error retries */
    uint16_t arb_lost;        /* times arbitration was lost before success */
} J1850_TxResult;

/* ----- hardware port (function pointers so the core is testable) ---- */
typedef struct {
    void     *ctx;
    void     (*drive)(void *ctx, bool active);       /* set TX pin                  */
    bool     (*read)(void *ctx);                      /* read RX pin (true = active) */
    uint16_t (*now)(void *ctx);                       /* free-running tick counter   */
    void     (*set_alarm)(void *ctx, uint16_t at);    /* fire J1850_onAlarm at 'at'; if already past, fire ASAP */
    void     (*cancel_alarm)(void *ctx);
    uint32_t (*millis)(void *ctx);
    uint32_t (*irq_lock)(void *ctx);                  /* disable edge+alarm IRQs, return state */
    void     (*irq_unlock)(void *ctx, uint32_t state);
} J1850_Port;

typedef struct {
    uint16_t short_min, long_min, sof_min, brk_min, ifs_min;   /* RX thresholds */
    uint16_t t_short, t_long, t_sof, t_eod, t_brk, t_ifs;      /* TX nominal    */
    uint16_t arb_tol, echo_tmo, rel_tmo;                       /* TX checking   */
} J1850_Timing;

typedef struct {
    J1850_Speed   speed;
    J1850_NbMode  nb_mode;
    J1850_IfrMode ifr_mode;         /* how we answer frames addressed to node_addr */
    uint8_t       node_addr;        /* our physical address (3-byte header target) */
    uint8_t       func_addr;        /* functional target we answer (type 2), 0 = none */
    uint8_t       ifr3_data[J1850_MAX_IFR - 1];
    uint8_t       ifr3_len;         /* type-3 IFR payload (CRC appended automatically) */
    uint8_t       max_retries;      /* retries after bus/bit errors or breaks      */
    uint16_t      arb_timeout_ms;   /* keep retrying lost arbitration this long    */
    uint8_t       max_tx_len;       /* default 12 (spec); raise for 4X block xfers */
    bool          consolidated;     /* true: decode H/K bits (GM, OBD). false: 1-byte IDs only */
} J1850_Config;

typedef struct {
    uint32_t rx_frames, rx_crc_err, rx_symbol_err, rx_framing_err, rx_overflow;
    uint32_t rx_noise, rx_breaks, rx_ifr, rx_queue_drop;
    uint32_t tx_frames, tx_arb_lost, tx_bus_err, tx_ifr_sent;
} J1850_Stats;

/* ----- internal state (opaque to users) --------------------------- */
typedef struct {
    const uint8_t *buf;
    uint8_t  len;
    uint8_t  first;         /* duration code of symbol 0: 0=SOF, 1=NB short, 2=NB long, 3=BREAK */
    uint16_t nsym;
} J1850_TxJob;

typedef struct J1850 {
    J1850_Port   port;
    J1850_Config cfg;
    J1850_Timing tm;
    J1850_Stats  stats;

    /* --- receiver --- */
    volatile uint8_t  rx_state;
    uint8_t  level;
    uint16_t t_last;
    uint8_t  cur, nbits;
    uint8_t  buf[J1850_MAX_FRAME];
    uint8_t  len;
    uint8_t  ifr[J1850_MAX_IFR];
    uint8_t  ifr_len;
    bool     ifr_crc;
    bool     ifr_present;
    uint8_t  rx_stage;
    uint16_t rx_dl; bool rx_dl_on;

    /* --- transmitter --- */
    volatile uint8_t tx_state;
    uint8_t  tx_sub;
    J1850_TxJob job;
    uint16_t k;               /* current symbol index */
    bool     drv;             /* level we are driving */
    uint16_t t_plan;          /* planned end of current symbol */
    uint16_t t_ref;           /* drive time of current symbol   */
    uint16_t d_rise, d_fall;  /* measured echo delays (ticks)   */
    uint16_t tx_dl; bool tx_dl_on;
    uint8_t  tx_buf[J1850_MAX_FRAME];
    uint8_t  tx_len;
    uint8_t  tries;
    uint8_t  err_reason;      /* last retry cause: 0 arb, 1 bus, 2 break */
    uint32_t t_queued_ms;
    bool     job_is_ifr, job_is_break, ifr_type2;
    uint8_t  ifr_buf[J1850_MAX_IFR];
    uint8_t  ifr_tx_len;
    uint8_t  saved_tx_state;  /* main TX state saved while we send an IFR */
    volatile bool tx_done;
    J1850_TxResult tx_result;

    /* --- RX queue (ISR -> main) --- */
    J1850_Frame q[J1850_RXQ_LEN];
    volatile uint8_t q_head, q_tail;
} J1850;

/* ----- API: setup ------------------------------------------------- */
void J1850_init(J1850 *bus, const J1850_Port *port);
void J1850_defaultConfig(J1850_Config *cfg);
void J1850_setConfig(J1850 *bus, const J1850_Config *cfg);   /* call when bus idle */

/* ----- API: interrupt entry points -------------------------------- */
void J1850_onEdge(J1850 *bus, bool level, uint16_t tick);
void J1850_onAlarm(J1850 *bus);

/* ----- API: main loop --------------------------------------------- */
/** Queue a frame (header+data, WITHOUT CRC — appended here). Non-blocking. */
J1850_TxStatus J1850_send(J1850 *bus, const uint8_t *data, uint8_t len);
/** Queue a break symbol. */
J1850_TxStatus J1850_sendBreak(J1850 *bus);
/** True if a transmission is queued, in progress, or its result has not been read. */
bool J1850_txBusy(J1850 *bus);
/** If a queued transmission finished, copy its result and return true (once). */
bool J1850_txPoll(J1850 *bus, J1850_TxResult *res);
/** Pop one received frame (valid or with flags showing errors). */
bool J1850_receive(J1850 *bus, J1850_Frame *out);

/** Helpers */
uint8_t J1850_crc(const uint8_t *buf, uint8_t n);
bool    J1850_headerIfrRequired(const J1850 *bus, const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif
#endif /* J1850VPW_H */
