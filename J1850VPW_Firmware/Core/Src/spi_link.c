/**
 * @file spi_link.c
 * @brief Reliable byte-stream link over fixed-size SPI transactions. See spi_link.h.
 *
 * Portable C99, no hardware access: the same file is built for the STM32 (slave),
 * the ESP32 (master) and the PC tests.
 */
#include "spi_link.h"
#include <string.h>

/* ------------------------------------------------------------------ */
/*  CRC-32 (IEEE 802.3 / zlib), table-driven                           */
/* ------------------------------------------------------------------ */
static const uint32_t crc32_tab[256] = {
    0x00000000UL,0x77073096UL,0xEE0E612CUL,0x990951BAUL,0x076DC419UL,0x706AF48FUL,
    0xE963A535UL,0x9E6495A3UL,0x0EDB8832UL,0x79DCB8A4UL,0xE0D5E91EUL,0x97D2D988UL,
    0x09B64C2BUL,0x7EB17CBDUL,0xE7B82D07UL,0x90BF1D91UL,0x1DB71064UL,0x6AB020F2UL,
    0xF3B97148UL,0x84BE41DEUL,0x1ADAD47DUL,0x6DDDE4EBUL,0xF4D4B551UL,0x83D385C7UL,
    0x136C9856UL,0x646BA8C0UL,0xFD62F97AUL,0x8A65C9ECUL,0x14015C4FUL,0x63066CD9UL,
    0xFA0F3D63UL,0x8D080DF5UL,0x3B6E20C8UL,0x4C69105EUL,0xD56041E4UL,0xA2677172UL,
    0x3C03E4D1UL,0x4B04D447UL,0xD20D85FDUL,0xA50AB56BUL,0x35B5A8FAUL,0x42B2986CUL,
    0xDBBBC9D6UL,0xACBCF940UL,0x32D86CE3UL,0x45DF5C75UL,0xDCD60DCFUL,0xABD13D59UL,
    0x26D930ACUL,0x51DE003AUL,0xC8D75180UL,0xBFD06116UL,0x21B4F4B5UL,0x56B3C423UL,
    0xCFBA9599UL,0xB8BDA50FUL,0x2802B89EUL,0x5F058808UL,0xC60CD9B2UL,0xB10BE924UL,
    0x2F6F7C87UL,0x58684C11UL,0xC1611DABUL,0xB6662D3DUL,0x76DC4190UL,0x01DB7106UL,
    0x98D220BCUL,0xEFD5102AUL,0x71B18589UL,0x06B6B51FUL,0x9FBFE4A5UL,0xE8B8D433UL,
    0x7807C9A2UL,0x0F00F934UL,0x9609A88EUL,0xE10E9818UL,0x7F6A0DBBUL,0x086D3D2DUL,
    0x91646C97UL,0xE6635C01UL,0x6B6B51F4UL,0x1C6C6162UL,0x856530D8UL,0xF262004EUL,
    0x6C0695EDUL,0x1B01A57BUL,0x8208F4C1UL,0xF50FC457UL,0x65B0D9C6UL,0x12B7E950UL,
    0x8BBEB8EAUL,0xFCB9887CUL,0x62DD1DDFUL,0x15DA2D49UL,0x8CD37CF3UL,0xFBD44C65UL,
    0x4DB26158UL,0x3AB551CEUL,0xA3BC0074UL,0xD4BB30E2UL,0x4ADFA541UL,0x3DD895D7UL,
    0xA4D1C46DUL,0xD3D6F4FBUL,0x4369E96AUL,0x346ED9FCUL,0xAD678846UL,0xDA60B8D0UL,
    0x44042D73UL,0x33031DE5UL,0xAA0A4C5FUL,0xDD0D7CC9UL,0x5005713CUL,0x270241AAUL,
    0xBE0B1010UL,0xC90C2086UL,0x5768B525UL,0x206F85B3UL,0xB966D409UL,0xCE61E49FUL,
    0x5EDEF90EUL,0x29D9C998UL,0xB0D09822UL,0xC7D7A8B4UL,0x59B33D17UL,0x2EB40D81UL,
    0xB7BD5C3BUL,0xC0BA6CADUL,0xEDB88320UL,0x9ABFB3B6UL,0x03B6E20CUL,0x74B1D29AUL,
    0xEAD54739UL,0x9DD277AFUL,0x04DB2615UL,0x73DC1683UL,0xE3630B12UL,0x94643B84UL,
    0x0D6D6A3EUL,0x7A6A5AA8UL,0xE40ECF0BUL,0x9309FF9DUL,0x0A00AE27UL,0x7D079EB1UL,
    0xF00F9344UL,0x8708A3D2UL,0x1E01F268UL,0x6906C2FEUL,0xF762575DUL,0x806567CBUL,
    0x196C3671UL,0x6E6B06E7UL,0xFED41B76UL,0x89D32BE0UL,0x10DA7A5AUL,0x67DD4ACCUL,
    0xF9B9DF6FUL,0x8EBEEFF9UL,0x17B7BE43UL,0x60B08ED5UL,0xD6D6A3E8UL,0xA1D1937EUL,
    0x38D8C2C4UL,0x4FDFF252UL,0xD1BB67F1UL,0xA6BC5767UL,0x3FB506DDUL,0x48B2364BUL,
    0xD80D2BDAUL,0xAF0A1B4CUL,0x36034AF6UL,0x41047A60UL,0xDF60EFC3UL,0xA867DF55UL,
    0x316E8EEFUL,0x4669BE79UL,0xCB61B38CUL,0xBC66831AUL,0x256FD2A0UL,0x5268E236UL,
    0xCC0C7795UL,0xBB0B4703UL,0x220216B9UL,0x5505262FUL,0xC5BA3BBEUL,0xB2BD0B28UL,
    0x2BB45A92UL,0x5CB36A04UL,0xC2D7FFA7UL,0xB5D0CF31UL,0x2CD99E8BUL,0x5BDEAE1DUL,
    0x9B64C2B0UL,0xEC63F226UL,0x756AA39CUL,0x026D930AUL,0x9C0906A9UL,0xEB0E363FUL,
    0x72076785UL,0x05005713UL,0x95BF4A82UL,0xE2B87A14UL,0x7BB12BAEUL,0x0CB61B38UL,
    0x92D28E9BUL,0xE5D5BE0DUL,0x7CDCEFB7UL,0x0BDBDF21UL,0x86D3D2D4UL,0xF1D4E242UL,
    0x68DDB3F8UL,0x1FDA836EUL,0x81BE16CDUL,0xF6B9265BUL,0x6FB077E1UL,0x18B74777UL,
    0x88085AE6UL,0xFF0F6A70UL,0x66063BCAUL,0x11010B5CUL,0x8F659EFFUL,0xF862AE69UL,
    0x616BFFD3UL,0x166CCF45UL,0xA00AE278UL,0xD70DD2EEUL,0x4E048354UL,0x3903B3C2UL,
    0xA7672661UL,0xD06016F7UL,0x4969474DUL,0x3E6E77DBUL,0xAED16A4AUL,0xD9D65ADCUL,
    0x40DF0B66UL,0x37D83BF0UL,0xA9BCAE53UL,0xDEBB9EC5UL,0x47B2CF7FUL,0x30B5FFE9UL,
    0xBDBDF21CUL,0xCABAC28AUL,0x53B39330UL,0x24B4A3A6UL,0xBAD03605UL,0xCDD70693UL,
    0x54DE5729UL,0x23D967BFUL,0xB3667A2EUL,0xC4614AB8UL,0x5D681B02UL,0x2A6F2B94UL,
    0xB40BBE37UL,0xC30C8EA1UL,0x5A05DF1BUL,0x2D02EF8DUL
};

uint32_t SpiLink_crc32(const uint8_t *d, uint16_t n)
{
    uint32_t c = 0xFFFFFFFFUL;
    while (n--) c = (c >> 8) ^ crc32_tab[(uint8_t)(c ^ *d++)];
    return c ^ 0xFFFFFFFFUL;
}

#define CRC_AT (SPILINK_PKT - 4u)

static void put_crc(uint8_t *pkt)
{
    uint32_t c = SpiLink_crc32(pkt, CRC_AT);
    pkt[CRC_AT] = (uint8_t)(c >> 24); pkt[CRC_AT + 1u] = (uint8_t)(c >> 16);
    pkt[CRC_AT + 2u] = (uint8_t)(c >> 8); pkt[CRC_AT + 3u] = (uint8_t)c;
}

static bool crc_ok(const uint8_t *pkt)
{
    uint32_t c = SpiLink_crc32(pkt, CRC_AT);
    return pkt[CRC_AT] == (uint8_t)(c >> 24) && pkt[CRC_AT + 1u] == (uint8_t)(c >> 16) &&
           pkt[CRC_AT + 2u] == (uint8_t)(c >> 8) && pkt[CRC_AT + 3u] == (uint8_t)c;
}

/* ------------------------------------------------------------------ */
/*  rings                                                              */
/* ------------------------------------------------------------------ */
static uint16_t tx_count(const SpiLink *l) { return (uint16_t)((l->tx_head - l->tx_tail) & l->txmask); }
static uint16_t rx_count(const SpiLink *l) { return (uint16_t)((l->rx_head - l->rx_tail) & l->rxmask); }

void SpiLink_init(SpiLink *l, SpiLinkRole role, uint8_t session,
                  uint8_t *txbuf, uint16_t txsize, uint8_t *rxbuf, uint16_t rxsize)
{
    memset(l, 0, sizeof(*l));
    l->role = (uint8_t)role;
    l->session = session ? session : 1u;
    l->txr = txbuf; l->txmask = (uint16_t)(txsize - 1u);   /* sizes: powers of two */
    l->rxr = rxbuf; l->rxmask = (uint16_t)(rxsize - 1u);
}

uint16_t SpiLink_available(const SpiLink *l) { return rx_count(l); }

int SpiLink_read(SpiLink *l)
{
    uint16_t t = l->rx_tail;
    if (t == l->rx_head) return -1;
    uint8_t b = l->rxr[t];
    l->rx_tail = (uint16_t)((t + 1u) & l->rxmask);
    return b;
}

uint16_t SpiLink_space(const SpiLink *l) { return (uint16_t)(l->txmask - tx_count(l)); }

bool SpiLink_write(SpiLink *l, const uint8_t *d, uint16_t n)
{
    if (n > SpiLink_space(l)) { l->st.tx_drop++; l->drop_flag = true; return false; }
    uint16_t h = l->tx_head;
    for (uint16_t i = 0; i < n; i++) { l->txr[h] = d[i]; h = (uint16_t)((h + 1u) & l->txmask); }
    l->tx_head = h;                         /* publish only after the whole block is in */
    return true;
}

bool SpiLink_wantsTransfer(const SpiLink *l) { return l->out_valid || tx_count(l) != 0u; }

/* ------------------------------------------------------------------ */
/*  packets                                                            */
/* ------------------------------------------------------------------ */
static void renumber(SpiLink *l)
{
    /* the peer starts expecting seq 1 again: relabel whatever is outstanding */
    l->tx_seq = l->out_valid ? 1u : 0u;
    l->out_sent = 0;
}

void SpiLink_buildPacket(SpiLink *l, uint8_t pkt[SPILINK_PKT])
{
    if (!l->out_valid) {
        uint16_t n = tx_count(l);
        if (n > SPILINK_PAYLOAD) n = SPILINK_PAYLOAD;
        if (n) {
            uint16_t t = l->tx_tail;
            for (uint16_t i = 0; i < n; i++) { l->out_buf[i] = l->txr[t]; t = (uint16_t)((t + 1u) & l->txmask); }
            l->tx_tail = t;
            l->out_len = (uint8_t)n;
            l->tx_seq++;
            l->out_valid = true;
            l->out_sent = 0;
        }
    }
    uint8_t flags = 0;
    if (tx_count(l)) flags |= SPILINK_F_MORE;
    if (l->drop_flag) { flags |= SPILINK_F_DROP; l->drop_flag = false; }
    if (l->busy_flag) { flags |= SPILINK_F_BUSY; l->busy_flag = false; }

    pkt[0] = (l->role == SPILINK_MASTER) ? SPILINK_MAGIC_M2S : SPILINK_MAGIC_S2M;
    pkt[1] = l->out_valid ? l->out_len : 0u;
    pkt[2] = l->tx_seq;
    pkt[3] = l->session;
    pkt[4] = l->rx_last;
    pkt[5] = l->peer_session;
    pkt[6] = flags;
    if (l->out_valid) {
        memcpy(&pkt[SPILINK_HDR], l->out_buf, l->out_len);
        memset(&pkt[SPILINK_HDR + l->out_len], 0, SPILINK_PAYLOAD - l->out_len);
        if (l->out_sent >= 2u) l->st.retx++;     /* 2 sends are normal: the ack lags one transaction */
        if (l->out_sent < 255u) l->out_sent++;
    } else {
        memset(&pkt[SPILINK_HDR], 0, SPILINK_PAYLOAD);
    }
    put_crc(pkt);
}

bool SpiLink_onPacket(SpiLink *l, const uint8_t pkt[SPILINK_PKT])
{
    if (!crc_ok(pkt)) { l->st.crc_err++; return false; }
    uint8_t want = (l->role == SPILINK_MASTER) ? SPILINK_MAGIC_S2M : SPILINK_MAGIC_M2S;
    if (pkt[0] != want || pkt[1] > SPILINK_PAYLOAD || pkt[3] == 0u || (pkt[6] & 0xF8u)) { l->st.bad_magic++; return false; }
    for (uint8_t i = (uint8_t)(SPILINK_HDR + pkt[1]); i < CRC_AT; i++)              /* unused payload must be zero: */
        if (pkt[i]) { l->st.bad_magic++; return false; }                          /* catches truncated packets    */
    l->st.pkts_ok++;

    uint8_t len = pkt[1], seq = pkt[2], sess = pkt[3], ack_seq = pkt[4], ack_sess = pkt[5], flags = pkt[6];
    bool reset = false;

    if (sess != l->peer_session) {                 /* peer restarted (or first contact) */
        l->peer_session = sess;
        l->rx_last = 0;
        renumber(l);
        l->peer_knows_us = (ack_sess == l->session);
        l->st.resync++;
        reset = true;
    } else if (ack_sess != l->session) {
        if (l->peer_knows_us) {                    /* peer forgot us: it restarted with the same id */
            l->rx_last = 0;
            renumber(l);
            l->peer_knows_us = false;
            l->st.resync++;
            reset = true;
        }
    } else {
        l->peer_knows_us = true;
    }

    /* acknowledgement of our outstanding payload */
    if (!reset && ack_sess == l->session && l->out_valid && ack_seq == l->tx_seq) l->out_valid = false;

    /* payload */
    l->peer_more = (flags & SPILINK_F_MORE) != 0u;
    l->peer_busy = (flags & SPILINK_F_BUSY) != 0u;
    if (len) {
        if (seq == (uint8_t)(l->rx_last + 1u)) {
            uint16_t room = (uint16_t)(l->rxmask - rx_count(l));
            if (room >= len) {
                uint16_t h = l->rx_head;
                for (uint8_t i = 0; i < len; i++) { l->rxr[h] = pkt[SPILINK_HDR + i]; h = (uint16_t)((h + 1u) & l->rxmask); }
                l->rx_head = h;
                l->rx_last = seq;
                l->st.accepted++;
            } else {
                l->st.rx_busy++;
                l->busy_flag = true;               /* the peer will simply send it again */
            }
        } else {
            l->st.dup++;
        }
    }
    return true;
}

/* ------------------------------------------------------------------ */
/*  HostLink adapter                                                   */
/* ------------------------------------------------------------------ */
static uint16_t hl_available(void *c) { return SpiLink_available((SpiLink *)c); }
static int      hl_read(void *c) { return SpiLink_read((SpiLink *)c); }
static bool     hl_write(void *c, const uint8_t *d, uint16_t n) { return SpiLink_write((SpiLink *)c, d, n); }
static uint16_t hl_space(void *c) { return SpiLink_space((SpiLink *)c); }
static uint8_t  hl_stats(void *c, uint32_t *out, uint8_t max)
{
    const SpiLinkStats *s = &((SpiLink *)c)->st;
    const uint32_t v[10] = { s->pkts_ok, s->crc_err, s->bad_magic, s->short_txn, s->accepted,
                             s->dup, s->retx, s->rx_busy, s->tx_drop, s->resync };
    uint8_t n = (max < 10u) ? max : 10u;
    for (uint8_t i = 0; i < n; i++) out[i] = v[i];
    return n;
}

void SpiLink_hostLink(SpiLink *l, HostLink *h)
{
    h->ctx = l;
    h->available = hl_available;
    h->read = hl_read;
    h->write = hl_write;
    h->space = hl_space;
    h->stats = hl_stats;
}
