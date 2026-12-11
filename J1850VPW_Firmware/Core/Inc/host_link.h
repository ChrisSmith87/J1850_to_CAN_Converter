/**
 * @file host_link.h
 * @brief Byte-stream interface between the host protocol and its transport.
 *
 * The protocol (protocol.c) only needs a reliable, ordered byte stream in each
 * direction. On rev C boards that stream runs over SPI (spi_link.c); a UART or a
 * test harness can provide the same five functions.
 */
#ifndef HOST_LINK_H
#define HOST_LINK_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void     *ctx;
    /** bytes waiting to be read */
    uint16_t (*available)(void *ctx);
    /** next byte, or -1 if none */
    int      (*read)(void *ctx);
    /** queue n bytes; all or nothing. false = not enough room (nothing queued) */
    bool     (*write)(void *ctx, const uint8_t *d, uint16_t n);
    /** free room in the transmit queue, bytes */
    uint16_t (*space)(void *ctx);
    /** optional: link counters for diagnostics (NULL if none); returns count written */
    uint8_t  (*stats)(void *ctx, uint32_t *out, uint8_t max);
} HostLink;

#ifdef __cplusplus
}
#endif
#endif /* HOST_LINK_H */
