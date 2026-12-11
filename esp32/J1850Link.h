/**
 * @file J1850Link.h
 * @brief ESP32 (Arduino-ESP32 2.x / 3.x) SPI-master side of the link to the STM32 J1850 coprocessor.
 *
 * Rev C wiring:  IO27 SCK -> PA5   IO25 MOSI -> PA7   IO26 MISO <- PA6
 *                IO14 CS  -> PA4   IO13 DRDY <- PA0   IO4 -> STM32 NRST (via R37, open-drain)
 *
 * Copy into the sketch folder together with spi_link.c, spi_link.h and host_link.h
 * from ../Core (same files the STM32 builds).
 *
 * Usage:
 *   J1850Link vpw;
 *   setup(): vpw.begin();
 *   loop():  vpw.poll();                                     // call often (every loop pass)
 *            vpw.sendCommand(0x01, (uint8_t[]){2}, 1);       // RX_MODE 2
 *            uint8_t cmd, d[80]; uint8_t n;
 *            while (vpw.readFrame(cmd, d, n)) { ... }        // ACK/NACK/RX/RESPONSE/... frames
 */
#pragma once
#include <Arduino.h>
extern "C" {
#include "spi_link.h"
}

class J1850Link {
public:
    struct Pins { int sck = 27, mosi = 25, miso = 26, cs = 14, drdy = 13, nrst = 4; };

    bool begin(uint32_t spi_hz = 4000000);
    bool begin(const Pins &p, uint32_t spi_hz = 4000000);

    /** Run SPI transactions while either side has data (DRDY, our queue, peer "more"). */
    void poll();

    /** Queue one protocol frame: 02 LEN CMD DATA 03. false if the queue is full. */
    bool sendCommand(uint8_t cmd, const uint8_t *data = nullptr, uint8_t n = 0);

    /** Next complete frame from the STM32 (cmd + data), or false. */
    bool readFrame(uint8_t &cmd, uint8_t *data, uint8_t &n);

    /** Pulse the STM32 NRST line (open-drain). The link resynchronises by itself. */
    void resetCoprocessor();

    const SpiLinkStats &stats() const { return link_.st; }
    uint32_t transactions() const { return txns_; }

private:
    Pins pins_;
    SpiLink link_;
    uint8_t txq_[1024], rxq_[1024];
    uint8_t frame_[80]; uint8_t flen_ = 0;
    uint32_t last_end_us_ = 0, txns_ = 0;
    void *dev_ = nullptr;
    bool transfer();
};
