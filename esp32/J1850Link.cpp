/**
 * @file J1850Link.cpp
 * @brief ESP32 SPI-master side of the STM32 J1850 link. See J1850Link.h.
 *
 * Uses the ESP-IDF spi_master driver (part of Arduino-ESP32) on SPI2_HOST (HSPI),
 * mode 0, 4 MHz, one 64-byte full-duplex transaction at a time (polling mode: ~140 us).
 * NOT YET RUN ON HARDWARE: the link logic itself (spi_link.c) is tested on a PC.
 */
#include "J1850Link.h"
#include "driver/spi_master.h"
#include "esp_random.h"

#define MIN_GAP_US     60u        /* STM32 needs this after CS rises to re-arm (SPILINK_HW_MIN_GAP_US) */
#define KEEPALIVE_US   100000u    /* one transaction every 100 ms even when idle: detects resets */

static WORD_ALIGNED_ATTR uint8_t s_tx[SPILINK_PKT];
static WORD_ALIGNED_ATTR uint8_t s_rx[SPILINK_PKT];

bool J1850Link::begin(uint32_t spi_hz) { return begin(Pins(), spi_hz); }

bool J1850Link::begin(const Pins &p, uint32_t spi_hz)
{
    pins_ = p;
    uint8_t session = (uint8_t)(esp_random() % 255u + 1u);
    SpiLink_init(&link_, SPILINK_MASTER, session, txq_, sizeof txq_, rxq_, sizeof rxq_);

    pinMode(pins_.drdy, INPUT_PULLDOWN);          /* low while the STM32 is in reset */
    pinMode(pins_.nrst, OUTPUT_OPEN_DRAIN);
    digitalWrite(pins_.nrst, HIGH);

    spi_bus_config_t bus = {};
    bus.mosi_io_num = pins_.mosi;
    bus.miso_io_num = pins_.miso;
    bus.sclk_io_num = pins_.sck;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = SPILINK_PKT;
    if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return false;

    spi_device_interface_config_t dc = {};
    dc.mode = 0;
    dc.clock_speed_hz = (int)spi_hz;
    dc.spics_io_num = pins_.cs;
    dc.queue_size = 1;
    dc.cs_ena_pretrans = 2;                       /* a little setup time after CS falls */
    dc.cs_ena_posttrans = 2;
    spi_device_handle_t h;
    if (spi_bus_add_device(SPI2_HOST, &dc, &h) != ESP_OK) return false;
    dev_ = h;
    last_end_us_ = micros();
    return true;
}

bool J1850Link::transfer()
{
    SpiLink_buildPacket(&link_, s_tx);
    spi_transaction_t t = {};
    t.length = SPILINK_PKT * 8u;
    t.tx_buffer = s_tx;
    t.rx_buffer = s_rx;
    esp_err_t e = spi_device_polling_transmit((spi_device_handle_t)dev_, &t);
    last_end_us_ = micros();
    if (e != ESP_OK) return false;
    txns_++;
    SpiLink_onPacket(&link_, s_rx);               /* bad CRC etc. is counted and simply retried */
    return true;
}

void J1850Link::poll()
{
    if (!dev_) return;
    for (int burst = 0; burst < 8; burst++) {     /* bounded so poll() never hogs loop() */
        uint32_t now = micros();
        if ((uint32_t)(now - last_end_us_) < MIN_GAP_US) {
            delayMicroseconds(MIN_GAP_US - (now - last_end_us_));
            now = micros();
        }
        bool want = digitalRead(pins_.drdy) == HIGH || SpiLink_wantsTransfer(&link_) || link_.peer_more ||
                    (uint32_t)(now - last_end_us_) > KEEPALIVE_US;
        if (!want) return;
        if (!transfer()) return;
    }
}

bool J1850Link::sendCommand(uint8_t cmd, const uint8_t *data, uint8_t n)
{
    uint8_t f[80];
    if (n > sizeof(f) - 4u) return false;
    f[0] = 0x02; f[1] = (uint8_t)(n + 1u); f[2] = cmd;
    if (n) memcpy(&f[3], data, n);
    f[3 + n] = 0x03;
    return SpiLink_write(&link_, f, (uint16_t)(n + 4u));
}

bool J1850Link::readFrame(uint8_t &cmd, uint8_t *data, uint8_t &n)
{
    int c;
    while ((c = SpiLink_read(&link_)) >= 0) {
        uint8_t b = (uint8_t)c;
        if (flen_ == 0 && b != 0x02) continue;            /* hunt for STX */
        frame_[flen_++] = b;
        if (flen_ >= 2 && (frame_[1] == 0 || frame_[1] > sizeof(frame_) - 3u)) { flen_ = 0; continue; }
        if (flen_ >= 2 && flen_ == (uint8_t)(frame_[1] + 3u)) {
            bool ok = frame_[flen_ - 1] == 0x03;
            uint8_t len = frame_[1];
            flen_ = 0;
            if (!ok) continue;
            cmd = frame_[2];
            n = (uint8_t)(len - 1u);
            memcpy(data, &frame_[3], n);
            return true;
        }
    }
    return false;
}

void J1850Link::resetCoprocessor()
{
    digitalWrite(pins_.nrst, LOW);
    delay(2);
    digitalWrite(pins_.nrst, HIGH);
    delay(20);                                    /* STM32 boot + SpiLinkHw_init() */
}
