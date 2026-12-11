/**
 * @file    spi_link_stm32c0.h
 * @brief   STM32C031 SPI1 slave + DMA transport for the host link (rev C board).
 *
 * Pins (UFQFPN32):
 *   PA5  pin 12  SPI1_SCK   (AF0)  <- ESP32 IO27 (module pin 12)
 *   PA7  pin 14  SPI1_MOSI  (AF0)  <- ESP32 IO25 (module pin 10)
 *   PA6  pin 13  SPI1_MISO  (AF0)  -> ESP32 IO26 (module pin 11)
 *   PA4  pin 11  SPI1_NSS   (AF0)  <- ESP32 IO14 (module pin 13), 10k pull-up R45
 *   PA0  pin  7  DRDY       output -> ESP32 IO13 (module pin 16), high = the STM32 has data for the ESP32
 *
 * End of a transaction = DMA1 channel 1 (SPI1 RX) transfer complete, 64 bytes received.
 * (PA4 cannot have an EXTI here: EXTI line 4 is taken by the J1850 receive pin PB4.)
 *
 * SPI mode 0, MSB first, 8-bit, fixed 64-byte transactions (see spi_link.h).
 * The ESP32 must leave at least SPILINK_HW_MIN_GAP_US between the end of one
 * transaction (CS high) and the start of the next (CS low). A transaction that
 * starts too early is simply lost and repeated by the link layer.
 */
#ifndef SPI_LINK_STM32C0_H
#define SPI_LINK_STM32C0_H

#include "spi_link.h"
#include "host_link.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SPILINK_HW_MIN_GAP_US   60u     /* spec for the master; ~20 us typical at 24 MHz */
#define SPILINK_HW_TXQ          1024u   /* device -> ESP32 queue, bytes (power of two)  */
#define SPILINK_HW_RXQ          256u    /* ESP32 -> device queue, bytes (power of two)  */

extern SpiLink  hostlink_spi;           /* the link state (stats in hostlink_spi.st)    */
extern HostLink hostlink;               /* pass &hostlink to Protocol_process/_task     */

/** Configure GPIO, SPI1, DMA1 ch1/ch2 and the DMA interrupt. Call after J1850_Port_init(). */
void SpiLinkHw_init(void);

/** Main loop: update DRDY after the application queued data, and recover from a
 *  transaction the master cut short (partial DMA count with CS idle for 2 ms). Call every pass. */
void SpiLinkHw_poll(void);

#ifdef __cplusplus
}
#endif
#endif /* SPI_LINK_STM32C0_H */
