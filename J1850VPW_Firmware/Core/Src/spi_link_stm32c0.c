/**
 * @file    spi_link_stm32c0.c
 * @brief   STM32C031 SPI1 slave transport for the host link. See spi_link_stm32c0.h.
 *
 * How a transaction is handled
 *   - Before each transaction a complete 64-byte reply packet sits in pkt_tx and DMA1
 *     channel 2 feeds it to SPI1; channel 1 stores the master's 64 bytes in pkt_rx.
 *     The CPU does nothing per byte.
 *   - When the 64th byte has arrived, DMA1 channel 1 raises transfer-complete. Its
 *     interrupt runs at the lowest priority (3), so J1850 bit timing (priority 0) is
 *     never delayed by the link. It waits for CS (PA4) to go high, checks the packet,
 *     builds the next one, resets SPI1 (this flushes the TX FIFO, whatever the master
 *     did) and re-arms both DMA channels. About 20 us at 24 MHz.
 *   - A transaction the master cuts short leaves the DMA count part-way; SpiLinkHw_poll()
 *     notices it (CS idle, count unchanged for 2 ms) and re-arms. A transaction that
 *     starts before the re-arm is lost; the link layer repeats it.
 *   - DRDY (PA0) is high while this side has data the ESP32 has not acknowledged.
 *
 * Resources: SPI1, DMA1 channels 1 and 2 (DMAMUX channels 0 and 1), DMA1_Channel1_IRQn,
 * PWR backup register BKP0R (boot counter). None of these may be configured in CubeMX.
 */
#include "main.h"
#include "spi_link_stm32c0.h"
#include <string.h>

#ifndef DMA_REQUEST_SPI1_RX
#define DMA_REQUEST_SPI1_RX 16U     /* RM0490 DMAMUX table: spi2s1_rx_dma */
#endif
#ifndef DMA_REQUEST_SPI1_TX
#define DMA_REQUEST_SPI1_TX 17U     /* spi2s1_tx_dma */
#endif

#define DRDY_PORT       GPIOA
#define DRDY_PIN        GPIO_PIN_0
#define CS_PIN          GPIO_PIN_4          /* PA4 = SPI1_NSS */
#define LINK_IRQn       DMA1_Channel1_IRQn
#define LINK_IRQ_PRIO   3u
#define CS_WAIT_US      300u                /* longest wait for CS to rise after the last byte */

SpiLink  hostlink_spi;
HostLink hostlink;

static uint8_t txq[SPILINK_HW_TXQ];
static uint8_t rxq[SPILINK_HW_RXQ];
static uint8_t pkt_rx[SPILINK_PKT] __attribute__((aligned(4)));
static uint8_t pkt_tx[SPILINK_PKT] __attribute__((aligned(4)));

/* ------------------------------------------------------------------ */
/* A different session id after every reset (BKP0R survives NRST, not power-off),
 * mixed with the chip UID so two boards on one bench differ. Never 0.               */
static uint8_t boot_session(void)
{
    RCC->APBENR1 |= RCC_APBENR1_PWREN;
    (void)RCC->APBENR1;
    uint32_t n = PWR->BKP0R + 1u;
    PWR->BKP0R = n;
    const uint32_t *uid = (const uint32_t *)UID_BASE;
    uint32_t u = uid[0] ^ uid[1] ^ uid[2];
    u ^= u >> 16; u ^= u >> 8;
    return (uint8_t)(((n + u) % 255u) + 1u);
}

static inline void drdy_update(void)
{
    DRDY_PORT->BSRR = SpiLink_wantsTransfer(&hostlink_spi) ? (uint32_t)DRDY_PIN : ((uint32_t)DRDY_PIN << 16);
}

/* Reset SPI1 (empties both FIFOs, clears OVR/FRE) and arm DMA for the next 64-byte transaction. */
static void arm(void)
{
    DMA1_Channel1->CCR = 0;
    DMA1_Channel2->CCR = 0;
    RCC->APBRSTR2 |= RCC_APBRSTR2_SPI1RST;
    RCC->APBRSTR2 &= ~RCC_APBRSTR2_SPI1RST;
    DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;

    SPI1->CR1 = 0;                                          /* slave, CPOL 0, CPHA 0, MSB first, NSS pin */
    SPI1->CR2 = (7u << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH | SPI_CR2_RXDMAEN;   /* 8-bit, RXNE per byte */

    DMA1_Channel1->CPAR  = (uint32_t)&SPI1->DR;             /* RX: SPI -> pkt_rx, byte accesses */
    DMA1_Channel1->CMAR  = (uint32_t)pkt_rx;
    DMA1_Channel1->CNDTR = SPILINK_PKT;
    DMA1_Channel1->CCR   = DMA_CCR_PL_1 | DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_EN; /* high prio, IRQ at end */

    DMA1_Channel2->CPAR  = (uint32_t)&SPI1->DR;             /* TX: pkt_tx -> SPI */
    DMA1_Channel2->CMAR  = (uint32_t)pkt_tx;
    DMA1_Channel2->CNDTR = SPILINK_PKT;
    DMA1_Channel2->CCR   = DMA_CCR_PL_0 | DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;

    SPI1->CR2 |= SPI_CR2_TXDMAEN;                           /* preloads the TX FIFO */
    SPI1->CR1 |= SPI_CR1_SPE;
}

/* ------------------------------------------------------------------ */
void SpiLinkHw_init(void)
{
    SpiLink_init(&hostlink_spi, SPILINK_SLAVE, boot_session(), txq, sizeof txq, rxq, sizeof rxq);
    SpiLink_hostLink(&hostlink_spi, &hostlink);

    __HAL_RCC_GPIOA_CLK_ENABLE();
    RCC->APBENR2 |= RCC_APBENR2_SPI1EN;
    RCC->AHBENR  |= RCC_AHBENR_DMA1EN;                      /* also clocks DMAMUX */
    (void)RCC->AHBENR;

    /* DRDY low until there is something to say */
    GPIO_InitTypeDef g = {0};
    DRDY_PORT->BSRR = (uint32_t)DRDY_PIN << 16;
    g.Pin = DRDY_PIN; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DRDY_PORT, &g);

    /* SPI1 on AF0: PA5 SCK, PA6 MISO, PA7 MOSI, PA4 NSS (pull-up as well as R45) */
    g.Pin = GPIO_PIN_5 | GPIO_PIN_7; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF0_SPI1;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_6;  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = CS_PIN; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    /* DMAMUX: channel 0 -> DMA1 ch1 = SPI1_RX, channel 1 -> DMA1 ch2 = SPI1_TX */
    DMAMUX1_Channel0->CCR = DMA_REQUEST_SPI1_RX;
    DMAMUX1_Channel1->CCR = DMA_REQUEST_SPI1_TX;

    SpiLink_buildPacket(&hostlink_spi, pkt_tx);
    arm();

    HAL_NVIC_SetPriority(LINK_IRQn, LINK_IRQ_PRIO, 0);
    HAL_NVIC_EnableIRQ(LINK_IRQn);
    drdy_update();
}

/* Finish a transaction: take the master's packet (if complete), queue the reply, re-arm. */
static void end_of_transaction(bool complete)
{
    DMA1_Channel1->CCR = 0;
    DMA1_Channel2->CCR = 0;
    if (complete) SpiLink_onPacket(&hostlink_spi, pkt_rx);
    else          hostlink_spi.st.short_txn++;
    SpiLink_buildPacket(&hostlink_spi, pkt_tx);
    arm();
    drdy_update();
}

/* All 64 bytes received (lowest priority interrupt) */
void DMA1_Channel1_IRQHandler(void)
{
    DMA1->IFCR = DMA_IFCR_CGIF1;
    /* the last byte is in: wait for the master to release CS before touching SPI1.
     * TIM14 is the J1850 1 MHz timebase (free-running, read-only use here). */
    uint16_t t0 = (uint16_t)TIM14->CNT;
    while (!(GPIOA->IDR & CS_PIN) && (uint16_t)((uint16_t)TIM14->CNT - t0) < CS_WAIT_US) { }
    end_of_transaction(true);
}

void SpiLinkHw_poll(void)
{
    static uint16_t last_left = 0xFFFFu;
    static uint32_t since;
    drdy_update();

    /* cut-short transaction: DMA stopped part-way and CS is idle */
    uint16_t left = (uint16_t)DMA1_Channel1->CNDTR;
    if (left != 0u && left != SPILINK_PKT && (GPIOA->IDR & CS_PIN)) {
        if (left != last_left) { last_left = left; since = HAL_GetTick(); return; }
        if (HAL_GetTick() - since >= 2u) {
            HAL_NVIC_DisableIRQ(LINK_IRQn);
            if ((uint16_t)DMA1_Channel1->CNDTR == left && (GPIOA->IDR & CS_PIN))
                end_of_transaction(false);
            HAL_NVIC_EnableIRQ(LINK_IRQn);
            last_left = 0xFFFFu;
        }
    } else {
        last_left = 0xFFFFu;
    }
}
