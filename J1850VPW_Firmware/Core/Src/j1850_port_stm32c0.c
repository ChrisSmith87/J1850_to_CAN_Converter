/**
 * @file    j1850_port_stm32c0.c
 * @brief   STM32C0 hardware glue for the J1850 VPW core.
 *
 * Uses (same pins as the original board):
 *   PB3  BUS_OUT  push-pull output, high = drive bus active
 *   PB4  BUS_IN   input, high = bus active        -> EXTI line 4, both edges
 *   TIM14         free-running 16-bit timebase at 1 MHz (J1850_TICKS_PER_US = 1)
 *                 CC1 compare interrupt = J1850 alarm
 *
 * Everything is configured here at run time, so it does not depend on the .ioc:
 *   - TIM14 prescaler is computed from the real timer clock (24 or 48 MHz both work;
 *     48 MHz recommended if you use 4X)
 *   - PB4 is re-initialised as EXTI rising+falling
 *   - EXTI4_15 and TIM14 get NVIC priority 0 (the SPI host link runs at priority 3)
 *
 * If you later enable EXTI4_15 or TIM14 interrupts in CubeMX, delete the matching
 * handler from stm32c0xx_it.c (or from here) to avoid a duplicate symbol.
 */
#include "main.h"
#include "j1850vpw.h"
#include "j1850_port_stm32c0.h"

J1850 j1850bus;

/* ------------------------------------------------------------------ */
static void p_drive(void *c, bool a)
{
    (void)c;
    BUS_OUT_GPIO_Port->BSRR = a ? (uint32_t)BUS_OUT_Pin : ((uint32_t)BUS_OUT_Pin << 16);
}

static bool p_read(void *c)
{
    (void)c;
    return (BUS_IN_GPIO_Port->IDR & BUS_IN_Pin) != 0u;
}

static uint16_t p_now(void *c)
{
    (void)c;
    return (uint16_t)TIM14->CNT;
}

static void p_set_alarm(void *c, uint16_t at)
{
    (void)c;
    TIM14->CCR1 = at;
    TIM14->SR = ~TIM_SR_CC1IF;
    TIM14->DIER |= TIM_DIER_CC1IE;
    /* already due (or due right now)? force the compare event */
    if ((int16_t)(uint16_t)(at - (uint16_t)TIM14->CNT) <= 0)
        TIM14->EGR = TIM_EGR_CC1G;
}

static void p_cancel_alarm(void *c)
{
    (void)c;
    TIM14->DIER &= ~TIM_DIER_CC1IE;
    TIM14->SR = ~TIM_SR_CC1IF;
}

static uint32_t p_millis(void *c) { (void)c; return HAL_GetTick(); }

static uint32_t p_lock(void *c)
{
    (void)c;
    uint32_t s = __get_PRIMASK();
    __disable_irq();
    return s;
}

static void p_unlock(void *c, uint32_t s)
{
    (void)c;
    if (s == 0u) __enable_irq();
}

/* ------------------------------------------------------------------ */
void J1850_Port_init(void)
{
    /* ---- TIM14: 1 MHz free-running, compare channel 1 for alarms ---- */
    __HAL_RCC_TIM14_CLK_ENABLE();
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    /* timer kernel clock = PCLK if APB prescaler is /1 (PPRE < 4), else 2 x PCLK */
    uint32_t ppre = (RCC->CFGR & RCC_CFGR_PPRE) >> RCC_CFGR_PPRE_Pos;
    uint32_t tclk = (ppre < 4u) ? pclk : 2u * pclk;
    TIM14->CR1 = 0;
    TIM14->PSC = (tclk / (1000000u * J1850_TICKS_PER_US)) - 1u;
    TIM14->ARR = 0xFFFFu;
    TIM14->CCMR1 = 0;                 /* CC1 as output compare, frozen (no pin) */
    TIM14->CCER = 0;
    TIM14->DIER = 0;
    TIM14->EGR = TIM_EGR_UG;          /* load prescaler */
    TIM14->SR = 0;
    TIM14->CR1 = TIM_CR1_CEN;

    /* ---- PB4: EXTI on both edges ---- */
    GPIO_InitTypeDef g = {0};
    g.Pin = BUS_IN_Pin;
    g.Mode = GPIO_MODE_IT_RISING_FALLING;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(BUS_IN_GPIO_Port, &g);

    /* ---- core ---- */
    J1850_Port port = {
        .ctx = 0, .drive = p_drive, .read = p_read, .now = p_now,
        .set_alarm = p_set_alarm, .cancel_alarm = p_cancel_alarm,
        .millis = p_millis, .irq_lock = p_lock, .irq_unlock = p_unlock,
    };
    J1850_init(&j1850bus, &port);

    /* ---- NVIC: J1850 IRQs equal priority (never nest), above everything else ---- */
    HAL_NVIC_SetPriority(EXTI4_15_IRQn, 0, 0);
    HAL_NVIC_SetPriority(TIM14_IRQn, 0, 0);
    __HAL_GPIO_EXTI_CLEAR_RISING_IT(BUS_IN_Pin);
    __HAL_GPIO_EXTI_CLEAR_FALLING_IT(BUS_IN_Pin);
    HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
    HAL_NVIC_EnableIRQ(TIM14_IRQn);
}

/* ------------------------------------------------------------------ */
/*  Interrupt handlers (kept short: timestamp first)                   */
/* ------------------------------------------------------------------ */
void EXTI4_15_IRQHandler(void)
{
    uint16_t t = (uint16_t)TIM14->CNT;            /* timestamp before anything else */
    uint32_t m = BUS_IN_Pin;
    if ((EXTI->RPR1 | EXTI->FPR1) & m) {
        EXTI->RPR1 = m;
        EXTI->FPR1 = m;
        J1850_onEdge(&j1850bus, (BUS_IN_GPIO_Port->IDR & BUS_IN_Pin) != 0u, t);
    }
    /* no other EXTI lines 4..15 are used on this board: clear strays to avoid an IRQ storm */
    uint32_t others = (EXTI->RPR1 | EXTI->FPR1) & 0xFFF0u & ~m;
    if (others) { EXTI->RPR1 = others; EXTI->FPR1 = others; }
}

void TIM14_IRQHandler(void)
{
    if (TIM14->SR & TIM_SR_CC1IF) {
        TIM14->SR = ~TIM_SR_CC1IF;
        if (TIM14->DIER & TIM_DIER_CC1IE) J1850_onAlarm(&j1850bus);
    }
    TIM14->SR = ~TIM_SR_UIF;
}
