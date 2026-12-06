#include "board.h"
#include "py32f0xx.h"

#define PWM_TICKS (BOARD_TIMER_HZ / BOARD_PWM_HZ)
#define GATE_ENABLE (1u << 5) /* PA5, externally pulled low */
#define BREAK_PIN   (1u << 4) /* PB4, push-pull external fault */
#define PWM_PRELOAD (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)

#if BOARD_PWM_HZ == 0 || BOARD_TIMER_HZ % BOARD_PWM_HZ != 0 || PWM_TICKS < 2 || PWM_TICKS > 65535
#error "TIM1 needs an integral 2..65535 ticks per PWM period"
#endif
#if BOARD_DEADTIME_DTG < 1 || BOARD_DEADTIME_DTG > 255
#error "Select a nonzero 8-bit TIM1 dead-time encoding"
#endif

static bool break_pin_asserted(void)
{
    return ((GPIOB->IDR & BREAK_PIN) != 0) != (BOARD_BREAK_ACTIVE_LOW != 0);
}

bool board_break_active(void)
{
    return break_pin_asserted() || (TIM1->SR & TIM_SR_BIF) != 0;
}

void board_inhibit(void)
{
    GPIOA->BRR = GATE_ENABLE;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
}

static bool outputs_inhibited(void)
{
    return !(GPIOA->IDR & GATE_ENABLE) && !(TIM1->BDTR & TIM_BDTR_MOE);
}

bool board_rearm_break(void)
{
    if (!outputs_inhibited() || break_pin_asserted())
        return false;
    TIM1->SR = ~TIM_SR_BIF; /* rc_w0: preserve all other flags. */
    return !board_break_active();
}

static void coast(void)
{
    GPIOA->BRR = GATE_ENABLE;
    /* Clear the live compares as well as preloads while the driver is inhibited.
     * Restart can then occur before the next rollover without replaying old duty. */
    TIM1->CCMR1 &= ~PWM_PRELOAD;
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCMR1 |= PWM_PRELOAD;
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
}

static edev_status_t gate(void *ctx, bool on)
{
    (void)ctx;
    if (!on) {
        board_inhibit();
        return outputs_inhibited() ? EDEV_OK : EDEV_ERR_IO;
    }
    if (!outputs_inhibited() || !board_sample_fresh() || board_break_active() ||
        TIM1->CCR1 || TIM1->CCR2)
        return EDEV_ERR_IO;
    /* Arm TIM1 at neutral. PA5 stays low until the first nonzero command. */
    TIM1->BDTR |= TIM_BDTR_MOE;
    if ((TIM1->BDTR & TIM_BDTR_MOE) && !board_break_active())
        return EDEV_OK;
    board_inhibit();
    return EDEV_ERR_IO;
}

static edev_status_t bridge(void *ctx, int polarity, float duty)
{
    (void)ctx;
    if (polarity < -1 || polarity > 1 || !(duty >= 0.0f && duty <= 1.0f) ||
        (!polarity && duty != 0.0f))
        return EDEV_ERR_INVALID_ARG;
    uint32_t ticks = (uint32_t)(duty * (float)PWM_TICKS + 0.5f);
    if (!ticks) {
        coast();
        return (GPIOA->IDR & GATE_ENABLE) ? EDEV_ERR_IO : EDEV_OK;
    }
    if (!(TIM1->BDTR & TIM_BDTR_MOE) || board_break_active()) {
        board_inhibit();
        return EDEV_ERR_IO;
    }
    /* An overflow between the two APB writes must never latch mixed polarities.
     * UDIS leaves the counter and the OC4REF ADC trigger running. */
    TIM1->CR1 |= TIM_CR1_UDIS;
    TIM1->CCR1 = polarity > 0 ? ticks : 0u;
    TIM1->CCR2 = polarity < 0 ? ticks : 0u;
    TIM1->CR1 &= ~TIM_CR1_UDIS;
    GPIOA->BSRR = GATE_ENABLE;
    if ((GPIOA->IDR & GATE_ENABLE) && (TIM1->BDTR & TIM_BDTR_MOE) && !board_break_active())
        return EDEV_OK;
    board_inhibit();
    return EDEV_ERR_IO;
}

const edev_foc_ops_t board_ops = { .gate = gate, .bridge = bridge };

static void tim1_af2(GPIO_TypeDef *port, unsigned pin)
{
    unsigned mode_shift = pin * 2u;
    unsigned af_shift = pin * 4u; /* all board pins are in AFR[0] */
    port->AFR[0] = (port->AFR[0] & ~(15u << af_shift)) | (2u << af_shift);
    port->MODER = (port->MODER & ~(3u << mode_shift)) | (2u << mode_shift);
}

bool board_bridge_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN;
    (void)RCC->IOPENR;
    GPIOA->BRR = GATE_ENABLE;
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 10)) | (1u << 10);
    GPIOB->MODER &= ~(3u << 6); /* PB3 Hall input, external bias */
    tim1_af2(GPIOB, 4);

    RCC->APBENR2 |= RCC_APBENR2_TIM1EN;
    (void)RCC->APBENR2;
    RCC->APBRSTR2 |= RCC_APBRSTR2_TIM1RST;
    RCC->APBRSTR2 &= ~RCC_APBRSTR2_TIM1RST;
    TIM1->ARR = PWM_TICKS - 1u;
    TIM1->CCR4 = PWM_TICKS / 2u;
    /* CH4 PWM2 rises at CCR4. Its internal reference clocks the ADC even in coast. */
    TIM1->CCMR2 = 7u << TIM_CCMR2_OC4M_Pos;
    TIM1->CR2 = (7u << TIM_CR2_MMS_Pos) |
        (BOARD_HIGH_ACTIVE_LOW ? TIM_CR2_OIS1 | TIM_CR2_OIS2 : 0u) |
        (BOARD_LOW_ACTIVE_LOW ? TIM_CR2_OIS1N | TIM_CR2_OIS2N : 0u);
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | (6u << TIM_CCMR1_OC2M_Pos) | PWM_PRELOAD;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE |
        (BOARD_HIGH_ACTIVE_LOW ? TIM_CCER_CC1P | TIM_CCER_CC2P : 0u) |
        (BOARD_LOW_ACTIVE_LOW ? TIM_CCER_CC1NP | TIM_CCER_CC2NP : 0u);
    TIM1->EGR = TIM_EGR_UG;
    TIM1->BDTR = TIM_BDTR_OSSI | TIM_BDTR_OSSR | TIM_BDTR_BKE | BOARD_DEADTIME_DTG |
        (BOARD_BREAK_ACTIVE_LOW ? 0u : TIM_BDTR_BKP);
    tim1_af2(GPIOA, 0); /* CH1 */
    tim1_af2(GPIOB, 2); /* CH1N */
    tim1_af2(GPIOA, 1); /* CH2 */
    tim1_af2(GPIOB, 1); /* CH2N */
    TIM1->CR1 = TIM_CR1_CEN;
    return outputs_inhibited();
}
