#include "board.h"

#include <math.h>

/* Descending fixed sequence: PB0/IN7, [PA7/IN4], PA6/IN3, PA4/IN2. */
enum { RANK_CURRENT, RANK_WINDING = 1, RANK_BOARD = 1 + BOARD_WINDING_NTC,
       RANK_BUS, RANK_COUNT };
enum { ADC_FULL_SCALE = 4095, ADC_RAIL_MARGIN = 8, ZERO_SAMPLES = 32 };

static uint16_t zero_code, frame[RANK_COUNT];
static unsigned rank;
static bool hall_at_current;
static volatile bool feedback_valid;
static volatile uint32_t acquired_ms;
static volatile uint16_t board_ntc, winding_ntc;

static bool bridge_off(void)
{
    return !(GPIOA->IDR & GPIO_IDR_ID5) && !(TIM1->BDTR & TIM_BDTR_MOE);
}

static bool wait_register(volatile uint32_t *reg, uint32_t mask, uint32_t expected)
{
    /* Startup only. Finite even before SysTick is enabled. */
    for (unsigned i = 0; i < 50000; ++i)
        if ((*reg & mask) == expected) return true;
    return false;
}

static bool calibrate_zero(void)
{
    uint32_t sum = 0;
    unsigned low = ADC_FULL_SCALE, high = 0;
    ADC1->CHSELR = ADC_CHSELR_CHSEL7;
    for (unsigned i = 0; i < ZERO_SAMPLES; ++i) {
        if (!bridge_off()) return false;
        ADC1->ISR = ADC_ISR_EOSEQ | ADC_ISR_EOC | ADC_ISR_OVR;
        ADC1->CR |= ADC_CR_ADSTART;
        if (!wait_register(&ADC1->ISR, ADC_ISR_EOSEQ, ADC_ISR_EOSEQ)) return false;
        unsigned code = ADC1->DR;
        if (code < low) low = code;
        if (code > high) high = code;
        sum += code;
    }
    /* Mid-supply biased amplifier: reject excessive bias error (>1/16 FS)
       and noise (>32 counts peak-to-peak) while the bridge is inhibited. */
    if (!bridge_off() || low < 1792 || high > 2304 || high - low > 32) return false;
    zero_code = (uint16_t)((sum + ZERO_SAMPLES / 2) / ZERO_SAMPLES);
    return true;
}

bool board_adc_start(void)
{
    if (!bridge_off()) return false;
    NVIC_DisableIRQ(ADC_COMP_IRQn);
    rank = 0;
    feedback_valid = false;
    board_ntc = winding_ntc = 0;

    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN;
    uint32_t analog_a = GPIO_MODER_MODE4 | GPIO_MODER_MODE6;
#if BOARD_WINDING_NTC
    analog_a |= GPIO_MODER_MODE7;
#endif
    GPIOA->MODER |= analog_a;
    GPIOA->PUPDR &= ~analog_a;
    GPIOB->MODER |= GPIO_MODER_MODE0;
    GPIOB->PUPDR &= ~GPIO_PUPDR_PUPD0;

    RCC->APBENR2 |= RCC_APBENR2_ADCEN;
    RCC->APBRSTR2 |= RCC_APBRSTR2_ADCRST;
    RCC->APBRSTR2 &= ~RCC_APBRSTR2_ADCRST;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0; /* PCLK/2 = 12 MHz */
    ADC1->SMPR = ADC_SMPR_SMP; /* 239.5 cycles, allows high impedance dividers to settle */
    ADC1->CCSR = ADC_CCSR_CALSEL | ADC_CCSR_CALSMP; /* offset and capacitor calibration */
    ADC1->CR |= ADC_CR_ADCAL;
    if (!wait_register(&ADC1->CR, ADC_CR_ADCAL, 0)) return false;
    if ((ADC1->CCSR & (ADC_CCSR_OFFSUC | ADC_CCSR_CAPSUC)) !=
                      (ADC_CCSR_OFFSUC | ADC_CCSR_CAPSUC)) return false;
    for (unsigned i = 0; i < 16; ++i) __NOP(); /* at least four ADC clocks */
    ADC1->CR |= ADC_CR_ADEN;
    for (unsigned i = 0; i < 32; ++i) __NOP(); /* ADC stabilization >= 1 us */
    if (!calibrate_zero()) return false;

    uint32_t channels = ADC_CHSELR_CHSEL7 | ADC_CHSELR_CHSEL3 | ADC_CHSELR_CHSEL2;
#if BOARD_WINDING_NTC
    channels |= ADC_CHSELR_CHSEL4;
#endif
    ADC1->CHSELR = channels;
    ADC1->CFGR1 = ADC_CFGR1_WAIT | ADC_CFGR1_SCANDIR | ADC_CFGR1_EXTEN_0;
    ADC1->ISR = ADC_ISR_EOSEQ | ADC_ISR_EOC | ADC_ISR_OVR;
    ADC1->IER = ADC_IER_EOCIE | ADC_IER_OVRIE;
    NVIC_ClearPendingIRQ(ADC_COMP_IRQn);
    NVIC_SetPriority(ADC_COMP_IRQn, 1);
    NVIC_EnableIRQ(ADC_COMP_IRQn);
    ADC1->CR |= ADC_CR_ADSTART; /* TIM1 TRGO = rising OC4REF at mid-period */
    return true;
}

static bool inside_rails(uint16_t code)
{
    return code > ADC_RAIL_MARGIN && code < ADC_FULL_SCALE - ADC_RAIL_MARGIN;
}

bool board_sample_fresh(void)
{
    return feedback_valid && (uint32_t)(board_millis() - acquired_ms) < BOARD_SAMPLE_TIMEOUT_MS;
}

static void discard_frame(void)
{
    feedback_valid = false;
    board_ntc = winding_ntc = 0;
    edev_foc_sample_t sample = { .ia = NAN, .bus_voltage = NAN,
                                 .hardware_fault = board_break_active() };
    app_sample(&sample);
}

void ADC_COMP_IRQHandler(void)
{
    uint32_t flags = ADC1->ISR;
    if (!(flags & (ADC_ISR_EOC | ADC_ISR_OVR))) return;
    uint16_t code = (uint16_t)ADC1->DR; /* reading DR acknowledges EOC */
    flags |= ADC1->ISR & ADC_ISR_OVR; /* detect overrun between flag and data reads */
    ADC1->ISR = flags & (ADC_ISR_OVR | ADC_ISR_EOSEQ);
    bool end = (flags & ADC_ISR_EOSEQ) != 0;
    if ((flags & ADC_ISR_OVR) || rank >= RANK_COUNT || end != (rank == RANK_COUNT - 1)) {
        /* An early/missing EOS or overrun breaks channel identity until the next boundary. */
        bool report = rank < RANK_COUNT;
        rank = end ? 0 : RANK_COUNT;
        if (report) discard_frame();
        return;
    }

    if (rank == RANK_CURRENT) hall_at_current = (GPIOB->IDR & GPIO_IDR_ID3) != 0;
    frame[rank++] = code;
    if (!end) return;
    rank = 0;

    acquired_ms = board_millis();
    board_ntc = frame[RANK_BOARD];
#if BOARD_WINDING_NTC
    winding_ntc = frame[RANK_WINDING];
#endif
    bool current_ok = inside_rails(frame[RANK_CURRENT]);
    bool bus_ok = inside_rails(frame[RANK_BUS]);
    feedback_valid = current_ok && bus_ok;
    edev_foc_sample_t sample = {
        .ia = current_ok ? ((int)frame[RANK_CURRENT] - (int)zero_code) *
                           (BOARD_ADC_VREF_V / (ADC_FULL_SCALE * BOARD_CURRENT_V_PER_A)) : NAN,
        .bus_voltage = bus_ok ? frame[RANK_BUS] *
                           (BOARD_ADC_VREF_V * BOARD_BUS_DIVIDER_GAIN / ADC_FULL_SCALE) : NAN,
        .hardware_fault = board_break_active(),
        .hall_level = hall_at_current, .hall_valid = true
    };
    app_sample(&sample);
}

static bool ntc_temperature(uint16_t code, float *celsius)
{
    if (!inside_rails(code)) return false;
    /* Ratiometric divider: VDDA -> pullup -> ADC pin -> NTC -> GND. */
    float resistance = BOARD_NTC_PULLUP_OHM * code / (ADC_FULL_SCALE - code);
    float inv_kelvin = 1.0f / 298.15f + logf(resistance / BOARD_NTC_R25_OHM) / BOARD_NTC_BETA_K;
    if (!(inv_kelvin > 0.0f)) return false;
    *celsius = 1.0f / inv_kelvin - 273.15f;
    return isfinite(*celsius);
}

void board_temperatures(edev_foc_temperatures_t *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t stamp = acquired_ms;
    uint16_t board_code = board_ntc;
#if BOARD_WINDING_NTC
    uint16_t winding_code = winding_ntc;
#endif
    __set_PRIMASK(mask);

    *out = (edev_foc_temperatures_t){ .board_time_ms = stamp, .winding_time_ms = stamp };
    out->board_valid = ntc_temperature(board_code, &out->board_c);
#if BOARD_WINDING_NTC
    out->winding_valid = ntc_temperature(winding_code, &out->winding_c);
#endif
}
