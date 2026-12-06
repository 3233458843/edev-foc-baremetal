/* PY32F002BF15P, TSSOP20. ASCII over USART1: s=start, x=stop, c=clear, ?=status. */
#include "board.h"
#include <stddef.h>

static edev_foc_t axis = EDEV_FOC_INITIALIZER;
static volatile uint32_t ticks_ms, last_commit_ms;
static volatile bool monitoring, sample_timeout;

static edev_foc_temperatures_t pending_temps;
static volatile bool supervision_pending;

static const edev_foc_config_t motor_cfg = {
    .dt = 1.0f / BOARD_PWM_HZ, .topology = EDEV_FOC_SINGLE_HALL,
    .hall = {.debounce_ticks = 2, .startup_timeout_ticks = BOARD_PWM_HZ / 2,
             .run_timeout_ticks = BOARD_PWM_HZ / 4, .ramp_a_per_s = 1.0f,
             .invert = BOARD_HALL_INVERT},
    .params = {.kp_q = 1.0f, .ki_q = 10.0f, .current_limit = BOARD_MAX_COMMAND_A},
    .max_current_limit = BOARD_MAX_COMMAND_A, .trip_current = BOARD_TRIP_CURRENT_A,
    .bus_min = BOARD_BUS_MIN_V, .bus_max = BOARD_BUS_MAX_V, .bus_hysteresis = 0.5f,
    .duty_margin = 0.05f,
    .protection = {
        .board_enabled = true, .winding_enabled = BOARD_WINDING_NTC, .overload_enabled = true,
        .thermal = {.board_recover_c = 55, .board_warn_c = 60, .board_trip_c = 80,
                    .winding_recover_c = 60, .winding_warn_c = 70, .winding_trip_c = 90,
                    .overload_recover_a = 0.25f, .overload_warn_a = 0.40f, .overload_trip_a = 0.60f},
        .thermal_tau_ms = 10000, .max_age_ms = 50, .max_gap_ms = 40, .cooldown_ms = 500
    }
};

uint32_t board_millis(void) { return ticks_ms; }

void SysTick_Handler(void)
{
    ++ticks_ms;
    if (monitoring && ticks_ms - last_commit_ms >= BOARD_SAMPLE_TIMEOUT_MS) {
        board_inhibit();
        sample_timeout = true;
        monitoring = false;
    }
}

/* Same preemption priority as SysTick. Foreground operations serialize with both. */
void app_sample(const edev_foc_sample_t *frame)
{
    if (sample_timeout)
        (void)edev_foc_report_fault(&axis, EDEV_FOC_FAULT_SAMPLE_TIMEOUT);
    edev_status_t rc = edev_foc_step(&axis, frame);
    if (rc == EDEV_OK && axis.state == EDEV_FOC_RUNNING) last_commit_ms = ticks_ms;
    if (supervision_pending) {
        supervision_pending = false;
        (void)edev_foc_supervise(&axis, ticks_ms, &pending_temps);
    }
    if (axis.state != EDEV_FOC_RUNNING) monitoring = false;
}

static void serial_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN;
    RCC->APBENR2 |= RCC_APBENR2_USART1EN;
    (void)RCC->APBENR2;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(15u << 12)) | (1u << 12); /* PA3 TX AF1 */
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(15u << 20)) | (1u << 20); /* PB5 RX AF1 */
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 6)) | (2u << 6);
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 10)) | (2u << 10);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3u << 10)) | (1u << 10);
    USART1->BRR = (BOARD_TIMER_HZ + 57600u) / 115200u;
    USART1->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE;
}

static void send_text(const char *str)
{
    while (*str) {
        if (!(USART1->SR & USART_SR_TXE)) continue;
        USART1->DR = (unsigned char)*str++;
    }
}

static void send_mask(uint32_t value)
{
    char buf[9] = {0};
    for (unsigned i = 8; i > 0; --i) {
        buf[i-1] = "0123456789ABCDEF"[value & 15u];
        value >>= 4;
    }
    send_text(buf);
}

static uint32_t lock_motor(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    return key;
}

static void show_status(void)
{
    static const char *const names[] = {"OFF","READY","RUNNING","FAULT","CLEANUP"};
    uint32_t key = lock_motor();
    edev_foc_status_t status;
    (void)edev_foc_get_status(&axis, &status);
    __set_PRIMASK(key);
    send_text(names[status.state]);
    send_text(" first="); send_mask(status.first_faults);
    send_text(" active="); send_mask(status.active_faults);
    send_text("\r\n");
}

static edev_status_t command(char ch)
{
    edev_status_t rc;
    uint32_t key = lock_motor();
    if (sample_timeout) (void)edev_foc_report_fault(&axis, EDEV_FOC_FAULT_SAMPLE_TIMEOUT);
    if (ch == 's') {
        rc = sample_timeout ? EDEV_ERR_INVALID_STATE : edev_foc_start(&axis);
        if (rc == EDEV_OK) {
            last_commit_ms = ticks_ms;
            monitoring = true;
            rc = edev_foc_set_winding_current(&axis, BOARD_RUN_CURRENT_A);
            if (rc != EDEV_OK) {
                monitoring = false;
                (void)edev_foc_stop(&axis);
            }
        }
    } else if (ch == 'x') {
        monitoring = false;
        rc = edev_foc_stop(&axis);
    } else {
        /* Release a hardware latch only under inhibit; never enable here. */
        rc = EDEV_ERR_INVALID_STATE;
        if ((axis.state == EDEV_FOC_FAULT || axis.state == EDEV_FOC_READY) &&
            board_sample_fresh() && board_rearm_break()) {
            sample_timeout = false;
            (void)edev_foc_report_fault(&axis, 0);
            rc = axis.state == EDEV_FOC_FAULT ? edev_foc_clear_fault(&axis) : EDEV_OK;
        }
    }
    __set_PRIMASK(key);
    return rc;
}

static void halt_inhibited(void)
{
    board_inhibit();
    for (;;) __WFI();
}

int main(void)
{
    SystemCoreClockUpdate();
    if (SystemCoreClock != BOARD_TIMER_HZ || !board_bridge_init()) halt_inhibited();
    if (SysTick_Config(BOARD_TIMER_HZ / 1000u)) halt_inhibited();
    NVIC_SetPriority(SysTick_IRQn, 1);
    serial_init();
    if (edev_foc_init(&axis, &motor_cfg, &board_ops, NULL) != EDEV_OK || !board_adc_start()) {
        send_text("INIT FAILED\r\n");
        halt_inhibited();
    }

    /* LSI independent watchdog. A hung CPU resets the MCU; PA5 has an external pulldown. */
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 2u;
    IWDG->RLR = 200u; /* ~100 ms at nominal 32 kHz LSI / 16 */
    while (IWDG->SR != 0) { }
    IWDG->KR = 0xAAAAu;

    send_text("s=start x=stop c=clear ?=status\r\n");
    uint32_t last_supervision = ticks_ms;
    for (;;) {
        const uint32_t now = ticks_ms;
        if (now - last_supervision >= 10u) {
            edev_foc_temperatures_t temps;
            board_temperatures(&temps);
            uint32_t key = lock_motor();
            pending_temps = temps;
            supervision_pending = true;
            if (sample_timeout) (void)edev_foc_report_fault(&axis, EDEV_FOC_FAULT_SAMPLE_TIMEOUT);
            if (axis.state != EDEV_FOC_RUNNING) monitoring = false;
            __set_PRIMASK(key);
            last_supervision = now;
            IWDG->KR = 0xAAAAu;
        }
        uint32_t sr = USART1->SR;
        if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
            char ch = (char)USART1->DR; /* SR/DR sequence acknowledges error flags. */
            if (sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) continue;
            if (ch == '?') show_status();
            if (ch == 's' || ch == 'x' || ch == 'c')
                send_text(command(ch) == EDEV_OK ? "OK\r\n" : "REJECTED\r\n");
        }
        __WFI();
    }
}
