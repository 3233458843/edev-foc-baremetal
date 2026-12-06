/* Executable board-port example. The fields model hardware registers on a host.
 * Use a physical break input and independent timer on the target; see docs/protection.md.
 * All software access to the axis in this single-context example is serialized. */
#include "edev_foc.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>

/* Illustration only: 100 us control period, 250 us independently enforced deadline. */
#define BOARD_CONTROL_TIMEOUT_US UINT32_C(250)

typedef struct {
    bool inhibit, feedback_fresh, neutral_active;
    uint32_t break_sources;
    uint32_t now_us, last_commit_us, sample_us;
    bool watchdog_armed;
    float compare[3];
} board_t;

static edev_status_t gate(void *ctx, bool on)
{
    board_t *b = ctx;
    if (on && (b->break_sources || !b->feedback_fresh || !b->neutral_active ||
               b->now_us - b->sample_us >= BOARD_CONTROL_TIMEOUT_US))
        return EDEV_ERR_IO;
    b->inhibit = !on;
    b->watchdog_armed = on;
    if (on) b->last_commit_us = b->now_us; /* Arm before returning from enable. */
    return EDEV_OK;
}

#if defined(EXAMPLE_SINGLE_HALL)
/* Model a simultaneous update. On silicon use interlocked outputs and hardware dead time. */
static edev_status_t bridge(void *ctx, int polarity, float duty)
{
    board_t *board = ctx;
    board->compare[0] = polarity > 0 ? duty : 0;
    board->compare[1] = polarity < 0 ? duty : 0;
    board->neutral_active = duty == 0;
    return EDEV_OK;
}
static const edev_foc_ops_t port = {.gate = gate, .bridge = bridge};
#elif defined(EXAMPLE_STEPPER)
static edev_status_t winding(void *ctx, float a, float b)
{
    board_t *board = ctx;
    board->compare[0] = a;
    board->compare[1] = b;
    board->neutral_active = a == 0 && b == 0;
    return EDEV_OK;
}
static const edev_foc_ops_t port = {.gate = gate, .winding = winding};
#else
static edev_status_t pwm(void *ctx, float a, float b, float c)
{
    board_t *board = ctx;
    board->compare[0] = a;
    board->compare[1] = b;
    board->compare[2] = c;
    board->neutral_active = a == 0.5f && b == 0.5f && c == 0.5f;
    return EDEV_OK;
}
static const edev_foc_ops_t port = {.gate = gate, .pwm = pwm};
#endif

/* The hardware timer runs even if the ADC/CPU stops. Model its expiry separately. */
static void advance_timer(board_t *board, uint32_t elapsed_us)
{
    board->now_us += elapsed_us;
    if (board->watchdog_armed &&
        board->now_us - board->last_commit_us >= BOARD_CONTROL_TIMEOUT_US) {
        board->inhibit = true;
        board->break_sources |= EDEV_FOC_FAULT_SAMPLE_TIMEOUT;
        board->feedback_fresh = false;
    }
}

int main(void)
{
    board_t board = {.inhibit = true};
    edev_foc_t axis = EDEV_FOC_INITIALIZER;
    const edev_foc_config_t cfg = {
#if defined(EXAMPLE_SINGLE_HALL)
        .topology = EDEV_FOC_SINGLE_HALL,
        .hall = {.debounce_ticks = 1, .startup_timeout_ticks = 1000,
                 .run_timeout_ticks = 500, .ramp_a_per_s = 100},
#elif defined(EXAMPLE_STEPPER)
        .topology = EDEV_FOC_STEPPER_2PH,
#else
        .topology = EDEV_FOC_3PH,
#endif
        .dt = 0.0001f, .params = {.kp_d = 1, .kp_q = 1, .current_limit = 1},
        .trip_current = 3, .bus_min = 9, .bus_max = 30, .duty_margin = 0.04f
    };
    edev_foc_sample_t frame = {.bus_voltage = 24};
#ifdef EXAMPLE_SINGLE_HALL
    frame.hall_valid = true;
    frame.hall_level = true;
#endif
    assert(edev_foc_init(&axis, &cfg, &port, &board) == EDEV_OK);
    assert(edev_foc_step(&axis, &frame) == EDEV_OK);
    board.feedback_fresh = true;
    board.sample_us = board.now_us;
    advance_timer(&board, BOARD_CONTROL_TIMEOUT_US);
    assert(edev_foc_start(&axis) == EDEV_ERR_IO && board.inhibit);
    assert(edev_foc_step(&axis, &frame) == EDEV_OK);
    assert(edev_foc_clear_fault(&axis) == EDEV_OK);
    assert(edev_foc_step(&axis, &frame) == EDEV_OK);
    board.feedback_fresh = true;
    board.sample_us = board.now_us;
    assert(edev_foc_start(&axis) == EDEV_OK);
#ifdef EXAMPLE_SINGLE_HALL
    assert(edev_foc_set_winding_current(&axis, 0.5f) == EDEV_OK);
    assert(edev_foc_step(&axis, &frame) == EDEV_OK);
    assert(board.compare[0] > 0 && board.compare[1] == 0);
    frame.hall_level = false;
#else
    assert(edev_foc_set_current(&axis, 0, 0.5f) == EDEV_OK);
#endif
    assert(edev_foc_step(&axis, &frame) == EDEV_OK);
#ifdef EXAMPLE_SINGLE_HALL
    assert(board.compare[0] == 0 && board.compare[1] > 0);
#endif
    /* A real watchdog is rearmed after successful RUNNING output commit. Stop ADC.
     * Hardware asserts inhibit without waiting for step() or for this report. */
    board.last_commit_us = board.now_us;
    advance_timer(&board, BOARD_CONTROL_TIMEOUT_US - 1);
    assert(!board.inhibit);
    advance_timer(&board, 1);
    assert(board.inhibit && board.break_sources == EDEV_FOC_FAULT_SAMPLE_TIMEOUT);
    (void)edev_foc_report_fault(&axis, board.break_sources);
    assert(axis.state == EDEV_FOC_FAULT && board.inhibit);
    assert(edev_foc_clear_fault(&axis) == EDEV_ERR_INVALID_STATE);
    /* Resume ADC with the software gate OFF, release hardware latch under inhibit
     * after its cause is gone, and publish the complete current external mask. */
    board.break_sources = 0;
    (void)edev_foc_report_fault(&axis, board.break_sources);
    assert(edev_foc_step(&axis, &frame) == EDEV_OK);
    assert(edev_foc_clear_fault(&axis) == EDEV_OK && board.inhibit);
    assert(edev_foc_start(&axis) == EDEV_ERR_INVALID_STATE);
    return edev_foc_deinit(&axis) == EDEV_OK ? 0 : 1;
}
