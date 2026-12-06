#include "edev_foc.h"
#ifdef NDEBUG
#undef NDEBUG /* API checks must execute even with a release-mode host compiler. */
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    unsigned gates, pwms;
    bool enabled;
    edev_status_t gate_on_error, gate_off_error, pwm_error;
    float a, b, c;
} fake_t;
static edev_status_t gate(void *ctx, bool on)
{
    fake_t *f = ctx;
    edev_status_t rc = on ? f->gate_on_error : f->gate_off_error;
    ++f->gates;
    if (!rc) f->enabled = on;
    return rc;
}
static edev_status_t pwm(void *ctx, float a, float b, float c)
{
    fake_t *f = ctx;
    ++f->pwms;
    if (f->pwm_error) return f->pwm_error;
    f->a = a; f->b = b; f->c = c;
    return EDEV_OK;
}
static const edev_foc_ops_t ops = {.gate = gate, .pwm = pwm};
static edev_foc_config_t config(void)
{
    edev_foc_config_t c = {
        .dt = 0.00005f, .params = {2, 50, 2, 50, 5}, .trip_current = 10,
        .bus_min = 8, .bus_max = 60, .duty_margin = 0.03f
    };
    return c;
}
static edev_foc_sample_t sample(void)
{
    edev_foc_sample_t s = {.bus_voltage = 24};
    return s;
}
static edev_status_t start_with_feedback(edev_foc_t *motor)
{
    edev_foc_sample_t healthy = sample();
    assert(edev_foc_step(motor, &healthy) == EDEV_OK);
    return edev_foc_start(motor);
}
static void lifecycle(void)
{
    edev_foc_t d = EDEV_FOC_INITIALIZER;
    fake_t f = {0};
    edev_foc_config_t c = config();
    edev_foc_status_t out, before;
    unsigned calls;
    memset(&out, 0x5a, sizeof(out)); before = out;
    assert(edev_foc_init(NULL, &c, &ops, &f) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_init(&d, NULL, &ops, &f) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_start(NULL) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_stop(NULL) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_deinit(NULL) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_clear_fault(NULL) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_set_current(NULL, 0, 0) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_step(NULL, NULL) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_stop(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_clear_fault(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_get_status(NULL, &out) == EDEV_ERR_INVALID_ARG);
    assert(memcmp(&out, &before, sizeof(out)) == 0);
    assert(edev_foc_get_status(&d, NULL) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_deinit(&d) == EDEV_OK);
    c.dt = NAN;
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_ERR_INVALID_ARG);
    assert(f.gates == 0);
    c = config();
    assert(edev_foc_init(&d, &c, NULL, &f) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
    c.params.current_limit = 99;
    assert(d.config.params.current_limit == 5);
    calls = f.gates;
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_ERR_INVALID_STATE);
    assert(f.gates == calls);
    assert(edev_foc_set_current(&d, 4, 4) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_set_current(&d, NAN, 0) == EDEV_ERR_INVALID_ARG);
    assert(start_with_feedback(&d) == EDEV_OK && f.enabled);
    assert(edev_foc_start(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_stop(&d) == EDEV_OK && !f.enabled);
    assert(edev_foc_deinit(&d) == EDEV_OK);
    calls = f.gates;
    assert(edev_foc_deinit(&d) == EDEV_OK && f.gates == calls);
    c = config();
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
    assert(edev_foc_deinit(&d) == EDEV_OK);
}
static void recovery(void)
{
    edev_foc_t d = EDEV_FOC_INITIALIZER;
    fake_t f = {0};
    edev_foc_config_t c = config();
    edev_foc_sample_t s = sample();
    edev_foc_status_t status;
    f.gate_off_error = EDEV_ERR_IO;
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_ERR_IO);
    assert(d.state == EDEV_FOC_CLEANUP && d.ctx == &f);
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_start(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_deinit(&d) == EDEV_ERR_IO && d.ctx == &f);
    f.gate_off_error = EDEV_OK;
    assert(edev_foc_deinit(&d) == EDEV_OK && d.ctx == NULL);
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
    f.pwm_error = EDEV_ERR_IO;
    assert(start_with_feedback(&d) == EDEV_ERR_IO && !f.enabled);
    assert(d.state == EDEV_FOC_FAULT);
    f.pwm_error = EDEV_OK;
    assert(edev_foc_clear_fault(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_step(&d, &s) == EDEV_OK && !f.enabled);
    assert(edev_foc_clear_fault(&d) == EDEV_OK);
    assert(edev_foc_start(&d) == EDEV_ERR_INVALID_STATE);
    f.gate_on_error = EDEV_ERR_BUSY;
    assert(start_with_feedback(&d) == EDEV_ERR_BUSY);
    assert(d.state == EDEV_FOC_FAULT && !f.enabled);
    f.gate_on_error = EDEV_OK;
    assert(edev_foc_clear_fault(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_step(&d, &s) == EDEV_OK && !f.enabled);
    assert(edev_foc_clear_fault(&d) == EDEV_OK);
    assert(edev_foc_start(&d) == EDEV_ERR_INVALID_STATE);
    assert(start_with_feedback(&d) == EDEV_OK);
    f.pwm_error = EDEV_ERR_TIMEOUT;
    f.gate_off_error = EDEV_ERR_IO;
    assert(edev_foc_step(&d, &s) == EDEV_ERR_TIMEOUT);
    assert(edev_foc_get_status(&d, &status) == EDEV_OK);
    assert(status.state == EDEV_FOC_CLEANUP);
    assert(status.last_error == EDEV_ERR_TIMEOUT && status.cleanup_error == EDEV_ERR_IO);
    assert(edev_foc_set_current(&d, 0, 1) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_clear_fault(&d) == EDEV_ERR_INVALID_STATE);
    assert(status.first_gate_off_attempted && status.first_gate_off_error == EDEV_ERR_IO);
    f.gate_off_error = f.pwm_error = EDEV_OK;
    assert(edev_foc_stop(&d) == EDEV_OK && d.state == EDEV_FOC_FAULT);
    assert(edev_foc_get_status(&d, &status) == EDEV_OK && status.gate_off_confirmed);
    assert(status.first_gate_off_error == EDEV_ERR_IO && status.cleanup_error == EDEV_OK);
    assert(edev_foc_clear_fault(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_step(&d, &s) == EDEV_OK && !f.enabled);
    assert(edev_foc_clear_fault(&d) == EDEV_OK);
    assert(edev_foc_start(&d) == EDEV_ERR_INVALID_STATE);
    assert(start_with_feedback(&d) == EDEV_OK);
    assert(edev_foc_step(&d, NULL) == EDEV_ERR_INVALID_ARG && !f.enabled);
    assert(edev_foc_clear_fault(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_step(&d, &s) == EDEV_OK && !f.enabled);
    assert(edev_foc_clear_fault(&d) == EDEV_OK);
    assert(edev_foc_start(&d) == EDEV_ERR_INVALID_STATE);
    assert(start_with_feedback(&d) == EDEV_OK);
    s.ia = c.trip_current;
    assert(edev_foc_step(&d, &s) == EDEV_ERR_IO && !f.enabled);
    assert(edev_foc_deinit(&d) == EDEV_OK);
}
static void control(void)
{
    edev_foc_t d = EDEV_FOC_INITIALIZER;
    fake_t f = {0};
    edev_foc_config_t c = config();
    edev_foc_sample_t s = sample();
    edev_foc_status_t out;
    int i;
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
    assert(start_with_feedback(&d) == EDEV_OK);
    assert(edev_foc_step(&d, &s) == EDEV_OK);
    assert(fabsf(f.a - 0.5f) < 1e-6f && fabsf(f.b - f.c) < 1e-6f);
    /* Known current vector: alpha=2, beta=0 at angle=pi/2 => id=0, iq=-2. */
    s.ia = 2; s.ib = s.ic = -1; s.electrical_angle = 1.57079632679f;
    assert(edev_foc_step(&d, &s) == EDEV_OK);
    assert(edev_foc_get_status(&d, &out) == EDEV_OK);
    assert(fabsf(out.id) < 1e-5f && fabsf(out.iq + 2) < 1e-5f);
    s = sample();
    assert(edev_foc_set_current(&d, 0, 1) == EDEV_OK);
    assert(edev_foc_step(&d, &s) == EDEV_OK && f.b > f.c);
    assert(edev_foc_set_current(&d, 0, 5) == EDEV_OK);
    for (i = 0; i < 20000; ++i) {
        s.electrical_angle = (float)(i % 628) * 0.01f;
        assert(edev_foc_step(&d, &s) == EDEV_OK);
        assert(isfinite(f.a) && isfinite(f.b) && isfinite(f.c));
        assert(f.a >= c.duty_margin && f.a <= 1-c.duty_margin);
        assert(f.b >= c.duty_margin && f.b <= 1-c.duty_margin);
        assert(f.c >= c.duty_margin && f.c <= 1-c.duty_margin);
    }
    assert(fabsf(d.integral_q) <= 24 * 0.577351f);
    s.hardware_fault = true;
    assert(edev_foc_step(&d, &s) == EDEV_ERR_IO && !f.enabled);
    assert(edev_foc_deinit(&d) == EDEV_OK);
}
static void protection(void)
{
    int i;
    for (i = 0; i < 8; ++i) {
        edev_foc_t d = EDEV_FOC_INITIALIZER;
        fake_t f = {0};
        edev_foc_config_t c = config();
        edev_foc_sample_t s = sample();
        edev_status_t expected = EDEV_ERR_IO;
        assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
        assert(start_with_feedback(&d) == EDEV_OK);
        switch (i) {
        case 0: s.bus_voltage = c.bus_min - 1; break;
        case 1: s.bus_voltage = c.bus_max + 1; break;
        case 2: s.ib = -c.trip_current; break;
        case 3: s.ic = c.trip_current; break;
        case 4: s.ia = NAN; expected = EDEV_ERR_INVALID_ARG; break;
        case 5: s.bus_voltage = INFINITY; expected = EDEV_ERR_INVALID_ARG; break;
        case 6: s.electrical_angle = 7; expected = EDEV_ERR_INVALID_ARG; break;
        default: s.hardware_fault = true; break;
        }
        assert(edev_foc_step(&d, &s) == expected && !f.enabled);
        assert(d.state == EDEV_FOC_FAULT);
        assert(edev_foc_start(&d) == EDEV_ERR_INVALID_STATE);
        assert(edev_foc_deinit(&d) == EDEV_OK);
    }
}
static void diagnostic_episode(void)
{
    edev_foc_t d = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = config();
    edev_foc_sample_t s = sample();
    fake_t f = {0};
    edev_foc_status_t status;
    const uint32_t first = EDEV_FOC_FAULT_PHASE_B | EDEV_FOC_FAULT_BUS_UV | EDEV_FOC_FAULT_HARDWARE;
    c.bus_hysteresis = 2;
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
    assert(start_with_feedback(&d) == EDEV_OK);
    s.ib = -10; s.bus_voltage = 7; s.hardware_fault = true;
    assert(edev_foc_step(&d, &s) == EDEV_ERR_IO && !f.enabled);
    assert(edev_foc_get_status(&d, &status) == EDEV_OK);
    assert(status.first_faults == first && status.active_faults == first && status.seen_faults == first);
    assert(status.first_sample_valid && status.first_sample.ib == -10 && status.gate_off_confirmed);
    s.ib = NAN; s.bus_voltage = NAN;
    assert(edev_foc_step(&d, &s) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_get_status(&d, &status) == EDEV_OK);
    assert(status.active_faults == (first | EDEV_FOC_FAULT_SAMPLE));
    s = sample(); s.bus_voltage = 9; s.ic = 10;
    assert(edev_foc_report_fault(&d, EDEV_FOC_FAULT_HARDWARE) == EDEV_ERR_IO);
    assert(edev_foc_step(&d, &s) == EDEV_ERR_IO);
    assert(edev_foc_get_status(&d, &status) == EDEV_OK);
    assert(status.active_faults == (EDEV_FOC_FAULT_BUS_UV | EDEV_FOC_FAULT_PHASE_C | EDEV_FOC_FAULT_HARDWARE));
    assert(status.seen_faults == (first | EDEV_FOC_FAULT_PHASE_C | EDEV_FOC_FAULT_SAMPLE) && status.first_sample.ib == -10);
    s.ic = 0; s.bus_voltage = 10;
    assert(edev_foc_step(&d, &s) == EDEV_ERR_IO);
    assert(edev_foc_report_fault(&d, 0) == EDEV_OK);
    assert(edev_foc_clear_fault(&d) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_step(&d, &s) == EDEV_OK && f.pwms == 1);
    assert(edev_foc_clear_fault(&d) == EDEV_OK);
    assert(edev_foc_get_status(&d, &status) == EDEV_OK && status.first_faults == first);
    assert(edev_foc_start(&d) == EDEV_ERR_INVALID_STATE);
    assert(start_with_feedback(&d) == EDEV_OK);
    assert(edev_foc_report_fault(&d, EDEV_FOC_FAULT_SAMPLE_TIMEOUT) == EDEV_ERR_IO && !f.enabled);
    assert(edev_foc_get_status(&d, &status) == EDEV_OK);
    assert(status.first_faults == EDEV_FOC_FAULT_SAMPLE_TIMEOUT && !status.first_sample_valid);
    assert(edev_foc_deinit(&d) == EDEV_OK);
}

static void tuning_envelope(void)
{
    edev_foc_t d = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = config();
    edev_foc_tuning_t base, next, actual;
    fake_t f = {0};
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
    assert(edev_foc_get_tuning(&d, &base) == EDEV_OK);
    next = base;
    next.bus_min = 6;
    next.params.kp_d = 10;
    assert(edev_foc_apply_tuning_if(&d, &base, &next) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_get_tuning(&d, &actual) == EDEV_OK && actual.params.kp_d == 2);
    next.bus_min = 12;
    next.bus_hysteresis = 25;
    assert(edev_foc_apply_tuning_if(&d, &base, &next) == EDEV_ERR_INVALID_ARG);
    next.bus_hysteresis = 2;
    next.trip_current = 8;
    assert(edev_foc_apply_tuning_if(&d, &base, &next) == EDEV_OK);
    assert(edev_foc_apply_tuning_if(&d, &base, &next) == EDEV_ERR_CONFLICT);
    assert(edev_foc_get_tuning(&d, &actual) == EDEV_OK && actual.params.kp_d == 10 && actual.trip_current == 8);
    assert(edev_foc_deinit(&d) == EDEV_OK);
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
    assert(edev_foc_apply_tuning_if(&d, &base, &next) == EDEV_ERR_CONFLICT);
    assert(edev_foc_get_tuning(&d, &actual) == EDEV_OK && actual.params.kp_d == 2 && actual.trip_current == 10);
    assert(edev_foc_deinit(&d) == EDEV_OK);
    assert(edev_foc_init(&d, &d.config, &ops, &f) == EDEV_OK);
    assert(edev_foc_get_tuning(&d, &actual) == EDEV_OK && actual.trip_current == 10);
    assert(edev_foc_deinit(&d) == EDEV_OK);
    c.max_current_limit = 3;
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_ERR_INVALID_ARG);
    c.params.current_limit = 2;
    assert(edev_foc_init(&d, &c, &ops, &f) == EDEV_OK);
    assert(edev_foc_get_tuning(&d, &base) == EDEV_OK);
    next = base;
    next.params.current_limit = 3.1f;
    assert(edev_foc_apply_params(&d, &next.params) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_apply_tuning_if(&d, &base, &next) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_get_tuning(&d, &actual) == EDEV_OK && actual.params.current_limit == 2);
    next.params.current_limit = 3;
    assert(edev_foc_apply_tuning_if(&d, &base, &next) == EDEV_OK);
    assert(edev_foc_deinit(&d) == EDEV_OK);
}
int main(void)
{
    lifecycle(); recovery(); control(); protection(); diagnostic_episode(); tuning_envelope();
    puts("PASS: lifecycle, copied config, output preservation, cleanup retry, faults, transforms, duty sweep");
    return 0;
}
