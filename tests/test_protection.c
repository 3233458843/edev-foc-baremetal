#include "edev_foc.h"
#include "edev_foc_protection.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

static edev_status_t gate(void *ctx, bool on)
{
    *(bool *)ctx = on;
    return EDEV_OK;
}
static edev_status_t winding(void *ctx, float a, float b)
{
    (void)ctx; (void)a; (void)b;
    return EDEV_OK;
}
static const edev_foc_ops_t ops = {.gate = gate, .winding = winding};

static edev_foc_config_t settings(void)
{
    edev_foc_config_t c = {
        .dt = .001f, .topology = EDEV_FOC_STEPPER_2PH,
        .params = {.current_limit = 5}, .trip_current = 8, .bus_min = 8, .bus_max = 30,
        .protection = EDEV_FOC_PROTECTION_DEFAULT
    };
    c.protection.board_enabled = true;
    c.protection.max_gap_ms = 10;
    c.protection.max_age_ms = 20;
    c.protection.cooldown_ms = 5;
    c.protection.thermal_tau_ms = 10;
    c.protection.thermal.board_recover_c = 50;
    c.protection.thermal.board_warn_c = 60;
    c.protection.thermal.board_trip_c = 80;
    return c;
}

static edev_foc_temperatures_t board(float temp, uint32_t time)
{
    edev_foc_temperatures_t t = {.board_valid = true, .board_c = temp, .board_time_ms = time};
    return t;
}

static void thermal_trip_derate_and_cool(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    edev_foc_temperatures_t t = board(40, 0);
    edev_foc_sample_t s = {.bus_voltage = 24, .ic = NAN};
    edev_foc_status_t status;
    bool on = false;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
    (void)edev_foc_step(&motor, &s);
    assert(edev_foc_start(&motor) != EDEV_OK && !on);
    assert(edev_foc_supervise(&motor, 0, &t) == EDEV_OK);
    assert(edev_foc_step(&motor, &s) == EDEV_OK);
    assert(edev_foc_start(&motor) == EDEV_OK && on);
    assert(edev_foc_set_current(&motor, 3, 4) == EDEV_OK);
    t = board(70, 4);
    assert(edev_foc_supervise(&motor, 4, &t) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    assert(fabsf(status.ref_d - 1.5f) < .0001f && fabsf(status.ref_q - 2) < .0001f);
    t = board(40, 6);
    assert(edev_foc_supervise(&motor, 6, &t) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK && status.ref_q == 2);
    t = board(80, 7);
    assert(edev_foc_supervise(&motor, 7, &t) != EDEV_OK && !on);
    assert(edev_foc_clear_fault(&motor) != EDEV_OK);
    t = board(55, 10);
    (void)edev_foc_supervise(&motor, 10, &t);
    assert(edev_foc_clear_fault(&motor) != EDEV_OK);
    t = board(50, 12);
    (void)edev_foc_supervise(&motor, 12, &t);
    (void)edev_foc_step(&motor, &s);
    assert(edev_foc_clear_fault(&motor) != EDEV_OK);
    t = board(50, 17);
    (void)edev_foc_supervise(&motor, 17, &t);
    (void)edev_foc_step(&motor, &s);
    assert(edev_foc_clear_fault(&motor) == EDEV_OK && !on);
    assert(edev_foc_start(&motor) != EDEV_OK);
}

static void stalled_foreground_and_wrapped_sensor_age(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    edev_foc_temperatures_t t = board(40, UINT32_MAX - 5);
    edev_foc_sample_t s = {.bus_voltage = 24};
    edev_foc_status_t status;
    bool on = false;
    int n;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 2, &t) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK && status.protection.board_age_ms == 8);
    assert(edev_foc_step(&motor, &s) == EDEV_OK);
    assert(edev_foc_start(&motor) == EDEV_OK);
    for (n = 0; n < 12 && on; ++n) (void)edev_foc_step(&motor, &s);
    assert(!on && n >= 8);
}

static void stepper_dc_overload_and_persistent_heat(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    edev_foc_sample_t s = {.ia = 4, .ic = NAN, .bus_voltage = 24};
    edev_foc_status_t status;
    bool on = false;
    c.protection.board_enabled = false;
    c.protection.overload_enabled = true;
    c.protection.thermal.overload_recover_a = 1;
    c.protection.thermal.overload_warn_a = 2;
    c.protection.thermal.overload_trip_a = 3;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 0, NULL) == EDEV_OK);
    assert(edev_foc_step(&motor, &s) == EDEV_OK && edev_foc_start(&motor) == EDEV_OK);
    for (int i = 0; i < 8; ++i) assert(edev_foc_step(&motor, &s) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 8, NULL) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    assert(status.protection.thermal_load > .75f && status.protection.thermal_load < 1);
    assert(edev_foc_stop(&motor) == EDEV_OK);
    assert(edev_foc_apply_params(&motor, &c.params) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK && status.protection.thermal_load > .75f);
    assert(edev_foc_step(&motor, &s) == EDEV_OK && edev_foc_start(&motor) == EDEV_OK);
    for (int i = 0; i < 5; ++i) assert(edev_foc_step(&motor, &s) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 13, NULL) != EDEV_OK && !on);
    for (uint32_t now = 18; now <= 60; now += 5) (void)edev_foc_supervise(&motor, now, NULL);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK && status.protection.thermal_load < .1f);
}

static void expired_reading_stays_invalid_across_clock_wrap(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    edev_foc_temperatures_t t = board(35, 0);
    edev_foc_status_t status;
    bool on = false;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 0, &t) == EDEV_OK);
    (void)edev_foc_supervise(&motor, INT32_MAX, NULL);
    (void)edev_foc_supervise(&motor, UINT32_MAX - 1, NULL);
    (void)edev_foc_supervise(&motor, 2, NULL);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK && !status.protection.board_valid);
}

static void winding_and_late_service_trip(void)
{
    for (unsigned cause = 0; cause < 3; ++cause) {
        edev_foc_t motor = EDEV_FOC_INITIALIZER;
        edev_foc_config_t c = settings();
        edev_foc_sample_t s = {.bus_voltage = 24};
        edev_foc_temperatures_t t = {.winding_valid = true, .winding_c = 40};
        edev_foc_status_t status;
        uint32_t expected;
        bool on = false;
        c.protection.board_enabled = false;
        c.protection.winding_enabled = true;
        assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
        assert(edev_foc_supervise(&motor, 0, &t) == EDEV_OK);
        assert(edev_foc_step(&motor, &s) == EDEV_OK && edev_foc_start(&motor) == EDEV_OK);
        t.winding_time_ms = cause == 2 ? 11 : 1;
        if (cause == 0) {
            t.winding_c = c.protection.thermal.winding_trip_c;
            expected = EDEV_FOC_FAULT_WINDING_TEMP;
        } else if (cause == 1) {
            t.winding_c = NAN;
            expected = EDEV_FOC_FAULT_TEMPERATURE_SENSOR;
        } else {
            expected = EDEV_FOC_FAULT_SUPERVISOR;
        }
        assert(edev_foc_supervise(&motor, t.winding_time_ms, &t) == EDEV_ERR_IO && !on);
        assert(edev_foc_get_status(&motor, &status) == EDEV_OK && status.first_faults == expected);
    }
}

static void stale_channel_is_invalid_in_first_fault(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    edev_foc_temperatures_t t = board(40, 0);
    edev_foc_sample_t s = {.bus_voltage = 24};
    edev_foc_status_t status;
    bool on = false;
    c.protection.max_gap_ms = 50;
    c.protection.winding_enabled = true;
    t.winding_valid = true;
    t.winding_c = 40;
    t.winding_time_ms = 10;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 10, &t) == EDEV_OK);
    assert(edev_foc_step(&motor, &s) == EDEV_OK && edev_foc_start(&motor) == EDEV_OK);
    for (int i = 1; i < 10; ++i) assert(edev_foc_step(&motor, &s) == EDEV_OK);
    assert(on);
    (void)edev_foc_step(&motor, &s);
    assert(!on && edev_foc_get_status(&motor, &status) == EDEV_OK);
    assert(status.first_faults & EDEV_FOC_FAULT_TEMPERATURE_SENSOR);
    assert(!status.first_protection.board_valid && status.first_protection.winding_valid);
    assert(status.first_protection.board_age_ms >= 20);
}

static void reject_invalid_tuning(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    bool on = false;
    c.protection.thermal.winding_trip_c = NAN;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_ERR_INVALID_ARG);
    c = settings();
    c.protection.overload_enabled = true;
    c.protection.thermal.overload_warn_a = 1e-32f;
    c.protection.thermal.overload_trip_a = 1e-30f;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_ERR_INVALID_ARG);
    c.protection.thermal.overload_warn_a = 2;
    c.protection.thermal.overload_trip_a = 3;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_ERR_INVALID_ARG);

    c = settings();
    edev_foc_tuning_t original, next, actual;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
    assert(edev_foc_get_tuning(&motor, &original) == EDEV_OK);
    next = original;
    next.params.kp_d = 2;
    next.thermal.board_trip_c = 81;
    assert(edev_foc_apply_tuning_if(&motor, &original, &next) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_get_tuning(&motor, &actual) == EDEV_OK);
    assert(actual.version == original.version && actual.params.kp_d == 0);
    next.thermal.board_trip_c = 75;
    assert(edev_foc_apply_tuning_if(&motor, &original, &next) == EDEV_OK);
    assert(edev_foc_apply_tuning_if(&motor, &original, &original) == EDEV_ERR_CONFLICT);
    assert(edev_foc_get_tuning(&motor, &actual) == EDEV_OK);
    assert(actual.thermal.board_trip_c == 75 && actual.params.kp_d == 2);
}

static edev_status_t pwm(void *ctx, float a, float b, float c)
{
    (void)ctx; (void)a; (void)b; (void)c;
    return EDEV_OK;
}

static void alternate_phases_have_independent_heat(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    edev_foc_sample_t s = {.bus_voltage = 24};
    edev_foc_status_t status;
    const edev_foc_ops_t three_phase = {.gate = gate, .pwm = pwm};
    bool on = false;
    c.topology = EDEV_FOC_3PH;
    c.protection.board_enabled = false;
    c.protection.overload_enabled = true;
    c.protection.thermal.overload_recover_a = 1;
    c.protection.thermal.overload_warn_a = 2;
    c.protection.thermal.overload_trip_a = 3;
    assert(edev_foc_init(&motor, &c, &three_phase, &on) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 0, NULL) == EDEV_OK);
    for (int i = 0; i < 9; ++i) {
        s.ia = i % 3 == 0 ? 4 : 0;
        s.ib = i % 3 == 1 ? 4 : 0;
        s.ic = i % 3 == 2 ? 4 : 0;
        assert(edev_foc_step(&motor, &s) == EDEV_OK);
    }
    assert(edev_foc_supervise(&motor, 9, NULL) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    assert(status.protection.thermal_load > .34f && status.protection.thermal_load < .36f);
    s.ic = FLT_MAX;
    assert(edev_foc_step(&motor, &s) == EDEV_ERR_IO);
    (void)edev_foc_supervise(&motor, 10, NULL);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    assert(isfinite(status.protection.thermal_load) && status.protection.thermal_load > 1);
    s.ic = 0;
    (void)edev_foc_step(&motor, &s);
    (void)edev_foc_supervise(&motor, 11, NULL);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK && status.protection.thermal_load > 1);
}

static void long_time_constants_still_cool_at_short_service_intervals(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    edev_foc_sample_t s = {.ia = 4, .bus_voltage = 24};
    edev_foc_status_t hot, cool;
    bool on = false;
    c.protection.board_enabled = false;
    c.protection.overload_enabled = true;
    c.protection.max_gap_ms = 1000000;
    c.protection.thermal_tau_ms = 1000000000;
    c.protection.thermal.overload_recover_a = 1;
    c.protection.thermal.overload_warn_a = 2;
    c.protection.thermal.overload_trip_a = 3;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 0, NULL) == EDEV_OK);
    assert(edev_foc_step(&motor, &s) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 1000000, NULL) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &hot) == EDEV_OK && hot.protection.thermal_load > 0);
    for (uint32_t n = 1; n <= 1024; ++n)
        assert(edev_foc_supervise(&motor, 1000000 + n, NULL) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &cool) == EDEV_OK);
    assert(cool.protection.thermal_load < hot.protection.thermal_load);
}

static void small_sustained_overload_crosses_trip(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t c = settings();
    edev_foc_sample_t s = {.ia = 3, .bus_voltage = 24};
    edev_foc_status_t status;
    bool on = false;
    c.protection.board_enabled = false;
    c.protection.overload_enabled = true;
    c.protection.thermal_tau_ms = 600000;
    c.protection.max_gap_ms = 9600000;
    c.protection.thermal.overload_recover_a = 1;
    c.protection.thermal.overload_warn_a = 2;
    c.protection.thermal.overload_trip_a = 3;
    assert(edev_foc_init(&motor, &c, &ops, &on) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 0, NULL) == EDEV_OK);
    assert(edev_foc_step(&motor, &s) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 9600000, NULL) == EDEV_OK);
    assert(edev_foc_start(&motor) == EDEV_OK);
    s.ia = 3.01f;
    for (uint32_t n = 1; n <= 20 && on; ++n) {
        assert(edev_foc_step(&motor, &s) == EDEV_OK);
        (void)edev_foc_supervise(&motor, 9600000 + n, NULL);
    }
    assert(!on && edev_foc_get_status(&motor, &status) == EDEV_OK);
    assert(status.first_faults == EDEV_FOC_FAULT_OVERLOAD);
}

int main(void)
{
    small_sustained_overload_crosses_trip();
    long_time_constants_still_cool_at_short_service_intervals();
    stale_channel_is_invalid_in_first_fault();
    winding_and_late_service_trip();
    expired_reading_stays_invalid_across_clock_wrap();
    reject_invalid_tuning();
    alternate_phases_have_independent_heat();
    thermal_trip_derate_and_cool();
    stalled_foreground_and_wrapped_sensor_age();
    stepper_dc_overload_and_persistent_heat();
    puts("PASS thermal limits, stale supervision, hysteresis, cooldown and winding heating");
    return 0;
}
