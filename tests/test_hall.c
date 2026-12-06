#include "edev_foc.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>

typedef struct {
    bool enabled;
    int polarity;
    float duty;
    unsigned writes;
    edev_status_t write_error;
} port_t;

static edev_status_t gate(void *ctx, bool on)
{
    port_t *port = ctx;
    if (on) {
        assert(port->writes && port->polarity == 0 && port->duty == 0);
    }
    port->enabled = on;
    return EDEV_OK;
}

static edev_status_t bridge(void *ctx, int polarity, float duty)
{
    port_t *port = ctx;
    ++port->writes;
    if (port->write_error != EDEV_OK) return port->write_error;
    port->polarity = polarity;
    port->duty = duty;
    return EDEV_OK;
}

static const edev_foc_ops_t ops = {.gate = gate, .bridge = bridge};
static const edev_foc_sample_t high_hall = {
    .ia = 0, .ib = NAN, .ic = NAN, .electrical_angle = NAN,
    .bus_voltage = 20, .hall_valid = true, .hall_level = true
};

static edev_foc_config_t settings(void)
{
    edev_foc_config_t config = {
        .dt = .001f, .topology = EDEV_FOC_SINGLE_HALL,
        .params = {.current_limit = 4, .kp_q = 2}, .trip_current = 6,
        .duty_margin = .05f, .bus_min = 8, .bus_max = 30,
        .protection = EDEV_FOC_PROTECTION_DEFAULT,
        .hall = {.debounce_ticks = 1, .ramp_a_per_s = 1000,
                 .startup_timeout_ticks = 10, .run_timeout_ticks = 6}
    };
    return config;
}

static void start(edev_foc_t *motor, port_t *port, const edev_foc_config_t *config)
{
    assert(edev_foc_init(motor, config, &ops, port) == EDEV_OK);
    assert(edev_foc_start(motor) == EDEV_ERR_INVALID_STATE);
    for (uint32_t i = 0; i < config->hall.debounce_ticks; ++i) {
        assert(edev_foc_step(motor, &high_hall) == EDEV_OK && !port->writes);
        if (i + 1 < config->hall.debounce_ticks)
            assert(edev_foc_start(motor) == EDEV_ERR_INVALID_STATE);
    }
    assert(edev_foc_start(motor) == EDEV_OK && port->enabled);
}

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < .00001f);
}

static void requires_bridge_and_bounded_hall_timing(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t config = settings();
    const edev_foc_ops_t missing_bridge = {.gate = gate};
    port_t port = {0};
    assert(edev_foc_init(&motor, &config, &missing_bridge, &port) == EDEV_ERR_UNSUPPORTED);
    config.hall.debounce_ticks = 0;
    assert(edev_foc_init(&motor, &config, &ops, &port) == EDEV_ERR_INVALID_ARG);
    config = settings();
    config.hall.startup_timeout_ticks = 0;
    assert(edev_foc_init(&motor, &config, &ops, &port) == EDEV_ERR_INVALID_ARG);
    config = settings();
    config.hall.run_timeout_ticks = 0;
    assert(edev_foc_init(&motor, &config, &ops, &port) == EDEV_ERR_INVALID_ARG);
    config = settings();
    config.hall.ramp_a_per_s = NAN;
    assert(edev_foc_init(&motor, &config, &ops, &port) == EDEV_ERR_INVALID_ARG);
}

static void ramp_and_commutation(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t config = settings();
    edev_foc_sample_t sample = high_hall;
    edev_foc_status_t status;
    port_t port = {0};
    start(&motor, &port, &config);
    assert(edev_foc_set_winding_current(&motor, 3) == EDEV_OK);
    assert(edev_foc_set_current(&motor, 0, 4) == EDEV_ERR_UNSUPPORTED);
    assert(edev_foc_set_winding_current(&motor, -1) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_set_winding_current(&motor, 4.01f) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_set_winding_current(&motor, NAN) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK && port.polarity == 1);
    near(port.duty, .1f); /* 1 A ramp step, 2 V/A, 20 V bus. */
    sample.hall_level = false;
    sample.ia = -.5f;
    assert(edev_foc_step(&motor, &sample) == EDEV_OK && port.polarity == -1);
    near(port.duty, .15f);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    near(status.winding_current, -.5f);
    near(status.winding_target, 2);
    near(status.requested_q, 3);
    near(status.bridge_duty, port.duty);
    assert(status.bridge_polarity == -1 && status.hall_edges == 1);
    sample.ia = .5f; /* Residual current still flows against the new polarity. */
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    near(port.duty, .35f);
}

static void zero_command_clears_integral_and_disarms_edge_timeout(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t config = settings();
    edev_foc_sample_t sample = high_hall;
    port_t port = {0};
    config.params.kp_q = 0;
    config.params.ki_q = 1000;
    start(&motor, &port, &config);
    assert(edev_foc_set_winding_current(&motor, 1) == EDEV_OK);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    near(port.duty, .05f);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    near(port.duty, .1f);
    assert(edev_foc_set_winding_current(&motor, 0) == EDEV_OK);
    sample.ia = -1;
    for (unsigned i = 0; i < 12; ++i) {
        assert(edev_foc_step(&motor, &sample) == EDEV_OK);
        assert(port.polarity == 0 && port.duty == 0);
    }
    sample.ia = 0;
    assert(edev_foc_set_winding_current(&motor, 1) == EDEV_OK);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    near(port.duty, .05f);
}

static void inverted_hall_rejects_bounce(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t config = settings();
    edev_foc_sample_t sample = high_hall;
    edev_foc_status_t status;
    port_t port = {0};
    config.hall.invert = true;
    config.hall.debounce_ticks = 2;
    start(&motor, &port, &config);
    assert(edev_foc_set_winding_current(&motor, 1) == EDEV_OK);
    const bool levels[] = {true, false, true, false, false};
    const int polarities[] = {-1, -1, -1, -1, 1};
    for (unsigned i = 0; i < sizeof(levels) / sizeof(levels[0]); ++i) {
        sample.hall_level = levels[i];
        assert(edev_foc_step(&motor, &sample) == EDEV_OK);
        assert(port.polarity == polarities[i]);
    }
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK && status.hall_edges == 1);
}

static void saturated_pi_respects_margin_and_releases(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t config = settings();
    edev_foc_sample_t sample = high_hall;
    port_t port = {0};
    config.params.kp_q = 20;
    config.params.ki_q = 10000;
    start(&motor, &port, &config);
    assert(edev_foc_set_winding_current(&motor, 1) == EDEV_OK);
    for (unsigned i = 0; i < 5; ++i) {
        assert(edev_foc_step(&motor, &sample) == EDEV_OK);
        near(port.duty, .9f);
    }
    sample.ia = 2;
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    near(port.duty, 0);
}

static void first_edge_and_running_stall_deadlines(void)
{
    for (unsigned moved = 0; moved <= 1; ++moved) {
        edev_foc_t motor = EDEV_FOC_INITIALIZER;
        edev_foc_config_t config = settings();
        edev_foc_sample_t sample = high_hall;
        edev_foc_status_t status;
        port_t port = {0};
        config.hall.startup_timeout_ticks = 5;
        config.hall.run_timeout_ticks = 3;
        start(&motor, &port, &config);
        assert(edev_foc_set_winding_current(&motor, 1) == EDEV_OK);
        for (unsigned i = 0; i < 4; ++i)
            assert(edev_foc_step(&motor, &sample) == EDEV_OK);
        if (moved) {
            sample.hall_level = false; /* First qualified edge at the deadline. */
            assert(edev_foc_step(&motor, &sample) == EDEV_OK);
            assert(edev_foc_step(&motor, &sample) == EDEV_OK);
            assert(edev_foc_step(&motor, &sample) == EDEV_OK);
        }
        unsigned writes = port.writes;
        assert(edev_foc_step(&motor, &sample) == EDEV_ERR_IO && !port.enabled);
        assert(port.writes == writes);
        assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
        assert(status.state == EDEV_FOC_FAULT && status.first_sample_valid);
        assert(status.first_faults == (moved ? EDEV_FOC_FAULT_HALL_STALL : EDEV_FOC_FAULT_HALL_STARTUP));
        assert(status.first_sample.hall_level == sample.hall_level);
        assert(edev_foc_clear_fault(&motor) == EDEV_ERR_INVALID_STATE);
        assert(edev_foc_step(&motor, &sample) == EDEV_OK);
        assert(edev_foc_clear_fault(&motor) == EDEV_OK && !port.enabled);
        assert(edev_foc_start(&motor) == EDEV_ERR_INVALID_STATE);
        assert(edev_foc_step(&motor, &sample) == EDEV_OK);
        assert(edev_foc_start(&motor) == EDEV_OK);
        assert(edev_foc_step(&motor, &sample) == EDEV_OK);
        assert(port.polarity == 0 && port.duty == 0);
    }
}

static void invalid_feedback_electrical_and_output_faults(void)
{
    const uint32_t faults[] = {
        EDEV_FOC_FAULT_HALL_INVALID, EDEV_FOC_FAULT_SAMPLE,
        EDEV_FOC_FAULT_PHASE_A | EDEV_FOC_FAULT_BUS_UV | EDEV_FOC_FAULT_HARDWARE,
        EDEV_FOC_FAULT_OUTPUT
    };
    const edev_status_t errors[] = {EDEV_ERR_INVALID_ARG, EDEV_ERR_INVALID_ARG, EDEV_ERR_IO, EDEV_ERR_BUSY};
    for (unsigned i = 0; i < sizeof(faults) / sizeof(faults[0]); ++i) {
        edev_foc_t motor = EDEV_FOC_INITIALIZER;
        edev_foc_config_t config = settings();
        edev_foc_sample_t sample = high_hall;
        edev_foc_status_t status;
        port_t port = {0};
        start(&motor, &port, &config);
        assert(edev_foc_set_winding_current(&motor, 1) == EDEV_OK);
        switch (i) {
        case 0: sample.hall_valid = false; break;
        case 1: sample.ia = NAN; break;
        case 2: sample.ia = -6; sample.bus_voltage = 7; sample.hardware_fault = true; break;
        case 3: port.write_error = EDEV_ERR_BUSY; break;
        }
        assert(edev_foc_step(&motor, &sample) == errors[i]);
        assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
        assert(!port.enabled && status.state == EDEV_FOC_FAULT && status.gate_off_confirmed);
        assert((status.first_faults & faults[i]) == faults[i]);
        assert(status.first_sample_valid == (i >= 2));
    }
}

static void winding_command_obeys_thermal_derating(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t config = settings();
    edev_foc_status_t status;
    edev_foc_temperatures_t temps = {.board_valid = true, .board_c = 40};
    port_t port = {0};
    config.protection.board_enabled = true;
    config.protection.thermal.board_recover_c = 50;
    config.protection.thermal.board_warn_c = 60;
    config.protection.thermal.board_trip_c = 80;
    assert(edev_foc_init(&motor, &config, &ops, &port) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 0, &temps) == EDEV_OK);
    assert(edev_foc_step(&motor, &high_hall) == EDEV_OK);
    assert(edev_foc_start(&motor) == EDEV_OK);
    assert(edev_foc_set_winding_current(&motor, 4) == EDEV_OK);
    for (unsigned i = 0; i < 4; ++i) assert(edev_foc_step(&motor, &high_hall) == EDEV_OK);
    near(port.duty, .4f);
    temps.board_c = 70;
    temps.board_time_ms = 4;
    assert(edev_foc_supervise(&motor, 4, &temps) == EDEV_OK);
    assert(edev_foc_step(&motor, &high_hall) == EDEV_OK);
    near(port.duty, .2f);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    near(status.requested_q, 4);
    near(status.winding_target, 2);
    temps.board_c = 40;
    temps.board_time_ms = 5;
    assert(edev_foc_supervise(&motor, 5, &temps) == EDEV_OK);
    assert(edev_foc_step(&motor, &high_hall) == EDEV_OK);
    near(port.duty, .2f);
    temps.board_c = 80;
    temps.board_time_ms = 6;
    assert(edev_foc_supervise(&motor, 6, &temps) == EDEV_ERR_IO && !port.enabled);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    assert(status.first_faults == EDEV_FOC_FAULT_BOARD_TEMP);
}

static void overload_tracks_only_the_physical_winding(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_config_t config = settings();
    edev_foc_sample_t sample = high_hall;
    edev_foc_status_t status;
    port_t port = {0};
    config.protection.overload_enabled = true;
    config.protection.thermal_tau_ms = 1;
    config.protection.thermal.overload_recover_a = 1;
    config.protection.thermal.overload_warn_a = 2;
    config.protection.thermal.overload_trip_a = 3;
    sample.ib = 1000;
    sample.ic = -1000;
    assert(edev_foc_init(&motor, &config, &ops, &port) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 0, NULL) == EDEV_OK);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK && edev_foc_start(&motor) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 1, NULL) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    near(status.protection.thermal_load, 0);
    sample.ia = -5;
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    assert(edev_foc_supervise(&motor, 2, NULL) == EDEV_ERR_IO && !port.enabled);
    assert(edev_foc_get_status(&motor, &status) == EDEV_OK);
    assert(status.first_faults == EDEV_FOC_FAULT_OVERLOAD && status.first_protection.thermal_load > 1);
}

int main(void)
{
#if EDEV_FOC_SINGLE_HALL_ONLY
    edev_foc_t axis = EDEV_FOC_INITIALIZER;
    edev_foc_config_t cfg = settings();
    port_t port = {0};
    cfg.topology = EDEV_FOC_3PH;
    assert(edev_foc_init(&axis, &cfg, &ops, &port) == EDEV_ERR_UNSUPPORTED);
    cfg.topology = EDEV_FOC_STEPPER_2PH;
    assert(edev_foc_init(&axis, &cfg, &ops, &port) == EDEV_ERR_UNSUPPORTED);
    assert(axis.state == EDEV_FOC_OFF && !port.enabled && !port.writes);
#endif
    requires_bridge_and_bounded_hall_timing();
    ramp_and_commutation();
    zero_command_clears_integral_and_disarms_edge_timeout();
    inverted_hall_rejects_bounce();
    saturated_pi_respects_margin_and_releases();
    first_edge_and_running_stall_deadlines();
    invalid_feedback_electrical_and_output_faults();
    winding_command_obeys_thermal_derating();
    overload_tracks_only_the_physical_winding();
    puts("PASS: single Hall bridge and winding current");
    return 0;
}
