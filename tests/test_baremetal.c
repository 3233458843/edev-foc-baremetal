#define EDEV_FOC_DEFAULT_TOPOLOGY EDEV_FOC_STEPPER_2PH
#define EDEV_FOC_DEFAULT_DT_S 0.00005f
#define EDEV_FOC_DEFAULT_DUTY_MARGIN 0.05f
#define EDEV_FOC_DEFAULT_TRIP_CURRENT_A 5.0f
#define EDEV_FOC_DEFAULT_BUS_MIN_V 8.0f
#define EDEV_FOC_DEFAULT_BUS_MAX_V 30.0f
#define EDEV_FOC_DEFAULT_BUS_HYSTERESIS_V 0.5f
#include "edev_foc.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>

typedef struct {
    bool enabled;
    unsigned writes;
    float a, b;
} bridge_t;

static edev_status_t gate(void *ctx, bool on)
{
    bridge_t *bridge = ctx;
    bridge->enabled = on;
    return EDEV_OK;
}

static edev_status_t winding(void *ctx, float a, float b)
{
    bridge_t *bridge = ctx;
    bridge->a = a;
    bridge->b = b;
    ++bridge->writes;
    return EDEV_OK;
}

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.00001f);
}

int main(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    bridge_t bridge = {0};
    const edev_foc_ops_t ops = {.gate = gate, .winding = winding};
    const edev_foc_config_t config = EDEV_FOC_CONFIG_DEFAULT;
    edev_foc_params_t params;
    edev_foc_sample_t sample = {.ia = 0, .ib = 0, .ic = NAN, .bus_voltage = 24};
    edev_foc_status_t snapshot;

    assert(edev_foc_init(&motor, &config, &ops, &bridge) == EDEV_OK);
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK);
#ifdef EXPECT_KP_Q
    near(params.kp_q, EXPECT_KP_Q);
#endif
    assert(edev_foc_start(&motor) == EDEV_ERR_INVALID_STATE);
    assert(bridge.writes == 0 && !bridge.enabled);
    sample.hardware_fault = true;
    assert(edev_foc_step(&motor, &sample) == EDEV_ERR_IO);
    assert(edev_foc_get_status(&motor, &snapshot) == EDEV_OK && snapshot.last_error == EDEV_ERR_IO);
    assert(edev_foc_start(&motor) == EDEV_ERR_INVALID_STATE);
    sample.hardware_fault = false;
    params = (edev_foc_params_t){.kp_d = 2, .kp_q = 4, .current_limit = 2};
    assert(edev_foc_apply_params(&motor, &params) == EDEV_OK);
    params.kp_q = 8;
    params.current_limit = 5;
    assert(edev_foc_apply_params(&motor, &params) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK);
    near(params.kp_q, 4);
    near(params.current_limit, 2);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK && bridge.writes == 0);
    assert(edev_foc_start(&motor) == EDEV_OK && bridge.enabled);
    near(bridge.a, 0);
    near(bridge.b, 0);
    assert(edev_foc_apply_params(&motor, &params) == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_set_current(&motor, 0, 2.01f) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_set_current(&motor, 0, -1) == EDEV_OK);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    near(bridge.a, 0);
    near(bridge.b, -1.0f / 6.0f);
    sample.ia = 1;
    sample.electrical_angle = 1.57079632679f;
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &snapshot) == EDEV_OK);
    assert(snapshot.topology == EDEV_FOC_STEPPER_2PH && snapshot.sample_valid);
    near(snapshot.id, 0);
    near(snapshot.iq, -1);
    near(snapshot.ref_q, -1);
    sample.ib = -5;
    assert(edev_foc_step(&motor, &sample) == EDEV_ERR_IO && !bridge.enabled);
    assert(edev_foc_get_status(&motor, &snapshot) == EDEV_OK && !snapshot.sample_valid);
    assert(edev_foc_deinit(&motor) == EDEV_OK);
    puts("PASS: two-phase signed output, start preflight, macros and atomic parameter validation");
    return 0;
}
