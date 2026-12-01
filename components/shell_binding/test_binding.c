#include "edev_foc_shell_binding.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned actions;
static bool gate_on;
static char screen[262144];
static size_t used;
static edev_status_t gate(void *ctx, bool on)
{ (void)ctx; gate_on = on; ++actions; return EDEV_OK; }
static edev_status_t pwm(void *ctx, float a, float b, float c)
{ (void)ctx; (void)a; (void)b; (void)c; ++actions; return EDEV_OK; }
static const edev_foc_sample_t healthy = {.bus_voltage = 24};
static edev_status_t start(void *ctx)
{
    if (edev_foc_step(ctx, &healthy) != EDEV_OK) return EDEV_ERR_INVALID_STATE;
    return edev_foc_start(ctx);
}
static edev_status_t get_params(void *ctx, edev_foc_params_t *out)
{ return edev_foc_get_params(ctx, out); }
static edev_status_t apply_params(void *ctx, const edev_foc_params_t *expected, const edev_foc_params_t *params)
{ return edev_foc_apply_params_if(ctx, expected, params); }
static edev_status_t winding(void *ctx, float a, float b)
{ (void)ctx; (void)a; (void)b; ++actions; return EDEV_OK; }
static edev_status_t stop(void *ctx) { return edev_foc_stop(ctx); }
static edev_status_t clear(void *ctx) { return edev_foc_clear_fault(ctx); }
static edev_status_t current(void *ctx, float d, float q) { return edev_foc_set_current(ctx, d, q); }
static edev_status_t status(void *ctx, edev_foc_status_t *out) { return edev_foc_get_status(ctx, out); }
static edev_status_t write_bytes(void *ctx, const char *p, size_t n)
{
    (void)ctx; assert(used + n < sizeof(screen));
    memcpy(screen + used, p, n); used += n; screen[used] = 0;
    return EDEV_OK;
}
static void feed(edev_shell_t *s, const char *p)
{ while (*p) assert(edev_shell_feed(s, (uint8_t)*p++) == EDEV_OK); }
int main(int argc, char **argv)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_shell_t shell = EDEV_SHELL_INITIALIZER;
    const edev_foc_ops_t hw = {.gate = gate, .pwm = pwm, .winding = winding};
    const edev_shell_ops_t transport = {write_bytes};
    edev_foc_config_t cfg = {
        .dt = 0.00005f, .params = {2, 50, 2, 50, 5}, .trip_current = 10,
        .bus_min = 8, .bus_max = 60, .duty_margin = 0.03f
    };
    const edev_foc_shell_target_t target = {
        .ctx = &motor, .start = start, .stop = stop, .clear_fault = clear, .current = current,
        .status = status, .get_params = get_params, .apply_params = apply_params
    };
    edev_foc_shell_t binding;
    edev_foc_params_t params;
    if (argc == 3) cfg.topology = EDEV_FOC_STEPPER_2PH;
    edev_shell_config_t ui, before;
    edev_foc_status_t snapshot;
    edev_foc_sample_t sample = {0, 0, 0, 24, 0, false};
    unsigned old, i;
    memset(&ui, 0xa5, sizeof(ui)); before = ui;
    assert(edev_foc_shell_make_config(&binding, NULL, &ui) == EDEV_ERR_INVALID_ARG);
    assert(!memcmp(&ui, &before, sizeof(ui)));
    assert(edev_foc_shell_make_config(&binding, &target, NULL) == EDEV_ERR_INVALID_ARG);
    assert(edev_foc_init(&motor, &cfg, &hw, NULL) == EDEV_OK);
    old = actions;
    assert(edev_foc_shell_make_config(&binding, &target, &ui) == EDEV_OK);
    assert(edev_shell_init(&shell, &ui, &transport, NULL) == EDEV_OK);
    for (i = 0; i < 50; ++i) assert(edev_shell_refresh(&shell) == EDEV_OK);
    assert(actions == old && !gate_on);
    assert(strstr(screen, "FOC Shell"));
    feed(&shell, "param set kp_q 1.25\rparam set ki_q 30\rparam get kp_q\r");
    assert(strstr(screen, "active=2.000000e+0 pending=1.250000e+0"));
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK && params.kp_q == 2);
    feed(&shell, "param apply\r");
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK);
    assert(params.kp_q == 1.25f && params.ki_q == 30);
    feed(&shell, "param set kp_q nan\rparam set kp_q 2.5\rparam set limit_a 10\rparam apply\r");
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK && params.kp_q == 1.25f);
    feed(&shell, "param discard\rparam set kp_q 8\r");
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK);
    params.current_limit = 3;
    assert(edev_foc_apply_params(&motor, &params) == EDEV_OK);
    feed(&shell, "param apply\r");
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK);
    assert(params.kp_q == 1.25f && params.current_limit == 3);
    feed(&shell, "param discard\rstart\r\ncurrent 0 1\r");
    feed(&shell, "param set kp_q 4\rparam apply\r");
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK && params.kp_q == 1.25f);
    feed(&shell, "param discard\r");
    assert(gate_on);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    assert(edev_foc_get_status(&motor, &snapshot) == EDEV_OK && snapshot.state == EDEV_FOC_RUNNING);
    old = actions;
    feed(&shell, "current nan 1\rcurrent 0 inf\rstart extra\r");
    assert(actions == old);
    sample.ia = 20;
    assert(edev_foc_step(&motor, &sample) == EDEV_ERR_IO && !gate_on);
    feed(&shell, "start\r");
    assert(!gate_on);
    feed(&shell, "clearfault\rstart\rstop\r");
    assert(!gate_on);
    assert(edev_foc_get_status(&motor, &snapshot) == EDEV_OK && snapshot.state == EDEV_FOC_READY);
    assert(strstr(screen, cfg.topology == EDEV_FOC_3PH ? "PWM permille" : "Winding permille"));
    used = 0;
    assert(edev_shell_refresh(&shell) == EDEV_OK);
    feed(&shell, "current 0 1");
    assert(edev_shell_refresh(&shell) == EDEV_OK);
    assert(!strchr(screen, '\n') && !strchr(screen, '\r'));
    assert(strstr(screen, "\033[14;17H"));
    if (argc >= 2) {
        FILE *f = fopen(argv[1], "wb");
        assert(f && fwrite(screen, 1, used, f) == used); assert(fclose(f) == 0);
    }
    assert(edev_shell_deinit(&shell) == EDEV_OK);
    assert(edev_foc_deinit(&motor) == EDEV_OK);
    puts("PASS: optional binding, real FOC core, explicit actions, fault recovery, fixed-row refresh");
    return 0;
}
