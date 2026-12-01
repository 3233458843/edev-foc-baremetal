#include "edev_foc_console.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned depth, enters, writes;
static char screen[131072];
static size_t used;
static uintptr_t enter(void *ctx) { (void)ctx; ++enters; assert(depth++ == 0); return 123; }
static void leave(void *ctx, uintptr_t key) { (void)ctx; assert(key == 123 && depth-- == 1); }
static edev_status_t output(void *ctx, const char *p, size_t n)
{
    (void)ctx;
    assert(depth == 0 && used + n < sizeof(screen));
    memcpy(screen + used, p, n);
    used += n;
    screen[used] = 0;
    ++writes;
    return EDEV_OK;
}
static edev_status_t gate(void *ctx, bool on) { (void)ctx; (void)on; return EDEV_OK; }
static edev_status_t winding(void *ctx, float a, float b)
{ (void)ctx; (void)a; (void)b; return EDEV_OK; }
static void feed(edev_foc_console_t *console, const char *text)
{ while (*text) assert(edev_foc_console_feed(console, (uint8_t)*text++) == EDEV_OK); }
int main(void)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_console_t console = EDEV_FOC_CONSOLE_INITIALIZER;
    const edev_foc_ops_t hw = {.gate = gate, .winding = winding};
    const edev_foc_config_t cfg = {
        .dt = 0.001f, .topology = EDEV_FOC_STEPPER_2PH,
        .params = {1, 0, 1, 0, 1}, .trip_current = 3, .bus_min = 8, .bus_max = 30
    };
    const edev_foc_console_port_t port = {.write = output, .enter = enter, .leave = leave};
    edev_foc_params_t params;
    const edev_foc_sample_t sample = {.bus_voltage = 24};
    assert(edev_foc_init(&motor, &cfg, &hw, NULL) == EDEV_OK);
    assert(edev_foc_console_init(&console, &motor, &port) == EDEV_OK);
    assert(edev_foc_console_init(&console, &motor, &port) == EDEV_ERR_INVALID_STATE);
    feed(&console, "param set kp_q 2\rparam apply\r");
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK && params.kp_q == 2);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    feed(&console, "start\rcurrent 0 1\r");
    assert(motor.state == EDEV_FOC_RUNNING && motor.ref_q == 1);
    feed(&console, "param set kp_q 1e-9\rparam get kp_q\r");
    assert(strstr(screen, "pending=1.000000e-9"));
    feed(&console, "param set kp_q 1e999\rparam apply\rstop\r");
    assert(edev_foc_console_refresh(&console) == EDEV_OK);
    assert(enters > 0 && writes > 0 && depth == 0);
    assert(edev_foc_console_deinit(&console) == EDEV_OK);
    assert(edev_foc_console_deinit(&console) == EDEV_OK);
    assert(edev_foc_console_feed(&console, 'a') == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_deinit(&motor) == EDEV_OK);
    puts("PASS: one-call console attachment, built-in commands, bounded numeric text, UART outside lock");
    return 0;
}
