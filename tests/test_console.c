#include "edev_foc_console.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned depth, enters, writes;
static bool tx_busy;
static char screen[131072];
static size_t used;
static uintptr_t enter(void *ctx) { (void)ctx; ++enters; assert(depth++ == 0); return 123; }
static void leave(void *ctx, uintptr_t key) { (void)ctx; assert(key == 123 && depth-- == 1); }
static edev_status_t output(void *ctx, const char *p, size_t n)
{
    (void)ctx;
    assert(depth == 0 && used + n < sizeof(screen));
    if (tx_busy) return EDEV_ERR_BUSY;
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

static edev_status_t bridge(void *ctx, int polarity, float duty)
{ (void)ctx; (void)polarity; (void)duty; return EDEV_OK; }

static void single_hall_console(const edev_foc_console_port_t *port)
{
    edev_foc_t motor = EDEV_FOC_INITIALIZER;
    edev_foc_console_t console = EDEV_FOC_CONSOLE_INITIALIZER;
    const edev_foc_ops_t hw = {.gate = gate, .bridge = bridge};
    const edev_foc_config_t cfg = {
        .dt = 0.01f, .topology = EDEV_FOC_SINGLE_HALL,
        .params = {0, 0, 1, 0, 1}, .trip_current = 3, .bus_min = 8, .bus_max = 30,
        .hall = {.debounce_ticks = 1, .startup_timeout_ticks = 10, .run_timeout_ticks = 8,
                 .ramp_a_per_s = 100}
    };
    edev_foc_sample_t sample = {.bus_voltage = 24, .hall_valid = true, .hall_level = true};
    used = 0;
    assert(edev_foc_init(&motor, &cfg, &hw, NULL) == EDEV_OK);
    assert(edev_foc_console_init(&console, &motor, port) == EDEV_OK);
    assert(strstr(screen, "1PH Hall") && strstr(screen, "current A") && strstr(screen, "Hall=?"));
    assert(!strstr(screen, "dq mA") && !strstr(screen, "id_A"));
    feed(&console, "param keys gains\r");
    assert(strstr(console.shell.result, "kp ki limit_a") && !strstr(console.shell.result, "kp_d"));
    feed(&console, "param set kp_q 4\r");
    assert(!console.binding.has_pending);
    feed(&console, "param set kp 2\rparam apply\r");
    assert(motor.config.params.kp_q == 2);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    feed(&console, "start\rcurrent 0 1\r");
    assert(strstr(console.shell.result, "current A") && motor.ref_q == 0);
    feed(&console, "current 0.5\r");
    assert(motor.ref_q == 0.5f && edev_foc_step(&motor, &sample) == EDEV_OK);
    used = 0;
    assert(edev_foc_console_refresh(&console) == EDEV_OK);
    assert(strstr(screen, "req=500") && strstr(screen, "measured=0") && strstr(screen, "bridge=+"));
    assert(strstr(screen, "Hall=1 edges=") && strstr(screen, "ticks") && strstr(screen, "duty="));
    sample.ia = 4;
    assert(edev_foc_step(&motor, &sample) == EDEV_ERR_IO);
    feed(&console, "fault first\r");
    assert(strstr(console.shell.result, "winding-current"));
    feed(&console, "fault current\r");
    assert(strstr(console.shell.result, "first winding 4000mA") && !strchr(console.shell.result, ','));
    assert(edev_foc_console_deinit(&console) == EDEV_OK && edev_foc_deinit(&motor) == EDEV_OK);
}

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
    edev_foc_sample_t sample = {.bus_voltage = 24};
    assert(edev_foc_init(&motor, &cfg, &hw, NULL) == EDEV_OK);
    assert(edev_foc_console_init(&console, &motor, &port) == EDEV_OK);
    assert(edev_foc_console_init(&console, &motor, &port) == EDEV_ERR_INVALID_STATE);
    feed(&console, "param set bus_min 9\rparam set trip_a 2.5\rparam get trip_a\r");
    assert(strstr(console.shell.result, "active=3.000000e+0 pending=2.500000e+0"));
    feed(&console, "param apply");
    tx_busy = true;
    assert(edev_foc_console_feed(&console, '\r') == EDEV_ERR_BUSY);
    assert(motor.config.bus_min == 9 && motor.config.trip_current == 2.5f);
    tx_busy = false;
    feed(&console, "\n");
    assert(edev_foc_console_refresh(&console) == EDEV_OK);
    assert(strstr(console.shell.result, "Parameters applied"));
    feed(&console, "param set bus_min 31\rparam set kp_q 3\rparam apply\r");
    assert(motor.config.bus_min == 9 && motor.config.params.kp_q == 1);
    feed(&console, "param discard\r");
    feed(&console, "param set kp_q 2\rparam apply\r");
    assert(edev_foc_get_params(&motor, &params) == EDEV_OK && params.kp_q == 2);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    feed(&console, "start\rcurrent 0 1\r");
    assert(motor.state == EDEV_FOC_RUNNING && motor.ref_q == 1);
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    assert(edev_foc_console_refresh(&console) == EDEV_OK);
    assert(strstr(screen, "eff=0,1000") && strstr(screen, "limit=1000"));
    feed(&console, "param set kp_q 1e-9\rparam get kp_q\r");
    assert(strstr(screen, "pending=1.000000e-9"));
    feed(&console, "param set kp_q 1e999\rparam apply\rstop\r");
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    feed(&console, "start\r");
    sample.ia = 5;
    assert(edev_foc_step(&motor, &sample) == EDEV_ERR_IO);
    feed(&console, "fault first\r");
    assert(strstr(console.shell.result, "phase-A"));
    feed(&console, "fault current\r");
    assert(strstr(console.shell.result, "5000,0") && strstr(console.shell.result, "mA"));
    feed(&console, "fault bus\r");
    assert(strstr(console.shell.result, "24000mV"));
    feed(&console, "fault temp\r");
    assert(strstr(console.shell.result, "board=NA") && strstr(console.shell.result, "wind=NA"));
    feed(&console, "fault shutdown\r");
    assert(strstr(console.shell.result, "gate-off=confirmed 0/0"));
    feed(&console, "fault live\r");
    assert(strstr(console.shell.result, "board=NA") && strstr(console.shell.result, "wind=NA"));
    feed(&console, "fault load\r");
    assert(strstr(console.shell.result, "load=0permille"));
    sample.ia = 0;
    assert(edev_foc_step(&motor, &sample) == EDEV_OK);
    feed(&console, "clearfault\r");
    used = 0;
    assert(edev_foc_console_refresh(&console) == EDEV_OK);
    assert(strstr(screen, "READY cause=none"));
    feed(&console, "fault first\r");
    assert(strstr(console.shell.result, "phase-A"));
    assert(enters > 0 && writes > 0 && depth == 0);
    assert(edev_foc_console_deinit(&console) == EDEV_OK);
    assert(edev_foc_console_deinit(&console) == EDEV_OK);
    assert(edev_foc_console_feed(&console, 'a') == EDEV_ERR_INVALID_STATE);
    assert(edev_foc_deinit(&motor) == EDEV_OK);
    single_hall_console(&port);
    puts("PASS: one-call console attachment, built-in commands, bounded numeric text, UART outside lock");
    return 0;
}
