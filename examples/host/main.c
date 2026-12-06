/* FOC console demo with simulated feedback and no hardware outputs. Ctrl-D exits; --replay emits ANSI. */
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif
#define EDEV_FOC_DEFAULT_KP_D 2.0f
#define EDEV_FOC_DEFAULT_KP_Q 2.0f
#define EDEV_FOC_DEFAULT_KI_D 10.0f
#define EDEV_FOC_DEFAULT_KI_Q 10.0f
#define EDEV_FOC_DEFAULT_CURRENT_LIMIT_A 2.0f
#include "edev_foc_console.h"
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#include <conio.h>
#include <fcntl.h>
#include <io.h>
#else
#include <termios.h>
#include <unistd.h>
#include <poll.h>
#include <time.h>
#endif

/* One frame advances simulation by one 10 ms control period. */
typedef struct {
    uint32_t tick_ms;
    float board_c, signed_duty, winding_a;
    bool gated, single_hall, hall_level, hall_frozen;
} simulation_t;

static edev_status_t output(void *ctx, const char *data, size_t len)
{
    (void)ctx;
    return fwrite(data, 1, len, stdout) == len && fflush(stdout) == 0 ? EDEV_OK : EDEV_ERR_IO;
}
static edev_status_t gate(void *ctx, bool on)
{
    simulation_t *sim = ctx;
    sim->gated = on;
    return EDEV_OK; /* Simulation has no physical outputs. */
}

static edev_status_t pwm(void *ctx, float a, float b, float c)
{
    (void)ctx;
    (void)a;
    (void)b;
    (void)c;
    return EDEV_OK;
}

static edev_status_t winding(void *ctx, float a, float b)
{
    return pwm(ctx, a, b, 0);
}

static edev_status_t bridge(void *ctx, int polarity, float duty)
{
    simulation_t *sim = ctx;
    sim->signed_duty = polarity * duty;
    return EDEV_OK;
}

/* Host is a single foreground context; MCU supplies real IRQ mask/restore. */
static uintptr_t enter(void *ctx) { (void)ctx; return 0; }
static void leave(void *ctx, uintptr_t key) { (void)ctx; (void)key; }

static void simulate_sample(edev_foc_t *motor, simulation_t *sim)
{
    edev_foc_sample_t sample = {.bus_voltage = 24.0f};
    sim->tick_ms += 10;
    if (sim->single_hall) {
        if (!sim->hall_frozen && sim->tick_ms % 130u == 0) sim->hall_level = !sim->hall_level;
        /* First-order current response to the previously gated bridge voltage. */
        float steady_a = sim->gated ? sim->signed_duty * sample.bus_voltage / 4.0f : 0;
        sim->winding_a += (steady_a - sim->winding_a) * 0.25f;
        sample.ia = sim->winding_a;
        sample.hall_valid = true;
        sample.hall_level = sim->hall_level;
    }
    const edev_foc_temperatures_t temps = {
        .board_c = sim->board_c, .board_valid = true, .board_time_ms = sim->tick_ms
    };
    (void)edev_foc_supervise(motor, sim->tick_ms, &temps);
    (void)edev_foc_step(motor, &sample);
}

static edev_status_t feed_text(edev_foc_console_t *shell, const char *p)
{
    edev_status_t rc = EDEV_OK;
    while (*p && rc == EDEV_OK) rc = edev_foc_console_feed(shell, (uint8_t)*p++);
    return rc;
}
/* These checks exercise the same foreground commands and snapshots as the interactive demo. */
static edev_status_t protection_replay(edev_foc_console_t *console, edev_foc_t *motor,
                                       simulation_t *sim)
{
    edev_foc_status_t status;
    float held;
    if (feed_text(console, sim->single_hall ? "start\rcurrent 2\r" : "start\rcurrent 0 2\r") != EDEV_OK)
        return EDEV_ERR_IO;
    sim->board_c = 75;
    simulate_sample(motor, sim);
    if (edev_foc_get_status(motor, &status) || status.state != EDEV_FOC_RUNNING ||
        !(status.ref_q > 0 && status.ref_q < 2)) return EDEV_ERR_IO;
    if (edev_foc_console_refresh(console) != EDEV_OK) return EDEV_ERR_IO;
    held = status.ref_q;
    sim->board_c = 25;
    simulate_sample(motor, sim);
    if (edev_foc_get_status(motor, &status) || status.ref_q != held) return EDEV_ERR_IO;
    sim->board_c = 95;
    simulate_sample(motor, sim);
    if (feed_text(console, "fault first\rfault temp\rclearfault\r") != EDEV_OK ||
        edev_foc_get_status(motor, &status) || status.state != EDEV_FOC_FAULT)
        return EDEV_ERR_IO;
    sim->board_c = 25;
    for (unsigned i = 0; i < 12; ++i) simulate_sample(motor, sim);
    if (feed_text(console, "clearfault\r") != EDEV_OK ||
        edev_foc_get_status(motor, &status) || status.state != EDEV_FOC_READY)
        return EDEV_ERR_IO;
    simulate_sample(motor, sim);
    if (sim->single_hall) simulate_sample(motor, sim);
    if (feed_text(console, "start\r") != EDEV_OK ||
        edev_foc_get_status(motor, &status) || status.state != EDEV_FOC_RUNNING)
        return EDEV_ERR_IO;
    return edev_foc_console_refresh(console);
}

static edev_status_t hall_replay(edev_foc_console_t *console, edev_foc_t *motor, simulation_t *sim)
{
    edev_foc_status_t status;
    bool drove_high = false, drove_low = false;
    if (feed_text(console, "param set kp 1.25\rparam apply\r") != EDEV_OK) return EDEV_ERR_IO;
    simulate_sample(motor, sim);
    simulate_sample(motor, sim);
    if (feed_text(console, "start\rcurrent 1\r") != EDEV_OK) return EDEV_ERR_IO;
    for (unsigned i = 0; i < 24; ++i) {
        simulate_sample(motor, sim);
        if (edev_foc_get_status(motor, &status) != EDEV_OK ||
            status.state != EDEV_FOC_RUNNING || !sim->gated || status.requested_q != 1)
            return EDEV_ERR_IO;
        if (sim->signed_duty == 0) continue;
        if ((sim->signed_duty > 0) != status.hall_level) return EDEV_ERR_IO;
        if (status.hall_level) drove_high = true;
        else drove_low = true;
        if (edev_foc_console_refresh(console) != EDEV_OK) return EDEV_ERR_IO;
    }
    if (!drove_high || !drove_low || !status.hall_edges) return EDEV_ERR_IO;
    sim->hall_frozen = true;
    for (unsigned i = 0; i < motor->config.hall.run_timeout_ticks; ++i) simulate_sample(motor, sim);
    if (edev_foc_get_status(motor, &status) != EDEV_OK || status.state != EDEV_FOC_FAULT ||
        !(status.first_faults & EDEV_FOC_FAULT_HALL_STALL) || sim->gated) return EDEV_ERR_IO;
    return feed_text(console, "fault first\r");
}

int main(int argc, char **argv)
{
    static const edev_foc_ops_t hardware = {.gate = gate, .pwm = pwm, .winding = winding, .bridge = bridge};
    static edev_foc_console_t shell = EDEV_FOC_CONSOLE_INITIALIZER;
    static edev_foc_t motor = EDEV_FOC_INITIALIZER;
    const edev_foc_console_port_t console_port = {.write = output, .enter = enter, .leave = leave};
    edev_foc_config_t motor_config = {
        .dt = 0.01f, .params = EDEV_FOC_PARAMS_DEFAULT, .trip_current = 4.0f,
        .bus_min = 8.0f, .bus_max = 30.0f, .duty_margin = 0.05f
    };
    edev_status_t rc;
    bool replay = false, run_protection = false;
    simulation_t sim = {.board_c = 25};
    motor_config.protection.board_enabled = true;
    motor_config.protection.thermal.board_warn_c = 60;
    motor_config.protection.thermal.board_trip_c = 90;
    motor_config.protection.thermal.board_recover_c = 55;
    motor_config.protection.max_gap_ms = 100;
    motor_config.protection.max_age_ms = 100;
    motor_config.protection.cooldown_ms = 50;
    int i;
    for (i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--replay")) replay = true;
        else if (!strcmp(argv[i], "--protection-replay")) replay = run_protection = true;
        else if (!EDEV_FOC_SINGLE_HALL_ONLY && !strcmp(argv[i], "--stepper") && motor_config.topology == EDEV_FOC_3PH)
            motor_config.topology = EDEV_FOC_STEPPER_2PH;
        else if (!strcmp(argv[i], "--single-hall") && motor_config.topology == EDEV_FOC_3PH) {
            motor_config.topology = EDEV_FOC_SINGLE_HALL;
        } else {
            bool help = !strcmp(argv[i], "--help");
            fputs("Usage: edev_foc_demo [--stepper | --single-hall] [--replay | --protection-replay]\n"
                  "Single Hall: start, then current A. Ctrl-F freezes/resumes Hall edges.\n"
                  "Ctrl-T warms the board, Ctrl-Y trips it, Ctrl-G cools it. Ctrl-D exits.\n",
                  help ? stdout : stderr);
            return help ? 0 : 2;
        }
    }
    if (EDEV_FOC_SINGLE_HALL_ONLY || motor_config.topology == EDEV_FOC_SINGLE_HALL) {
        motor_config.topology = EDEV_FOC_SINGLE_HALL;
        sim.single_hall = true;
        motor_config.hall = (edev_foc_hall_config_t){
            .debounce_ticks = 2, .startup_timeout_ticks = 40, .run_timeout_ticks = 25,
            .ramp_a_per_s = 10.0f
        };
    }
#ifdef _WIN32
    HANDLE handle = GetStdHandle(STD_OUTPUT_HANDLE);
    DWORD old_mode = 0;
    ULONGLONG last;
    (void)_setmode(_fileno(stdout), _O_BINARY);
    if (!replay && (!GetConsoleMode(handle, &old_mode) ||
        !SetConsoleMode(handle, old_mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING))) return 2;
#else
    struct termios original, raw;
    struct timespec last;
    if (!replay) {
        if (tcgetattr(STDIN_FILENO, &original)) return 2;
        raw = original;
        raw.c_iflag &= (tcflag_t)~(ICRNL | IXON | INLCR | IGNCR);
        raw.c_lflag &= (tcflag_t)~(ICANON | ECHO | ISIG | IEXTEN);
        raw.c_cc[VMIN] = 1; raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw)) return 2;
    }
#endif
    rc = edev_foc_init(&motor, &motor_config, &hardware, &sim);
    if (rc == EDEV_OK) simulate_sample(&motor, &sim);
    if (rc == EDEV_OK && sim.single_hall) simulate_sample(&motor, &sim);
    if (rc == EDEV_OK) rc = edev_foc_console_init(&shell, &motor, &console_port);
    if (run_protection) {
        if (rc == EDEV_OK) rc = protection_replay(&shell, &motor, &sim);
    } else if (replay && sim.single_hall) {
        if (rc == EDEV_OK) rc = hall_replay(&shell, &motor, &sim);
    } else if (replay) {
        if (rc == EDEV_OK) rc = feed_text(&shell,
            "param set kp_q 1.25\rparam apply\r");
        if (rc == EDEV_OK) simulate_sample(&motor, &sim);
        if (rc == EDEV_OK) rc = feed_text(&shell, "start\rcurrent 0 1\r");
        if (rc == EDEV_OK) simulate_sample(&motor, &sim);
        edev_foc_status_t status;
        if (rc == EDEV_OK && (edev_foc_get_status(&motor, &status) != EDEV_OK ||
            status.state != EDEV_FOC_RUNNING || status.ref_q != 1)) rc = EDEV_ERR_IO;
        if (rc == EDEV_OK) rc = feed_text(&shell, "current 0 ");
        if (rc == EDEV_OK) rc = edev_foc_console_refresh(&shell);
    } else {
#ifdef _WIN32
        last = GetTickCount64();
#else
        (void)clock_gettime(CLOCK_MONOTONIC, &last);
#endif
        while (rc == EDEV_OK) {
            int ch = -1;
#ifdef _WIN32
            if (_kbhit()) {
                ch = _getch();
                if (ch == 0 || ch == 224) {
                    const char *seq = NULL;
                    switch (_getch()) {
                    case 72: seq = "\033[A"; break;
                    case 80: seq = "\033[B"; break;
                    case 75: seq = "\033[D"; break;
                    case 77: seq = "\033[C"; break;
                    case 71: seq = "\033[H"; break;
                    case 79: seq = "\033[F"; break;
                    default: break;
                    }
                    if (seq) rc = feed_text(&shell, seq);
                    ch = -1;
                }
            }
            if (GetTickCount64() - last >= 200) {
                if (rc == EDEV_OK) rc = edev_foc_console_refresh(&shell);
                last = GetTickCount64();
            }
            Sleep(10);
#else
            struct pollfd input = {STDIN_FILENO, POLLIN, 0};
            struct timespec now;
            int ready = poll(&input, 1, 10);
            if (ready < 0) { rc = EDEV_ERR_IO; break; }
            if (ready > 0 && (input.revents & POLLIN)) {
                unsigned char byte;
                if (read(STDIN_FILENO, &byte, 1) != 1) break;
                ch = byte;
            } else if (ready > 0 && input.revents) break;
            (void)clock_gettime(CLOCK_MONOTONIC, &now);
            if ((now.tv_sec - last.tv_sec) * 1000 + (now.tv_nsec - last.tv_nsec) / 1000000 >= 200) {
                rc = edev_foc_console_refresh(&shell); last = now;
            }
#endif
            if (ch == 4) break;
            switch (ch) {
            case 6:  if (sim.single_hall) sim.hall_frozen = !sim.hall_frozen; ch = -1; break;
            case 20: sim.board_c = 75; ch = -1; break; /* Ctrl-T: warm */
            case 25: sim.board_c = 95; ch = -1; break; /* Ctrl-Y: trip */
            case 7:  sim.board_c = 25; ch = -1; break; /* Ctrl-G: cool */
            }
            simulate_sample(&motor, &sim);
            if (ch >= 0 && rc == EDEV_OK) rc = edev_foc_console_feed(&shell, (uint8_t)ch);
        }
    }
    (void)edev_foc_deinit(&motor);
    (void)edev_foc_console_deinit(&shell);
    if (!replay) {
        (void)fputs("\033[16;1H\r\n", stdout);
#ifdef _WIN32
        (void)SetConsoleMode(handle, old_mode);
#else
        (void)tcsetattr(STDIN_FILENO, TCSANOW, &original);
#endif
    }
    return rc == EDEV_OK ? 0 : 1;
}
