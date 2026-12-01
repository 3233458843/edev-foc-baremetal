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

static edev_status_t output(void *ctx, const char *data, size_t len)
{
    (void)ctx;
    return fwrite(data, 1, len, stdout) == len && fflush(stdout) == 0 ? EDEV_OK : EDEV_ERR_IO;
}
static edev_status_t gate(void *ctx, bool on)
{
    (void)ctx;
    (void)on;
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

/* Host is a single foreground context; MCU supplies real IRQ mask/restore. */
static uintptr_t enter(void *ctx) { (void)ctx; return 0; }
static void leave(void *ctx, uintptr_t key) { (void)ctx; (void)key; }

static void simulate_sample(edev_foc_t *motor)
{
    const edev_foc_sample_t sample = {.bus_voltage = 24.0f};
    (void)edev_foc_step(motor, &sample);
}

static edev_status_t feed_text(edev_foc_console_t *shell, const char *p)
{
    edev_status_t rc = EDEV_OK;
    while (*p && rc == EDEV_OK) rc = edev_foc_console_feed(shell, (uint8_t)*p++);
    return rc;
}
int main(int argc, char **argv)
{
    static const edev_foc_ops_t hardware = {.gate = gate, .pwm = pwm, .winding = winding};
    static edev_foc_console_t shell = EDEV_FOC_CONSOLE_INITIALIZER;
    static edev_foc_t motor = EDEV_FOC_INITIALIZER;
    const edev_foc_console_port_t console_port = {.write = output, .enter = enter, .leave = leave};
    edev_foc_config_t motor_config = {
        .dt = 0.01f, .params = EDEV_FOC_PARAMS_DEFAULT, .trip_current = 4.0f,
        .bus_min = 8.0f, .bus_max = 30.0f, .duty_margin = 0.05f
    };
    edev_status_t rc;
    bool replay = false;
    int i;
    for (i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--replay")) replay = true;
        else if (!strcmp(argv[i], "--stepper")) motor_config.topology = EDEV_FOC_STEPPER_2PH;
        else {
            fputs("Usage: edev_foc_demo [--stepper] [--replay]\n", stderr);
            return 2;
        }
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
    rc = edev_foc_init(&motor, &motor_config, &hardware, NULL);
    if (rc == EDEV_OK) simulate_sample(&motor);
    if (rc == EDEV_OK) rc = edev_foc_console_init(&shell, &motor, &console_port);
    if (replay) {
        if (rc == EDEV_OK) rc = feed_text(&shell,
            "param set kp_q 1.25\rparam apply\rstart\rcurrent 0 1\r");
        if (rc == EDEV_OK) simulate_sample(&motor);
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
            simulate_sample(&motor);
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
