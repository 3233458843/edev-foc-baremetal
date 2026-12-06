#include "edev_foc_shell_binding.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Bounded ASCII conversion: no strtof/float printf/newlib allocator dependency. */
static bool number(const char *text, float *out)
{
    const char *p = text;
    double value = 0, fraction = 0.1;
    int sign = 1, exponent_sign = 1, exponent = 0;
    unsigned length = 0, digits = 0;
    bool nonzero = false;
    while (text[length] && length <= EDEV_SHELL_LINE) ++length;
    if (!length || length > EDEV_SHELL_LINE) return false;
    if (*p == '-' || *p == '+') {
        if (*p == '-') sign = -1;
        ++p;
    }
    while (*p >= '0' && *p <= '9') {
        value = value * 10.0 + (*p - '0');
        nonzero |= *p != '0';
        ++digits;
        ++p;
    }
    if (*p == '.') {
        ++p;
        while (*p >= '0' && *p <= '9') {
            value += (*p - '0') * fraction;
            fraction *= 0.1;
            nonzero |= *p != '0';
            ++digits;
            ++p;
        }
    }
    if (!digits) return false;
    if (*p == 'e' || *p == 'E') {
        unsigned exponent_digits = 0;
        ++p;
        if (*p == '-' || *p == '+') {
            if (*p == '-') exponent_sign = -1;
            ++p;
        }
        while (*p >= '0' && *p <= '9') {
            exponent = exponent * 10 + (*p - '0');
            if (exponent > 60) return false;
            ++exponent_digits;
            ++p;
        }
        if (!exponent_digits) return false;
    }
    if (*p) return false;
    while (exponent-- > 0)
        value *= exponent_sign > 0 ? 10.0 : 0.1;
    *out = (float)(sign * value);
    return isfinite(*out) && !(nonzero && *out == 0);
}

/* Seven significant digits. Both active and pending always fit the shell's 45-char reply. */
static void format_number(float input, char out[20])
{
    double value = input;
    unsigned long rounded;
    int8_t exponent = 0; /* Decimal exponent after normalization and rounding: -46..40. */
    const char *sign = "";
    if (value < 0) { sign = "-"; value = -value; }
    if (value != 0) {
        while (value >= 10.0 && exponent < 39) { value *= 0.1; ++exponent; }
        while (value < 1.0 && exponent > -46) { value *= 10.0; --exponent; }
    }
    rounded = (unsigned long)(value * 1000000.0 + 0.5);
    if (rounded >= 10000000ul) { rounded = 1000000ul; ++exponent; }
    (void)snprintf(out, 20, "%s%lu.%06lue%+d", sign, rounded / 1000000ul,
                   rounded % 1000000ul, exponent);
}

static float *parameter(edev_foc_tuning_t *p, const char *key, const edev_foc_shell_target_t *target)
{
    if (target->winding_current) {
        if (!strcmp(key, "kp")) return &p->params.kp_q;
        if (!strcmp(key, "ki")) return &p->params.ki_q;
    } else {
        if (!strcmp(key, "kp_d")) return &p->params.kp_d;
        if (!strcmp(key, "ki_d")) return &p->params.ki_d;
        if (!strcmp(key, "kp_q")) return &p->params.kp_q;
        if (!strcmp(key, "ki_q")) return &p->params.ki_q;
    }
    if (!strcmp(key, "limit_a")) return &p->params.current_limit;
    if (!target->get_tuning) return NULL;
    if (!strcmp(key, "trip_a")) return &p->trip_current;
    if (!strcmp(key, "bus_min")) return &p->bus_min;
    if (!strcmp(key, "bus_max")) return &p->bus_max;
    if (!strcmp(key, "bus_hyst")) return &p->bus_hysteresis;
    if (!strcmp(key, "board_warn")) return &p->thermal.board_warn_c;
    if (!strcmp(key, "board_trip")) return &p->thermal.board_trip_c;
    if (!strcmp(key, "board_rec")) return &p->thermal.board_recover_c;
    if (!strcmp(key, "wind_warn")) return &p->thermal.winding_warn_c;
    if (!strcmp(key, "wind_trip")) return &p->thermal.winding_trip_c;
    if (!strcmp(key, "wind_rec")) return &p->thermal.winding_recover_c;
    if (!strcmp(key, "load_warn")) return &p->thermal.overload_warn_a;
    if (!strcmp(key, "load_trip")) return &p->thermal.overload_trip_a;
    if (!strcmp(key, "load_rec")) return &p->thermal.overload_recover_a;
    return NULL;
}

static edev_status_t read_tuning(const edev_foc_shell_target_t *target, edev_foc_tuning_t *out)
{
    if (target->get_tuning) return target->get_tuning(target->ctx, out);
    return target->get_params(target->ctx, &out->params);
}

static edev_status_t param_command(edev_foc_shell_t *binding, unsigned argc,
                                    const char *const *argv, char *reply, size_t capacity)
{
    const edev_foc_shell_target_t *target = binding->target;
    edev_foc_tuning_t active;
    bool protection = target->get_tuning != NULL;
    const char *gains = target->winding_current ? "kp ki limit_a" : "kp_d ki_d kp_q ki_q limit_a";
    edev_status_t rc;
    float *field;
    float value;

    if (argc == 2 && !strcmp(argv[1], "discard")) {
        binding->has_pending = false;
        (void)snprintf(reply, capacity, "Pending edits discarded");
        return EDEV_OK;
    }
    if (argc == 2 && !strcmp(argv[1], "apply")) {
        if (!binding->has_pending) {
            (void)snprintf(reply, capacity, "No pending edits");
            return EDEV_ERR_INVALID_STATE;
        }
        if (protection)
            rc = target->apply_tuning(target->ctx, &binding->original, &binding->pending);
        else
            rc = target->apply_params(target->ctx, &binding->original.params, &binding->pending.params);
        if (rc == EDEV_OK) binding->has_pending = false;
        (void)snprintf(reply, capacity, "%s", rc == EDEV_OK ? "Parameters applied" :
                       rc == EDEV_ERR_INVALID_STATE ? "Stop first (READY required)" :
                       rc == EDEV_ERR_INVALID_ARG ? "Invalid gains or limits; edits kept" :
                       rc == EDEV_ERR_CONFLICT ? "Active changed; discard and restage" :
                       "Apply failed; edits kept");
        return rc;
    }
    if (argc == 3 && !strcmp(argv[1], "get")) {
        rc = read_tuning(target, &active);
        if (rc != EDEV_OK) {
            (void)snprintf(reply, capacity, "Active parameters unavailable");
            return rc;
        }
        field = parameter(&active, argv[2], target);
        if (!field) {
            (void)snprintf(reply, capacity, "Unknown key; use param");
            return EDEV_ERR_INVALID_ARG;
        }
        {
            char active_text[20], pending_text[20];
            format_number(*field, active_text);
            if (binding->has_pending) {
                format_number(*parameter(&binding->pending, argv[2], target), pending_text);
                (void)snprintf(reply, capacity, "active=%s pending=%s", active_text, pending_text);
            } else {
                (void)snprintf(reply, capacity, "%s=%s", argv[2], active_text);
            }
        }
        return EDEV_OK;
    }
    if (argc == 4 && !strcmp(argv[1], "set")) {
        field = parameter(&binding->pending, argv[2], target);
        if (!field || !number(argv[3], &value)) {
            (void)snprintf(reply, capacity, "Unknown key or invalid number; use param");
            return EDEV_ERR_INVALID_ARG;
        }
        if (!binding->has_pending) {
            rc = read_tuning(target, &binding->pending);
            if (rc != EDEV_OK) {
                (void)snprintf(reply, capacity, "Cannot read current parameters");
                return rc;
            }
            binding->original = binding->pending;
        }
        *field = value;
        binding->has_pending = true;
        (void)snprintf(reply, capacity, "%s staged; param apply to commit", argv[2]);
        return EDEV_OK;
    }
    if (argc == 1) {
        (void)snprintf(reply, capacity, "%s", protection ?
                       "param keys gains|bus|board|wind|load" : gains);
        return EDEV_OK;
    }
    if (argc == 3 && !strcmp(argv[1], "keys")) {
        const char *keys = NULL;
        if (!strcmp(argv[2], "gains")) keys = gains;
        else if (protection && !strcmp(argv[2], "bus")) keys = "trip_a bus_min bus_max bus_hyst";
        else if (protection && !strcmp(argv[2], "board")) keys = "board_warn board_trip board_rec (C)";
        else if (protection && !strcmp(argv[2], "wind")) keys = "wind_warn wind_trip wind_rec (C)";
        else if (protection && !strcmp(argv[2], "load")) keys = "load_warn load_trip load_rec (A RMS)";
        if (keys) {
            (void)snprintf(reply, capacity, "%s", keys);
            return EDEV_OK;
        }
    }
    (void)snprintf(reply, capacity, "param get KEY | set KEY VALUE | apply/discard");
    return EDEV_ERR_INVALID_ARG;
}

static edev_status_t command(void *ctx, unsigned argc, const char *const *argv,
                              char *reply, size_t capacity)
{
    edev_foc_shell_t *binding = ctx;
    const edev_foc_shell_target_t *t = binding->target;
    edev_status_t rc = EDEV_ERR_INVALID_ARG;
    float id, iq;
    if (!strcmp(argv[0], "param")) return param_command(binding, argc, argv, reply, capacity);
    if (argc == 1 && !strcmp(argv[0], "start")) rc = t->start(t->ctx);
    else if (argc == 1 && !strcmp(argv[0], "stop")) rc = t->stop(t->ctx);
    else if (argc == 1 && !strcmp(argv[0], "clearfault")) rc = t->clear_fault(t->ctx);
    else if (t->winding_current && !strcmp(argv[0], "current")) {
        float amps;
        if (argc == 2 && number(argv[1], &amps)) rc = t->winding_current(t->ctx, amps);
        (void)snprintf(reply, capacity, "%s", rc == EDEV_ERR_INVALID_ARG ? "current A (0..limit_a)" : "current");
        return rc;
    } else if (argc == 3 && !strcmp(argv[0], "current") &&
             number(argv[1], &id) && number(argv[2], &iq)) rc = t->current(t->ctx, id, iq);
    (void)snprintf(reply, capacity, "%s", argv[0]);
    return rc;
}
static long milli(float value)
{
    if (!isfinite(value)) return 0;
    if (value > 100000.0f) value = 100000.0f;
    if (value < -100000.0f) value = -100000.0f;
    return (long)(value * 1000);
}
static const char *state_name(edev_foc_state_t state)
{
    switch (state) {
    case EDEV_FOC_OFF: return "OFF";
    case EDEV_FOC_READY: return "READY";
    case EDEV_FOC_RUNNING: return "RUNNING";
    case EDEV_FOC_FAULT: return "FAULT";
    case EDEV_FOC_CLEANUP: return "CLEANUP";
    default: return "UNKNOWN";
    }
}

static const char *cause_name(uint32_t faults, edev_foc_topology_t topology)
{
    static const struct { uint32_t bit; const char *name; } names[] = {
        {EDEV_FOC_FAULT_HALL_INVALID, "hall-invalid"}, {EDEV_FOC_FAULT_HALL_STARTUP, "hall-startup-timeout"},
        {EDEV_FOC_FAULT_HALL_STALL, "hall-stall"},
        {EDEV_FOC_FAULT_PHASE_A, "phase-A"}, {EDEV_FOC_FAULT_PHASE_B, "phase-B"},
        {EDEV_FOC_FAULT_PHASE_C, "phase-C"}, {EDEV_FOC_FAULT_BUS_UV, "bus-UV"},
        {EDEV_FOC_FAULT_BUS_OV, "bus-OV"}, {EDEV_FOC_FAULT_HARDWARE, "hardware"},
        {EDEV_FOC_FAULT_SAMPLE, "sample"}, {EDEV_FOC_FAULT_OUTPUT, "output"},
        {EDEV_FOC_FAULT_SAMPLE_TIMEOUT, "sample-timeout"}, {EDEV_FOC_FAULT_GATE_OFF, "gate-off"},
        {EDEV_FOC_FAULT_BOARD_TEMP, "board-temp"}, {EDEV_FOC_FAULT_WINDING_TEMP, "winding-temp"},
        {EDEV_FOC_FAULT_OVERLOAD, "overload"}, {EDEV_FOC_FAULT_TEMPERATURE_SENSOR, "temp-sensor"},
        {EDEV_FOC_FAULT_SUPERVISOR, "supervisor"}
    };
    if (topology == EDEV_FOC_SINGLE_HALL && (faults & EDEV_FOC_FAULT_PHASE_A)) return "winding-current";
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); ++i)
        if (faults & names[i].bit) return names[i].name;
    return faults ? "unknown" : "none";
}

static edev_status_t fault_command(void *ctx, unsigned argc, const char *const *argv,
                                   char *reply, size_t capacity)
{
    const edev_foc_shell_target_t *t = ((edev_foc_shell_t *)ctx)->target;
    edev_foc_status_t s = {0};
    edev_status_t rc = t->status(t->ctx, &s);
    if (rc != EDEV_OK) return rc;
    if (argc == 1) {
        (void)snprintf(reply, capacity, "first=%lX active=%lX seen=%lX",
                       (unsigned long)s.first_faults, (unsigned long)s.active_faults,
                       (unsigned long)s.seen_faults);
        return EDEV_OK;
    }
    if (argc != 2) return EDEV_ERR_INVALID_ARG;
    const char *key = argv[1];
    if (!strcmp(key, "first") || !strcmp(key, "active") || !strcmp(key, "seen")) {
        uint32_t mask = !strcmp(key, "first") ? s.first_faults :
                        !strcmp(key, "active") ? s.active_faults : s.seen_faults;
        (void)snprintf(reply, capacity, "%s=0x%lX %s%s", key, (unsigned long)mask,
                       cause_name(mask, s.topology), (mask & (mask - 1u)) ? " +more" : "");
    } else if (!strcmp(key, "shutdown")) {
        char first[16] = "NA";
        if (s.first_gate_off_attempted)
            (void)snprintf(first, sizeof(first), "%ld", (long)s.first_gate_off_error);
        (void)snprintf(reply, capacity, "gate-off=%s %s/%ld",
                       s.gate_off_confirmed ? "confirmed" : "unconfirmed", first, (long)s.cleanup_error);
    } else if (!strcmp(key, "current") || !strcmp(key, "bus")) {
        if (!s.first_sample_valid) {
            (void)snprintf(reply, capacity, "First sample unavailable or invalid");
        } else if (!strcmp(key, "bus")) {
            (void)snprintf(reply, capacity, "first %ldmV hw=%u", milli(s.first_sample.bus_voltage),
                           (unsigned)s.first_sample.hardware_fault);
        } else if (s.topology == EDEV_FOC_SINGLE_HALL) {
            (void)snprintf(reply, capacity, "first winding %ldmA", milli(s.first_sample.ia));
        } else if (s.topology == EDEV_FOC_3PH) {
            (void)snprintf(reply, capacity, "first mA %ld,%ld,%ld", milli(s.first_sample.ia),
                           milli(s.first_sample.ib), milli(s.first_sample.ic));
        } else {
            (void)snprintf(reply, capacity, "first mA %ld,%ld", milli(s.first_sample.ia),
                           milli(s.first_sample.ib));
        }
    } else if (!strcmp(key, "temp") || !strcmp(key, "live")) {
        char board[16] = "NA", winding[16] = "NA";
        bool live = !strcmp(key, "live");
        const edev_foc_protection_status_t *p = live ? &s.protection : &s.first_protection;
        if (p->board_valid) (void)snprintf(board, sizeof(board), "%ld", milli(p->board_c));
        if (p->winding_valid) (void)snprintf(winding, sizeof(winding), "%ld", milli(p->winding_c));
        (void)snprintf(reply, capacity, "%s mC board=%s wind=%s", live ? "live" : "first", board, winding);
    } else if (!strcmp(key, "load")) {
        (void)snprintf(reply, capacity, "load=%ldpermille derate=0x%lX", milli(s.protection.thermal_load),
                       (unsigned long)s.protection.derate_reasons);
    } else {
        (void)snprintf(reply, capacity, "first active seen current bus temp shutdown");
        return !strcmp(key, "help") ? EDEV_OK : EDEV_ERR_INVALID_ARG;
    }
    return EDEV_OK;
}

static edev_status_t panel(void *ctx, edev_shell_panel_t *out)
{
    const edev_foc_shell_t *binding = ctx;
    const edev_foc_shell_target_t *t = binding->target;
    edev_foc_status_t value = {0};
    edev_status_t rc = t->status(t->ctx, &value);
    if (rc != EDEV_OK) return rc;
    uint32_t causes = value.active_faults;
    if (!causes) causes = value.protection.derate_reasons;
    if (!causes && (value.state == EDEV_FOC_FAULT || value.state == EDEV_FOC_CLEANUP))
        causes = value.first_faults;
    (void)snprintf(out->row[0], sizeof(out->row[0]), "%s %s cause=%s%s limit=%ld mA%s",
                   value.topology == EDEV_FOC_SINGLE_HALL ? "1PH Hall" :
                   value.topology == EDEV_FOC_3PH ? "3PH" : "2PH",
                   state_name(value.state), cause_name(causes, value.topology), (causes & (causes - 1u)) ? "+" : "",
                   milli(value.protection.allowed_current),
                   binding->has_pending ? "  [edits]" : "");
    if (value.topology == EDEV_FOC_SINGLE_HALL) {
        const char *bridge = value.state == EDEV_FOC_RUNNING ?
            (value.bridge_polarity > 0 ? "+" : value.bridge_polarity < 0 ? "-" : "neutral") :
            (value.gate_off_confirmed ? "off" : "unconfirmed");
        (void)snprintf(out->row[1], sizeof(out->row[1]), "Winding mA req=%ld target=%ld measured=%ld",
                       milli(value.requested_q), milli(value.winding_target), milli(value.winding_current));
        (void)snprintf(out->row[2], sizeof(out->row[2]), "Hall=%s edges=%lu age=%lu ticks bridge=%s duty=%ld/1000",
                       value.hall_qualified ? (value.hall_level ? "1" : "0") : "?",
                       (unsigned long)value.hall_edges, (unsigned long)value.hall_edge_age_ticks,
                       bridge, milli(value.bridge_duty));
        return EDEV_OK;
    }
    (void)snprintf(out->row[1], sizeof(out->row[1]), "dq mA req=%ld,%ld eff=%ld,%ld",
                   milli(value.requested_d), milli(value.requested_q), milli(value.ref_d), milli(value.ref_q));
    if (value.state != EDEV_FOC_RUNNING)
        (void)snprintf(out->row[2], sizeof(out->row[2]), "%s",
                       value.gate_off_confirmed ? "Output inhibited" : "Gate-off unconfirmed");
    else if (value.topology == EDEV_FOC_3PH)
        (void)snprintf(out->row[2], sizeof(out->row[2]), "PWM permille A=%ld B=%ld C=%ld",
                       milli(value.duty_a), milli(value.duty_b), milli(value.duty_c));
    else
        (void)snprintf(out->row[2], sizeof(out->row[2]), "Winding permille A=%ld B=%ld",
                       milli(value.winding_a), milli(value.winding_b));
    if (value.state == EDEV_FOC_RUNNING && value.sample_valid) {
        size_t len = strlen(out->row[2]);
        (void)snprintf(out->row[2] + len, sizeof(out->row[2]) - len, "  dq mA=%ld,%ld",
                       milli(value.id), milli(value.iq));
    }
    return EDEV_OK;
}
edev_status_t edev_foc_shell_make_config(edev_foc_shell_t *binding,
                                       const edev_foc_shell_target_t *t,
                                       edev_shell_config_t *out)
{
    static const edev_shell_command_t commands[] = {
        {"start", command, NULL}, {"stop", command, NULL},
        {"clearfault", command, NULL}, {"current", command, NULL}, {"param", command, NULL},
        {"fault", fault_command, NULL}
    };
    edev_shell_config_t config = {
        .banner = {
            "+------------------------------------------------------------------+",
            "|    _____ ___   ____     ____  _          _ _                     |",
            "|   |  ___/ _ \\ / ___|   / ___|| |__   ___| | |                    |",
            "|   | |_ | (_) | |___    \\___ \\| '_ \\ / _ \\ | |                    |",
            "|   |_|   \\___/ \\____|   |____/|_| |_|\\___/_|_|   FOC Shell       |",
            "+------------------------------------------------------------------+"
        },
        .prompt = "foc> ",
        .help = "start | stop | clearfault | current id_A iq_A | param | fault help/live/load",
        .commands = commands, .command_count = sizeof(commands) / sizeof(commands[0]),
        .panel = panel
    };
    if (!binding || !out || !t || !t->start || !t->stop || !t->clear_fault ||
        (!t->current == !t->winding_current) || !t->status || (!t->get_tuning != !t->apply_tuning) ||
        (!t->get_tuning && (!t->get_params || !t->apply_params)))
        return EDEV_ERR_INVALID_ARG;
    *binding = (edev_foc_shell_t){.target = t};
    if (t->winding_current) strcpy(config.help, "start | stop | clearfault | current A | param | fault help/live/load");
    config.command_ctx = binding;
    config.panel_ctx = binding;
    *out = config;
    return EDEV_OK;
}
