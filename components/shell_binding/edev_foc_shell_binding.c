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

static float *parameter(edev_foc_params_t *p, const char *key)
{
    if (!strcmp(key, "kp_d")) return &p->kp_d;
    if (!strcmp(key, "ki_d")) return &p->ki_d;
    if (!strcmp(key, "kp_q")) return &p->kp_q;
    if (!strcmp(key, "ki_q")) return &p->ki_q;
    if (!strcmp(key, "limit_a")) return &p->current_limit;
    return NULL;
}

static edev_status_t param_command(edev_foc_shell_t *binding, unsigned argc,
                                    const char *const *argv, char *reply, size_t capacity)
{
    const edev_foc_shell_target_t *target = binding->target;
    edev_foc_params_t active;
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
        rc = target->apply_params(target->ctx, &binding->original, &binding->pending);
        if (rc == EDEV_OK) binding->has_pending = false;
        (void)snprintf(reply, capacity, "%s", rc == EDEV_OK ? "Parameters applied" :
                       rc == EDEV_ERR_INVALID_STATE ? "Stop first (READY required)" :
                       rc == EDEV_ERR_INVALID_ARG ? "Invalid gains or limit; edits kept" :
                       rc == EDEV_ERR_CONFLICT ? "Active changed; discard and restage" :
                       "Apply failed; edits kept");
        return rc;
    }
    if (argc == 3 && !strcmp(argv[1], "get")) {
        rc = target->get_params(target->ctx, &active);
        if (rc != EDEV_OK) {
            (void)snprintf(reply, capacity, "Active parameters unavailable");
            return rc;
        }
        field = parameter(&active, argv[2]);
        if (!field) {
            (void)snprintf(reply, capacity, "Unknown key; use param");
            return EDEV_ERR_INVALID_ARG;
        }
        {
            char active_text[20], pending_text[20];
            format_number(*field, active_text);
            if (binding->has_pending) {
                format_number(*parameter(&binding->pending, argv[2]), pending_text);
                (void)snprintf(reply, capacity, "active=%s pending=%s", active_text, pending_text);
            } else {
                (void)snprintf(reply, capacity, "%s=%s", argv[2], active_text);
            }
        }
        return EDEV_OK;
    }
    if (argc == 4 && !strcmp(argv[1], "set")) {
        field = parameter(&binding->pending, argv[2]);
        if (!field || !number(argv[3], &value)) {
            (void)snprintf(reply, capacity, "Unknown key or invalid number; use param");
            return EDEV_ERR_INVALID_ARG;
        }
        if (!binding->has_pending) {
            rc = target->get_params(target->ctx, &binding->pending);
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
    (void)snprintf(reply, capacity, "%s", argc == 1 ?
                   "Keys: kp_d ki_d kp_q ki_q limit_a; get/set/apply/discard" :
                   "Usage: param get KEY | set KEY VALUE | apply | discard");
    return argc == 1 ? EDEV_OK : EDEV_ERR_INVALID_ARG;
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
    else if (argc == 3 && !strcmp(argv[0], "current") &&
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
static edev_status_t panel(void *ctx, edev_shell_panel_t *out)
{
    const edev_foc_shell_t *binding = ctx;
    const edev_foc_shell_target_t *t = binding->target;
    edev_foc_status_t value;
    edev_status_t rc = t->status(t->ctx, &value);
    if (rc != EDEV_OK) return rc;
    (void)snprintf(out->row[0], sizeof(out->row[0]), "%s %s err=%ld off=%ld%s",
                   value.topology == EDEV_FOC_3PH ? "3PH" : "2PH",
                   state_name(value.state), (long)value.last_error, (long)value.cleanup_error,
                   binding->has_pending ? "  [edits]" : "");
    if (value.sample_valid)
        (void)snprintf(out->row[1], sizeof(out->row[1]), "dq mA target=%ld,%ld actual=%ld,%ld",
                       milli(value.ref_d), milli(value.ref_q), milli(value.id), milli(value.iq));
    else
        (void)snprintf(out->row[1], sizeof(out->row[1]), "dq mA target=%ld,%ld  feedback unavailable",
                       milli(value.ref_d), milli(value.ref_q));
    if (value.state != EDEV_FOC_RUNNING)
        (void)snprintf(out->row[2], sizeof(out->row[2]), "%s",
                       value.state == EDEV_FOC_CLEANUP ? "Gate-off unconfirmed" : "Output inhibited");
    else if (value.topology == EDEV_FOC_3PH)
        (void)snprintf(out->row[2], sizeof(out->row[2]), "PWM permille A=%ld B=%ld C=%ld",
                       milli(value.duty_a), milli(value.duty_b), milli(value.duty_c));
    else
        (void)snprintf(out->row[2], sizeof(out->row[2]), "Winding permille A=%ld B=%ld",
                       milli(value.winding_a), milli(value.winding_b));
    return EDEV_OK;
}
edev_status_t edev_foc_shell_make_config(edev_foc_shell_t *binding,
                                       const edev_foc_shell_target_t *t,
                                       edev_shell_config_t *out)
{
    static const edev_shell_command_t commands[] = {
        {"start", command, NULL}, {"stop", command, NULL},
        {"clearfault", command, NULL}, {"current", command, NULL}, {"param", command, NULL}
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
        .help = "start | stop | clearfault | current <id_A> <iq_A> | param",
        .commands = commands, .command_count = sizeof(commands) / sizeof(commands[0]),
        .panel = panel
    };
    if (!binding || !out || !t || !t->start || !t->stop || !t->clear_fault ||
        !t->current || !t->status || !t->get_params || !t->apply_params)
        return EDEV_ERR_INVALID_ARG;
    *binding = (edev_foc_shell_t){.target = t};
    config.command_ctx = binding;
    config.panel_ctx = binding;
    *out = config;
    return EDEV_OK;
}
