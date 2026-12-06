#include "edev_foc_internal.h"
#include "edev_foc_protection_internal.h"
#include <math.h>
#include <stddef.h>

static float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

static bool valid_params(const edev_foc_params_t *p, const edev_foc_config_t *cfg)
{
    return p && isfinite(p->kp_d) && p->kp_d >= 0 && p->kp_d <= 100000 &&
        isfinite(p->kp_q) && p->kp_q >= 0 && p->kp_q <= 100000 &&
        isfinite(p->ki_d) && p->ki_d >= 0 && p->ki_d <= 1000000 &&
        isfinite(p->ki_q) && p->ki_q >= 0 && p->ki_q <= 1000000 &&
        isfinite(p->current_limit) && p->current_limit > 0 &&
        p->current_limit < cfg->trip_current &&
        (cfg->max_current_limit == 0 || p->current_limit <= cfg->max_current_limit);
}

static bool valid_topology(const edev_foc_config_t *c)
{
    if (!EDEV_FOC_IS_HALL(c->topology))
        return c->topology == EDEV_FOC_3PH || c->topology == EDEV_FOC_STEPPER_2PH;
    const edev_foc_hall_config_t *h = &c->hall;
    return h->debounce_ticks > 0 && h->startup_timeout_ticks >= h->debounce_ticks &&
        h->run_timeout_ticks >= h->debounce_ticks && isfinite(h->ramp_a_per_s) &&
        h->ramp_a_per_s > 0 && h->ramp_a_per_s * c->dt > 0;
}

static bool valid_config(const edev_foc_config_t *c)
{
    return c && isfinite(c->dt) && c->dt > 0 && c->dt <= 0.01f &&
        isfinite(c->trip_current) && c->trip_current <= 100000 &&
        isfinite(c->max_current_limit) && c->max_current_limit >= 0 &&
        valid_params(&c->params, c) &&
        isfinite(c->bus_min) && c->bus_min > 0 &&
        isfinite(c->bus_max) && c->bus_max > c->bus_min && c->bus_max <= 100000 &&
        isfinite(c->bus_hysteresis) && c->bus_hysteresis >= 0 &&
        c->bus_hysteresis < (c->bus_max - c->bus_min) * 0.5f &&
        edev_foc_thermal_valid(c) &&
        isfinite(c->duty_margin) && c->duty_margin >= 0 && c->duty_margin < 0.5f &&
        valid_topology(c);
}

static void reset_hall_drive(edev_foc_t *d)
{
    d->status.hall_edges = d->status.hall_edge_age_ticks = 0;
    d->status.winding_target = d->integral_q = 0;
}

static void reset_controller(edev_foc_t *d)
{
    d->status.requested_d = d->status.requested_q = 0;
    d->ref_d = d->ref_q = d->integral_d = d->integral_q = 0;
    reset_hall_drive(d);
}

static uint32_t live_faults(const edev_foc_t *d)
{
    return d->sample_faults | d->external_faults | d->thermal_faults |
        (d->status.active_faults & (EDEV_FOC_FAULT_GATE_OFF | EDEV_FOC_FAULT_OUTPUT));
}

/* First cause and observations stay frozen until a new episode begins. */
static void record_faults(edev_foc_t *d, uint32_t bits, edev_status_t primary,
                          const edev_foc_sample_t *sample, bool coherent)
{
    d->status.active_faults = bits;
    if (!bits) {
        if (d->state == EDEV_FOC_READY) {
            d->episode_open = false;
            d->status.last_error = EDEV_OK;
        }
        return;
    }
    if (!d->episode_open) {
        d->status.first_gate_off_attempted = false;
        d->status.first_gate_off_error = EDEV_OK;
        d->status.first_faults = bits;
        d->status.first_sample = sample ? *sample : (edev_foc_sample_t){0};
        d->status.first_sample_valid = sample && coherent;
        d->status.first_protection = d->status.protection;
        d->status.seen_faults = 0;
        d->status.last_error = primary;
        d->episode_open = true;
    }
    d->status.seen_faults |= bits;
    d->status.sample_valid = false;
    d->recovery_sample = false;
    d->status.hall_qualified = false;
    d->hall_candidate_ticks = 0;
}

static edev_status_t inhibit(edev_foc_t *d)
{
    edev_status_t rc = d->ops->gate(d->ctx, false);
    d->status.cleanup_error = rc;
    d->status.gate_off_confirmed = rc == EDEV_OK;
    if (rc != EDEV_OK) {
        record_faults(d, live_faults(d) | EDEV_FOC_FAULT_GATE_OFF, rc, NULL, false);
        d->state = EDEV_FOC_CLEANUP;
    } else {
        d->status.active_faults &= ~EDEV_FOC_FAULT_GATE_OFF;
    }
    if (d->episode_open && !d->status.first_gate_off_attempted) {
        d->status.first_gate_off_attempted = true;
        d->status.first_gate_off_error = rc;
    }
    d->status.sample_valid = false;
    d->recovery_sample = false;
    d->status.hall_qualified = false;
    d->hall_candidate_ticks = 0;
    reset_controller(d);
    return rc;
}

static edev_status_t diagnose(edev_foc_t *d, uint32_t bits, edev_status_t primary,
                              const edev_foc_sample_t *sample, bool coherent, bool trip)
{
    record_faults(d, bits, primary, sample, coherent);
    if (trip && bits && inhibit(d) == EDEV_OK) d->state = EDEV_FOC_FAULT;
    return bits ? primary : EDEV_OK;
}

static edev_foc_tuning_t current_tuning(const edev_foc_t *d)
{
    return (edev_foc_tuning_t){
        .params = d->config.params, .trip_current = d->config.trip_current,
        .bus_min = d->config.bus_min, .bus_max = d->config.bus_max,
        .bus_hysteresis = d->config.bus_hysteresis, .thermal = d->config.protection.thermal,
        .version = d->tuning_version
    };
}

edev_status_t edev_foc_init(edev_foc_t *d, const edev_foc_config_t *c,
                            const edev_foc_ops_t *ops, void *ctx)
{
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_OFF) return EDEV_ERR_INVALID_STATE;
    if (EDEV_FOC_SINGLE_HALL_ONLY && c && c->topology != EDEV_FOC_SINGLE_HALL)
        return EDEV_ERR_UNSUPPORTED;
    if (!valid_config(c) || !ops || !ops->gate) return EDEV_ERR_INVALID_ARG;
    if ((c->topology == EDEV_FOC_3PH && !ops->pwm) ||
        (c->topology == EDEV_FOC_STEPPER_2PH && !ops->winding) ||
        (c->topology == EDEV_FOC_SINGLE_HALL && !ops->bridge))
        return EDEV_ERR_UNSUPPORTED;
    *d = (edev_foc_t){
        .config = *c, .ops = ops, .ctx = ctx, .status = {.topology = c->topology},
        .tuning_version = d->tuning_version + 1u
    };
    d->initial_tuning = current_tuning(d);
    edev_foc_thermal_init(d);
    rc = inhibit(d);
    d->state = rc == EDEV_OK ? EDEV_FOC_READY : EDEV_FOC_CLEANUP;
    d->status.last_error = d->status.cleanup_error = rc;
    return rc;
}

edev_status_t edev_foc_deinit(edev_foc_t *d)
{
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state == EDEV_FOC_OFF) return EDEV_OK;
    rc = inhibit(d);
    if (rc != EDEV_OK) return rc;
    d->state = EDEV_FOC_OFF;
    d->ops = NULL;
    d->ctx = NULL;
    return EDEV_OK;
}

edev_status_t edev_foc_start(edev_foc_t *d)
{
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY || !d->status.sample_valid)
        return EDEV_ERR_INVALID_STATE;
    d->thermal_faults = edev_foc_thermal_check(d);
    if (diagnose(d, live_faults(d), EDEV_ERR_IO, &d->last_sample, true, false) != EDEV_OK)
        return EDEV_ERR_INVALID_STATE;
    reset_controller(d);
    rc = edev_foc_stage_output(d, 0, 0, 1);
    if (rc == EDEV_OK) rc = d->ops->gate(d->ctx, true);
    if (rc != EDEV_OK)
        return diagnose(d, EDEV_FOC_FAULT_OUTPUT, rc, &d->last_sample, true, true);
    d->status.gate_off_confirmed = false;
    d->state = EDEV_FOC_RUNNING;
    return EDEV_OK;
}

edev_status_t edev_foc_stop(edev_foc_t *d)
{
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state == EDEV_FOC_OFF) return EDEV_ERR_INVALID_STATE;
    rc = inhibit(d);
    if (rc != EDEV_OK) return rc;
    if (d->state == EDEV_FOC_CLEANUP || d->state == EDEV_FOC_FAULT)
        d->state = EDEV_FOC_FAULT;
    else d->state = EDEV_FOC_READY;
    return EDEV_OK;
}

edev_status_t edev_foc_clear_fault(edev_foc_t *d)
{
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_FAULT) return EDEV_ERR_INVALID_STATE;
    d->thermal_faults = edev_foc_thermal_check(d);
    if (diagnose(d, live_faults(d), EDEV_ERR_IO, NULL, false, false) != EDEV_OK ||
        !d->recovery_sample) return EDEV_ERR_INVALID_STATE;
    rc = edev_foc_stop(d);
    if (rc != EDEV_OK) return rc;
    d->episode_open = false;
    d->status.last_error = EDEV_OK;
    d->state = EDEV_FOC_READY;
    return EDEV_OK;
}

edev_status_t edev_foc_set_current(edev_foc_t *d, float id, float iq)
{
    if (!d || !isfinite(id) || !isfinite(iq)) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY && d->state != EDEV_FOC_RUNNING)
        return EDEV_ERR_INVALID_STATE;
    if (EDEV_FOC_IS_HALL(d->config.topology)) return EDEV_ERR_UNSUPPORTED;
    float magnitude = hypotf(id, iq);
    if (magnitude > d->config.params.current_limit) return EDEV_ERR_INVALID_ARG;
    d->status.requested_d = id;
    d->status.requested_q = iq;
    if (magnitude > d->status.protection.allowed_current) {
        float ratio = d->status.protection.allowed_current / magnitude;
        id *= ratio;
        iq *= ratio;
    }
    d->ref_d = id;
    d->ref_q = iq;
    return EDEV_OK;
}

edev_status_t edev_foc_set_winding_current(edev_foc_t *d, float amps)
{
    if (!d || !isfinite(amps) || amps < 0) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY && d->state != EDEV_FOC_RUNNING)
        return EDEV_ERR_INVALID_STATE;
    if (!EDEV_FOC_IS_HALL(d->config.topology)) return EDEV_ERR_UNSUPPORTED;
    if (amps > d->config.params.current_limit) return EDEV_ERR_INVALID_ARG;
    d->status.requested_q = amps;
    d->ref_q = fminf(amps, d->status.protection.allowed_current);
    return EDEV_OK;
}

static uint32_t phase_fault(float current, float trip, uint32_t phase, uint32_t previous)
{
    if (!isfinite(current)) return EDEV_FOC_FAULT_SAMPLE | (phase & previous);
    return fabsf(current) >= trip ? phase : 0;
}

static uint32_t check_sample(const edev_foc_t *d, const edev_foc_sample_t *s)
{
    const edev_foc_config_t *c = &d->config;
    const bool hall = EDEV_FOC_IS_HALL(c->topology);
    uint32_t bits = 0;
    if (!s) return EDEV_FOC_FAULT_SAMPLE | d->sample_faults;
    bits |= phase_fault(s->ia, c->trip_current, EDEV_FOC_FAULT_PHASE_A, d->sample_faults);
    if (!hall)
        bits |= phase_fault(s->ib, c->trip_current, EDEV_FOC_FAULT_PHASE_B, d->sample_faults);
    if (!hall && c->topology == EDEV_FOC_3PH)
        bits |= phase_fault(s->ic, c->trip_current, EDEV_FOC_FAULT_PHASE_C, d->sample_faults);
    if (hall && !s->hall_valid) bits |= EDEV_FOC_FAULT_HALL_INVALID | EDEV_FOC_FAULT_SAMPLE;
    if (!hall && (!isfinite(s->electrical_angle) || fabsf(s->electrical_angle) > 6.28318530718f))
        bits |= EDEV_FOC_FAULT_SAMPLE;
    if (s->hardware_fault) bits |= EDEV_FOC_FAULT_HARDWARE;
    if (!isfinite(s->bus_voltage)) {
        bits |= EDEV_FOC_FAULT_SAMPLE | (d->sample_faults & (EDEV_FOC_FAULT_BUS_UV | EDEV_FOC_FAULT_BUS_OV));
    } else {
        float uv = c->bus_min, ov = c->bus_max;
        if (d->sample_faults & EDEV_FOC_FAULT_BUS_UV) uv += c->bus_hysteresis;
        if (d->sample_faults & EDEV_FOC_FAULT_BUS_OV) ov -= c->bus_hysteresis;
        if (s->bus_voltage < uv) bits |= EDEV_FOC_FAULT_BUS_UV;
        if (s->bus_voltage > ov) bits |= EDEV_FOC_FAULT_BUS_OV;
    }
    return bits;
}

edev_status_t edev_foc_report_fault(edev_foc_t *d, uint32_t bits)
{
    if (!d || (bits & ~(EDEV_FOC_FAULT_HARDWARE | EDEV_FOC_FAULT_SAMPLE_TIMEOUT)))
        return EDEV_ERR_INVALID_ARG;
    if (d->state == EDEV_FOC_OFF) return EDEV_ERR_INVALID_STATE;
    d->external_faults = bits;
    return diagnose(d, live_faults(d), EDEV_ERR_IO, NULL, false, d->state == EDEV_FOC_RUNNING);
}

edev_status_t edev_foc_thermal_update_faults(edev_foc_t *d, uint32_t bits)
{
    d->thermal_faults = bits;
    return diagnose(d, live_faults(d), EDEV_ERR_IO,
                    d->status.sample_valid ? &d->last_sample : NULL,
                    d->status.sample_valid, d->state == EDEV_FOC_RUNNING);
}

/* Binary input has exactly one possible opposite level. The initial level
 * needs the same qualification as an edge, but never counts as motion. */
static bool qualify_hall(edev_foc_t *d, bool level)
{
    if (d->status.hall_qualified && level == d->status.hall_level) {
        d->hall_candidate_ticks = 0;
        return false;
    }
    if (level != d->hall_candidate) {
        d->hall_candidate = level;
        d->hall_candidate_ticks = 0;
    }
    if (++d->hall_candidate_ticks < d->config.hall.debounce_ticks) return false;
    bool edge = d->status.hall_qualified;
    d->status.hall_level = level;
    d->status.hall_qualified = true;
    d->hall_candidate_ticks = 0;
    return edge;
}

static uint32_t monitor_hall(edev_foc_t *d, bool level)
{
    bool edge = qualify_hall(d, level);
    if (d->state != EDEV_FOC_RUNNING || d->ref_q <= 0) return 0;
    if (edge) {
        if (d->status.hall_edges < UINT32_MAX) ++d->status.hall_edges;
        d->status.hall_edge_age_ticks = 0;
        return 0;
    }
    const edev_foc_hall_config_t *h = &d->config.hall;
    bool started = d->status.hall_edges != 0;
    if (++d->status.hall_edge_age_ticks < (started ? h->run_timeout_ticks : h->startup_timeout_ticks))
        return 0;
    return started ? EDEV_FOC_FAULT_HALL_STALL : EDEV_FOC_FAULT_HALL_STARTUP;
}

static edev_status_t hall_step(edev_foc_t *d, const edev_foc_sample_t *s)
{
    if (d->state == EDEV_FOC_RUNNING) {
        float voltage = 0;
        if (d->ref_q > 0) {
            const edev_foc_config_t *c = &d->config;
            int polarity = (d->status.hall_level != c->hall.invert) ? 1 : -1;
            float limit = edev_foc_voltage_limit(c, s->bus_voltage);
            d->status.winding_target = fminf(d->ref_q,
                d->status.winding_target + c->hall.ramp_a_per_s * c->dt);
            float error = d->status.winding_target - polarity * s->ia;
            float next = clamp(d->integral_q + c->params.ki_q * error * c->dt, 0, limit);
            float output = c->params.kp_q * error + next;
            if ((output <= limit || error < 0) && (output >= 0 || error > 0))
                d->integral_q = next;
            voltage = polarity * clamp(output, 0, limit);
        } else {
            reset_hall_drive(d);
        }
        edev_status_t rc = edev_foc_stage_output(d, voltage, 0, s->bus_voltage);
        if (rc != EDEV_OK) return rc;
    }
    d->status.winding_current = s->ia;
    return EDEV_OK;
}

#if !EDEV_FOC_SINGLE_HALL_ONLY
static edev_status_t vector_step(edev_foc_t *d, const edev_foc_sample_t *s)
{
    float alpha, beta, cs, sn, id, iq, ed, eq, nd, nq, vd, vq;
    float limit, mag, scale;
    const edev_foc_params_t *p;
    edev_status_t rc;
    edev_foc_stationary_current(d->config.topology, s, &alpha, &beta);
    cs = cosf(s->electrical_angle);
    sn = sinf(s->electrical_angle);
    id = alpha * cs + beta * sn;
    iq = -alpha * sn + beta * cs;
    if (d->state == EDEV_FOC_RUNNING) {
        p = &d->config.params;
        ed = d->ref_d - id;
        eq = d->ref_q - iq;
        limit = edev_foc_voltage_limit(&d->config, s->bus_voltage);
        nd = clamp(d->integral_d + p->ki_d * ed * d->config.dt, -limit, limit);
        nq = clamp(d->integral_q + p->ki_q * eq * d->config.dt, -limit, limit);
        vd = p->kp_d * ed + nd;
        vq = p->kp_q * eq + nq;
        mag = hypotf(vd, vq);
        scale = mag > limit ? limit / mag : 1.0f;
        if (scale == 1.0f || ed * vd <= 0) d->integral_d = nd;
        if (scale == 1.0f || eq * vq <= 0) d->integral_q = nq;
        vd *= scale;
        vq *= scale;
        rc = edev_foc_stage_output(d, vd * cs - vq * sn, vd * sn + vq * cs, s->bus_voltage);
        if (rc != EDEV_OK) return rc;
    }
    d->status.id = id;
    d->status.iq = iq;
    return EDEV_OK;
}
#endif

edev_status_t edev_foc_step(edev_foc_t *d, const edev_foc_sample_t *s)
{
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY && d->state != EDEV_FOC_RUNNING && d->state != EDEV_FOC_FAULT)
        return EDEV_ERR_INVALID_STATE;
    bool hall = EDEV_FOC_IS_HALL(d->config.topology);
    d->sample_faults = check_sample(d, s);
    if (hall && !(d->sample_faults & EDEV_FOC_FAULT_SAMPLE))
        d->sample_faults |= monitor_hall(d, s->hall_level);
    if (d->protection.enabled) {
        edev_foc_thermal_sample(d, (d->sample_faults & EDEV_FOC_FAULT_SAMPLE) ? NULL : s);
        d->thermal_faults = edev_foc_thermal_check(d);
    }
    if (d->state == EDEV_FOC_FAULT && !d->sample_faults)
        d->status.active_faults &= ~EDEV_FOC_FAULT_OUTPUT;
    if (live_faults(d)) {
        bool coherent = !(d->sample_faults & EDEV_FOC_FAULT_SAMPLE);
        return diagnose(d, live_faults(d), coherent ? EDEV_ERR_IO : EDEV_ERR_INVALID_ARG,
                        s, coherent, d->state == EDEV_FOC_RUNNING);
    }
    if (d->status.active_faults || d->state == EDEV_FOC_READY)
        record_faults(d, 0, EDEV_OK, NULL, false);
    if (d->protection.enabled || d->state == EDEV_FOC_READY)
        d->last_sample = *s; /* Foreground thermal trips and start-stage errors use this snapshot. */
#if EDEV_FOC_SINGLE_HALL_ONLY
    edev_status_t rc = hall_step(d, s);
#else
    edev_status_t rc = hall ? hall_step(d, s) : vector_step(d, s);
#endif
    if (rc != EDEV_OK) return diagnose(d, EDEV_FOC_FAULT_OUTPUT, rc, s, true, true);
    d->status.sample_valid = !hall || d->status.hall_qualified;
    if (d->state == EDEV_FOC_FAULT) d->recovery_sample = d->status.sample_valid;
    ++d->status.sample_sequence;
    return EDEV_OK;
}

edev_status_t edev_foc_get_params(const edev_foc_t *d, edev_foc_params_t *out)
{
    if (!d || !out) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY && d->state != EDEV_FOC_RUNNING)
        return EDEV_ERR_INVALID_STATE;
    *out = d->config.params;
    return EDEV_OK;
}

edev_status_t edev_foc_apply_params(edev_foc_t *d, const edev_foc_params_t *p)
{
    if (!d || !p) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY) return EDEV_ERR_INVALID_STATE;
    if (!valid_params(p, &d->config)) return EDEV_ERR_INVALID_ARG;
    d->config.params = *p;
    ++d->tuning_version;
    reset_controller(d);
    edev_foc_thermal_retune(d);
    return EDEV_OK;
}

edev_status_t edev_foc_apply_params_if(edev_foc_t *d, const edev_foc_params_t *expected,
                                      const edev_foc_params_t *p)
{
    const edev_foc_params_t *active;
    if (!d || !expected || !p) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY) return EDEV_ERR_INVALID_STATE;
    active = &d->config.params;
    if (active->kp_d != expected->kp_d || active->ki_d != expected->ki_d ||
        active->kp_q != expected->kp_q || active->ki_q != expected->ki_q ||
        active->current_limit != expected->current_limit)
        return EDEV_ERR_CONFLICT;
    return edev_foc_apply_params(d, p);
}

edev_status_t edev_foc_get_tuning(const edev_foc_t *d, edev_foc_tuning_t *out)
{
    if (!d || !out) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY && d->state != EDEV_FOC_RUNNING) return EDEV_ERR_INVALID_STATE;
    *out = current_tuning(d);
    return EDEV_OK;
}

edev_status_t edev_foc_apply_tuning_if(edev_foc_t *d, const edev_foc_tuning_t *expected,
                                       const edev_foc_tuning_t *next)
{
    edev_foc_config_t candidate;
    if (!d || !expected || !next) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY) return EDEV_ERR_INVALID_STATE;
    if (expected->version != d->tuning_version) return EDEV_ERR_CONFLICT;
    candidate = d->config;
    candidate.params = next->params;
    candidate.trip_current = next->trip_current;
    candidate.bus_min = next->bus_min;
    candidate.bus_max = next->bus_max;
    candidate.bus_hysteresis = next->bus_hysteresis;
    candidate.protection.thermal = next->thermal;
    if (!valid_config(&candidate) || next->trip_current > d->initial_tuning.trip_current ||
        next->bus_min < d->initial_tuning.bus_min || next->bus_max > d->initial_tuning.bus_max ||
        next->bus_hysteresis < d->initial_tuning.bus_hysteresis ||
        !edev_foc_thermal_within(&next->thermal, &d->initial_tuning.thermal))
        return EDEV_ERR_INVALID_ARG;
    d->config = candidate;
    ++d->tuning_version;
    reset_controller(d);
    d->status.sample_valid = false;
    edev_foc_thermal_retune(d);
    edev_foc_thermal_update_faults(d, edev_foc_thermal_check(d));
    return EDEV_OK;
}

edev_status_t edev_foc_get_status(const edev_foc_t *d, edev_foc_status_t *out)
{
    edev_foc_status_t value;
    if (!d || !out) return EDEV_ERR_INVALID_ARG;
    value = d->status;
    value.state = d->state;
    value.ref_d = d->ref_d;
    value.ref_q = d->ref_q;
    *out = value;
    return EDEV_OK;
}
