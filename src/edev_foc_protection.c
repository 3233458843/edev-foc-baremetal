#include "edev_foc_internal.h"
#include "edev_foc_protection_internal.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

static bool valid_levels(bool enabled, float recover, float warn, float trip, float minimum)
{
    if (!enabled && recover == 0 && warn == 0 && trip == 0) return true;
    return isfinite(recover) && isfinite(warn) && isfinite(trip) &&
        recover >= minimum && recover < warn && warn < trip;
}

bool edev_foc_thermal_valid(const edev_foc_config_t *cfg)
{
    const edev_foc_protection_config_t *p = &cfg->protection;
    const edev_foc_thermal_limits_t *t = &p->thermal;
    if (!valid_levels(p->board_enabled, t->board_recover_c, t->board_warn_c,
                      t->board_trip_c, -273.15f) ||
        !valid_levels(p->winding_enabled, t->winding_recover_c, t->winding_warn_c,
                      t->winding_trip_c, -273.15f) ||
        !valid_levels(p->overload_enabled, t->overload_recover_a, t->overload_warn_a,
                      t->overload_trip_a, 0)) return false;
    if (!p->board_enabled && !p->winding_enabled && !p->overload_enabled) return true;
    if (p->max_gap_ms == 0 || p->max_gap_ms > INT32_MAX || p->cooldown_ms > INT32_MAX)
        return false;
    if ((p->board_enabled || p->winding_enabled) &&
        (p->max_age_ms == 0 || p->max_age_ms > INT32_MAX)) return false;
    return !p->overload_enabled || (p->thermal_tau_ms > 0 && p->thermal_tau_ms <= INT32_MAX &&
        t->overload_recover_a > 0 && t->overload_trip_a <= cfg->trip_current &&
        t->overload_warn_a * t->overload_warn_a >= FLT_MIN);
}

bool edev_foc_thermal_within(const edev_foc_thermal_limits_t *p,
                             const edev_foc_thermal_limits_t *a)
{
    return p->board_warn_c <= a->board_warn_c && p->board_trip_c <= a->board_trip_c &&
        p->board_recover_c <= a->board_recover_c && p->winding_warn_c <= a->winding_warn_c &&
        p->winding_trip_c <= a->winding_trip_c && p->winding_recover_c <= a->winding_recover_c &&
        p->overload_warn_a <= a->overload_warn_a && p->overload_trip_a <= a->overload_trip_a &&
        p->overload_recover_a <= a->overload_recover_a;
}

static void evaluate_channel(edev_foc_t *d, uint32_t bit, float value, float warn, float trip,
                             float recover, uint32_t *hot, uint32_t *unrecovered)
{
    edev_foc_protection_status_t *p = &d->status.protection;
    if (value > recover) *unrecovered |= bit;
    if (value >= trip) *hot |= bit;
    if (value > warn) {
        float fraction = value >= trip ? 0 : (trip - value) / (trip - warn);
        p->derate_reasons |= bit;
        p->allowed_current = fminf(p->allowed_current, d->config.params.current_limit * fraction);
    }
}

static void evaluate(edev_foc_t *d, uint32_t errors)
{
    const edev_foc_protection_config_t *c = &d->config.protection;
    const edev_foc_thermal_limits_t *t = &c->thermal;
    edev_foc_protection_status_t *p = &d->status.protection;
    edev_foc_protection_runtime_t *r = &d->protection;
    uint32_t unrecovered = 0;
    p->allowed_current = d->config.params.current_limit;
    p->derate_reasons = 0;
    if (c->board_enabled && p->board_valid)
        evaluate_channel(d, EDEV_FOC_FAULT_BOARD_TEMP, p->board_c, t->board_warn_c,
                         t->board_trip_c, t->board_recover_c, &errors, &unrecovered);
    if (c->winding_enabled && p->winding_valid)
        evaluate_channel(d, EDEV_FOC_FAULT_WINDING_TEMP, p->winding_c, t->winding_warn_c,
                         t->winding_trip_c, t->winding_recover_c, &errors, &unrecovered);
    if (c->overload_enabled) {
        float hottest = r->filtered_i2[0];
        if (!EDEV_FOC_IS_HALL(d->config.topology))
            hottest = fmaxf(hottest, fmaxf(r->filtered_i2[1], r->filtered_i2[2]));
        float rms = sqrtf(hottest);
        p->thermal_load = fminf(FLT_MAX, hottest / (t->overload_trip_a * t->overload_trip_a));
        evaluate_channel(d, EDEV_FOC_FAULT_OVERLOAD, rms, t->overload_warn_a,
                         t->overload_trip_a, t->overload_recover_a, &errors, &unrecovered);
    }
    r->faults |= errors;
    if (errors || (r->faults & unrecovered)) {
        r->cooling = false;
    } else if (r->faults) {
        if (!r->cooling) {
            r->cool_since_ms = r->last_ms;
            r->cooling = true;
        }
        if (r->last_ms - r->cool_since_ms >= c->cooldown_ms) {
            r->faults = 0;
            r->cooling = false;
        }
    }
    if (r->faults) p->allowed_current = 0;
    if (EDEV_FOC_IS_HALL(d->config.topology)) {
        d->ref_q = fminf(d->ref_q, p->allowed_current);
    } else {
        float magnitude = hypotf(d->ref_d, d->ref_q);
        if (magnitude > p->allowed_current) {
            float scale = p->allowed_current / magnitude;
            d->ref_d *= scale;
            d->ref_q *= scale;
        }
    }
}

void edev_foc_thermal_init(edev_foc_t *d)
{
    const edev_foc_protection_config_t *c = &d->config.protection;
    d->protection = (edev_foc_protection_runtime_t){
        .enabled = c->board_enabled || c->winding_enabled || c->overload_enabled
    };
    d->status.protection = (edev_foc_protection_status_t){
        .board_age_ms = UINT32_MAX, .winding_age_ms = UINT32_MAX,
        .allowed_current = d->protection.enabled ? 0 : d->config.params.current_limit
    };
}

void edev_foc_thermal_retune(edev_foc_t *d)
{
    if (!d->protection.enabled) {
        d->status.protection.allowed_current = d->config.params.current_limit;
    } else if (d->protection.serviced) {
        uint32_t errors = edev_foc_thermal_check(d) &
            (EDEV_FOC_FAULT_SUPERVISOR | EDEV_FOC_FAULT_TEMPERATURE_SENSOR);
        evaluate(d, errors);
    }
}

static float current_squared(float current)
{
    /* Coherent samples that already tripped hardware may exceed the supported
     * 100 kA input range. Keep their heat contribution finite across a full window. */
    if (current > 100000 || current < -100000) current = 100000;
    return current * current;
}

void edev_foc_thermal_sample(edev_foc_t *d, const edev_foc_sample_t *s)
{
    edev_foc_protection_runtime_t *r = &d->protection;
    if (!r->enabled) return;
    if (r->ticks < UINT32_MAX) ++r->ticks;
    if (!d->config.protection.overload_enabled) return;
    if (d->state == EDEV_FOC_RUNNING) r->was_driving = true;
    if (!s || r->samples == UINT32_MAX) return;
    r->sum_i2[0] += current_squared(s->ia);
    if (!EDEV_FOC_IS_HALL(d->config.topology)) {
        r->sum_i2[1] += current_squared(s->ib);
        if (d->config.topology == EDEV_FOC_3PH) r->sum_i2[2] += current_squared(s->ic);
    }
    ++r->samples;
}

uint32_t edev_foc_thermal_check(edev_foc_t *d)
{
    edev_foc_protection_runtime_t *r = &d->protection;
    if (!r->enabled) return 0;
    if (!r->serviced) return EDEV_FOC_FAULT_SUPERVISOR;
    uint32_t missing = 0;
    if (r->ticks > r->gap_ticks) missing |= EDEV_FOC_FAULT_SUPERVISOR;
    if (r->ticks > r->board_ticks) {
        d->status.protection.board_valid = false;
        d->status.protection.board_age_ms = d->config.protection.max_age_ms + 1u;
        r->sensors.board_valid = false;
        missing |= EDEV_FOC_FAULT_TEMPERATURE_SENSOR;
    }
    if (r->ticks > r->winding_ticks) {
        d->status.protection.winding_valid = false;
        d->status.protection.winding_age_ms = d->config.protection.max_age_ms + 1u;
        r->sensors.winding_valid = false;
        missing |= EDEV_FOC_FAULT_TEMPERATURE_SENSOR;
    }
    if (missing) {
        r->faults |= missing;
        r->cooling = false;
        d->status.protection.allowed_current = 0;
    }
    return r->faults;
}

/* The ADC ISR only sums each winding's squared current. Its fixed sample period
 * gives equal weight to each sample; elapsed foreground time drives the filter. */
static void update_heat(edev_foc_t *d, uint32_t elapsed)
{
    edev_foc_protection_runtime_t *r = &d->protection;
    if (!d->config.protection.overload_enabled || !elapsed) return;
    float alpha = -expm1f(-(float)elapsed / (float)d->config.protection.thermal_tau_ms);
    const unsigned windings = EDEV_FOC_IS_HALL(d->config.topology) ? 1u : 3u;
    for (unsigned phase = 0; phase < windings; ++phase) {
        double average = r->samples ? r->sum_i2[phase] / (float)r->samples : 0;
        if (!r->samples && (r->was_driving || d->state == EDEV_FOC_RUNNING))
            average = r->filtered_i2[phase]; /* Unobserved drive time earns no cooling. */
        r->filtered_i2[phase] += alpha * (average - r->filtered_i2[phase]);
        r->sum_i2[phase] = 0;
    }
    r->samples = 0;
    r->was_driving = d->state == EDEV_FOC_RUNNING;
}

static uint32_t ticks_in_ms(uint32_t ms, float dt)
{
    double ticks = (double)ms / (dt * 1000.0f);
    return ticks >= UINT32_MAX ? UINT32_MAX - 1u : (uint32_t)ticks;
}

static bool fresh(bool valid, float value, uint32_t stamp, uint32_t now, uint32_t max_age,
                  uint32_t *age)
{
    *age = valid ? now - stamp : UINT32_MAX;
    return *age <= max_age && isfinite(value) && value >= -273.15f;
}

edev_status_t edev_foc_supervise(edev_foc_t *d, uint32_t now,
                                const edev_foc_temperatures_t *temps)
{
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_RUNNING && d->state != EDEV_FOC_READY &&
        d->state != EDEV_FOC_FAULT) return EDEV_ERR_INVALID_STATE;
    const edev_foc_protection_config_t *c = &d->config.protection;
    edev_foc_protection_runtime_t *r = &d->protection;
    edev_foc_protection_status_t *p = &d->status.protection;
    if (!r->enabled) return EDEV_OK;
    uint32_t elapsed = r->serviced ? now - r->last_ms : 0;
    uint32_t errors = elapsed > c->max_gap_ms ? EDEV_FOC_FAULT_SUPERVISOR : 0;
    if (elapsed > INT32_MAX) {
        evaluate(d, EDEV_FOC_FAULT_SUPERVISOR);
        return edev_foc_thermal_update_faults(d, r->faults);
    }
    update_heat(d, elapsed);
    if (!r->serviced || elapsed > 0) r->ticks = 0;
    r->serviced = true;
    r->last_ms = now;
    if (temps) r->sensors = *temps;
    p->board_c = r->sensors.board_c;
    p->winding_c = r->sensors.winding_c;
    p->board_valid = c->board_enabled && fresh(r->sensors.board_valid, p->board_c,
        r->sensors.board_time_ms, now, c->max_age_ms, &p->board_age_ms);
    p->winding_valid = c->winding_enabled && fresh(r->sensors.winding_valid, p->winding_c,
        r->sensors.winding_time_ms, now, c->max_age_ms, &p->winding_age_ms);
    if ((c->board_enabled && !p->board_valid) || (c->winding_enabled && !p->winding_valid))
        errors |= EDEV_FOC_FAULT_TEMPERATURE_SENSOR;
    /* Once expired, a retained reading must never regain validity at clock wrap. */
    r->sensors.board_valid = p->board_valid;
    r->sensors.winding_valid = p->winding_valid;
    r->board_ticks = p->board_valid ?
        ticks_in_ms(c->max_age_ms - p->board_age_ms, d->config.dt) : UINT32_MAX;
    r->winding_ticks = p->winding_valid ?
        ticks_in_ms(c->max_age_ms - p->winding_age_ms, d->config.dt) : UINT32_MAX;
    r->gap_ticks = ticks_in_ms(c->max_gap_ms, d->config.dt);
    if (r->ticks > r->gap_ticks) errors |= EDEV_FOC_FAULT_SUPERVISOR;
    if (r->ticks > r->board_ticks || r->ticks > r->winding_ticks)
        errors |= EDEV_FOC_FAULT_TEMPERATURE_SENSOR;
    evaluate(d, errors);
    return edev_foc_thermal_update_faults(d, r->faults);
}
