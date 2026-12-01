#include "edev_foc_internal.h"
#include <math.h>
#include <stddef.h>

static float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

static bool valid_params(const edev_foc_params_t *p, float trip_current)
{
    return p && isfinite(p->kp_d) && p->kp_d >= 0 && p->kp_d <= 100000 &&
        isfinite(p->kp_q) && p->kp_q >= 0 && p->kp_q <= 100000 &&
        isfinite(p->ki_d) && p->ki_d >= 0 && p->ki_d <= 1000000 &&
        isfinite(p->ki_q) && p->ki_q >= 0 && p->ki_q <= 1000000 &&
        isfinite(p->current_limit) && p->current_limit > 0 &&
        p->current_limit < trip_current;
}

static bool valid_config(const edev_foc_config_t *c)
{
    return c && isfinite(c->dt) && c->dt > 0 && c->dt <= 0.01f &&
        isfinite(c->trip_current) && c->trip_current <= 100000 &&
        valid_params(&c->params, c->trip_current) &&
        isfinite(c->bus_min) && c->bus_min > 0 &&
        isfinite(c->bus_max) && c->bus_max > c->bus_min && c->bus_max <= 100000 &&
        isfinite(c->duty_margin) && c->duty_margin >= 0 && c->duty_margin < 0.5f &&
        (c->topology == EDEV_FOC_3PH || c->topology == EDEV_FOC_STEPPER_2PH);
}

static void reset_controller(edev_foc_t *d)
{
    d->ref_d = d->ref_q = d->integral_d = d->integral_q = 0;
}

static edev_status_t trip(edev_foc_t *d, edev_status_t primary)
{
    edev_status_t cleanup = d->ops->gate(d->ctx, false);
    d->status.sample_valid = false;
    reset_controller(d);
    d->status.last_error = primary;
    d->status.cleanup_error = cleanup;
    d->state = cleanup == EDEV_OK ? EDEV_FOC_FAULT : EDEV_FOC_CLEANUP;
    return primary;
}

edev_status_t edev_foc_init(edev_foc_t *d, const edev_foc_config_t *c,
                            const edev_foc_ops_t *ops, void *ctx)
{
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_OFF) return EDEV_ERR_INVALID_STATE;
    if (!valid_config(c) || !ops || !ops->gate) return EDEV_ERR_INVALID_ARG;
    if ((c->topology == EDEV_FOC_3PH && !ops->pwm) ||
        (c->topology == EDEV_FOC_STEPPER_2PH && !ops->winding))
        return EDEV_ERR_UNSUPPORTED;
    d->config = *c;
    d->ops = ops;
    d->ctx = ctx;
    reset_controller(d);
    d->status = (edev_foc_status_t){.topology = c->topology};
    rc = ops->gate(ctx, false);
    d->state = rc == EDEV_OK ? EDEV_FOC_READY : EDEV_FOC_CLEANUP;
    d->status.last_error = d->status.cleanup_error = rc;
    return rc;
}

edev_status_t edev_foc_deinit(edev_foc_t *d)
{
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state == EDEV_FOC_OFF) return EDEV_OK;
    rc = d->ops->gate(d->ctx, false);
    d->status.sample_valid = false;
    reset_controller(d);
    d->status.cleanup_error = rc;
    if (rc != EDEV_OK) {
        d->state = EDEV_FOC_CLEANUP;
        return rc;
    }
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
    reset_controller(d);
    rc = edev_foc_stage_output(d, 0, 0, 1);
    if (rc != EDEV_OK) return trip(d, rc);
    rc = d->ops->gate(d->ctx, true);
    if (rc != EDEV_OK) return trip(d, rc);
    d->state = EDEV_FOC_RUNNING;
    return EDEV_OK;
}

edev_status_t edev_foc_stop(edev_foc_t *d)
{
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state == EDEV_FOC_OFF) return EDEV_ERR_INVALID_STATE;
    rc = d->ops->gate(d->ctx, false);
    d->status.sample_valid = false;
    reset_controller(d);
    d->status.cleanup_error = rc;
    if (rc != EDEV_OK) {
        d->state = EDEV_FOC_CLEANUP;
        return rc;
    }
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
    rc = edev_foc_stop(d);
    if (rc != EDEV_OK) return rc;
    d->status.last_error = EDEV_OK;
    d->state = EDEV_FOC_READY;
    return EDEV_OK;
}

edev_status_t edev_foc_set_current(edev_foc_t *d, float id, float iq)
{
    if (!d || !isfinite(id) || !isfinite(iq)) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY && d->state != EDEV_FOC_RUNNING)
        return EDEV_ERR_INVALID_STATE;
    if (hypotf(id, iq) > d->config.params.current_limit) return EDEV_ERR_INVALID_ARG;
    d->ref_d = id;
    d->ref_q = iq;
    return EDEV_OK;
}

static edev_status_t check_sample(const edev_foc_config_t *c, const edev_foc_sample_t *s)
{
    const bool three_phase = c->topology == EDEV_FOC_3PH;
    if (!s || !isfinite(s->ia) || !isfinite(s->ib) || (three_phase && !isfinite(s->ic)) ||
        !isfinite(s->bus_voltage) || !isfinite(s->electrical_angle) ||
        fabsf(s->electrical_angle) > 6.28318530718f)
        return EDEV_ERR_INVALID_ARG;
    if (s->hardware_fault || s->bus_voltage < c->bus_min || s->bus_voltage > c->bus_max ||
        fabsf(s->ia) >= c->trip_current || fabsf(s->ib) >= c->trip_current ||
        (three_phase && fabsf(s->ic) >= c->trip_current))
        return EDEV_ERR_IO;
    return EDEV_OK;
}

edev_status_t edev_foc_step(edev_foc_t *d, const edev_foc_sample_t *s)
{
    float alpha, beta, cs, sn, id, iq, ed, eq, nd, nq, vd, vq;
    float limit, mag, scale;
    const edev_foc_params_t *p;
    edev_status_t rc;
    if (!d) return EDEV_ERR_INVALID_ARG;
    if (d->state != EDEV_FOC_READY && d->state != EDEV_FOC_RUNNING)
        return EDEV_ERR_INVALID_STATE;
    rc = check_sample(&d->config, s);
    if (rc != EDEV_OK) {
        d->status.sample_valid = false;
        if (d->state == EDEV_FOC_RUNNING) return trip(d, rc);
        d->status.last_error = rc;
        return rc;
    }
    if (d->state == EDEV_FOC_READY) d->status.last_error = EDEV_OK;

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
        if (rc != EDEV_OK) return trip(d, rc);
    }
    d->status.id = id;
    d->status.iq = iq;
    d->status.sample_valid = true;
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
    if (!valid_params(p, d->config.trip_current)) return EDEV_ERR_INVALID_ARG;
    d->config.params = *p;
    reset_controller(d);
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
