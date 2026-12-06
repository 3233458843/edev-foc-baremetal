#include "edev_foc_internal.h"
#include <math.h>

#define INV_SQRT3 0.57735026919f
#define SQRT3_OVER_2 0.86602540378f

static float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

#if !EDEV_FOC_SINGLE_HALL_ONLY
void edev_foc_stationary_current(edev_foc_topology_t topology, const edev_foc_sample_t *s,
                                 float *alpha, float *beta)
{
    if (topology == EDEV_FOC_STEPPER_2PH) {
        *alpha = s->ia;
        *beta = s->ib;
    } else {
        *alpha = (2.0f * s->ia - s->ib - s->ic) / 3.0f;
        *beta = (s->ib - s->ic) * INV_SQRT3;
    }
}
#endif

float edev_foc_voltage_limit(const edev_foc_config_t *c, float bus_voltage)
{
    const float available = 1.0f - 2.0f * c->duty_margin;
    if (EDEV_FOC_SINGLE_HALL_ONLY || c->topology != EDEV_FOC_3PH)
        return bus_voltage * available;
    return bus_voltage * INV_SQRT3 * available;
}

edev_status_t edev_foc_stage_output(edev_foc_t *d, float alpha, float beta, float bus_voltage)
{
    const float margin = d->config.duty_margin;
    edev_status_t rc;
    if (EDEV_FOC_IS_HALL(d->config.topology)) {
        const int polarity = (alpha > 0) - (alpha < 0);
        const float duty = fminf(fabsf(alpha) / bus_voltage, 1.0f - 2.0f * margin);
        rc = d->ops->bridge(d->ctx, polarity, duty);
        if (rc == EDEV_OK) {
            d->status.bridge_polarity = polarity;
            d->status.bridge_duty = duty;
        }
    } else if (d->config.topology == EDEV_FOC_STEPPER_2PH) {
        const float available = 1.0f - 2.0f * margin;
        const float a = clamp(alpha / bus_voltage, -available, available);
        const float b = clamp(beta / bus_voltage, -available, available);
        rc = d->ops->winding(d->ctx, a, b);
        if (rc == EDEV_OK) {
            d->status.winding_a = a;
            d->status.winding_b = b;
        }
    } else {
        const float va = alpha;
        const float vb = -0.5f * alpha + SQRT3_OVER_2 * beta;
        const float vc = -0.5f * alpha - SQRT3_OVER_2 * beta;
        const float common = 0.5f * (fmaxf(va, fmaxf(vb, vc)) + fminf(va, fminf(vb, vc)));
        const float a = clamp(0.5f + (va - common) / bus_voltage, margin, 1.0f - margin);
        const float b = clamp(0.5f + (vb - common) / bus_voltage, margin, 1.0f - margin);
        const float c = clamp(0.5f + (vc - common) / bus_voltage, margin, 1.0f - margin);
        rc = d->ops->pwm(d->ctx, a, b, c);
        if (rc == EDEV_OK) {
            d->status.duty_a = a;
            d->status.duty_b = b;
            d->status.duty_c = c;
        }
    }
    return rc;
}
