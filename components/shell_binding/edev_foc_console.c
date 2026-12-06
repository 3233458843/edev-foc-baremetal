#include "edev_foc_console.h"
#include <stddef.h>

static edev_status_t start(void *ctx)
{
    edev_foc_console_t *c = ctx;
    uintptr_t key = c->port.enter(c->port.ctx);
    edev_status_t rc = edev_foc_start(c->motor);
    c->port.leave(c->port.ctx, key);
    return rc;
}
static edev_status_t stop(void *ctx)
{
    edev_foc_console_t *c = ctx;
    uintptr_t key = c->port.enter(c->port.ctx);
    edev_status_t rc = edev_foc_stop(c->motor);
    c->port.leave(c->port.ctx, key);
    return rc;
}
static edev_status_t clear(void *ctx)
{
    edev_foc_console_t *c = ctx;
    uintptr_t key = c->port.enter(c->port.ctx);
    edev_status_t rc = edev_foc_clear_fault(c->motor);
    c->port.leave(c->port.ctx, key);
    return rc;
}
static edev_status_t current(void *ctx, float d, float q)
{
    edev_foc_console_t *c = ctx;
    uintptr_t key = c->port.enter(c->port.ctx);
    edev_status_t rc = edev_foc_set_current(c->motor, d, q);
    c->port.leave(c->port.ctx, key);
    return rc;
}
static edev_status_t status(void *ctx, edev_foc_status_t *out)
{
    edev_foc_console_t *c = ctx;
    uintptr_t key = c->port.enter(c->port.ctx);
    edev_status_t rc = edev_foc_get_status(c->motor, out);
    c->port.leave(c->port.ctx, key);
    return rc;
}
static edev_status_t winding_current(void *ctx, float amps)
{
    edev_foc_console_t *c = ctx;
    uintptr_t key = c->port.enter(c->port.ctx);
    edev_status_t rc = edev_foc_set_winding_current(c->motor, amps);
    c->port.leave(c->port.ctx, key);
    return rc;
}
static edev_status_t get_tuning(void *ctx, edev_foc_tuning_t *out)
{
    edev_foc_console_t *c = ctx;
    uintptr_t key = c->port.enter(c->port.ctx);
    edev_status_t rc = edev_foc_get_tuning(c->motor, out);
    c->port.leave(c->port.ctx, key);
    return rc;
}
static edev_status_t apply_tuning(void *ctx, const edev_foc_tuning_t *expected,
                                  const edev_foc_tuning_t *pending)
{
    edev_foc_console_t *c = ctx;
    uintptr_t key = c->port.enter(c->port.ctx);
    edev_status_t rc = edev_foc_apply_tuning_if(c->motor, expected, pending);
    c->port.leave(c->port.ctx, key);
    return rc;
}
static edev_status_t write_bytes(void *ctx, const char *data, size_t len)
{
    edev_foc_console_t *c = ctx;
    return c->port.write(c->port.ctx, data, len);
}

edev_status_t edev_foc_console_init(edev_foc_console_t *c, edev_foc_t *motor,
                                    const edev_foc_console_port_t *port)
{
    static const edev_shell_ops_t output = {write_bytes};
    edev_shell_config_t ui;
    edev_status_t rc;
    uintptr_t key;
    edev_foc_status_t snapshot;
    if (!c || !motor || !port || !port->write || !port->enter || !port->leave)
        return EDEV_ERR_INVALID_ARG;
    if (c->initialized) return EDEV_ERR_INVALID_STATE;
    key = port->enter(port->ctx);
    rc = edev_foc_get_status(motor, &snapshot);
    port->leave(port->ctx, key);
    if (rc != EDEV_OK) return rc;
    if (snapshot.state == EDEV_FOC_OFF) return EDEV_ERR_INVALID_STATE;
    c->motor = motor;
    c->port = *port;
    c->shell = (edev_shell_t)EDEV_SHELL_INITIALIZER;
    c->target = (edev_foc_shell_target_t){
        .ctx = c, .start = start, .stop = stop, .clear_fault = clear,
        .status = status, .get_tuning = get_tuning, .apply_tuning = apply_tuning
    };
    if (snapshot.topology == EDEV_FOC_SINGLE_HALL) c->target.winding_current = winding_current;
    else c->target.current = current;
    rc = edev_foc_shell_make_config(&c->binding, &c->target, &ui);
    if (rc == EDEV_OK) rc = edev_shell_init(&c->shell, &ui, &output, c);
    if (rc == EDEV_OK) c->initialized = true;
    else c->motor = NULL;
    return rc;
}

edev_status_t edev_foc_console_feed(edev_foc_console_t *c, uint8_t byte)
{
    if (!c) return EDEV_ERR_INVALID_ARG;
    if (!c->initialized) return EDEV_ERR_INVALID_STATE;
    return edev_shell_feed(&c->shell, byte);
}
edev_status_t edev_foc_console_refresh(edev_foc_console_t *c)
{
    if (!c) return EDEV_ERR_INVALID_ARG;
    if (!c->initialized) return EDEV_ERR_INVALID_STATE;
    return edev_shell_refresh(&c->shell);
}
edev_status_t edev_foc_console_deinit(edev_foc_console_t *c)
{
    edev_status_t rc;
    if (!c) return EDEV_ERR_INVALID_ARG;
    if (!c->initialized) return EDEV_OK;
    rc = edev_shell_deinit(&c->shell);
    if (rc == EDEV_OK) {
        c->initialized = false;
        c->motor = NULL;
    }
    return rc;
}

