#ifndef EDEV_FOC_H
#define EDEV_FOC_H

#include <stdint.h>
#include <stdbool.h>

#include "edev_status.h"

/** @brief Observable motor lifecycle; CLEANUP retains bindings for gate-off retry. */
typedef enum {
    EDEV_FOC_OFF = 0, EDEV_FOC_READY, EDEV_FOC_RUNNING,
    EDEV_FOC_FAULT, EDEV_FOC_CLEANUP
} edev_foc_state_t;

/** @brief Power stage and motor winding topology. */
typedef enum {
    EDEV_FOC_3PH = 0,
    EDEV_FOC_STEPPER_2PH
} edev_foc_topology_t;

/** @brief Adjustable gains (V/A, V/(A*s)) and reference magnitude limit (A). */
typedef struct {
    float kp_d, ki_d, kp_q, ki_q;
    float current_limit;
} edev_foc_params_t;

#ifndef EDEV_FOC_DEFAULT_KP_D
#define EDEV_FOC_DEFAULT_KP_D 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_KI_D
#define EDEV_FOC_DEFAULT_KI_D 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_KP_Q
#define EDEV_FOC_DEFAULT_KP_Q 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_KI_Q
#define EDEV_FOC_DEFAULT_KI_Q 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_CURRENT_LIMIT_A
#define EDEV_FOC_DEFAULT_CURRENT_LIMIT_A 0.0f
#endif

/** @brief Initializer expanded in the application TU. Supply a positive board-specific limit. */
#define EDEV_FOC_PARAMS_DEFAULT { \
    .kp_d = EDEV_FOC_DEFAULT_KP_D, .ki_d = EDEV_FOC_DEFAULT_KI_D, \
    .kp_q = EDEV_FOC_DEFAULT_KP_Q, .ki_q = EDEV_FOC_DEFAULT_KI_Q, \
    .current_limit = EDEV_FOC_DEFAULT_CURRENT_LIMIT_A \
}

/** @brief Copied settings. Only params can change after init. */
typedef struct {
    float dt; /**< Actual control period in seconds. */
    edev_foc_topology_t topology;
    edev_foc_params_t params;
    float trip_current; /**< Absolute phase-current trip, A; greater than current_limit. */
    float bus_min, bus_max; /**< Allowed DC link voltage, V. */
    float duty_margin; /**< Each duty stays in [margin, 1-margin], 0 <= margin < .5. */
} edev_foc_config_t;

/** @brief One coherent, calibrated ADC/encoder snapshot, borrowed for one step. */
typedef struct {
    float ia, ib, ic; /**< Phase currents, A. ic is ignored for two-phase stepper. */
    float bus_voltage; /**< DC link, V. */
    float electrical_angle; /**< Electrical radians, bounded to [-2*pi, 2*pi]. */
    bool hardware_fault; /**< Latched break/gate-driver fault. */
} edev_foc_sample_t;

/** @brief Runtime hardware binding; all callbacks bounded, ISR-safe, no re-entry.
 * All failures use the EDEV domain. Tables/context remain live until OFF.
 */
typedef struct {
    /** @brief Gate on/off synchronously; off confirms outputs physically inhibited.
     * @param ctx Retained board context.
     * @param on True checks fresh feedback, no hardware fault and active neutral before enabling;
     * false inhibits regardless of PWM compare values.
     * @return EDEV_OK or mapped error; failed off means inhibition is unconfirmed.
     * @note Task or normal ISR under external serialization; no waits/allocations.
     */
    edev_status_t (*gate)(void *ctx, bool on);
    /** @brief Atomically stage all three PWM duties for one synchronized timer update.
     * @param ctx Retained board context.
     * @param a Phase A normalized duty.
     * @param b Phase B normalized duty.
     * @param c Phase C normalized duty.
     * @return EDEV_OK or mapped error, never native errno.
     * @note Task or normal ISR; bounded, nonblocking, no retained argument storage.
     */
    edev_status_t (*pwm)(void *ctx, float a, float b, float c);
    /** @brief Stage both winding commands for one timer update on the stepper topology.
     * @param ctx Retained board context.
     * @param a Signed A winding average voltage divided by DC link voltage.
     * @param b Signed B winding average voltage divided by DC link voltage.
     * @return OK or mapped EDEV error. Commands lie in ±(1 - 2 * duty_margin).
     * @note Zero means zero differential voltage, not gate-off. Same context rules as pwm.
     */
    edev_status_t (*winding)(void *ctx, float a, float b);
} edev_foc_ops_t;

/** @brief Snapshot copied by get_status; last_error is primary, cleanup_error is gate-off. */
typedef struct {
    edev_foc_state_t state;
    edev_status_t last_error, cleanup_error;
    float id, iq; /**< Last successfully applied step's measured currents, A. */
    edev_foc_topology_t topology;
    bool sample_valid; /**< Last processed feedback is valid; consult board watchdog for liveness. */
    uint32_t sample_sequence; /**< Accepted sample count, wrapping modulo 2^32. */
    float ref_d, ref_q; /**< Current references, A. */
    float duty_a, duty_b, duty_c; /**< Last staged three-phase duties. Meaningful for 3PH. */
    float winding_a, winding_b; /**< Last staged signed stepper winding ratios. */
} edev_foc_status_t;

/** @brief Caller-owned storage; every field driver-managed after initialization.
 * Layout is source API, not stable ABI. Rebuild all users after changes.
 */
typedef struct {
    edev_foc_state_t state;
    edev_foc_config_t config;
    const edev_foc_ops_t *ops;
    void *ctx;
    float ref_d, ref_q, integral_d, integral_q;
    edev_foc_status_t status;
} edev_foc_t;
#define EDEV_FOC_INITIALIZER { .state = EDEV_FOC_OFF }

/** @brief Initialize and confirm gate-off; copies cfg, retains ops/ctx through cleanup.
 * @param dev Live storage initialized with EDEV_FOC_INITIALIZER, never blanket-reset live.
 * @param cfg Borrowed settings; copied on accepted initialization.
 * @param ops Retained table with gate and the selected topology's output callback.
 * @param ctx Retained board context (may be NULL if callbacks support it).
 * @return OK, INVALID_ARG, INVALID_STATE on repeat, or mapped gate error.
 * @note Externally serialized task context, bounded callbacks only. Failed gate-off
 * leaves CLEANUP; deinit must succeed before retrying init.
 */
edev_status_t edev_foc_init(edev_foc_t *dev, const edev_foc_config_t *cfg,
                            const edev_foc_ops_t *ops, void *ctx);
/** @brief Inhibit gate and release retained references; OFF is idempotent.
 * @param dev Live initialized storage.
 * @return OK, INVALID_ARG or gate error; failure retains CLEANUP for retry.
 * @note Externally serialized task context; bounded, no deferred accesses exist.
 */
edev_status_t edev_foc_deinit(edev_foc_t *dev);
/** @brief Stage neutral duty then enable gate, zero reference/integrators.
 * @param dev READY instance with accepted feedback from step().
 * @return OK, INVALID_ARG, INVALID_STATE or mapped hardware failure (latched).
 * @note Externally serialized task context, bounded/nonblocking.
 */
edev_status_t edev_foc_start(edev_foc_t *dev);
/** @brief Inhibit outputs; RUNNING becomes READY, FAULT remains latched.
 * @param dev Live non-OFF instance, including CLEANUP for gate-off retry.
 * @return OK, INVALID_ARG, INVALID_STATE or mapped gate error.
 * @note Task or normal ISR, externally serialized and bounded/nonblocking.
 */
edev_status_t edev_foc_stop(edev_foc_t *dev);
/** @brief Clear FAULT only after caller verifies physical fault removed; confirms gate-off.
 * @param dev FAULT instance; CLEANUP must first be stopped successfully.
 * @return OK, INVALID_ARG, INVALID_STATE or gate error.
 * @note Task context, externally serialized, bounded/nonblocking; does not enable gate.
 */
edev_status_t edev_foc_clear_fault(edev_foc_t *dev);
/** @brief Set dq current reference; rejects magnitude above current_limit.
 * @param dev READY or RUNNING instance.
 * @param id Direct current, A.
 * @param iq Quadrature current, A.
 * @return OK, INVALID_ARG or INVALID_STATE; unchanged on error.
 * @note Task context, externally serialized, no hardware accesses, nonblocking.
 * start resets the reference; set reference after starting.
 */
edev_status_t edev_foc_set_current(edev_foc_t *dev, float id, float iq);
/** @brief In READY, validate feedback without PWM. In RUNNING, execute one control step.
 * @param dev READY or RUNNING instance.
 * @param sample Borrowed coherent snapshot, not retained; no output pointer.
 * @return OK, INVALID_ARG (malformed sample also trips a running motor), INVALID_STATE,
 * or IO for electrical protection / mapped PWM error. Gate-off failure is in status.
 * @note One serialized normal ADC ISR at configured dt. No allocation/waits/logging.
 * Caller must detect missing/stale samples and enforce hardware watchdog shutdown.
 */
edev_status_t edev_foc_step(edev_foc_t *dev, const edev_foc_sample_t *sample);
/** @brief Copy active tunable parameters. Main-loop context, externally serialized.
 * @param dev Instance in READY or RUNNING.
 * @param out Writable copy, unchanged on error and never retained.
 * @return OK, INVALID_ARG or INVALID_STATE. Bounded, no hardware access.
 */
edev_status_t edev_foc_get_params(const edev_foc_t *dev, edev_foc_params_t *out);

/** @brief Replace all tunable parameters and reset reference/integrators.
 * @param dev READY instance with outputs inhibited.
 * @param params Borrowed for the duration of the call and copied on success.
 * @return OK, INVALID_ARG for invalid parameters or INVALID_STATE; unchanged on error.
 * @note Main-loop context, externally serialized. Bounded, no hardware access.
 */
edev_status_t edev_foc_apply_params(edev_foc_t *dev, const edev_foc_params_t *params);

/** @brief Compare and apply in one serialized foreground call.
 * @param dev READY instance.
 * @param expected Borrowed original active values.
 * @param params Borrowed replacement values, copied on success.
 * @return As apply_params, plus CONFLICT if active values changed. No stores on error.
 * @note Bounded, no hardware access or retained pointers.
 */
edev_status_t edev_foc_apply_params_if(edev_foc_t *dev, const edev_foc_params_t *expected,
                                      const edev_foc_params_t *params);

/** @brief Copy state/diagnostics, including cleanup failure; no hardware access.
 * @param dev Live initialized storage (OFF allowed).
 * @param out Writable snapshot, unchanged on error; no retained storage.
 * @return OK or INVALID_ARG.
 * @note Task or normal ISR; externally serialized, bounded/nonblocking.
 */
edev_status_t edev_foc_get_status(const edev_foc_t *dev, edev_foc_status_t *out);
#endif
