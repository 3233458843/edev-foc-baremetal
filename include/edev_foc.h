#ifndef EDEV_FOC_H
#define EDEV_FOC_H

#include <stdint.h>
#include <stdbool.h>

#include "edev_status.h"
#include "edev_foc_protection.h"

/** @brief Observable motor lifecycle; CLEANUP retains bindings for gate-off retry. */
typedef enum {
    EDEV_FOC_OFF = 0, EDEV_FOC_READY, EDEV_FOC_RUNNING,
    EDEV_FOC_FAULT, EDEV_FOC_CLEANUP
} edev_foc_state_t;

/** @brief Power stage and motor winding topology. */
typedef enum {
    EDEV_FOC_3PH = 0,
    EDEV_FOC_STEPPER_2PH,
    EDEV_FOC_SINGLE_HALL
} edev_foc_topology_t;

/** @brief Set to 1 for a single-Hall firmware build. Use the same value in all TUs. */
#ifndef EDEV_FOC_SINGLE_HALL_ONLY
#define EDEV_FOC_SINGLE_HALL_ONLY 0
#endif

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

/* Board header overrides must precede inclusion in the application's configuration TU. */
#ifndef EDEV_FOC_DEFAULT_MAX_CURRENT_LIMIT_A
#define EDEV_FOC_DEFAULT_MAX_CURRENT_LIMIT_A 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_TRIP_CURRENT_A
#define EDEV_FOC_DEFAULT_TRIP_CURRENT_A 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_BUS_MIN_V
#define EDEV_FOC_DEFAULT_BUS_MIN_V 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_BUS_MAX_V
#define EDEV_FOC_DEFAULT_BUS_MAX_V 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_BUS_HYSTERESIS_V
#define EDEV_FOC_DEFAULT_BUS_HYSTERESIS_V 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_DT_S
#define EDEV_FOC_DEFAULT_DT_S 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_DUTY_MARGIN
#define EDEV_FOC_DEFAULT_DUTY_MARGIN 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_TOPOLOGY
#if EDEV_FOC_SINGLE_HALL_ONLY
#define EDEV_FOC_DEFAULT_TOPOLOGY EDEV_FOC_SINGLE_HALL
#else
#define EDEV_FOC_DEFAULT_TOPOLOGY EDEV_FOC_3PH
#endif
#endif

/** @brief Designated initializer fields for drive parameters and electrical limits. */
#define EDEV_FOC_ELECTRICAL_DEFAULTS \
    .max_current_limit = EDEV_FOC_DEFAULT_MAX_CURRENT_LIMIT_A, \
    .params = EDEV_FOC_PARAMS_DEFAULT, .trip_current = EDEV_FOC_DEFAULT_TRIP_CURRENT_A, \
    .bus_min = EDEV_FOC_DEFAULT_BUS_MIN_V, .bus_max = EDEV_FOC_DEFAULT_BUS_MAX_V, \
    .bus_hysteresis = EDEV_FOC_DEFAULT_BUS_HYSTERESIS_V

/** @brief Board-configured startup profile. Specify dt, positive current and bus limits. */
#define EDEV_FOC_CONFIG_DEFAULT { \
    EDEV_FOC_ELECTRICAL_DEFAULTS, .dt = EDEV_FOC_DEFAULT_DT_S, \
    .duty_margin = EDEV_FOC_DEFAULT_DUTY_MARGIN, .topology = EDEV_FOC_DEFAULT_TOPOLOGY, \
    .protection = EDEV_FOC_PROTECTION_DEFAULT \
}

/** @brief Independently observable trip reasons. Simultaneous causes share a snapshot. */
enum {
    EDEV_FOC_FAULT_PHASE_A = 1u << 0, EDEV_FOC_FAULT_PHASE_B = 1u << 1,
    EDEV_FOC_FAULT_PHASE_C = 1u << 2, EDEV_FOC_FAULT_BUS_UV = 1u << 3,
    EDEV_FOC_FAULT_BUS_OV = 1u << 4, EDEV_FOC_FAULT_HARDWARE = 1u << 5,
    EDEV_FOC_FAULT_SAMPLE = 1u << 6, EDEV_FOC_FAULT_OUTPUT = 1u << 7,
    EDEV_FOC_FAULT_SAMPLE_TIMEOUT = 1u << 8, EDEV_FOC_FAULT_GATE_OFF = 1u << 9,
    EDEV_FOC_FAULT_HALL_INVALID = 1u << 15, EDEV_FOC_FAULT_HALL_STARTUP = 1u << 16,
    EDEV_FOC_FAULT_HALL_STALL = 1u << 17
};

/** @brief One READY-only transaction. Units match the configuration fields. */
typedef struct {
    edev_foc_params_t params;
    float trip_current, bus_min, bus_max, bus_hysteresis;
    edev_foc_thermal_limits_t thermal;
    uint32_t version; /**< Changes on each successful apply, including legacy params. */
} edev_foc_tuning_t;

/** @brief Single winding with one digital Hall sensor sampled at the control period. */
typedef struct {
    uint32_t debounce_ticks; /**< Consecutive equal levels to qualify initial position and edges. */
    uint32_t startup_timeout_ticks, run_timeout_ticks; /**< Positive-command periods to first/next edge. */
    float ramp_a_per_s; /**< Positive maximum rate of increase of the winding current reference. */
    bool invert; /**< Swap the Hall-to-bridge mapping. By default high requests positive polarity. */
} edev_foc_hall_config_t;

/** @brief Copied startup settings. Initial trip/bus limits also bound runtime tuning. */
typedef struct {
    float dt; /**< Actual control period in seconds. */
    edev_foc_topology_t topology;
    edev_foc_params_t params;
    float trip_current; /**< Absolute phase-current trip, A; greater than current_limit. */
    float bus_min, bus_max; /**< Allowed DC link voltage, V. */
    float duty_margin; /**< Each duty stays in [margin, 1-margin], 0 <= margin < .5. */
    float bus_hysteresis; /**< Volts inside the trip threshold required for recovery. */
    edev_foc_protection_config_t protection;
    float max_current_limit; /**< Immutable current command ceiling in A; 0 uses the phase trip as an exclusive bound. */
    edev_foc_hall_config_t hall; /**< Required for SINGLE_HALL. Each timeout must permit debounce_ticks samples. */
} edev_foc_config_t;

/** @brief One coherent, calibrated ADC/encoder snapshot, borrowed for one step. */
typedef struct {
    float ia, ib, ic; /**< Currents, A. Hall uses signed ia only; stepper uses ia and ib. */
    float bus_voltage; /**< DC link, V. */
    float electrical_angle; /**< Electrical radians in [-2*pi, 2*pi] for 3PH and STEPPER_2PH. */
    bool hardware_fault; /**< Latched break/gate-driver fault. */
    bool hall_level, hall_valid; /**< SINGLE_HALL only. PWM-synchronous digital level and read validity. */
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
    /** @brief Stage one H-bridge command for the next synchronized PWM update.
     * @param ctx Retained board context. The port owns pin mapping and dead time.
     * @param polarity +1 or -1 selects drive direction, 0 requests neutral with duty 0.
     * @param duty Nonnegative winding voltage divided by bus voltage, at most 1 - 2 * duty_margin.
     * @return OK or mapped EDEV error. Bounded task/normal ISR callback, no waits.
     */
    edev_status_t (*bridge)(void *ctx, int polarity, float duty);
} edev_foc_ops_t;

/** @brief Snapshot copied by get_status; last_error is primary, cleanup_error is gate-off. */
typedef struct {
    edev_foc_state_t state;
    edev_status_t last_error, cleanup_error;
    float id, iq; /**< Last successfully applied step's measured currents, A. */
    edev_foc_topology_t topology;
    bool sample_valid; /**< Accepted feedback, including initial Hall qualification. Board watchdog checks liveness. */
    uint32_t sample_sequence; /**< Accepted sample count, wrapping modulo 2^32. */
    float ref_d, ref_q; /**< Current references, A. SINGLE_HALL uses ref_q for the thermally limited command. */
    float duty_a, duty_b, duty_c; /**< Last staged three-phase duties. Meaningful for 3PH. */
    float winding_a, winding_b; /**< Last staged signed stepper winding ratios. */
    uint32_t first_faults, active_faults, seen_faults;
    edev_foc_sample_t first_sample; /**< Raw triggering sample when one was available. */
    bool first_sample_valid; /**< Snapshot is coherent, including a measured electrical trip. */
    bool first_gate_off_attempted;
    edev_status_t first_gate_off_error; /**< First shutdown result, retained across cleanup retries. */
    bool gate_off_confirmed; /**< Last gate operation confirmed physical inhibition. */
    float requested_d, requested_q; /**< Last accepted command before thermal limiting, A. */
    edev_foc_protection_status_t protection, first_protection;
    bool hall_qualified, hall_level; /**< Last qualified level; valid only while hall_qualified. */
    uint32_t hall_edges, hall_edge_age_ticks; /**< Qualified transitions and ticks since last edge in this command. */
    int bridge_polarity; /**< Last successfully staged command, independent of physical inhibition. */
    float bridge_duty, winding_current, winding_target; /**< Last staged duty, signed measured A, ramped magnitude A. */
} edev_foc_status_t;

/** @brief Caller-owned storage; every field driver-managed after initialization.
 * Layout is source API, not stable ABI. Rebuild all users after changes.
 */
typedef struct edev_foc {
    edev_foc_state_t state;
    edev_foc_config_t config;
    const edev_foc_ops_t *ops;
    void *ctx;
    float ref_d, ref_q, integral_d, integral_q;
    edev_foc_status_t status;
    edev_foc_tuning_t initial_tuning;
    uint32_t tuning_version, sample_faults, external_faults, thermal_faults;
    edev_foc_protection_runtime_t protection;
    edev_foc_sample_t last_sample;
    bool episode_open, recovery_sample;
    bool hall_candidate;
    uint32_t hall_candidate_ticks;
} edev_foc_t;
#define EDEV_FOC_INITIALIZER { .state = EDEV_FOC_OFF }

/** @brief Initialize and confirm gate-off; copies cfg, retains ops/ctx through cleanup.
 * @param dev Live storage initialized with EDEV_FOC_INITIALIZER, never blanket-reset live.
 * @param cfg Borrowed settings; copied on accepted initialization.
 * @param ops Retained table with gate and the selected topology's output callback.
 * @param ctx Retained board context (may be NULL if callbacks support it).
 * @return OK, INVALID_ARG, INVALID_STATE on repeat, UNSUPPORTED for an unavailable
 * topology/output callback, or mapped gate error.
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
/** @brief Clear FAULT after a new healthy diagnostic sample and released fault sources; confirms gate-off.
 * @param dev FAULT instance; CLEANUP must first be stopped successfully.
 * @return OK, INVALID_ARG, INVALID_STATE or gate error.
 * @note Task context, externally serialized, bounded/nonblocking. Keep the board ADC
 * watchdog asserted while feedback is stale. A successful clear requires another accepted
 * READY sample before start, and gate(true) checks physical feedback freshness.
 */
edev_status_t edev_foc_clear_fault(edev_foc_t *dev);
/** @brief Set dq current reference; rejects above configured limit and scales to thermal allowance.
 * @param dev READY or RUNNING instance.
 * @param id Direct current, A.
 * @param iq Quadrature current, A.
 * @return OK, INVALID_ARG, INVALID_STATE or UNSUPPORTED for SINGLE_HALL; unchanged on error.
 * @note Task context, externally serialized, no hardware accesses, nonblocking.
 * start resets the reference; set reference after starting.
 */
edev_status_t edev_foc_set_current(edev_foc_t *dev, float id, float iq);
/** @brief Set a SINGLE_HALL winding current magnitude, controlled with kp_q and ki_q.
 * @param dev READY or RUNNING instance. Start resets the reference.
 * @param amps Requested magnitude in [0,current_limit], A. Zero stages neutral on the next step.
 * @return OK, INVALID_ARG, INVALID_STATE or UNSUPPORTED for another topology.
 * @note Externally serialized task context, bounded, no hardware access.
 */
edev_status_t edev_foc_set_winding_current(edev_foc_t *dev, float amps);
/** @brief In READY or FAULT, check feedback without PWM. In RUNNING, execute one control step.
 * @param dev READY, RUNNING or FAULT instance.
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

/** @brief Replace all board-reported fault levels (HARDWARE and/or SAMPLE_TIMEOUT).
 * @param dev Live READY/RUNNING/FAULT/CLEANUP instance, externally serialized.
 * @param asserted_external_mask Current levels; zero releases board reports only.
 * @return OK when no active cause, IO while active, INVALID_ARG/STATE for misuse.
 * @note Bounded, normal ISR or task. Hardware break/watchdog inhibits independently.
 * RUNNING trips immediately. A release never clears the latched episode or enables outputs.
 */
edev_status_t edev_foc_report_fault(edev_foc_t *dev, uint32_t asserted_external_mask);

/** @brief Copy active tuning with its transaction version, in READY/RUNNING.
 * @param dev Motor instance. @param out Writable destination, unchanged on failure.
 * @return OK, INVALID_ARG or INVALID_STATE. Serialized foreground, bounded, no hardware access.
 */
edev_status_t edev_foc_get_tuning(const edev_foc_t *dev, edev_foc_tuning_t *out);

/** @brief Atomically validate and replace all motor and protection settings in READY.
 * @param dev Motor instance. @param expected Snapshot returned by get_tuning on this instance.
 * @param tuning New values; its version field is ignored. No argument is retained.
 * @return OK, INVALID_STATE, INVALID_ARG or CONFLICT on version mismatch; no stores on rejection.
 * @note Serialized foreground only. Success requires fresh feedback before starting.
 */
edev_status_t edev_foc_apply_tuning_if(edev_foc_t *dev, const edev_foc_tuning_t *expected,
                                       const edev_foc_tuning_t *tuning);

/** @brief Copy state/diagnostics, including cleanup failure; no hardware access.
 * @param dev Live initialized storage (OFF allowed).
 * @param out Writable snapshot, unchanged on error; no retained storage.
 * @return OK or INVALID_ARG. first_* and seen_faults retain the last episode until
 * the next starts. active_faults tracks currently observed conditions and callback failures.
 * @note Task or normal ISR; externally serialized, bounded/nonblocking.
 */
edev_status_t edev_foc_get_status(const edev_foc_t *dev, edev_foc_status_t *out);
#endif
