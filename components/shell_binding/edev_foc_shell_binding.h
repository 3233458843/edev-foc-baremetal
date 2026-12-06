#ifndef EDEV_FOC_SHELL_BINDING_H
#define EDEV_FOC_SHELL_BINDING_H
#include "edev_foc.h"
#include "edev_shell.h"

/** @brief Borrowed control target, independent of OS and transport.
 * All callbacks synchronous, finite, task/main-loop only, no re-entry.
 * This immutable table and ctx must outlive all Shells retaining its configuration.
 */
typedef struct {
    void *ctx; /**< Borrowed motor adapter context, live until Shell deinit. */
    /** @brief Start motor, zeroing references.
     * @param ctx Borrowed motor context.
     * @return EDEV motor status; external serialization required.
     */
    edev_status_t (*start)(void *ctx);
    /** @brief Inhibit motor outputs.
     * @param ctx Borrowed motor context.
     * @return EDEV motor status; external serialization required.
     */
    edev_status_t (*stop)(void *ctx);
    /** @brief Clear fault only after operator checks physical fault removed.
     * @param ctx Borrowed motor context.
     * @return EDEV motor status; external serialization required.
     */
    edev_status_t (*clear_fault)(void *ctx);
    /** @brief Set current reference.
     * @param ctx Borrowed motor context.
     * @param id Direct current A.
     * @param iq Quadrature current A.
     * @return EDEV motor status; external serialization required.
     */
    edev_status_t (*current)(void *ctx, float id, float iq);
    /** @brief Copy motor diagnostics, unchanged on error.
     * @param ctx Borrowed motor context.
     * @param out Writable borrowed snapshot for this call only.
     * @return EDEV motor status; external serialization required.
     */
    edev_status_t (*status)(void *ctx, edev_foc_status_t *out);
    /** @brief Copy active parameters; ctx is borrowed, out is written on success only.
     * @return Mapped EDEV status. Foreground, serialized, no retained output.
     */
    edev_status_t (*get_params)(void *ctx, edev_foc_params_t *out);
    /** @brief Compare and apply a copied parameter group in one serialized call.
     * @param ctx Borrowed adapter context.
     * @param expected Borrowed active values from the start of editing.
     * @param params Borrowed pending settings, valid for this call only.
     * @return Mapped EDEV status. Foreground, serialized, no retained pointer.
     */
    edev_status_t (*apply_params)(void *ctx, const edev_foc_params_t *expected, const edev_foc_params_t *params);
    /** @brief Optional pair for editing gains and protection limits as one transaction.
     * get_tuning copies active values and version to out on success. apply_tuning
     * compares expected and commits pending in READY under the same serialization.
     * All pointers are borrowed for the foreground call, with mapped EDEV results.
     * Targets supplying only get_params/apply_params expose the original five keys.
     */
    edev_status_t (*get_tuning)(void *ctx, edev_foc_tuning_t *out);
    edev_status_t (*apply_tuning)(void *ctx, const edev_foc_tuning_t *expected,
                                  const edev_foc_tuning_t *pending);
    /** @brief Supply instead of current for a single-Hall winding. Selects scalar commands.
     * @param ctx Borrowed motor context.
     * @param amps Winding current command in amperes.
     * @return Mapped motor status. Foreground, externally serialized and bounded.
     */
    edev_status_t (*winding_current)(void *ctx, float amps);
} edev_foc_shell_target_t;

/** @brief Caller-owned binding and pending RAM edits. One foreground owner per motor. */
typedef struct {
    const edev_foc_shell_target_t *target;
    edev_foc_tuning_t original, pending;
    bool has_pending;
} edev_foc_shell_t;

/** @brief Construct FOC-branded generic Shell config, no driver or transport access.
 * @param binding Writable binding storage, not already retained by a live Shell.
 * @param target Borrowed immutable callbacks/context, retained through Shell deinit.
 * @param out Writable config, unchanged on failure; banner/prompt copied by value.
 * @return OK or INVALID_ARG. Commands and panel borrow target; no resource acquisition.
 * @note Task/main-loop only, nonblocking; target callbacks execute later in Shell owner context.
 */
edev_status_t edev_foc_shell_make_config(edev_foc_shell_t *binding,
                                       const edev_foc_shell_target_t *target,
                                       edev_shell_config_t *out);
#endif
