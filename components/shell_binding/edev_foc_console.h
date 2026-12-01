#ifndef EDEV_FOC_CONSOLE_H
#define EDEV_FOC_CONSOLE_H
#include <stdint.h>
#include "edev_foc_shell_binding.h"

/** @brief Copied transport and critical-section binding; context remains borrowed.
 * write follows edev_shell_ops_t.write. enter/leave must protect the motor from its
 * control ISR and restore the prior mask state; never block. UART output happens
 * after leave. All console APIs are foreground, one owner, no callback reentry.
 */
typedef struct {
    void *ctx;
    edev_status_t (*write)(void *ctx, const char *data, size_t len);
    uintptr_t (*enter)(void *ctx);
    void (*leave)(void *ctx, uintptr_t key);
} edev_foc_console_port_t;

/** @brief Complete caller storage. Runtime fields are owned by the console API.
 * motor and port.ctx must outlive this console. Do not move or copy a live console.
 */
typedef struct {
    bool initialized;
    edev_foc_t *motor;
    edev_foc_console_port_t port;
    edev_shell_t shell;
    edev_foc_shell_t binding;
    edev_foc_shell_target_t target;
} edev_foc_console_t;

#define EDEV_FOC_CONSOLE_INITIALIZER { .initialized = false }

/** @brief Attach built-in FOC commands and draw the fixed dashboard.
 * @param console Storage initialized with EDEV_FOC_CONSOLE_INITIALIZER.
 * @param motor Initialized caller-owned motor.
 * @param port Borrowed for this call and copied; all callbacks required.
 * @return OK, INVALID_ARG, INVALID_STATE or mapped Shell transport error.
 * @note No motor start. Finite foreground operation, externally serialized.
 */
edev_status_t edev_foc_console_init(edev_foc_console_t *console, edev_foc_t *motor,
                                    const edev_foc_console_port_t *port);
/** @brief Consume one received byte in the foreground.
 * @param console Live console.
 * @param byte UART ASCII/ANSI byte, copied during this call.
 * @return OK, INVALID_ARG, INVALID_STATE or mapped output error.
 * @note ISR/DMA queues input; this call edits/runs commands and can transmit.
 */
edev_status_t edev_foc_console_feed(edev_foc_console_t *console, uint8_t byte);
/** @brief Redraw fixed rows, preserving draft and cursor; no motor actions.
 * @param console Live console.
 * @return OK, INVALID_ARG, INVALID_STATE or mapped output error.
 * @note Foreground, externally serialized. Application chooses cadence (~200 ms).
 */
edev_status_t edev_foc_console_refresh(edev_foc_console_t *console);
/** @brief Detach console references, leaving the independently owned motor unchanged.
 * @param console Valid storage, already detached allowed.
 * @return OK or INVALID_ARG.
 * @note Foreground, no deferred access remains. Stop/deinit motor separately.
 */
edev_status_t edev_foc_console_deinit(edev_foc_console_t *console);
#endif

