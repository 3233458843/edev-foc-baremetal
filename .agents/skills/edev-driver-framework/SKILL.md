---
name: edev-driver-framework
description: Use when creating, integrating, or simplifying reusable embedded C drivers for sensors, modules, and peripherals on ARM, RISC-V, ESP32, or similar MCUs, in bare-metal, RTOS, or hard real-time projects. Not for application business logic or standalone HAL demonstrations.
---

# EDEV Embedded Driver Framework

Build reusable OO-in-C drivers with a short application integration path. Default to a caller-owned device, a reusable platform binding, configuration, and direct operations. Add management or asynchronous machinery only for requested behavior. Source is compiled with each firmware; C99 is the default baseline.

## Rule strength and compatibility

- **MUST / MUST NOT**: requirement/prohibition within the stated condition or selected capability.
- **SHOULD / SHOULD NOT**: recommended default; document the technical reason for deviation.
- **MAY**: permitted option, not a requirement to implement it.

Unmarked text is explanation or example, not an implicit requirement. MUST in an optional section does not enable that capability. Existing repository APIs, transport types, build conventions, and user requirements MUST be inspected before designing replacements. The simple interface below is the default for new drivers; it MUST NOT force breaking changes, duplicate wrappers, or a second abstraction over an already suitable interface.

## Default integration: start here

For an ordinary synchronous device, the agent MUST deliver this path:

1. **Reuse the port once.** Bind the existing initialized bus/GPIO/SDK using only the operations the real protocol needs. Reuse an existing compatible binding directly. Otherwise provide one small platform adapter per transport/backend, reusable by its devices.
2. **Configure the device.** Supply a complete static instance type and initializer, a configuration with sensible documented defaults, and a port binding containing borrowed OPS/context. Device address, chip select, mode, and timeout belong in configuration where applicable.
3. **Initialize, then use.** Prefer `edev_<driver>_init(dev, cfg)` and typed operations such as `read(dev, out)` or `write(dev, value)`. Initialization runs once during startup; ordinary use does not repeat it. A second same-model device adds its own instance/configuration and calls, while reusing the adapter.

For a new runtime-bound driver, OPS and context SHOULD be bundled into a small port value embedded in configuration. Init MUST copy configuration and the binding value into the instance; it borrows the pointed-to OPS/context, not the caller's configuration object. A common transport binding SHOULD be reused across driver types when their actual transaction contracts match. Bundling MUST NOT introduce heap allocation or an obligatory transport framework.

The new-driver default operation SHOULD use a documented configured timeout instead of requiring it on every read/write. When per-operation budgets are a real requirement, an explicit override API MAY be added. A default-config macro/helper SHOULD supply safe, documented device-specific settings; required hardware identity/binding remains explicit. Zero timeout still means no waiting, not 'select default'. A simple endpoint MAY accept a small port/config value without inventing unused settings.

The agent MUST generate only necessary callbacks. A single bounded port transaction can enforce its own timeout: that alone MUST NOT require a driver-level `now_ms` callback. Multi-stage protocol code needs timing only if it must calculate remaining total budget, perform waits, or advance state; use an existing bounded composite transaction or add that specific timing capability. Delay/reset/lock/log/cancel callbacks MUST NOT be placeholders. Existing board startup owns shared bus/controller setup; a sensor MUST NOT reinitialize or close that borrowed controller. Platform-specific setup required by the device itself remains part of the real driver protocol.

A transport adapter MUST preserve actual transaction semantics: I2C repeated START and address format, SPI chip-select scope/full duplex, and total lock/transfer budget where required. Convenience MUST NOT fake a combined transaction with incompatible separate calls. The adapter owns bus arbitration; application code does not implement one adapter or lock per device. If two physical endpoints require different wiring/context, specify that data rather than duplicate identical functions.

### Minimal delivery and integration instructions

A generated ordinary driver SHOULD fit its existing repository in a public header and implementation, plus a shared status/transport declaration only if not already available. A small adapter MAY live in an existing board file. Logical separation MUST NOT create a hierarchy of one-line headers or multiple wrapper layers.

The generation response MUST lead with: files to add/build, the exact callbacks the target must supply versus those already reused, one complete startup/read example, and how to add a second device where relevant. Defaults, units/address convention, blocking context, and error handling MUST be visible there. Protocol routines MUST use the actual device documentation; missing protocol facts MUST be identified rather than invented. Advanced capability selection and test evidence follow the usable example, not a reproduction of the whole Skill.

For an existing compatible port, integrating another same-model device SHOULD require **zero new adapter functions**. Do not impose registry IDs, claim/register/start sequences, `process()` calls, a new task, a clock source, or module error allocation on the synchronous path. Enable them only under the observable conditions in the capability table. This instruction does not remove real protocol timing or synchronization requirements.

### C99 example: configuration owns the binding value

This is a synchronous I2C API/integration example, not an implementation of any chip protocol. The illustrative 20 ms default and sample format MUST be replaced/validated for the actual device. The port type can live in an existing shared bus header; the example does not require a new header per type. `edev_status.h` below is the existing/shared fixed-status declaration defined later in this Skill.

```c
#include <stddef.h>
#include <stdint.h>
#include "edev_status.h"

/** @brief Synchronous I2C operations shared by devices on a compatible adapter. */
typedef struct {
    /** @brief Complete one bounded transfer; main-loop/task context, not ISR.
     * @param port_ctx Borrowed initialized bus; adapter owns serialization.
     * @param address_7bit Unshifted 7-bit device address.
     * @param tx Borrowed transmit bytes; NULL only when tx_size is zero.
     * @param tx_size Transmit byte count.
     * @param rx Borrowed receive bytes; NULL only when rx_size is zero.
     * @param rx_size Receive count; failure may partially modify this buffer.
     * @param timeout_ms Total arbitration/transfer budget; zero means no wait.
     * @return EDEV_OK or mapped common/allocated error; no retained buffer access.
     * @note Both nonzero lengths require a combined write/repeated-START/read.
     *       Read-only and write-only calls are permitted; both lengths zero are invalid.
     */
    edev_status_t (*transfer)(void *port_ctx, uint8_t address_7bit,
                             const uint8_t *tx, size_t tx_size,
                             uint8_t *rx, size_t rx_size, uint32_t timeout_ms);
} edev_i2c_ops_t;

/** @brief Copied binding value; pointees remain borrowed through successful cleanup. */
typedef struct {
    const edev_i2c_ops_t *ops;
    void *port_ctx;
} edev_i2c_port_t;

/** @brief Device settings copied by init, including its binding value. */
typedef struct {
    edev_i2c_port_t port;
    uint8_t address_7bit;
    uint32_t timeout_ms;
} edev_sensor_config_t;

/** @brief Caller-owned instance; runtime fields are maintained by driver APIs. */
typedef struct {
    edev_sensor_config_t config;
    uint8_t initialized;
} edev_sensor_t;

/** @brief Illustrative typed result; actual units/format follow the real device. */
typedef struct { int32_t value; } edev_sensor_sample_t;

#define EDEV_SENSOR_INITIALIZER { .initialized = 0 } /* Other fields C99-initialized. */
#define EDEV_SENSOR_CONFIG_DEFAULT { .timeout_ms = 20u } /* Address/port required. */

/** @brief Initialize the sensor once; main-loop/task context, externally serialized.
 * @param dev Caller storage initialized with EDEV_SENSOR_INITIALIZER.
 * @param cfg Borrowed during this call; binding/scalars copied on success.
 * @return EDEV_OK; INVALID_ARG for invalid configuration; INVALID_STATE for repeat
 *         init; or mapped hardware error. No outstanding resources means retryable failure.
 * @note Device setup may block within the configured budget; does not initialize the bus.
 */
edev_status_t edev_sensor_init(edev_sensor_t *dev, const edev_sensor_config_t *cfg);

/** @brief Read a complete sample; main-loop/task, bounded by configured timing contract.
 * @param dev Initialized instance; same-instance access externally serialized.
 * @param out Borrowed result; updated only on success and not retained.
 * @return EDEV_OK or a documented argument/state/hardware error.
 */
edev_status_t edev_sensor_read(edev_sensor_t *dev, edev_sensor_sample_t *out);

/** @brief Release this device binding; main-loop/task, externally serialized.
 * @param dev Valid instance; an uninitialized instance is accepted.
 * @return EDEV_OK including already uninitialized, or documented cleanup error.
 * @note This simple example has no owned bus resource: no blocking bus teardown.
 */
edev_status_t edev_sensor_deinit(edev_sensor_t *dev);

static edev_sensor_t sensor = EDEV_SENSOR_INITIALIZER;

/* Called once from existing startup; port points to the existing reusable
 * adapter. The bus/OPS/context lifetime covers the device, not just this call. */
static edev_status_t application_setup(const edev_i2c_port_t *port, uint8_t address)
{
    edev_sensor_config_t cfg = EDEV_SENSOR_CONFIG_DEFAULT;
    if (port == NULL) return EDEV_ERR_INVALID_ARG;
    cfg.port = *port;
    cfg.address_7bit = address;
    return edev_sensor_init(&sensor, &cfg); /* cfg need not remain alive. */
}

/* Inside the existing main loop/task, after application_setup succeeds.
 * This function illustrates the existing application's sample-use logic;
 * it is not a required extra API layer in the delivered driver. */
static void application_sample(void)
{
    edev_sensor_sample_t sample;
    edev_status_t status = edev_sensor_read(&sensor, &sample);
    if (status == EDEV_OK) {
        /* Consume the typed sample here. */
        (void)sample;
    } else {
        /* Apply the application's retry/report policy; sample is not valid. */
        (void)status;
    }
}
```

For a second sensor, reuse `cfg.port`, set the second address in a separate configuration, initialize a second static object, then call the same read API. No new OPS table or adapter function is needed for an already supported endpoint. A concrete generated example MUST show these calls when multi-device arbitration/conflicts matter. Same-address devices on one bus need real address selection, another bus, or a mux; a second C object cannot solve a physical address conflict. All helper names above stand for existing application code, not additional required wrappers. The actual adapter binding and device protocol must come from the target project.

## Core contracts: every driver

### Portability, instances, and documentation

Portable driver logic MUST remain separate from vendor HAL/SDK/RTOS headers. Adapters own those dependencies, ISA-specific barriers/atomics/interrupt operations, and their ordering semantics. Preserve the repository's compiler, language/warning policy, build system, and directories; do not require CMake/BSP/CI scaffolding. Newer-than-baseline language features need a fallback or explicit toolchain requirement.

Drivers MUST isolate physical-device state per instance whenever the hardware exposes selectable/addressable endpoints or supports multiple physical devices. A singleton is permitted only for one fixed hardware endpoint with no additional instantiable endpoint in the target; state the basis. Using one device in an example is not that basis. Immutable lookup data may be shared.

The public instance MUST be a complete C99 type for caller static allocation, without heap or hidden size/alignment assumptions. Driver APIs own runtime fields; applications/debug UIs MUST use APIs to modify them. C does not enforce field privacy. Document that source-level layout changes require rebuilding consumers and do not promise stable binary ABI. Heap allocation requires an explicit user request.

Configuration values and binding values promised as copies MUST actually be stored, for example `dev->config = *cfg`. Pointer fields remain shallow copies unless explicit deep copying is documented. The shared const OPS table and port context MUST outlive the last retaining instance's successful cleanup and all deferred accesses, including failed initialization/deinitialization; stateless borrowed calls need them through their last access. A shared OPS table SHOULD have static lifetime. The short-lived input configuration need not survive the call when copied. Each runtime OPS callback takes its binding's `port_ctx` first; the same context may represent a shared bus while addresses/chip selects remain per device.

Every exported API and OPS callback MUST concisely document behavior, parameters/units, returned status/value, pointer/buffer ownership/lifetime, blocking bounds, allowed context, and applicable initialization/concurrency preconditions. Use Doxygen `@brief`, `@param`, and `@return` for returned values. Public types need semantic descriptions; fields need comments where units/ownership/mutability are not obvious. Shared contracts may be referenced from API comments rather than repeated verbatim. Internal obvious code does not need boilerplate.

Public symbols SHOULD use `edev_<driver>_`, macros `EDEV_<DRIVER>_`, types `_t`; existing project conventions take precedence. Instance settings belong in configuration; compile-time options change features/resource sizing. Generate only files/types/functions with a real role.

### Status and output behavior

Fallible APIs MUST return `int32_t` status and put other results in output parameters. Infallible clock/default-value helpers and notification callbacks need not manufacture errors. The common definitions are fixed-width macros, not a representation-dependent enum:

```c
#include <stdint.h>
typedef int32_t edev_status_t;
#define EDEV_OK                  ((edev_status_t)0)
#define EDEV_ERR_INVALID_ARG     ((edev_status_t)-1)
#define EDEV_ERR_INVALID_STATE   ((edev_status_t)-2)
#define EDEV_ERR_BUSY            ((edev_status_t)-3)
#define EDEV_ERR_TIMEOUT         ((edev_status_t)-4)
#define EDEV_ERR_IO              ((edev_status_t)-5)
#define EDEV_ERR_UNSUPPORTED     ((edev_status_t)-6)
#define EDEV_ERR_NO_RESOURCE     ((edev_status_t)-7)
#define EDEV_ERR_CONFLICT        ((edev_status_t)-8)
```

APIs MUST use the classifications below consistently, preserving hardware versus input/state failures.

| Error | Use for |
|---|---|
| INVALID_ARG | Required NULL, invalid range/format, malformed slot index, invalid timeout. |
| INVALID_STATE | Repeat init, lifecycle violation, expired formerly valid reference, release while registered. |
| BUSY | Active operation/borrow or temporary occupancy; retry after that activity ends. |
| TIMEOUT | Documented deadline elapsed; not proof that async buffers are free. |
| IO | Mapped hardware/transport failure without a more specific allocated status. |
| UNSUPPORTED | Valid request for a capability not implemented by this driver/port. |
| NO_RESOURCE | Pool/registry capacity or a finite allocatable resource exhausted. |
| CONFLICT | Duplicate ID/address uniqueness or persistent exclusive-configuration/claim conflict; temporary in-flight occupancy is BUSY. |

Ports MUST map SDK/RTOS errors into this domain or allocated private codes. Ordinary drivers SHOULD use common errors; that needs no module range/table. Values -9 through -999 MUST remain reserved. A driver needing private codes MUST allocate a documented non-overlapping 256-value block from -1000 downward within int32_t, unique across its EDEV library and integrated modules. Example inclusive ranges: `[-1255, -1000]`, `[-1511, -1256]`. Single-module allocation MAY live in an existing header/document; multi-module libraries with private codes MUST have one central allocation record in an existing suitable header/document where possible. No runtime registry is implied. Private codes MUST have namespaced symbols and documented meanings; allocation conflicts MUST be checked at integration. Published assignments MUST remain stable when other modules are omitted. Uniqueness MUST NOT be claimed for unchecked external libraries.

Scalar/result-structure outputs, including value-form pool/slot/generation references, MUST remain unchanged on failure. Temporary results MAY be committed after success. Transfer buffers MAY be partially modified on error only when documented; they are not a valid successful result. NULL result outputs MUST be rejected before hardware access. For an API returning a pointer-form handle, validation order MUST be: reject NULL `out_handle`; otherwise set `*out_handle = NULL` under the caller's valid writable-storage precondition, then validate other inputs. Later failures leave it NULL. Value-form references do not use that reset rule. APIs MUST NOT claim arbitrary pointer-address validation or use NULL as the only error report.

Public APIs MUST validate required pointers, configuration ranges, selected required OPS, and initialization/state preconditions before hardware access, and leave consistent state after failure. A NULL context MAY be valid when the selected callback explicitly permits it; required context MUST be validated. There is no mandatory common base class or global device object.

### Initialization without a mandatory FSM

A driver reading initialization state MUST provide an initializer and require it before first use. It MAY read fields established by that initializer; other fields MUST be written before read. Arbitrary uninitialized automatic storage is unsupported. A live object MUST NOT be cleared/reinitialized to bypass cleanup.

For APIs with init/deinit: repeat init MUST return INVALID_STATE without changing the instance or touching hardware; failed init with no remaining resources MUST leave an uninitialized retryable object; deinit on an uninitialized object MUST return OK; successful deinit MUST permit init again without reapplying the initializer. A simple driver MAY use only an initialized flag. Truly stateless operations without init/deinit MAY omit that flag and an FSM. Deinit that merely forgets a borrowed binding does not acquire resource rollback obligations.

### Timing only where the driver needs it

A bounded synchronous port MAY own timeout enforcement entirely. Passing one configured budget to one complete transaction does not require another clock callback in the device driver. When the driver splits work into stages, it MUST preserve the documented operation-wide budget, including arbitration/wait time; either a bounded composite port call owns it or the driver calculates remaining time. Stage timeout MUST NOT restart the full budget silently. Real protocol conversion delays MUST use an appropriate bounded wait/progress mechanism.

Ordinary driver timeout arithmetic MUST use one monotonic uint32_t millisecond clock domain and unsigned elapsed subtraction, e.g. `(uint32_t)(now_ms - start_ms) >= timeout_ms`. A single timeout MUST be below `0x80000000u`; values at/above it, including `0xFFFFFFFFu`, MUST return INVALID_ARG rather than an infinite wait. Zero MUST mean no wait. Longer overall waits MUST be split into bounded intervals. SDK units and zero/infinite conventions MUST be adapted explicitly.

The default elapsed-tick algorithm MUST have checks less than half-range apart, including the first check, and within the project's permitted detection latency. Sleep clock progress and servicing assumptions MUST be documented. Other gap policies MAY be used with equivalent wrap-safe accounting, such as a maintained extended counter. A driver that owns no time arithmetic delegates those obligations to its bounded adapter rather than requiring application tick plumbing. Hard real-time intervals MUST use a platform cycle counter/timer with documented frequency/wrap behavior.

## Select advanced capabilities only on these triggers

Selection is internal design work, not an integration questionnaire. With sufficient device/target information, the agent SHOULD choose the smallest set and proceed; it SHOULD ask only about facts that materially change hardware behavior, timing, ownership, or public API. Selected extras MUST be reported briefly and unmeasured costs labeled estimates. An RTOS target alone MUST NOT require driver-owned tasks, queues, or mutex callbacks.

The execution profile MUST be stated separately from the capability set: bare-metal main loop, RTOS task, supported ISR path, or hard real-time path. Several MAY be supported; each claim MUST name its actual target/configuration and verification status. Reusing the same synchronous API from an existing task does not select an RTOS management layer.

| Trigger | Capability and cost | Apply section |
|---|---|---|
| Default: existing initialized port, synchronous calls | Static instance/configuration and only needed transfer callbacks | Default integration and core contracts |
| Owned resources/fallible teardown or multi-step recovery | Resource tracking and only necessary lifecycle states | [Resources](#resource-lifecycle-and-recovery) |
| Runtime claim/release from preallocated slots | Pool capacity/bookkeeping and optional checked references | [Pool](#fixed-pool) |
| Explicit enumeration/class-wide diagnostics/control | Registry entries, identity and lifetime protection | [Registry](#registry-and-pool-interaction) |
| Main-loop/task must advance asynchronous progress | Bounded process cadence and iteration | [Scheduling](#cooperative-scheduling) |
| Start returns before work finishes or hardware DMA/IRQ retains buffers | Terminal publication, buffers and synchronization | [Async](#asynchronous-irqdma) |
| Actual concurrent accesses need serialization | Reuse bus arbitration/external serialization first | [Concurrency](#shared-bus-and-rtos-concurrency) |
| Correctness depends on a fixed execution deadline | Target timing budget and binding choice | [Real time](#hard-real-time-and-hardware-binding) |

### Resource lifecycle and recovery

These requirements apply to resources actually acquired/held by this device, not borrowed shared-bus startup. On partial init failure, the driver MUST release acquired resources in reverse order. Successful rollback MUST restore retryable uninitialized state. The driver MUST retain unreleased resources and every cleanup dependency when rollback/deinit fails. CLEANUP_REQUIRED MUST be represented only where cleanup can fail or hardware may still hold resources; cleanup/recovery/status retries MUST remain available and new init/ordinary I/O MUST be rejected until cleanup succeeds. Retries MUST act only on still-owned resources, never double-release; the API MUST document how primary and cleanup errors remain observable.

With work pending, deinit MUST return BUSY without releasing resources or perform an explicitly bounded stop/drain. Failed stopping MUST retain resources for recovery. Successful cleanup MUST confirm that hardware and deferred accesses/notifications cannot touch released storage. A public cancel API is not required solely for teardown. A full FSM MAY model observable multi-step states; it is not required merely to initialize a synchronous device.

### Fixed pool

A pool MAY manage runtime claims from statically preallocated public instance slots; no heap or opaque storage is implied. The contract MUST define capacity, exhaustion, initialized slot storage, claim/release failures, synchronization, and stale-reference policy. Slots MUST NOT be reused with owned resources, active borrows, pending operations, or deferred work.

When reusable managed references need stale-use detection, checked pool identity/slot/generation references SHOULD be used. Pool metadata MUST be the sole authority for generations; driver init/deinit MUST NOT reset them. Release MUST invalidate the claim before reuse; free/retired slots MUST fail validation even if generation matches. Generations MUST NOT silently wrap into validity of old references: default to retiring an exhausted slot; an alternative MUST provide equivalent guarantees. Validation and actual use MUST share a lifetime-protected interval, such as external serialization or protected borrowing. Raw pointers alone MUST NOT be advertised as detecting reuse. Ordinary static device objects need no such mechanism.

### Registry and pool interaction

A registry MAY provide requested enumeration/control/diagnostics. Its contract MUST define IDs/duplicate policy, capacity, errors, rollback, unregister, lifetime protection, and stale membership. One shared registry MUST replace a duplicate driver-global list; it does not imply a pool/FSM/scheduler. Entries MUST reference original instances rather than copy/own device objects.

When also using a pool, registry entries MUST use the same pool/slot identity and authoritative generation where selected. Lookup MUST validate membership and live slot identity under lifetime protection. Unregister invalidates membership, not the caller's still-claimed pool reference. Persistent entry handles MUST NOT revive after re-registration; membership tracking MUST NOT become a second authority over pool generation.

Default teardown MUST be explicit unregister, successful cleanup/deinit, then slot release. Release while registered MUST return INVALID_STATE unchanged. Unregister during active access/borrow/async operation/pending callback MUST return BUSY with membership unchanged. Pending work MUST finish or quiesce through the documented progress/stop/recovery path before retry; no invented cancel capability is needed. Successful unregister MUST prevent new lookups and MUST NOT implicitly deinit. Lookup/register/unregister/release MUST be sufficiently serialized; a single-context implementation MAY use external serialization without a new framework.

Failed registration MUST leave no partial entry and preserve the caller's claim for explicit cleanup. Failed cleanup after unregister MUST retain the slot/dependencies for owner recovery, not reuse. Final release MUST require no resources/access/deferred work and invalidate old references before new claims. A registry without a pool has no pool-generation obligations.

### Cooperative scheduling

Only select `process()`/`process_all()` for real cooperative progress. Each call MUST be bounded, return promptly, and avoid busy-waiting, blocking hardware/locks, or unbounded retries. With a registry, default eligibility MUST be still-registered initialized instances whose current state supports process, including in-progress async work; uninitialized/CLEANUP_REQUIRED instances MUST be skipped, with explicit recovery APIs for the latter. Default order MUST be registration order; re-registration appends. Without a registry, a caller-provided explicit collection MUST be used in its order and with the same eligibility rules. Overrides MUST be documented.

All eligible devices MUST be serviced after an error; return the first error in iteration order, or OK for no errors/empty eligible set. Per-device error detail and cadence/work bounds MUST be available. Callback-side registration/removal MUST be forbidden by default; an alternative MUST implement safe deferred mutation. Generic iteration MUST NOT act as an ISR or hard real-time dispatcher.

### Asynchronous IRQ/DMA

Select asynchronous APIs only when an operation returns before completion or hardware/deferred processing retains access. The contract MUST identify accepted versus rejected starts, operation identity, progress mechanism, terminal outcomes, buffer return, and publication context. A rejected start MUST NOT start new access, disturb an accepted operation, or replace its status. Successful start gives the driver/hardware exclusive transfer use of borrowed buffers until documented safe return; allocation ownership remains with the caller. Buffer direction, size/alignment, cache maintenance, ordering, and descriptor/context lifetimes MUST be explicit where applicable.

Terminal notification means publication by callback, event, or queryable record; polling alone MAY satisfy it. Each accepted operation MUST have exactly one terminal commit and at most one terminal callback. All publication channels MUST refer to that same outcome/operation; repeated queries are not repeated commits. The default polling record MUST remain available until the next successful start, which authorizes replacing it; failed start MUST preserve it. A new start MUST NOT lose an undelivered prior event/callback: drain it first or preserve its identity/result separately. Optional callbacks/events need not be generated for a polling-only API.

Safe buffer return MUST establish that hardware, ISR, deferred processing, and result delivery no longer access the buffer. A hardware-idle flag alone is insufficient if deferred work still holds access. If early buffer return precedes deferred notification, delivery MUST use independent retained metadata, not the returned buffer. TIMEOUT, accepted cancel, or a stop request MUST NOT imply hardware has stopped. Failed stop MUST retain the resources and recovery context; the API MUST distinguish deadline observation from safe terminal publication when these occur at different times.

Cancel MAY be omitted; an API without cancellation MUST say so. If exposed, cancel/completion arbitration MUST select one terminal winner, define the return when completion already won, and preserve at-most-once publication and safe buffer return. Recovery/teardown MUST remain possible even without public cancel. An operation's terminal-error result does not authorize releasing instance storage while deferred callbacks still retain it.

Fallible OPS and terminal error statuses MUST use the shared error domain. Hardware OPS MUST NOT reenter public APIs for the same instance. User callbacks MUST run after terminal state is committed and all internal/shared-bus locks are released. Same-instance callback reentry MUST be documented as unsupported unless implemented and tested. An ISR adapter MUST perform only bounded ISR-safe work, with deferred processing for blocking operations. Publication/consumption MUST use synchronization appropriate to the target; `volatile` alone is not synchronization.

### Shared bus and RTOS concurrency

For genuinely concurrent callers, the driver MUST define same-instance serialization, shared-bus transaction arbitration, lock order, and allowed API/callback contexts. Reuse existing adapter/SDK locking or caller serialization first. A driver SHOULD NOT create its own task/queue/mutex when the existing task and bounded port already provide the required service. A no-op lock is valid only under an explicit single-context/external-serialization contract, never as a claim of concurrent safety.

Shared bus locks MUST cover the device's required atomic transaction scope and release before user callbacks. Borrowing one endpoint MUST NOT tear down a controller used by other devices. Blocking task locks MUST NOT be used from ISR; define separate bounded ISR paths only when needed. Multi-core ESP32 and ARM/RISC-V memory/interrupt ordering MUST be handled by the adapter or a selected synchronization layer, not assumptions about a single CPU.

### Hard real-time and hardware binding

When a deadline determines correctness, the execution profile MUST state target/clock, period, WCET budget, jitter, response latency, ISR/preemption budget, and compiler/optimization configuration. Unknown project values MUST be labeled assumptions or pending requirements, not invented guarantees. FOC algorithms need not enter the generic driver core. Hot paths MUST avoid unbounded loops/retries, blocking waits/locks, heap allocation, logging, and generic registry dispatch; bound selected synchronization and memory-access costs.

Runtime OPS is the default ordinary-path isolation. A real-time hot path MAY use direct platform calls or `static inline` compile-time binding, without an obligatory OPS pointer in its instance. Either mechanism MAY stand alone or coexist in one driver; no second implementation is required for an operation that has only one binding. Shared platform primitives SHOULD avoid duplicate adaptation code. State the runtime-selection limits of a fixed build target.

When bindings coexist for a physical device, they MUST share device state and resource ownership; do not initialize/release the same resource independently. A build MUST use consistent public types/configuration across translation units; different feature builds MAY trim layout with full consumer recompilation. Overlapping operations MUST have matching parameter, error, output, state-transition, ownership, and concurrency contracts for their documented contexts; timing can differ. A deliberately narrower ISR operation MUST be separately named/documented, not silently treated as equivalent to a blocking task API.

Function pointers MUST NOT be asserted inherently too slow; `inline`/LTO MUST NOT be assumed to remove overhead. For a claimed optimized hot path, verification MUST inspect generated code under the actual target configuration; measured performance claims MUST include target cycles/latency, workload, method, observed maximum, and margin against budget. A WCET bounding argument MUST state its basis, such as bounded loop counts, feasible worst-case paths, flash/cache/bus access costs, and interruption/preemption costs. Observed maximum or an added margin alone MUST NOT be presented as a proven worst-case bound. Without hardware, theoretical estimates and reproducible measurement steps MAY be delivered, explicitly labeled unmeasured; target compliance remains NOT RUN.

## Verification: author work, not extra integration plumbing

Verification belongs to the generated library delivery; it does not add application startup stages. Applicable driver logic MUST have compilation and focused fake-OPS API/state checks. Use the existing toolchain/test system. Multi-driver projects SHOULD share a minimal reusable fake-OPS harness; do not create a separate framework per driver or add a large dependency just to satisfy this Skill. Host tests do not substitute for target hardware evidence.

The report MUST identify actual target/configuration, command or procedure, observed result, and one of PASS / FAIL / NOT RUN / NOT APPLICABLE. Missing compiler, hardware, or Mock infrastructure means NOT RUN with reason, reproducible steps, and expected result; it is not NOT APPLICABLE. An excluded execution mode MAY be NOT APPLICABLE with a scope reason and any replacement evidence. Avoid filling the report with unselected capabilities. Test scope MUST follow what the driver actually claims to support; unverified support MUST be identified as such.

The applicable checks below MUST be performed and reported; unavailable execution MUST be marked NOT RUN with the required follow-up evidence. Unselected capabilities add no checks to a simple driver.

| Applicable scope | Checks and evidence |
|---|---|
| Ordinary integration | Compile the actual startup/read example with the library. Review new-driver init/config/direct operations, meaningful defaults, callback count, reused adapter, and second-device changes. No unused clock/lock/management hooks. |
| Core behavior | Invalid arguments/state; repeat init; deinit idempotence/reinit; configuration copied from temporary input, borrowed pointees retained correctly; independent instances; mapped errors and output unchanged/null behavior. |
| Protocol/timing | Actual framing/address/CS behavior, bounded adapter timeout mapping, zero/no-wait, accepted timeout boundary 0x7FFFFFFF, reject 0x80000000 and 0xFFFFFFFF. If driver computes time: wrap boundaries, total multi-stage budget, maximum servicing gap strictly below half-range and project detection latency; exclude gaps at/above it unless an alternative accounting mechanism is verified. |
| Owned resources | Failure at each acquisition/cleanup point, reverse rollback, retry only remaining resources, retained cleanup dependencies, no reuse before quiescence. No resource-failure matrix for a binding-only device. |
| Pool/registry | Selected capacity/conflict behavior; failed registration keeps claim; registered release unchanged INVALID_STATE; busy unregister unchanged; explicit teardown and cleanup failure recovery; old membership/slot references, reuse, generation exhaustion, and protected validation/use if checked references are supported. |
| Cooperative progress | Default eligibility/order, in-progress work, skip uninitialized/cleanup, re-registration at end, empty OK, continue after error/return first; bounded servicing and mutation policy. |
| Async | Reject versus accept, one terminal commit, repeated polling and retention, failed start preserves result, callback/event identity, safe DMA/deferred buffer return, timeout/stop failure. Cancel/completion races only if cancel exists. ISR/DMA/cache behavior needs target evidence. |
| Concurrent/RTOS | Supported same-instance and bus arbitration, callback after unlocking, no invalid ISR blocking, target ordering and multi-core assumptions where applicable. |
| Binding/real time | If overlapping paths exist, compare common contracts/failure behavior, shared ownership, and build-layout consistency. Inspect generated hot-path code; record target cycle/latency/jitter/ISR measurements against budgets, or label theoretical bound/estimate and pending hardware steps. |

Hardware-only checks MUST be run for a claim of verified support on that target; otherwise report them NOT RUN and give manual steps. A different architecture/SDK/RTOS MUST NOT inherit a PASS from an untested target. Compilation, host Mock, target-board function, and real-time evidence MUST be distinguished. Never report a proposed command, an illustrative skeleton, or a logical review as an executed test.

## Final acceptance

Before delivery, the agent MUST check the applicable items:

1. Ordinary integration starts with existing port reuse, one-time configuration/init, and direct operations; the target's callbacks and files are explicit. Adding a compatible second device requires no new adapter functions. Existing APIs are preserved when already suitable.
2. Public static storage, actual config/binding copies, borrowed lifetimes, instance isolation, initialization, errors, output behavior, and API/OPS documentation agree with the example and implementation.
3. Common status values and reserved range are unchanged; private codes, if any, have non-overlapping stable 256-value allocations and a central record in a multi-module library.
4. Only selected capabilities add states/resources/hooks. Combined pool/registry ownership, async terminal/buffer rules, concurrent locks, and overlapping binding contracts remain consistent where enabled.
5. Timeouts retain zero/no-wait and finite half-range semantics. No optional clock, scheduler, FSM, or cleanup-state requirement is reapplied to every simple driver.
6. Report actual validation and pending evidence honestly; lead the user to a usable example rather than requiring them to understand every optional mechanism first.
