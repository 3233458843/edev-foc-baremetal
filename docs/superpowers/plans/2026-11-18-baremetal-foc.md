# Bare-metal FOC Implementation Plan

> **For agentic workers:** Use superpowers:executing-plans for the steps below.

**Goal:** Build and document a portable two-topology FOC drive with optional Shell tuning.
**Architecture:** Reuse the existing portable core, separate topology math from the shared controller, and bind hardware through bounded callbacks. Keep Shell command processing in the foreground.
**Tech Stack:** C99, libm, CMake/CTest, optional edev-shell.
**Spec:** docs/superpowers/specs/2026-11-18-baremetal-foc-design.md

## Global Constraints

Caller-owned storage, no heap, no RTOS, ADC-synchronized control, EDEV status values. Target validation depends on the application board.

- [ ] Capture baseline with the existing three-phase and Shell binding test sources.
- [ ] Extend tests/test_foc.c for start validation, signed stepper output, current limit, and runtime parameter application. Extend include/edev_foc.h and implement the contracts in src/edev_foc.c.
- [ ] Test staged commands and fixed-row updates in components/shell_binding/test_binding.c, then implement the commands with the existing edev-shell interface.
- [ ] Build tests and the no-output demo with CMake, verify Cortex-M4 compilation, and write the application guide and source walkthrough.

