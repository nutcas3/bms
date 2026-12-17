I created a comprehensive 18-item todo list covering the remaining work. The immediate first todo is to finish and verify the partial hardening changes already made but not yet fully validated.

## Current baseline

Already present:

- Cargo workspace with host CLI, `bms-hal`, `bms-core`, `bms-sim`, three AFE crates, and STM32G474 firmware crate.
- Fixed-point measurement types and hardware traits. <ref_file file="/Users/nutcase/Documents/mines/remakes/bms/crates/bms-hal/src/traits.rs" />
- Deterministic core engine, state machine, contactor sequencing, fault manager, balancing planner, SoC/SoP baseline, and telemetry encoding. <ref_file file="/Users/nutcase/Documents/mines/remakes/bms/crates/bms-core/src/engine.rs" />
- Host simulator and CSV CLI scenarios.
- Initial LTC6802, ADBMS68xx, and BQ769x0 codec/adapter crates.
- Embassy STM32G474 composition skeleton that builds for `thumbv7em-none-eabihf`. <ref_file file="/Users/nutcase/Documents/mines/remakes/bms/firmware/stm32g474/src/main.rs" />
- Recent partial hardening: voltage recovery hysteresis, recoverable-latch clearing, zeroed power limits after trip, corrected resistance scaling, and single-transaction SPI reads.

## Remaining-work plan

### Phase 0 — Stabilize the current baseline

1. Finish the interrupted hardening pass.
   - Run full workspace formatting, tests, and clippy.
   - Run every simulator scenario.
   - Run both `cargo check` and `cargo build` for `thumbv7em-none-eabihf`.
   - Fix regressions before expanding scope.
   - Commit the baseline if you want versioned checkpoints.

2. Add repository documentation.
   - Architecture and crate dependency diagram.
   - Host build/test commands.
   - Simulator profile/scenario usage.
   - Embedded target installation, build, flashing, and probe-rs instructions.
   - Explicit STM32G474 pinout assumptions.
   - Safety limitations and unvalidated-hardware warnings.
   - Clear extension points in the firmware skeleton.

### Phase 1 — Make the core safety behavior complete

3. Complete the fault action matrix.
   - Implement distinct warning, derate, recoverable-trip, and permanent-latch behavior.
   - Add staged response: zero or derate current limits first, then open contactors after a configurable safe delay.
   - Add tests for every fault kind.
   - Add recovery tests showing faults neither flap nor clear too early.

4. Improve contactor sequencing.
   - Consume `ContactorFeedback` rather than assuming GPIO state.
   - Detect welded contactors both before closing and after opening.
   - Use correct close ordering: negative → precharge → main positive → precharge release.
   - Add configurable overlap, settle, and backout timing.
   - Model contactor-driver behavior such as pull-in versus PWM hold.

5. Improve estimation.
   - Correctly account for parallel capacity.
   - Add persistent rest/full-charge SoC anchors.
   - Track charge/discharge throughput and cycle count.
   - Replace the placeholder capacity-fade SoH with measured capacity tracking.
   - Use estimated resistance for voltage-sag-aware CCL/DCL calculations.
   - Add temperature/SoC derate curves.
   - Keep a clean estimator trait/interface for a future EKF.

6. Improve balancing.
   - Add balancing refresh/duty scheduling.
   - Enforce per-segment simultaneous-channel limits.
   - Suppress balancing on open-wire, invalid, overtemperature, or faulted cells.
   - Add thermal modeling for balancing resistors/AFE temperature.
   - Test multi-segment high-voltage masks.

### Phase 2 — Make simulation behavior realistic

7. Correct and enrich the virtual battery model.
   - Replace the rough linear OCV inversion with chemistry-specific inverse OCV tables.
   - Add cell temperature dynamics.
   - Add current-sensor offset, noise, dropout, and drift injection.
   - Add contactor feedback simulation.
   - Add open-wire and intermittent AFE communication scenarios.

8. Expand CLI scenarios.
   - Overtemperature and undertemperature.
   - Charge/discharge overcurrent.
   - Missing or invalid measurements.
   - Open-wire detection.
   - HVIL and isolation faults.
   - Fault recovery and clear-fault behavior.
   - Long-run Coulomb-count stability.
   - Balancing thermal suppression.

### Phase 3 — Persistence, telemetry, and diagnostics

9. Implement persistent-state architecture.
   - Atomic double-buffer or journal model.
   - Persistent SoC and calibration data.
   - Cycle counters and lifetime statistics.
   - Fault freeze frames/black-box snapshots.
   - Simulated NVM corruption/brownout tests.

10. Expand telemetry and charger control.
   - Deterministic fast/slow frame scheduling.
   - Configurable CAN IDs.
   - Cell voltage/temperature frames.
   - Detailed fault/status frames.
   - Charger voltage/current handshake model.
   - CAN command decoding for enable/disable/charge/clear-faults.
   - DBC-style signal documentation.

11. Add diagnostics and service interfaces.
   - Diagnostic trouble-code model.
   - Freeze-frame capture.
   - Factory/end-of-line test hooks.
   - Host-side diagnostic CLI.
   - Path toward UDS/CAN-FD diagnostics without overclaiming compliance.

### Phase 4 — Complete AFE driver families

12. Complete LTC6802 support.
   - Validate legacy command/address encoding against `openBMS` and datasheet behavior.
   - Multi-board addressed/daisy-chain support.
   - Cell, temperature, flag, and open-wire register decoding.
   - Config readback.
   - Conversion timing.
   - Error and transaction tests.

13. Complete ADBMS68xx support.
   - Multi-device daisy-chain buffer layout.
   - isoSPI bridge abstraction.
   - Wake-up/idle handling.
   - Auxiliary/temperature registers.
   - PWM/discharge controls.
   - ADBMS6811/6820/6830/2950 differences explicitly modeled.
   - PEC mismatch and communication-loss tests.

14. Complete BQ769x0 support.
   - Pack voltage, current, and temperature registers.
   - Protection status decoding.
   - FET/charge/discharge control.
   - Variant-specific register maps for BQ76920/30/40.
   - CRC and CRC-less modes.
   - Calibration handling.
   - Mock-I2C transaction tests.

### Phase 5 — Turn the STM32G474 skeleton into real firmware integration

15. Replace placeholder acquisition with real hardware wiring.
   - SPI/isoSPI interface to the selected AFE.
   - Current-sensor ADC or Hall-effect input.
   - NTC temperature inputs.
   - Pack/link voltage measurements.
   - HVIL and isolation-monitor inputs.
   - Contactor auxiliary feedback.
   - Board-specific pin map separated from portable logic.

16. Add STM32 system services.
   - Independent watchdog servicing.
   - Brownout/reset handling.
   - NVM persistence.
   - Charger-control CAN output.
   - CAN command handling.
   - Sleep/wake behavior.
   - Separate fast acquisition, protection, contactor, telemetry, and low-rate housekeeping tasks.

17. Add embedded validation tooling.
   - CI-friendly embedded check/build commands.
   - Linker/memory-map validation.
   - defmt logging configuration.
   - probe-rs flashing instructions.
   - Hardware-in-the-loop test harness.
   - Board validation checklist.

### Phase 6 — Final safety review and closeout

18. Final review.
   - Compare implementation against the approved architecture.
   - Document silicon assumptions not validated on hardware.
   - Review every fail-safe path.
   - Run all host and embedded checks.
   - Confirm no misleading production-safety claims.
   - Commit the completed workspace.

The todo list now mirrors these 18 items in execution order.