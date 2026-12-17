# BMS Remaining Work, Research References, and Execution Plan

Last updated: 2026-12-17 (status synchronized with implementation progress)

**This file is intentionally not tracked in git** (see `.gitignore`).

This file combines the remaining implementation plan with the external firmware, driver, simulation, protocol, persistence, diagnostics, and embedded-Rust references found during the search. It is organized around the local directories:

- `crates/bms-hal` — portable fixed-point types and hardware traits
- `crates/bms-core` — state machine, protection, contactor sequencing, estimation, balancing, telemetry
- `crates/bms-sim` — host battery/AFE/contactor simulator and CLI scenarios
- `drivers/bms-afe-ltc6802` — legacy Linear/ADI LTC6802 monitor support
- `drivers/bms-afe-adbms68xx` — ADI ADBMS68xx/ADBMS6830-style monitor support
- `drivers/bms-afe-bq769x0` — TI BQ76920/30/40 monitor support
- `firmware/stm32g474` — Embassy no_std STM32G474 integration target

Status legend:

- `[ ]` not started
- `[~]` partially implemented or in progress
- `[x]` complete for the current first iteration

---

## 1. Local implementation audit

| Local path | Current state | Main gaps |
|---|---|---|
| `crates/bms-hal` | Fixed-point units, measurement frames, balancing mask, blocking traits, persistent-state type | No async traits, no concrete NVM/flash adapter, no richer CAN/charger/diagnostic types |
| `crates/bms-core` | Config/profiles, state machine, debounced faults, contactor sequencer with feedback/welded/overlap, staged fault opening, Coulomb counting with parallel capacity, throughput/cycle tracking, resistance-aware SoP, hysteresis balancing controller, persistence export/import + CRC records, CAN frame scheduling + command decoding | SoH capacity tracking still placeholder; no temperature/SoC derate curves; no freeze frames; no DTC model |
| `crates/bms-sim` | Virtual pack with exact inverse OCV, lumped thermal dynamics, sensor noise/offset injection, open-wire/invalid/HVIL/isolation injection, SimulatedNvm double-buffer store, 13 scenarios incl. recovery | No sensor drift/dropout scenarios yet; no long-run stability scenario; no balancing thermal suppression scenario |
| `drivers/bms-afe-ltc6802` | Basic command constants, config bitmap, packed cell decode, blocking SPI adapter, one-transaction regression test | Command/address format not fully validated; no temperature/flag/open-wire decoding; no multi-board chain; no conversion timing/readback |
| `drivers/bms-afe-adbms68xx` | PEC15, command framing, config encoding, basic single-device cell-group read/write | No real daisy chain, isoSPI bridge behavior, wakeup/idle states, aux/temperatures, PWM discharge, ADBMS2950 differences, or device-variant model |
| `drivers/bms-afe-bq769x0` | Variant model, basic cell voltage decode, status read, balancing registers, I2C adapter | No pack voltage/current/temperature, protection config/status decode, FET control, CRC mode, calibration, or variant-correct initialization |
| `firmware/stm32g474` | Compileable/linkable Embassy skeleton with clock, FDCAN, GPIO, tasks, core-engine wiring | Measurements are placeholders; no real AFE/SPI/ADC/NTC/HVIL/isolation inputs; no watchdog, NVM, charger control, CAN commands, sleep, or board-specific pin map |

Hardening already applied and verified (62 tests passing, clippy clean, embedded target checks):

- independent voltage recovery hysteresis
- recoverable precharge latch clearing while welded contactor remains permanent
- faulted engine zeroes CCL/DCL and opens contactors
- internal-resistance milli-ohm scaling corrected
- LTC6802/ADBMS SPI command+read operations stay in one chip-select transaction
- staged fault opening with soft-disconnect window and immediate-open bypass for severe faults
- contactor feedback evaluation, post-open welded detection, main/precharge overlap timing
- parallel-capacity-aware coulomb counting, throughput/cycle statistics, resistance-aware power limits
- balancing enter/exit hysteresis and refresh scheduling
- persistent-state records with CRC-32, double-buffer slot selection, engine export/import and dirty tracking
- deterministic CAN fast/slow/cell frame scheduling, slow status frame, CAN command decoding
- exact inverse-OCV simulation, thermal dynamics, sensor noise/offset injection
- expanded scenario suite: overtemp, overcurrent, invalid measurements, open-wire, HVIL, isolation, recovery

---

## 2. Important licensing note

Several references are useful behaviorally but must not be copied blindly:

- **GPL** projects such as VESC may impose copyleft if code is copied or derived.
- **CC/noncommercial** projects such as the old `rickygu/openBMS` may be unsuitable for commercial reuse.
- Vendor/example code and datasheet-derived sequences may have separate terms.
- Before copying anything beyond facts, command values, register meanings, or independently reimplemented behavior, add a license-review task decision for this repository.

Rule for this project: use external projects as **behavioral and architectural references**; write original Rust implementations unless the license is explicitly compatible and attribution is intentional.

---

## 3. Reference matrix

### 3.1 Core BMS architecture, state machines, faults, contactors

| Reference | Use it for | Relevant local work |
|---|---|---|
| [foxBMS/foxbms-2](https://github.com/foxBMS/foxbms-2) and [BMS module docs](https://docs.foxbms.org/software/modules/application/bms/bms.html) | Validated-measurement architecture, central state machine, separation of plausibility from actuation | `bms-core` state machine, fault architecture, documentation |
| [LibreSolar/bms-firmware](https://github.com/LibreSolar/bms-firmware) | Mature Zephyr BMS configuration model, protection thresholds, balancing behavior, multi-AFE abstraction, tests | `bms-core`, `bms-hal`, BQ drivers, docs |
| [vedderb/vesc_bms_fw](https://github.com/vedderb/vesc_bms_fw) | Mature balancing prioritization, charge control, low-power sleep, Ah/Wh counting, distributed balancing, bootloader integration concepts | balancing, estimation accounting, power management |
| [ramdoor/JK_BMS_T2CAN](https://github.com/ramdoor/JK_BMS_T2CAN) | Soft disconnect concept: ramp CCL/DCL to zero before opening contactors to reduce arcing | fault action matrix, contactor opening sequence |
| [sarparslan/ev-charging-controller](https://github.com/sarparslan/ev-charging-controller) | Precharge/contact monitoring state flow, CAN watchdog concepts | contactor sequencer, telemetry watchdogs |
| [FSLART/lart_bms](https://github.com/FSLART/lart_bms) | Contactor feedback service, precharge state machine, active-fault tracking, watchdog reset detection | core contactor and STM32 integration |
| [solarcaratuva/Rivanna3S HIL precharge issue](https://github.com/solarcaratuva/Rivanna3S/issues/326) | Concrete staged precharge sequence and HIL test expectations | precharge tests, HIL planning |
| [lhr-solar/BPS-Leader](https://github.com/lhr-solar/BPS-Leader) | Solar-car fault taxonomy and precharge fault handling examples | fault kinds, precharge edge cases |
| [lhr-solar/PS-ActivePrecharge](https://github.com/lhr-solar/PS-ActivePrecharge) | Dedicated contactor/precharge board firmware structure | future distributed/contactor-board design |

### 3.2 SoC/SoH estimation and battery simulation

| Reference | Use it for | Relevant local work |
|---|---|---|
| [open-batt/openbms-firmware](https://github.com/open-batt/openbms-firmware) | 2-RC model, onboard HPPC parameter extraction, EEPROM model storage, EKF SoC, capacity learning, SoH, temperature compensation, communication protocol | estimation roadmap, persistence, service protocol |
| [hossein-electronics-engineer/battery-soc-estimation](https://github.com/hossein-electronics-engineer/battery-soc-estimation) | Python-to-C validation workflow for 1RC/2-state EKF | future EKF validation method |
| [aqjole/EKF_SoC_Estimator](https://github.com/aqjole/EKF_SoC_Estimator) | Well-documented embedded EKF validation, error metrics, Cortex-M resource cost | future EKF acceptance criteria |
| [Shreeichchha/EV-Battery-Management-System-](https://github.com/Shreeichchha/EV-Battery-Management-System-) | Lightweight ESP32 EKF implementation concept | future EKF reference |
| [crakashp2905-hub/BMS-TWIN](https://github.com/crakashp2905-hub/battery-management-system-digital-twin) | Broad digital-twin architecture, ECM/thermal/balancing/fault modules, estimator registry, validation volume | `bms-sim` roadmap, not direct code copying |
| [vicena-labs/battery-research-twin](https://github.com/vicena-labs/battery-research-twin) | PyBaMM-based reproducible battery modeling and validation | high-fidelity simulator comparison |
| [diawbirane10-lgtm/Digital_Twin_Li-ion_Batt_Packs](https://github.com/diawbirane10-lgtm/Digital_Twin_Li-ion_Batt_Packs) | 2-RC simulation plus telemetry diagnostics workflow | simulator feature ideas |
| [m0in92/bmslogic](https://github.com/m0in92/bmslogic) | ECM/ESC/thermal/degradation simulation toolkit concepts | `bms-sim` physics roadmap |
| [ash3spho3nix/Virtual-HIL](https://github.com/ash3spho3nix/Virtual-HIL) | Virtual HIL CAN emulation and BMS test-platform concept | future HIL/simulator integration |
| [raviffg/bms-thermal-guard](https://github.com/raviffg/bms-thermal-guard) | Thermal runaway dT/dt guard, balancing hysteresis, thermal latency modeling | thermal fault tests, simulation |

### 3.3 CAN telemetry, charger control, and service protocols

| Reference | Use it for | Relevant local work |
|---|---|---|
| [bruinformula/mk11-bms-mcu](https://github.com/bruinformula/mk11-bms-mcu) | STM32G474 + ADBMS6830 firmware, Elcon charger control, J1772, CAN telemetry, JSON debug output | firmware, telemetry, charger control |
| [karlding/elcon-charger-dbc](https://github.com/karlding/elcon-charger-dbc) | Elcon UHF charger DBC and cantools decode workflow | charger frame validation |
| [collin80/bms ElconCharger.cpp](https://github.com/collin80/bms/blob/master/ElconCharger.cpp) | Concrete Elcon charger command/status IDs and taper-current behavior | charger state machine reference |
| [EnnoidMe/ENNOID-BMS](https://github.com/EnnoidMe/ENNOID-BMS) | Master/slave isoSPI high-power BMS, contactor outputs, charger detection, USB configuration tool | system-level design reference |
| [ENNOID-BMS-Tool releases](https://github.com/EnnoidMe/ENNOID-BMS-Tool/releases) | Charger detection and separate charge/discharge current reporting ideas | telemetry/charging behavior |
| [open-batt/openbms-firmware](https://github.com/open-batt/openbms-firmware) | UART/I2C binary protocol, CAN status broadcast, register map | future diagnostic/service interface |

### 3.4 Persistence, NVM, logging, watchdog, embedded Rust infrastructure

| Reference | Use it for | Relevant local work |
|---|---|---|
| [tweedegolf/sequential-storage](https://github.com/tweedegolf/sequential-storage) | Production-oriented power-fail-safe embedded flash map/queue, wear leveling | persistent SoC/counters/config |
| [embassy-rs/ekv](https://github.com/embassy-rs/ekv) | Rust embedded key-value database with transactions, CRC, wear leveling, power-fail safety | candidate NVM backend |
| [simple-kvdb docs](https://docs.rs/simple-kvdb/latest/simple_kvdb/) | Small no_std key-value database, ring sector rotation, two-phase commit | lightweight NVM candidate |
| [tickv docs](https://docs.rs/tickv/latest/tickv/) | Tiny circular key-value flash storage design | alternative NVM reference |
| [moore/borromean](https://github.com/moore/borromean) | Log-structured no_std durable flash storage and WAL concepts | fault-log/lifetime-history design |
| [justinlhudson/embassy-stm32-starter](https://github.com/justinlhudson/embassy-stm32-starter) | Embassy STM32 flash storage, board abstraction, HIL tests, watchdog/flash timing warning | firmware infrastructure |
| [piersfinlayson/task-watchdog](https://github.com/piersfinlayson/task-watchdog) | Embassy multi-task watchdog pattern | firmware watchdog service |
| [sunipkm/embassy-task-watchdog](https://github.com/sunipkm/embassy-task-watchdog) | no_std Embassy task watchdog multiplexing into hardware watchdog | firmware watchdog service |
| [embassy-stm32 flash driver](https://github.com/embassy-rs/embassy/blob/main/embassy-stm32/src/flash/mod.rs) | Official flash API behavior and constraints | STM32 NVM implementation |

### 3.5 LTC6802 references

| Reference | Use it for | Relevant local work |
|---|---|---|
| [rickygu/openBMS](https://github.com/rickygu/openBMS) | Original LTC6802-2 EV BMS behavior, daughterboard topology, balancing, Coulomb counting | `drivers/bms-afe-ltc6802` behavior validation |
| [PowerStat/LTC6802](https://github.com/PowerStat/LTC6802) | Arduino library implementation for LTC6802-1/LTC6802-2 | command/framing cross-check |
| LTC6802-1/LTC6802-2 datasheets | Required authoritative command timing, voltage scaling, temperature/flag/open-wire behavior | must obtain/read before claiming hardware compatibility |

### 3.6 ADBMS68xx / ADBMS6830 / ADBMS2950 / isoSPI references

| Reference | Use it for | Relevant local work |
|---|---|---|
| [ManchesterStingerMotorsports/g474-bms](https://github.com/ManchesterStingerMotorsports/g474-bms) | Exact STM32G474 + ADBMS6822 + ADBMS2950 + seven ADBMS6830 architecture; isoSPI wake-up notes and chain limitations | primary hardware reference |
| [bruinformula/mk11-bms-mcu](https://github.com/bruinformula/mk11-bms-mcu) | STM32G474RE + ADBMS6830, FreeRTOS task structure, balancing PWM, charging, CAN | firmware and driver behavior |
| [FSLART/lart_bms](https://github.com/FSLART/lart_bms) | ADBMS6822/6830 chain, contactor feedback, EEPROM, IVT-S, CAN DBC | integration reference |
| [NU-Formula-Racing/adbms](https://github.com/NU-Formula-Racing/adbms) | ADBMS6830/2950/6822 custom BMS design and analysis | device-chain design reference |
| [green-lion-racing/glr-2024e-bms](https://github.com/green-lion-racing/glr-2024e-bms) | NUCLEO-G474RE + ADBMS6830/2950/6822 and Formula Student requirements | STM32G474 validation reference |
| [DalFSAE/battery-management-system](https://github.com/DalFSAE/battery-management-system) | STM32 ADBMS6830 firmware organization/testing | reference implementation structure |
| [ManchesterStingerMotorsports/Battery-Management-System](https://github.com/ManchesterStingerMotorsports/Battery-Management-System) | Earlier STM32F407 + ADBMS chain attempt; explicitly incomplete areas reveal pitfalls | risk reference |
| [ADI EVAL-ADBMS2950-BASIC software guide](https://developer.analog.com/docs/system-level/solutions/reference-designs/eval-adbms2950-basic/software.html) | Official evaluation software flow and no-OS driver availability | authoritative behavior comparison |
| [ADI AD-BMSE2E3W-SL reference design](https://developer.analog.com/docs/system-level/solutions/reference-designs/ad-bmse2e3w-sl/index.html) | 72-96V reference design using ADBMS6830 + ADBMS2950 + ADBMS6822 | system architecture reference |
| ADBMS6830/ADBMS2950/ADBMS6822 datasheets | Required authoritative state machines, command sets, timing, PEC, sleep/wake, register semantics | mandatory before hardware validation claims |

### 3.7 TI BQ769x0 / BQ76952 references

| Reference | Use it for | Relevant local work |
|---|---|---|
| [LibreSolar/bms-firmware](https://github.com/LibreSolar/bms-firmware) | Production-style multi-device support for BQ76920/30/40 and BQ76952 | behavioral reference for BQ driver and core integration |
| [IvanLi-CN/bq769x0-async-rs](https://github.com/IvanLi-CN/bq769x0-async-rs) | Rust embedded-hal BQ76920/30/40 driver with sync/async, CRC, telemetry, protections, balancing, FETs | primary Rust reference for completing `bms-afe-bq769x0` |
| [romixlab/bq769x0](https://github.com/romixlab/bq769x0) | Rust HAL with threshold configuration, Coulomb counter, protection setup, balancing constraints | secondary Rust reference |
| [JaskRendix/bq76952](https://github.com/JaskRendix/bq76952) | Async no_std Rust BQ76952 driver with typed data memory, telemetry, protection, FET control, balancing | future BQ76952 crate or feature expansion |
| [BotoX/xiaomi-m365-compatible-bms bq769x0.cpp](https://github.com/BotoX/xiaomi-m365-compatible-bms/blob/master/src/bq769x0.cpp) | Older mature balancing and register implementation derived from LibreSolar/mbed work | behavioral cross-check |
| TI BQ76920/30/40 datasheets and BQ76952 technical reference manual | Required authoritative register maps, ADC calibration, CRC, protection behavior, FET semantics | mandatory before hardware validation claims |

### 3.8 Rust/embedded firmware references

| Reference | Use it for | Relevant local work |
|---|---|---|
| [andreamu02/BMS_Rust_RaceUP](https://github.com/andreamu02/BMS_Rust_RaceUP) | Embassy no_std BMS task architecture, LTC6811 SPI/DMA, CAN, USB logging, rolling filtering | firmware architecture reference |
| [GyrocopterLLC/bms4-rust](https://github.com/GyrocopterLLC/bms4-rust) | Small Rust STM32 4S BMS implementation | simple Rust reference |
| [thrila/battery_management_controller](https://github.com/thrila/battery_management_controller) | Bare-metal Rust ESP32 protection loop and config separation | simple portable-core reference |
| [IvanLi-CN/ups120](https://github.com/IvanLi-CN/ups120) | Rust workspace split across smart-battery STM32 and ESP32 system controller | workspace/firmware organization |
| [Keelan-Reilly/BMS_Firmware](https://github.com/Keelan-Reilly/BMS_Firmware) | Explicit pre-hardware validation matrix and honest hardware-dependent status list | validation/documentation pattern |

### 3.9 Diagnostics, UDS, bootloader, OTA

| Reference | Use it for | Relevant local work |
|---|---|---|
| [DieBieEngineering/DieBieMS-Bootloader](https://github.com/DieBieEngineering/DieBieMS-Bootloader) | STM32 BMS bootloader flash mapping and update workflow | future bootloader design |
| [GamzeAkcay/stm32-uds-bootloader](https://github.com/GamzeAkcay/stm32-uds-bootloader) | Handwritten ISO-TP/UDS bootloader pipeline, power-loss testing, STM32 flash layout | future UDS/OTA implementation reference |
| [LittleBasdart/UdsBootloader](https://github.com/LittleBasdart/UdsBootloader) | CHARON UDS + ISO-TP bootloader structure for STM32L4 | alternative UDS reference |
| [CANoe UDS diagnostic simulation](https://github.com/amanullahroshan42-star/CANoe-Based-UDS-Diagnostic-Simulation-with-OTA-Readiness-Validation) | DTC lifecycle, debounce, security access, OTA safety interlock concepts | diagnostics/OTA state-machine reference |
| [schmmd/soleCAN BMS diagnostic port](https://github.com/schmmd/soleCAN/tree/main/bms) | Real-world UDS DID map and reverse-engineering documentation style | diagnostic documentation reference |

---

## 4. Execution todos

### Phase 0 — stabilize and document current baseline

- [x] 1. Finish and verify the in-progress hardening pass.
  - `cargo fmt --all`, `cargo test --workspace` (62 tests passing), clippy with warnings denied all pass.
  - Embedded `cargo check` for `thumbv7em-none-eabihf` passes.
  - Focused regression tests cover every hardening change.

- [x] 2. Add repository documentation.
  - `README.md` added with architecture, crate layout, host/simulator/embedded commands, flashing notes, safety limitations, and reference policy.
  - Remaining: explicit STM32G474 pinout assumptions table and extension-point list (tracked under item 15/17).

### Phase 1 — complete core safety behavior

- [x] 3. Complete the fault action matrix.
  - Severity ladder implemented: warning, derate, recoverable trip, permanent latch.
  - Staged response: limits zeroed immediately, contactors open after configurable soft-disconnect delay; severe faults (welded, precharge timeout, HVIL, isolation, AFE loss, invalid measurements, extreme overcurrent) bypass the delay.
  - Tests cover fault kinds, recovery hysteresis, and staged opening.

- [x] 4. Improve contactor sequencing.
  - `ContactorFeedback` consumed with actuation-time-aware mismatch detection.
  - Welded detection both before closing (link already at pack voltage) and after opening (link fails to decay past `weld_check_ms`).
  - Correct ordering: negative → settle → precharge → rise verification → main close → configurable overlap → precharge release.
  - Remaining: contactor-driver pull-in/hold PWM behavior (moved to firmware item 16).

- [x] 5. Improve estimation.
  - Parallel capacity correctly scales coulomb counting.
  - Charge/discharge throughput and cycle-count tracking added (`BatteryStatistics`).
  - Resistance-aware voltage-sag CCL/DCL limiting added.
  - Persistent SoC restore implemented via `import_persistent_state`.
  - Remaining: measured-capacity SoH, temperature/SoC derate curves, estimator trait for future EKF.

- [x] 6. Improve balancing.
  - Stateful `BalancingController` with enter/exit hysteresis (exit at half the entry delta) and refresh scheduling.
  - Per-segment simultaneous limits, open-wire/invalid/overtemp suppression already present and now held stable between refreshes.
  - Thermal suppression groundwork present in sim; balancing-resistor thermal modeling per-AFE remains open.

### Phase 2 — make simulation realistic

- [x] 7. Correct and enrich the virtual battery model.
  - Exact inverse OCV via binary search over the core chemistry tables.
  - Lumped thermal dynamics (I²R heating, balancing bleed heat, Newtonian cooling).
  - Deterministic current-sensor offset/noise injection; open-wire and comms-loss injection already present.
  - Contactor feedback simulation present (incl. welded-following mode).
  - Remaining: sensor dropout/drift injection, per-cell temperature distribution.

- [x] 8. Expand CLI scenarios.
  - Added: overtemperature, discharge overcurrent, invalid measurements, open-wire, HVIL open, isolation fault, fault recovery.
  - Remaining: undertemperature, charge overcurrent, long-run coulomb stability, balancing thermal suppression, precharge backout/feedback timeout scenarios.

### Phase 3 — persistence, telemetry, diagnostics

- [x] 9. Implement persistent-state architecture.
  - Chosen strategy: custom double-buffered CRC-32 records (`bms_core::persist`), keeping the dependency footprint zero in the core; `sequential-storage`/`ekv` remain candidates for the firmware flash backend.
  - Persistent SoC, throughput, cycle counters, generation counter implemented; engine export/import + dirty tracking implemented.
  - `SimulatedNvm` with write-failure and corruption injection; tests cover roundtrip, corruption rejection, slot fallback.
  - Remaining: fault freeze frames/black-box snapshots, flash-backend integration on target.

- [x] 10. Expand telemetry and charger control.
  - Deterministic fast/slow/cell-rotating `FrameScheduler`; engine reports due frames per step.
  - Detailed slow status frame (full fault bitset + power limits); fast frame and cell frame encoders.
  - CAN command decoding (enable/disable/charge/clear-faults/sleep) with malformed-traffic rejection.
  - Remaining: configurable CAN ID map, Elcon-compatible charger profile abstraction, DBC documentation/cantools validation.

- [ ] 11. Add diagnostics and service interfaces.
  - Diagnostic trouble-code model.
  - Freeze-frame capture.
  - Factory/end-of-line test hooks.
  - Host-side diagnostic CLI.
  - Path toward UDS/ISO-TP without overclaiming compliance.
  - Future OTA gatekeeper states and dual-bank update safety policy.

### Phase 4 — complete AFE driver families

- [ ] 12. Complete LTC6802 support.
  - Obtain and read the LTC6802-1/LTC6802-2 datasheets.
  - Validate legacy command/address encoding against `rickygu/openBMS` and `PowerStat/LTC6802`.
  - Multi-board addressed/daisy-chain support.
  - Cell, temperature, flag, and open-wire register decoding.
  - Config readback, conversion timing, error and transaction tests.

- [ ] 13. Complete ADBMS68xx support.
  - Obtain and read ADBMS6830, ADBMS2950, and ADBMS6822 datasheets.
  - Multi-device daisy-chain buffer layout.
  - isoSPI bridge abstraction and wakeup/idle handling.
  - Auxiliary/temperature registers, PWM/discharge controls.
  - ADBMS6811/6820/6830/2950 differences explicitly modeled.
  - PEC mismatch and communication-loss tests.

- [ ] 14. Complete BQ769x0 support.
  - Obtain and read TI BQ76920/30/40 datasheets; consider BQ76952 TRM for future support.
  - Pack voltage, current, and temperature registers.
  - Protection status decoding, FET charge/discharge control.
  - Variant-specific register maps for BQ76920/30/40.
  - CRC and CRC-less modes, ADC calibration and coulomb-counter semantics.
  - Mock-I2C transaction tests.

### Phase 5 — real STM32G474 integration

- [ ] 15. Replace placeholder acquisition with real hardware wiring.
  - SPI/isoSPI interface to selected AFE chain.
  - Current-sensor ADC or Hall-effect input, NTC temperature inputs.
  - Pack/link voltage measurements, HVIL and isolation-monitor inputs.
  - Contactor auxiliary feedback.
  - Board-specific pin map separated from portable logic.
  - Confirm exact production board pinout before assigning final pins.

- [ ] 16. Add STM32 system services.
  - Independent watchdog service with per-task check-in.
  - Brownout/reset handling.
  - NVM persistence using selected flash backend.
  - Charger-control CAN output, CAN command handling, sleep/wake behavior.
  - Contactor pull-in/hold PWM driving.
  - Separate fast acquisition, protection, contactor, telemetry, and housekeeping tasks.

- [ ] 17. Add embedded validation tooling.
  - CI-friendly embedded check/build commands.
  - Linker/memory-map validation, defmt logging configuration.
  - probe-rs flashing instructions.
  - Hardware-in-the-loop test harness.
  - Board validation checklist modeled after Keelan-Reilly's explicit hardware-dependent matrix.

### Phase 6 — final safety review and closeout

- [ ] 18. Final review.
  - Compare implementation against the approved architecture.
  - Document silicon assumptions not validated on hardware.
  - Review every fail-safe path.
  - Review license compatibility for every copied or derived implementation detail.
  - Run all host and embedded checks.
  - Confirm no misleading production-safety claims.
  - Commit the completed workspace.

---

## 5. Required document/datasheet acquisition checklist

These are authoritative inputs that web search alone cannot replace:

- [ ] LTC6802-1/LTC6802-2 datasheet
- [ ] ADBMS6822 datasheet
- [ ] ADBMS6830 datasheet
- [ ] ADBMS2950 datasheet
- [ ] TI BQ76920 datasheet
- [ ] TI BQ76930 datasheet
- [ ] TI BQ76940 datasheet
- [ ] TI BQ76952 datasheet and technical reference manual, if BQ76952 support is added
- [ ] STM32G474 reference manual and datasheet for exact peripheral/pin/flash behavior
- [ ] Elcon charger CAN protocol documentation or validated DBC
- [ ] ISO 15765-2 and ISO 14229 references if implementing ISO-TP/UDS for real diagnostics/OTA

---

## 6. Prioritized next research reads

Before writing the next large batch of code, read in this order:

1. `ManchesterStingerMotorsports/g474-bms` — exact target MCU/AFE architecture.
2. `bruinformula/mk11-bms-mcu` — STM32G474 + ADBMS6830 state/charging/CAN layout.
3. `FSLART/lart_bms` — contactor feedback, EEPROM, IVT-S, CAN DBC approach.
4. `LibreSolar/bms-firmware` — mature protection/configuration/balancing/multi-AFE patterns.
5. `vedderb/vesc_bms_fw` — balancing prioritization, charge control, sleep, Ah/Wh accounting.
6. `IvanLi-CN/bq769x0-async-rs` and `romixlab/bq769x0` — Rust BQ driver completeness targets.
7. `open-batt/openbms-firmware` — EKF/HPPC/model persistence and service protocol direction.
8. `tweedegolf/sequential-storage` and `embassy-rs/ekv` — choose NVM strategy.
9. `karlding/elcon-charger-dbc` and `collin80/bms` — charger CAN behavior.
10. `justinlhudson/embassy-stm32-starter` and task-watchdog references — firmware infrastructure.

---

## 7. Immediate next implementation order

Current position in the order (items 1–5 done):

1. ~~Finish baseline verification and documentation.~~
2. ~~Fix simulator OCV realism and expand fault scenarios.~~
3. ~~Complete fault action matrix and contactor feedback/sequencing.~~
4. ~~Choose and implement NVM architecture.~~
5. ~~Expand telemetry/charger model.~~ (DBC/Elcon profile remaining)
6. **→ Next: complete one AFE driver family first, preferably ADBMS68xx because it matches the STM32G474 target.**
7. Wire real STM32G474 hardware abstraction behind feature-gated board configuration.
8. Add watchdog/persistence/CAN command services.
9. Add diagnostics/HIL validation.
10. Final safety/license/hardware-validation review.
