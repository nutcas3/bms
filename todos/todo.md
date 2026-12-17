# BMS Remaining Work, Research References, and Execution Plan

Last updated: 2026-12-07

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
| `crates/bms-core` | Config/profiles, state machine, debounced faults, baseline contactor sequencer, Coulomb counting, OCV correction, simple SoP, passive balancing planner, telemetry frames | Fault action matrix incomplete; contactor feedback unused; no true persistence; SoH is mostly placeholder; balancing lacks duty/thermal scheduling; telemetry scheduling and charger handshake incomplete |
| `crates/bms-sim` | Virtual pack, simple cell model, simulated AFE/current/contactor traits, several scenarios | OCV inversion is too approximate; no realistic thermal dynamics; limited fault injection; missing many protection/recovery scenarios |
| `drivers/bms-afe-ltc6802` | Basic command constants, config bitmap, packed cell decode, blocking SPI adapter, one-transaction regression test | Command/address format not fully validated; no temperature/flag/open-wire decoding; no multi-board chain; no conversion timing/readback |
| `drivers/bms-afe-adbms68xx` | PEC15, command framing, config encoding, basic single-device cell-group read/write | No real daisy chain, isoSPI bridge behavior, wakeup/idle states, aux/temperatures, PWM discharge, ADBMS2950 differences, or device-variant model |
| `drivers/bms-afe-bq769x0` | Variant model, basic cell voltage decode, status read, balancing registers, I2C adapter | No pack voltage/current/temperature, protection config/status decode, FET control, CRC mode, calibration, or variant-correct initialization |
| `firmware/stm32g474` | Compileable/linkable Embassy skeleton with clock, FDCAN, GPIO, tasks, core-engine wiring | Measurements are placeholders; no real AFE/SPI/ADC/NTC/HVIL/isolation inputs; no watchdog, NVM, charger control, CAN commands, sleep, or board-specific pin map |

Recent hardening already applied but still needing final full verification:

- independent voltage recovery hysteresis
- recoverable precharge latch clearing while welded contactor remains permanent
- faulted engine zeroes CCL/DCL and opens contactors
- internal-resistance milli-ohm scaling corrected
- LTC6802/ADBMS SPI command+read operations now stay in one chip-select transaction
- focused regression tests were added for the above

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

- [ ] 1. Finish and verify the in-progress hardening pass.
  - Run `cargo fmt --all -- --check`.
  - Run `cargo test --workspace`.
  - Run host clippy with warnings denied.
  - Run embedded clippy/check/build for `thumbv7em-none-eabihf`.
  - Run every CLI profile/scenario smoke test.
  - Investigate whether workspace-level `--all-targets` is appropriate for the no_std firmware crate or whether firmware needs a separate documented clippy command.
  - Fix regressions before expanding scope.

- [ ] 2. Add repository documentation.
  - Architecture and crate dependency diagram.
  - Host build/test commands.
  - Simulator profile/scenario usage.
  - Embedded target installation, build, flashing, and probe-rs instructions.
  - Explicit STM32G474 pinout assumptions.
  - Safety limitations and unvalidated-hardware warnings.
  - License/reference policy.
  - Clearly marked firmware extension points.

### Phase 1 — complete core safety behavior

- [ ] 3. Complete the fault action matrix.
  - Implement distinct warning, derate, recoverable-trip, and permanent-latch behavior.
  - Add staged response: zero/derate current limits first, then open contactors after a configurable safe delay.
  - Model soft-disconnect behavior inspired by `ramdoor/JK_BMS_T2CAN`.
  - Use foxBMS-style validated-measurement separation.
  - Add tests for every fault kind and recovery path.

- [ ] 4. Improve contactor sequencing.
  - Consume `ContactorFeedback` rather than assuming GPIO state.
  - Detect welded contactors before close and after open.
  - Correct sequence: negative close → settle → precharge close → bus rise verification → main close → controlled precharge release.
  - Add configurable overlap, settle, feedback timeout, and backout timing.
  - Add contactor-driver pull-in/hold behavior.
  - References: FSLART, Rivanna3S, foxBMS, ev-charging-controller.

- [ ] 5. Improve estimation.
  - Correctly account for parallel capacity.
  - Add persistent rest/full-charge SoC anchors.
  - Track charge/discharge throughput and cycle count.
  - Replace placeholder capacity-fade SoH with measured capacity tracking.
  - Use estimated resistance for voltage-sag-aware CCL/DCL calculations.
  - Add temperature/SoC derate curves.
  - Define a future estimator trait suitable for EKF implementations.
  - References: open-batt, aqjole, hossein-electronics-engineer.

- [ ] 6. Improve balancing.
  - Add balancing refresh/duty scheduling.
  - Enforce per-segment simultaneous-channel limits.
  - Suppress balancing on open-wire, invalid, overtemperature, or faulted cells.
  - Add thermal modeling for balancing resistors/AFE temperature.
  - Add enter/exit hysteresis.
  - Test multi-segment high-voltage masks.
  - References: VESC, LibreSolar, FSLART, bms-thermal-guard.

### Phase 2 — make simulation realistic

- [ ] 7. Correct and enrich the virtual battery model.
  - Replace rough linear OCV inversion with chemistry-specific inverse OCV tables.
  - Add cell thermal dynamics and sensor lag.
  - Add current-sensor offset, noise, dropout, drift, and calibration error injection.
  - Add contactor feedback simulation.
  - Add open-wire and intermittent AFE communication scenarios.
  - References: BMS-TWIN, battery-research-twin, bmslogic, Virtual-HIL.

- [ ] 8. Expand CLI scenarios.
  - Overtemperature and undertemperature.
  - Charge/discharge overcurrent.
  - Missing or invalid measurements.
  - Open-wire detection.
  - HVIL and isolation faults.
  - Fault recovery and clear-fault behavior.
  - Long-run Coulomb-count stability.
  - Balancing thermal suppression.
  - Precharge backout and contactor feedback timeout.

### Phase 3 — persistence, telemetry, diagnostics

- [ ] 9. Implement persistent-state architecture.
  - Select NVM backend strategy: `sequential-storage`, `ekv`, `simple-kvdb`, or custom double-buffered records.
  - Persist SoC, calibration, cycle counters, lifetime statistics, and configuration generation.
  - Add fault freeze frames/black-box snapshots.
  - Add simulated NVM corruption, brownout, interrupted-write, and wear-leveling tests.
  - Document erase-time versus watchdog constraints.

- [ ] 10. Expand telemetry and charger control.
  - Deterministic fast/slow frame scheduling.
  - Configurable CAN IDs.
  - Cell voltage/temperature frames.
  - Detailed fault/status frames.
  - Charger voltage/current handshake model.
  - Elcon-compatible frame encoder/decoder behind a charger-profile abstraction.
  - CAN command decoding for enable/disable/charge/clear-faults.
  - DBC-style signal documentation and cantools validation.
  - References: bruinformula, karlding/elcon-charger-dbc, collin80, ENNOID.

- [ ] 11. Add diagnostics and service interfaces.
  - Diagnostic trouble-code model.
  - Freeze-frame capture.
  - Factory/end-of-line test hooks.
  - Host-side diagnostic CLI.
  - Path toward UDS/ISO-TP without overclaiming compliance.
  - Future OTA gatekeeper states and dual-bank update safety policy.
  - References: DieBieMS bootloader, stm32-uds-bootloader, UdsBootloader, soleCAN.

### Phase 4 — complete AFE driver families

- [ ] 12. Complete LTC6802 support.
  - Obtain and read the LTC6802-1/LTC6802-2 datasheets.
  - Validate legacy command/address encoding against `rickygu/openBMS` and `PowerStat/LTC6802`.
  - Multi-board addressed/daisy-chain support.
  - Cell, temperature, flag, and open-wire register decoding.
  - Config readback.
  - Conversion timing.
  - Error and transaction tests.

- [ ] 13. Complete ADBMS68xx support.
  - Obtain and read ADBMS6830, ADBMS2950, and ADBMS6822 datasheets.
  - Multi-device daisy-chain buffer layout.
  - isoSPI bridge abstraction and wakeup/idle handling.
  - Auxiliary/temperature registers.
  - PWM/discharge controls.
  - ADBMS6811/6820/6830/2950 differences explicitly modeled.
  - PEC mismatch and communication-loss tests.
  - References: Manchester g474-bms, bruinformula, FSLART, NU-Formula, green-lion, ADI docs.

- [ ] 14. Complete BQ769x0 support.
  - Obtain and read TI BQ76920/30/40 datasheets; consider BQ76952 TRM for future support.
  - Pack voltage, current, and temperature registers.
  - Protection status decoding.
  - FET charge/discharge control.
  - Variant-specific register maps for BQ76920/30/40.
  - CRC and CRC-less modes.
  - ADC calibration and Coulomb-counter semantics.
  - Mock-I2C transaction tests.
  - References: LibreSolar, IvanLi-CN/bq769x0-async-rs, romixlab/bq769x0.

### Phase 5 — real STM32G474 integration

- [ ] 15. Replace placeholder acquisition with real hardware wiring.
  - SPI/isoSPI interface to selected AFE chain.
  - Current-sensor ADC or Hall-effect input.
  - NTC temperature inputs.
  - Pack/link voltage measurements.
  - HVIL and isolation-monitor inputs.
  - Contactor auxiliary feedback.
  - Board-specific pin map separated from portable logic.
  - Confirm exact production board pinout before assigning final pins.

- [ ] 16. Add STM32 system services.
  - Independent watchdog service with per-task check-in.
  - Brownout/reset handling.
  - NVM persistence using selected flash backend.
  - Charger-control CAN output.
  - CAN command handling.
  - Sleep/wake behavior.
  - Separate fast acquisition, protection, contactor, telemetry, and low-rate housekeeping tasks.
  - References: Embassy task-watchdog projects, embassy-stm32 flash, embassy-stm32-starter.

- [ ] 17. Add embedded validation tooling.
  - CI-friendly embedded check/build commands.
  - Linker/memory-map validation.
  - defmt logging configuration.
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

Recommended order once implementation resumes:

1. Finish baseline verification and documentation.
2. Fix simulator OCV realism and expand fault scenarios, because core behavior depends on reliable tests.
3. Complete fault action matrix and contactor feedback/sequencing.
4. Choose and implement NVM architecture.
5. Expand telemetry/charger model.
6. Complete one AFE driver family first, preferably ADBMS68xx because it matches the STM32G474 target.
7. Wire real STM32G474 hardware abstraction behind feature-gated board configuration.
8. Add watchdog/persistence/CAN command services.
9. Add diagnostics/HIL validation.
10. Final safety/license/hardware-validation review.
