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

## 4. Detailed execution plan

Conventions used below:

- **File targets** name the exact crate/module to change.
- **API** blocks describe the intended public surface before implementation.
- **Tests** list concrete test names to add; every item requires green
  `cargo test --workspace` and `cargo clippy --workspace --all-targets -- -D warnings`.
- **Verify** commands must pass before committing; one descriptive commit per item.
- Items are ordered so each builds on the previous. Items marked **[hw]**
  cannot be fully validated without physical hardware and must land behind
  feature gates or documented assumptions instead of blocking progress.

Global verification gate (run for every item):

```
cargo fmt --all -- --check
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo check -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf
cargo build -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf --release
```

---

### Item 11a — Host-side diagnostic CLI [pure software, no hardware needed]

**Goal**: inspect freeze frames, DTC occurrence counters, and persistent state
from the host simulator CLI.

**File targets**: `src/main.rs` (root CLI), `crates/bms-sim/src/scenarios.rs`,
`crates/bms-core/src/diagnostics.rs`.

**Detailed steps**:

1. Add `bms diag` subcommand parsing in `src/main.rs`:
   - `bms diag run --scenario <name> --profile <name>` runs a scenario and then
     prints the diagnostic log instead of CSV rows.
   - `bms diag decode --faults <hex>` decodes a fault bitset into named DTCs
     with severity and description strings.
2. Add `pub fn describe(kind: FaultKind) -> &'static str` in diagnostics.rs
   returning one-line human descriptions per fault ("cell overvoltage: at
   least one cell exceeded the configured OV threshold").
3. Add `encode_dtc_frame(code: u16, occurrence: u16, status: u8) -> [u8; 8]`
   CAN encoder for broadcasting the newest DTC.
4. Print freeze frames oldest-first with all fields formatted in engineering
   units (V, A, %, deci-C).

**Tests**: `diag_decode_lists_all_named_faults`, golden-output test of the
freeze-frame formatting for a canned frame, CLI smoke test invoking
`bms diag run --scenario cell-ov`.

**Acceptance**: after `--scenario welded`, CLI prints a freeze frame with
DTC 0x0F, correct timestamps, and nonzero pack voltage.

---

### Item 11b — DTC broadcast integration [small]

1. Extend `FrameScheduler` output with a `dtc: bool` flag raised once per slow
   period when `DiagnosticLog` is non-empty.
2. Engine output carries the newest unresolved DTC code.
3. Test: `engine_broadcasts_newest_dtc_after_latch`.

---

### Item 12 — LTC6802 completion [datasheet-blocked parts marked]

**File targets**: `drivers/bms-afe-ltc6802/src/lib.rs`.

1. **Multi-board addressing** [software-completable now]:
   - `Ltc6802Chain<SPI>` struct holding up to 8 board addresses.
   - Broadcast commands use address 0x00 per the legacy protocol; addressed
     readback per board.
   - `read_chain_voltages()` iterating boards into a combined frame.
   - Test with mock SPI verifying per-board command bytes.
2. **Open-wire conversion flow**:
   - `start_open_wire_conversion()` using STOWAD, document that reading back
   - after `CELL_CONVERSION_TIME_US` cells stuck at 0 or full scale indicate
     open wires; implement `detect_open_wires(voltages) -> u16` bitmask with
     documented thresholds.
   - Tests: synthetic stuck-low and stuck-high patterns.
3. **Config readback verification**:
   - `write_config_verified()` writes then reads back and compares, returning
     a new `ConfigMismatch` error variant.
   - Test with mock echoing wrong data.
4. **[datasheet] Validate**: exact RDFLG bit order, RDTMP channel count,
   command timing, CDC bits in CFGR — update constants and remove the
   pending-verification notes.

---

### Item 13 — ADBMS68xx completion

**File targets**: `drivers/bms-afe-adbms68xx/src/lib.rs`, possibly split into
`src/pec.rs`, `src/commands.rs`, `src/device.rs` once it exceeds ~600 lines.

1. **Chain-correct read ordering**:
   - Real isoSPI daisy chains return the *furthest* device first on read.
   - Add `pub enum ChainOrder { NearestFirst, FurthestFirst }` config knob
     defaulting to the datasheet-correct order after verification, with the
     inversion applied in `read_chain_cell_voltages`.
   - Test asserting reordering behavior for a 3-device chain.
2. **Wakeup/idle handling**:
   - `wakeup_chain()` writing a dummy byte pair per device to generate the
     isoSPI wake pulse; document host must delay `WAKEUP_READY_US` after.
   - `is_likely_asleep` heuristic is NOT implementable in a pure codec —
     document that the board integration layer owns wake scheduling.
3. **Auxiliary/temperature integration**:
   - `read_aux_voltages()` for RDAUXA/RDAUXB mapping GPIO channels into the
     measurement frame's temperature slots via board-provided NTC conversion
     callback trait `NtcConverter { fn convert(mv: MilliVolts) -> DeciCelsius }`.
   - Provide `pub struct SteinhartHartNtc { a: u32, b: u32, c: u32 }` fixed-point
     approximation or simple lookup-table implementation in the driver crate.
   - Tests: lookup-table endpoints and interpolation midpoint.
4. **PWM discharge integration**:
   - `write_pwm(duty: &[u8; 12])` writing both halves for TwelveChannel.
   - Balancing-mask-to-duty conversion helper `mask_to_pwm(mask, active_duty)`.
   - Tests: full/off/mixed patterns.
5. **[datasheet] Validate**: exact command set of ADBMS6830 vs LTC6811
   (ADBMS6830 has different filtering/redundancy registers), ADBMS2950
   pack-monitor command set as a separate future model, PEC seeding.

---

### Item 14 — BQ769x0 completion

**File targets**: `drivers/bms-afe-bq769x0/src/lib.rs`.

1. **ADC calibration**:
   - `read_adc_gain_offset()` reading ADCGAIN1/ADCGAIN2/ADCOFFSET and computing
     per-device gain/offset correction factors.
   - `decode_cell_adc_calibrated(hi, lo, gain_x1000, offset_mv)`.
   - Tests: unity calibration equals legacy decode; non-unity shifts correctly.
2. **CRC-enabled transactions**:
   - `Bq769x0Crc` wrapper or `crc_enabled: bool` flag; read path appends CRC
     verification per the datasheet transaction format; write path appends
     computed CRC byte.
   - Mock-I2C test feeding correct and corrupted CRCs.
3. **Protection configuration**:
   - `ProtectionConfig` struct (OV/UV threshold and delay enums matching
     datasheet encodings, OCD/SCD threshold+delay) with
     `encode_protect_registers()` writing PROTECT1/2/3 and OV/UV TRIP regs.
   - All bitfield encodings unit-tested against datasheet tables **[datasheet
     required for the exact field layout]**.
4. **Coulomb-counter integration**:
   - `integrate_cc(count, sense_resistor_uohm) -> i32 microamp-hours` helper
     with documented 250 ms conversion period.
   - Test: known count + known resistor yields expected uAh.
5. **Variant initialization**:
   - `init_variant()` sequencing: verify CELLBAL register count by variant,
     power-on default checks, document per-variant differences.

---

### Item 15 — Real STM32G474 acquisition wiring **[hw-dependent]**

**File targets**: `firmware/stm32g474/src/` split into `main.rs`,
`board.rs`, `acquire.rs`, `can_service.rs`, `nvm_service.rs`.

1. **Board module separation** [can do now]:
   - `board.rs` with a `BoardPins` struct constructed in one place; all
     peripheral assignments live there; portable logic imports only the
     struct. Document every pin in a table inside the file:
     proposed defaults (SPI1 PA5/PA6/PA7 + PA4 CS for AFE, ADC1_IN1 current,
     ADC1_IN2/3 pack/link dividers, PB0/PB1 contactor feedback inputs,
     FDCAN1 PA11/PA12 as currently wired).
   - **Blocking question for the user: confirm actual board pinout.**
2. **SPI AFE integration** [compilable now, validation needs hw]:
   - Instantiate `embassy_stm32::spi::Spi` blocking mode for the blocking
     driver traits, or write an async wrapper implementing
     `CellMonitorBlocking` on a `&mut` guarded SPI (critical-section mutex).
   - Replace `placeholder_frame()` in `acquire.rs` with real reads behind
     `feature = "simulated-hardware"` fallback so host-side compile checks
     remain meaningful.
3. **ADC channels**:
   - Current sensor: ratiometric Hall input 0.5-4.5 V → ±current mapping,
     configured in board.rs as `(mv_zero, mv_per_amp)`.
   - Pack/link voltages through documented divider ratios.
   - Calibration constants in NVM-stored config generation.
4. **Digital inputs**: HVIL loop input, isolation-monitor status input,
   contactor auxiliary feedback inputs wired into `ContactorFeedback`.
5. **Tests/verification**: `cargo check` both with and without the simulated
   fallback; document logic-analyzer validation steps for hardware.

---

### Item 16 — STM32 system services

1. **Independent watchdog** [compilable now]:
   - `watchdog.rs` using `embassy_stm32::wdg::IndependentWatchdog`.
   - Each task (acquisition, protection, contactor, can, housekeeping) sets
     its bit in a shared `AtomicU32`; a dedicated watchdog task feeds the
     IWDG only when all bits arrived within the window, then clears them.
   - Document timeout budget: slowest task period + margin.
   - Reference: `piersfinlayson/task-watchdog` pattern, reimplemented.
2. **NVM flash backend** [compilable now]:
   - `nvm_service.rs` implementing `NonVolatileStore` over
     `embassy_stm32::flash::Flash` using the last two flash pages as the
     double-buffer slots with `bms_core::persist` record encoding.
   - Wear note: 10k erase cycles typical — with the dirty-rate of the engine
     (1% SoC drift) worst-case write frequency must be computed and documented;
     add a minimum-write-interval throttle (e.g. persist at most every 60 s
     plus immediately on latch).
   - Brownout behavior: erase-then-write ordering and recovery documented.
3. **CAN command handling** [small]:
   - `can_rx_task` decodes via `bms_core::telemetry::decode_command_frame`
     and forwards `BmsCommand` into the engine channel.
4. **CAN telemetry transmission** [small]:
   - `can_tx_task` consumes `EngineOutput.frame_schedule` each engine tick:
     fast frame on fast, slow frame on slow, rotating cell frame, charger
     frame when charging.
   - Configurable CAN ID map in `PackConfig.telemetry` (add fields
     `fast_id`, `slow_id`, `cell_base_id`, `dtc_id`, all defaults derived
     from `base_can_id`).
5. **Contactor pull-in/hold** [compilable now]:
   - `contactor_task` drives pull-in at 100% for a configured ms then drops
     to PWM hold (TIM channel, e.g. 20 kHz, ~40-60% duty) using embassy PWM;
     duty configurable per contactor in board.rs.
6. **Sleep/wake** [partially hw]:
   - `RequestSleep` state already exists in core; firmware side: stop CAN,
     put AFE chain to sleep (documented command), enter STOP2 with RTC
     wake on charger-detect or CAN activity; implement the entry/exit
     scaffolding with the wake-source specific parts marked **[hw]**.

---

### Item 17 — Embedded validation tooling

1. **CI script** `scripts/verify.sh` running the full gate from section 4
   header, including both embedded check and build.
2. **Memory-map validation**: `cargo size` output parsing step asserting
   flash < 512 K and RAM < 128 K budgets; script fails if exceeded.
3. **defmt logging**: add defmt traces at fault latch, state transitions,
   freeze-frame capture; document RTT reading with probe-rs.
4. **probe-rs docs**: exact commands for flashing/attaching in README.
5. **HIL harness design doc** in plan-tracking (not git docs): serial-CAN
   bridge or second STM32 as CAN peer, replaying scenario frames;
   Virtual-HIL reference for architecture.
6. **Board validation checklist**: markdown table (pinout confirmed, AFE
   chain enumerated, contactor feedback verified, HVIL loop test, isolation
   monitor test, precharge timing measurement, thermal test) — modeled on
   Keelan-Reilly's matrix; store in `todos/` since it is a working document.

---

### Item 5b — Measured-capacity SoH [pure software, do before firmware]

**File targets**: `crates/bms-core/src/estimate.rs`.

1. Capacity measurement via rest-to-rest coulomb counting:
   - Track `(soc_anchor, throughput_since_anchor)`.
   - When a qualified rest period occurs (current below
     `rest_current_threshold` for `rest_time_ms`) and the OCV-corrected SoC
     differs from the anchor by > 20 percentage points, compute
     `measured_capacity = throughput / |delta_soc|`.
   - Low-pass the estimate: `capacity = 0.9*old + 0.1*new` in fixed point.
   - `StateOfHealth.capacity_percent = measured / nominal * 100`.
2. Persist measured capacity in `PersistentState` (extend record layout —
   bump the reserved bytes at 12..16; decode stays backward compatible by
   treating zero as unknown).
3. Tests: simulated full discharge/rest cycle converges capacity estimate;
   backward-compatible decode of old-format records.

---

### Item 10b — Charger profile abstraction + DBC documentation

1. `crates/bms-core/src/charger.rs`:
   - `pub trait ChargerProfile { fn encode_command(cmd) -> (u32, [u8;8]); fn decode_status(frame) -> ChargerStatus }`.
   - `ElconUhfProfile` implementing the documented Elcon IDs
     (0x1806E5F4 command / 0x18FF50E5 status per public references) behind
     the profile, flag byte semantics verified against karlding DBC.
   - `ChargerStatus` struct: output voltage/current, hardware-failure,
     overheating, input-voltage, no-battery flags.
2. Charger handshake state machine in engine: wait-for-charger-ready,
     taper detection near end of charge, fault reaction on charger flags.
3. `dbc` documentation: write a text DBC-style signal table in plan notes
     or a `telemetry.dbc` file (not git-tracked unless desired) and validate
     with cantools locally if available.
4. Tests: Elcon frame encode/decode roundtrip, taper detection, charger
   fault propagation into derate.

---

### Item 18 — Final safety review and closeout

Execute only after items above are done or explicitly deferred:

1. Walk every `FaultKind` through the code path: detection → debounce →
   severity action → contactor response → recovery; document the traced
   line numbers in the review notes.
2. Grep-audit every `unwrap`/`panic`/`expect` in `crates/` (excluding tests)
   and justify or remove each.
3. Review `unsafe` count (target zero in core/drivers).
4. License review table: every external reference actually consulted during
   implementation with license status and what was used (facts only vs code).
5. Hardware-validation honesty pass over README: every feature not yet
   validated on hardware explicitly marked.
6. Final full gate run + scenario sweep over all profiles × all scenarios.
7. Update plan.md checkboxes; archive session notes.

---

## 5. Required document/datasheet acquisition checklist

These are authoritative inputs that web search alone cannot replace. Several
implementation items above are marked **[datasheet]** and must not be claimed
as hardware-validated until the document is read:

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
8. `tweedegolf/sequential-storage` and `embassy-rs/ekv` — NVM backend comparison.
9. `karlding/elcon-charger-dbc` and `collin80/bms` — charger CAN behavior.
10. `justinlhudson/embassy-stm32-starter` and task-watchdog references — firmware infrastructure.

---

## 7. Recommended execution order with current position

| # | Item | Effort | Hardware needed | Status |
|---|---|---|---|---|
| 1 | Baseline verification + docs | done | no | done |
| 2 | Sim realism + scenarios | done | no | done |
| 3 | Fault matrix + contactors | done | no | done |
| 4 | NVM architecture | done | no | done |
| 5 | Telemetry/charger model | done | no | done (10b remaining) |
| 6 | ~~Item 5b measured-capacity SoH~~ | small | no | done |
| 7 | ~~Item 11a host diagnostic CLI~~ | small | no | done |
| 8 | ~~Item 10b charger profile~~ (DBC validation remains, needs Elcon docs) | medium | no | mostly done |
| 9 | **Item 14 BQ769x0 calibration/CRC/protections** | medium | datasheet | **next** |
| 10 | Item 13 ADBMS68xx chain-order/aux/PWM integration | medium | datasheet | pending |
| 11 | Item 12 LTC6802 chain/open-wire/readback | medium | datasheet | pending |
| 12 | Item 16 watchdog + NVM flash + CAN services | medium | compilable without hw | mostly done (contactor PWM + sleep remain) |
| 13 | Item 15 board.rs separation + acquisition wiring | large | pinout confirmation | pending |
| 14 | Item 17 CI script, memory validation, defmt, probe-rs docs | small | no | pending |
| 15 | Item 18 final safety review | medium | no | last |

## Datasheet validation log (2026-12-07)

Driver facts validated against public sources (ADI official adBms6830 driver
as vendored in open firmware projects, PowerStat/LTC6802 Arduino library,
IvanLi-CN/bq769x0-async-rs). Corrections landed in commits on
product-development:

- ADBMS6830: 16 channels (groups A-E x3, F x1); signed cell scaling
  (raw+10000)x150uV; CRC-10 data integrity with embedded command counter
  (PEC15 still for commands); UV/OV thresholds in CFGB as 12-bit 2.4 mV
  units above 1.5 V with the 16 discharge bits; corrected command values
  (RDAUXA/B, WRPWM1/2, PLADC, WRCFGB/RDCFGB, MUTE/UNMUTE, SNAP, SRST).
- BQ769x0: calibrated cell gain (365 uV/LSB + ADCGAIN trim) with signed
  ADCOFFSET; BAT pack voltage is full 16-bit at 1.532 mV/LSB nominal.
- LTC6802: command set, nibble-packed 12-bit cell/temp layout, and 1.5 mV
  scaling confirmed correct; CFG0 bit layout documented; conversion
  not-ready 0xFF behavior documented.

Validation completed 2026-12-25 against the local datasheet PDFs in docs/:

- LTC6802 RDFLG layout corrected: interleaved CxOV/CxUV bit pairs per
  datasheet Table 12. PEC (CRC-8/0x07) verification support and VUV/VOV
  24 mV-per-count encoding implemented.
- ADBMS6830 conversion timing validated: C-ADC single shot ~1.1 ms plus
  4.4 ms max tREFUP, redundant comparison 8 ms; wake timing corrected to
  tWAKE 500 us worst case with per-device CSB wakeup pulses and the 4.3 ms
  idle-timeout constraint.
- BQ769x0 OV/UV_TRIP middle-8-bit encoding implemented with calibrated
  scaling; write_trip_thresholds programs the hardware comparators as
  redundancy to software protection.

Validation completed 2026-12-25 (second pass) against docs/adbms2950b.pdf
and docs/adbms6821-adbms6822.pdf:

- New bms-afe-adbms2950 pack-monitor driver: redundant 24-bit shunt
  current channels (1 uV/LSB, I2 inverted), redundant 16-bit battery
  voltage channels (100 uV VB1, -85 uV VB2), accumulator averaging, ADI1
  conversion commands bit-compatible with ADBMS6830 ADCV for mixed-chain
  broadcast, same PEC15/PEC10 integrity reused from the shared codec.
- isoSPI wakeup sequence validated: CS low-high pulse per chained device,
  500 us dwell bounded by tIDLE 4.3 ms, documented as shared constants.

Still open:

- ADBMS2950 extended surface: V1-V10 voltage inputs, overcurrent comparators,
  GPIO/NTC channels, CFGA/CFGB field-level encoding (currently raw register
  access; board integration defines configuration).
- LTC6803 family (docs/680313fa.pdf, docs/680324fa.pdf) is a different
  monitor generation with no driver crate; add only if hardware requires.
- TI BQ769x0 datasheet itself was not among the local PDFs; the encoding
  implemented here is validated against the datasheet-derived reference
  implementation rather than the TI document directly.

