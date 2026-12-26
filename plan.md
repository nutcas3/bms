# BMS Execution Plan — granular working document

Last updated: 2026-12-26 (full rewrite, status synchronized with code)

**Tracking note**: this file and `todos/` are tracked in the local git branch
`product-development` but must NOT be pushed (per user instruction). All
commits stay local-only.

This file combines the implementation plan with the external references found
during research. It is organized around the local directories:

- `crates/bms-hal` — portable fixed-point types and hardware traits
- `crates/bms-core` — state machine, protection, contactor sequencing, estimation, balancing, telemetry, diagnostics, charger profiles, persistence
- `crates/bms-sim` — host battery/AFE/contactor/NVM simulator and CLI scenarios
- `drivers/bms-afe-ltc6802` — legacy Linear/ADI LTC6802-1/-2 monitor driver
- `drivers/bms-afe-adbms68xx` — ADI ADBMS68xx/ADBMS6830 monitor driver + shared isoSPI codec
- `drivers/bms-afe-adbms2950` — ADI ADBMS2950B pack monitor driver
- `drivers/bms-afe-bq769x0` — TI BQ76920/30/40 monitor driver
- `firmware/stm32g474` — Embassy no_std STM32G474 integration target

Status legend:

- `[ ]` not started
- `[~]` partially implemented
- `[x]` complete for the current first iteration

Global verification gate (run for every change, or use `scripts/verify.sh`
which additionally sweeps all 17 scenarios × all profiles and validates the
flash/RAM memory budgets):

```
cargo fmt --all -- --check
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo check -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf
cargo build -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf --release
```

Current gate status: **green** — 85+ tests, clippy clean, zero warnings on
target, 72/72 profile×scenario sweep clean.

---

## 1. Current implementation snapshot (verified against code 2026-12-26)

### crates/bms-core (3,132 lines, 43 unit tests)

| Module | Lines | What exists |
|---|---|---|
| `engine.rs` | 425 | `BmsEngine` tick loop, state transitions incl. DeepSleep/RequestSleep, staged fault opening, freeze-frame capture on severe active faults, persistence export/import + dirty tracking, CAN command intake |
| `fault.rs` | 337 | `FaultKind` (all classes), `FaultSet` bitset, `FaultSeverity` matrix, debounced `FaultManager` |
| `estimate.rs` | 395 | Coulomb counting with parallel capacity, inverse-OCV anchoring, measured-capacity SoH via rest-to-rest with 0.9/0.1 low-pass, throughput/cycle statistics, resistance-aware SoP, cold-charge inhibit + cold-discharge taper + low/high-SoC progressive tapers in `power_limits()` |
| `contactor.rs` | 193 | `PrechargeSequencer` with feedback evaluation, post-open welded detection, main/precharge overlap timing, backout handling |
| `balance.rs` | 158 | `BalancingController` with enter/exit hysteresis and refresh scheduling |
| `telemetry.rs` | 179 | fast/slow/cell frame encoders, `FrameScheduler` deterministic rotation, charger command frame, `decode_command_frame` |
| `diagnostics.rs` | 139 | stable DTC codes 0x01–0x10, `FreezeFrame`, circular `DiagnosticLog` with occurrence counters, `describe()` |
| `persist.rs` | 95 | CRC-32 records, double-buffer slot selection, backward-compatible decode (zero = unknown) |
| `charger.rs` | 115 | `ChargerProfile` trait, `ElconUhfProfile` encode/decode (0x1806E5F4/0x18FF50E5), flag semantics, taper detection |
| `config.rs`/`profiles.rs`/`stats.rs`/`state.rs` | 345 | pack config, chemistry profiles, statistics accumulation, state enum |

### crates/bms-sim (1,600+ lines, 19 tests)

Virtual pack with exact inverse OCV, lumped thermal dynamics, sensor
noise/offset injection, open-wire/invalid/HVIL/isolation injection,
SimulatedNvm double-buffer store. **17 scenarios**: discharge, charge,
precharge-timeout, welded, comms-loss, cell-ov, cell-uv, overtemp,
overcurrent, invalid, open-wire, hvil, isolation, recovery, undertemp,
charge-overcurrent, precharge-backout.

### drivers (4 crates, 46 unit tests total)

| Driver | Tests | Validation status |
|---|---|---|
| `bms-afe-ltc6802` | 8 | **datasheet-validated** (LTC6802-1/-2 PDFs): interleaved UV/OV flag pairs, CRC-8 PEC, CFG0 bits, VUV/VOV 24 mV/count, nibble packing, commands |
| `bms-afe-adbms68xx` | 19 | **datasheet-validated** (adbms6830b.pdf + ADI official source): 16 channels, signed (raw+10000)×150 µV scaling, PEC15 commands / PEC10+counter data, CFGB UV/OV+DCC, corrected command set, timing (wake 500 µs, tREFUP 4.4 ms, tIDLE 4.3 ms) |
| `bms-afe-adbms2950` | 8 | **datasheet-validated** (adbms2950b.pdf): signed 24-bit I1/I2 at 1 µV (I2 inverted), VB1 100 µV / VB2 −85 µV, accumulator averaging, ADI1 bit-compatible with ADCV, RDVB byte layout verified with layout extraction |
| `bms-afe-bq769x0` | 11 | **reference-validated** (no TI PDF locally): calibrated gain 365 µV+trim with signed ADCOFFSET, BAT full 16-bit 1.532 mV/LSB, OV/UV_TRIP middle-8 encoding, `write_trip_thresholds()`, FET control, protection status decode, CRC-8 helper |

### firmware/stm32g474

Embassy skeleton compiling clean on `thumbv7em-none-eabihf` with zero
warnings: `board.rs` pin-table separation with documented defaults,
multi-task watchdog (5 task bits, IWDG fed only when all check in),
CAN command decoding into engine channel, schedule-driven fast/slow/cell/
charger telemetry TX, contactor coil pull-in/hold PWM state machine
(`Coil`), flash NVM module (`FlashNvm` over last two flash pages,
record-encoded), defmt + defmt-rtt wired. Persistence task exists but is
a stub loop awaiting board wiring.

### Tooling

- `scripts/verify.sh`: full gate incl. memory budgets (flash < 512 KiB, RAM < 128 KiB via cargo-size) and 72-combination scenario sweep
- Host CLI `bms diag` (freeze frames in engineering units) and `bms faults 0x..` (bitset decode)
- probe-rs flashing/attaching documented in README

---

## 2. Licensing policy

Use external projects as **behavioral and architectural references**; write
original Rust implementations unless the license is explicitly compatible
and attribution is intentional. Facts, command values, and register meanings
are not copyrightable expression. GPL projects (VESC) and noncommercial
projects (rickygu/openBMS) must not be copied.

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
| [bruinformula/mk11-bms-mcu](https://github.com/bruinformula/mk11-bms-mcu) | STM32G474 + ADBMS6830 firmware, Elcon charger control, J1772, CAN telemetry, JSON debug output; **vendors ADI official adBms6830 driver** | firmware, telemetry, charger control, driver validation |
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
| `docs/LTC6802-1.pdf`, `docs/LTC6802-2.pdf` | **ACQUIRED** — authoritative command timing, scaling, flag behavior | validated 2026-12-25 |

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
| `docs/adbms6830b.pdf`, `docs/adbms2950b.pdf`, `docs/adbms6821-adbms6822.pdf` | **ACQUIRED** — authoritative command sets, timing, PEC, sleep/wake, register semantics | validated 2026-12-25 |

### 3.7 TI BQ769x0 / BQ76952 references

| Reference | Use it for | Relevant local work |
|---|---|---|
| [LibreSolar/bms-firmware](https://github.com/LibreSolar/bms-firmware) | Production-style multi-device support for BQ76920/30/40 and BQ76952 | behavioral reference for BQ driver and core integration |
| [IvanLi-CN/bq769x0-async-rs](https://github.com/IvanLi-CN/bq769x0-async-rs) | Rust embedded-hal BQ76920/30/40 driver with sync/async, CRC, telemetry, protections, balancing, FETs | primary Rust reference for completing `bms-afe-bq769x0` |
| [romixlab/bq769x0](https://github.com/romixlab/bq769x0) | Rust HAL with threshold configuration, Coulomb counter, protection setup, balancing constraints | secondary Rust reference |
| [JaskRendix/bq76952](https://github.com/JaskRendix/bq76952) | Async no_std Rust BQ76952 driver with typed data memory, telemetry, protection, FET control, balancing | future BQ76952 crate or feature expansion |
| [BotoX/xiaomi-m365-compatible-bms bq769x0.cpp](https://github.com/BotoX/xiaomi-m365-compatible-bms/blob/master/src/bq769x0.cpp) | Older mature balancing and register implementation derived from LibreSolar/mbed work | behavioral cross-check |
| TI BQ76920/30/40 datasheets | **NOT acquired** — encodings validated against datasheet-derived reference implementations instead | accept residual risk or obtain PDFs |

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

## 4. Detailed execution items

Items are ordered by dependency. Items marked **[hw]** cannot be fully
validated without physical hardware — land them behind documented
assumptions or feature gates instead of blocking. Items marked **[user]**
require a decision or artifact from the user.

---

### Item 11 — Diagnostics completion

#### 11a — Host-side diagnostic CLI `[x] done`

Completed: `bms diag` prints freeze frames oldest-first in engineering units,
`bms faults 0x..` decodes bitsets into named DTCs with severity and
descriptions. `describe(kind)` in `diagnostics.rs`. Golden-output formatting
test + CLI smoke test present.

#### 11b — DTC broadcast integration `[ ] not started` — small, pure software

**Goal**: newest unresolved DTC is broadcast on CAN so a vehicle-level
diagnostic master can see faults without polling.

**File targets**: `crates/bms-core/src/telemetry.rs`,
`crates/bms-core/src/engine.rs`, `crates/bms-core/src/diagnostics.rs`.

**Steps**:

1. Add `pub fn encode_dtc_frame(code: u16, occurrence: u16, status: u8) -> [u8; 8]`
   in telemetry.rs. Layout: bytes 0-1 DTC code LE, bytes 2-3 occurrence
   count LE, byte 4 status bitmask (bit0=active, bit1=latched,
   bit2=healed), bytes 5-7 reserved zero.
2. Extend `FrameSchedule` with `pub dtc: bool`; `FrameScheduler::update()`
   raises it once per slow period when the log is non-empty. Add
   `dtc_pending: bool` input or a `set_dtc_pending()` setter on the scheduler
   so the engine controls it.
3. In `BmsEngine::tick`, when `schedule.dtc` is set and the diagnostic log
   has entries, emit the newest entry's `(code, occurrence, status)` in
   `EngineOutput` — add `pub newest_dtc: Option<(u16, u16, u8)>`.
4. Firmware `can_tx_task` (cfg-gated embedded section): transmit
   `encode_dtc_frame` on `dtc_id` (add to `TelemetryConfig`: `dtc_id: u32`
   defaulting to `base_can_id + 0x40`).
5. Sim CLI: when `--verbose`, print emitted DTC frames.

**Tests**:
- `encode_dtc_frame_layout` — byte-exact encoding test
- `scheduler_raises_dtc_once_per_slow_period` — timing behavior
- `engine_broadcasts_newest_dtc_after_latch` — welded scenario emits 0x0F
- `engine_omits_dtc_when_log_empty`

**Acceptance**: `--scenario welded --verbose` shows a DTC frame with code
0x000F within the first slow period after latch.

**Effort**: ~half a session. No hardware needed.

---

### Item 12 — LTC6802 driver completion `[~]` — validation done, features remain

Datasheet validation is complete (docs/LTC6802-1.pdf, LTC6802-2.pdf):
command set, packing, scaling, interleaved flag bits, CFG0, PEC, VUV/VOV
encoding all confirmed correct. Remaining work is pure software against the
validated constants.

#### 12a — Multi-board chain addressing `[ ]`

**File targets**: `drivers/bms-afe-ltc6802/src/lib.rs`.

1. `pub struct Ltc6802Chain<SPI> { inner: Ltc6802<SPI>, addresses: [u8; 8], count: usize }`.
2. Broadcast write commands use address nibble 0x0 per the datasheet
   (all boards write simultaneously); addressed commands encode the board
   address in the command byte's address nibble.
3. `pub fn read_chain_voltages(&mut self) -> Result<ChainVoltages, Error>`
   iterating boards into a combined `[i32; 12*8]`-style structure or a
   callback `for_each_board(impl FnMut(usize, &[u16; 12]))` to stay
   allocation-free.
4. Document: LTC6802-1 is addressable-standalone, LTC6802-2 is
   daisy-chainable — the chain API must model which variant, since -2 uses
   a shifted-through protocol rather than parallel addressing. Add
   `pub enum Ltc6802Variant { Dash1, Dash2 }` mirroring the driver crate's
   existing command selection. **Check docs/LTC6802-2.pdf for the exact
   daisy-shift read framing before implementing the -2 path.**

**Tests**: `chain_broadcast_write_uses_address_zero`,
`chain_addressed_read_encodes_board_nibble` (mock SPI asserting command
bytes), `chain_voltages_iterates_all_boards`.

#### 12b — Open-wire detection flow `[ ]`

1. `pub fn start_open_wire_conversion()` — STOWAD command exists as a
   constant; add the transaction helper.
2. `pub fn detect_open_wires(cells: &[u16; 12]) -> u16` returning a bitmask.
   Document the detection rule: after open-wire conversion (pull-ups
   active), a cell reading pinned at full-scale or near-zero while its
   neighbor reads normal indicates a broken sense wire. Thresholds:
   flag if `cell[i] >= 0xFFE` or `cell[i] <= 2` raw counts **and** the
   adjacent cell deviates from its open-wire-expectation by > 500 counts.
   **Validate thresholds against the datasheet open-wire section before
   finalizing** — extraction of that section is a required step.
3. Core integration: `open_wire` bitmask already exists in the hal
   measurement frame; wire `detect_open_wires` results into it in the
   acquisition layer (firmware, item 15) — driver-side just provides the
   primitive.

**Tests**: `open_wire_flags_stuck_high_cell`,
`open_wire_flags_stuck_low_cell`, `open_wire_ignores_normal_spread`.

#### 12c — Config readback verification `[ ]`

1. `pub enum Ltc6802Error { Spi, Pec, ConfigMismatch }` — extend existing.
2. `pub fn write_config_verified(&mut self, cfg: &Config) -> Result<(), Error>`
   — write, then RDCFG readback, compare all 6 config bytes + PEC.
3. Document the datasheet behavior: readback must occur within the same
   wakeup window (tIDLE ~ ms) or the device may have re-entered standby.

**Tests**: `write_config_verified_detects_echo_mismatch` (mock SPI returns
corrupted byte 3), `write_config_verified_accepts_exact_echo`.

**Effort**: one session total for 12a+12b+12c. No hardware needed.

---

### Item 13 — ADBMS68xx driver completion `[~]` — protocol validated, integration helpers remain

#### 13a — Chain read ordering `[ ]`

**File targets**: `drivers/bms-afe-adbms68xx/src/lib.rs` (consider splitting
into `src/pec.rs`, `src/commands.rs`, `src/device.rs` when it exceeds ~600
lines — check current size first).

1. Real isoSPI daisy chains return the **furthest** device first on read.
   Verify against adbms6830b.pdf "Daisy-Chain Communication" section —
   extract the exact paragraph before implementing.
2. `pub enum ChainOrder { NearestFirst, FurthestFirst }` as a config knob
   on the chain struct; default `FurthestFirst` if datasheet confirms.
3. Apply inversion in `read_chain_cell_voltages` so callers always receive
   logical board order (board 0 = nearest the host).

**Tests**: `chain_read_reorders_furthest_first` (3-device mock),
`chain_read_nearest_first_passthrough`.

#### 13b — Wakeup helper `[ ]`

1. `pub fn wakeup_chain<SPI>(spi: &mut SPI, devices: usize) -> Result<(), Error>`
   — one CS low-high pulse per chained device using the validated shared
   constants (`adbms68xx::WAKE_PULSE_US`, `WAKE_DWELL_US` = 500 µs,
   `TIDLE_MS` = 4.3 ms). Driver generates pulses; host owns the post-wake
   delay since the codec is blocking-only.
2. Document: board integration owns wake scheduling; if any transaction
   fails with all-zero/all-0xFF data the chain has likely gone idle-asleep.

**Tests**: mock-SPI pulse-count assertion (pulses == device count).

#### 13c — Auxiliary/NTC integration `[ ]`

1. `read_aux_group` exists — verify which GPIO channels land in which
   groups for the ADBMS6830 (GPIO1-5 in groups A/B of the aux register
   set; extract the exact table from the datasheet).
2. `pub trait NtcConverter { fn convert(&self, adc_mv: u32) -> i32 }` —
   returns decidegrees C.
3. `pub struct LookupNtc<const N: usize> { table: [(u32, i32); N] }` —
   voltage-to-temp lookup with linear interpolation; supply constructor
   validation (monotonically ordered).
4. `pub fn read_temperatures(&mut self, conv: &impl NtcConverter) ->
   Result<[i32; NTEMP], Error>` mapping GPIO channels → frame temperature
   slots.

**Tests**: `lookup_ntc_endpoints_exact`, `lookup_ntc_midpoint_interpolates`,
`lookup_ntc_rejects_unsorted_table` (compile-time or constructor panic).

#### 13d — PWM discharge integration `[ ]`

1. `write_pwm` exists for the PWM halves — verify against validated WRPWM1/
   WRPWM2 commands, add `pub fn mask_to_pwm(mask: u16, active_duty: u8) ->
   [u8; 16]` converting the core balancing bitmask into per-cell PWM nibble
   duty values (0 = off, 0xF = 100%, per datasheet 4-bit duty encoding —
   extract exact encoding from the datasheet PWM section first).
2. Test: `mask_to_pwm_full_mask_all_active`, `mask_to_pwm_zero_mask_all_off`,
   `mask_to_pwm_sparse_mixed`.

**Effort**: one to two sessions. No hardware needed.

---

### Item 14 — BQ769x0 driver completion `[~]` — encodings validated, transactions remain

#### 14a — CRC-enabled transaction mode `[ ]`

**File targets**: `drivers/bms-afe-bq769x0/src/lib.rs`.

1. The CRC-8 helper exists. Wire it into transactions: when enabled
   (SYS_CTRL1 BIT6 = 1), every read returns device+data+CRC byte groups and
   every write must append the computed CRC. Implement
   `pub struct Bq769x0Crc<I2C>` wrapper or a runtime flag — prefer wrapper
   type so the cost vanishes when unused (zero-cost abstraction).
2. Read path verification, write path generation; corrupted-CRC read
   returns `Error::Crc`.

**Tests**: `crc_read_rejects_corrupted_byte`, `crc_write_appends_correct_byte`,
`crc_disabled_passes_through` — mock-I2C level.

#### 14b — Protection configuration write path `[ ]`

1. `pub struct ProtectionConfig { ov_trip_mv: u16, uv_trip_mv: u16,
   ocd: OcdThreshold, scd: ScdThreshold, ov_delay: OvDelay, uv_delay: UvDelay,
   ocd_delay, scd_delay }` with enums matching the datasheet encodings.
   **Residual risk**: exact PROTECT1/2/3 bitfields are reference-validated,
   not TI-datasheet-validated. Either accept (document in README) or obtain
   TI PDFs.
2. `pub fn write_protection_config(&mut self, cfg: &ProtectionConfig) ->
   Result<(), Error>` writing PROTECT1/2/3 + OV/UV_TRIP (the latter via the
   existing validated `write_trip_thresholds`).
3. Per-bit unit tests against the reference implementation's documented
   encodings.

**Tests**: `protect1_encodes_ov_delay_and_threshold`,
`protect3_encodes_ocd_scd_pairs`, roundtrip through mock registers.

#### 14c — Coulomb counter integration `[ ]`

1. `pub fn cc_to_microamp_hours(count: i16, sense_resistor_uohm: u32) -> i64`
   — CC counts over the 250 ms conversion period; scale: count × 8.44 µV/LSB
   (validate constant against reference) × 0.25 s / R.
2. Wire into the acquisition layer so the core estimator gets coulomb-count
   cross-check data — document as optional validation signal, not primary
   (the core already coulomb-counts in software).

**Tests**: `cc_conversion_known_values` — table-driven.

#### 14d — Variant initialization sequencing `[ ]`

1. `pub fn init_variant(&mut self) -> Result<(), Error>`: read/type-check
   per variant (bq76920 = 5 cells / CELLBAL1 only, bq76930 = 10 cells /
   CELLBAL1-2, bq76940 = 15 cells / CELLBAL1-3), document power-on defaults
   that must be scrubbed (per reference: disable unwanted protections
   initially so the host controls protection policy in software).
2. Test with mock per variant.

**Effort**: one session. No hardware needed. **Blocking question**: obtain
TI datasheets or accept reference-validated risk? (see section 6)

---

### Item 15 — Real STM32G474 acquisition wiring `[~]` — board.rs done, wiring remains

Completed: `firmware/board.rs` pin-table separation with documented default
pin assignments. All pin assignments are **assumptions pending user
confirmation**.

#### 15a — Pinout confirmation `[user]` — BLOCKING

The proposed default pin table lives in `firmware/board.rs`:

| Function | Proposed pin | Notes |
|---|---|---|
| AFE SPI (SPI1) | PA5 SCK / PA6 MISO / PA7 MOSI / PA4 CS | blocking-mode driver |
| Current sense | ADC1_IN1 (PA0) | ratiometric Hall 0.5–4.5 V |
| Pack voltage divider | ADC1_IN2 (PA1) | ratio TBD by hardware |
| Link voltage divider | ADC1_IN3 (PA2) | ratio TBD by hardware |
| Contactor feedback + | PB0 | aux contact input |
| Contactor feedback − | PB1 | aux contact input |
| Contactor drive +/−/pre | TIM3 CH1/CH2/CH3 (PA6/PB0/PB1 conflict!) | **must resolve — overlaps with SPI/feedback in current draft** |
| FDCAN1 | PA11 RX / PA12 TX | as currently wired |
| HVIL input | TBD | |
| Isolation monitor | TBD | |
| Charger detect / wake | TBD | |

**Action**: user must provide the actual board pinout or approve corrected
defaults. Then pin conflicts in the draft table must be resolved and the
table updated. Everything below in item 15 proceeds behind
`feature = "simulated-hardware"` so host compile checks stay meaningful
regardless.

#### 15b — SPI AFE integration `[ ]` — compilable now, validation needs hw

1. Instantiate `embassy_stm32::spi::Spi` in blocking mode in main, move
   into the acquisition task at spawn time.
2. Write `struct BlockingSpiAdapter<'a>(&'a mut Spi<'a, Blocking>)` (or a
   static-mut-free variant using embassy `Mutex`) implementing the driver's
   `CellMonitorBlocking` trait expectations — actually the drivers own the
   SPI generic, so instantiate `Adbms68xx<Spi>` directly. **Decide**: direct
   ownership per driver vs shared-bus wrapper; direct is simpler, chain is
   one device anyway.
3. Replace `placeholder_frame()` in the acquisition task with real reads:
   wake chain → ADCV broadcast → wait tREFUP+conversion → read groups →
   decode into `MeasurementFrame`. Keep the placeholder behind
   `feature = "simulated-hardware"`.
4. SPI timing budget: document required clock (datasheet max), CS setup
   timing, and isoSPI transceiver implications (ADBMS6822 in the path adds
   no extra host-visible latency, it's transparent).

**Verification**: `cargo check` with and without the simulated feature.
Hardware validation: logic-analyzer capture of first enumerated read
(document steps in board validation checklist, item 17e).

#### 15c — ADC analog channels `[ ]`

1. Current sensor: configure ADC1_IN1 continuous sampling; ratiometric Hall
   mapping `(mv - mv_zero) / mv_per_amp` with `(mv_zero, mv_per_amp)` in
   board.rs constants; runtime calibration command captures mv_zero at
   confirmed-zero current.
2. Pack/link dividers: divider ratios documented in board.rs; measurement
   scaling into the frame.
3. Sanity cross-check: sum-of-cells vs pack-divider voltage divergence >
   configurable threshold → `MeasurementInvalid` plausibility fault. This
   cross-check belongs in core (`engine.rs` plausibility section) — add it
   there with test `engine_flags_implausible_pack_sum_divergence`.

#### 15d — Digital inputs `[ ]`

1. HVIL loop input → `MeasurementFrame.hvil_closed`.
2. Isolation monitor status (Bender/EV equivalent: PWM or simple fault-pin
   depending on hardware — needs pinout) → frame isolation fields.
3. Contactor feedback inputs PB0/PB1 → `ContactorFeedback` struct already
   consumed by the sequencer.

**Effort**: one to two sessions compilable; validation needs hardware.

---

### Item 16 — STM32 system services `[~]` — most done, wiring remains

Completed: multi-task watchdog (5 bits), CAN command decode into engine,
schedule-driven telemetry TX, coil pull-in/hold PWM, flash NVM module,
defmt wiring.

#### 16a — Persistence task wiring `[ ]` — small, compilable

**Current state**: `persistence_task` in main.rs is a stub 60 s loop with a
NOTE comment — flash peripheral hand-off is not wired.

**Steps**:

1. Pass `p.FLASH` into the task at spawn; construct `FlashNvm` inside.
2. Subscribe to the engine's persistence-dirty signal: add a
   `Signal<CriticalSectionRawMutex, ()>` or watch channel the engine task
   sets when `engine.persistence_dirty()` becomes true.
3. On dirty: `engine.export_persistent()` → `FlashNvm.write_slot` with the
   record encoding, using `select_newest` slot rotation. Throttle normal
   writes to ≤ 1/60 s; bypass throttle when a fault just latched.
4. Boot path: before first engine tick, `FlashNvm.read_latest` →
   `engine.import_persistent()`; log via defmt whether state was restored
   or defaulted.
5. Erase-count instrumentation: increment a counter in RAM, expose through
   defmt on boot — wear analysis needs real numbers later.

**Tests**: compile-only on target; logic validation already covered by
sim NVM tests. Acceptance: `cargo check` target clean, no `todo!()`/NOTE
stubs left in the persistence path.

#### 16b — Sleep/wake implementation `[ ]` — partially [hw]

1. Core already: `BmsCommand::RequestSleep` → `PackState::DeepSleep`;
   verify wake command path returns to a sane state (check engine.rs —
   add test `engine_wakes_from_deep_sleep_on_command`).
2. Firmware entry sequence: stop CAN transceiver (standby pin if present),
   send AFE chain sleep command — **extract exact sleep-entry command from
   adbms6830b.pdf** (the 6830 enters sleep after tIDLE automatically; an
   explicit command may not exist — document either way), disable AFE SPI.
3. STOP2 entry with embassy: configure RTC wake timer + CAN RX wake (FDCAN
   supports wake in STOP modes — verify in STM32G474 reference manual,
   mark [hw] validation).
4. Wake path: restore clocks, re-init peripherals, wake AFE chain, resume
   normal acquisition. Document worst-case wake latency budget.
5. Compile-gate everything; hardware validation goes into the board
   checklist.

**Effort**: one session compilable.

#### 16c — Charger detect input `[ ]` — small

1. Board input pin [user-pinout-dependent]; when asserted and pack is
   idle/sleeping, engine receives `BmsCommand::RequestCharge` — verify the
   command variant exists, add if missing.
2. Debounce in firmware (100 ms), document in board.rs.

---

### Item 17 — Validation tooling `[~]` — CI/probe-rs done, HIL remains

Completed: `scripts/verify.sh` (full gate + memory budgets + 72-combo
scenario sweep), probe-rs flashing docs in README, defmt wired.

#### 17a — defmt trace coverage `[ ]` — small

1. Add defmt traces at: fault latch (code + kind), state transitions,
   freeze-frame capture, persistence write/restore, welded detection.
   Check what exists — currently only `info` imported; audit and extend.
2. Document RTT reading: `probe-rs run` vs `probe-rs attach` workflow in
   README (partially done — verify).

#### 17b — HIL harness design `[ ]` — documentation + scaffold

1. Write design in `todos/hil-design.md` (working document, not git docs):
   serial-CAN bridge vs second-STM32-as-CAN-peer comparison; replay format
   for scenario frames (reuse `crates/bms-sim` scenario definitions by
   exporting frame sequences as CSV/JSON); Virtual-HIL reference for
   architecture.
2. Scaffold: `scripts/hil/` directory with a host-side replay tool stub
   (Rust bin in the workspace or Python script) that can stream a scenario
   recording over serial/CAN — implementation can lag, but the interface
   contract (frame format, timing discipline, sync messages) gets defined
   now.
3. Sim-side support: `bms record --scenario x --out frames.csv` emitting
   the raw CAN-frame timeline the engine would have produced/consumed.

**Tests**: CSV format roundtrip unit test in sim crate.

#### 17c — Board validation checklist `[ ]` — documentation

Create `todos/board-validation-checklist.md` modeled on Keelan-Reilly's
matrix. Rows: pinout confirmed / AFE chain enumerated / cell sum vs divider
cross-check / contactor feedback verified / welded-detection verified on
bench / HVIL loop test / isolation monitor test / precharge timing measured
with scope / pull-in-hold PWM thermal test / sleep-wake current measured /
NVM power-loss-during-write test / watchdog bite test / CAN error recovery
test / thermal test at max balancing. Columns: item, method, equipment,
acceptance criterion, status, date, notes.

---

### Item 18 — Final safety review and closeout `[ ]` — execute last

**File targets**: review notes in `todos/safety-review.md`.

1. **Fault-path walk**: every `FaultKind` traced through detection →
   debounce → severity action → contactor response → recovery, with file:line
   citations recorded in the review notes. Faults to walk: CellOverVoltage,
   CellUnderVoltage, Overtemperature, Undertemperature, DischargeOverCurrent,
   ChargeOverCurrent, MeasurementInvalid, AfeCommunication, HvilOpen,
   IsolationFault, PrechargeTimeout, WeldedContactor, ContactorFault
   (verify this list against
   `fault.rs` — it must be exhaustive).
2. **Panic audit**: `grep -rn "unwrap()\|expect(\|panic!\|unreachable!\|todo!\|unimplemented!" crates/ drivers/` excluding `#[cfg(test)]` — every hit justified or removed; record justification in review notes.
3. **Unsafe audit**: target zero in core/drivers; firmware `unsafe` only
   where embassy requires. Record count.
4. **License review table**: every external reference consulted during
   implementation with license status and what was used (facts only vs
   code). Bruin/PowerStat/IvanLi-CN/g474-bms clones in /tmp were
   facts-only — record that.
5. **README honesty pass**: every feature not yet validated on hardware
   explicitly marked `[unvalidated on hardware]`.
6. **Final gate**: `scripts/verify.sh` plus a manual 24-hour sim soak run
   (`--duration` long-run on discharge/charge scenarios, watching for
   numerical drift in estimators).
7. Update this plan's checkboxes; archive session notes.

---

## 5. Optional expansion items (post-first-iteration)

These are not required for the first working BMS but are natural follow-ons.
No work until items above close or the user reprioritizes.

### 5x-a — ADBMS2950 extended surface `[ ]`

Driver currently covers the primary current/voltage measurement path.
Expansion surface, all documented in docs/adbms2950b.pdf:

1. **V1–V10 voltage inputs**: 10 additional aux voltage channels at
   documented scaling — useful for measuring contactor/link voltages
   directly at the pack monitor instead of MCU ADC (compare against item
   15c approach; pick one per board design).
2. **Overcurrent comparators**: hardware OC1/OC2 threshold+digital-filter
   configuration — redundant fast protection independent of MCU loop.
   Requires CFGA/CFGB field-level encoding (currently raw register access).
3. **GPIO/NTC channels**: pack-monitor-mounted temperature sensors.
4. **Accumulator counters**: the device integrates current internally —
   cross-check against core coulomb counting.
5. **Fault/status register decode**: OVUV1/2 flags, oscillator watchdog,
   supply fault flags into the core fault model as AFE-reported faults.

### 5x-b — LTC6803 family `[ ]` — only if hardware requires

`docs/680313fa.pdf` / `docs/680324fa.pdf` are LTC6803 datasheets — a
different generation with no driver crate. **Open user question**:
does any hardware variant use LTC6803? If no, ignore; if yes, new crate
`drivers/bms-afe-ltc6803` following the ltc6802 pattern.

### 5x-c — EKF/2-RC estimation upgrade `[ ]` — future

Current inverse-OCV + coulomb-counting estimator is adequate for LFP/NMC
within documented accuracy limits (OCV flat-region SoC uncertainty on LFP).
EKF upgrade path documented in section 3.2 references; acceptance criteria
in aqjole/EKF_SoC_Estimator. Do not start without explicit user priority.

### 5x-d — UDS/ISO-TP diagnostic service `[ ]` — future

DTC/freeze-frame model already designed for it. Requires ISO 15765-2 and
ISO 14229 references (not acquired). GamzeAkcay/LittleBasdart references
available.

### 5x-e — Bootloader/OTA `[ ]` — future

DieBieMS-Bootloader + stm32-uds-bootloader references. Flash layout
implications interact with NVM page allocation — design together.

### 5x-f — TI BQ769x0 datasheet acquisition `[user]` — risk closeout

The BQ driver's register encodings are validated against a
datasheet-derived reference implementation (IvanLi-CN) rather than TI's
own PDFs. Residual risk: subtle behavioral details (power-on default
protection states, CC overflow behavior) unverified. Either obtain the
BQ76920/30/40 datasheets or formally accept the risk in the README.

---

## 6. Document acquisition status

| Document | Status |
|---|---|
| LTC6802-1 datasheet | **acquired** `docs/LTC6802-1.pdf` |
| LTC6802-2 datasheet | **acquired** `docs/LTC6802-2.pdf` |
| ADBMS6830B datasheet | **acquired** `docs/adbms6830b.pdf` |
| ADBMS2950B datasheet | **acquired** `docs/adbms2950b.pdf` |
| ADBMS6821/6822 datasheet | **acquired** `docs/adbms6821-adbms6822.pdf` |
| LTC6803 datasheets | acquired but unused (see 5x-b) |
| TI BQ76920/30/40 datasheets | **missing** — see 5x-f |
| TI BQ76952 TRM | missing — only needed if BQ76952 support added |
| STM32G474 reference manual + datasheet | **missing** — needed for sleep/wake peripheral details (item 16b) |
| Elcon charger CAN docs/validated DBC | partially — karlding DBC reference used; flag semantics implemented |
| ISO 15765-2 / ISO 14229 | missing — only for 5x-d |

---

## 7. Datasheet validation log (historical record)

### 2026-12-07 — public reference validation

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

Critical bugs caught: legacy RDPWMB 0x24 collided with 6830 WRCFGB (a
balancing write would have overwritten config); voltage scaling would have
produced garbage on every read; missing CRC-10+counter meant every read
would fail or pass corrupt data; pack voltage scaling wrong on BQ.

### 2026-12-25 — local PDF validation

- LTC6802 RDFLG layout corrected: interleaved CxOV/CxUV bit pairs per
  datasheet Table 12 (bit0=C1UV, bit1=C1OV...). PEC (CRC-8/0x07)
  verification support and VUV/VOV 24 mV-per-count encoding implemented.
- ADBMS6830 conversion timing validated: C-ADC single shot ~1.1 ms plus
  4.4 ms max tREFUP, redundant comparison 8 ms; wake timing corrected to
  tWAKE 500 us worst case with per-device CSB wakeup pulses and the 4.3 ms
  idle-timeout constraint.
- BQ769x0 OV/UV_TRIP middle-8-bit encoding implemented with calibrated
  scaling; write_trip_thresholds programs the hardware comparators as
  redundancy to software protection.

### 2026-12-25 — second pass: ADBMS2950 + isoSPI transceiver

- New bms-afe-adbms2950 pack-monitor driver: redundant 24-bit shunt
  current channels (1 uV/LSB, I2 inverted), redundant 16-bit battery
  voltage channels (100 uV VB1, -85 uV VB2), accumulator averaging, ADI1
  conversion commands bit-compatible with ADBMS6830 ADCV for mixed-chain
  broadcast, same PEC15/PEC10 integrity reused from the shared codec.
  RDVB byte layout verified against layout-preserved extraction (padding
  bytes 0-1, VB1 bytes 2-3, VB2 bytes 4-5) — initial off-by-one decode
  caught and fixed.
- isoSPI wakeup sequence validated: CS low-high pulse per chained device,
  500 us dwell bounded by tIDLE 4.3 ms, documented as shared constants.

---

## 8. Prioritized execution order

| # | Item | Effort | Blocks on | Status |
|---|---|---|---|---|
| 1 | Items 1-10 baseline through telemetry | done | — | **done** |
| 2 | Item 5b measured-capacity SoH | done | — | **done** |
| 3 | Item 11a host diagnostic CLI | done | — | **done** |
| 4 | Item 10b charger profile | done except real-DBC validation | Elcon docs | **done (risk accepted)** |
| 5 | Driver validation all families | done | datasheets | **done 2026-12-25** |
| 6 | Item 16 watchdog/CAN/coil/NVM scaffolding | done | — | **done** |
| 7 | Item 17 CI script/memory/probe-rs | done | — | **done** |
| 8 | **Item 11b DTC broadcast** | half session | — | **next, no blockers** |
| 9 | Item 12a/b/c LTC6802 chain/open-wire/readback | one session | — | no blockers |
| 10 | Item 13a/b/c/d ADBMS chain-order/wake/aux/PWM | 1-2 sessions | — | no blockers |
| 11 | Item 14a/b/c/d BQ CRC/protections/CC/init | one session | TI datasheets (optional risk) | no hard blockers |
| 12 | Item 16a persistence task wiring | half session | — | no blockers |
| 13 | Item 16b sleep/wake + 16c charger detect | one session | STM32G474 RM, pinout | compilable parts unblocked |
| 14 | Item 17a defmt coverage | small | — | no blockers |
| 15 | Item 17b HIL design + scaffold | one session | — | no blockers |
| 16 | Item 17c board validation checklist | small | — | no blockers |
| 17 | **Item 15a pinout confirmation** | — | **USER INPUT REQUIRED** | **blocked on user** |
| 18 | Item 15b/c/d acquisition wiring | 1-2 sessions | 15a pinout | compilable behind feature flag |
| 19 | Item 5x-f TI datasheet decision | — | user decision | open question |
| 20 | Item 18 final safety review | one session | everything above | **last** |

## 9. Open questions for the user

1. **Board pinout** (item 15a): what is the actual pin assignment? The
   draft table in `firmware/board.rs` has at least one known conflict
   (contactor PWM vs SPI/feedback pins) that needs real hardware input.
2. **LTC6803** (5x-b): does any hardware variant use LTC6803? The PDFs in
   docs/ suggest maybe, but no driver exists or is planned otherwise.
3. **TI datasheets** (5x-f): obtain BQ769x0 PDFs or accept
   reference-validated risk formally?
4. **Hardware architecture** (affects 15/16): is the design a single
   STM32G474 + ADBMS6822 + chain of ADBMS6830 + one ADBMS2950 (the
   Manchester/g474-bms architecture), or something else? Which AFE family
   is actually on the board — the drivers for all four families exist but
   the firmware integration should target the real one.
5. **Push policy**: when development reaches a milestone, should the doc
   commits (plan.md/todos/) be split onto a local-only branch so code can
   be pushed, or does everything stay private indefinitely?
