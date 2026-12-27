# BMS Execution Plan — granular working document

Last updated: 2026-12-26 (full rewrite, status synchronized with code)

**Tracking note**: this file and `todos/` are tracked in the local git branch
`product-development` but must NOT be pushed (per user instruction). All
commits stay local-only.

This file combines the implementation plan with the external references found
during research.

**Project rule (enforced by `scripts/verify.sh`)**: no source file may exceed
600 lines. Split drivers into codec/commands/protection modules, test suites
into topic files under `tests/`, and firmware into task modules. See
`AGENTS.md`. It is organized around the local directories:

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

#### 11b — DTC broadcast integration `[x]` — done

**Goal**: newest unresolved DTC is broadcast on CAN so a vehicle-level
diagnostic master can see faults without polling.

**File targets** (in edit order):
1. `crates/bms-core/src/telemetry.rs` — frame encoder + scheduler
2. `crates/bms-core/src/config.rs` — CAN id configuration
3. `crates/bms-core/src/engine.rs` — emission logic
4. `crates/bms-core/src/tests.rs` — unit tests
5. `firmware/stm32g474/src/main.rs` — can_tx_task transmission
6. `crates/bms-sim/src/scenarios.rs` + `src/main.rs` — verbose CLI output

**Phase 1 — frame encoder** (telemetry.rs, insert after `encode_slow_frame`):

Exact byte layout (little-endian, matching fast/slow frame convention):

| Byte | Content |
|---|---|
| 0 | DTC code low byte |
| 1 | DTC code high byte |
| 2 | occurrence count low byte |
| 3 | occurrence count high byte |
| 4 | status bitmask: bit0 = active, bit1 = latched, bit2 = healed |
| 5-7 | zero (reserved — keeps the failure-type byte free for future UDS) |

```rust
pub fn encode_dtc_frame(code: u16, occurrence: u16, status: u8) -> [u8; 8] {
    [
        (code & 0xff) as u8,
        (code >> 8) as u8,
        (occurrence & 0xff) as u8,
        (occurrence >> 8) as u8,
        status,
        0,
        0,
        0,
    ]
}
```

Status bit constants (place next to the encoder):
`pub const DTC_STATUS_ACTIVE: u8 = 0x01; pub const DTC_STATUS_LATCHED: u8 = 0x02; pub const DTC_STATUS_HEALED: u8 = 0x04;`

Micro-verification: `cargo test -p bms-core` after adding
`encode_dtc_frame_layout` test — exact vector: code `0x0F` (welded),
occurrence `3`, status `0x03` → `[0x0F, 0x00, 0x03, 0x00, 0x03, 0, 0, 0]`.

**Phase 2 — scheduler integration** (telemetry.rs):

1. Extend `FrameSchedule` struct with `pub dtc: bool` (field order: after
   `charger`). It derives Default/PartialEq already — no manual impl needed.
2. Extend `FrameScheduler` with `dtc_pending: bool` field (init false) and:
   ```rust
   pub fn set_dtc_pending(&mut self, pending: bool);
   pub fn dtc_pending(&self) -> bool;
   ```
3. In `update()`: when a slow frame becomes due AND `dtc_pending` is set,
   raise `schedule.dtc = true` for exactly that tick, then clear the
   internal pending flag (edge, not level — one broadcast per event; the
   engine re-raises if a new DTC arrives).

Test vectors (tests.rs):
- `scheduler_raises_dtc_once_per_slow_period`: pending set at t=0,
  slow period 1000 ms → `dtc` true at the first slow boundary, false on
  all subsequent ticks without re-set.
- `scheduler_no_dtc_when_log_empty`: never set pending → `dtc` never true.

**Phase 3 — configuration** (config.rs, `TelemetryConfig`):

Add `pub dtc_id: u32` — default derivation `base_can_id + 0x40` in the
`Default` impl (check how fast/slow ids are derived today and follow the
same pattern exactly). Validation: none needed beyond existing u32 range.

**Phase 4 — engine emission** (engine.rs):

1. Add to `EngineOutput` (near `frame_schedule`): `pub newest_dtc:
   Option<(u16, u16, u8)>` — `(code, occurrence, status)`.
2. In the fault-latch path (where freeze frames are captured, around
   engine.rs:270 where `dtc_code(kind)` is already used): call
   `self.frame_scheduler.set_dtc_pending(true)` — check whether the
   scheduler lives in the engine or is reconstructed per tick; if external,
   instead expose `engine.dtc_broadcast_pending()` and let the caller set it.
   **Decide at implementation time by reading how `FrameScheduler` is
   currently owned; prefer engine-owned scheduler.**
3. At tick end, when `schedule.dtc` is raised: populate `newest_dtc` from
   the diagnostic log's newest entry — code from `dtc_code(kind)`,
   occurrence from the log counter, status `ACTIVE|LATCHED` when the fault
   is still active/latched, `HEALED` bit additionally when it has cleared.

Test vectors:
- `engine_broadcasts_newest_dtc_after_latch`: welded scenario → output
  carries `Some((0x000F, 1, 0x03))` within one slow period of the latch.
- `engine_omits_dtc_when_log_empty`: normal discharge → `newest_dtc` is
  always `None`.
- `engine_marks_healed_after_recovery`: fault-recovery scenario → after
  recovery the broadcast status includes bit2.

**Phase 5 — firmware transmission** (main.rs cfg-gated embedded section):

In `can_tx_task`, in the same match/if-chain that handles fast/slow/cell/
charger frames: when `output.newest_dtc` is `Some`, transmit
`encode_dtc_frame(..)` on `config.telemetry.dtc_id`. Follow the exact
pattern of the existing slow-frame transmission.

Verification: `cargo check -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf`.

**Phase 6 — CLI visibility** (sim + main.rs):

When `--verbose` is passed, after each tick print `DTC 0x{:04X} occ={}
status=0x{:02X}` when the output carries one. Manual acceptance run:
`cargo run -- run --scenario welded --verbose | grep DTC` shows
`DTC 0x000F occ=1` within the first slow period after the weld is detected.

**Final gate**: `./scripts/verify.sh` green, one commit.

---

### Item 12 — LTC6802 driver completion `[x]` — validated and feature-complete

Datasheet validation is complete (docs/LTC6802-1.pdf, LTC6802-2.pdf):
command set, packing, scaling, interleaved flag bits, CFG0, PEC, VUV/VOV
encoding all confirmed correct. Existing validated inventory for reference
while implementing: `WRCFG=0x01 RDCFG=0x02 RDCV=0x04 RDFLG=0x06 RDTMP=0x08
STCVAD=0x10 STCVDC=0x60 STOWAD=0x20 STTMPAD=0x30`,
`addressed_command(address, command)` constructor, `encode_config`,
`decode_cell_voltages`, `decode_temperatures`, `decode_flags` (interleaved
pairs), `pec8`, `encode_threshold_24mv`, `CELL_CONVERSION_TIME_US=26_000`,
the `Ltc6802<SPI>` blocking adapter. Remaining work is pure software built
on these validated pieces.

#### 12a — Multi-board chain support `[x]` — done (Ltc6802Chain, dash-1 broadcast/dash-2 addressed, PEC-verified group reads, chain tests)

**Datasheet extraction first** (10 minutes, do not skip):

```
pdftotext -layout docs/LTC6802-1.pdf - | grep -n -i -A5 "address"
pdftotext -layout docs/LTC6802-2.pdf - | grep -n -i -B2 -A10 "daisy"
```

Extract: (a) how the address nibble in the first command byte selects
boards on the -1 (parallel-addressed bus), (b) whether the -2 is a true
shift-through daisy chain and how reads return data in chain order. Write
the findings as comments at the top of the new chain module **before**
writing logic — the two variants need different chain models.

**Implementation**:

1. Add `pub enum Ltc6802Variant { Dash1Addressable, Dash2DaisyChain }` in
   lib.rs next to the command constants.
2. New struct after the existing `Ltc6802<SPI>` impl block:
   ```rust
   pub struct Ltc6802Chain<SPI> {
       spi: SPI,
       variant: Ltc6802Variant,
       /// -1: parallel addresses (typically 0..n). -2: positional count.
       boards: u8,
   }
   ```
3. API:
   - `pub fn new(spi: SPI, variant: Ltc6802Variant, boards: u8) -> Self`
     — debug_assert boards in 1..=8.
   - `pub fn broadcast_write_config(&mut self, discharge_bits: u16) ->
     Result<(), Error>` — address 0 broadcast per datasheet.
   - `pub fn start_chain_conversion(&mut self, discharge_permitted: bool)`
     — one broadcast STCVAD/STCVDC for all boards simultaneously.
   - `pub fn read_all_cell_voltages(&mut self, out: &mut [[MilliVolts; 12];
     8]) -> Result<usize, Error>` — fills `boards` entries, returns count.
     Caller allocates; no heap in no_std. For -1: loop addresses with
     `addressed_command`. For -2: single read transaction, shift order per
     the extraction notes.
4. Error type: promote the current implicit error handling into
   `pub enum Ltc6802Error<SPIE> { Spi(SPIE), Pec }` — verify what exists
   first; if reads currently ignore PEC, add PEC verification in this item
   since readback correctness now matters across multiple boards.

**Tests** (mock SPI scripted-transaction pattern already used in this crate):
- `chain_broadcast_write_uses_broadcast_address` — command byte assertions.
- `chain_addressed_read_increments_board_addresses` — 3-board -1 chain: read
  commands carry addresses in order, cell data lands in `out[0..3]` in
  address order.
- `chain_conversion_is_single_broadcast` — exactly one SPI transaction for
  conversion start regardless of board count.
- `chain_read_detects_pec_failure_per_board` — corrupt one board's trailing
  byte, expect error identifying which board (or first-failure semantics,
  document choice).

**Gate**: `cargo test -p bms-afe-ltc6802 && cargo clippy -p bms-afe-ltc6802 --all-targets -- -D warnings` then commit.

#### 12b — Open-wire detection flow `[x]` — done (openwire.rs comparative +200mV delta algorithm per datasheet, discharge-permitted conversion helpers)

**Datasheet extraction first**:

```
pdftotext -layout docs/LTC6802-1.pdf - | grep -n -i -B3 -A15 "open wire"
pdftotext -layout docs/LTC6802-1.pdf - | grep -n -i -B2 -A8 "STOWAD"
```

Extract how the open-wire conversion works electrically (the part uses
current sources/pull-ups during STOWAD; a broken sense wire makes the
affected cell pin float to a characteristic reading) and what signature
the datasheet describes. Record the exact expected signature as a comment.

**Implementation**:

1. In the `Ltc6802<SPI>` impl (next to `start_cell_conversion`):
   `pub fn start_open_wire_conversion(&mut self) -> Result<(), SPI::Error>`
   — transmit `addressed_command(self.address, STOWAD)` using the same
   transaction pattern as the other start commands.
2. Free function next to `decode_flags`:
   ```rust
   /// Returns a bitmask of cells whose post-STOWAD readings match the
   /// open-wire signature extracted from the datasheet. `cells` are raw
   /// 12-bit ADC counts (use decode_cell_voltages_raw or pre-decode data —
   /// check which representation is available; if only MilliVolts exist,
   /// accept those and convert thresholds accordingly: 1.5 mV/count).
   pub fn detect_open_wires(cells: &[u16; 12]) -> u16
   ```
3. Detection algorithm (finalize constants from the extraction):
   - For each cell i: reading at/near full-scale (`>= FULL_SCALE_MINUS`
     where FULL_SCALE_MINUS = 0xFFE initially) OR at/near zero
     (`<= NEAR_ZERO` = 2 initially) while the adjacent cells read in the
     normal conversion range indicates the sense-wire break.
   - Edge case: cell 0 has only one neighbor; document that a broken
     lowest-wire shows in cell 0's reading alone with reduced confidence.
   - Edge case: adjacent broken wires produce adjacent signatures — the
     bitmask must be able to carry both bits; do not early-exit.
4. Document: the mask is consumed by the acquisition layer into
   `MeasurementFrame.open_wire` (hal frame field already exists); core
   fault mapping already exists via open-wire injection scenarios — verify
   in engine.rs that nonzero open_wire maps to a fault kind, and if it
   maps to MeasurementInvalid note that in the module docs.

**Tests**:
- `open_wire_flags_stuck_high_cell` — cells[5] = 0xFFF, others normal →
  bit 5 set.
- `open_wire_flags_stuck_low_cell` — cells[2] = 0, others normal → bit 2.
- `open_wire_ignores_normal_spread` — realistic spread (±30 counts) → 0.
- `open_wire_adjacent_breaks_flag_both` — cells[3]=cells[4]=signature →
  bits 3+4.

**Gate**: same as 12a; separate commit.

#### 12c — Config readback verification `[x]` — done (write-verified config readback in driver, tests)

**Implementation**:

1. Extend error enum with `ConfigMismatch { byte_index: usize }` (carrying
   the index aids field debugging at trivial cost).
2. In `Ltc6802<SPI>` impl:
   ```rust
   pub fn write_config_verified(&mut self, discharge_bits: u16)
       -> Result<(), Ltc6802Error<SPI::Error>>
   ```
   Sequence: (a) existing `write_config` transaction; (b) RDCFG addressed
   read of 6 config bytes + PEC; (c) verify PEC with `pec8`; (d) compare
   byte-for-byte against what `encode_config` produced locally; mismatch →
   `ConfigMismatch{byte_index}` with the first differing index.
3. Timing note from validation: the device returns 0xFF when a read
   targets conversion-not-ready state; document that write-verified must
   only run outside conversion windows (acquisition layer ordering: config
   write at init and at balancing-mask updates, never mid-conversion).
4. Call-site migration: acquisition init (item 15b) uses
   `write_config_verified` exclusively; plain `write_config` remains for
   the broadcast fast path in chains but is documented as unverified.

**Tests**:
- `write_config_verified_accepts_exact_echo` — mock echoes the config → Ok.
- `write_config_verified_detects_echo_mismatch` — mock corrupts byte 3 →
  `ConfigMismatch{byte_index: 3}`.
- `write_config_verified_rejects_bad_pec` — valid echo, corrupted PEC byte
  → `Pec` error (distinguish from mismatch).

**Gate**: same; separate commit. Item 12 complete → update section 8 table.

### Item 13 — ADBMS68xx driver completion `[x]` — validated and feature-complete

Existing validated inventory: full 6830 command set (`WRCFGA=0001` ..
`PLADC_6830=0718`), legacy LTC command aliases, PEC15 command framing,
PEC10+counter data verification, CFGA/CFGB encoding with UV/OV in CFGB,
device variant model (TwelveChannel legacy / SixteenChannel 6830),
`read_chain_cell_voltages` single-order implementation, `read_aux_group`,
shared timing constants `WAKEUP_READY_US=500`, `IDLE_TIMEOUT_US=4300`,
`WAKEUP_PULSE_WAIT_US=500`, `ADC_CONVERSION_TIME_US=5500`,
`REDUNDANT_CONVERSION_TIME_US=8000`. File-size note: check `wc -l` before
starting — if over 600 lines, split into `src/pec.rs` (crc15/crc10 +
counter), `src/commands.rs` (command constants), `src/device.rs` (driver
structs) as the first micro-step and re-verify before proceeding.

#### 13a — Chain read ordering `[x]` — validated nearest-first ordering, no inversion needed

**Datasheet extraction first**:

```
pdftotext -layout docs/adbms6830b.pdf - | grep -n -i -B2 -A12 "daisy-chain"
pdftotext -layout docs/adbms6830b.pdf - | grep -n -i -B2 -A10 "shift"
```

Determine definitively: in a stacked-read transaction, does the first data
byte out of the host-side device belong to the nearest or furthest device?
The bruinformula/mk11 vendored ADI driver (`/tmp` clone may be gone —
re-clone if needed) has chain-loop indexing that reveals the order
empirically; cross-check both sources and record both citations in the
module comment.

**Implementation**:

1. `pub enum ChainOrder { NearestFirst, FurthestFirst }` at module level.
2. Chain struct gains `order: ChainOrder` (constructor parameter, no
   default — force the board integration to make the choice explicit;
   document which value the datasheet implies as the correct one).
3. Reorder inside `read_chain_cell_voltages`: after collecting per-device
   decoded frames in wire order into a fixed `[DeviceFrame; MAX_CHAIN]`
   scratch array, copy into the output in logical order: if
   `FurthestFirst`, wire index 0 maps to output slot `count-1-i` — write
   the inversion as an explicit loop with a comment citing the datasheet
   section, not a clever iterator chain.
4. `MAX_CHAIN` constant: pick 8 (matches LTC6802 chain constant) unless
   datasheet specifies a larger validated maximum; ADBMS6830 datasheet
   states a maximum number of stacked devices — extract and use it if
   smaller.

**Tests**:
- `chain_read_reorders_furthest_first` — 3 devices, wire data tagged by
  recognizable per-device values (device k cells all read k*100+1 mV) →
  output[0] carries device-0 (nearest) values regardless of wire order.
- `chain_read_nearest_first_passthrough` — same rig, other order → output
  matches wire order.
- `chain_read_single_device_order_irrelevant` — count 1, both orders equal.

**Gate**: `cargo test -p bms-afe-adbms68xx` green, commit.

#### 13b — Wakeup helper `[x]` — done (wakeup_chain with per-device pulse timing)

**Implementation**:

1. New free function in the device module:
   ```rust
   /// Generates the isoSPI wake sequence: one CS low-high pulse per
   /// chained device with WAKE_PULSE_US low time. Blocking; the caller
   /// must delay WAKEUP_READY_US after return before the first command,
   /// and must complete the first transaction within IDLE_TIMEOUT_US or
   /// the chain returns to sleep. Datasheet: adbms6821-adbms6822 VWAKE
   /// 400 mV for >= 240 ns tDWELL, tREADY 10 us; the conservative host
   /// timing here uses the validated shared constants.
   pub fn wakeup_chain<SPI, CS, D>(
       spi: &mut SPI, cs: &mut CS, delay: &mut D, devices: usize,
   ) -> Result<(), SPI::Error>
   where CS: embedded_hal::digital::OutputPin, D: /* delay trait in use */
   ```
   Check how the existing driver models CS (manual OutputPin vs SPI
   hardware CS) — the existing transactions keep command+read in one CS
   transaction, so CS is manual; follow that pattern exactly.
2. Pulse loop: for each device: cs low, delay 5 µs (>= 240 ns tDWELL with
   wide margin), cs high, delay 5 µs. After the loop the caller waits
   `WAKEUP_PULSE_WAIT_US` (500 µs worst-case tWAKE) — document this split
   because codec-level functions cannot know the host's timer.
3. Document idle-timeout handling contract: any read returning all-0xFF or
   all-zero data after a previously working chain indicates mid-session
   sleep; the acquisition layer should treat it as `AfeCommunication`
   fault evidence and re-wake — do not implement retry logic inside the
   codec (single-responsibility), document it in the function docs.

**Tests**: mock CS pin recording transitions: `wakeup_chain_pulses_once_per_device`
(count low-high edges == devices), `wakeup_chain_cs_ends_high`.

**Gate**: tests green, commit.

#### 13c — Auxiliary/NTC temperature integration `[x]` — done (read_aux_group all groups, LookupNtc sorted-table converter)

**Datasheet extraction first**:

```
pdftotext -layout docs/adbms6830b.pdf - | grep -n -i -B2 -A10 "RDAUXA"
pdftotext -layout docs/adbms6830b.pdf - | grep -n -i "GPIO" | head -20
```

Extract exactly which GPIO/aux channels live in RDAUXA vs RDAUXB for the
6830, their data format (same signed 16-bit +10000 offset scheme as cells,
or plain unsigned?), and the VREF2-based ratiometric note if present —
NTC divider measurements are typically ratiometric to the regulator, which
changes conversion math. Record findings as module comments.

**Implementation**:

1. `pub trait NtcConverter { fn convert(&self, adc_raw: i32) -> i32; }` —
   input in the aux channel's native units, output decidegrees Celsius.
   Trait (not closure) so board integrations can carry calibration state.
2. `pub struct LookupNtc<const N: usize> { pub table: [(i32, i32); N] }`
   — `(input, decidegrees)` pairs sorted by input. Constructor
   `pub fn new(table) -> Result<Self, ()>` rejecting non-monotonic input.
3. `impl NtcConverter for LookupNtc<N>`: binary search (or linear scan —
   N is small, prefer simple linear scan with comment) + linear
   interpolation in i64 intermediate to avoid overflow; clamp at endpoints
   rather than extrapolating.
4. `pub fn read_temperatures<const NTEMP: usize>(&mut self, conv: &impl
   NtcConverter, out: &mut [i32; NTEMP]) -> Result<(), Error>` — reads
   RDAUXA (+RDAUXB if NTEMP requires), converts each channel through the
   trait. NTEMP is const-generic because boards populate different counts.
5. Provide a reference 10k B=3950 table constructor behind a doc example —
   do NOT hardcode it as a default (board-specific), but including the
   generator math as a tested helper `pub fn ntc3950_table() -> [(i32,i32);
   N]`-ish function is acceptable if kept generic; decide at implementation
   and document.

**Tests**:
- `lookup_ntc_endpoints_exact` — exact table input yields exact output.
- `lookup_ntc_midpoint_interpolates` — midpoint input yields arithmetic
  mean of neighbors.
- `lookup_ntc_clamps_out_of_range` — beyond-endpoint input clamps.
- `lookup_ntc_rejects_unsorted` — constructor error on non-monotonic.
- `read_temperatures_maps_gpio_order` — mock aux data → correct slot order.

**Gate**: tests green, commit.

#### 13d — PWM discharge integration `[x]` — done (mask_to_pwm nibbles, group A/B encoders, 6-byte group write fix)

**Datasheet extraction first**:

```
pdftotext -layout docs/adbms6830b.pdf - | grep -n -i -B2 -A10 "PWM"
```

Extract the exact per-cell duty encoding (nibble width, 0x0 vs 0xF
meaning, any dead-time behavior) and which cells map to WRPWM1 vs WRPWM2
registers for the 16-channel part — the 6830's mapping may differ from
legacy 12-channel parts.

**Implementation**:

1. Verify existing `write_pwm` against the extraction; fix mapping if the
   16-channel layout differs.
2. `pub fn mask_to_pwm(mask: u16, active_duty: u8) -> [u8; 16]` —
   per-cell nibble: bit set → `active_duty & 0xF`, clear → 0. Document
   duty semantics (0xF = continuous, per datasheet extraction).
3. `pub fn write_balancing_pwm(&mut self, mask: u16, active_duty: u8) ->
   Result<(), Error>` — convenience composing the two; acquisition layer
   calls this directly with the core `BalancingController` output mask.
4. Interaction note: balancing during measurement corrupts readings on
   shared-sense hardware — document that the acquisition layer should
   sequence (measure with PWM off or accept the documented distortion);
   the 6830's MUTE/UNMUTE commands exist precisely for discharge-freeze
   during measurement — verify in datasheet whether MUTE affects discharge
   FETs and add `mute()`/`unmute()` transaction helpers if not already
   present (constants exist).

**Tests**:
- `mask_to_pwm_full_mask_all_active`, `mask_to_pwm_zero_mask_all_off`,
  `mask_to_pwm_sparse_mixed` — exact nibble packing assertions.
- `write_balancing_pwm_emits_both_registers` — mock transaction byte check.

**Gate**: full `./scripts/verify.sh`, commit, update section 8.

### Item 14 — BQ769x0 driver completion `[x]` — validated and feature-complete

Existing validated inventory: register map (`SYS_STAT=0x00`, `CELLBAL1-3
=0x01-0x03`, `SYS_CTRL1/2=0x04/0x05`, `PROTECT1/2/3=0x06-0x08`,
`OV_TRIP=0x09`, `UV_TRIP=0x0A`, `CC_CFG=0x0B`, `VC1_HI=0x0C`,
`BAT_HI=0x2A`, `TS1/2/3_HI=0x2C/0x2E/0x30`, `CC_HI=0x32`,
`ADCGAIN1=0x50`, `ADCOFFSET=0x51`, `ADCGAIN2=0x59`), status bit constants
(`STAT_*`), calibrated cell decode with runtime gain/offset readback,
full 16-bit BAT decode at 1.532 mV/LSB, middle-8 trip encoding +
`write_trip_thresholds`, FET control, CRC-8 helper function.
**Residual risk note**: everything is reference-validated
(IvanLi-CN/bq769x0-async-rs, LibreSolar) not TI-datasheet-validated —
item 5x-f tracks closing this.

#### 14a — CRC-enabled transaction mode `[x]` — done (crc8 module, per-byte scheme with address inclusion rules)

**Reference extraction first** (datasheet transaction format, from
IvanLi-CN clone — re-clone if /tmp expired): the exact byte sequencing of
CRC-enabled I2C reads. Known shape: each data byte is followed by its own
CRC byte computed over `(device_addr_write, reg, data)` for the first byte
and `(device_addr_read, data)` for subsequent bytes — **verify this exact
construction in the reference source before implementing; getting the
seed bytes wrong makes every CRC wrong.**

**Implementation**:

1. Zero-cost wrapper type after the main driver struct:
   ```rust
   pub struct Bq769x0Crc<I2C> { inner: Bq769x0<I2C> }
   ```
   with `pub fn new(inner) -> Self`, `pub fn inner(self) -> Bq769x0<I2C>`
   escape hatch, and the same measurement API surface forwarded.
2. Read path: for an N-byte register read the wire carries 2N bytes
   interleaved `(data, crc)`; verify each with the extracted seed
   construction; first failure returns `Error::Crc { byte_index }`.
   Extend the error enum accordingly.
3. Write path: append computed CRC byte after each data byte in the
   transaction buffer; multi-byte writes interleave per datasheet.
4. Enabling: CRC mode is active when SYS_CTRL1 bit6 (`CTRL1_CRC_EN` —
   check whether this constant exists; add if missing) is set. Provide
   `pub fn enable_crc_mode(&mut self) -> Result<(), Error>` performing the
   SYS_CTRL1 update — **note the chicken-and-egg**: the write that enables
   CRC is itself still uncrc'd; document.
5. Do NOT change the default constructor behavior — CRC remains opt-in
   per board integration.

**Tests** (mock-I2C scripted transactions):
- `crc_read_rejects_corrupted_byte` — flip bit in second data byte's CRC
  → `Error::Crc{byte_index: 1}`.
- `crc_read_accepts_valid_sequence` — full 2-byte BAT read with correct
  CRCs → Ok and correct decode.
- `crc_write_appends_correct_byte` — write transaction byte-exactness.
- `crc_disabled_passes_through` — plain driver ignores CRC bytes
  entirely (documents non-CRC behavior unchanged).

**Gate**: `cargo test -p bms-afe-bq769x0` green, commit.

#### 14b — Protection configuration write path `[x]` — done (configure_protections, validated threshold tables, write_trip_thresholds)

**Reference extraction first**: PROTECT1/2/3 bit layouts from the
IvanLi-CN source (its register docs are datasheet-transcribed):

- PROTECT1: RSNS bit, OCD delay bits, OCD threshold bits — extract positions
- PROTECT2: OV delay bits, UV delay bits, OV/UV disable — extract positions
- PROTECT3: SCD delay bits, SCD threshold bits — extract positions

Record the extracted tables verbatim as comments in the source next to
the encoder (facts/register meanings, license-safe).

**Implementation**:

1. Enums with explicit discriminants matching hardware encodings:
   ```rust
   pub enum OvDelay { S1 = 0b00, S2 = 0b01, /* extract full set */ }
   pub enum UvDelay { /* .. */ }
   pub enum OcdThreshold { Mv8 = 0, /* extract — note RSNS doubles scale */ }
   pub enum ScdThreshold { /* .. */ }
   ```
   Each enum gets `fn bits(self) -> u8` and exhaustive unit tests.
2. `pub struct ProtectionConfig` fields: ov/uv delay+enable, ocd/scd
   threshold+delay+enable, `rsns_high_gain: bool`. Document the design
   intent: the core engine is the primary protection authority; these
   hardware comparators are the independent backstop — configure them
   slightly wider than software thresholds (document suggested margins:
   OV hardware = software + 50 mV, delays one step longer) so software
   acts first in normal operation.
3. `pub fn encode_protect_registers(cfg) -> [u8; 3]` pure function +
   `pub fn write_protection_config(&mut self, cfg) -> Result` writing
   PROTECT1/2/3 then calling existing `write_trip_thresholds`.
4. `pub fn readback_protection_config(&mut self) -> Result<ProtectionConfig>`
   — decode inverse for verification; `write_protection_config_verified`
   composes them.

**Tests**:
- `protect1_bit_layout` / `protect2_bit_layout` / `protect3_bit_layout` —
  table-driven against extracted encodings.
- `protection_config_roundtrip` — encode→decode identity over the full
  enum product (small enough for exhaustive loop).
- `write_protection_verified_detects_mismatch` — mock corruption.

**Gate**: tests green, commit.

#### 14c — Coulomb counter integration `[x]` — done (cc conversion with hand-verified 3600 denominator)

**Reference extraction first**: CC LSB size in µV and the conversion
period (250 ms nominal) from IvanLi-CN register docs; CC is a signed
integrating register read-and-reset on read — verify read-reset semantics,
it affects integration correctness fundamentally.

**Implementation**:

1. Constant `pub const CC_LSB_UV_X100: u32 = 844;` (8.44 µV × 100 —
   verify) and `pub const CC_PERIOD_US: u32 = 250_000`.
2. ```rust
   /// Converts one CC sample pair into signed microamp-hours.
   /// count: signed 16-bit CC value. sense_uohm: shunt in micro-ohms.
   /// Math: uV = count * CC_LSB_UV/100; uAh = uV/R * period_hours
   ///     = count * 8.44e-6 V / (sense*1e-6)ohm * (0.25/3600)h * 1e6 uA/A
   /// Implement in i64; document overflow bounds (abs count 32767 *
   /// 8.44 µV = 276 mV max — fine for i64 regardless).
   pub fn cc_to_microamp_hours(count: i16, sense_uohm: u32) -> i64
   ```
   Guard division-by-zero: `sense_uohm == 0` returns 0 with a
   debug_assert (config error, not runtime data).
3. `pub fn read_cc_microamp_hours(&mut self, sense_uohm) -> Result<i64>`
   composing the register read + conversion; document the read-reset
   race: a conversion completing between hi/lo byte reads can tear the
   value — read both bytes in one I2C transaction (the device snapshot-
   locks on first byte — verify in reference) so tearing does not occur.
4. Core wiring note (no core change in this item): acquisition layer may
   feed CC-derived uAh into the estimator as a cross-check channel in a
   future item; record the interface expectation in a module doc comment.

**Tests**: `cc_conversion_known_values` — table: count 1000, 1000 uohm →
expected uAh computed by hand in the test comment; negative counts;
zero-guard behavior.

**Gate**: tests green, commit.

#### 14d — Variant initialization sequencing `[x]` — done (variant init, calibration re-read per cycle)

**Implementation**:

1. Verify how variants are currently modeled (`Bq769x0Variant` or similar
   — read the existing enum first) and extend with:
   `pub fn cells_per_variant(v) -> usize` (920:5, 930:10, 940:15) and
   `pub fn cellbal_registers(v) -> u8` (1/2/3).
2. ```rust
   pub fn init_variant(&mut self) -> Result<(), Error>
   ```
   Sequence: (a) read SYS_STAT, clear any latched XREADY/alert bits by
   writing them back (per reference init pattern — extract exact
   clear-on-write semantics); (b) verify CELLBAL registers beyond the
   variant's count are zero/unused; (c) write protection config with
   hardware comparators disarmed-but-configured per item 14b default —
   decide and document whether init leaves protections enabled or
   host-controlled; (d) enable CC continuous conversion via CC_CFG if
   that's what the bit does — verify against reference; (e) FET state:
   document power-on default and whether init asserts host control.
3. Strictly document every step's datasheet/reference provenance inline;
   anything uncertain gets `// VALIDATE:` comment and is listed in the
   5x-f risk note.

**Tests**: `init_sequence_per_variant` — mock expects exact transaction
script per variant; `init_rejects_unexpected_status` — device reporting
stuck XREADY after clear attempt → error.

**Gate**: full `./scripts/verify.sh`, commit, update section 8 table row.

### Item 15 — Real STM32G474 acquisition wiring `[x] compilable parts` — pinout confirmation (15a) still user-blocking

Completed: `firmware/board.rs` pin-table separation with documented default
pin assignments. All pin assignments are **assumptions pending user
confirmation**.

#### 15a — Pinout confirmation `[user]` — BLOCKING

The proposed default pin table lives in `firmware/board.rs`:

| Function | Proposed pin | Notes |
|---|---|---|
| Status LED | PA5 | Nucleo user LED |
| FDCAN1 TX/RX | PA12/PA11 | 500 kbit/s, extended frames |
| Contactor negative drive | PB0 | low-side driver enable |
| Contactor precharge drive | PB1 | precharge resistor path |
| AFE SPI | SPI1 PA5-PA7 | **known conflict: PA5 is also the LED — production board moves LED or remaps SPI** |
| AFE chip select | PA4 | isoSPI bridge or direct SPI |
| Current sense | ADC1_IN1 (PA0) | ratiometric Hall 0.5–4.5 V |
| Pack voltage divider | ADC1_IN2 (PA1) | ratio TBD by hardware |
| Link voltage divider | ADC1_IN3 (PA2) | ratio TBD by hardware |
| HVIL input | PB12 | digital loop status |
| Isolation monitor | PB13 | digital fault output of IMD |
| Contactor aux feedback | PB14/PB15/PA8 | negative/precharge/main aux contacts |
| Charger detect / wake | TBD | not yet assigned |

(the authoritative copy of this table lives in `firmware/board.rs`; keep
the two in sync when pins change)

**Resolution steps once the user answers**:

1. Rewrite the board.rs pin table to the real assignments, resolving the
   PA5 LED/SPI note and assigning charger-detect.
2. Assign contactor PWM timer channels for pull-in/hold: pick TIM channels
   whose pins do not collide with the table — STM32G474 timer-pin muxing
   means the candidate pins depend on the final table; cross-check against
   the STM32G474 datasheet AF tables (document acquisition, section 6).
3. Update `BoardPins` struct fields to match; compile check on target.
4. Record the confirmation date/source in board.rs header comment so the
   assumption-audit in item 18 can distinguish confirmed from assumed pins.

**Everything below in item 15 proceeds behind
`feature = "simulated-hardware"` so host compile checks stay meaningful
regardless of the pinout answer.**

#### 15b — SPI AFE integration `[x] compilable` — compilable now, validation needs hw

**Micro-steps in order**:

1. In `main.rs` peripheral setup: construct SPI1 with the board pins —
   `embassy_stm32::spi::Spi::new_blocking(p.SPI1, pins..., config)`. Config:
   mode 3 or 0 per AFE datasheet requirement — **extract from
   adbms6830b.pdf: `pdftotext -layout docs/adbms6830b.pdf - | grep -n -i
   -B2 -A8 "CPHA\|CPOL\|SPI mode"`** — record the required mode as a
   constant with citation. Clock: extract the 6830's maximum SPI clock;
   the 6822 isoSPI transceiver is transparent but note its presence in a
   comment.
2. Ownership decision (implement the simple one): the AFE driver struct
   owns the `Spi` object directly — the chain is a single bus master use,
   no sharing needed. Move it into `acquisition_task` at spawn via the
   task parameter (embassy task params are passed at spawn in main).
3. Replace the placeholder frame assembly in `acquisition_task` with the
   real sequence, in this exact order per tick:
   a. `wakeup_chain` if first tick after boot or after an idle gap >
      `IDLE_TIMEOUT_US` (track last-transaction timestamp).
   b. Broadcast conversion start (ADCV with correct RD/CONT bits for
      single-shot redundant-capable conversion — constants validated).
   c. `Timer::after_micros(ADC_CONVERSION_TIME_US)` — blocking wait is
      fine in Embassy since the timer yields.
   d. Read all six cell groups (or RDCVALL if validated — check what the
      existing chain read already uses and reuse it).
   e. On fault-injection-free decode failure: increment a comm-error
      counter; 3 consecutive failures → set frame validity flags so core
      raises `AfeCommunication` — verify what the frame contract expects
      for invalid data (`valid` bitmask or similar in the hal frame) and
      use it exactly.
   f. Populate `MeasurementFrame` cells + pack voltage; leave temperature
      slots for 13c wiring, currents for 15c.
4. `feature = "simulated-hardware"` Cargo feature on the firmware crate:
   when enabled, acquisition uses the existing placeholder path. Host
   `cargo check` compiles with it; target builds default to real. Add the
   feature to `firmware/stm32g474/Cargo.toml` and document in README.
5. isoSPI transceiver note: if the design routes through an ADBMS6822
   (open question 4), the host SPI sequence is unchanged (transparent
   bridge) but the transceiver needs its own config — extract XCVRMD
   resistor-strapping facts from docs/adbms6821-adbms6822.pdf and record
   as board hardware notes, not firmware code.

**Verification**: `cargo check` both feature configurations; logic-analyzer
capture steps go into the board validation checklist (17c row already
planned).

#### 15c — ADC analog channels + plausibility cross-check `[x]`

1. `board.rs` constants block:
   ```rust
   pub const CURRENT_ZERO_MV: u32 = 2500;   // ratiometric Hall midpoint — calibrate at runtime
   pub const CURRENT_MV_PER_AMP: u32 = 20;  // sensor-dependent — USER must confirm sensor part number
   pub const PACK_DIVIDER_RATIO_X1000: u32 = /* e.g. 33_000 for 33:1 — TBD by hardware */;
   pub const LINK_DIVIDER_RATIO_X1000: u32 = /* TBD */;
   ```
2. ADC setup: embassy ADC1 with three channels sampled in sequence each
   acquisition tick; blocking-mode ADC reads are acceptable at BMS rates
   (document sampling-time choice vs input impedance — HV dividers are
   high-impedance and need max sampling time; record the choice).
3. Scaling math in a pure function placed in a new
   `firmware/stm32g474/src/firmware/scaling.rs` so it is host-testable
   (the firmware crate compiles for host? — check: if not, put the pure
   scaling math in `crates/bms-hal` or a new tiny `crates/bms-scaling` so
   `cargo test` covers it; **prefer the hal crate** since it is already a
   workspace dependency):
   ```rust
   pub fn hall_current_ma(adc_mv: u32, zero_mv: u32, mv_per_amp: u32) -> i32
   pub fn divider_mv(adc_mv: u32, ratio_x1000: u32) -> i32
   ```
   Tests: `hall_current_bipolar_around_zero`, `divider_scales_exact_ratio`,
   saturation behavior at rail voltages.
4. Runtime zero calibration: first 500 ms after boot with contactors
   confirmed open (zero current guaranteed) averages the current channel
   into a runtime zero offset; store in RAM only (NVM storage of zero
   calibration is a future refinement — note it).
5. **Core plausibility cross-check** (this part is core, not firmware):
   in engine.rs measurement validation path, add
   `sum_vs_pack_divergence_mv` computation: `|sum(cells) - pack_voltage|`
   over a configurable threshold (default 2% of nominal, added to
   ProtectionConfig as `pack_sum_divergence_percent: u32` with default)
   persisting past the measurement-invalid debounce →
   `FaultKind::MeasurementInvalid`. Verify MeasurementInvalid is the right
   kind vs adding a dedicated `PackVoltageMismatch` — **decision rule**:
   if the existing kind already carries a describe() string that fits,
   reuse; otherwise add a new variant + DTC code 0x11 and update the
   describe table. Test: `engine_flags_implausible_pack_sum_divergence`
   — sim rig with cell-sum 10% below pack reading → fault latched.

#### 15d — Digital inputs `[x] compilable`

1. `board.rs` input pin constructors for HVIL (PB12), isolation fault
   (PB13), contactor aux (PB14/PB15/PA8) using embassy `Input` with
   documented pull configuration: HVIL loop = pull-up (loop closure pulls
   low — typical) or per actual hardware; **mark each pull choice as
   assumption until 15a resolves**.
2. Acquisition task reads each tick into the frame: `hvil_closed`,
   isolation fields per the hal frame definition (read the hal frame
   struct first and map exactly).
3. Debounce: HVIL/isolation are wired straight into the engine — check
   whether core already debounces digital inputs through the fault
   manager's debounce logic (it should: HVIL/isolation are fault kinds
   with debounce); if yes, firmware passes raw levels every tick and
   documents that debouncing is a core responsibility.
4. Contactor aux feedback: sampled into `ContactorFeedback` and passed to
   the sequencer — check the existing contactor task: it already consumes
   feedback for welded detection; wire the real pins in place of the
   placeholder reads.

**Gate for item 15 overall**: target check+release build green with and
without `simulated-hardware`; README hardware-validation notes updated.

### Item 16 — STM32 system services `[x] compilable parts` — stop-mode PAC entry remains [hw]

Completed: multi-task watchdog (5 bits: acquisition/protection/contactor/
can_tx/can_rx, IWDG fed only when all check in within the window), CAN
command decode into the engine channel, schedule-driven telemetry TX,
coil pull-in/hold PWM state machine, `FlashNvm` flash module over the last
two flash pages, defmt + defmt-rtt wired.

#### 16a — Persistence task wiring `[x]` — half session, compilable

**Current state**: `persistence_task` in main.rs is a stub 60 s loop with
a NOTE comment — flash peripheral hand-off is not wired.

**Micro-steps in order**:

1. Pass `p.FLASH` into the task at spawn time (embassy task parameters —
   follow how other peripherals are already passed; if the flash type is
   not `'static`-safe to move, use the documented embassy pattern of
   constructing the flash driver inside the task from the moved peripheral
   object).
2. Construct `FlashNvm` inside the task body; verify the existing module's
   page-address constants against the STM32G474RE flash layout: 512 KiB,
   2 KiB pages (bank mode dependent — **extract exact page size and dual-
   bank behavior from the STM32G474 reference manual, document acquisition
   in section 6; if dual-bank 128-page mode: slots are the last page of
   each bank or the final two pages of the linear space — decide and
   document**). Constants must live in board.rs as `NVM_SLOT_A_ADDR`/
   `NVM_SLOT_B_ADDR` with a static assert they are page-aligned and inside
   flash.
3. Dirty signaling: the engine task and persistence task are separate
   Embassy tasks — add `static PERSIST_DIRTY: Signal<CriticalSectionRawMutex,
   ()> = Signal::new();` (embassy sync primitives already in use — check
   imports and follow existing patterns). Engine task calls
   `PERSIST_DIRTY.signal(())` when `output.persistence_dirty` is observed.
4. Persistence task loop:
   ```
   loop {
       PERSIST_DIRTY.wait().await  OR  60 s timeout, whichever first
       if engine-shared-state dirty or timeout-and-dirty:
           generation += 1
           record = encode_record(engine.export_persistent_state(generation))
           FlashNvm::write_slot(record)   // erase-then-write, alternating slots
   }
   ```
   Shared engine access across tasks: document the chosen mechanism —
   simplest correct: the engine task itself performs the write hand-off
   by sending the encoded 32-byte record through a `Channel` (embassy
   `Channel` with capacity 2, `TrySend` drop-oldest policy is fine — a
   newer dirty event will retrigger). Prefer the channel design over
   shared mutable state.
5. Fault-latch bypass: freeze-frame-relevant events must persist without
   waiting for throttle — the channel send already implies immediacy;
   document that the 60 s throttle applies only to the periodic
   SoC-drift write, not event writes. Implement throttle as: after any
   write, ignore timeout-triggered writes for 60 s but never ignore
   channel messages.
6. Boot path: before the first engine tick in the engine task:
   `FlashNvm::read_latest()` → `select_newest` on both slots → if Some,
   `engine.import_persistent_state()` and defmt-info "restored generation
   {} soc {:?}" else defmt-info "no valid persistent state, cold start".
   **Ordering constraint**: flash must be readable before engine start —
   construct the boot-read FlashNvm in main before spawning tasks (read
   is safe pre-spawn), pass the decoded `Option<PersistentState>` into
   the engine task as a parameter instead of sharing the flash object.
   Then the write path owns flash exclusively afterward.
7. Erase-count instrumentation: `static NVM_WRITE_COUNT: AtomicU32`;
   increment per write; defmt the value at boot (read-back is RAM-only —
   true wear analysis needs it persisted, which would itself cost wear;
   document the deliberate decision not to persist it in this iteration).

**Verification**: `cargo check` + `cargo build --release` on target; no
NOTE/todo stubs remaining in the persistence path — grep the file.
Sim-side logic already covered by `crates/bms-sim` NVM tests; no new host
tests needed. Commit.

#### 16b — Sleep/wake implementation `[x] core + stop-mode entry` — partially [hw-validatable only]

1. **Core-side verification first** (pure software, do in this item):
   confirm the DeepSleep transition table — read engine.rs DeepSleep
   handling (line ~415) and write missing tests:
   - `engine_wakes_from_deep_sleep_on_enable_command` — RequestSleep →
     DeepSleep → RequestEnable → back through precharge into operational.
   - `engine_ignores_charge_request_in_deep_sleep` or documents accepted
     wake sources — decide the intended policy: valid wake commands are
     RequestEnable and RequestCharge (charger detect); anything else is
     ignored. Encode the decision as tests either way.
   - `engine_zeroes_limits_and_opens_contactors_before_sleep` — the
     sleep transition must sequence contactors open first; if it doesn't,
     fix it (this is a safety property: never sleep with contactors
     closed under load).
2. **AFE chain sleep**: extract from adbms6830b.pdf how the chain enters
   sleep — likely automatic after `IDLE_TIMEOUT_US` with no valid
   commands; if an explicit sleep command exists, use it.
   ```
   pdftotext -layout docs/adbms6830b.pdf - | grep -n -i -B2 -A8 "sleep"
   ```
   Implement `pub fn prepare_chain_sleep()` in the driver if an explicit
   sequence exists; otherwise acquisition simply stops transacting —
   document which.
3. **Firmware entry sequence** (new `sleep_task` or engine-task branch —
   decide by reading how state is currently observed; prefer engine task
   watching `PackState::DeepSleep`):
   a. Confirm contactors open (wait for sequencer idle with timeout;
      failure → stay awake and raise fault — never force-sleep with
      welded hardware live).
   b. Transmit final CAN shutdown frame (fast frame with state=DeepSleep)
      then put FDCAN into sleep/standby mode.
   c. Stop AFE transactions; if explicit chain sleep command exists, send.
   d. Reconfigure wake sources before stopping clocks: charger-detect pin
      as EXTI wake, FDCAN RX pin wake if supported in the target stop mode
      — **STM32G474 reference manual needed: which stop mode retains
      FDCAN wake; STOP2 vs STOP1 vs Standby trade-off (SRAM retention,
      wake latency, consumption)**. Record the chosen mode + rationale in
      board.rs comments.
   e. Enter the stop mode via embassy/rcc or direct PAC register writes
      where embassy lacks coverage — minimize `unsafe`; if PAC writes are
      needed, isolate them in one small function with a safety comment.
4. **Wake path**: on wake interrupt: restore clocks (embassy re-init or
   HAL resume pattern — check what embassy-stm32 supports for stop-mode
   resume; if nothing, document manual re-init ordering), re-init
   peripherals in the same order as boot, wake AFE chain (`wakeup_chain`),
   engine receives the wake command, acquisition resumes.
5. Wake latency budget documentation: target < 100 ms from charger-detect
   assertion to first protection-capable measurement tick; measure on
   hardware later (checklist row).

**Gate**: compile green both feature configurations; tests for the core
parts; commit. Hardware validation deferred to checklist.

#### 16c — Charger detect input `[x] compilable parts` — small, pinout-dependent piece marked

1. `BmsCommand::RequestCharge` already exists in state.rs — no core
   command work needed. Verify the engine actually acts on it (read the
   command handling around engine.rs:380 — if RequestCharge has no
   effect outside DeepSleep/Idle states, document behavior; add test
   `engine_request_charge_enters_charging_when_idle`).
2. Firmware: digital input pin (assignment pending 15a — use a
   documented placeholder constant `CHARGER_DETECT_PIN` in board.rs so
   the logic is complete and only the pin number changes later).
3. Debounce in firmware: require 100 ms stable assertion before issuing
   the command (simple counter in the acquisition or a dedicated small
   task — prefer folding into acquisition tick to avoid task proliferation;
   note that acquisition ticks at 100 ms makes "3 consecutive reads"
   ≈ 300 ms — decide and document the actual tick rate first by reading
   the acquisition task's timer).
4. Edge case: charger-detect bouncing at connect/disconnect — debounce
   both edges symmetrically; only the debounced level generates commands.
5. Deassertion behavior: loss of charger-detect while charging →
   `BmsCommand::RequestShutdown`? **Decision needed — document the
   policy**: safest is: charging continues only while either detect is
   asserted or explicit CAN charge command is active; loss of both →
   controlled shutdown of the charge state. Encode as test
   `engine_charge_stops_when_detect_lost`.

**Gate**: compile + core tests green; commit.

### Item 17 — Validation tooling `[x]` — injection loop completion pending board

Completed: `scripts/verify.sh` (full gate + memory budgets + 72-combo
scenario sweep), probe-rs flashing docs in README, defmt wired
(defmt/defmt-rtt in Cargo.toml, `info` imported in firmware).

#### 17a — defmt trace coverage `[x]` — small, compilable

1. **Audit first**: `grep -n "defmt::\|info!\|warn!\|error!" firmware/stm32g474/src/main.rs` — catalog what is already traced. Current expectation: minimal or nothing beyond imports.
2. Add traces at exactly these points (log level in parentheses):
   - fault latch: code + FaultKind debug (error!)
   - state transition: from → to (info!)
   - freeze-frame capture: dtc code + frame index (info!)
   - persistence: boot restore result with generation (info!),
     each write with generation + slot (trace! or debug! — pick level by
     write frequency: periodic writes are per-minute, so info! is fine)
   - welded contactor detection (error!)
   - watchdog: task-bit timeout identification before bite — this one is
     tricky: IWDG bite resets without flush; document that the pre-bite
     log is best-effort and the bite cause is recoverable post-reset only
     via the reset-cause register (RCC CSR) — implement reset-cause readout
     at boot and defmt it (info!) — check embassy API for reset reason.
   - contactor coil transitions: pull-in start, hold-entry per contactor
     (debug!)
3. defmt encoding cost: use `{=u8}`/`{=u16}` specifiers for numerics to
   keep string-table small; audit after implementation with
   `cargo size` — memory budget in verify.sh must stay green.
4. README verification: confirm the RTT read commands (`probe-rs run`
   vs attach workflow) match what is actually implemented — update if the
   documented commands reference features not present.

**Verification**: target build green + memory budget green; commit.

#### 17b — HIL harness design + scaffold `[x]` — one session, no hardware needed for the scaffold

**Step 1 — design document** (`todos/hil-design.md`, working document):

Contents outline:
1. Architecture comparison table: (a) host PC + serial-CAN bridge
   (e.g. candle/slcan-class adapter) injecting frames to the real board,
   (b) second STM32 as scripted CAN peer, (c) loopback bench with real
   AFE hardware present. Recommend (a) for iteration speed + (c) for final
   validation.
2. Frame-replay format specification (this is the interface contract —
   specify exactly):

   ```
   # bms-hil replay format v1 — CSV, one frame per line
   # timestamp_ms, direction, can_id_hex, dlc, data_hex
   0,rx,1806E5F4,8,0000000000000000
   100,tx,100,8,...
   ```

   Semantics: `rx` = frames the BMS-under-test receives (host injects),
   `tx` = frames the BMS transmits (host captures and compares).
   Comparison rule: exact match on id+data within ±20 ms timing window,
   or documented tolerance per frame class.
3. Scenario-to-replay generation: reuse `crates/bms-sim` scenario
   definitions by instrumenting the sim loop to record both directions.
4. Sync/start contract: host sends a start sentinel; DUT's boot frames
   must appear within a bounded window.
5. Failure reporting: mismatch report format (expected vs actual with
   timestamps), exit codes for CI integration.

**Step 2 — sim-side recording support** (pure software, implement now):

1. `crates/bms-sim`: instrument the scenario runner to emit the CAN frame
   timeline. Check what the engine output already exposes per tick (frame
   schedule + encoded frames) — the recording is a transformation of what
   the sim already computes.
2. CLI: `bms record --scenario <name> --out frames.csv` writing the v1
   format; include a header comment line with format version.
3. Unit test: `record_format_roundtrip` — write then parse a small CSV,
   assert frame equality; parser lives in sim crate so the HIL tool can
   reuse it.

**Step 3 — host replay tool scaffold** (`scripts/hil/`):

1. `scripts/hil/replay.py` or a small Rust bin target — decide by
   dependencies: Python with python-can is the path of least resistance
   for slcan adapters; document the choice + install steps.
2. Scaffold scope: argument parsing, CSV loading via the shared format,
   adapter-open failure handling, dry-run mode (`--dry-run` prints the
   schedule without hardware). Real-time injection loop can be minimal
   for the scaffold — mark sections with TODO + link to design doc.
   (Implementation completing the injector can lag behind board bring-up.)
3. CI note: scaffold is excluded from verify.sh; a `--dry-run` smoke test
   may be added once stable.

**Gate**: CSV roundtrip test green in `cargo test`; commit design doc +
sim support + scaffold separately or as one commit.

#### 17c — Board validation checklist `[x]` — documentation, small

Create `todos/board-validation-checklist.md` with exactly this table
structure (item / method / equipment / acceptance criterion / status /
date / notes) and these rows:

| # | Item | Method summary | Acceptance criterion |
|---|---|---|---|
| 1 | Pinout confirmed against schematic | visual + continuity | every board.rs pin matches schematic net |
| 2 | AFE chain enumerated | logic analyzer on SPI | correct device count, valid PEC on all reads |
| 3 | Cell-sum vs pack-divider cross-check | bench supply + meter | divergence within 1% after calibration |
| 4 | Contactor feedback verified | manual actuation | aux state matches commanded state in all 8 combinations |
| 5 | Welded detection on bench | short aux contact across | welded DTC latches, contactor never re-closes |
| 6 | HVIL loop test | open the loop at each connector | HVIL fault within debounce window |
| 7 | Isolation monitor test | IMD test resistor | fault propagates, correct severity action |
| 8 | Precharge timing | scope on link voltage | reaches threshold within window, overlap timing per config |
| 9 | Pull-in/hold coil thermal | thermal camera / thermocouple | coil temp stable at hold duty over 30 min |
| 10 | Sleep/wake current | µA-meter | sleep draw within budget (set budget first) |
| 11 | NVM power-loss-during-write | power cycling rig ×100 cycles | newest valid generation always recovered |
| 12 | Watchdog bite | hang one task deliberately | reset within timeout window, reset-cause logged |
| 13 | CAN error recovery | bus-off injection | recovery without reset, frames resume |
| 14 | Thermal test at max balancing | all-cells balancing 30 min | temps within limits, no false faults |
| 15 | Charge end-to-end with real charger | Elcon or bench supply | taper detection, termination, no nuisance faults |

Plus a header noting: execution order roughly as listed, items 1-8 gate
first power-on with real cells, and every row gets dated evidence (scope
captures/photos) filed with the row.

### Item 18 — Final safety review and closeout `[x]` — execute last

**File targets**: review notes in `todos/safety-review.md` — create with
the section structure below and fill in evidence as each step completes.
Every claim in the review must carry a file:line citation or command
output paste; unverifiable claims are review findings, not notes.

**Step 1 — fault-path walk** (the core safety evidence):

For each of the 16 `FaultKind` variants (codes 0–15): CellOverVoltage,
CellUnderVoltage, PackOverVoltage, PackUnderVoltage, ChargeOverCurrent,
DischargeOverCurrent, Overtemperature, Undertemperature, CellImbalance,
MeasurementInvalid, AfeCommunication, HvilOpen, IsolationFault,
PrechargeTimeout, WeldedContactor, ContactorFault — trace and record the
five links with file:line citations:

1. detection: where raw measurements become a fault candidate (which file,
   which comparison)
2. debounce: which counter/window applies, configured values
3. severity action: staged/current-limit/open decision path
4. contactor response: exact sequencer behavior for this fault
5. recovery: clear conditions, hysteresis, latch persistence

Format per fault: five bullets with citations. Any fault where a link is
missing or wrong is a **finding** — findings get fixed before the review
closes, each with its own commit. Explicitly verify: faults detected only
in core (not sim-injected) have scenario coverage or a documented reason
they cannot be sim-tested.

**Step 2 — panic audit**:

```
grep -rn "unwrap()\|expect(\|panic!\|unreachable!\|todo!\|unimplemented!" \
  crates/ drivers/ --include="*.rs" | grep -v "#\[cfg(test)\]" | grep -v "tests.rs"
```

(adjust exclusion: test modules inside non-test files need manual review —
grep context around each hit). Every hit gets one of: justified in the
review notes with reasoning (e.g. infallible by construction with the
invariant stated), or replaced with error handling. Target: zero
unjustified hits. Firmware crate gets the same audit with awareness that
some embedded-hal patterns require unwrap-adjacent handling — document
each.

**Step 3 — unsafe audit**:

```
grep -rn "unsafe" crates/ drivers/ --include="*.rs" | grep -v test
grep -rn "unsafe" firmware/ --include="*.rs"
```

Target zero in core/drivers/hal. Firmware: isolate to embassy-mandated or
PAC-access points; each needs a `// SAFETY:` comment — grep that every
`unsafe` block has one within 3 lines above. Record final counts.

**Step 4 — license review table**:

| Reference | License | What was used | Notes |
|---|---|---|---|

Rows: bruinformula/mk11-bms-mcu (ADI official driver vendored),
PowerStat/LTC6802, IvanLi-CN/bq769x0-async-rs, ManchesterStingerMotorsports
g474-bms, karlding/elcon-charger-dbc, collin80/bms, LibreSolar,
vedderb/vesc_bms_fw, plus any reference consulted for items implemented
after this plan revision. Fill license column by checking each repo's
LICENSE file (fetch if needed). "What was used" must be one of: facts-only
(register meanings/command values — safe), behavioral reference (design
inspiration — safe), code-adjacent (requires license compatibility —
scrutinize). Known-safe initial state: all driver validation was
facts-only. Any GPL/copyleft contamination finding is a release blocker.

**Step 5 — README honesty pass**:

Every feature claim in README gets marked `[validated in simulation]` or
`[validated on hardware]` or `[unvalidated]`. Nothing hardware-validated
may appear without board-checklist evidence. Specifically audit: driver
"support" claims, timing claims, accuracy claims, "production-ready"
language — remove or qualify all of it.

**Step 6 — final numerical soak**:

1. `./scripts/verify.sh` full green.
2. Long-run soak: `cargo run --release -- run --scenario discharge
   --duration <longest supported>` and same for charge — check for:
   SoC monotonicity violations, estimator drift vs sim truth (the sim
   knows ground truth — expose it in verbose output if not already),
   fixed-point saturation warnings, throughput counter overflow behavior
   at high cycle counts (u32 mAh wraps at ~4.3M mAh·1000? compute the
   actual wrap point from the types used and document expected lifetime
   margin — if insufficient for pack lifetime, widen the type before
   closeout; this is a real finding class, check `accumulated_*_mah` type).
3. Record soak duration + final divergence numbers in the review notes.

**Step 7 — closeout**:

Update every checkbox in this plan to final state; update section 8 table;
write the final summary section at the top of safety-review.md with
go/no-go per subsystem; archive session notes into `todos/archive/` if
the todos directory has grown session scratch files.

---

## 5. Optional expansion items (post-first-iteration)

These are not required for the first working BMS but are natural follow-ons.
No work until items above close or the user reprioritizes.

### 5x-a — ADBMS2950 extended surface `[x]` (completed 2026-12-26)

**Status: implemented** in the restructured driver crate
(`commands/codec/config` modules, 22 tests). Delivered: V1-V10 redundant
voltage decode (`decode_voltage_groups` + `read_voltage_groups`), ADV/ADX
conversion encoders, AUX diagnostic channel decode (supplies, references,
die temperatures, oscillator monitor), field-level CFGA/CFGB encoders
including OC threshold/deglitch/output-mode/gain configuration with
`write_configuration` ordering CFGB before CFGA-OCEN per the datasheet
latching rule, RDOC overcurrent result decode, FLAG register decode with
coordinate-verified bit positions (RESERVED spans bits 7-6 in bytes 0/1),
STAT pin-readback decode, CLRFLAG/CLRO clear commands, and accumulator
averaging corrections (RDVBACC layout + scaling per Tables 44/45).
NTC-temperature support on this device is the ratiometric Vx measurement
path (VSx bits select VREF1P25 reference), not a separate GPIO-ADC
surface. Original expansion notes below for the record.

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

### 5x-c — EKF/2-RC estimation upgrade `[x]` — done 2026-12-26

Implemented and default-enabled: state [soc, v1, v2] with exact discrete
RC relaxation, Joseph-form covariance update, measurement through the
shared OCV table slope. Validated against a deliberately mismatched 2-RC
truth model: converges from +20% initial error to ~2% under dynamic load;
end-to-end sim comparison with 80mA sensor offset gives NMC 0.3% / LFP
1.3% RMSE versus 20.1% for legacy coulomb counting. Key documented
finding: noise tuning is load-bearing — overconfident process noise makes
the overpotential states absorb model error and bias soc (weakly
observable direction). Remaining future work: per-SoC/temperature
parameter tables identified from real pulse-test data (the structure is
in place; defaults are order-of-magnitude small-cell values).

**Temperature compensation (added later)**: the sim truth model gained
temperature-dependent resistance (exponential law, ~1.9x at 0 degC), and
the cold-transient experiment exposed a real estimation gap — error
pinned at ~5% indefinitely because online adaptation tracks R0 only
while the scaled diffusion resistances traded against SoC through weak
observability. Fixed with temperature-compensated parameter baselines
in the EKF (piecewise-linear law, deliberately different shape from the
truth law to keep validation honest): cold-settled error 6.7% -> 1.4%.
Identified resistance is normalized back to the 25 degC reference before
feeding adaptation so compensation and adaptation stay commensurable.

### 5x-d — UDS/ISO-TP diagnostic service `[x]` — done

DTC/freeze-frame model already designed for it. ~~Requires ISO 15765-2 and
ISO 14229 references (not acquired).~~ **Resolution**: the paywalled ISO
documents were not acquired; implementation instead extracted behavioral
facts (PCI frame formats, timing, service IDs, status-bit semantics) from
mature open implementations (`can-iso-tp`, `udsoncan`) — the same
reference-validation path used for the BQ769x0 driver. Delivered:

- `bms-core/src/isotp.rs`: no_std ISO-TP transport — SF/FF/CF/FC encode
  and decode, reassembly buffer, block-size/STmin flow control, receiver
  timeouts, sequence-error aborts.
- `bms-core/src/uds.rs`: UDS service server — DiagnosticSessionControl
  (0x10) with S3 timeout, ReadDataByIdentifier (0x22), ReadDTCInformation
  (0x19 subfunctions 01/02/0A), ClearDiagnosticInformation (0x14),
  TesterPresent (0x3E) with suppress-bit handling, ControlDTCSetting
  (0x85), negative-response-code generation.
- `bms-core/src/uds_backend.rs`: engine bridge mapping fault-manager
  state and the diagnostic log onto the ISO DTC status-byte model — with
  one real semantic discovery: in this fault model only permanent-latch
  faults enter the latched set, so the confirmed bit is occurrence-based
  (stored in the log), which matches ISO semantics better anyway.
- Firmware integration: standard-ID endpoint 0x7E0/0x7E8, diagnostic
  frames routed from CAN RX to the protection task (exclusive engine
  owner), ISO-TP poll pacing per measurement cycle with documented
  STmin-legality rationale, documented drop semantics for pipelining
  violations.
- 26 protocol unit tests plus engine-level integration tests: faults
  appearing through UDS readout with correct status bytes, and UDS
  clear-DTC clearing the engine log.

### 5x-e — Bootloader/OTA `[x]` — done

DieBieMS-Bootloader + stm32-uds-bootloader references extracted; the
latter's power-loss testing and boot-jump root-cause analysis shaped
the design directly. Delivered:

- **Flash layout** (`bms-core/src/flash_layout.rs`, single source of
  truth): bootloader 32 KiB / metadata page / application 468 KiB /
  NVM slots preserved outside the update erase range. Application
  relocated to 0x08009000 via crate-local memory.x; bootloader owns
  the first 8 pages and is never erased by any update path.
- **Power-loss ordering** validated against reference hardware tests:
  metadata erased before the application on download, magic written
  last in the metadata record, interrupted updates always recover to
  update mode.
- **Boot decision**: TAMP backup-register boot flag (contractual
  across soft resets, unlike SRAM) OR invalid image → update mode;
  no boot-delay window needed since a corrupted app can't validate
  anyway. One-shot flag semantics.
- **Boot jump** implements the reference's root-caused fix: MSP load
  and branch in one inline-asm block (the compiler epilogue stack
  read after MSP switch was the reference's multi-week bus fault),
  VTOR plus barriers, interrupts disabled.
- **Update pipeline**: UDS services 0x11/0x31/0x34/0x36/0x37 added to
  the server with default-refusing backend hooks; programming-session
  gating; the application treats session entry as reboot-into-update
  (boot flag + deferred reset after the positive response).
- **Bootloader binary** (firmware/stm32g474-bootloader): 27.8 KiB of
  the 32 KiB budget, doubleword-aligned flash staging, streaming CRC
  verification, verify-image routine writing metadata.
- **Host client** tools/update_client.py mirroring the pipeline over
  python-can/SocketCAN.
- Host validation: CRC vectors, metadata round-trips and invalidation
  cases, transfer-machine sequencing errors, full pipeline end-to-end
  over mock flash, default-refusal paths. Hardware validation of jump
  and flash behavior goes on the bench checklist — same status as the
  rest of the target-only surface.
- Latent bug fixed along the way: the application never configured a
  standard-ID CAN filter, so UDS requests at 0x7E0 would have been
  rejected by the FDCAN on hardware.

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
| ISO 15765-2 / ISO 14229 | not needed — 5x-d implemented from open references |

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
| # | Item | Effort | Blocks on | Status |
|---|---|---|---|---|
| 1 | Items 1-10 baseline through telemetry | done | — | **done** |
| 2 | Item 5b measured-capacity SoH | done | — | **done** |
| 3 | Item 11a host diagnostic CLI | done | — | **done** |
| 4 | Item 10b charger profile | done except real-DBC validation | Elcon docs | **done (risk accepted)** |
| 5 | Driver validation all families | done | datasheets | **done 2026-12-25** |
| 6 | Item 16 watchdog/CAN/coil/NVM scaffolding | done | — | **done** |
| 7 | Item 17 CI script/memory/probe-rs | done | — | **done** |
| 8 | Item 11b DTC broadcast | done | — | **done** |
| 9 | Item 12a/b/c LTC6802 chain/open-wire/readback | done | — | **done** |
| 10 | Item 13a/b/c/d ADBMS chain-order/wake/aux/PWM | done | — | **done** |
| 11 | Item 14a/b/c/d BQ CRC/protections/CC/init | done | — | **done (TI-PDF risk noted in 5x-f)** |
| 12 | Item 16a persistence task wiring | done | — | **done** |
| 13 | Item 16b sleep/wake core + 16c charger detect | done | — | **done** |
| 14 | Item 17a defmt coverage | done | — | **done** |
| 15 | Item 17b HIL design + scaffold | done | — | **done** |
| 16 | Item 17c board validation checklist | done | — | **done** |
| 17 | Item 15b/c/d acquisition wiring | done | 15a pinout for validation only | **done compilable, both feature cfgs gated** |
| 18 | Item 18 final safety review | done | — | **done (finding F1 fixed)** |
| 19 | Item 5x-a ADBMS2950 extended surface | done | — | **done 2026-12-26** |
| 20 | Item 16b firmware stop-mode entry | done | — | **done; STOP1 entry + EXTI wake arming in firmware/sleep.rs, bench validation on hardware remains** |
| 21 | **Item 15a pinout confirmation** | — | **USER INPUT REQUIRED** | **blocked on user** |
| 22 | Item 5x-b LTC6803 driver | — | user hardware question | **blocked on user** |
| 23 | Item 5x-f TI datasheet decision | — | user decision | **blocked on user** |
| 24a | Item 5x-c EKF estimation | done | — | **done 2026-12-26, default-enabled** |
| 24b | Item 5x-d UDS diagnostics | — | ~~blocked on documents~~ | **done** — open-reference validation path, no ISO purchase needed |
| 24c | Item 5x-e bootloader/OTA | — | — | **done** |
| 25 | Hardware validation rows 1-15 | — | physical board | **blocked on hardware** |

## 9. Open questions for the user

1. **Board pinout** (item 15a): what is the actual pin assignment? The
   draft table in `firmware/board.rs` carries the PA5 LED-vs-SPI conflict
   note plus unassigned charger-detect and contactor-PWM timer channels —
   all need real hardware input.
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
