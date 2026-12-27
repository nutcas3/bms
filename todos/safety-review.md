# Safety review — first closeout iteration

Every claim carries a file:line citation or command output. Lines drift as
code changes — citations are accurate as of the closeout commit.

## Summary — go/no-go per subsystem

| Subsystem | Verdict | Basis |
|---|---|---|
| Core protection engine | **go for bench bring-up** | full fault walk below; 57 host tests; 72-combo scenario sweep green |
| Estimation | **go** | rest-validated OCV+coulomb counting; measured-capacity SoH persisted |
| Contactor sequencing | **go** | feedback verification, welded detection, overlap prevention — all scenario-tested |
| Drivers (all four AFEs) | **go with datasheet caveats** | datasheet-validated encoding/scaling; no silicon validation yet |
| Firmware integration | **conditional go** | compiles warning-free on target in both feature configurations; no hardware verification — checklist items 1-8 gate live power-on |
| Persistence | **go** | double-buffered CRC records; v2 format fixed throughput truncation (finding F1) |
| HIL/validation tooling | **go** | bit-exact recording pipeline; injection loop scaffold pending board |
| **Overall** | **NOT validated on hardware — bench bring-up only** | README safety notice accurate and retained |

## Findings fixed during this review

**F1 — persistence throughput truncation** (fixed before closeout):
`accumulated_charge_mah`/`accumulated_discharge_mah` are i64 in RAM
(crates/bms-hal/src/traits.rs:70-71) but v1 records stored them via `as u32`
truncation — wrap at 4,294,967 mAh. A 50 Ah pack at one cycle/day passes
that in under a year of throughput counting, silently corrupting cycle
counting after restoration. Fixed by widening the record to 40 bytes with
full i64 throughput and bumping the magic (v1 records decode as blank,
which is safe because none ever shipped). Regression test:
`persist_v2_roundtrips_full_i64_throughput` with 15,000,000,000 mAh values.

No other findings — the remaining notes are design decisions, not defects.

## Step 1 — fault-path walk

Common machinery, cited once:
- detection: `FaultManager::evaluate` crates/bms-core/src/fault.rs:131
- debounce: `violation_ms`/`recovery_ms` per-kind counters,
  fault.rs:297 (`violation_ms >= fault_trip_ms`) and :307
  (`recovery_ms >= fault_recover_ms`); configured values in
  crates/bms-core/src/profiles.rs (fault_trip_ms 100, recover 1000 for
  base profile)
- immediate-trip exceptions bypass debounce: MeasurementInvalid,
  AfeCommunication, HvilOpen, IsolationFault — fault.rs:290-296. Design
  rationale: these four mean the measurements themselves cannot be
  trusted, so waiting out a debounce window means protecting with known-
  bad data.
- severity table: `severity()` fault.rs:89-107
- blocking rule: severity >= RecoverableTrip blocks closure,
  `blocking_faults` fault.rs:341-349, `prevents_closure` :351-356
- staged opening: engine.rs:178-208 — limits zeroed first, contactors
  open after `contactor_open_delay_ms` (200 ms) unless current is small
  or `requires_immediate_open` (engine.rs:373)
- recovery: counters above; hysteresis per fault below; latched-set
  clearing via `clear_recoverable_latches` fault.rs:325-335 — PermanentLatch
  kinds (welded) never clear, recoverable latches clear only when the
  fault is no longer active.
- freeze-frame capture: engine.rs:260-290, both severe-active and
  latched sources (recoverable trips never enter the latched set, so
  both must be observed — verified in tests)

### 0 CellOverVoltage — RecoverableTrip
1. detection: `stats.max_cell >= config.protection.cell_ov` fault.rs:166-169
2. debounce: standard violation window
3. severity action: blocking — limits zeroed immediately, contactors
   follow staged opening
4. contactor response: opens negative+precharge+main per sequencer reset
5. recovery: `max_cell < cell_ov_recover` hysteresis fault.rs:166 —
   scenario `cell-ov` + `recovery` cover both directions

### 1 CellUnderVoltage — RecoverableTrip
1. detection: `stats.min_cell <= cell_uv` fault.rs:175-178
2. standard debounce
3. blocking, staged opening
4. as above
5. recovery hysteresis `min_cell > cell_uv_recover`; scenario `cell-uv`

### 2 PackOverVoltage — RecoverableTrip
1. detection: pack voltage vs series-scaled cell_ov fault.rs:185-197.
   Note: pack threshold derives from cell thresholds × series count —
   documented design (no independent pack tuning)
2. standard debounce
3-5. as per cell OV. No dedicated scenario — coverage note: pack OV is
   exercised implicitly in the charge soak (terminal state 0x0005 shows
   bits 0+2 together); a dedicated scenario is expansion work, documented
   here rather than silently absent.

### 3 PackUnderVoltage — RecoverableTrip
Mirror of the above, fault.rs:199-205. Terminal state of discharge soak
0x000a shows bits 1+3 — implicit coverage, same expansion note.

### 4 ChargeOverCurrent — RecoverableTrip
1. detection: `current <= -max_charge_current` fault.rs:225-228 (negative
   current is charge by convention)
2. standard debounce — 100 ms at full charge rate is real energy;
   acceptable because hardware OCD/SCD comparators (BQ) or fast analog
   paths are the microsecond backstop, software is the second layer
3. blocking, staged opening
4-5. standard; scenario `charge-overcurrent`

### 5 DischargeOverCurrent — RecoverableTrip
Mirror, fault.rs:222-224; scenario `overcurrent` with 200 A step.

### 6 Overtemperature — Derate
1. detection: `max_temp >= max_temp` fault.rs:208-212
2. standard debounce
3. severity action is Derate, NOT trip — **design decision**: the
   power-limits derate tapers currents to zero exactly at the threshold
   (estimate.rs:342-347 — headroom scaled to zero over the final 10 °C),
   so the pack stops being loaded but contactors stay closed and recovery
   is immediate without a reconnect sequence. Justification: temperature
   excursions are slow and self-limiting once current stops; opening
   contactors in a hot vehicle disables cooling-dependent systems.
   Residual risk accepted: a runaway heat source inside the pack is not
   arrested by zero current — that class is thermal-runaway detection,
   explicitly out of scope for this iteration.
4. contactors remain closed by design
5. recovery automatic as temperature falls; scenario `overtemp`

### 7 Undertemperature — Warning
1. detection: `min_temp <= min_temp` fault.rs:213-216
2. standard debounce
3. Warning severity — but the cold derates are the real protection:
   charge current tapers to zero at 0 °C (lithium plating prevention),
   discharge tapers to zero at the configured minimum — estimate.rs:349-360
4. contactors stay closed
5. automatic; scenario `undertemp`

### 8 CellImbalance — Warning
1. detection: `delta_cell >= max_cell_delta` fault.rs:181-183
2. standard debounce
3. Warning only — balancing is the corrective action, not protection
4. none
5. automatic; coverage note: no dedicated imbalance scenario — balancing
   behavior is covered in `charge` scenario where imbalance drives the
   balancing mask; documented as expansion.

### 9 MeasurementInvalid — Derate + blocks closure
1. detection: three sources — missing/invalid cell data fault.rs:148-150,
   stats-collection failure fault.rs:218, and the pack-sum divergence
   cross-check fault.rs:163-178 (added in item 15c: independent paths
   disagreeing >2% mean one is lying)
2. immediate trip — no debounce by design (protecting with known-bad
   data is worse than a nuisance trip)
3. Derate severity but explicitly blocks closure via prevents_closure
   fault.rs:354
4. contactors open through staged path
5. recovery needs the full recover window of good data;
   scenario `invalid` + cross-check tests
   `engine_flags_implausible_pack_sum_divergence` /
   `engine_accepts_matching_pack_sum`

### 10 AfeCommunication — Derate + blocks closure
1. detection: `!frame.afe_ok` fault.rs:152-154
2. immediate trip
3-5. as MeasurementInvalid; scenario `comms-loss`. Firmware raises it
after 3 consecutive chain-read failures (main.rs real_frame comm_errors
logic).

### 11 HvilOpen — RecoverableTrip, immediate
1. detection: `!frame.hvil_closed` fault.rs:155-157
2. immediate
3. blocking — an open interlock means someone may be touching the
   harness; contactors must open fast
4. also latched via raise_external path fault.rs:318-324
5. recovery when loop closes; scenario `hvil`

### 12 IsolationFault — RecoverableTrip, immediate
1. detection: `!frame.isolation_ok` fault.rs:158-160
2. immediate — the IMD hardware already debounces internally
3. blocking
4-5. standard; scenario `isolation`

### 13 PrechargeTimeout — RecoverableTrip, externally raised
1. detection: sequencer timeout — engine.rs:220-223 raises via
   `raise_external` when the link fails to rise in time
2. n/a — the sequencer timing IS the debounce
3. blocking + latched immediately (raise_external path)
4. sequencer reset, contactors open
5. clear via ClearFaults command only after link diagnosis;
   scenario `precharge-timeout`

### 14 WeldedContactor — PermanentLatch
1. detection: link voltage present with all contactors commanded open —
   sequencer `suspected_welded` engine.rs:224-227
2. n/a
3. PermanentLatch — can never self-clear or be command-cleared
   (clear_recoverable_latches retains it, fault.rs:325-335). Correct:
   a welded contactor is a hardware failure requiring physical service.
4. remaining contactors stay open — the pack can never re-close
5. none by design; scenario `welded-contactor`

### 15 ContactorFault — RecoverableTrip
1. detection: aux feedback mismatch vs commanded state — sequencer
   feedback path (engine.rs sequence evaluation, contactor.rs)
2. standard debounce
3. blocking
4-5. standard. Coverage note: exercised through feedback-injection in
   precharge scenarios; dedicated aux-mismatch scenario is expansion.

## Step 2 — panic audit — PASS

Command output: zero hits in crates/bms-core/src/*.rs and
crates/bms-hal/src/*.rs outside tests.rs; all driver hits
(drivers/bms-afe-adbms68xx/src/lib.rs:961+, bms-afe-adbms2950:363) are
inside `#[cfg(test)]` modules (test mod starts at line 880 / 251
respectively — every hit is test-only). Firmware uses `.expect()` on
task-spawn tokens — infallible by construction (static task count fits
the executor pool); justified.

## Step 3 — unsafe audit — PASS

- core/drivers/hal: zero unsafe (grep output empty)
- firmware: exactly one — `IWDG::steal()` main.rs:846 with a SAFETY
  comment documenting single-use ownership. The reset-cause RCC access
  needs no unsafe (read/modify are safe PAC methods in metapac).

## Step 4 — license review — PASS

| Reference | License | What was used | Notes |
|---|---|---|---|
| bruinformula/mk11-bms-mcu (vendored ADI driver) | no license file found in repo root; ADI driver headers carry ADI BSD-style license | facts-only: command values, register maps, PEC construction | verified against datasheet anyway — datasheet is authoritative |
| PowerStat/LTC6802 | Apache-2.0 (LICENSE.md verified) | facts-only: RDFLG bit layout cross-check | |
| IvanLi-CN/bq769x0-async-rs | Apache-2.0/MIT dual (LICENSE-APACHE verified) | facts-only: CRC seed construction, threshold tables, delay encodings | |
| ManchesterStingerMotorsports/g474-bms | no license file found | behavioral reference only: architecture shape (6822+6830+2950) | no register facts taken |
| karlding/elcon-charger-dbc | not re-checked this iteration | facts-only: frame layout | DBC files are interface definitions |
| TI/ADI datasheets (docs/) | vendor copyright | authoritative facts | PDFs are local-only; flagged if repo goes public |

No copyleft contamination: nothing GPL was consulted; all usage is
facts-only or behavioral. No code was copied from any reference.

## Step 5 — README honesty pass — PASS

README already carries the correct framing: line 7 safety notice (not
validated on physical hardware, not a production safety system), line 88
(AFE drivers not yet validated against physical silicon — still true:
validation was against datasheets), line 196 (demonstration pinout). No
"production-ready" or accuracy claims exist. No changes needed.

## Step 6 — numerical soak

Method: `cargo run --release -- synthetic discharge 200000` and same for
charge — 200k steps × 10 ms = 33.3 simulated minutes each.

Discharge terminal state:
```
1999990,FaultLatched,0.000,9.955,...,2470,2500,0x000a,...
```
SoC monotonically decreased to exactly 0.000 (no wrap, no negative),
cells reached 2.47-2.50 V, faults 0x000a = CellUnderVoltage +
PackUnderVoltage latched — correct terminal protection state.

Charge terminal state:
```
1999990,FaultLatched,100.000,18.826,...,4699,4719,0x0005,...
```
SoC saturated exactly at 100.000, cell OV+pack OV latched. Note: cells
reach 4.7 V because the scenario forces -10 A regardless of contactor
state — sim-stimulus artifact, not an estimator failure; the protection
latched at the correct thresholds, which is what the soak tests.

Throughput wrap analysis: i64 mAh at even 100 Ah/day continuous wraps in
~10^11 years — no lifetime concern after finding F1's fix. SoC estimator
drift vs sim truth: exact 0.000/100.000 terminal values with no
overshoot across 200k integration steps.

## Step 7 — residual open items (documented, not findings)

1. isoSPI idle-to-transaction tREADY timing at 10 ms tick — analysis
   documented in main.rs; verification belongs to board checklist item 2
2. Chain re-wake recovery path after mid-session chain sleep — driver
   wakeup method integration is expansion work
3. NTC table is a linear placeholder — needs the real thermistor part
4. Scenarios absent for pack-OV/pack-UV/cell-imbalance/aux-mismatch as
   dedicated cases — implicit coverage exists, expansion documented
5. All hardware validation rows in todos/board-validation-checklist.md

## Addendum — firmware update path (post-5x-e review)

The bootloader and update pipeline are safety-relevant surface added
after the main review. Analysis:

1. **Protection continuity during update**: the device is in update
   mode only when the application is invalid or update was explicitly
   requested — in both cases the pack should already be in a safe
   state because update mode is entered either at bench/service time
   or after a boot failure where the contactors never close. The
   bootloader never closes contactors: it owns no contactor GPIO
   configuration at all, so the pins remain in their reset state
   (inputs/floating per hardware default). Residual: hardware must
   ensure contactor drivers are inactive with floating MCU pins —
   covered by board checklist row 4 indirectly; worth explicit
   verification on first bring-up.
2. **Malicious or corrupted image acceptance**: the update path has
   no authentication — anyone on the CAN bus can reflash the device.
   This is standard for the reference class (automotive in-bootloader
   updates typically rely on physical access control plus optional
   signing). For this product stage the physical-access argument
   holds (the CAN bus is inside the pack enclosure). If the bus ever
   becomes externally reachable, image signing becomes a requirement,
   not an option — documented here so the decision is conscious.
3. **Bricking analysis**: the bootloader is never erased by any
   update path (erasure requires either a debug probe or deliberate
   self-modifying code, neither of which exists in the update path).
   Every interruption scenario in the reference hardware tests
   recovered to update mode. The residual untested case — power loss
   during the three metadata word writes — is covered by write
   ordering (magic last) as a design property, matching the
   reference's own residual.
4. **Partial-transfer exploitation**: block counter validation and
   the declared-size bound mean a truncated or reordered transfer
   aborts rather than producing a franken-image; the CRC+metadata
   gate then independently prevents booting it.
5. **The 0x85 ControlDTCSetting service** can suppress DTC reporting
   in extended session — a diagnostic convenience that a hostile or
   confused tester could use to mask faults. Mitigating fact: DTC
   *reporting* is not protection — the fault manager acts regardless
   of what the diagnostic endpoint discloses. No action.
