# HIL harness design — working document

Status: design + software scaffold complete; hardware execution pending board bring-up.

## 1. Architecture comparison

| Approach | Iteration speed | Fidelity | Cost | Verdict |
|---|---|---|---|---|
| (a) host PC + slcan-class CAN adapter injecting frames at the real board | fast — Python tooling, no extra firmware | real MCU + real CAN timing, simulated cells | one adapter (~$30-100) | **recommended for iteration** |
| (b) second STM32 as scripted CAN peer | medium — peer firmware must be maintained | real bus both ends | one spare board | fallback if adapter tooling proves flaky |
| (c) loopback bench with real AFE hardware present | slow — physical cell simulation or real cells | full fidelity including AFE behavior | bench supply, cell simulator or sacrificial cells | **required for final validation** |

Decision: (a) for iteration, (c) before any real-pack connection. (b) only if (a) hits adapter-specific problems.

## 2. Frame-replay format v1 (interface contract)

```
# bms-hil replay format v1 — CSV, one frame per line
# timestamp_ms,direction,can_id_hex,dlc,data_hex
0,rx,1806E5F4,8,0000000000000000
100,tx,B000,8,...
```

Semantics:
- `rx` = frames the BMS-under-test **receives** (host injects onto the bus)
- `tx` = frames the BMS **transmits** (host captures and compares)
- timestamps are milliseconds from replay start
- can_id is hex without 0x prefix, extended frames implied for ids > 0x7FF
- dlc is always 8 in v1; data_hex is exactly 16 uppercase hex chars

Comparison rule: exact match on id+data within a ±20 ms timing window.
Exception: cell frames (0xB100+) carry live measurement data and compare
only id + structural bytes when the scenario involves analog noise;
tolerance documentation belongs in the per-scenario notes once real runs exist.

Producer: `bms record --scenario <name> --out frames.csv` — recordings are
bit-identical to production because firmware and recorder share
`bms_core::telemetry::encode_scheduled_frames`.
Parser: `bms_sim::parse_frame_line` — the HIL host tool reuses the format
definition; do not fork the parsing logic.

## 3. Scenario-to-replay generation

`crates/bms-sim/src/record.rs` drives the same `ScenarioStimulus` as the
scenario runner, recording injected commands as rx rows and every
scheduled frame as tx rows. The stimulus refactor means the recording
cannot drift from the scenario suite — they are the same code path.

## 4. Sync/start contract

Host powers/resets the DUT, then starts replay at the first rx frame.
The DUT's boot fast-frame must appear within 500 ms of power-on; absence
means boot failure, not a replay mismatch. The first tx row in any
recording is the boot-time fast frame, which anchors the clock.

## 5. Failure reporting

Mismatch report format (one per line, stderr):
```
MISMATCH t=1230ms id=B000 expected=DATA_HEX actual=DATA_HEX|MISSING
UNEXPECTED t=1250ms id=B040 data=...
```
Exit codes: 0 clean, 1 mismatches found, 2 adapter/setup failure — so CI
can distinguish infrastructure from behavioral failures.

## 6. Open items

- Real-time injection loop completion in scripts/hil/replay.py (currently scaffold + dry-run)
- Bus-off recovery test integration (checklist item 13)
- Cell-frame tolerance rules need real-run data before they can be written down honestly
