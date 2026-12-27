# Modular Rust BMS Firmware Workspace

A hardware-independent, `no_std`-first battery management system (BMS) firmware workspace written in Rust.

The repository is structured so the safety and battery logic can be tested on a host machine, reused across multiple analog front-end (AFE) devices, and eventually integrated into a real STM32G474-based embedded controller.

> **Safety status:** this is an architecture and firmware-development baseline. It has not been validated on physical battery hardware and must not be used as a production safety system without hardware validation, board-specific review, and appropriate safety engineering.

## Workspace layout

```text
├── crates
│   ├── bms-hal      # no_std fixed-point types, measurement frames, hardware traits
│   ├── bms-core     # no_std pack configuration, state machine, protection, estimation, balancing
│   └── bms-sim      # host-only virtual pack, AFE, contactor, sensor, and scenario simulation
├── drivers
│   ├── bms-afe-ltc6802    # legacy LTC6802 codec and blocking SPI adapter
│   ├── bms-afe-adbms68xx  # ADBMS68xx/ADBMS6830-style codec and blocking SPI adapter
│   └── bms-afe-bq769x0    # TI BQ76920/30/40 codec and blocking I2C adapter
├── firmware
│   └── stm32g474          # Embassy no_std STM32G474 firmware composition skeleton
├── src/main.rs            # host simulator CSV CLI
└── todos/todo.md          # detailed research references and remaining-work plan
```

## Architecture

```text
┌──────────────────────────────────────────────┐
│ root host CLI / simulator                    │
└──────────────────────┬───────────────────────┘
                       │
┌──────────────────────▼───────────────────────┐
│ bms-sim                                      │
│ virtual pack, sensors, AFE behavior, faults  │
└──────────────────────┬───────────────────────┘
                       │
┌──────────────────────▼───────────────────────┐
│ bms-core                                     │
│ state machine, faults, precharge, SoC/SoP,   │
│ balancing, telemetry, charger model          │
└──────────────────────┬───────────────────────┘
                       │ depends only on
┌──────────────────────▼───────────────────────┐
│ bms-hal                                      │
│ portable types and hardware traits           │
└───────────┬──────────────────────┬───────────┘
            │                      │
┌───────────▼───────────┐  ┌───────▼────────────┐
│ AFE driver crates     │  │ firmware/stm32g474 │
└───────────────────────┘  └────────────────────┘
```

The important dependency rule is that `bms-core` does not depend on STM32, Embassy, a particular RTOS, or a particular AFE. Board and chip-specific code implements the traits in `bms-hal`.

## Current capabilities

- Fixed-point measurement types suitable for `no_std` firmware.
- Configurable pack profiles:
  - 16S LFP / nominal 48 V
  - 32S Li-ion EV-style pack
  - 7×16S NMC Formula Student-style high-voltage pack
  - small synthetic test pack
- Deterministic pack states:
  - `Init`
  - `SelfTest`
  - `Standby`
  - `Precharge`
  - `ActiveDischarge`
  - `Charging`
  - `FaultLatched`
  - `DeepSleep`
- Debounced protection evaluation for voltage, current, temperature, imbalance, measurement, communication, HVIL, isolation, precharge, and welded-contactor faults.
- Independent voltage trip/recovery hysteresis.
- Baseline precharge sequencing and welded-contactor detection.
- Kalman-filter state estimation (2-RC ECM extended Kalman filter, default-enabled): converges from wrong initial SoC in about a minute of dynamic driving where plain coulomb counting cannot, validated at ~0.3% (NMC) / ~1.5% (LFP) RMSE against a strictly richer truth model with sensor imperfections. Includes online internal-resistance identification feeding the filter, and current-weighted measurement noise for robustness against parameter aging.
- Coulomb counting, rest-OCV correction, capacity learning, and power-limit tapering (legacy estimator remains configurable).
- Passive balancing mask planning with per-segment and adjacency constraints.
- Deterministic telemetry frame encoding with DTC broadcast frames.
- UDS (ISO 14229) diagnostic server over ISO-TP (ISO 15765-2): session control, ReadDataByIdentifier, ReadDTCInformation, ClearDiagnosticInformation, TesterPresent, ControlDTCSetting — on the standard 0x7E0/0x7E8 endpoint.
- Firmware update pipeline: 32 KiB bootloader plus relocated application, UDS download services (0x34/0x36/0x37/0x31/0x11), power-loss-safe metadata ordering, CRC-verified boot decision, host update client in `tools/update_client.py`.
- Flash persistence of learned capacity/throughput with double-buffered generational slots.
- Independent watchdog with per-task check-in and reset-cause readout.
- STOP1 sleep-mode entry with wake-source arming (charger detect, CAN).
- Host simulator with injectable precharge, welded-contactor, communication-loss, overvoltage, and undervoltage scenarios; 2-RC cell model with thermal effects.
- AFE driver crates for LTC6802 (chain, open-wire detection), ADBMS68xx (cell/aux/PWM), ADBMS2950 pack monitor (V1-V10, overcurrent comparators, fault registers), and BQ769x0 (CRC transactions, protection config, coulomb counting).
- Real acquisition-path firmware wiring (SPI/AFE or feature-gated simulated fallback), both configurations gated in CI.
- Bit-exact HIL recording/replay tooling (`bms record`) sharing the production frame encoder.

## Important limitations

**Nothing here is hardware-validated yet.** The verification state is:
comprehensive host-side testing (unit, integration, scenario sweep,
transport-level update pipeline) plus compile-clean target builds. Per
the safety review in `todos/safety-review.md`, the verdict is *go for
bench bring-up* — the board validation checklist in
`todos/board-validation-checklist.md` gates first live power-on.

- AFE drivers are validated against datasheets and reference
  implementations, not physical silicon.
- Pin assignments are documented assumptions pending schematic
  confirmation (plan item 15a).
- The BQ769x0 driver's behavioral details rest on a datasheet-derived
  reference implementation rather than TI's own PDFs (plan item 5x-f).
- The simulator cell model, though now a 2-RC ECM, is not a substitute
  for measured cell data; EKF parameters are plausible defaults, not
  cell-specific characterizations.
- The Kalman filter compensates sensor offset drift but temperature
  dependence of cell parameters is not yet characterized.
- Bootloader jump/flash behavior is validated in design against the
  reference project's hardware testing but not yet on this board.

## Host quick start

Build and test the workspace:

```bash
cargo test --workspace
```

Run the simulator:

```bash
cargo run -- lfp16 discharge 200
```

CLI usage:

```text
cargo run -- [profile] [scenario] [steps]
```

Profiles:

- `lfp16` or `lfp`
- `liion32` or `liion`
- `formula-hv`, `formula`, or `hv`
- `synthetic` or `test`

Scenarios:

- `discharge` / `normal`
- `charge` / `balancing`
- `precharge-timeout`
- `welded-contactor` / `welded`
- `comms-loss` / `afe-loss`
- `cell-ov` / `overvoltage`
- `cell-uv` / `undervoltage`

Examples:

```bash
# Normal 16S LFP discharge
cargo run -- lfp16 discharge 200

# Synthetic charge/balancing run
cargo run -- synthetic charge 160

# Precharge failure behavior
cargo run -- synthetic precharge-timeout 180

# AFE communication-loss behavior
cargo run -- synthetic comms-loss 180
```

The CLI emits CSV rows with time, state, SoC, pack/link voltage, current, min/max cell voltage, fault bits, contactor outputs, balancing count, and charge/discharge current limits.

## Verification commands

Host checks:

```bash
cargo fmt --all -- --check
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

Embedded target setup:

```bash
rustup target add thumbv7em-none-eabihf
```

Embedded checks and build:

```bash
cargo check -p bms-core --target thumbv7em-none-eabihf
cargo check -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf
cargo build -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf
```

When working inside `firmware/stm32g474`, the local `.cargo/config.toml` already selects `thumbv7em-none-eabihf`:

```bash
cd firmware/stm32g474
cargo check
cargo build
```

## Flashing and debugging

The firmware uses a bootloader-plus-application layout: the bootloader
owns the first 32 KiB of flash and the application is linked at
0x08009000. **Both binaries must be flashed** — the application alone
does not boot, because nothing valid sits at the reset vector without
the bootloader. With `probe-rs`:

```bash
python3 tools/deploy_image.py   # prints the exact flash commands
```

which extracts the raw application binary, computes the metadata record
(magic + size + CRC32), and emits the three flash operations: bootloader
ELF, application binary at 0x08009000, metadata at 0x08008000. The
metadata step is not optional — without it the bootloader correctly
refuses to jump, because an image without provenance is
indistinguishable from a corrupted one. The boot
decision validates the application image by CRC on every reset and
falls back to update mode when validation fails, so a device with only
the bootloader flashed boots into update mode waiting for a download —
that is the recovery path, not a brick.

## Firmware updates over CAN

Once both binaries are deployed, subsequent updates go over the CAN bus
without a debug probe:

```bash
sudo ip link set can0 up type can bitrate 500000
python3 tools/update_client.py path/to/app-image.bin
```

The client enters the programming session (the running application
treats this as a reboot-into-bootloader request), erases only the flash
the image needs, transfers in flow-controlled blocks, verifies the CRC
on-device, and resets. Power-loss safety: the image metadata is erased
before the application region and its magic word written last after
verification, so an interrupted update always recovers to update mode
rather than booting a partial image. The raw binary image is the
application ELF passed through `objcopy -O binary` — it is already
linked at the correct offset.

This requires:

- a compatible debug probe for the initial deployment,
- `probe-rs` installed,
- an actual STM32G474RE board,
- correct wiring and power configuration.

The current pin assignments and peripheral setup are demonstration values, not a validated production board pinout.

## Firmware structure

The STM32G474 skeleton currently demonstrates:

- Embassy async executor tasks
- STM32G474 clock configuration from a 24 MHz HSE through the PLL
- FDCAN1 setup at 500 kbit/s on PA11/PA12
- fast acquisition task
- protection/core-engine task
- contactor output task
- CAN TX/RX tasks
- status LED task

Hardware integration still required:

- real SPI/isoSPI AFE wiring
- current-sensor input
- NTC/pack/link voltage measurement
- HVIL and isolation inputs
- contactor feedback
- watchdog servicing
- non-volatile storage
- charger-control output
- CAN command decoding
- sleep/wake behavior

## Development notes

- `bms-hal` and `bms-core` are `#![no_std]`.
- `bms-sim` and the root CLI are host-only `std` code.
- AFE drivers are `no_std` and use `embedded-hal` blocking traits.
- Keep hardware-specific constants out of the core. Pack topology, thresholds, telemetry IDs, and timing belong in configuration.
- Treat invalid measurements as fail-safe: disable balancing and prevent or terminate contactor closure.

## Reference and licensing policy

External open-source BMS projects are used as behavioral and architectural references, not as code to copy blindly. Some references are GPL, noncommercial, vendor-controlled, or otherwise license-restricted. Before copying implementation code or deriving close translations, review license compatibility and attribution requirements.

The research matrix and complete implementation roadmap are maintained in [`todos/todo.md`](todos/todo.md).

## Verification

Run the full gate (formatting, tests, clippy, embedded check/build, memory
budget, and a sweep of all 72 profile/scenario simulator combinations):

```sh
./scripts/verify.sh
```

## Flashing and debugging the STM32G474

Prerequisites:

```sh
cargo install probe-rs --features cli
rustup target add thumbv7em-none-eabihf
```

Build and flash over SWD (ST-Link or J-Link):

```sh
cargo build -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf --release
probe-rs run --chip STM32G474RE target/thumbv7em-none-eabihf/release/bms-firmware-stm32g474
```

`probe-rs run` flashes the ELF and streams defmt RTT logs (state transitions,
fault latches, CAN events) to the terminal. For a plain flash without log
streaming use `probe-rs download` instead of `probe-rs run`.

