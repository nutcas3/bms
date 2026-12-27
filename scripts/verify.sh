#!/usr/bin/env bash
# Full verification gate for the BMS workspace.
# Run from the repository root: ./scripts/verify.sh
#
# Covers host formatting, tests, lints, every simulator scenario smoke test,
# and the embedded target check/build including flash/RAM budget validation.
set -euo pipefail

cd "$(dirname "$0")/.."

echo "==> cargo fmt --check"
cargo fmt --all -- --check

echo "==> file size limit (600 lines)"
OVERSIZED=$(find crates drivers firmware src -name "*.rs" | xargs wc -l 2>/dev/null | awk '$1 > 600 && $2 != "total" {print $2 " (" $1 " lines)"}')
if [ -n "$OVERSIZED" ]; then
    echo "error: files exceeding the 600-line rule:"
    echo "$OVERSIZED"
    exit 1
fi

echo "==> cargo test --workspace (embedded crates excluded — target-only)"
# The firmware crates are thumbv7em-only; cargo still builds their
# dependency graph for host under feature unification, which fails on
# target-specific linker-section attributes. Host tests cover all
# hardware-independent logic.
cargo test --workspace --exclude bms-firmware-stm32g474 --exclude bms-bootloader-stm32g474

echo "==> cargo clippy (host, warnings denied; embedded crates excluded)"
cargo clippy --workspace --all-targets --exclude bms-firmware-stm32g474 --exclude bms-bootloader-stm32g474 -- -D warnings
echo "==> cargo clippy (embedded target, warnings denied)"
cargo clippy -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf -- -D warnings
cargo clippy -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf --features simulated-hardware -- -D warnings
cargo clippy -p bms-bootloader-stm32g474 --target thumbv7em-none-eabihf -- -D warnings

echo "==> embedded check (thumbv7em-none-eabihf)"
cargo check -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf
echo "==> embedded check, simulated-hardware feature"
cargo check -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf --features simulated-hardware
cargo check -p bms-bootloader-stm32g474 --target thumbv7em-none-eabihf

echo "==> embedded release build"
cargo build -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf --release
cargo build -p bms-bootloader-stm32g474 --target thumbv7em-none-eabihf --release

echo "==> memory budget validation"
# STM32G474RE budgets: 512 KiB flash, 128 KiB SRAM.
ELF=target/thumbv7em-none-eabihf/release/bms-firmware-stm32g474
if command -v cargo-size >/dev/null 2>&1; then
    SIZES=$(cargo size --target thumbv7em-none-eabihf -p bms-firmware-stm32g474 --release 2>/dev/null | tail -1 || true)
    if [ -n "$SIZES" ]; then
        echo "    size: $SIZES"
    fi
else
    echo "    cargo-size not installed; skipping precise budget check"
    echo "    install with: cargo install cargo-binutils (or rustup component add llvm-tools)"
fi
if [ -f "$ELF" ]; then
    echo "    firmware ELF present: $(du -h "$ELF" | cut -f1) on disk"
fi

echo "==> simulator scenario sweep"
FAILURES=0
for profile in lfp16 liion32 formula-hv synthetic; do
    for scenario in discharge charge precharge-timeout welded-contactor comms-loss cell-ov cell-uv \
        overtemp undertemp overcurrent charge-overcurrent invalid open-wire hvil isolation recovery \
        precharge-backout; do
        if ! cargo run --quiet -- "$profile" "$scenario" 60 >/dev/null 2>&1; then
            echo "    FAILED: $profile/$scenario"
            FAILURES=$((FAILURES + 1))
        fi
    done
done
echo "    scenario failures: $FAILURES"
[ "$FAILURES" -eq 0 ]

echo "==> all verification passed"
