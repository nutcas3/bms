#!/usr/bin/env python3
"""Prepares deployable firmware images and prints exact flash commands.

Two deployment paths exist, and this tool serves both:

1. probe-rs initial deployment: extracts the raw application binary
   from the ELF, computes the metadata record (magic + size + CRC32,
   matching bms-core/src/update.rs exactly), and writes both as binary
   files with the probe-rs download commands to flash them.

2. CAN update path: the raw application binary alone is the input to
   tools/update_client.py — metadata is written by the bootloader's
   verify routine in that path, never by the host.

The metadata layout must stay in sync with bms-core: magic, size,
crc32, version — little-endian u32 fields, 16 bytes total.

Usage: python3 tools/deploy_image.py [path-to-app-elf]
"""
import struct
import subprocess
import sys
import zlib
from pathlib import Path

FLASH_BASE = 0x08000000
METADATA_OFFSET = 0x08000   # bms_core::flash_layout::METADATA_OFFSET
APP_OFFSET = 0x09000        # bms_core::flash_layout::APP_OFFSET
IMAGE_MAGIC = 0xB051DA11    # bms_core::update::IMAGE_MAGIC


def find_objcopy():
    candidates = sorted(Path.home().glob(".rustup/toolchains/*/lib/rustlib/*/bin/llvm-objcopy"))
    if candidates:
        return str(candidates[-1])
    return "llvm-objcopy"  # hope it is on PATH


def main():
    root = Path(__file__).resolve().parent.parent
    elf = sys.argv[1] if len(sys.argv) > 1 else str(
        root / "target/thumbv7em-none-eabihf/release/bms-firmware-stm32g474")
    elf_path = Path(elf)
    if not elf_path.exists():
        sys.exit(f"application ELF not found: {elf} — build with: "
                 "cargo build -p bms-firmware-stm32g474 --target thumbv7em-none-eabihf --release")

    out_dir = root / "target/deploy"
    out_dir.mkdir(parents=True, exist_ok=True)
    app_bin = out_dir / "app.bin"
    meta_bin = out_dir / "metadata.bin"

    subprocess.run([find_objcopy(), "-O", "binary", str(elf_path), str(app_bin)], check=True)
    image = app_bin.read_bytes()
    crc = zlib.crc32(image)
    print(f"application: {len(image)} bytes, crc32 0x{crc:08x}")

    metadata = struct.pack("<IIII", IMAGE_MAGIC, len(image), crc, 1)
    meta_bin.write_bytes(metadata)

    print(f"\nwrote {app_bin} and {meta_bin}")
    print("\n--- initial deployment (probe-rs: bootloader ELF, then app and metadata binaries) ---")
    print(f"cargo flash --chip STM32G474RETx --elf "
          f"target/thumbv7em-none-eabihf/release/bms-bootloader-stm32g474")
    print(f"probe-rs download --chip STM32G474RETx --binary-format bin "
          f"--base-address 0x{FLASH_BASE + APP_OFFSET:08x} {app_bin}")
    print(f"probe-rs download --chip STM32G474RETx --binary-format bin "
          f"--base-address 0x{FLASH_BASE + METADATA_OFFSET:08x} {meta_bin}")
    print("\n--- subsequent updates (no probe needed) ---")
    print(f"python3 tools/update_client.py {app_bin}")


if __name__ == "__main__":
    main()
