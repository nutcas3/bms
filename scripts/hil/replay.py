#!/usr/bin/env python3
"""bms-hil replay tool — injects a v1 replay CSV at a BMS-under-test over
a slcan-class CAN adapter and compares the transmitted frames.

Design contract: todos/hil-design.md. Scaffold scope per plan item 17b:
argument parsing, CSV loading, adapter failure handling, dry-run mode.
The real-time injection loop is marked TODO pending board bring-up.

Dependencies: python-can (pip install python-can) plus the adapter's
backend (slcan is built into python-can for serial adapters).
"""
import argparse
import sys
import time


def load_timeline(path):
    """Parses the v1 CSV format. Keep semantics aligned with
    crates/bms-sim/src/record.rs::parse_frame_line — the formats must
    never drift."""
    frames = []
    with open(path) as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            fields = line.split(",")
            if len(fields) != 5:
                print(f"warn: skipping malformed line: {line}", file=sys.stderr)
                continue
            timestamp_ms = int(fields[0])
            direction = fields[1]
            can_id = int(fields[2], 16)
            dlc = int(fields[3])
            data = bytes.fromhex(fields[4])
            if dlc != 8 or len(data) != 8:
                print(f"warn: skipping non-8-byte line: {line}", file=sys.stderr)
                continue
            frames.append((timestamp_ms, direction, can_id, data))
    return frames


def main():
    parser = argparse.ArgumentParser(description="bms-hil replay tool")
    parser.add_argument("csv", help="replay timeline CSV (v1 format)")
    parser.add_argument("--channel", default="/dev/ttyUSB0", help="slcan serial device")
    parser.add_argument("--bitrate", type=int, default=500_000)
    parser.add_argument("--dry-run", action="store_true",
                        help="print the schedule without touching hardware")
    parser.add_argument("--window-ms", type=int, default=20,
                        help="timing comparison window, per design doc")
    args = parser.parse_args()

    frames = load_timeline(args.csv)
    if not frames:
        print("error: no frames loaded", file=sys.stderr)
        return 2
    rx = sum(1 for f in frames if f[1] == "rx")
    tx = sum(1 for f in frames if f[1] == "tx")
    print(f"loaded {len(frames)} frames ({rx} inject / {tx} expect), "
          f"span {frames[-1][0]} ms")

    if args.dry_run:
        for timestamp_ms, direction, can_id, data in frames[:40]:
            print(f"  t={timestamp_ms:>6} {direction} id={can_id:X} data={data.hex().upper()}")
        if len(frames) > 40:
            print(f"  ... {len(frames) - 40} more")
        print("dry run complete — no hardware touched")
        return 0

    try:
        import can
    except ImportError:
        print("error: python-can not installed — pip install python-can", file=sys.stderr)
        return 2

    try:
        bus = can.interface.Bus(
            bustype="slcan", channel=args.channel, bitrate=args.bitrate
        )
    except Exception as exc:  # adapter-open failure is an infrastructure error
        print(f"error: cannot open adapter {args.channel}: {exc}", file=sys.stderr)
        return 2

    # TODO(hil): real-time injection loop — see todos/hil-design.md sections
    # 4-5 for the sync contract and mismatch report format. Planned shape:
    #   start = time.monotonic()
    #   for each rx frame in timestamp order: sleep until due, bus.send
    #   concurrently capture all bus traffic into a timestamped list
    #   post-pass: match captured tx frames against expectations within
    #   the ±window, report MISMATCH/UNEXPECTED lines, exit 1 on mismatch
    print("error: injection loop not yet implemented — scaffold only, use --dry-run",
          file=sys.stderr)
    bus.shutdown()
    return 2


if __name__ == "__main__":
    sys.exit(main())
