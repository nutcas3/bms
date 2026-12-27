#!/usr/bin/env python3
"""Host-side UDS firmware-update client for the BMS bootloader.

Mirrors the embedded pipeline exactly: programming session, download
request, block transfer, transfer exit, verify routine, reset. Uses
python-can over SocketCAN — the same host stack as the reference
bootloader project this protocol was validated against.

Usage:
    sudo ip link set can0 up type can bitrate 500000
    python3 tools/update_client.py path/to/firmware.bin [can0]

The firmware image must be a raw binary linked at the application
offset (0x08009000) — objcopy -O binary of the application ELF.
"""
import struct
import sys
import time
import zlib

try:
    import can
except ImportError:
    sys.exit("python-can required: pip install python-can")

RX_ID = 0x7E0  # tester -> bms
TX_ID = 0x7E8  # bms -> tester
# Must fit the embedded ISO-TP reassembly buffer: MAX_PAYLOAD (2048)
# minus the 2-byte service header. Larger blocks are refused with
# flow-control overflow at the first frame.
BLOCK_SIZE = 2046
APP_MAX = 468 * 1024  # bms_core::flash_layout::APP_SIZE — keep in sync


def iso_tp_send(bus, payload):
    """Minimal ISO-TP sender: single frame or multi-frame with flow
    control wait. Matches the embedded receiver's expectations."""
    if len(payload) <= 7:
        data = bytes([len(payload)]) + payload
        bus.send(can.Message(arbitration_id=RX_ID, data=data.ljust(8, b"\x00"),
                             is_extended_id=False))
        return
    # First frame: 6 bytes
    ff = struct.pack(">H", 0x1000 | len(payload)) + payload[:6]
    bus.send(can.Message(arbitration_id=RX_ID, data=ff, is_extended_id=False))
    # Wait for flow control
    msg = bus.recv(timeout=2.0)
    if msg is None or (msg.data[0] & 0xF0) != 0x30:
        raise RuntimeError("no flow control from device")
    sn = 1
    offset = 6
    while offset < len(payload):
        chunk = payload[offset:offset + 7]
        cf = bytes([0x20 | (sn & 0x0F)]) + chunk
        bus.send(can.Message(arbitration_id=RX_ID, data=cf.ljust(8, b"\x00"),
                             is_extended_id=False))
        sn = (sn + 1) & 0x0F
        offset += 7


def iso_tp_recv(bus, timeout=3.0):
    """Minimal ISO-TP receiver with flow control emission."""
    deadline = time.time() + timeout
    msg = bus.recv(timeout=timeout)
    if msg is None:
        raise RuntimeError("timeout waiting for response")
    pci = msg.data[0] & 0xF0
    if pci == 0x00:
        return bytes(msg.data[1:1 + msg.data[0]])
    if pci != 0x10:
        raise RuntimeError(f"unexpected PCI {msg.data[0]:02x}")
    total = ((msg.data[0] & 0x0F) << 8) | msg.data[1]
    payload = bytearray(msg.data[2:8])
    # Send flow control: continue, no block limit, STmin 0
    bus.send(can.Message(arbitration_id=RX_ID, data=bytes([0x30, 0, 0]) + b"\x00" * 5,
                         is_extended_id=False))
    expected_sn = 1
    while len(payload) < total and time.time() < deadline:
        msg = bus.recv(timeout=1.0)
        if msg is None:
            raise RuntimeError("timeout mid-frame")
        if (msg.data[0] & 0xF0) != 0x20 or (msg.data[0] & 0x0F) != expected_sn:
            raise RuntimeError(f"sequence error: got {msg.data[0]:02x}")
        payload.extend(msg.data[1:8])
        expected_sn = (expected_sn + 1) & 0x0F
    return bytes(payload[:total])


def request(bus, payload, timeout=3.0):
    iso_tp_send(bus, payload)
    resp = iso_tp_recv(bus, timeout)
    if len(resp) >= 3 and resp[0] == 0x7F:
        raise RuntimeError(f"negative response: sid {resp[1]:02x} nrc {resp[2]:02x}")
    return resp


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else None
    channel = sys.argv[2] if len(sys.argv) > 2 else "can0"
    if not path:
        sys.exit(__doc__)
    image = open(path, "rb").read()
    if len(image) > APP_MAX:
        sys.exit(f"image too large: {len(image)} > {APP_MAX}")
    print(f"image: {len(image)} bytes, crc32 {zlib.crc32(image):08x}")

    bus = can.Bus(channel=channel, interface="socketcan")

    # 1. Programming session — the running application treats this as a
    #    request to reboot into the bootloader; if the device is already
    #    in the bootloader this is a no-op entry.
    print("entering programming session...")
    try:
        r = request(bus, bytes([0x10, 0x02]))
        print("  session accepted (device was in application — wait for reset)")
        time.sleep(2.0)
        # Re-enter in the bootloader context.
        r = request(bus, bytes([0x10, 0x02]))
    except RuntimeError as e:
        print(f"  note: {e} — continuing, device may already be in bootloader")
        r = request(bus, bytes([0x10, 0x02]))
    assert r[0] == 0x50, f"session response {r.hex()}"

    # 2. RequestDownload — erase takes seconds on the device; the
    #    response latency is expected.
    print("requesting download (device erases flash — response latency expected)...")
    size_field = struct.pack(">I", len(image))
    r = request(bus, bytes([0x34, 0x00, 0x40]) + size_field, timeout=30.0)
    assert r[0] == 0x74, f"download response {r.hex()}"
    print("  download armed")

    # 3. TransferData blocks with ISO sequence counters.
    counter = 0
    sent = 0
    t0 = time.time()
    while sent < len(image):
        chunk = image[sent:sent + BLOCK_SIZE]
        counter = (counter + 1) & 0xFF
        r = request(bus, bytes([0x36, counter]) + chunk, timeout=10.0)
        assert r[0] == 0x76 and r[1] == counter, f"block {counter}: {r.hex()}"
        sent += len(chunk)
        print(f"  {sent}/{len(image)} bytes ({sent * 100 // len(image)}%)", end="\r")
    print(f"\ntransfer complete in {time.time() - t0:.1f}s")

    # 4. TransferExit, then the verify routine.
    r = request(bus, bytes([0x37]))
    assert r[0] == 0x77, f"exit response {r.hex()}"
    print("verifying image on device...")
    r = request(bus, bytes([0x31, 0x01, 0xFF, 0x00]), timeout=30.0)
    assert r[0] == 0x71, f"verify response {r.hex()}"
    print("  image verified, metadata written")

    # 5. Reset — the boot decision now sees a valid image and jumps.
    try:
        r = request(bus, bytes([0x11, 0x01]))
    except RuntimeError:
        pass  # reset may preempt the response
    print("reset requested — device should boot the new application")


if __name__ == "__main__":
    main()
