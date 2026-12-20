#!/usr/bin/env python3
"""Build factory images and update the upper C board through the lower UART."""
import argparse
from pathlib import Path
import struct
import subprocess
import sys
import time
import zlib

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / ".pio" / "can-build"
OUT = ROOT / ".pio" / "CanUpdate"
BASE = 0x08010200
TAGS = {"upper": 0x31505543, "lower": 0x314F4C43}
LIMITS = {"upper": 0x1FE00, "lower": 0x6FE00}
BOOT_TAGS = {"upper": b"BUP4", "lower": b"BLO2"}
HELLO, BEGIN, DATA, FINISH = range(1, 5)
MAGIC = b"\xe7\xb1"
CURRENT = 8
BEACON = b"CBOARD-IAP2\n"
ERRORS = ["OK", "invalid size", "out of order", "flash error", "invalid image",
          "CAN timeout", "invalid serial packet", "invalid session state or pending recovery, reset both boards"]


def validate(image, role, *, boot=False):
    base, limit = (0x08000000, 0x10000) if boot else (BASE, LIMITS[role])
    if not 0x204 <= len(image) <= limit or len(image) % 4:
        raise ValueError("invalid image length")
    sp, pc = struct.unpack_from("<II", image)
    if not 0x20000000 < sp <= 0x20020000 or sp % 8:
        raise ValueError("invalid initial stack pointer")
    if not pc & 1 or not base + 0x200 <= pc < base + len(image):
        raise ValueError("wrong reset vector for this flash layout")
    tag = BOOT_TAGS[role] if boot else struct.pack("<I", TAGS[role])
    if image[0x1FC:0x200] != tag:
        raise ValueError("wrong board role or image type")


def package(role, build=BUILD, app_prefix="app_"):
    boot = (build / ("boot_" + role) / "firmware.bin").read_bytes()
    validate(boot, role, boot=True)
    image = (build / (app_prefix + role) / "firmware.bin").read_bytes()
    image += b"\xff" * (-len(image) % 4)
    validate(image, role)
    crc = zlib.crc32(image)
    header = struct.pack("<III", TAGS[role], len(image), crc)
    factory = boot.ljust(0x10000, b"\xff") + header.ljust(512, b"\xff") + image
    # SWD may erase only the sectors touched by the binary. Invalidate any
    # pending previous installation when provisioning the upper board.
    if role == "upper":
        factory = factory.ljust(0x80000, b"\xff") + bytes(20)
    print(f"{role}: boot={len(boot)} app={len(image)} crc32={crc:08x}")
    return factory, header + image


def build_images(app_prefix="app_"):
    """从同一份 INI 显式构建两块板的引导和所选应用。"""
    args = ["pio", "run", "-s", "-j", "2", "-c", "Flashing_Methods/Single_DAP/platformio.ini"]
    for env in ("boot_lower", "boot_upper", app_prefix + "lower", app_prefix + "upper"):
        args.extend(["-e", env])
    subprocess.run(args, cwd=ROOT, check=True, timeout=240)


def pack(build=BUILD, out=OUT, app_prefix="app_"):
    upper, update = package("upper", build, app_prefix)
    lower, _ = package("lower", build, app_prefix)
    out.mkdir(parents=True, exist_ok=True)
    for name, content in (("upper-factory.bin", upper), ("lower-factory.bin", lower),
                          ("upper.iap", update), ("lower-app.bin", lower[0x10000:]),
                          ("upper-app.bin", update[:12].ljust(512, b"\xff") + update[12:])):
        tmp = out / (name + ".tmp")
        tmp.write_bytes(content)
        tmp.replace(out / name)
    print(out)


def load(path):
    raw = path.read_bytes()
    if len(raw) < 12:
        raise ValueError("missing package header")
    role, length, crc = struct.unpack_from("<III", raw)
    image = raw[12:]
    if role != TAGS["upper"] or len(image) != length or zlib.crc32(image) != crc:
        raise ValueError("expected an intact upper.iap file")
    validate(image, "upper")
    return image


def frame(op, arg, value, data=b""):
    if len(data) > 256 or len(data) % 4:
        raise ValueError("bad block size")
    payload = struct.pack("<2sBBII", MAGIC, op, len(data) // 4, arg, value) + data
    raw = payload[2:] + struct.pack("<I", zlib.crc32(payload))
    # Preserve sync bytes. No valid host frame contains an ASCII key.
    wire = bytearray(MAGIC)
    for b in raw:
        wire.extend((0x80 | (b >> 4), 0x90 | (b & 15)))
    return bytes(wire)


def wait_ready(port, seconds=30):
    end = time.monotonic() + seconds
    # Allow both boards to settle after reset before starting the handshake.
    ready = BEACON * 3
    window = bytearray()
    while time.monotonic() < end:
        window.extend(port.read(1))
        if window.endswith(ready):
            return
        del window[:-len(ready)]
    raise TimeoutError("no boot beacon, no data sent. Reset both boards together.")


def response(port, op, arg, seconds):
    end = time.monotonic() + seconds
    buf = bytearray()
    while time.monotonic() < end:
        buf.extend(port.read(16 - len(buf)))
        if len(buf) < 16:
            continue
        magic, reply, count, offset, status, crc = struct.unpack("<2sBBIII", buf)
        if ((magic, reply, count, offset) == (MAGIC, op | 128, 0, arg)
                and crc == zlib.crc32(buf[:12])):
            return status
        del buf[0]
    raise TimeoutError(f"missing serial ACK, command={op}, offset={arg}")


def request(port, op, arg, value, data=b""):
    packet = frame(op, arg, value, data)
    # Retrying binary data after a board reset could feed an application UART.
    # Retry only on a valid bootloader NACK, never on a silent serial link.
    for attempt in range(3):
        if port.write(packet) != len(packet):
            raise OSError("short serial write")
        status = response(port, op, arg, 65 if op in (BEGIN, FINISH) else 4)
        if status == 0 or (op == BEGIN and status == CURRENT):
            return status
        if status not in (5, 6) or attempt == 2:
            error = ERRORS[status] if status < len(ERRORS) else str(status)
            exc = TimeoutError if status == 5 else OSError
            raise exc(f"{error}, command={op}, offset={arg}")
        time.sleep(0.1)


def upload(port, image):
    validate(image, "upper")
    crc = zlib.crc32(image)
    if request(port, BEGIN, len(image), crc) == CURRENT:
        return False
    for offset in range(0, len(image), 256):
        request(port, DATA, offset, 0, image[offset:offset + 256])
        if offset % 4096 == 0:
            print(f"\r{offset}/{len(image)}", end="", flush=True)
    print(f"\r{len(image)}/{len(image)}  verifying and installing", flush=True)
    request(port, FINISH, len(image), crc)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["build", "pack", "check", "probe", "send"])
    parser.add_argument("--port", help="DAP virtual serial port")
    parser.add_argument("--image", type=Path, default=OUT / "upper.iap")
    args = parser.parse_args()
    if args.action in ("build", "pack"):
        if args.action == "build":
            build_images()
        pack()
        return
    if args.action != "probe":
        image = load(args.image)
        print(f"upper image: {len(image)} bytes, crc32={zlib.crc32(image):08x}")
        if args.action == "check":
            return
    if not args.port:
        parser.error("--port required")
    import serial
    with serial.Serial(args.port, 115200, timeout=0.05, write_timeout=1) as port:
        port.reset_input_buffer()
        print("Waiting for boot beacon. Reset both boards together.", flush=True)
        wait_ready(port)
        request(port, HELLO, TAGS["upper"], BASE)
        print("Upper bootloader responded via CAN1.", flush=True)
        if args.action == "send":
            if upload(port, image):
                print("Upper image installed and verified.")
            else:
                print("Upper image already current. No flash erased or written.")
        print("Reset both boards to run applications.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError, ImportError) as exc:
        sys.exit(f"Error: {exc}")
