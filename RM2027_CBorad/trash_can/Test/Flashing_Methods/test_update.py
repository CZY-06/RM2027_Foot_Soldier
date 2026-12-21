"""Compile the production protocol as a host library and exercise it with built images."""
import ctypes as ct
from pathlib import Path
import os
import select
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import zlib

HERE = Path(__file__).resolve().parent
MODULE = HERE.parents[2] / "Flashing_Methods/Single_DAP"
sys.path.insert(0, str(MODULE))
import can_update as pc
import auto

ACTIVE = 0x08010000
STAGING = 0x08080000
UPPER = pc.TAGS["upper"]


def decode(lib, packet):
    if len(packet) < 30 or len(packet) % 2 or not packet.startswith(pc.MAGIC):
        raise ValueError("invalid frame")
    buf = ct.create_string_buffer(packet)
    n = (len(packet) - 2) // 2
    if not lib.decode_pairs(ct.byref(buf, 2), n):
        raise ValueError("invalid encoding")
    return buf.raw[:2+n]


class Port:
    def __init__(self, lib):
        self.lib = lib
        self.pending = b"noise" + pc.BEACON * 3
        self.sent = []

    def reset_input_buffer(self):
        self.pending = pc.BEACON * 3

    def read(self, n):
        result, self.pending = self.pending[:n], self.pending[n:]
        return result

    def write(self, wire):
        self.sent.append(wire)
        packet = decode(self.lib, wire)
        status = self.lib.forward(packet, len(packet))
        ack = ct.create_string_buffer(16)
        self.lib.make_response(packet, status, ack)
        self.pending += ack.raw
        return len(wire)


class Update(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.so = Path(cls.tmp.name) / "protocol.so"
        subprocess.run(["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-DHOST_TEST", "-shared", "-fPIC", "-I", MODULE, MODULE / "update.c",
                        HERE / "flash_model.c", "-o", cls.so], check=True)
        cls.image = pc.load(pc.OUT / "upper.iap")
        cls.factory = (pc.OUT / "upper-factory.bin").read_bytes()

    def setUp(self):
        # A unique library instance gives each simulated reset fresh BSS.
        path = self.so.with_name(self._testMethodName + ".so")
        path.write_bytes(self.so.read_bytes())
        self.lib = ct.CDLL(str(path))
        self.lib.decode_pairs.restype = ct.c_bool
        self.lib.flash_at.restype = ct.c_void_p
        self.lib.valid_slot.restype = self.lib.recover.restype = ct.c_bool
        self.lib.fixture(self.factory, len(self.factory))
        self.port = Port(self.lib)

    def hello(self):
        if not self.port.sent:
            pc.wait_ready(self.port, 0.1)
        pc.request(self.port, pc.HELLO, UPPER, pc.BASE)

    def active(self):
        return ct.string_at(self.lib.flash_at(pc.BASE), len(self.image))

    def test_factories(self):
        for role in pc.TAGS:
            data = (pc.OUT / (role + "-factory.bin")).read_bytes()
            if role == "upper":
                self.assertEqual(data[0x80000:0x80014], bytes(20))
            self.lib.fixture(data, len(data))
            self.assertTrue(self.lib.valid_slot(ACTIVE, pc.TAGS[role]))
            other = "lower" if role == "upper" else "upper"
            self.assertFalse(self.lib.valid_slot(ACTIVE, pc.TAGS[other]))
            boot = data[:0x10000]
            pc.validate(boot, role, boot=True)
            with self.assertRaises(ValueError):
                pc.validate(boot, other, boot=True)

    @patch("time.sleep", return_value=None)
    def test_auto_cycle(self, _sleep):
        self.lib.fixture(b"", 0)
        self.lib.lose_ack()
        auto.update_upper(self.port, self.image)
        self.assertEqual(self.active(), self.image)
        self.assertEqual(self.lib.erases(), 2)
        auto.update_upper(self.port, self.image)
        self.assertEqual(self.lib.erases(), 2)
        with self.assertRaisesRegex(OSError, "invalid image"):
            pc.request(self.port, pc.HELLO, auto.CHECK, zlib.crc32(self.image) ^ 1)

    @patch("time.sleep", return_value=None)
    def test_reset_ack_lost(self, _sleep):
        request = pc.request

        def lose_reset_response(port, op, arg, value, *data):
            reply = request(port, op, arg, value, *data)
            if arg == auto.RUN:
                raise TimeoutError()
            return reply

        with patch.object(pc, "request", side_effect=lose_reset_response):
            auto.update_upper(self.port, self.image)
        self.assertEqual(self.lib.erases(), 0)
        self.assertEqual(decode(self.lib, self.port.sent[-1])[4:8],
                         auto.CHECK.to_bytes(4, "little"))

    def test_run_requires_verified_image(self):
        cmd = self.lib.receive_command
        crc = zlib.crc32(self.image)
        self.assertEqual(cmd(pc.HELLO, auto.RUN, crc), 7)
        self.assertEqual(cmd(pc.HELLO, auto.ENTER, 0), 6)
        self.assertEqual(cmd(pc.HELLO, auto.ENTER, pc.BASE), 0)
        self.assertEqual(cmd(pc.HELLO, auto.RUN, crc ^ 1), 4)
        self.assertEqual(cmd(pc.HELLO, auto.CHECK, crc), 6)
        self.assertEqual(cmd(pc.BEGIN, len(self.image), crc ^ 1), 0)
        self.assertEqual(cmd(pc.HELLO, auto.RUN, crc), 7)

    def test_select_probe(self):
        a, b = [SimpleNamespace(vid=0xfaed, pid=0x4870, serial_number=s)
                for s in ("123", "456")]
        self.assertIs(auto.probe([a], None), a)
        self.assertIs(auto.probe([a, b], "456", "123"), b)
        self.assertIs(auto.probe([b, a], None, "123"), a)
        self.assertIs(auto.probe([a, b], None, "123"), a)
        self.assertIs(auto.probe([b], None, "123"), b)
        with self.assertRaisesRegex(OSError, "未检测到"):
            auto.probe([], None)
        with self.assertRaisesRegex(OSError, "多只"):
            auto.probe([a, b], None)
        with self.assertRaisesRegex(OSError, "找不到 DAP 789"):
            auto.probe([a, b], None, "789")
        with self.assertRaisesRegex(OSError, "找不到 DAP 789"):
            auto.probe([a], "789", "123")

    def test_staging_boundary(self):
        limit = 0x20000 - 512
        full = self.image.ljust(limit, b"\x5a")
        self.hello()
        with self.assertRaisesRegex(ValueError, "length"):
            pc.upload(self.port, full + bytes(4))
        self.assertEqual(self.lib.receive_command(pc.BEGIN, limit + 4, 0), 1)
        self.assertEqual(self.lib.erases(), 0)

        # Mark the entire reserved tail, including the first byte past sector 8.
        tail = self.lib.flash_at(0x080A0000)
        sentinel = bytes(range(256)) * (0x60000 // 256)
        ct.memmove(tail, sentinel, len(sentinel))
        self.lib.fail_install_at(37)
        with self.assertRaisesRegex(OSError, "flash error"):
            pc.upload(self.port, full)
        self.assertEqual(ct.string_at(tail, len(sentinel)), sentinel)
        self.assertTrue(self.lib.recover())
        self.assertEqual(ct.string_at(self.lib.flash_at(pc.BASE), limit), full)
        self.assertEqual(ct.string_at(tail, len(sentinel)), sentinel)

    def test_serial_to_can_retry(self):
        self.lib.fixture(b"", 0)
        self.hello()
        self.lib.lose_ack()
        pc.upload(self.port, self.image)
        self.assertEqual(self.port.sent[2], self.port.sent[3])
        self.assertTrue(self.lib.recover())
        self.assertEqual(self.active(), self.image)
        pc.request(self.port, pc.FINISH, len(self.image), zlib.crc32(self.image))

    def test_disconnect_during_staging(self):
        self.hello()
        pc.request(self.port, pc.BEGIN, len(self.image), 1)
        pc.request(self.port, pc.DATA, 0, 0, self.image[:256])
        self.assertTrue(self.lib.recover())
        self.assertEqual(self.active(), self.image)

    def test_interrupted_erase(self):
        changed = self.image[:-1] + bytes([self.image[-1] ^ 1])
        for slot in (STAGING, ACTIVE):
            self.hello()
            self.lib.fail_erase(slot)
            with self.assertRaisesRegex(OSError, "flash error"):
                pc.upload(self.port, changed)
            self.assertTrue(self.lib.recover())
            self.assertEqual(self.active(), self.image if slot == STAGING else changed)
            self.assertEqual(ct.string_at(self.lib.flash_at(0x08000000), 0x10000),
                             self.factory[:0x10000])

    def test_power_loss_during_copy(self):
        changed = self.image[:-1] + bytes([self.image[-1] ^ 1])
        for word in (0, 37, len(changed) // 4 + 2):
            self.lib.fixture(self.factory, len(self.factory))
            self.hello()
            self.lib.fail_install_at(word)
            with self.assertRaisesRegex(OSError, "flash error"):
                pc.upload(self.port, changed)
            self.assertFalse(self.lib.valid_slot(ACTIVE, UPPER))
            self.hello()
            with self.assertRaisesRegex(OSError, "state|session"):
                pc.request(self.port, pc.BEGIN, 516, 1)
            self.assertTrue(self.lib.recover())
            self.assertEqual(self.active(), changed)
            self.assertTrue(self.lib.recover())

    def test_bad_crc_and_order(self):
        packet = decode(self.lib, pc.frame(pc.HELLO, UPPER, pc.BASE))
        self.assertEqual(self.lib.forward(packet[:-1] + bytes([packet[-1] ^ 1]), 16), 6)
        cmd = self.lib.receive_command
        self.assertEqual(cmd(pc.BEGIN, 516, 0), 7)
        self.hello()
        for length in (0, 515, 0x6FE04, 0xfffffffc):
            self.assertEqual(cmd(pc.BEGIN, length, 0), 1)
        self.assertEqual(cmd(pc.BEGIN, 516, 0), 0)
        self.assertEqual(cmd(pc.DATA, 4, 0), 2)
        self.assertEqual(cmd(pc.FINISH, 516, 0), 2)
        for i in range(0, 516, 4):
            self.assertEqual(cmd(pc.DATA, i, 0), 0)
        self.assertEqual(cmd(pc.DATA, 0, 1), 2)
        self.assertEqual(cmd(pc.FINISH, 516, 0), 4)
        self.assertEqual(self.active(), self.image)

    def test_invalid_tag_vector_and_crc(self):
        for idx in (0, 4, 508, -1):
            self.hello()
            data = bytearray(self.image)
            data[idx] ^= 1
            crc = zlib.crc32(data) ^ int(idx == -1)
            pc.request(self.port, pc.BEGIN, len(data), crc)
            for i in range(0, len(data), 256):
                pc.request(self.port, pc.DATA, i, 0, data[i:i+256])
            with self.assertRaisesRegex(OSError, "invalid image"):
                pc.request(self.port, pc.FINISH, len(data), crc)
            self.assertEqual(self.active(), self.image)

    @unittest.skipUnless(hasattr(os, "openpty"), "needs a POSIX pseudo-terminal")
    def test_cli_over_pty(self):
        def wire_size(buf):
            count = ((buf[4] & 15) << 4) | (buf[5] & 15)
            return 30 + count * 8

        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        self.lib.fixture(b"", 0)
        self.port.pending = b""
        with subprocess.Popen([sys.executable, "-u", pc.__file__, "send", "--port",
                               os.ttyname(slave), "--image", pc.OUT / "upper.iap"], stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True) as child:
            try:
                self.assertIn("upper image", child.stdout.readline())
                self.assertIn("Waiting", child.stdout.readline())
                os.write(master, pc.BEACON * 3)
                pending = b""
                for _ in range(3 + (len(self.image) + 255) // 256):
                    while len(pending) < 6 or len(pending) < wire_size(pending):
                        self.assertTrue(select.select([master], [], [], 3)[0])
                        pending += os.read(master, 512)
                    size = wire_size(pending)
                    self.port.write(pending[:size])
                    pending = pending[size:]
                    reply = self.port.read(16)
                    os.write(master, reply[:3])
                    os.write(master, reply[3:])
                result, _ = child.communicate(timeout=3)
                self.assertEqual(child.returncode, 0, result)
                self.assertIn("installed and verified", result)
                self.assertEqual(self.active(), self.image)
            finally:
                if child.poll() is None:
                    child.kill()

    def test_no_ascii_on_wire(self):
        packet = pc.frame(pc.DATA, 0, 0, bytes(range(256)))
        self.assertTrue(all(b >= 128 for b in packet))
        self.assertEqual(decode(self.lib, packet)[12:-4], bytes(range(256)))
        for i in (2, 3, 5, len(packet) - 1):
            with self.assertRaises(ValueError):
                decode(self.lib, packet[:i] + b"X" + packet[i + 1:])

    def test_skip_current_image(self):
        self.hello()
        self.assertFalse(pc.upload(self.port, self.image))
        self.assertEqual(len(self.port.sent), 2)
        self.assertEqual(self.lib.erases(), 0)

    def test_no_restart_from_late_begin(self):
        self.hello()
        cmd = self.lib.receive_command
        self.assertEqual(cmd(pc.BEGIN, 516, 99), 0)
        self.assertEqual(cmd(pc.BEGIN, 516, 99), 0)
        self.assertEqual(cmd(pc.DATA, 0, 1), 0)
        self.assertEqual(cmd(pc.BEGIN, 516, 99), 7)
        self.assertEqual(cmd(pc.DATA, 4, 2), 0)
        self.assertEqual(self.lib.erases(), 1)

    def test_single_beacon_is_ignored(self):
        self.port.pending = pc.BEACON + b"application logs"
        with self.assertRaises(TimeoutError):
            pc.wait_ready(self.port, 0.005)
        self.assertFalse(self.port.sent)

    def test_old_beacon_is_ignored(self):
        self.port.pending = b"CBOARD-IAP1\n"
        with self.assertRaises(TimeoutError):
            pc.wait_ready(self.port, 0.005)
        self.assertFalse(self.port.sent)

    def test_silent_port(self):
        self.port.pending = b"application logs"
        with self.assertRaises(TimeoutError):
            pc.wait_ready(self.port, 0.005)
        self.assertFalse(self.port.sent)

    def test_reject_unrelocated_or_corrupt(self):
        with self.assertRaises(ValueError):
            pc.validate(self.image, "lower")
        for data in (self.factory, b"", (pc.OUT / "upper.iap").read_bytes()[:-1]):
            path = self.so.with_name("bad.iap")
            path.write_bytes(data)
            with self.assertRaises(ValueError):
                pc.load(path)


if __name__ == "__main__":
    if "--auto" in sys.argv:
        sys.argv.remove("--auto")
        pc.OUT = auto.OUT
    unittest.main()
