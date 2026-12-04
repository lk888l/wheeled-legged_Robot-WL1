"""Run with python tests/test_wl1_ota.py. Uses only the standard library."""

import asyncio
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import wl1_ota as ota


def application(size=773):
    image = bytearray([0xAB]) * size
    struct.pack_into("<II", image, 0, 0x20020000, ota.VECTOR + 0x209)
    struct.pack_into("<II", image, 0x200, ota.BOARD, ota.VECTOR)
    return bytes(image)


def package_with_header(image, board=ota.BOARD, vector=ota.VECTOR):
    prefix = struct.pack("<8s4I", b"WL1OTA1\0", board, vector, len(image), zlib.crc32(image))
    return prefix + struct.pack("<II", zlib.crc32(prefix), 0x314B4F57) + image


class PackageTests(unittest.TestCase):
    def test_pack_cli_matches_wire_format_and_separate_header(self):
        with tempfile.TemporaryDirectory() as directory:
            app, package, header = [Path(directory) / name for name in ("a.bin", "a.ota", "a.hdr")]
            image = application()
            app.write_bytes(image)
            subprocess.run([sys.executable, ota.__file__, "pack", "--input", str(app),
                            "--output", str(package), "--header-output", str(header)], check=True)
            self.assertEqual(package.read_bytes(), package_with_header(image))
            self.assertEqual(ota.unpack(package.read_bytes()), (header.read_bytes(), image))
            self.assertEqual(len(header.read_bytes()), 32)

    def test_reject_wrong_target_even_with_correct_crcs(self):
        image = application()
        bad_link = bytearray(image)
        struct.pack_into("<I", bad_link, 0x204, 0x08000000)
        for package in (package_with_header(image, board=0), package_with_header(image, vector=0),
                        package_with_header(bad_link), package_with_header(image[:8])):
            with self.subTest(header=package[:32]), self.assertRaises(ota.OtaError):
                ota.unpack(package)

    def test_reject_corrupt_header_payload_or_size_and_raw_bin(self):
        package = ota.make_package(application())
        variants = [package[:31], package[:-1], package + b"!", application(), b"\x7fELF" + package]
        for offset in (0, 24, 28, 75):
            damaged = bytearray(package)
            damaged[offset] ^= 0x01
            variants.append(damaged)
        for index, variant in enumerate(variants):
            with self.subTest(index=index), self.assertRaises(ota.OtaError):
                ota.unpack(variant)

    def test_refuse_to_package_invalid_vectors_signature_and_factory_image(self):
        image = application()
        for offset, value in ((0, 0x20000000), (0, 0x20000004), (0, 0x20020008),
                              (4, ota.VECTOR + 0x208), (4, ota.VECTOR + 1), (4, ota.VECTOR - 1),
                              (4, ota.VECTOR + len(image)), (0x200, 0xFFFFFFFF)):
            damaged = bytearray(image)
            struct.pack_into("<I", damaged, offset, value)
            with self.subTest(offset=offset, value=value), self.assertRaises(ota.OtaError):
                ota.make_package(damaged)
        for invalid in (image.ljust(ota.APP_LIMIT + 1, b"\xff"), b"\x7fELF" + image, b":02000004"):
            with self.assertRaises(ota.OtaError):
                ota.make_package(invalid)


class BoardLink:
    """Minimal stop-and-wait peer. Split replies, inject noise and lose selected ACKs."""

    def __init__(self, image, offset=0):
        self.image = image
        self.offset = offset
        self.received = bytearray(image[:offset])
        self.queue = asyncio.Queue()
        self.requests = Counter()
        self.drop_first = set()
        self.errors = {}
        self.change_offset = {}

    async def send(self, frame):
        assert frame[:4] == b"WOTA"
        op, arg, length = struct.unpack_from("<BIH", frame, 4)
        assert len(frame) == 15 + length
        assert struct.unpack_from("<I", frame, len(frame) - 4)[0] == zlib.crc32(frame[4:-4])
        data = frame[11:-4]
        key = op, arg
        self.requests[key] += 1
        status = self.errors.get(key, 0)
        if op == ota.BEGIN:
            assert data == package_with_header(self.image)[:32]
        elif op == ota.DATA and status == 0:
            assert arg % 4 == 0 and 1 <= length <= 256
            assert arg + length == len(self.image) or length % 4 == 0
            if arg == self.offset:
                self.received.extend(data)
                self.offset += length
            else:
                assert self.received[arg:arg + length] == data
        elif op in (ota.FINISH, ota.RUN):
            assert self.received == self.image
        if self.requests[key] == 1 and key in self.drop_first:
            return
        payload = struct.pack("<BI", status, self.change_offset.get(key, self.offset))
        correct = ota.encode_frame(op | 0x80, arg, payload)
        broken = bytearray(correct)
        broken[-1] ^= 1
        stale = ota.encode_frame(op | 0x80, arg ^ 4, payload)
        reply = b"log\nWOTnoise" + broken + stale + correct
        for index in range(0, len(reply), 3):
            self.queue.put_nowait(reply[index:index + 3])

    async def receive(self):
        return await self.queue.get()


class UploadTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.image = application()
        self.header, _ = ota.unpack(ota.make_package(self.image))
        self.link = BoardLink(self.image)
        self.progress = []

    async def upload(self):
        client = ota.BootClient(self.link, ack_timeout=0.03, erase_timeout=0.04, attempts=2)
        await client.upload(self.header, self.image, lambda offset, total: self.progress.append(offset))

    async def test_lost_acks_at_all_repeatable_stages(self):
        self.link.drop_first = {(ota.HELLO, 0), (ota.BEGIN, 0), (ota.DATA, 0),
                                (ota.DATA, 256), (ota.FINISH, len(self.image))}
        await self.upload()
        self.assertEqual(self.link.received, self.image)
        self.assertEqual(self.progress, [0, 256, 512, 768, len(self.image)])
        for key in self.link.drop_first:
            self.assertEqual(self.link.requests[key], 2)
        self.assertEqual(self.link.requests[ota.RUN, 0], 1)

    async def test_resume_same_session_and_already_committed(self):
        for at in (4, len(self.image)):
            self.link = BoardLink(self.image, at)
            self.progress.clear()
            await self.upload()
            self.assertEqual(self.progress[0], at)
            self.assertEqual(self.link.requests[ota.DATA, 0], 0)
            self.assertEqual(self.link.requests[ota.RUN, 0], 1)

    async def test_nak_or_impossible_offsets_stop_transfer(self):
        for op, offset in ((ota.BEGIN, 3), (ota.BEGIN, 0xFFFFFFFF), (ota.DATA, 0), (ota.FINISH, 4)):
            self.link = BoardLink(self.image)
            arg = len(self.image) if op == ota.FINISH else 0
            self.link.change_offset[op, arg] = offset
            with self.subTest(op=op, offset=offset), self.assertRaises(ota.OtaError):
                await self.upload()
            self.assertEqual(self.link.requests[ota.RUN, 0], 0)
        self.link = BoardLink(self.image)
        self.link.errors[ota.DATA, 0] = 6
        with self.assertRaisesRegex(ota.OtaError, "flash error"):
            await self.upload()
        self.assertEqual(self.link.requests[ota.DATA, 0], 1)

    async def test_lost_run_reply_reports_commit_and_never_resends(self):
        self.link.drop_first.add((ota.RUN, 0))
        with self.assertRaisesRegex(ota.OtaError, "Image committed"):
            await self.upload()
        self.assertEqual(self.link.requests[ota.RUN, 0], 1)

    async def test_reject_package_before_opening_transport(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "wrong.bin"
            path.write_bytes(self.image)
            with patch.object(ota, "open_ble") as opener, self.assertRaises(ota.OtaError):
                await ota.upload_file(SimpleNamespace(package=path, ble="address"))
            opener.assert_not_called()

    async def test_zx_d30_characteristics_fragmentation_and_pacing(self):
        for alternate in (False, True):
            ffe1 = SimpleNamespace(properties=["notify", "write"])
            ffe2 = SimpleNamespace(properties=["write-without-response"])
            chars = {ota.FFE1: ffe1}
            if not alternate:
                chars[ota.FFE2] = ffe2
            service = SimpleNamespace(get_characteristic=chars.get)
            client = SimpleNamespace(write_gatt_char=AsyncMock())
            transport = ota.BleTransport(client, service, asyncio.Queue())
            frame = bytes(range(57))
            with patch.object(asyncio, "sleep", new_callable=AsyncMock) as sleep:
                await transport.send(frame)
            self.assertIs(transport.notify, ffe1)
            calls = client.write_gatt_char.await_args_list
            self.assertEqual([c.args[1] for c in calls], [frame[:20], frame[20:40], frame[40:]])
            for call in calls:
                self.assertIs(call.args[0], ffe1 if alternate else ffe2)
                self.assertEqual(call.kwargs, {"response": alternate})
            self.assertEqual([c.args for c in sleep.await_args_list], [(0.025,)] * 3)


if __name__ == "__main__":
    unittest.main()
