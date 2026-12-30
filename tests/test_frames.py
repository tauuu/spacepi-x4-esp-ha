#!/usr/bin/env python3
"""Host-side checks for SpacePi X4 frame helpers (no hardware required)."""

import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "tools"))

from spacepi_frame import build_frame, crc16_modbus, describe_frame, parse_frames  # noqa: E402


class FrameTests(unittest.TestCase):
    # LITERAL frames found in the HMI (UI) bytecode of v0.2.9_1.1 / v0.2.9_3.1.
    HMI_FRAMES = [
        "5A A5 03 01 C3 EF",
        "5A A5 03 02 83 EE",
        "5A A5 03 03 42 2E",
        "5A A5 03 04 03 EC",
        "5A A5 03 05 C2 2C",
        "5A A5 03 70 03 CB",
        "5A A5 05 06 00 01 61 F5",
        "5A A5 05 06 00 02 21 F4",
    ]

    def test_firmware_literal_frames(self):
        for text in self.HMI_FRAMES:
            frame = bytes.fromhex(text)
            parsed = list(parse_frames(frame))
            self.assertEqual(len(parsed), 1, text)
            self.assertEqual(parsed[0][1], frame, text)

    def test_build_known_frames(self):
        cases = [
            (0x01, b"", "5A A5 03 01 C3 EF"),
            (0x80, b"", "5A A5 03 80 03 8F"),
            (0x81, bytes([60, 0]), "5A A5 05 81 3C 00 01 1C"),
            (0x81, bytes([60, 60]), "5A A5 05 81 3C 3C 01 0D"),
            (0x81, bytes([90, 90]), "5A A5 05 81 5A 5A AA 87"),
            (0x06, bytes([0x00, 0xFF]), "5A A5 05 06 00 FF E0 75"),
        ]
        for cmd, payload, expected in cases:
            self.assertEqual(build_frame(cmd, payload).hex(" ").upper(), expected)

    def test_status_reply_roundtrip(self):
        # L: target 60, temp 59, RH 35; R: off, temp 25, RH 40; flags 0
        payload = bytes([60, 59, 0, 25, 35, 40, 0, 0])
        frame = build_frame(0x01, payload)
        self.assertEqual(frame.hex(" ").upper(), "5A A5 0B 01 3C 3B 00 19 23 28 00 00 CC AD")
        self.assertIn("L target=60C temp=59C RH=35%", describe_frame(frame))
        self.assertIn("R target=0C temp=25C RH=40%", describe_frame(frame))

    def test_parser_resync_and_bad_crc(self):
        good1 = build_frame(0x01, bytes([60, 59, 0, 25, 35, 40, 0, 0]))
        good2 = build_frame(0x81, bytes([60, 60]))
        bad = bytearray(build_frame(0x01, bytes([1, 2, 3, 4, 5, 6, 7, 8])))
        bad[-1] ^= 0xFF
        stream = b"\x00\xff\x5a\x11" + good1 + bytes(bad) + good2 + b"\x5a\xa5"
        found = [frame for _, frame in parse_frames(stream)]
        self.assertEqual(found, [good1, good2])

    def test_crc_known_answer(self):
        # CRC-16/MODBUS of "123456789" is 0x4B37.
        self.assertEqual(crc16_modbus(b"123456789"), 0x4B37)


if __name__ == "__main__":
    unittest.main()
