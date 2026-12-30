#!/usr/bin/env python3
"""Small frame helper for the SpacePi X4 HMI <-> MCU UART protocol.

Useful for checking a wired tap with a USB-UART adapter before involving ESP32.

Examples:
    python spacepi_frame.py encode status
    python spacepi_frame.py encode set 60 60
    python spacepi_frame.py encode stop
    python spacepi_frame.py decode "5A A5 03 01 C3 EF"
"""

from __future__ import annotations

import argparse
import sys


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def build_frame(cmd: int, payload: bytes = b"") -> bytes:
    if not 0 <= cmd <= 0xFF:
        raise ValueError("cmd must fit in one byte")
    if len(payload) > 250:
        raise ValueError("payload too long")
    body = bytes([0x5A, 0xA5, len(payload) + 3, cmd]) + payload
    crc = crc16_modbus(body)
    return body + bytes([crc & 0xFF, crc >> 8])


def parse_frames(data: bytes):
    """Yield (offset, frame_bytes) for every valid frame in a byte stream."""
    i = 0
    n = len(data)
    while i + 5 < n:
        if data[i] != 0x5A or data[i + 1] != 0xA5:
            i += 1
            continue
        length = data[i + 2]
        if length < 3:
            i += 1
            continue
        total = length + 3
        if i + total > n:
            break
        frame = data[i : i + total]
        received = frame[-2] | (frame[-1] << 8)
        if crc16_modbus(frame[:-2]) == received:
            yield i, frame
            i += total
        else:
            i += 1


def describe_frame(frame: bytes) -> str:
    cmd = frame[3]
    payload = frame[4:-2]
    hex_frame = " ".join(f"{b:02X}" for b in frame)
    if cmd == 0x01 and len(payload) == 8:
        target_l, temp_l, target_r, temp_r, hum_l, hum_r = payload[:6]
        flags = (payload[6] << 8) | payload[7]
        return (
            f"{hex_frame} | status: L target={target_l}C temp={temp_l}C RH={hum_l}% ; "
            f"R target={target_r}C temp={temp_r}C RH={hum_r}% ; flags=0x{flags:04X}"
        )
    if cmd == 0x81 and len(payload) == 2:
        return f"{hex_frame} | set targets: L={payload[0]}C R={payload[1]}C (0 = off)"
    if cmd == 0x80 and not payload:
        return f"{hex_frame} | stop all chambers"
    if cmd == 0x06 and len(payload) == 2:
        return f"{hex_frame} | ack/clear status bits mask=0x{(payload[0] << 8) | payload[1]:04X}"
    return f"{hex_frame} | cmd=0x{cmd:02X} payload={payload.hex(' ')}"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    enc = sub.add_parser("encode", help="build a frame")
    enc.add_argument("kind", choices=["status", "stop", "set", "ack", "raw"])
    enc.add_argument("args", nargs="*", help="set: L R ; ack: mask (hex, default 00FF) ; raw: CMD [HEX DATA]")

    dec = sub.add_parser("decode", help="parse frames from a hex string or stdin")
    dec.add_argument("data", nargs="?")

    args = parser.parse_args(argv)

    if args.command == "encode":
        if args.kind == "status":
            frame = build_frame(0x01)
        elif args.kind == "stop":
            frame = build_frame(0x80)
        elif args.kind == "set":
            if len(args.args) != 2:
                parser.error("set needs two values: L R")
            left, right = int(args.args[0], 0), int(args.args[1], 0)
            if not (0 <= left <= 255 and 0 <= right <= 255):
                parser.error("temperatures must fit in one byte (0 = off)")
            frame = build_frame(0x81, bytes([left, right]))
        elif args.kind == "ack":
            mask = int(args.args[0], 16) if args.args else 0x00FF
            frame = build_frame(0x06, bytes([(mask >> 8) & 0xFF, mask & 0xFF]))
        else:
            if not args.args:
                parser.error("raw needs CMD [HEX DATA]")
            cmd = int(args.args[0], 0)
            payload = bytes.fromhex(" ".join(args.args[1:])) if len(args.args) > 1 else b""
            frame = build_frame(cmd, payload)
        print(" ".join(f"{b:02X}" for b in frame))
        return 0

    raw = args.data if args.data is not None else sys.stdin.read()
    hex_only = raw.replace(",", " ").replace("0x", " ")
    try:
        data = bytes.fromhex(hex_only)
    except ValueError as exc:
        parser.error(f"bad hex: {exc}")
    found = list(parse_frames(data))
    if not found:
        print("no valid frames")
        return 1
    for _, frame in found:
        print(describe_frame(frame))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
