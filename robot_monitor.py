#!/usr/bin/env python3
"""Readable monitor for the robot's serial telemetry link (COM16 by default).

Wire format (reverse-engineered from live traffic):

    AA 54 <len> <payload[len]> <checksum>

    * fixed sync header : 0xAA 0x54
    * len               : payload length in bytes (1 byte)
    * payload           : ASCII, e.g. "core_data{0 0 1 88 1}"
    * checksum          : len XOR payload[0] XOR ... XOR payload[len-1]

Usage:
    python robot_monitor.py                 # live readable stream (auto-detect port)
    python robot_monitor.py --ping          # liveness check
    python robot_monitor.py --json          # NDJSON to stdout
    python robot_monitor.py --decode-file capture.bin
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import time
from dataclasses import dataclass, field
from typing import Iterator

SYNC = b"\xAA\x54"
SYNC_1 = 0xAA
DEFAULT_BAUD = 115200


# --------------------------------------------------------------------------- #
# Protocol layer
# --------------------------------------------------------------------------- #
def checksum(length: int, payload: bytes) -> int:
    """len XOR every payload byte."""
    c = length & 0xFF
    for b in payload:
        c ^= b
    return c


def build_frame(payload: bytes | str) -> bytes:
    """Build a valid frame for the same protocol (useful for host->robot tests)."""
    if isinstance(payload, str):
        payload = payload.encode("ascii")
    if len(payload) > 255:
        raise ValueError("payload too long (max 255 bytes)")
    return SYNC + bytes([len(payload), *payload, checksum(len(payload), payload)])


@dataclass
class Frame:
    payload: bytes
    raw: bytes
    timestamp: float = field(default_factory=time.time)

    @property
    def text(self) -> str:
        return self.payload.decode("ascii", errors="replace")


class FrameParser:
    """Incremental parser; safe across arbitrary serial chunk boundaries."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.bad_checksums = 0
        self.stray_bytes = 0

    def feed(self, data: bytes) -> Iterator[Frame]:
        self.buf.extend(data)
        while True:
            idx = self.buf.find(SYNC)
            if idx < 0:
                # Keep a trailing 0xAA in case the second sync byte arrives next.
                keep = 1 if self.buf and self.buf[-1] == SYNC_1 else 0
                self.stray_bytes += len(self.buf) - keep
                del self.buf[: len(self.buf) - keep]
                return
            if idx:
                self.stray_bytes += idx
                del self.buf[:idx]
            if len(self.buf) < 3:
                return
            length = self.buf[2]
            total = 3 + length + 1
            if len(self.buf) < total:
                return
            payload = bytes(self.buf[3 : 3 + length])
            chk = self.buf[3 + length]
            if chk != checksum(length, payload):
                self.bad_checksums += 1
                del self.buf[:2]  # drop sync byte-by-byte and resync
                continue
            raw = bytes(self.buf[:total])
            del self.buf[:total]
            yield Frame(payload, raw)


# --------------------------------------------------------------------------- #
# Payload decoding
# --------------------------------------------------------------------------- #
_MSG_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)(:?)\{(.*)\}$")
_KV_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*):(.*)$")
_INT_RE = re.compile(r"^[+-]?\d+$")
_FLOAT_RE = re.compile(r"^[+-]?(\d+\.\d*|\.\d+)$")
_HEXBYTE_RE = re.compile(r"^[0-9A-Fa-f]{2}$")
_DATE_RE = re.compile(r"^(19|20)\d{6}$")


def _token_value(tok: str):
    if _DATE_RE.match(tok):
        try:
            return time.strftime("%Y-%m-%d", time.strptime(tok, "%Y%m%d"))
        except ValueError:
            pass
    if _INT_RE.match(tok):
        return int(tok)
    if _FLOAT_RE.match(tok):
        return float(tok)
    return tok


def decode_payload(text: str) -> dict:
    """Turn one ASCII payload into {'type', 'fields', 'display'}."""
    m = _MSG_RE.match(text)
    if m:
        name, _colon, body = m.groups()
        tokens = body.split()
        if tokens and all(_HEXBYTE_RE.match(t) for t in tokens):
            raw = bytes(int(t, 16) for t in tokens)
            vals = list(raw)
            fields = {"values": vals}
            if len(raw) >= 2 and all(32 <= b <= 126 for b in raw):
                fields["text"] = raw.decode("ascii")
                return {
                    "type": name,
                    "fields": fields,
                    "display": f'text "{fields["text"]}" (bytes: '
                    + ", ".join(str(v) for v in vals)
                    + ")",
                }
            if len(raw) == 4:
                fields["number_be"] = int.from_bytes(raw, "big")
                fields["number_le"] = int.from_bytes(raw, "little")
                display = (
                    "values: " + ", ".join(str(v) for v in vals)
                    + f"  (32-bit number: {fields['number_be']})"
                )
            elif len(raw) == 2:
                fields["number_be"] = int.from_bytes(raw, "big")
                fields["number_le"] = int.from_bytes(raw, "little")
                display = (
                    "values: " + ", ".join(str(v) for v in vals)
                    + f"  (16-bit number: {fields['number_be']})"
                )
            else:
                display = "values: " + ", ".join(str(v) for v in vals)
            return {"type": name, "fields": fields, "display": display}

        values = [_token_value(t) for t in tokens]
        nums = [v for v in values if isinstance(v, (int, float))]
        words = [v for v in values if isinstance(v, str) and not re.match(r"^\d{4}-\d{2}-\d{2}$", v)]
        dates = [v for v in values if isinstance(v, str) and re.match(r"^\d{4}-\d{2}-\d{2}$", v)]
        fields = {}
        if nums:
            fields["values"] = nums
        if words:
            fields["text"] = words
        if dates:
            fields["dates"] = dates

        parts = []
        if nums:
            parts.append("values: [" + ", ".join(str(v) for v in nums) + "]")
        for w in words:
            parts.append(f'"{w}"')
        for d in dates:
            parts.append(f"date: {d}")
        # battery_info-style payload: leading label followed by numeric list
        if words and nums and values and values[0] == words[0]:
            parts = [f'{words[0]}: [' + ", ".join(str(v) for v in nums) + "]"]
            for w in words[1:]:
                parts.append(f'"{w}"')
        return {
            "type": name,
            "fields": fields,
            "display": " | ".join(parts),
        }

    km = _KV_RE.match(text)
    if km:
        name, value = km.groups()
        value = value.strip()
        return {
            "type": name,
            "fields": {"value": _token_value(value)},
            "display": value,
        }

    return {"type": "unknown", "fields": {"raw": text}, "display": text}


def format_line(frame: Frame, show_raw: bool = False) -> str:
    decoded = decode_payload(frame.text)
    ts = time.strftime("%H:%M:%S", time.localtime(frame.timestamp))
    ms = int((frame.timestamp % 1) * 1000)
    line = f"[{ts}.{ms:03d}] {decoded['type']:<15} | {decoded['display']}"
    if show_raw:
        line += f"   (raw: {frame.text})"
    return line


def to_json_obj(frame: Frame) -> dict:
    decoded = decode_payload(frame.text)
    return {
        "time": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(frame.timestamp))
        + f".{int((frame.timestamp % 1) * 1000):03d}",
        "ts": round(frame.timestamp, 6),
        "type": decoded["type"],
        "fields": decoded["fields"],
        "raw": frame.text,
    }


# --------------------------------------------------------------------------- #
# Port discovery / I/O
# --------------------------------------------------------------------------- #
def auto_port() -> str:
    try:
        from serial.tools import list_ports

        ports = list(list_ports.comports())
    except Exception:
        return "COM16"

    for p in ports:
        desc = " ".join(
            str(x or "") for x in (p.description, getattr(p, "manufacturer", ""), p.product)
        ).lower()
        if any(k in desc for k in ("aten", "prolific", "usb to serial", "usb-serial", "ch340", "cp210")):
            return p.device

    non_bt = [
        p.device
        for p in ports
        if "bluetooth" not in (p.description or "").lower()
    ]
    if len(non_bt) == 1:
        return non_bt[0]
    return "COM16"


def decode_file(path: str, show_raw: bool, as_json: bool) -> int:
    with open(path, "rb") as fh:
        data = fh.read()
    parser = FrameParser()
    count = 0
    types: dict[str, int] = {}
    for frame in parser.feed(data):
        count += 1
        decoded = decode_payload(frame.text)
        types[decoded["type"]] = types.get(decoded["type"], 0) + 1
        if as_json:
            print(json.dumps(to_json_obj(frame)))
        else:
            print(format_line(frame, show_raw))
    print(
        f"\nDecoded {count} valid frames from {len(data)} bytes "
        f"(bad checksums: {parser.bad_checksums}, stray bytes: {parser.stray_bytes})"
    )
    if types:
        print("Types: " + ", ".join(f"{k} x{v}" for k, v in sorted(types.items())))
    return 0 if count else 1


def run_live(args) -> int:
    try:
        import serial
    except ImportError:
        print("pyserial is required: pip install pyserial", file=sys.stderr)
        return 2

    port = args.port or auto_port()
    try:
        ser = serial.Serial(port, args.baud, timeout=0.1)
    except Exception as exc:
        print(f"Could not open {port} @ {args.baud}: {exc}", file=sys.stderr)
        return 1

    parser = FrameParser()
    start = time.time()
    count = 0
    types: dict[str, int] = {}
    log_fh = open(args.jsonl, "a", encoding="utf-8") if args.jsonl else None

    try:
        if args.ping:
            print(f"PING {port} @ {args.baud} baud ...")
        else:
            print(f"Listening on {port} @ {args.baud} baud (Ctrl+C to stop)")
        while True:
            if args.ping:
                if time.time() - start >= args.timeout:
                    break
            elif args.duration > 0 and time.time() - start >= args.duration:
                break

            data = ser.read(4096)
            if not data:
                continue
            for frame in parser.feed(data):
                if count == 0 and args.ping:
                    print(f"PONG from {port} (first frame received in {time.time() - start:.2f}s)")
                count += 1
                decoded = decode_payload(frame.text)
                types[decoded["type"]] = types.get(decoded["type"], 0) + 1
                if log_fh:
                    log_fh.write(json.dumps(to_json_obj(frame)) + "\n")
                if not args.ping:
                    if args.json:
                        print(json.dumps(to_json_obj(frame)), flush=True)
                    else:
                        print(format_line(frame, args.raw), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if log_fh:
            log_fh.close()

    elapsed = max(time.time() - start, 1e-6)
    if args.ping:
        if count == 0:
            print(
                f"NO REPLY from {port} within {args.timeout:.1f}s "
                f"(bad checksums: {parser.bad_checksums}, stray bytes: {parser.stray_bytes})"
            )
            return 1
        print(
            f"LINK OK: {count} valid frames in {elapsed:.2f}s "
            f"({count / elapsed:.1f} fps), bad checksums: {parser.bad_checksums}"
        )
    else:
        print(
            f"\nReceived {count} valid frames in {elapsed:.2f}s "
            f"(bad checksums: {parser.bad_checksums}, stray bytes: {parser.stray_bytes})"
        )
    if types:
        print("Types: " + ", ".join(f"{k} x{v}" for k, v in sorted(types.items())))
    return 0 if count or not args.ping else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="Readable monitor for the robot serial telemetry link")
    ap.add_argument("--port", help="serial port (default: auto-detect, falls back to COM16)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="baud rate (default 115200)")
    ap.add_argument("--duration", type=float, default=0.0, help="seconds to listen; 0 = until Ctrl+C")
    ap.add_argument("--ping", action="store_true", help="liveness check: wait for valid frames")
    ap.add_argument("--timeout", type=float, default=2.0, help="seconds to wait in --ping mode")
    ap.add_argument("--json", action="store_true", help="print NDJSON lines instead of table text")
    ap.add_argument("--jsonl", metavar="FILE", help="append decoded frames as JSON lines to FILE")
    ap.add_argument("--raw", action="store_true", help="include raw ASCII payload in text output")
    ap.add_argument("--decode-file", metavar="FILE", help="decode a saved raw capture and exit")
    args = ap.parse_args()

    if args.decode_file:
        return decode_file(args.decode_file, args.raw, args.json)
    return run_live(args)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except BrokenPipeError:
        # Consumer closed the pipe (e.g. "| head"); exit quietly.
        try:
            sys.stdout.close()
        except Exception:
            pass
        raise SystemExit(0)
