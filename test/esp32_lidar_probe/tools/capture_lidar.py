"""Receive lidar-only UDP telemetry, save raw data, and check M1C1 Mini frames."""
import argparse
from collections import Counter
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import socket
import struct
import time

HEADER = struct.Struct('<4s7I')
REDUNDANT_HEADER = struct.Struct('<4sHH')
MAX_REDUNDANT_RECORD = HEADER.size + 256
MAX_PAYLOAD = 1024
FULL_TURN_Q6 = 360 * 64


@dataclass(frozen=True)
class Chunk:
    boot: int
    sequence: int
    uptime_ms: int
    frame_errors: int
    parity_errors: int
    rx_overruns: int
    udp_drops: int
    payload: bytes

    @property
    def counters(self):
        return self.frame_errors, self.parity_errors, self.rx_overruns, self.udp_drops


def decode_datagram(raw):
    if not HEADER.size <= len(raw) <= HEADER.size + MAX_PAYLOAD:
        raise ValueError('unexpected datagram size')
    magic, *fields = HEADER.unpack_from(raw)
    if magic != b'LDR2':
        raise ValueError('unexpected datagram signature')
    return Chunk(*fields, raw[HEADER.size:])


def decode_wire_datagram(raw):
    """Return the validated primary (bytes, chunk) and optional predecessor."""
    if raw[:4] != b'LDR3':
        return (raw, decode_datagram(raw)), None
    if len(raw) < REDUNDANT_HEADER.size:
        raise ValueError('short redundant lidar datagram')
    _, current_size, previous_size = REDUNDANT_HEADER.unpack_from(raw)
    if (not HEADER.size <= current_size <= MAX_REDUNDANT_RECORD or
            not HEADER.size <= previous_size <= MAX_REDUNDANT_RECORD or
            len(raw) != REDUNDANT_HEADER.size + current_size + previous_size):
        raise ValueError('invalid redundant lidar record sizes')
    split = REDUNDANT_HEADER.size + current_size
    current_raw, previous_raw = raw[REDUNDANT_HEADER.size:split], raw[split:]
    current, previous = decode_datagram(current_raw), decode_datagram(previous_raw)
    if previous.boot != current.boot or (current.sequence - previous.sequence) & 0xffffffff != 1:
        raise ValueError('redundant lidar record is not the immediate predecessor')
    return (current_raw, current), (previous_raw, previous)


@dataclass(frozen=True)
class Frame:
    start: bool
    first_q6: int
    last_q6: int
    distances_mm: tuple
    trailing_bytes: int


class LidarParser:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_checksum = self.bad_header = self.skipped = 0

    def reset(self):
        self.buffer.clear()

    def feed(self, data):
        return [(frame.start, frame.distances_mm) for frame in self.feed_frames(data)]

    def feed_frames(self, data):
        self.buffer.extend(data)
        buf = self.buffer
        frames = []
        while buf:
            i = buf.find(b'\xaa\x55')
            if i == -1:
                n = len(buf) - int(buf[-1] == 0xAA)
                self.skipped += n
                del buf[:n]
                break
            self.skipped += i
            del buf[:i]
            if len(buf) < 10:
                break
            ct_lsn, first, last, expected = struct.unpack_from('<4H', buf, 2)
            n = ct_lsn >> 8
            start = bool(ct_lsn & 1)
            # On the wire, a matching start marker can overshoot 360 by
            # 3 Q6 steps, and the end of a data frame by 2. All frames still
            # need the angle check bits and the wire checksum below.
            start_slack = 3 if start and n == 1 and first == last else 0
            end_slack = 2 if not start and n > 1 else start_slack
            if (not 1 <= n <= 25 or (start and n != 1) or not (first & last & 1)
                    or first >> 1 > FULL_TURN_Q6 + start_slack
                    or last >> 1 > FULL_TURN_Q6 + end_slack):
                self.bad_header += 1
                del buf[0]
                continue
            size = 10 + 2*n
            if len(buf) < size:
                break
            words = struct.unpack_from(f'<{n}H', buf, 10)
            checksum = 0x55AA ^ ct_lsn ^ first ^ last
            for word in words:
                checksum ^= word
            if checksum != expected:
                self.bad_checksum += 1
                del buf[0]
                continue
            # Normalize the zero-angle boundary before assembling the sweep.
            frames.append(Frame(start, (first >> 1) % FULL_TURN_Q6, (last >> 1) % FULL_TURN_Q6,
                                tuple(word >> 2 for word in words), len(buf) - size))
            del buf[:size]
        return frames


class Capture:
    def __init__(self):
        self.parser = LidarParser()
        self.prev = None
        self.elapsed_ms = self.boot_changes = self.udp_discontinuities = 0
        self.frame_errors = self.parity_errors = self.rx_overruns = self.udp_drops = 0
        self.datagrams = self.raw_bytes = self.valid_packets = 0
        self.start_times = []
        self.last_valid_ms = None
        self.max_valid_gap_ms = 0
        self.distances = Counter()

    def feed(self, chunk):
        prev = self.prev
        if prev:
            if chunk.boot != prev.boot:
                self.boot_changes += 1
                self.parser.reset()
            else:
                step = (chunk.uptime_ms - prev.uptime_ms) & 0xffffffff
                if step < 0x80000000:
                    self.elapsed_ms += step
                else:
                    self.udp_discontinuities += 1
                    self.parser.reset()
                if (chunk.sequence - prev.sequence) & 0xffffffff != 1:
                    self.udp_discontinuities += 1
                    self.parser.reset()
                for field, before, after in zip(
                    ('frame_errors', 'parity_errors', 'rx_overruns', 'udp_drops'),
                    prev.counters, chunk.counters,
                ):
                    if after != before:
                        setattr(self, field, getattr(self, field) + ((after - before) & 0xffffffff))
                        self.parser.reset()
        self.prev = chunk
        self.datagrams += 1
        self.raw_bytes += len(chunk.payload)
        frames = self.parser.feed(chunk.payload)
        if frames:
            last = self.last_valid_ms if self.last_valid_ms is not None else 0
            self.max_valid_gap_ms = max(self.max_valid_gap_ms, self.elapsed_ms - last)
            self.last_valid_ms = self.elapsed_ms
        for start, distances in frames:
            self.valid_packets += 1
            if start:
                self.start_times.append(self.elapsed_ms)
            self.distances.update(distances)

    def report(self):
        starts = self.start_times
        span = starts[-1] - starts[0] if len(starts) > 1 else 0
        hz = round((len(starts) - 1) * 1000 / span, 2) if span else None
        positive = sum(self.distances.values()) - self.distances[0]
        plausible = sum(n for d, n in self.distances.items() if 100 <= d <= 8000)
        quality = self.valid_packets / max(1, self.valid_packets + self.parser.bad_checksum + self.parser.bad_header)
        gap = max(self.max_valid_gap_ms, self.elapsed_ms - (self.last_valid_ms or 0))
        if not self.datagrams:
            reason = 'no_probe_udp'
        elif not self.raw_bytes:
            reason = 'probe_online_no_uart_bytes'
        elif not self.valid_packets:
            reason = 'uart_bytes_but_no_valid_two_byte_frames'
        elif self.elapsed_ms < 9500:
            reason = 'short_or_interrupted_capture'
        elif any((self.boot_changes, self.udp_discontinuities, self.frame_errors,
                  self.parity_errors, self.rx_overruns, self.udp_drops)):
            reason = 'transport_or_uart_errors'
        elif quality < 0.98 or gap > 500 or not hz or not 3 <= hz <= 20 or len(starts) < 10:
            reason = 'unstable_frames_or_scan_markers'
        elif positive < 50 or plausible < positive * 0.8:
            reason = 'insufficient_plausible_distances'
        else:
            reason = None
        def percentile(q):
            target = int((positive - 1) * q) if positive else 0
            for distance, count in sorted(self.distances.items()):
                if distance:
                    if target < count:
                        return distance
                    target -= count
            return None
        return dict(passed=reason is None, failure=reason, duration_s=self.elapsed_ms / 1000,
                    datagrams=self.datagrams, raw_bytes=self.raw_bytes, valid_packets=self.valid_packets,
                    bad_checksum=self.parser.bad_checksum, bad_header=self.parser.bad_header,
                    skipped_bytes=self.parser.skipped, frame_accept_ratio=round(quality, 4),
                    scan_markers=len(starts), scan_hz=hz, max_valid_gap_ms=gap,
                    distance_samples=sum(self.distances.values()), positive_distances=positive,
                    distances_100_to_8000mm=plausible, positive_distance_p05_mm=percentile(.05),
                    positive_distance_median_mm=percentile(.5), positive_distance_p95_mm=percentile(.95),
                    boot_changes=self.boot_changes, udp_discontinuities=self.udp_discontinuities,
                    uart_frame_errors=self.frame_errors, uart_parity_errors=self.parity_errors,
                    uart_rx_overruns=self.rx_overruns, esp_udp_drops=self.udp_drops)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bind', required=True, help='IP shared with the ESP32 hotspot')
    p.add_argument('--port', type=int, default=8888)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--source', help='optionally restrict to a known ESP32 IPv4 address')
    p.add_argument('--seconds', type=int, default=12)
    p.add_argument('--wait', type=int, default=25, help='seconds allowed before the first datagram')
    args = p.parse_args()
    if not 10 <= args.seconds <= 60 or not 1 <= args.wait <= 60:
        p.error('seconds must be 10 to 60, and wait must be 1 to 60')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
        try:
            s.bind((args.bind, args.port))
        except OSError as exc:
            p.exit(2, f'Cannot bind {args.bind}:{args.port}; verify hotspot IP and stop conflicting listeners: {exc}\n')
        s.settimeout(.25)
        args.output.mkdir(parents=True, exist_ok=True)
        stem = args.output / datetime.now().strftime('lidar_%Y%m%d_%H%M%S_%f')
        c = Capture()
        last_received_at = None
        src, invalid, other, old_probe = args.source, 0, 0, 0
        print(f'Listening for lidar on {args.bind}:{args.port}; logs: {stem}', flush=True)
        deadline = time.monotonic() + args.wait
        with stem.with_suffix('.uart.bin').open('xb') as raw, stem.with_suffix('.udp.jsonl').open('x') as idx:
            while time.monotonic() < deadline:
                try:
                    data, remote = s.recvfrom(2048)
                except socket.timeout:
                    continue
                if src is not None and remote[0] != src:
                    other += 1
                    continue
                if data.startswith(b"LDR1"):
                    old_probe += 1
                    continue
                try:
                    chunk = decode_datagram(data)
                except ValueError:
                    invalid += 1
                    continue
                last_received_at = time.monotonic()
                host_ms = int(last_received_at * 1000)
                if not c.datagrams:
                    src = remote[0]
                    deadline = time.monotonic() + args.seconds
                    print(f'Probe online at {src}; capturing {args.seconds} s', flush=True)
                meta = dict(chunk.__dict__)
                del meta['payload']
                meta.update(offset=raw.tell(), size=len(chunk.payload), host_monotonic_ms=host_ms)
                idx.write(json.dumps(meta) + '\n')
                raw.write(chunk.payload)
                c.feed(chunk)
        summary = dict(c.report(), source=src, invalid_datagrams=invalid, ignored_source_datagrams=other,
                       outdated_probe_datagrams=old_probe)
        if not c.datagrams and old_probe:
            summary.update(passed=False, failure="outdated_probe_flash_v011")
        if last_received_at is not None:
            summary["host_trailing_s"] = round(max(0, deadline - last_received_at), 3)
            if summary["passed"] and (summary["host_trailing_s"] > 0.6 or c.elapsed_ms < (args.seconds - 0.6) * 1000):
                summary.update(passed=False, failure="short_or_interrupted_capture")
        name = stem.with_suffix('.summary.json')
        name.write_text(json.dumps(summary, indent=2) + '\n')
        print(json.dumps(summary, indent=2), f'\nSummary: {name}')
        return 0 if summary['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
