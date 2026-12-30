"""Publish and independently observe stationary M1C1 Mini scans in ROS 2."""
import argparse
import gzip
import json
import math
from pathlib import Path
import socket
from statistics import median
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

from capture_lidar import Capture, Chunk, decode_datagram
from scan_stream import ANGLE_MIN, ANGLE_STEP, BINS, RANGE_MAX, RANGE_MIN, ScanStream
from scan_timing import NS_PER_MS, SweepClock, decode_pipe_record

ROOT = Path(__file__).resolve().parents[1]


def replay(stem):
    raw = stem.with_suffix('.uart.bin').read_bytes()
    start, first_ms = time.monotonic(), None
    for line in stem.with_suffix('.udp.jsonl').read_text().splitlines():
        row = json.loads(line)
        offset, size = row.pop('offset'), row.pop('size')
        row.pop('host_monotonic_ms')
        if first_ms is None:
            first_ms = row['uptime_ms']
        due = start + ((row['uptime_ms'] - first_ms) & 0xffffffff) / 1000
        time.sleep(max(0, due - time.monotonic()))
        yield Chunk(**row, payload=raw[offset:offset+size]), time.time_ns()


def live(bind, source):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx:
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256*1024)
        rx.bind((bind, 8888))
        rx.settimeout(.25)
        end, locked = time.monotonic() + 10, False
        while time.monotonic() < end:
            try:
                raw, addr = rx.recvfrom(2048)
                ingress_ns = time.time_ns()
            except socket.timeout:
                continue
            if source is not None and addr[0] != source:
                continue
            try:
                chunk = decode_datagram(raw)
            except ValueError:
                continue
            if not locked:
                source, locked = addr[0], True
                end = time.monotonic() + 12
                print(f'Receiving from {source}', flush=True)
            yield chunk, ingress_ns


def local_pipe():
    for line in sys.stdin.buffer:
        raw, ingress_ns = decode_pipe_record(line)
        yield decode_datagram(raw), ingress_ns


def main():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--replay', type=Path)
    mode.add_argument('--bind')
    mode.add_argument('--stdin', action='store_true', help='read the local Windows receive pipe')
    p.add_argument('--source')
    p.add_argument('--publish-only', action='store_true', help='publish live scans without storing samples')
    p.add_argument('--out', type=Path)
    p.add_argument('--yaw-deg', type=float, default=0.0, help='heading of corrected sensor zero in the output frame')
    args = p.parse_args()
    if not math.isfinite(args.yaw_deg):
        p.error('yaw-deg must be finite')
    output = args.out or ROOT / 'build' / 'scan_checks' / time.strftime('native_%Y%m%d_%H%M%S')
    output.mkdir(parents=True, exist_ok=False)
    stream, wire = ScanStream(args.yaw_deg), Capture()
    samples, checks, stamps = [], [], []
    finite_per_scan = []
    observed_scans = []
    received_ns = []
    rclpy.init()
    tx = rclpy.create_node('m1c1_static_scan')
    rx = None if args.publish_only else rclpy.create_node('m1c1_scan_verifier')
    pub = tx.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)

    def on_scan(msg):
        if (msg.header.frame_id != 'laser_frame' or len(msg.ranges) != BINS or
                not math.isclose(msg.angle_max - msg.angle_min, ANGLE_STEP*(BINS-1), abs_tol=1e-5) or
                not math.isclose(msg.angle_min, ANGLE_MIN, abs_tol=1e-5) or msg.time_increment != 0 or
                not .06 <= msg.scan_time <= .25):
            checks.append('scan_metadata')
        finite = [d for d in msg.ranges if math.isfinite(d)]
        if any(not .099999 <= d <= 8 or not math.isfinite(d) for d in finite) or not finite:
            checks.append('scan_ranges')
        samples.extend(finite)
        finite_per_scan.append(len(finite))
        stamps.append(msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec)
        received_ns.append(time.time_ns())
        observed_scans.append([round(d*1000) if math.isfinite(d) else None for d in msg.ranges])

    sub = rx.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data) if rx else None
    count, clock = 0, SweepClock()
    try:
        if rx:
            print(f'Static ROS 2 /scan test; logs: {output}', flush=True)
            deadline = time.monotonic()+2
            while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(rx, timeout_sec=.02)
            if pub.get_subscription_count() == 0:
                raise RuntimeError('ROS 2 subscription discovery failed')
        if args.replay:
            chunks = replay(args.replay)
        elif args.stdin:
            chunks = local_pipe()
        else:
            chunks = live(args.bind, args.source)
        for chunk, ingress_ns in chunks:
            if wire:
                wire.feed(chunk)
            discontinuities = stream.discontinuities
            completed = stream.feed(chunk)
            if stream.discontinuities != discontinuities:
                clock = SweepClock()
            clock.observe(ingress_ns, stream.clock_ms)
            for scan in completed:
                msg = LaserScan()
                # This stamp approximates the sweep start. Static use only; bins are re-ordered.
                # 按估计的扫描起点给整圈打时间戳，留给 TF 做时间匹配；不是直接填 ROS 发布时刻。
                msg.header.stamp = Time(nanoseconds=clock.at(scan.start_ms)).to_msg()
                msg.header.frame_id = 'laser_frame'
                msg.angle_min, msg.angle_increment = ANGLE_MIN, ANGLE_STEP
                msg.angle_max = ANGLE_MIN + (BINS-1)*ANGLE_STEP
                msg.time_increment, msg.scan_time = 0.0, scan.scan_time
                msg.range_min, msg.range_max = RANGE_MIN, RANGE_MAX
                msg.ranges = list(scan.ranges)
                pub.publish(msg)
                count += 1
                rclpy.spin_once(rx, timeout_sec=.02)
        deadline = time.monotonic()+1
        while len(stamps) < count and time.monotonic() < deadline:
            rclpy.spin_once(rx, timeout_sec=.02)
    finally:
        rx.destroy_subscription(sub)
        rx.destroy_node()
        tx.destroy_node()
        rclpy.try_shutdown()

    if stamps and any(a >= b for a,b in zip(stamps, stamps[1:])):
        checks.append('timestamps')
    scan_age_ms = [(receipt - stamp) / NS_PER_MS for stamp, receipt in zip(stamps, received_ns)]
    if any(age < -5 for age in scan_age_ms):
        checks.append('future_scan_timestamps')
    wire_stats = wire.report()
    samples.sort()
    quantiles = [round(samples[int((len(samples)-1)*q)], 3) for q in (.05, .5, .95)] if samples else []
    hz = round((len(stamps)-1)*1e9 / (stamps[-1]-stamps[0]), 2) if len(stamps)>1 and stamps[-1]>stamps[0] else None
    wire_median = wire_stats['positive_distance_median_mm']
    if quantiles and wire_median is not None and abs(1000*quantiles[1]-wire_median) > 60:
        checks.append('distance_disagrees_with_uart')
    result = dict(passed=bool(wire_stats['passed'] and len(stamps) >= 90 and count == len(stamps)
                              and hz and 7 <= hz <= 12 and not checks),
                  mode='replay' if args.replay else 'live', transport='windows_pipe' if args.stdin else 'wsl',
                  scans_published=count, scans_received=len(stamps),
                  scan_hz=hz, bins=BINS, frame_id='laser_frame', yaw_deg_uncalibrated=args.yaw_deg,
                  median_valid_bins=sorted(finite_per_scan)[len(finite_per_scan)//2] if finite_per_scan else 0,
                  distance_p05_p50_p95_m=quantiles, raw_distance_median_mm=wire_median,
                  scan_stamp_source='udp_ingress_sweep_estimate',
                  scan_age_ms=dict(min=round(min(scan_age_ms), 1), median=round(median(scan_age_ms), 1),
                                   max=round(max(scan_age_ms), 1)) if scan_age_ms else None,
                  future_scan_count=sum(age < 0 for age in scan_age_ms),
                  stream_discontinuities=stream.discontinuities, rejected_sweeps=stream.rejected,
                  checks=sorted(set(checks)), wire=wire_stats)
    (output/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    with gzip.open(output/'scans.json.gz', 'wt', encoding='utf-8') as points:
        json.dump(dict(frame_id='laser_frame', angle_min=ANGLE_MIN, angle_increment=ANGLE_STEP,
                       stamps_ns=stamps, received_ns=received_ns, ranges_mm=observed_scans), points, separators=(',', ':'))
    print(json.dumps(result, indent=2), flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

