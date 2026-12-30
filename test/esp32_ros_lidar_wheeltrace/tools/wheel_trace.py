"""Decode the diagnostic build's read-only wheel samples from telemetry JSON."""
import argparse
import base64
import json
from pathlib import Path
import struct

HEADER = struct.Struct('<QIII')
ROW = struct.Struct('<HBhhhhii')
KEY = 'wheel_trace_v1'
FIELDS = ('flags', 'target_left_mm_s', 'target_right_mm_s', 'duty_left_permille',
          'duty_right_permille', 'counts_left', 'counts_right')


def decode(text):
    body = base64.b64decode(text, validate=True)
    n, extra = divmod(len(body) - HEADER.size, ROW.size)
    if extra or not 1 <= n <= 22:
        raise ValueError('invalid wheel trace length')
    base_ns, raw_ms, sequence, generation = HEADER.unpack_from(body)
    if not base_ns:
        raise ValueError('wheel trace has no synchronized epoch')
    prev = -1
    for index, (delta_ms, *fields) in enumerate(ROW.iter_unpack(body[HEADER.size:])):
        if (index == 0 and delta_ms != 0) or not prev < delta_ms <= 2000:
            raise ValueError('wheel trace sample times are unordered')
        yield dict(stamp_ns=base_ns + delta_ms * 1_000_000,
                   stm32_ms=(raw_ms + delta_ms) & 0xffffffff,
                   generation=generation, sequence=(sequence + index) & 0xffffffff,
                   **dict(zip(FIELDS, fields)))
        prev = delta_ms


def parse_telemetry(data):
    rows = {}
    for diag in data['samples']['diagnostics']:
        text = diag['values'].get(KEY)
        if text:
            for row in decode(text):
                key = row['generation'], row['sequence']
                before = rows.setdefault(key, row)
                if any(row[k] != before[k] for k in ('stm32_ms', *FIELDS)):
                    raise ValueError(f'conflicting wheel sample {key}')
    return sorted(rows.values(), key=lambda row: row['stamp_ns'])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('telemetry', type=Path)
    p.add_argument('--ros-log', type=Path, help='Optional ground test ros.jsonl with first nonzero command')
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    rows = parse_telemetry(json.loads(args.telemetry.read_text(encoding='utf-8-sig')))
    if not rows:
        p.exit(1, 'No synchronized wheel trace recorded; no output written.\n')
    if args.ros_log:
        with args.ros_log.open(encoding='utf-8-sig') as f:
            commands = [event for event in map(json.loads, f) if event['event'] == 'publish' and event['w'] != 0]
        if not commands:
            p.exit(1, 'No nonzero turn command in ROS log.\n')
        first = commands[0]['ns']
        for row in rows:
            row['from_first_ros_command_ms'] = round((row['stamp_ns'] - first) / 1e6, 3)
    gaps = [b['sequence'] - a['sequence'] for a,b in zip(rows, rows[1:])
            if a['generation'] == b['generation'] and (b['sequence'] - a['sequence']) & 0xffffffff != 1]
    with args.out.open('x', encoding='utf-8') as f:
        for row in rows:
            print(json.dumps(row), file=f)
    print(json.dumps({'wheel_samples': len(rows), 'sequence_gaps': len(gaps), 'saved': str(args.out)}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
