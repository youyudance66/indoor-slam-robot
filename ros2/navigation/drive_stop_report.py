"""Decode and record ESP32 stop reports; they do not confirm a parked state."""
import json
from pathlib import Path
import re

KEY = 'drive_stop_v1'
LINK_DETAILS = ('ROS_OFFLINE', 'EPOCH_INVALID', 'EPOCH_SHIFT', 'ROS_PROGRESS_TIMEOUT', 'WIFI_OFFLINE')
REASONS = ('BOOT', 'LOCAL_STOP', 'LINK_LOST', 'FEEDBACK_STALE', 'RESET',
           'BOARD_FAULT', 'ACK_TIMEOUT', 'ACK_REJECTED', 'BAD_INPUT',
           'INPUT_EXPIRED', 'BOARD_DISARMED', 'TRANSPORT', 'REAR_LIDAR',
           'REAR_TIME_LIMIT', 'FRONT_LIDAR', 'TURN_LIDAR', *LINK_DETAILS)
LINK_STOPS = frozenset(('LINK_LOST', *LINK_DETAILS))
PHASES = ('STOPPING', 'DISARMED', 'SESSION', 'ARM', 'WAIT_INPUT', 'ACTIVE')
REJECTS = ('NONE', 'FRAME', 'PRE_ARM', 'RX_AFTER_POLL', 'REPLAY', 'FUTURE_STAMP',
           'STALE_STAMP', 'NONFINITE', 'AXES', 'LIMIT')


def decode(value):
    if not value or len(value) > 111 or not re.fullmatch(r'-?[0-9]+(?:,-?[0-9]+){8}', value):
        return None
    rev, uptime, published_after, reason, phase, rx, accepted, ack, reject = map(int, value.split(','))
    if not (0 < rev <= 0xffffffff and 0 < uptime <= 0xffffffffffffffff
            and all(-1 <= n <= 0x7fffffff for n in (published_after, rx, accepted, ack))
            and 0 < reason < len(REASONS) and 2 <= phase < len(PHASES)
            and 0 <= reject < len(REJECTS) and (reason == 8) == (reject != 0)
            and all(n <= uptime for n in (rx, accepted, ack))):
        return None
    return dict(revision=rev, stop_uptime_ms=uptime, publish_delay_ms=published_after,
                reason=REASONS[reason], phase=PHASES[phase], rejected_input=REJECTS[reject],
                last_rx_age_ms=rx if rx >= 0 else None,
                last_accepted_age_ms=accepted if accepted >= 0 else None,
                last_stm32_ack_age_ms=ack if ack >= 0 else None)


class DriveStopRecorder:
    def __init__(self, folder):
        self.path = Path(folder)/'drive_stop.jsonl'
        self.saved = set()

    def record(self, values, stamp, now, goal, state):
        event = decode(values.get(KEY))
        if event is None:
            return
        # A retained record may first arrive after a reconnect. Use the diagnostic
        # publish stamp minus the vehicle's measured age, never the receipt time
        # as the event time. Missing sync does not invent a wall-clock time.
        synced = values.get('epoch_synced') == '1' and 0 <= now-stamp <= 2_500_000_000
        delay = event['publish_delay_ms']
        at = stamp - delay*1_000_000 if synced and delay >= 0 else None
        key = event['revision'], event['stop_uptime_ms']
        if key in self.saved or at is None or at <= 0:
            return
        event.update(estimated_stop_ns=at, diagnostic_stamp_ns=stamp, received_ns=now,
                     goal_at_receipt=goal, bridge_state_at_receipt=state)
        self.saved.add(key)
        try:
            with self.path.open('a', encoding='utf-8') as out:
                out.write(json.dumps(event, separators=(',', ':'))+'\n')
        except OSError:
            pass  # A full log disk cannot hide the report from the bridge.
        return event


def read_stops(folder):
    path = Path(folder)/'drive_stop.jsonl'
    rows = []
    if not path.is_file():
        return rows
    for line in path.read_text(encoding='utf-8').splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if isinstance(row, dict) and type(row.get('estimated_stop_ns')) is int:
            rows.append(row)
    return sorted(rows, key=lambda row: row['estimated_stop_ns'])