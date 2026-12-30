"""Carry UDP ingress times through the local pipe and estimate sweep start times."""
import base64


NS_PER_MS = 1_000_000


def encode_pipe_record(raw, received_ns):
    return str(received_ns).encode("ascii") + b"\t" + base64.b64encode(raw) + b"\n"


def decode_pipe_record(line):
    stamp, payload = line.rstrip(b"\r\n").split(b"\t", 1)
    if not stamp.isdigit() or not 0 < int(stamp) < 2**63:
        raise ValueError("invalid UDP ingress timestamp")
    return base64.b64decode(payload, validate=True), int(stamp)


class SweepClock:
    """Map ESP32 elapsed milliseconds to the host epoch for a short capture.

    Use the lowest observed offset to reduce variable UDP delivery delay. The
    estimate still includes unknown serial and minimum network delay.
    """
    def __init__(self):
        self.offset_ns = None

    def observe(self, received_ns, stream_ms):
        offset = received_ns - stream_ms * NS_PER_MS
        self.offset_ns = offset if self.offset_ns is None else min(self.offset_ns, offset)

    def at(self, marker_ms):
        return self.offset_ns + round(marker_ms * NS_PER_MS)


class DatagramOrder:
    """Bridge short UDP reordering without changing source or ingress times."""

    def __init__(self, wait_ns=10_000_000, capacity=8):
        self.wait_ns = wait_ns
        self.capacity = capacity
        self.boot = self.previous_boot = self.expected = None
        self.pending = {}
        self.recovered = 0

    @property
    def deadline(self):
        return min((item[0] for item in self.pending.values()), default=0) + self.wait_ns if self.pending else None

    def feed(self, boot, sequence, record, now_ns, *, backup=None):
        if boot != self.boot:
            if boot == self.previous_boot:
                return self.drain(now_ns)
            self.previous_boot, self.boot = self.boot, boot
            self.expected = sequence
            self.pending.clear()
        if backup is None:
            ready = self.drain(now_ns)
        else:
            # Use a backup only if its original has not already been queued or
            # delivered. Admit the pair before advancing past an expired gap.
            ready = []
            previous = (sequence - 1) & 0xffffffff
            if ((previous - self.expected) & 0xffffffff) < 0x80000000:
                self.pending.setdefault(previous, (now_ns, backup, True))
        if ((sequence - self.expected) & 0xffffffff) < 0x80000000:
            pending = self.pending.get(sequence)
            if pending is None or pending[2]:
                self.pending[sequence] = (now_ns if pending is None else pending[0], record, False)
        return ready + self.drain(now_ns)

    def drain(self, now_ns):
        ready = []
        while self.pending:
            if self.expected in self.pending:
                _, record, recovered = self.pending.pop(self.expected)
                ready.append(record)
                self.recovered += recovered
                self.expected = (self.expected + 1) & 0xffffffff
            elif now_ns >= self.deadline or len(self.pending) >= self.capacity:
                # Keep a real discontinuity visible to ScanStream; never fill a hole.
                self.expected = min(self.pending, key=lambda seq: (seq - self.expected) & 0xffffffff)
            else:
                break
        return ready
