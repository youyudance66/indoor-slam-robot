"""Acceptance model for live heartbeat and current-run diagnostic replies."""


class ProbeValidation:
    def __init__(self):
        self.last_uptime = None
        self.last_heartbeat = None
        self.heartbeats = 0
        self.backward = 0
        self.duplicates = 0
        self.pending = {}
        self.matches = []
        self.rejected = 0

    def heartbeat(self, uptime_ms, now):
        if self.last_uptime is not None:
            delta = (uptime_ms - self.last_uptime) & 0xffffffff
            if delta == 0:
                self.duplicates += 1
                return
            if delta >= 0x80000000:
                self.backward += 1
                return
        self.last_uptime = uptime_ms
        self.last_heartbeat = now
        self.heartbeats += 1

    def request(self, token, now):
        if not 0 <= token <= 0xffffffff or token in self.pending:
            raise ValueError('Diagnostic token must be a new uint32')
        self.pending[token] = now

    def reply(self, token, now):
        sent = self.pending.pop(token, None)
        if sent is None or not 0 <= now - sent <= 2:
            self.rejected += 1
            return False
        self.matches.append({'token': token, 'rtt_ms': (now - sent) * 1000})
        return True

    def summary(self, now):
        fresh = self.last_heartbeat is not None and 0 <= now - self.last_heartbeat <= 2.5
        return {
            'passed': self.heartbeats >= 3 and len(self.matches) >= 3 and fresh and not self.backward,
            'heartbeats': self.heartbeats, 'matched_replies': len(self.matches),
            'backward_heartbeats': self.backward, 'duplicate_heartbeats': self.duplicates,
            'rejected_replies': self.rejected, 'heartbeat_fresh': fresh,
            'last_uptime_ms': self.last_uptime,
            'max_echo_rtt_ms': max((m['rtt_ms'] for m in self.matches), default=None),
            'replies': list(self.matches),
        }
