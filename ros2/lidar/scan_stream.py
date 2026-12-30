"""Receive-only M1C1 Mini revolution assembly. Static bench use."""
from dataclasses import dataclass
import math

from capture_lidar import LidarParser

BINS = 720
ANGLE_MIN = -math.pi
ANGLE_STEP = math.tau / BINS
RANGE_MIN = .1
RANGE_MAX = 8.0


# 补偿激光距离相关的角度偏差，并把雷达原始角度映射到 ROS 的逆时针角度格。
def sector_index(raw_deg, distance_mm, yaw_deg):
    # M1C1 datasheet: subtract range-dependent angle correction, in degrees.
    correction = math.degrees(math.atan(19.16 * (distance_mm - 90.15) / (90.15 * distance_mm)))
    ccw_deg = yaw_deg - (raw_deg - correction)
    return round((ccw_deg + 180) * BINS / 360) % BINS


@dataclass(frozen=True)
class Revolution:
    start_ms: float
    scan_time: float
    ranges: tuple


class ScanStream:
    def __init__(self, yaw_deg=0.0):
        self.yaw_deg = yaw_deg
        self.parser = LidarParser()
        self.prev = None
        self.clock_ms = 0
        self.reset_revolution()
        self.discontinuities = self.rejected = 0

    def reset_revolution(self):
        self.start_ms = None
        self.ranges = [math.inf] * BINS
        self.sample_angles = set()
        self.samples = 0

    # 先检查启动代号、序号、时间和错误计数是否连续；断段时清掉当前组圈，避免拼出假的墙。
    def feed(self, chunk):
        if self.prev is not None:
            step = (chunk.uptime_ms - self.prev.uptime_ms) & 0xffffffff
            self.clock_ms += min(step, 500)
            if (chunk.boot != self.prev.boot or step > 350 or chunk.counters != self.prev.counters or
                    (chunk.sequence - self.prev.sequence) & 0xffffffff != 1):
                self.discontinuities += 1
                self.parser.reset()
                self.reset_revolution()
        self.prev = chunk
        before = (self.parser.bad_checksum, self.parser.bad_header)
        frames = self.parser.feed_frames(chunk.payload)
        if before != (self.parser.bad_checksum, self.parser.bad_header):
            # The exact position of an invalid candidate is unknown in this chunk.
            self.reset_revolution()
        completed = []
        for frame in frames:
            if frame.start:
                # Approximate marker time from chunk end and remaining 8N1 serial bytes.
                marker = self.clock_ms - frame.trailing_bytes * (10000 / 115200)
                if self.start_ms is not None:
                    scan_time = (marker - self.start_ms) / 1000
                    if .06 <= scan_time <= .25 and len(self.sample_angles) >= 20 and 200 <= self.samples <= 650:
                        completed.append(Revolution(self.start_ms, scan_time, tuple(self.ranges)))
                    else:
                        self.rejected += 1
                self.reset_revolution()
                self.start_ms = marker
            if self.start_ms is None:
                continue
            a = frame.first_q6 / 64
            ds = frame.distances_mm
            step_deg = ((frame.last_q6 / 64 - a) % 360) / (len(ds) - 1) if len(ds) > 1 else 0.0
            for i, d in enumerate(ds):
                raw_deg = a + i * step_deg
                self.sample_angles.add(int(raw_deg % 360) // 15)
                self.samples += 1
                if RANGE_MIN * 1000 <= d <= RANGE_MAX * 1000:
                    j = sector_index(raw_deg, d, self.yaw_deg)
                    self.ranges[j] = min(self.ranges[j], d / 1000)
        return completed
