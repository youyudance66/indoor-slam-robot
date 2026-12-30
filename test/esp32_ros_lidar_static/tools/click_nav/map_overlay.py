"""Conservative, reversible free-space overlay for online SLAM grids."""
import math
from collections import deque
from dataclasses import dataclass, replace

import numpy as np


SCAN_MAX_AGE = .35
CONFIRMED_MAX_GAP = 2.0
REGRID_HISTORY_S = 8.0
REGRID_HISTORY_FRAMES = 100
MIN_FRAMES = 4
MIN_SPAN = .20
MAX_ISLAND_M = .16
MAX_RANGE = 2.5
NEAR_LIMIT = .80
HIT_VETO_M = .035
BEYOND_CELL_M = .075
POSE_SHIFT_M = .030
POSE_ANGLE_RAD = .10
REPROJECT_MAX_SHIFT_M = .04
REPROJECT_MAX_ANGLE_RAD = .18
CLEAR_SPEED_M_S = .025
CLEAR_YAW_RAD_S = .12


def compose(a, b):
    x, y, h = a
    u, v, k = b
    c, s = math.cos(h), math.sin(h)
    return x + c*u - s*v, y + s*u + c*v, math.remainder(h+k, math.tau)


def islands(data, width, height, resolution):
    """Small non-free islands fully surrounded by known free cells (8-connected)."""
    occupied = set(np.flatnonzero(data > 0).tolist())
    values = memoryview(data)
    seen = set()
    limit = int((MAX_ISLAND_M + 1e-6)/resolution)
    if limit < 1:
        return
    for seed in sorted(occupied):
        if seed in seen:
            continue
        seen.add(seed)
        queue, cells, at_edge = deque([seed]), [seed], False
        xmin = xmax = seed % width
        ymin = ymax = seed // width
        while queue:
            y, x = divmod(queue.popleft(), width)
            xmin, xmax = min(xmin,x), max(xmax,x)
            ymin, ymax = min(ymin,y), max(ymax,y)
            if x == 0 or y == 0 or x == width-1 or y == height-1:
                at_edge = True
            for ny in range(max(0,y-1), min(height,y+2)):
                for nx in range(max(0,x-1), min(width,x+2)):
                    i = ny*width + nx
                    if i not in seen and values[i] != 0:
                        seen.add(i)
                        queue.append(i)
                        cells.append(i)
        if not at_edge and xmax-xmin+1 <= limit and ymax-ymin+1 <= limit:
            # Unknowns participate in the boundary check but are never changed.
            shape = tuple(sorted(cells))
            lethal = tuple(i for i in shape if values[i] == 100)
            if lethal:
                yield tuple((i, values[i]) for i in shape), lethal


class Evidence:
    def __init__(self, cells, res, origin, width):
        self.indices = np.array(cells, dtype=np.intp)
        xy = np.column_stack((self.indices % width, self.indices // width))
        self.lo = xy*res + origin
        self.hi = self.lo + res
        self.count = np.zeros(len(cells), dtype=np.int32)
        self.since = np.full(len(cells), -np.inf)
        self.confirmed = np.zeros(len(cells), dtype=bool)
        self.bounds = np.array([self.lo.min(axis=0), self.hi.max(axis=0)])

    def reset_pending(self):
        self.count.fill(0)
        self.since.fill(-np.inf)

    def reset(self):
        self.reset_pending()
        self.confirmed.fill(False)

    def observe(self, t, origin, directions, lengths, hits, min_range, near_stationary):
        delta = np.maximum(np.maximum(self.bounds[0]-origin, origin-self.bounds[1]), 0.)
        if delta @ delta > NEAR_LIMIT**2:
            self.count.fill(0)
            return
        near = ((hits >= self.bounds[0]-HIT_VETO_M) & (hits <= self.bounds[1]+HIT_VETO_M)).all(axis=1)
        if near.any():
            points = hits[near, None, :]
            off = np.maximum(np.maximum(self.lo-points, points-self.hi), 0.)
            if ((off**2).sum(axis=2) <= HIT_VETO_M**2).any():
                # A fresh hit near the island restores the entire island at once.
                self.reset()
                return
        # New proof uses one pose per scan, so acquire only at low motion.
        # A fresh return can still veto the proof while driving.
        if not near_stationary or self.confirmed.all():
            self.reset_pending()
            return
        # Ray/box slab test. Parallel rays outside the interior cannot count,
        # and a graze or endpoint near the cell is not evidence of free space.
        lo, hi = self.lo + .001, self.hi - .001
        d = directions[:, None, :]
        parallel = np.abs(d) < 1e-9
        safe_d = np.where(parallel, 1., d)
        a, b = (lo-origin)/safe_d, (hi-origin)/safe_d
        enter = np.maximum(min_range, np.where(parallel, -np.inf, np.minimum(a,b)).max(axis=2))
        leave = np.where(parallel, np.inf, np.maximum(a,b)).min(axis=2)
        inside = (~parallel | ((origin > lo) & (origin < hi))).all(axis=2)
        beyond = np.minimum(lengths, MAX_RANGE)[:, None] - BEYOND_CELL_M
        seen = (inside & (leave-enter >= .005) & (leave <= beyond)).any(axis=0)
        self.since[seen & (self.count == 0)] = t
        self.count[~seen] = 0
        self.count[seen] = np.minimum(self.count[seen]+1, MIN_FRAMES)
        proved = seen & (self.count >= MIN_FRAMES) & (t-self.since >= MIN_SPAN-1e-9)
        self.confirmed[proved] = True


def overlaps_verified(index, geometry, old_geometry, verified):
    """Permit rechecking only cells sharing area with a previously cleared cell."""
    width, _, res, ox, oy, _ = geometry
    old_w, old_h, _, old_x, old_y, _ = old_geometry
    y, x = divmod(index, width)
    lx, ly = x+(ox-old_x)/res, y+(oy-old_y)/res
    for yy in range(math.floor(ly+1e-6), math.ceil(ly+1-1e-6)):
        for xx in range(math.floor(lx+1e-6), math.ceil(lx+1-1e-6)):
            if 0 <= yy < old_h and 0 <= xx < old_w and yy*old_w+xx in verified:
                return True
    return False


@dataclass(frozen=True)
class Observation:
    t: float
    map_odom: tuple
    odom_laser: tuple
    rays: np.ndarray
    ranges: np.ndarray
    min_range: float
    near_stationary: bool
    corrected_map_odom: tuple | None = None

    def project(self):
        x, y, h = compose(self.corrected_map_odom or self.map_odom, self.odom_laser)
        origin = np.array([x,y])
        c, s = math.cos(h), math.sin(h)
        directions = self.rays @ [[c,s],[-s,c]]
        hits = origin + directions*self.ranges[:, None]
        return self.t, origin, directions, self.ranges, hits, self.min_range, self.near_stationary


def replay_evidence(group, allowed, projected):
    prev = -math.inf
    for sample in projected:
        if sample[0]-prev > SCAN_MAX_AGE:
            group.reset_pending()
        group.observe(*sample)
        prev = sample[0]
    group.confirmed &= allowed
    group.reset_pending()


class MapOverlay:
    def __init__(self):
        self.geometry = None
        self.raw = None
        self.groups = {}
        self.anchor = None
        self.last = -math.inf
        self.last_odom = None
        self.history = deque(maxlen=REGRID_HISTORY_FRAMES)

    def update(self, geometry, data):
        if geometry == self.geometry and np.array_equal(data, self.raw):
            return
        width, height, res, ox, oy, axis_aligned = geometry
        old_geometry = self.geometry
        same_grid = geometry == old_geometry
        history_ok = (not same_grid and self.geometry is not None and axis_aligned and self.geometry[5]
                      and res == self.geometry[2] and math.dist((ox,oy), self.geometry[3:5]) <= res)
        if not same_grid and not history_ok:
            self.reset()
        old = self.groups if same_grid else {}
        verified = set(self.masked(self.last)) if same_grid or history_ok else set()
        self.groups = {}
        self.geometry, self.raw = geometry, np.array(data, dtype=np.int8, copy=True)
        if not axis_aligned or not .009 <= res <= .051:
            return
        projected = None
        for shape, lethal in islands(self.raw, width, height, res):
            key = shape, lethal
            group = old.get(key)
            if group is None:
                group = Evidence(lethal, res, np.array([ox,oy]), width)
                if same_grid:
                    # Preserve knowledge of the exact same physical cells even
                    # when a bordering raw cell changes state or islands split.
                    group.confirmed[:] = [i in verified for i in lethal]
                    if self.history:
                        group.observe(*self.history[-1].project()[:-1], False)
                elif history_ok and verified:
                    overlap = np.array([overlaps_verified(i, geometry, old_geometry, verified) for i in lethal])
                    if overlap.any():
                        # Recheck recent rays in the new grid, rather than copying indices.
                        if projected is None:
                            projected = [o.project() for o in self.history]
                        replay_evidence(group, overlap, projected)
            self.groups[key] = group

    def reset(self):
        for e in self.groups.values():
            e.reset()
        self.anchor = None
        self.history.clear()

    # 定位修正后只有和原观测位置仍一致的旧射线可以参与复查。
    def relocate(self, map_odom, t, shift, angle):
        # Keep the existing invalidation rule. For a small correction, measured
        # rays can earn the same cells back in the corrected frame. Neither the
        # old decision nor free-space votes move to neighboring cells.
        if shift > REPROJECT_MAX_SHIFT_M or angle > REPROJECT_MAX_ANGLE_RAD:
            self.reset()
            return
        verified = set(self.masked(t))
        cached = [o for o in self.history if t-o.t <= REGRID_HISTORY_S]
        self.reset()
        if not verified:
            return
        # Discard samples that disagree too much locally with the new transform.
        for o in cached:
            previous = compose(o.map_odom, o.odom_laser)
            corrected = compose(map_odom, o.odom_laser)
            if (math.dist(previous[:2], corrected[:2]) <= REPROJECT_MAX_SHIFT_M and
                    abs(math.remainder(previous[2]-corrected[2], math.tau)) <= REPROJECT_MAX_ANGLE_RAD):
                self.history.append(replace(o, corrected_map_odom=map_odom))
        projected = [o.project() for o in self.history]
        for e in self.groups.values():
            allowed = np.array([i in verified for i in e.indices])
            if allowed.any():
                replay_evidence(e, allowed, projected)
        # The original observation transforms stay available for the bounds
        # check even after repeated corrections.

    # 只累积按时间递增的激光观测；数据中断时清除不再连续的证据。
    def observe(self, t, map_odom, odom_laser, xy, lengths, min_range):
        dt = t-self.last
        if dt <= 0:
            return
        if dt > CONFIRMED_MAX_GAP:
            self.reset()
        elif dt > SCAN_MAX_AGE:
            for e in self.groups.values():
                e.reset_pending()
        previous = self.last_odom
        near_stationary = (previous is not None and dt <= SCAN_MAX_AGE and
                           math.dist(odom_laser[:2], previous[:2]) <= CLEAR_SPEED_M_S*dt and
                           abs(math.remainder(odom_laser[2]-previous[2], math.tau)) <= CLEAR_YAW_RAD_S*dt)
        self.last, self.last_odom = t, odom_laser
        if self.anchor is not None:
            previous = compose(self.anchor, odom_laser)
            current = compose(map_odom, odom_laser)
            angle = abs(math.remainder(current[2]-previous[2], math.tau))
            shift = math.dist(current[:2], previous[:2])
            if angle > POSE_ANGLE_RAD or shift > POSE_SHIFT_M:
                self.relocate(map_odom, t, shift, angle)
        if self.anchor is None:
            self.anchor = map_odom
        observation = Observation(t, map_odom, odom_laser, xy, lengths, min_range, near_stationary)
        self.history.append(observation)
        while t-self.history[0].t > REGRID_HISTORY_S:
            self.history.popleft()
        sample = observation.project()
        for e in self.groups.values():
            e.observe(*sample)

    # 证据过期后撤销临时屏蔽，恢复使用未被覆盖的原地图格。
    def masked(self, now):
        if now-self.last > CONFIRMED_MAX_GAP:
            self.reset()
        return tuple(sorted(int(i) for e in self.groups.values() for i in e.indices[e.confirmed]))
