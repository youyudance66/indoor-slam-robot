"""Bounded obstacle recovery behind the existing authenticated motion bridge."""
from math import cos, hypot, isfinite, pi, sin, tau
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import ComputePathToPose
import rclpy.time

from clearance_params import PADDED_RADIUS_M
from live_control import SCAN_MAX_NS, fresh

MAX_DISTANCE = .080  # Cumulative retreat allowance for the original goal.
MAX_RETREATS = 2
REAR_ESCAPE_S = 1.2
PARKED_ROUTE_CHECK_S = 1.2
ARC_MAX_NS = 350_000_000
SPEED = .060
MARGIN = .020
RETREAT_COMMAND_LIMIT_S = 4.0  # Per attempt; MAX_RETREATS bounds the total to 8 s.
GOAL_WAIT_S = 4.0
REAR_WAIT_S = 1.2
CLEAR_FRAMES = 3
NEAR_PATH_M = .20
REAR_SECTOR = 65 * pi / 180
REAR_MAX_GAP = 8 * pi / 180
RADIUS = PADDED_RADIUS_M + MARGIN
PROBE_INTERVAL_S = .22
PROBE_TIMEOUT_S = .40
PROBE_JOIN_M = .055
PROBE_CLEAR_FRAMES = 2
# Match the RPP lookahead chord, and also check the curved prefix beyond it.
FORWARD_CARROT_M = .10
FORWARD_CHECK_M = .16


def rear_scan_issue(scan, laser, distance, heading):
    """Give the first rear scan veto, or None for a clear scan.

    `heading` is the reverse segment's original body heading relative to the current
    body. The costmap separately checks the full disk, including the lidar blind zone.
    """
    if not scan or not .001 <= scan.angle_increment <= .05:
        return 'rear_unavailable', {}
    if not all(map(isfinite, (scan.angle_min, scan.range_min, scan.range_max, *laser, heading, distance))):
        return 'rear_unavailable', {}
    if not 0 <= scan.range_min < scan.range_max or len(scan.ranges) > 2000:
        return 'rear_unavailable', {}
    x, y, angle = laser
    c, s = cos(heading), sin(heading)
    x, y = c*x+s*y, -s*x+c*y
    if hypot(x, y) > .025:
        return 'rear_unavailable', {}
    covering_angles = []
    for i, reading in enumerate(scan.ranges):
        if not (isfinite(reading) and scan.range_min <= reading <= scan.range_max):
            continue
        a = scan.angle_min+i*scan.angle_increment+angle-heading
        u, v = cos(a), sin(a)
        hit_x, hit_y = x+reading*u, y+reading*v
        if -(distance+RADIUS) <= hit_x <= 0 and abs(hit_y) <= RADIUS:
            return 'rear_obstacle', {'source':'scan', 'hit_mm':[round(1000*hit_x, 1), round(1000*hit_y, 1)]}
        deviation = (a+tau) % tau-pi
        if abs(deviation) >= REAR_SECTOR or u >= 0:
            continue
        exit_x = (-distance-RADIUS-x)/u
        exit_y = ((RADIUS if v > 0 else -RADIUS)-y)/v if abs(v) > 1e-6 else float('inf')
        if reading > min(exit_x, exit_y)+.005:
            covering_angles.append(deviation)
    if not covering_angles:
        return 'rear_coverage', {'valid_returns':0}
    # Check actual angular gaps, independent of alignment to scan bins. At the
    # two outer edges we allow only half a gap (no return on the other side).
    covering_angles.sort()
    edges = covering_angles[0]+REAR_SECTOR, REAR_SECTOR-covering_angles[-1]
    gap = max((b-a for a,b in zip(covering_angles, covering_angles[1:])), default=0.)
    if max(edges) > REAR_MAX_GAP/2 or gap > REAR_MAX_GAP:
        return 'rear_coverage', {'valid_returns':len(covering_angles),
            'edge_gap_deg':round(max(edges)*180/pi, 2), 'gap_deg':round(gap*180/pi, 2)}
    return None


def path_blocked(poses, x, y, intersects):
    """Check occupied cells on the nearby remaining path, never unknown as a trigger."""
    if not poses or not all(isfinite(v) for p in poses for v in p):
        return False
    closest = min(range(len(poses)), key=lambda i: hypot(poses[i][0]-x, poses[i][1]-y))
    if hypot(poses[closest][0]-x, poses[closest][1]-y) > .12:
        return False
    remaining = NEAR_PATH_M
    for end_x, end_y in poses[closest:]:
        dx, dy = end_x-x, end_y-y
        length = hypot(dx, dy)
        if length < 1e-5:
            continue
        fraction = min(1., remaining/length)
        if intersects(x, y, dx*fraction, dy*fraction):
            return True
        remaining -= length
        if remaining <= 0:
            break
        x, y = end_x, end_y
    return False


def forward_entry_clear(poses, x, y, blocked):
    """Check both the route prefix and a direct approach to the RPP carrot."""
    if (not poses or not all(isfinite(v) for p in poses for v in p) or
            hypot(poses[0][0]-x, poses[0][1]-y) > PROBE_JOIN_M):
        return False
    start_x, start_y = x, y
    travelled = 0.
    carrot = None
    for end_x, end_y in poses:
        dx, dy = end_x-x, end_y-y
        length = hypot(dx, dy)
        if length < 1e-5:
            continue
        if carrot is None and travelled+length >= FORWARD_CARROT_M:
            f = (FORWARD_CARROT_M-travelled)/length
            carrot = x+f*dx, y+f*dy
        fraction = min(1., (FORWARD_CHECK_M-travelled)/length)
        if blocked(x, y, dx*fraction, dy*fraction):
            return False
        travelled += length
        if travelled >= FORWARD_CHECK_M:
            break
        x, y = end_x, end_y
    if travelled < .005:
        return False
    a, b = carrot or poses[-1]
    return not blocked(start_x, start_y, a-start_x, b-start_y)


class PlanProbe:
    """One asynchronous, cancellable planner request while no Nav2 goal owns it."""
    def __init__(self, action):
        self.action = action
        self.pending = self.handle = self.result = None
        self.next_at = self.deadline = 0.
        self.sent_ns = 0
        self.abandoned = self.cancel_sent = False

    @property
    def busy(self):
        return self.pending is not None or self.result is not None

    def start(self, target, clock):
        if self.busy or clock < self.next_at or not self.action.server_is_ready():
            return
        self.next_at, self.deadline = clock+PROBE_INTERVAL_S, clock+PROBE_TIMEOUT_S
        self.abandoned = self.cancel_sent = False
        self.sent_ns = time.time_ns()
        # Default start is the planner's current TF pose, just as in the BT.
        self.pending = self.action.send_goal_async(ComputePathToPose.Goal(goal=target, planner_id='GridBased'))

    def abandon(self):
        if self.busy:
            self.abandoned = True

    def poll(self, clock):
        if not self.busy:
            return None
        if clock >= self.deadline:
            self.abandon()
        if self.pending is not None:
            if not self.pending.done():
                return None
            handle = self.pending.result()
            self.pending = None
            if not handle.accepted:
                return None
            self.handle, self.result = handle, handle.get_result_async()
        if self.result.done():
            result = self.result.result()
            self.handle = self.result = None
            if not self.abandoned and result.status == GoalStatus.STATUS_SUCCEEDED:
                return result.result.path
        elif self.abandoned and not self.cancel_sent:
            self.cancel_sent = True
            self.handle.cancel_goal_async()
        return None


class Recovery:
    def __init__(self, node, sweep, yaw, probe_action):
        self.node, self.sweep, self.yaw = node, sweep, yaw
        self.probe = PlanProbe(probe_action)
        self.reset()

    def reset(self):
        self.probe.abandon()
        self.forward_path = None
        self.forward_frames = self.forward_stamp = 0
        self.target = self.path = self.blocked_path = self.start_odom = None
        self.phase = None
        self.phase_deadline = self.stop_after_ns = self.retreat_deadline = 0
        self.retreat_time_left = 0.
        self.attempt = self.rear_restarts = self.retreats = 0
        self.retreated_m = 0.
        self.rear_escape_used = self.abort_reverse = False
        self.clear_retry_used = False
        self.parked_check_until = None
        self.arc = self.blocked_arc = None
        self.rear_detail = {}
        self.goal_retry_used = False
        self.confirm_until = None
        self.clear_stamp = self.clear_frames = 0
        self.wait_detail = {}

    def on_plan(self, msg):
        if self.node.active and msg.header.frame_id == 'map' and 0 < len(msg.poses) <= 3000:
            self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_arc(self, msg):
        stamp = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        if (self.node.active and self.node.plan_after_ns <= stamp and
                msg.header.frame_id == 'map' and len(msg.poses) <= 100):
            self.arc = stamp, [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    # 复查用当前局部代价图确认之前路线或近场预测弧上是否还有实占格，不把未知或缺测当成实测障碍。
    def route_obstructed(self):
        return self.obstacle_on_path(self.blocked_path) or self.obstacle_on_path(self.blocked_arc)

    def obstacle_on_path(self, path):
        n = self.node
        if n.manual_map_issue(time.time_ns()) or not path:
            return False
        p = n.pose.translation
        def occupied(x, y, dx, dy):
            hit = self.sweep(n.manual_costmap, x, y, dx, dy, occupied_only=True)
            return hit and hit['cause'] == 'occupied_cell'
        return path_blocked(path, p.x, p.y, occupied)

    def obstacle_ahead(self, *, reverse=False):
        # A new global path may already curve clear while the controller still
        # predicts an unsafe approach from the current heading. Real occupancy
        # here permits one parked replan; it does not qualify a retreat.
        n = self.node
        if n.manual_map_issue(time.time_ns()):
            return False
        p = n.pose.translation
        heading = self.yaw(n.pose.rotation)+(pi if reverse else 0.)
        hit = self.sweep(n.manual_costmap, p.x, p.y, NEAR_PATH_M*cos(heading),
                         NEAR_PATH_M*sin(heading), occupied_only=True)
        return bool(hit and hit['cause'] == 'occupied_cell')

    # 控制器中止后先根据当前证据判断是否可恢复。进入恢复先确认停车，再决定重规划或短退。
    def accept_abort(self, target, was_moving, reverse):
        n = self.node
        now = time.time_ns()
        if not target or not n.live.healthy(now):
            return False
        if (was_moving or self.attempt) and n.goal_observation(target[0], now)[0] == 'blocked':
            if self.goal_retry_used:
                return False
            self.wait_goal(target)
            return True
        if self.attempt > 1 or not (was_moving or self.attempt == 1):
            return False
        # RPP can abort from its in-process costmap before our copy of that
        # update arrives. Park either way; only a corroborated obstruction
        # may trigger another navigation action or enable reverse.
        stamp, arc = self.arc or (0, ())
        self.blocked_arc = arc if fresh(now, stamp, ARC_MAX_NS) else None
        self.blocked_path = self.path or self.blocked_path
        self.abort_reverse = reverse
        confirmed = self.route_obstructed() or (self.attempt == 0 and self.obstacle_ahead(reverse=reverse))
        self.confirm_until = None if confirmed else 0.
        if n.live.state == 'stopping':
            self.stop_after_ns = n.live.last_stop_ack_ns
        self.target = target
        self.set_phase('park_replan' if self.attempt == 0 else 'park_retreat', 2.5)
        n.emit('avoid_pausing', next_step=self.phase, travel='reverse' if reverse else 'forward')
        return True

    def wait_goal(self, target):
        n = self.node
        self.target = target
        self.goal_retry_used = True
        if n.live.state == 'stopping':
            self.stop_after_ns = n.live.last_stop_ack_ns
        self.clear_stamp = self.clear_frames = 0
        self.set_phase('goal_wait', GOAL_WAIT_S)
        n.emit('avoid_goal_waiting', timeout_s=GOAL_WAIT_S)

    def check_moving_goal(self, now):
        n = self.node
        if (self.goal_retry_used or not n.active or n.cancel_pending or not n.active_target or
                n.live.state != 'driving' or not n.live.was_forwarded or
                not n.live.healthy(now)):
            return
        if n.goal_observation(n.active_target[0], now)[0] == 'blocked':
            # Get a STOP underway immediately instead of waiting for Nav2's
            # action result after its controller has stopped sending commands.
            n.cancel_active(source='goal_occupied')
            self.wait_goal(n.active_target)

    def set_phase(self, phase, duration):
        self.phase = phase
        self.phase_deadline = time.monotonic()+duration

    def stop(self, reason, *, notify=True, **detail):
        if self.phase == 'retreat':
            self.node.live.end()
        if self.phase and notify:
            self.node.emit('avoid_stopped', reason=reason, **({'detail':detail} if detail else {}))
        self.reset()

    # 恢复保留用户的原目标，只重新生成通往这个目标的路线。
    def replan(self, after_retreat=False, *, trigger=None, final_pass=False):
        target = self.target
        self.target = self.phase = self.path = self.arc = self.forward_path = None
        self.parked_check_until = None
        if trigger != 'goal_cleared':
            # A measured retreat changes the starting pose and grants another
            # parked replan. The cumulative budget controls further reversals.
            self.attempt = 2 if final_pass else 0 if after_retreat else 1
        self.node.emit('avoid_replanning', after_retreat=after_retreat,
                       **({'trigger':trigger} if trigger else {}))
        if not self.node.submit(target[0], auto_reverse=target[1], continuation=True):
            self.node.emit('avoid_stopped', reason='replan_unavailable')
            self.reset()

    # 短退须同时检查后方激光覆盖和预测范围，后方无回波不能直接视为有足够空间。
    def rear_issue(self, remaining, drift, now):
        n = self.node
        issue = n.manual_map_issue(now)
        if issue:
            return 'rear_unavailable', {'cause':issue}
        n.live.inspect_owner()
        if not n.live.healthy(now):
            return 'feedback_not_ready', {}
        scan = n.live.last_scan
        if scan is None or not fresh(now, n.live.scan_ns, SCAN_MAX_NS):
            return 'feedback_not_ready', {}
        p, rotation = n.pose.translation, n.pose.rotation
        heading = self.yaw(rotation)+drift
        hit = self.sweep(n.manual_costmap, p.x, p.y, -(remaining+MARGIN)*cos(heading),
                         -(remaining+MARGIN)*sin(heading), radius=PADDED_RADIUS_M+.008, departing=True)
        if hit:
            reason = {'occupied_cell':'rear_obstacle', 'unknown_cell':'rear_map_unknown',
                      'outside_map':'rear_map_unknown'}.get(hit['cause'], 'rear_unavailable')
            detail = dict(hit, source='costmap')
            if reason == 'rear_obstacle':
                meta = n.manual_costmap.metadata
                i, j = hit['cell']
                u, v = (i+.5)*meta.resolution, (j+.5)*meta.resolution
                a = self.yaw(meta.origin.orientation)
                dx = meta.origin.position.x+cos(a)*u-sin(a)*v-p.x
                dy = meta.origin.position.y+sin(a)*u+cos(a)*v-p.y
                along = cos(heading)*dx+sin(heading)*dy
                side = -sin(heading)*dx+cos(heading)*dy
                detail['offset_mm'] = [round(along*1000, 1), round(side*1000, 1)]
                detail['region'] = ('front' if along > abs(side) else
                                    'side' if along >= 0. or abs(side) > PADDED_RADIUS_M else 'rear')
            return reason, detail
        try:
            t = n.tf.lookup_transform('base_link', scan.header.frame_id, rclpy.time.Time()).transform
        except Exception:
            return 'rear_unavailable', {'cause':'laser_transform_missing'}
        return rear_scan_issue(scan, (t.translation.x, t.translation.y, self.yaw(t.rotation)), remaining, drift)

    # 复查只累积不同时间戳的数据，反复读同一帧不能当成连续观测。
    def confirm_clear(self, stamp, clear):
        """A timer tick cannot count the same observation twice."""
        if stamp > self.clear_stamp:
            self.clear_stamp = stamp
            self.clear_frames = self.clear_frames+1 if clear else 0
        elif not clear:
            self.clear_frames = 0
        return self.clear_frames >= CLEAR_FRAMES

    def wait_rear(self, detail, clock):
        n = self.node
        resume = self.phase == 'retreat'
        if resume:
            self.probe.abandon()
            self.forward_path = None
            if self.rear_restarts:
                return self.stop('rear_coverage', **detail)
            self.rear_restarts += 1
            # Pause the command budget while parked; rear_wait has its own deadline.
            self.retreat_time_left = max(0., self.retreat_deadline-clock)
            self.retreat_deadline = 0.
            n.live.end()
            if n.live.state != 'idle':
                self.stop_after_ns = n.live.last_stop_ack_ns
        self.clear_stamp, self.clear_frames = n.live.scan_ns, 0
        self.wait_detail = detail
        self.set_phase('rear_wait', REAR_WAIT_S)
        n.emit('avoid_rear_waiting', resume=resume, detail=detail)

    def retreat_geometry(self):
        pose, start = self.node.live.last_odom_pose, self.start_odom
        if pose is None:
            return None
        if start is None:
            return 0., 0.
        angle = self.yaw(start.orientation)
        drift = (angle-self.yaw(pose.orientation)+pi) % tau-pi
        dx, dy = pose.position.x-start.position.x, pose.position.y-start.position.y
        progress = -(dx*cos(angle)+dy*sin(angle))
        if abs(drift) > .15 or abs(-dx*sin(angle)+dy*cos(angle)) > .018 or progress < -.012:
            return None
        return progress, drift

    def forward_clear(self, now):
        n = self.node
        if not self.forward_path or n.manual_map_issue(now):
            return False
        p = n.pose.translation
        def blocked(x, y, dx, dy):
            return self.sweep(n.manual_costmap, x, y, dx, dy) is not None
        return forward_entry_clear(self.forward_path, p.x, p.y, blocked)

    # 短退时持续检查前方是否出现绕行入口；入口能否执行还需要停车后复查。
    def check_forward(self, preview, clock, now, *, parked=False):
        n = self.node
        if preview is not None and preview.header.frame_id == 'map' and 0 < len(preview.poses) <= 3000:
            self.forward_path = [(p.pose.position.x, p.pose.position.y) for p in preview.poses]
            self.forward_frames, self.forward_stamp = 0, self.probe.sent_ns
            self.forward_until = clock+PROBE_TIMEOUT_S
        if self.forward_path:
            if clock >= self.forward_until or not self.forward_clear(now):
                self.forward_path = None
            else:
                stamp = rclpy.time.Time.from_msg(n.manual_costmap.header.stamp).nanoseconds
                if stamp > self.forward_stamp:
                    self.forward_stamp = stamp
                    self.forward_frames += 1
                return self.forward_frames >= PROBE_CLEAR_FRAMES
        if n.live.state == 'driving' or parked:
            self.probe.start(self.target[0], clock)
        return False

    def backed(self, progress):
        n = self.node
        if n.live.state != 'idle':
            self.stop_after_ns = n.live.last_stop_ack_ns
            n.live.end()
        self.set_phase('park_resume', 2.5)
        n.emit('avoid_backed', travel_mm=round(progress*1000), reason='forward_route_clear')

    def rear_escape(self, detail):
        if self.rear_escape_used:
            return self.stop('rear_obstacle', **detail)
        self.rear_escape_used = True
        self.rear_detail = detail
        self.probe.abandon()
        self.forward_path = None
        n = self.node
        if n.live.state != 'idle':
            self.stop_after_ns = n.live.last_stop_ack_ns
            n.live.end()
        self.set_phase('park_rear_escape', 2.5)
        n.emit('avoid_rear_escape', detail=detail)

    def settle_retreat(self):
        geometry = self.retreat_geometry()
        if geometry is None:
            return False
        if self.start_odom is not None:
            self.retreated_m += max(0., geometry[0])
            self.start_odom = None
            self.retreat_deadline = self.retreat_time_left = 0.
            self.rear_restarts = 0
        return True

    # 到达短退上限时，把停止原因和能算出的累计倒车距离一并写入事件。
    def retreat_limit(self, reason):
        geometry = self.retreat_geometry()
        self.stop(reason, **({'travel_mm': round(1000*(self.retreated_m+geometry[0]))} if geometry else {}))

    def tick(self):
        n = self.node
        now = time.time_ns()
        clock = time.monotonic()
        preview = self.probe.poll(clock)
        if not self.phase:
            return self.check_moving_goal(now)
        if (n.live.ticket_dir/'finish').exists():
            return self.stop('session_closed', notify=False)
        if n.live.state in ('failed', 'recovering'):
            return self.stop('stop_or_feedback_unconfirmed')
        if not n.live.healthy(now):
            return self.stop('feedback_not_ready')
        if self.phase == 'retreat' and clock >= self.retreat_deadline:
            return self.retreat_limit('retreat_timeout')
        if clock >= self.phase_deadline:
            if n.live.state == 'stopping':
                return self.stop('parking_timeout')
            if self.phase == 'rear_wait':
                return self.stop('rear_coverage', **self.wait_detail)
            if self.phase == 'goal_wait':
                state, _ = n.goal_observation(self.target[0], now)
                return self.stop('goal_wait_timeout', goal_state=state)
            if self.phase in ('park_rear_escape','rear_escape'):
                return self.stop('rear_obstacle', **self.rear_detail)
            return self.stop('parking_timeout')
        if self.phase != 'retreat':
            if n.live.state != 'idle':
                return
            ack = n.live.last_stop_ack_ns
            if ack <= self.stop_after_ns:
                return self.stop('stop_or_feedback_unconfirmed')
            checks = n.readiness_checks()
            # An abandoned probe from a rear-coverage pause is allowed to drain
            # while parked; don't race it with a fresh navigation action.
            if self.probe.busy:
                return
            ready = all(checks.values())
            if self.phase == 'goal_wait':
                if n.active:  # Wait for the canceled Nav2 action to finish as well as STOP.
                    return
                # A SLAM resize can briefly invalidate the global grid. Stay
                # parked within the same deadline and restart confirmation.
                state, stamp = n.goal_observation(self.target[0], now)
                if self.confirm_clear(stamp, ready and state == 'clear' and stamp > ack):
                    return self.replan(trigger='goal_cleared')
                return
            if not ready:
                return self.stop('feedback_not_ready')
            if n.manual_map_issue(now):
                return self.stop('feedback_not_ready')
            if self.phase in ('park_retreat','park_resume','park_rear_escape','rear_escape'):
                local_stamp = rclpy.time.Time.from_msg(n.manual_costmap.header.stamp).nanoseconds
                if min(n.live.scan_ns, n.live.odom_ns, local_stamp) <= ack:
                    return
                if self.phase != 'park_retreat' and not self.settle_retreat():
                    return self.stop('retreat_deviated')
            if self.phase in ('park_replan', 'park_retreat', 'park_resume', 'park_rear_escape', 'rear_escape'):
                if n.goal_observation(self.target[0], now)[0] == 'blocked':
                    if self.goal_retry_used:
                        return self.stop('goal_reoccupied')
                    return self.wait_goal(self.target)
            # 停车后再用新反馈复查原阻塞证据；在复查窗内没有确认，就结束本次恢复而不盲目倒车。
            if self.confirm_until is not None:
                if not self.confirm_until:
                    self.confirm_until = clock+.35
                if (self.route_obstructed() or (self.phase == 'park_replan' and
                        self.obstacle_ahead(reverse=self.abort_reverse))):
                    self.confirm_until = None
                elif clock >= self.confirm_until:
                    return self.stop('obstruction_not_confirmed')
                else:
                    return
            if self.phase == 'park_replan':
                return self.replan()
            if self.phase == 'park_resume':
                if not self.forward_clear(now):
                    return self.stop('forward_route_changed')
                return self.replan(after_retreat=True)
            if self.phase == 'park_rear_escape':
                self.set_phase('rear_escape', REAR_ESCAPE_S)
            if self.phase == 'rear_escape':
                if self.check_forward(preview, clock, now, parked=True):
                    return self.replan(trigger='rear_escape', final_pass=True)
                return
            if self.phase == 'park_retreat':
                if not self.route_obstructed():
                    if self.clear_retry_used:
                        return self.stop('clear_route_retry_used')
                    # 这条分支给已消失的阻塞一次有时限的入口复查；此时没有消耗短退次数。
                    if self.parked_check_until is None:
                        self.parked_check_until = clock+PARKED_ROUTE_CHECK_S
                        n.emit('avoid_checking_route')
                    if clock >= self.parked_check_until:
                        return self.stop('forward_route_unconfirmed')
                    if self.check_forward(preview, clock, now, parked=True):
                        # The obstruction can flicker as we stop. This bounded
                        # retry does not consume a retreat or make the next
                        # confirmed collision ineligible for one.
                        self.clear_retry_used = True
                        return self.replan(trigger='obstacle_cleared')
                    return
                self.parked_check_until = None
                self.forward_path = None
                if self.retreats >= MAX_RETREATS:
                    return self.retreat_limit('retreat_attempt_limit')
            # Measurements must be acquired after the latest stop confirmation.
            if n.live.scan_ns <= ack or n.live.odom_ns <= ack:
                return
        geometry = self.retreat_geometry()
        if geometry is None:
            return self.stop('retreat_deviated')
        progress, drift = geometry
        remaining = MAX_DISTANCE-self.retreated_m-progress
        if remaining <= 0.:
            return self.retreat_limit('retreat_distance_limit')
        issue = self.rear_issue(remaining, drift, now)
        if issue:
            reason, detail = issue
            if reason == 'rear_obstacle':
                return self.rear_escape(detail)
            if reason != 'rear_coverage':
                return self.stop(reason, **detail)
            if self.phase != 'rear_wait':
                return self.wait_rear(detail, clock)
            self.confirm_clear(n.live.scan_ns, False)
            self.wait_detail = detail
            return
        if self.phase == 'rear_wait' and not self.confirm_clear(n.live.scan_ns, True):
            return
        if self.phase == 'retreat' and self.check_forward(preview, clock, now):
            return self.backed(progress)
        if self.phase != 'retreat':
            resumed = self.start_odom is not None
            if not resumed:
                self.retreats += 1
                self.start_odom = n.live.last_odom_pose
                self.retreat_time_left = RETREAT_COMMAND_LIMIT_S
            elif self.retreat_time_left <= 0.:
                return self.retreat_limit('retreat_timeout')
            self.retreat_deadline = clock+self.retreat_time_left
            n.live.begin(reverse=True, manual=True)
            self.phase, self.phase_deadline = 'retreat', self.retreat_deadline
            n.emit('avoid_backing', attempt=self.retreats, max_distance_mm=round(1000*remaining),
                   reverse_budget_ms=round(1000*self.retreat_time_left),
                   **({'resumed':True} if resumed else {}))
        cmd = Twist()
        cmd.linear.x = -SPEED
        n.live.manual_command(cmd)
