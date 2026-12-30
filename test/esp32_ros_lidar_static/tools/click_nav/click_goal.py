"""Fast RViz goal intake. Lifecycle, map and localization run independently."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path as FilePath
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException, await_or_execute
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from clearance_params import COLLISION_HORIZON_S, PADDED_RADIUS_M, ROBOT_RADIUS_M
from retry_mailbox import RetryMailbox
from control_mailbox import atomic
from web_mailbox import (MANUAL_LEASE_NS, MANUAL_VELOCITIES, fresh, manual_stop_path,
                         read_manual_lease, take_request, TURN_TRIAL_LIMIT_NS, TURN_TRIAL_RAD_S)

NS = '/demo_nav'
REVERSE_BT = str(FilePath(__file__).with_name('reverse_once.xml'))
MANUAL_MAP_AGE_NS = 500_000_000


def timestamp(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


def disk_sweep_hits_cell(x, y, dx, dy, res, i, j, radius=PADDED_RADIUS_M):
    """Test the swept disk against the square cell, without adding a cell-wide margin."""
    left, bottom = i*res-x, j*res-y
    right, top = left+res, bottom+res
    r2 = radius**2
    length2 = dx*dx+dy*dy
    for u, v in ((0., 0.), (dx, dy)) if length2 else ((0., 0.),):
        if max(left-u, u-right, 0.)**2 + max(bottom-v, v-top, 0.)**2 <= r2:
            return True
    if not length2:
        return False
    # If the segment crosses the cell, the x, y and segment-normal projections overlap.
    corners = ((left,bottom), (left,top), (right,bottom), (right,top))
    if (left <= max(0., dx) and right >= min(0., dx) and
            bottom <= max(0., dy) and top >= min(0., dy)):
        normal = [dx*v-dy*u for u,v in corners]
        if min(normal) <= 0. <= max(normal):
            return True
    # For disjoint shapes the closest pair is an endpoint or a cell corner.
    for u,v in corners:
        t = max(0.,min(1.,(u*dx+v*dy)/length2))
        if (u-t*dx)**2+(v-t*dy)**2 <= r2:
            return True
    return False


def manual_block_at(grid, pose, velocity):
    """Return the first conflicting cell in the swept disk, or None for clear."""
    p = pose.translation
    length = velocity * COLLISION_HORIZON_S
    heading = yaw(pose.rotation)
    return sweep_block_at(grid, p.x, p.y, length*math.cos(heading), length*math.sin(heading))


def opening_from_cell(x, y, res, i, j, ux, uy, radius):
    """True for a shallow start overlap entirely behind the direction of travel."""
    left, bottom = i*res-x, j*res-y
    right, top = left+res, bottom+res
    nearest = math.hypot(max(left, -right, 0.), max(bottom, -top, 0.))
    if not ROBOT_RADIUS_M-.005 <= nearest <= radius:
        return False
    # If every corner is behind the motion plane, every point of the square
    # gets farther from the robot along the straight segment. Keep this true
    # for the same +/-0.15 rad heading variation guarded by the short retreat.
    return all(-a*ux-b*uy > math.tan(.15)*abs(-a*uy+b*ux)+.005
               for a in (left, right) for b in (bottom, top))


def sweep_block_at(grid, x, y, dx, dy, *, occupied_only=False, radius=PADDED_RADIUS_M,
                   departing=False):
    m = grid.metadata
    res, w, h = m.resolution, m.size_x, m.size_y
    origin = m.origin.position
    a = yaw(m.origin.orientation)
    if not all(map(math.isfinite, (x, y, dx, dy, origin.x, origin.y, a))) or not .005 <= res <= .10:
        return {'cause': 'invalid_geometry'}
    if w <= 0 or h <= 0 or len(grid.data) != w*h:
        return {'cause': 'invalid_geometry'}
    c, s = math.cos(a), math.sin(a)
    x, y = x-origin.x, y-origin.y
    x, y = c*x+s*y, -s*x+c*y
    dx, dy = c*dx+s*dy, -s*dx+c*dy
    distance = math.hypot(dx, dy) if departing else 0.
    ux, uy = (dx/distance, dy/distance) if distance else (0., 0.)
    for j in range(math.floor((min(y,y+dy)-radius)/res), math.floor((max(y,y+dy)+radius)/res)+1):
        for i in range(math.floor((min(x,x+dx)-radius)/res), math.floor((max(x,x+dx)+radius)/res)+1):
            outside = not (0 <= i < w and 0 <= j < h)
            # Only hard obstacles and unknown cells; the sweep already accounts for the footprint.
            value = None if outside else grid.data[j*w+i]
            if (occupied_only and (outside or value != 254)) or (not outside and value < 254):
                continue
            if not disk_sweep_hits_cell(x, y, dx, dy, res, i, j, radius):
                continue
            if distance and value == 254 and opening_from_cell(x, y, res, i, j, ux, uy, radius):
                continue
            if outside:
                return {'cause':'outside_map', 'cell':[i,j]}
            u, v = (i+.5)*res-x, (j+.5)*res-y
            return {'cause':'unknown_cell' if value == 255 else 'occupied_cell', 'cell':[i,j],
                    'cell_cost':value, 'cell_center_mm':round(math.hypot(u,v)*1000, 1)}
    return None


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def cell(data, w, h, res, origin, point):
    """Return None outside the grid; map origin can have nonzero yaw."""
    x, y = point.x-origin.position.x, point.y-origin.position.y
    a = yaw(origin.orientation)
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(a) and res > 0):
        return None
    c, s = math.cos(a), math.sin(a)
    i, j = math.floor((c*x+s*y)/res), math.floor((-s*x+c*y)/res)
    return data[j*w+i] if 0 <= i < w and 0 <= j < h else None


def clear_rear_line(costs, base, goal):
    """Prefer reverse for a direct approach within 30 degrees of the tail."""
    start, meta = base.translation, costs.metadata
    dx, dy = goal.x-start.x, goal.y-start.y
    distance = math.hypot(dx, dy)
    heading = yaw(base.rotation)
    rear = -(dx*math.cos(heading) + dy*math.sin(heading))
    if (not math.isfinite(distance) or distance <= .035 or
            not rear >= math.cos(math.pi/6)*distance or not 0. < meta.resolution < math.inf):
        return False
    steps = math.ceil(4*distance/meta.resolution)
    point = type(goal)()
    for i in range(steps+1):
        point.x, point.y = start.x+dx*i/steps, start.y+dy*i/steps
        value = cell(costs.data,meta.size_x,meta.size_y,meta.resolution,meta.origin,point)
        if value is None or value >= 253:
            return False
    return True


def grid_geometry(width, height, resolution, origin):
    return width, height, resolution, origin.position.x, origin.position.y, yaw(origin.orientation)


def compatible_grid(a, b):
    return a is not None and b is not None and a[:2] == b[:2] and all(
        math.isclose(v, w, abs_tol=1e-6) for v, w in zip(a[2:], b[2:]))


class ClickGoal(Node):
    def __init__(self, execute, exchange_dir=None, observe_only=False, web=False, manual=False,
                 ticket_dir=None, recover_io=False, *, turn_trial=False, auto_avoid=False):
        super().__init__('click_goal')
        self.execute = execute
        self.current_map = self.costmap = self.manual_costmap = self.pose = self.map_geometry = None
        self.active = self.cancel_pending = False
        self.cancellation = None
        self.active_target = self.interrupted_target = self.retry_target = None
        self.retry = RetryMailbox(FilePath(exchange_dir)) if exchange_dir and not observe_only else None
        self.goal_handle = self.state_pending = None
        self.lifecycle_at = self.state_pending_at = 0.
        self.ready = False
        self.observe_only = observe_only
        self.event_log = FilePath(exchange_dir)/'events.jsonl' if exchange_dir else None
        self.web_dir = FilePath(exchange_dir) if web and exchange_dir and not observe_only else None
        self.manual_enabled = manual and self.web_dir is not None
        self.turn_trial = turn_trial and self.manual_enabled
        self.manual_press = self.manual_last = self.manual_reason = self.manual_detail = None
        self.manual_escape = False
        self.manual_lease = None
        self.pose_stamp_ns = 0
        self.report_at = time.monotonic()+3.0
        self.started = 0
        self.serial = 0
        self.first_plan = self.first_command = False
        self.action_type = NavigateToPose if execute else ComputePathToPose
        self.action = ActionClient(self, self.action_type, NS+('/navigate_to_pose' if execute else '/compute_path_to_pose'))
        self.lifecycle = self.create_client(GetState, NS+('/bt_navigator/get_state' if execute else '/planner_server/get_state'))
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.events = self.create_publisher(String, '/nav_click/status', latched)
        self.create_subscription(OccupancyGrid, NS+'/map', self.on_map, latched)
        self.create_subscription(Costmap, NS+'/global_costmap/costmap_raw', self.on_costmap, latched)
        self.create_subscription(PoseStamped, '/goal_pose', self.submit, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.on_point, 10)
        self.create_subscription(Empty, '/nav_click/cancel', self.cancel, 10)
        from nav_msgs.msg import Path
        self.plan_publisher = self.create_publisher(Path, NS+'/plan', 10) if auto_avoid else None
        self.plan_after_ns = 0
        self.create_subscription(Path, NS+('/planner_candidate' if auto_avoid else '/plan'), self.on_plan, 10)
        self.command_sub = None
        if execute:
            self.command_sub = self.create_subscription(Twist, NS+'/chassis_cmd', self.on_command, 1)
        self.live = None
        if exchange_dir:
            from live_control import LiveControl
            self.live = LiveControl(self, exchange_dir, self.abort_live, ticket_dir=ticket_dir,
                                    recover_io=recover_io and not observe_only, turn_trial=self.turn_trial)
        self.avoid = None
        if auto_avoid and self.live and self.execute and not self.observe_only:
            from obstacle_recovery import Recovery
            probe = ActionClient(self, ComputePathToPose, NS+'/compute_path_to_pose')
            self.avoid = Recovery(self, sweep_block_at, yaw, probe)
            self.create_subscription(Path, NS+'/lookahead_collision_arc', self.avoid.on_arc, 5)
            self.create_timer(.04, self.avoid.tick)
        self.create_timer(.1, self.update_readiness)
        if self.live and (self.manual_enabled or self.avoid):
            self.create_subscription(Costmap, NS+'/local_costmap/costmap_raw', self.on_manual_costmap, latched)
            if self.manual_enabled:
                self.create_timer(.04, self.manual_update)
        self.emit('starting')

    def on_map(self, msg):
        valid = msg.header.frame_id == 'map' and msg.info.width > 0 and msg.info.height > 0
        geometry = grid_geometry(msg.info.width, msg.info.height, msg.info.resolution, msg.info.origin) if valid else None
        # SLAM republishes full maps, even with the same geometry. Clicks check
        # the newest occupancy grid immediately; only a resize invalidates the
        # current costmap while Nav2 catches up to the new geometry.
        if not compatible_grid(self.map_geometry, geometry):
            self.costmap = self.manual_costmap = None
        self.current_map = msg if valid else None
        self.map_geometry = geometry

    def costmap_matches_map(self, msg):
        meta = msg.metadata
        geometry = grid_geometry(meta.size_x, meta.size_y, meta.resolution, meta.origin)
        return msg.header.frame_id == 'map' and compatible_grid(self.map_geometry, geometry)

    def on_costmap(self, msg):
        if self.costmap_matches_map(msg):
            self.costmap = msg

    def on_manual_costmap(self, msg):
        self.manual_costmap = msg if self.costmap_matches_map(msg) else None

    def state_result(self, future):
        if future is not self.state_pending:
            return
        self.state_pending = None
        try:
            self.lifecycle_at = time.monotonic() if future.result().current_state.id == 3 else 0.
        except Exception:
            self.lifecycle_at = 0.

    def update_readiness(self):
        now = time.monotonic()
        if self.state_pending is not None and now-self.state_pending_at >= .75:
            # A lost get_state reply must not leave the read-only startup probe stuck.
            self.lifecycle.remove_pending_request(self.state_pending)
            self.state_pending = None
            self.get_logger().warning('Nav2 get_state reply timed out; polling again')
        if self.state_pending is None and self.lifecycle.service_is_ready():
            self.state_pending = self.lifecycle.call_async(GetState.Request())
            self.state_pending_at = now
            self.state_pending.add_done_callback(self.state_result)
        try:
            pose = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
            self.pose, self.pose_stamp_ns = pose.transform, timestamp(pose.header.stamp)
        except Exception:
            self.pose, self.pose_stamp_ns = None, 0
        checks = self.readiness_checks()
        ready = all(checks.values())
        if ready != self.ready:
            self.ready = ready
            self.emit('ready' if ready else 'unavailable', **({} if ready else self.waiting_for(checks)))
        if self.web_dir:
            self.web_update(checks)
        self.update_retry(ready)
        if self.live and not self.active and not self.avoiding() and not self.manual_press:
            self.live.recover()
        if not ready and not self.active and time.monotonic() >= self.report_at:
            self.report_at = time.monotonic()+4.0
            self.emit('waiting', **self.waiting_for(checks))

    def avoiding(self):
        return self.avoid is not None and self.avoid.phase is not None

    # 网页提交的是地图坐标或控制请求；ROS 节点读取本机请求后再生成对应的目标消息。
    def web_update(self, checks):
        request = take_request(self.web_dir)
        if request and request['serial'] == self.serial:
            action = request['action']
            if action == 'cancel':
                self.cancel(None)
            elif not self.active and not self.avoiding() and not self.manual_press and all(checks.values()):
                x, y = float(request['x']), float(request['y'])
                if action == 'point':
                    msg = PointStamped()
                    msg.header.frame_id, msg.point.x, msg.point.y = 'map', x, y
                    self.on_point(msg)
                elif action == 'pose':
                    msg = PoseStamped()
                    msg.header.frame_id, msg.pose.position.x, msg.pose.position.y = 'map', x, y
                    angle = request['yaw']
                    msg.pose.orientation.z, msg.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
                    self.submit(msg)
            else:
                self.reject('navigation not ready')
        try:
            target = self.active_target or (self.avoid.target if self.avoid else None) or self.retry_target
            pos = target[0].pose.position if target else None
            atomic(self.web_dir/'web-nav.json', {'ns':time.time_ns(), 'serial':self.serial,
                   'active':self.active or self.avoiding(), 'avoid_phase':self.avoid.phase if self.avoid else None,
                   'ready':not self.active and not self.avoiding() and not self.manual_press and all(checks.values()) and
                   (self.live is None or self.live.ready()), 'pending':[k for k,v in checks.items() if not v],
                   'target':[pos.x,pos.y] if pos else None,
                   'manual_ready':self.manual_ready(), 'manual_press':self.manual_press,
                   'manual_last':self.manual_last, 'manual_reason':self.manual_reason,
                   'manual_detail':self.manual_detail,
                   'bridge':self.live.readiness_report() if self.live else None})
        except OSError:
            pass

    def manual_map_issue(self, now):
        if self.pose is None:
            return 'pose_missing'
        if not fresh(self.pose_stamp_ns, now, limit=MANUAL_MAP_AGE_NS):
            return 'pose_stale'
        if self.manual_costmap is None:
            return 'costmap_missing'
        if not fresh(timestamp(self.manual_costmap.header.stamp), now, limit=MANUAL_MAP_AGE_NS):
            return 'costmap_stale'
        return None

    def manual_ready(self):
        return bool(self.manual_enabled and self.live and not self.manual_press and not self.active
                    and not self.avoiding() and self.live.ready() and self.manual_map_issue(time.time_ns()) is None)

    def stop_manual(self, reason, **details):
        if self.manual_press:
            self.manual_last, self.manual_press = self.manual_press, None
            self.manual_escape = False
            self.manual_reason = reason
            self.manual_detail = details.get('detail')
            self.live.end()
            self.emit('manual_stopped', reason=reason, **details)

    # 键盘不做全局路径规划。每轮检查租约、互斥和局部通行空间，再把车体速度交给公共控制桥。
    def manual_update(self):
        if self.active or self.avoiding():
            return
        if (self.web_dir/'finish').exists():
            return self.stop_manual('session_closed')
        if self.manual_press and manual_stop_path(self.web_dir, self.manual_press).exists():
            return self.stop_manual('released')
        previous = self.manual_lease
        if previous and previous[1]['serial'] != self.serial:
            previous = None
        self.manual_lease, now, sample = read_manual_lease(self.web_dir, self.serial, previous)
        sent, data = self.manual_lease or (None, {})
        if self.manual_press and data.get('press') not in (None, self.manual_press):
            return self.stop_manual('manual_control_changed')
        if not fresh(sent, now, limit=MANUAL_LEASE_NS):
            return self.stop_manual('lease_expired', mailbox=sample,
                                    lease_age_ms=round((now-sent)/1e6, 1) if sent else None)
        if manual_stop_path(self.web_dir, data['press']).exists():
            return self.stop_manual('released')
        if not self.manual_press and (sample != 'received' or data['press'] == self.manual_last
                                      or not self.manual_ready()):
            return
        direction = data['direction']
        v, w = MANUAL_VELOCITIES[direction]
        if self.turn_trial and w:
            if self.manual_press and time.monotonic_ns()-self.started >= TURN_TRIAL_LIMIT_NS:
                return self.stop_manual('turn_trial_complete')
            w = math.copysign(TURN_TRIAL_RAD_S, w)
        issue = self.manual_map_issue(now)
        conflict = {'cause':issue} if issue else manual_block_at(self.manual_costmap, self.pose, v)
        escape = self.avoid and direction == 'back' and not issue and (
            self.manual_escape or (conflict and conflict['cause'] == 'occupied_cell'))
        if escape:
            rear_issue = self.avoid.rear_issue(abs(v)*COLLISION_HORIZON_S, 0., now)
            if rear_issue:
                reason, details = rear_issue
                conflict = {**details, 'cause':reason}
            else:
                conflict = None
        if conflict:
            cost_stamp = timestamp(self.manual_costmap.header.stamp) if self.manual_costmap is not None else None
            detail = {**conflict, 'direction':direction,
                      'pose_age_ms':round((now-self.pose_stamp_ns)/1e6, 1) if self.pose_stamp_ns else None,
                      'costmap_age_ms':round((now-cost_stamp)/1e6, 1) if cost_stamp else None}
            if self.manual_press:
                self.stop_manual('manual_blocked', detail=detail)
            else:
                self.manual_last, self.manual_reason = data['press'], 'manual_blocked'
                self.manual_detail = detail
                self.emit('manual_blocked', reason=self.manual_reason, detail=detail)
            return
        self.manual_escape = bool(escape)
        if not self.manual_press:
            self.clear_retry()
            self.manual_press = data['press']
            self.manual_reason = self.manual_detail = None
            self.started = time.monotonic_ns()
            self.live.begin(manual=True)
            self.emit('manual_started', direction=direction, **({'escape':True} if self.manual_escape else {}))
        if not fresh(sent, limit=MANUAL_LEASE_NS):
            return self.stop_manual('lease_expired', mailbox=sample,
                                    lease_age_ms=round((time.time_ns()-sent)/1e6, 1))
        command = Twist()
        command.linear.x, command.angular.z = v,w
        self.live.manual_command(command)

    # 就绪由地图、定位、导航节点和车辆反馈等条件共同决定，网页只显示这些检查的结果。
    def readiness_checks(self):
        return {
            'map': self.current_map is not None,
            'costmap': self.costmap is not None,
            'map_to_robot_tf': self.pose is not None,
            'nav2_active': time.monotonic()-self.lifecycle_at < 1.0,
            'navigation_action': self.action.server_is_ready(),
            **({'planner_preview': not self.avoid.probe.busy} if self.avoid else {}),
            'robot_io': self.live is None or self.live.ready(),
        }

    def waiting_for(self, checks):
        details = {'pending': [key for key, ok in checks.items() if not ok]}
        if self.live and not checks['robot_io']:
            details['io'] = self.live.readiness_report()
        return details

    def emit(self, event, **extra):
        report = {'event': event, 'goal': self.serial, **extra}
        if self.web_dir or self.event_log:
            report['at_ns'] = time.time_ns()
        output = json.dumps(report, ensure_ascii=False)
        self.events.publish(String(data=output))
        self.get_logger().info(output)
        if self.event_log:
            try:
                with self.event_log.open('a', encoding='utf-8') as log:
                    log.write(output+'\n')
            except OSError:
                pass

    def reject(self, reason):
        self.emit('rejected', reason=reason)

    def on_point(self, msg):
        pose = PoseStamped(header=msg.header)
        pose.pose.position = msg.point
        pose.pose.orientation.w = 1.
        self.submit(pose, auto_reverse=True)

    # 恢复过程中重新判断目标点是否可用，因为原目标在停车后也可能被新的观测占据。
    def goal_observation(self, pose, now):
        """Return (state, costmap stamp) for a retained goal on a current map."""
        grid, costs = self.current_map, self.costmap
        if grid is None or costs is None or not self.costmap_matches_map(costs):
            return 'unavailable', 0
        stamp = timestamp(costs.header.stamp)
        if not fresh(stamp, now, limit=MANUAL_MAP_AGE_NS):
            return 'unavailable', 0
        point = pose.pose.position
        info, meta = grid.info, costs.metadata
        mapped = cell(grid.data, info.width, info.height, info.resolution, info.origin, point)
        cost = cell(costs.data, meta.size_x, meta.size_y, meta.resolution, meta.origin, point)
        if mapped is None or mapped < 0 or cost is None or cost == 255:
            return 'unknown', stamp
        return ('blocked' if mapped != 0 or cost >= 253 else 'clear'), stamp

    # 地图目标先检查边界、占据和代价，再提交 Nav2 Action。路线显示或 Action 接受都不表示已经发车。
    def submit(self, pose, *, auto_reverse=False, continuation=False):
        if self.observe_only:
            return self.reject('observe-only: motion is disabled')
        start = time.monotonic_ns()
        if pose.header.frame_id != 'map':
            return self.reject('use map frame')
        if self.active or self.avoiding() or self.manual_press:
            return self.reject('navigation busy; cancel first')
        grid, costs = self.current_map, self.costmap
        if grid is None:
            return self.reject('map not loaded')
        # Occupied/unknown stays an immediate rejection even when localization is not ready.
        pos = pose.pose.position
        value = cell(grid.data, grid.info.width, grid.info.height, grid.info.resolution, grid.info.origin, pos)
        if value is None or value != 0:
            return self.reject('outside map' if value is None else 'unknown cell' if value < 0 else 'occupied cell')
        if ((not continuation and not self.ready) or costs is None or time.monotonic()-self.lifecycle_at >= 1.0
                or (self.live and not self.live.ready()) or (self.avoid and self.avoid.probe.busy)):
            return self.emit('rejected', reason='navigation not ready', **self.waiting_for(self.readiness_checks()))
        meta = costs.metadata
        cost = cell(costs.data, meta.size_x, meta.size_y, meta.resolution, meta.origin, pos)
        if cost is None or cost >= 253:
            return self.reject('blocked by costmap')
        q = pose.pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not math.isfinite(norm) or abs(norm-1.) > .01:
            return self.reject('invalid goal orientation')
        reverse = (not continuation and auto_reverse and self.live is not None and self.pose is not None
                   and clear_rear_line(costs,self.pose,pos))
        target = pose, auto_reverse
        pose = deepcopy(pose)  # Preserve the original target for replanning after a loss.
        if reverse:
            pose.pose.orientation = self.pose.rotation
        elif auto_reverse and self.pose is not None:
            base = self.pose.translation
            angle = math.atan2(pos.y-base.y, pos.x-base.x)
            pose.pose.orientation.z = math.sin(angle/2)
            pose.pose.orientation.w = math.cos(angle/2)
        pose.pose.position.z = 0.
        pose.header.stamp = self.get_clock().now().to_msg()
        self.plan_after_ns = timestamp(pose.header.stamp)
        if not continuation:
            self.serial += 1
            if self.avoid:
                self.avoid.reset()
        self.active = True
        self.cancel_pending = self.first_command = self.first_plan = False
        self.cancellation = None
        self.started = start
        goal = self.action_type.Goal(pose=pose) if self.execute else self.action_type.Goal(goal=pose, planner_id='GridBased')
        if reverse:
            goal.behavior_tree = REVERSE_BT
        try:
            pending = self.action.send_goal_async(goal)
        except Exception as exc:
            self.active = False
            return self.reject(f'failed to send goal: {exc}')
        self.clear_retry()
        self.active_target = target
        self.emit('avoid_submitted' if continuation else 'submitted', elapsed_ms=self.elapsed(),
                  travel='reverse' if reverse else 'forward')
        if self.live:
            self.live.begin(reverse=reverse)
        pending.add_done_callback(self.accepted)
        return True

    def elapsed(self):
        return round((time.monotonic_ns()-self.started)/1e6, 3)

    # 接受回调表示 Nav2 接到目标；是否已有速度经过控制桥，要到后续事件才能确认。
    def accepted(self, future):
        try:
            self.goal_handle = future.result()
            if self.goal_handle.accepted:
                self.emit('accepted', elapsed_ms=self.elapsed())
                self.goal_handle.get_result_async().add_done_callback(self.finished)
                if self.cancel_pending:
                    self.goal_handle.cancel_goal_async()
                return
            self.reject('Nav2 rejected goal')
        except Exception as exc:
            self.reject(str(exc))
        self.goal_handle = None
        self.active = False
        self.active_target = self.interrupted_target = None
        if self.live:
            self.live.end()

    # 导航结果和实体停车分开处理。结束时先让控制桥停发速度并请求停车，再解释成功、取消或中止。
    def finished(self, future):
        self.goal_handle = None
        self.active = False
        was_moving = self.live and self.live.was_forwarded
        reverse = self.live and self.live.reverse
        if self.live:
            self.live.end()
        try:
            result = future.result()
            if (self.avoid and self.avoid.phase == 'goal_wait' and self.cancellation and
                    self.cancellation['source'] == 'goal_occupied'):
                return  # The parked recovery owns the original target now.
            if (self.avoid and not self.cancel_pending and result.status == GoalStatus.STATUS_ABORTED
                    and self.avoid.accept_abort(self.active_target, was_moving, reverse)):
                return
            if self.avoid:
                self.avoid.reset()
            cancelled = result.status == GoalStatus.STATUS_CANCELED
            detail = {'cancellation': self.cancellation} if cancelled and self.cancellation else {}
            self.emit('finished', action_status=result.status, elapsed_ms=self.elapsed(), **detail)
            if cancelled and self.interrupted_target is not None:
                self.retry_target = self.interrupted_target
        except Exception as exc:
            if self.avoid and self.avoid.phase == 'goal_wait':
                self.avoid.stop('replan_unavailable')
            self.reject(str(exc))
        finally:
            self.active_target = self.interrupted_target = None

    def update_retry(self, ready):
        if self.retry is None:
            return
        if self.live.state == 'failed':
            self.clear_retry()
        elif self.retry_target is None or not ready or self.active:
            self.retry.revoke()
        elif self.retry.open(self.serial):
            self.emit('retry_ready')
        elif self.retry.take():
            # Recheck after reading the Windows request. A click while unready is discarded.
            self.live.inspect_owner()
            if not all(self.readiness_checks().values()):
                return self.emit('retry_rejected', reason='navigation not ready')
            pose, auto_reverse = self.retry_target
            self.clear_retry()
            self.emit('retry_requested')
            self.submit(pose, auto_reverse=auto_reverse)

    def clear_retry(self):
        self.retry_target = self.interrupted_target = None
        if self.retry:
            self.retry.revoke()

    def abort_live(self, reason, *, retryable=False, **io):
        if self.avoid:
            self.avoid.stop('feedback_not_ready')
        self.stop_manual('manual_io', detail={'cause':reason, 'blocked_by':io.get('blocked_by', [])})
        self.emit('motion_interrupted', reason=reason, **({'io': io} if io else {}))
        if retryable and self.retry and self.active and not self.cancel_pending:
            self.interrupted_target = self.active_target
        self.cancel_active(source='bridge', reason=reason, io=io)

    def cancel(self, _msg):
        if self.avoid:
            self.avoid.stop('operator')
        self.stop_manual('released')
        self.clear_retry()
        self.cancel_active(source='operator')

    def cancel_active(self, *, source, reason=None, io=None):
        if self.live:
            self.live.end()
        if self.active:
            if not self.cancel_pending:
                self.cancellation = {'source': source}
                if reason:
                    self.cancellation['reason'] = reason
                if io:
                    self.cancellation['io'] = io
            self.cancel_pending = True
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.emit('cancel_requested', **({'reason': 'operator'} if source == 'operator' else {}))

    def on_plan(self, msg):
        if self.plan_publisher:
            # A late preview message may still be queued after the probe result.
            if not self.active or timestamp(msg.header.stamp) < self.plan_after_ns:
                return
            self.plan_publisher.publish(msg)
        if self.avoid:
            self.avoid.on_plan(msg)
        if self.active and msg.poses and not self.first_plan:
            self.first_plan = True
            self.emit('path', elapsed_ms=self.elapsed(), points=len(msg.poses))
        elif self.avoid and self.active and self.first_plan and msg.poses:
            self.emit('avoid_path_updated', elapsed_ms=self.elapsed(), points=len(msg.poses))

    def on_command(self, msg, info):
        if self.active and self.live:
            self.live.command(msg, info)
        if self.active and not self.first_command and (msg.linear.x or msg.angular.z):
            self.first_command = True
            self.emit('first_command', elapsed_ms=self.elapsed())


class CommandExecutor(SingleThreadedExecutor):
    """This installed Humble executor otherwise drops DDS MessageInfo."""
    def __init__(self, command_sub):
        super().__init__()
        self.command_sub = command_sub

    def _take_subscription(self, sub):
        if sub is self.command_sub:
            with sub.handle:
                return sub.handle.take_message(sub.msg_type, sub.raw)
        return super()._take_subscription(sub)

    async def _execute_subscription(self, sub, taken):
        if sub is self.command_sub:
            if taken is not None:
                await await_or_execute(sub.callback, *taken)
        else:
            await super()._execute_subscription(sub, taken)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--exchange-dir')
    parser.add_argument('--ticket-dir', help='Windows side of the authenticated control mailbox')
    parser.add_argument('--observe-only', action='store_true')
    parser.add_argument('--recover-io', action='store_true')
    parser.add_argument('--web', action='store_true')
    parser.add_argument('--manual', action='store_true')
    parser.add_argument('--turn-trial', action='store_true')
    parser.add_argument('--auto-avoid', action='store_true')
    args = parser.parse_args()
    if args.manual and (not args.web or not args.exchange_dir or args.observe_only):
        parser.error('--manual requires a web drive session')
    if args.turn_trial and not args.manual:
        parser.error('--turn-trial requires --manual')
    if args.ticket_dir and not args.exchange_dir:
        parser.error('--ticket-dir requires --exchange-dir')
    rclpy.init()
    node = ClickGoal(args.execute, args.exchange_dir, args.observe_only, args.web, args.manual,
                     ticket_dir=args.ticket_dir, recover_io=args.recover_io, turn_trial=args.turn_trial,
                     auto_avoid=args.auto_avoid)
    executor = CommandExecutor(node.command_sub)
    try:
        rclpy.spin(node, executor=executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()



