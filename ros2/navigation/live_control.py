"""Bridge resident Nav2 output to the already authenticated wireless gateway."""
import json
import math
from pathlib import Path
import time
import uuid

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from control_mailbox import atomic
from drive_stop_report import DriveStopRecorder, LINK_STOPS
from web_mailbox import TURN_TRIAL_RAD_S

ODOM_MAX_NS = 260_000_000
SCAN_MAX_NS = 350_000_000
# Allow a short delivery jitter only after an automatic Nav2 goal has sent
# its first motion command. Arming, parking and direct bridge motion keep
# the stricter limits above.
NAV_ODOM_MAX_NS = 300_000_000
NAV_SCAN_MAX_NS = 400_000_000
CMD_MAX_NS = 120_000_000
# The ESP32 publishes diagnostics about once a second. This window only labels
# diagnostic freshness; odom, scan and command gates keep their own limits.
BASE_REPORT_NS = 2_500_000_000
VEHICLE_STOP_REPORT_NS = 2_500_000_000
VEHICLE_STATUS_NS = 500_000_000
RECOVERY_SETTLE_NS = 600_000_000
RECOVERY_ACK_NS = 8_000_000_000
# Retry authenticated parking only, with bounded backoff after a missing STOP reply.
RECOVERY_STOP_BACKOFF_NS = (4_000_000_000, 7_000_000_000)
RECOVERY_STOP_RETRY_WINDOW_NS = 30_000_000_000
# Readers from a stopped Agent can persist in DDS discovery for >20 seconds.
# This is a parked-only grace period; motion freshness limits are unchanged.
RECOVERY_DISCOVERY_NS = 30_000_000_000


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


def fresh(now, stamp, limit):
    return bool(stamp and 0 <= now-stamp <= limit)


def valid_twist(msg):
    x, y, z = msg.linear.x, msg.linear.y, msg.linear.z
    a, b, w = msg.angular.x, msg.angular.y, msg.angular.z
    return y == z == a == b == 0 and math.isfinite(x) and math.isfinite(w) and abs(x) <= .090001 and abs(w) <= 10.


class LiveControl:
    def __init__(self, node, exchange_dir, fault, *, ticket_dir=None, recover_io=False, turn_trial=False):
        self.node, self.fault = node, fault
        self.request_seq = 0
        self.reverse = self.manual = False
        self.turn_trial = turn_trial
        self.ticket_dir = Path(ticket_dir or exchange_dir)
        self.wheel_log = Path(exchange_dir)/'wheel_feedback.jsonl'
        self.drive_stop = DriveStopRecorder(exchange_dir)
        self.trace_until_ns = 0
        self.base_stamp_ns = 0
        self.base = None
        self.fault_occurrence = 0
        self.state = 'idle'
        self.recover_io = recover_io
        self.recovery_attempts = self.recovery_retry_at = self.recovery_retry_until = 0
        self.recovery_ack_ns = 0
        self.recovery_candidate = None
        self.recovery_healthy_since = None
        self.recovery_stop_confirmed = self.recovery_requires_parked_report = False
        self.last_scan = self.last_odom_pose = None
        self.last_stop_ack_ns = 0
        self.odom_ns = self.scan_ns = self.cmd_ns = self.sent_ns = self.arm_ack_ns = 0
        self.odom_rx_ns = self.scan_rx_ns = self.cmd_rx_ns = self.tick_at = 0
        self.latest = None
        self.ticket = None
        self.owner = self.bound_owner = None
        self.was_forwarded = False
        self.first_forwarded_ns = 0
        self.vehicle_stop = None
        self.pub = node.create_publisher(TwistStamped,'/robot/cmd_vel_stamped', qos_profile_sensor_data)
        node.create_subscription(Odometry, '/odom', self.odom, qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, '/diagnostics', self.wheel_feedback, qos_profile_sensor_data)
        node.create_timer(.10, self.inspect_owner)
        node.create_timer(.02, self.tick)

    def odom(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) == ('odom','base_link'):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            if all(map(math.isfinite, (p.x,p.y,q.x,q.y,q.z,q.w))) and abs(math.hypot(q.x,q.y,q.z,q.w)-1) < .01:
                source = stamp_ns(msg.header.stamp)
                if source > self.odom_ns:
                    self.odom_ns, self.odom_rx_ns = source, time.time_ns()
                    self.last_odom_pose = msg.pose.pose

    def scan(self, msg):
        if msg.header.frame_id == 'laser_frame' and any(math.isfinite(r) for r in msg.ranges):
            source = stamp_ns(msg.header.stamp)
            if source > self.scan_ns:
                self.scan_ns, self.scan_rx_ns = source, time.time_ns()
                self.last_scan = msg

    # 保存底板回报，用于判断故障、是否使能和停车是否已得到确认。
    def wheel_feedback(self, msg):
        now = time.time_ns()
        stamp = stamp_ns(msg.header.stamp)
        for status in msg.status:
            if status.name == 'robot_base/drive_stop':
                values = {pair.key: pair.value for pair in status.values}
                event = self.drive_stop.record(values, stamp, now, self.node.serial, self.state)
                if event is not None:
                    self.observe_vehicle_stop(event, now)
                continue
            if status.name != 'robot_base/telemetry':
                continue
            values = {pair.key: pair.value for pair in status.values}
            if (stamp > self.base_stamp_ns and fresh(now, stamp, BASE_REPORT_NS) and
                    status.level < DiagnosticStatus.STALE and values.get('uart_link') == '1' and
                    values.get('epoch_synced') == '1'):
                try:
                    faults, armed, age = (int(values[k]) for k in ('faults','arm','status_age_ms'))
                except (KeyError, ValueError):
                    pass
                else:
                    if 0 <= faults <= 0xffff and armed in (0,1) and 0 <= age <= 500:
                        old = self.base['faults'] if self.base else 0
                        if faults and faults != old:
                            self.fault_occurrence += 1
                        occurrence = self.fault_occurrence if faults else None
                        goal = (self.base['goal'] if faults == old else self.node.serial) if faults else None
                        self.base_stamp_ns = stamp
                        self.base = {'faults':faults,'armed':bool(armed),'goal':goal,'occurrence':occurrence}
                        if faults and faults != old:
                            self.node.clear_retry()
                            if self.state in ('planning','arming','driving'):
                                self.fail('STM32 fault latched', **self.readiness_report(now=now))
                            self.node.emit('base_fault', base=self.base)
                        elif old and not faults:
                            self.node.emit('base_fault_cleared')
            if ('wheel_trace_v1' not in values or
                    (now > self.trace_until_ns and self.state not in ('planning','arming','driving','stopping'))):
                continue
            entry = {'goal': self.node.serial, 'received_ns': now, 'stamp_ns': stamp,
                     'bridge_state': self.state, 'values': values}
            try:
                with self.wheel_log.open('a', encoding='utf-8') as log:
                    log.write(json.dumps(entry, separators=(',', ':'))+'\n')
            except OSError:
                pass

    def inspect_owner(self):
        infos = self.node.get_publishers_info_by_topic('/demo_nav/chassis_cmd')
        self.owner = (bytes(infos[0].endpoint_gid) if len(infos) == 1 and
                      (infos[0].node_name,infos[0].node_namespace) == ('controller_server','/demo_nav') else None)
        pub = self.node.get_publishers_info_by_topic('/robot/cmd_vel_stamped')
        if len(pub) != 1 or pub[0].node_name != self.node.get_name() or (self.owner is not None and not any(self.owner)):
            self.owner = None

    def healthy(self, now):
        return (not (self.base and self.base['faults']) and self.owner is not None and
                fresh(now,self.odom_ns,ODOM_MAX_NS) and
                fresh(now,self.scan_ns,SCAN_MAX_NS) and self.pub.get_subscription_count() == 1)

    # 就绪、ARM 和手动用较严格的反馈时限；自动目标实际开始转发后使用单独的行驶时限。
    def motion_feedback_limits(self):
        if self.state == 'driving' and self.was_forwarded and not self.manual:
            return NAV_ODOM_MAX_NS, NAV_SCAN_MAX_NS
        return ODOM_MAX_NS, SCAN_MAX_NS

    def motion_feedback_fresh(self, now):
        odom_limit, scan_limit = self.motion_feedback_limits()
        return fresh(now,self.odom_ns,odom_limit) and fresh(now,self.scan_ns,scan_limit)

    def ready(self):
        return self.state == 'idle' and self.healthy(time.time_ns())

    def readiness_report(self, *, now=None, readers=None):
        now = time.time_ns() if now is None else now
        readers = self.pub.get_subscription_count() if readers is None else readers
        blocked = ['base_fault_latched'] if self.base and self.base['faults'] else []
        if self.state == 'failed':
            if self.recovery_stop_confirmed:
                blocked.append('link_recovery_restart_required')
            else:
                blocked.append('stop_unconfirmed_awaiting_feedback' if self.stop_confirmation_allowed(time.monotonic_ns())
                               else 'stop_unconfirmed_restart_required')
        elif self.state == 'recovering':
            blocked.append('recovering_link')
        elif self.state == 'stopping':
            blocked.append('waiting_for_stop_ack')
        if readers != 1:
            blocked.append('duplicate_command_readers' if readers > 1 else 'command_reader_missing')
        odom_limit, scan_limit = self.motion_feedback_limits()
        if not fresh(now,self.odom_ns,odom_limit):
            blocked.append('odom_stale')
        if not fresh(now,self.scan_ns,scan_limit):
            blocked.append('lidar_stale')
        if self.owner is None:
            blocked.append('controller_owner_missing')
        return {
            'bridge_state': self.state,
            'blocked_by': blocked,
            'controller_owner': self.owner is not None,
            'odom_age_ms': round((now-self.odom_ns)/1e6, 1) if self.odom_ns else None,
            'scan_age_ms': round((now-self.scan_ns)/1e6, 1) if self.scan_ns else None,
            'feedback_limits_ms': {'odom':odom_limit/1e6, 'scan':scan_limit/1e6},
            'wheel_command_readers': readers,
            'recovery_stop_confirmed': self.recovery_stop_confirmed,
            'recovery_seconds_left': (max(0, math.ceil((self.until-now)/1e9))
                                      if self.state == 'recovering' and self.recovery_ack_ns else None),
            'base': {**self.base, 'fresh':fresh(now,self.base_stamp_ns,BASE_REPORT_NS)} if self.base else None,
        }

    def issue(self, action, until, **extra):
        ticket = uuid.uuid4().hex
        seq = self.request_seq + 1
        atomic(self.ticket_dir/f'request-{seq:012d}.json', {'id':ticket,'action':action,'until':until, **extra})
        self.request_seq = seq
        return ticket

    def ask(self, action, **extra):
        self.request_at_ns = time.time_ns()
        self.until = self.request_at_ns + {'arm':350_000_000, 'stop':1_500_000_000,
                                          'recover_stop':RECOVERY_ACK_NS}[action]
        self.ticket = self.issue(action, self.until, **extra)

    def observe_vehicle_stop(self, event, now):
        at = event['estimated_stop_ns']
        if (self.state != 'driving' or self.manual or not self.node.active or self.vehicle_stop or
                not self.first_forwarded_ns or event['phase'] != 'ACTIVE' or event['reason'] not in LINK_STOPS or
                at < self.first_forwarded_ns or not fresh(now, at, VEHICLE_STOP_REPORT_NS)):
            return
        until = now + VEHICLE_STATUS_NS
        try:
            ticket = self.issue('status', until)
        except OSError:
            return
        self.vehicle_stop = (ticket, now, until, self.node.serial, event)

    # 停车确认必须与本轮停止请求对应。早一轮的成功回执不能替代本轮反馈。
    def confirmed_vehicle_stop(self, reply, now):
        ticket, requested, until, goal, event = self.vehicle_stop
        if now > until or self.manual or not self.node.active or self.node.serial != goal:
            self.vehicle_stop = None
        elif isinstance(reply, dict) and reply.get('id') == ticket:
            self.vehicle_stop = None
            ack = reply.get('ack_ns')
            if (type(ack) is int and requested <= ack <= now and
                    reply.get('accepted') is True and reply.get('state') == 'DISARMED'):
                return event
        return None

    def begin(self, *, reverse=False, manual=False):
        self.recovery_attempts = self.recovery_retry_at = self.recovery_retry_until = 0
        self.recovery_candidate = None
        self.recovery_ack_ns = 0
        self.recovery_stop_confirmed = False
        self.reverse, self.manual = reverse, manual
        self.bound_owner = self.owner
        self.state = 'planning'
        self.cmd_ns = self.sent_ns = self.arm_ack_ns = self.cmd_rx_ns = 0
        self.latest = None
        self.was_forwarded = False
        self.first_forwarded_ns = 0
        self.vehicle_stop = None

    def emit(self, msg, ns):
        result = TwistStamped(twist=msg)
        result.header.frame_id = 'base_link'
        result.header.stamp.sec, result.header.stamp.nanosec = divmod(ns,1_000_000_000)
        self.pub.publish(result)

    def command(self, msg, info):
        if self.manual or self.state not in ('planning','arming','driving'):
            return
        self.inspect_owner()
        gid = bytes(info.get('publisher_gid', ()))
        if self.owner != self.bound_owner or (gid and gid != self.bound_owner):
            return self.fail('controller publisher changed')
        self.accept_command(msg, info.get('source_timestamp',0))

    def manual_command(self, msg):
        if self.manual and self.state in ('planning','arming','driving'):
            self.inspect_owner()
            if self.owner != self.bound_owner:
                return self.fail('controller publisher changed')
            self.accept_command(msg, time.time_ns())

    # 核对速度和源时间，再由第一个合法非零命令触发 ARM；接受速度不等于已转发。
    def accept_command(self, msg, src):
        if not valid_twist(msg):
            return self.fail(f'controller command outside limits ({msg.linear.x}, {msg.angular.z})')
        now = time.time_ns()
        if not fresh(now,src,CMD_MAX_NS) or src <= self.cmd_ns:
            return self.fail('stale or repeated controller command')
        if self.reverse and msg.linear.x > 0.:
            return self.fail('reverse path now requires forward motion')
        self.cmd_ns, self.cmd_rx_ns = src, now
        angular_cap = TURN_TRIAL_RAD_S if self.turn_trial and self.manual and msg.linear.x == 0. else .65
        scale = max(1., abs(msg.angular.z)/angular_cap)
        msg.linear.x /= scale
        msg.angular.z /= scale
        self.latest = msg
        if self.state == 'planning' and (msg.linear.x or msg.angular.z):
            if not self.healthy(time.time_ns()):
                return self.fail('sensor or controller unavailable')
            self.state = 'arming'
            try:
                self.ask('arm')
            except OSError:
                self.fail('cannot reach wireless control helper')
        elif self.state == 'driving':
            self.forward()

    # 只转发晚于 ARM 确认、还没有发过且反馈新鲜的速度，不重播解锁前的缓存命令。
    def forward(self):
        if (self.latest is not None and self.cmd_ns > max(self.sent_ns,self.arm_ack_ns) and
                self.motion_feedback_fresh(time.time_ns())):
            self.emit(self.latest, self.cmd_ns)
            self.sent_ns = self.cmd_ns
            if not self.was_forwarded and (self.latest.linear.x or self.latest.angular.z):
                self.was_forwarded = True
                self.first_forwarded_ns = self.cmd_ns
                self.node.emit('manual_forwarded' if self.manual else 'first_forwarded',
                               elapsed_ms=self.node.elapsed(), command_stamp_ns=self.cmd_ns,
                               linear_mm_s=round(self.latest.linear.x*1000, 1),
                               angular_rad_s=round(self.latest.angular.z, 3))

    def stop_confirmation_allowed(self, tick_at):
        return self.recover_io and (self.recovery_attempts == 0 or
                                    (self.recovery_retry_at > 0 and tick_at <= self.recovery_retry_until))

    # 仅在没有活动导航或手动操作时检查重连，处理读者重复和停机未得到确认等情况。
    def recover(self):
        # Called only without a live goal or manual press. Reconnecting while
        # parked can leave an old XRCE reader even after a successful STOP.
        if self.state not in ('idle','failed'):
            return
        parked = self.state == 'idle'
        now, tick_at = time.time_ns(), time.monotonic_ns()
        if not self.stop_confirmation_allowed(tick_at) or tick_at < self.recovery_retry_at:
            return
        readers = self.pub.get_subscription_count()
        if (self.owner is None or readers == 0 or not fresh(now,self.odom_ns,ODOM_MAX_NS)
                or not fresh(now,self.scan_ns,SCAN_MAX_NS) or
                (parked and (readers < 2 or not self.base or self.base['armed'] or self.base['faults']
                             or not fresh(now,self.base_stamp_ns,BASE_REPORT_NS)))):
            self.recovery_candidate = None
            return
        # Reconnection may publish odometry before the new command reader appears.
        if self.recovery_candidate is None or self.recovery_candidate[0] != readers:
            self.recovery_candidate = (readers, tick_at)
            return
        if tick_at-self.recovery_candidate[1] < RECOVERY_SETTLE_NS:
            return
        if self.recovery_attempts == 0:
            self.recovery_retry_until = tick_at + RECOVERY_STOP_RETRY_WINDOW_NS
        self.recovery_attempts += 1
        self.recovery_retry_at = 0
        self.recovery_ack_ns = 0
        self.recovery_stop_confirmed = False
        self.recovery_requires_parked_report = parked
        self.recovery_candidate = self.recovery_healthy_since = None
        try:
            self.ask('recover_stop', restart_agent=readers > 1)
        except OSError:
            self.recovery_failed('recovery request unavailable')
            return
        self.state = 'recovering'
        self.node.emit('link_recovering', restart_agent=readers > 1, attempt=self.recovery_attempts,
                       cause='parked_duplicate_readers' if parked else 'stop_unconfirmed')

    def recovery_failed(self, reason):
        self.state = 'failed'
        attempts = self.recovery_attempts
        if (not self.recovery_stop_confirmed and not self.recovery_requires_parked_report
                and 0 < attempts <= len(RECOVERY_STOP_BACKOFF_NS)):
            delay = RECOVERY_STOP_BACKOFF_NS[attempts - 1]
            retry_at = time.monotonic_ns() + delay
            if retry_at <= self.recovery_retry_until:
                self.recovery_retry_at = retry_at
                self.node.emit('link_recovery_retry_wait', reason=reason, attempt=attempts,
                               retry_after_seconds=delay // 1_000_000_000)
                return
        self.node.emit('link_recovery_failed', reason=reason,
                       stop_confirmed=self.recovery_stop_confirmed)

    def tick(self):
        tick_at = time.monotonic_ns()
        tick_gap = (tick_at-self.tick_at)/1e6 if self.tick_at else None
        self.tick_at = tick_at
        if self.state in ('idle','failed','planning'):
            return
        now = time.time_ns()
        if self.state == 'recovering' and self.recovery_ack_ns:
            parked_feedback = (not self.recovery_requires_parked_report or
                               (self.base is not None and not self.base['armed'] and
                                self.base_stamp_ns > self.recovery_ack_ns and
                                fresh(now,self.base_stamp_ns,BASE_REPORT_NS)))
            if now > self.until:
                self.recovery_failed('no single fresh control link')
            elif (parked_feedback and min(self.odom_ns, self.scan_ns) > self.recovery_ack_ns
                  and self.healthy(now)):
                if self.recovery_healthy_since is None:
                    self.recovery_healthy_since = tick_at
                elif tick_at-self.recovery_healthy_since >= RECOVERY_SETTLE_NS:
                    self.state = 'idle'
                    self.recovery_attempts = self.recovery_retry_at = self.recovery_retry_until = 0
                    self.recovery_ack_ns = 0
                    self.recovery_stop_confirmed = False
                    self.node.emit('link_recovered')
            else:
                self.recovery_healthy_since = None
            return
        reply = None
        if self.state != 'driving' or self.vehicle_stop is not None:
            try:
                ticket = self.vehicle_stop[0] if self.state == 'driving' else self.ticket
                response = self.ticket_dir/f'response-{ticket}.json'
                reply = json.loads(response.read_text(encoding='ascii'))
            except (OSError, ValueError):
                pass
            # The Windows helper can publish an ACK while this cross-OS read is
            # in progress. Check its age and all motion inputs after the read.
            now = time.time_ns()
        if self.state in ('arming','driving'):
            vehicle_stop = (self.confirmed_vehicle_stop(reply, now)
                            if self.state == 'driving' and self.vehicle_stop is not None else None)
            readers = self.pub.get_subscription_count()
            owner_ok = self.owner is not None and self.owner == self.bound_owner and readers == 1
            command_ok = fresh(now, self.cmd_ns, CMD_MAX_NS)
            sensors_ok = self.motion_feedback_fresh(now)
            if not (owner_ok and command_ok and sensors_ok):
                details = self.readiness_report(now=now, readers=readers)
                if not command_ok:
                    details['blocked_by'].append('manual_cmd_stale' if self.manual else 'cmd_stale')
                details['cmd_age_ms'] = round((now-self.cmd_ns)/1e6, 1) if self.cmd_ns else None
                # Source age alone cannot distinguish delayed delivery from an interrupted callback stream.
                details['since_callback_ms'] = {k: round((now-stamp)/1e6, 1) if stamp else None
                                                for k,stamp in (('odom',self.odom_rx_ns),('scan',self.scan_rx_ns),('cmd',self.cmd_rx_ns))}
                details['observed_ns'] = now
                details['source_ns'] = dict(odom=self.odom_ns or None, scan=self.scan_ns or None,
                                            cmd=self.cmd_ns or None)
                details['guard_tick_gap_ms'] = round(tick_gap, 1) if tick_gap is not None else None
                # Both reasons can be true on the same tick. Keep the freshness
                # details and retry eligibility even if the confirmed stop explains it.
                if vehicle_stop is not None:
                    details['vehicle_stop'] = vehicle_stop
                reason = ('ESP32 link stop confirmed' if vehicle_stop is not None
                          else 'feedback or controller stopped updating')
                self.fail(reason, retryable=owner_ok and command_ok and not sensors_ok, **details)
                return
            if vehicle_stop is not None:
                self.fail('ESP32 link stop confirmed', vehicle_stop=vehicle_stop)
                return
        if self.state == 'driving':
            return
        if reply and reply.get('id') == self.ticket:
            ack = reply.get('ack_ns',0)
            if (self.state == 'arming' and reply.get('accepted') is True and reply.get('state') == 'SESSION'
                    and type(ack) is int and self.request_at_ns <= ack and now <= self.until
                    and fresh(now, ack,350_000_000)):
                self.arm_ack_ns = ack
                self.state = 'driving'
                self.forward()
            elif self.state == 'recovering':
                timely = type(ack) is int and self.request_at_ns <= ack <= now <= self.until
                if timely and reply.get('accepted') is True and reply.get('state') == 'DISARMED':
                    self.recovery_ack_ns = ack
                    self.recovery_stop_confirmed = True
                    self.until = now + RECOVERY_DISCOVERY_NS
                elif (timely and reply.get('state') == 'AGENT_RESTART_UNCONFIRMED' and
                      reply.get('stop_confirmed') is True):
                    self.recovery_stop_confirmed = True
                    self.recovery_failed('Agent restart not confirmed')
                else:
                    self.recovery_failed('authenticated STOP not confirmed')
            elif self.state == 'stopping':
                self.state = 'idle' if reply.get('accepted') and reply.get('state') == 'DISARMED' else 'failed'
                if self.state == 'idle' and type(ack) is int and self.request_at_ns <= ack <= now <= self.until:
                    self.last_stop_ack_ns = ack
                self.node.emit('stopped' if self.state == 'idle' else 'stop_unconfirmed')
            else:
                arm_state = reply.get('state')
                arm_result = {'ARM_NO_REPLY':'wireless ARM no reply',
                              'ARM_INVALID_REPLY':'invalid wireless ARM reply',
                              'ARM_IO_ERROR':'wireless ARM I/O error',
                              'ARM_NOT_SENT':'wireless ARM not sent'}.get(arm_state)
                if (reply.get('action') == 'arm' and reply.get('accepted') is False
                        and type(ack) is int and self.request_at_ns <= ack <= now <= self.until):
                    arm_result = 'ESP32 rejected ARM'
                if arm_result:
                    self.fail(arm_result, arm_state=arm_state)
                else:
                    self.fail('wireless ARM not confirmed')
        elif now > self.until:
            if self.state == 'recovering':
                self.recovery_failed('recovery acknowledgement timed out')
            elif self.state == 'stopping':
                self.state = 'failed'
                self.node.emit('stop_unconfirmed')
            else:
                self.fail('wireless ARM timed out')

    # 取消、到点或异常时撤销速度并请求停车；随后由新的停车反馈决定是否可以恢复就绪。
    def end(self):
        self.vehicle_stop = None
        self.trace_until_ns = time.time_ns()+2_000_000_000
        if self.state == 'planning':
            self.state = 'idle'
        elif self.state in ('arming','driving'):
            self.emit(Twist(), time.time_ns())
            self.state = 'stopping'
            try:
                self.ask('stop')
            except OSError:
                self.state = 'failed'
                self.node.emit('stop_unconfirmed')

    def fail(self, reason, **details):
        self.end()
        self.fault(reason, **details)





