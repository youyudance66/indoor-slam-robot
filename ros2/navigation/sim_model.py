"""Model for the private navigation demo; never subscribes to a hardware topic."""
import argparse
import json
import math
import time
from pathlib import Path

from control_mailbox import atomic, latest_request
from retry_mailbox import read_offer, request_retry

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PointStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import BatteryState, LaserScan
from rclpy.qos import qos_profile_sensor_data
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from std_msgs.msg import Empty, String


class Model(Node):
    def __init__(self, exchange=None, ticket_dir=None):
        super().__init__('resident_demo_model')
        self.x, self.y, self.angle = .0, -.10, 1.0
        self.v = self.w = self.cmd_time = 0.
        self.last = time.monotonic()
        self.events = []
        self.commands = []
        self.grid = None
        self.exchange = Path(exchange) if exchange else None
        self.ticket_dir = Path(ticket_dir) if ticket_dir else self.exchange
        self.last_seq = 0
        self.actions = []
        self.recovery_request = None
        self.hold_stop = False
        self.stop_accepted = True
        self.plans = []
        self.lose_odom = self.lose_scan = False
        self.obstacle = None
        self.scan_period = self.last_scan = 0.
        self.battery_voltage, self.last_battery = 8.13, 0.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/nav_click/status', lambda m: self.events.append(json.loads(m.data)),
                                 QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, '/demo_nav/map', self.on_map, latched)
        if self.exchange:
            self.create_subscription(TwistStamped, '/robot/cmd_vel_stamped', lambda m: self.on_command(m.twist), qos_profile_sensor_data)
            self.odom = self.create_publisher(Odometry, '/odom', 10)
            self.scan = self.create_publisher(LaserScan, '/scan', 10)
            self.battery = self.create_publisher(BatteryState, '/battery_state', qos_profile_sensor_data)
            self.diag = self.create_publisher(DiagnosticArray, '/diagnostics', qos_profile_sensor_data)
        else:
            self.create_subscription(Twist, '/demo_nav/chassis_cmd', self.on_command, 10)
            self.odom = self.create_publisher(Odometry, '/demo_nav/odom', 10)
        self.rear_unknown = False
        self.click = self.create_publisher(PointStamped, '/clicked_point', 10)
        self.cancel = self.create_publisher(Empty, '/nav_click/cancel', 10)
        self.publish_map = self.create_publisher(OccupancyGrid, '/demo_nav/map', latched)
        self.create_subscription(NavPath, '/demo_nav/plan', lambda msg: self.plans.append(msg), 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.rotation.w = 1.
        laser = TransformStamped()
        laser.header.frame_id, laser.child_frame_id = 'base_link', 'laser_frame'
        laser.transform.rotation.w = 1.
        laser.transform.translation.z = .10
        self.static_tf.sendTransform([t, laser])
        self.create_timer(.025, self.update)

    def report_base(self, faults, *, age=45, level=None, armed=False):
        values = dict(faults=str(faults), arm=str(int(armed)), status_age_ms=str(age), uart_link='1', epoch_synced='1')
        msg = DiagnosticArray(status=[DiagnosticStatus(name='robot_base/telemetry',
            level=(DiagnosticStatus.ERROR if faults else DiagnosticStatus.OK) if level is None else bytes([level]),
            values=[KeyValue(key=k,value=v) for k,v in values.items()])])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.diag.publish(msg)

    def on_map(self, msg):
        self.grid = msg

    def on_command(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z
        self.cmd_time = time.monotonic()
        if self.v or self.w:
            self.commands.append((self.v,self.w))

    def update(self):
        now = time.monotonic()
        dt = min(.05, now-self.last)
        self.last = now
        if now-self.cmd_time > .25:
            self.v = self.w = 0.
        a = self.angle+dt*self.w/2
        self.x += dt*self.v*math.cos(a)
        self.y += dt*self.v*math.sin(a)
        self.angle += dt*self.w
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        p = msg.pose.pose
        p.position.x, p.position.y = self.x, self.y
        p.orientation.z, p.orientation.w = math.sin(self.angle/2), math.cos(self.angle/2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = self.v, self.w
        if not self.lose_odom:
            self.odom.publish(msg)
        if self.exchange:
            if self.battery_voltage is not None and now-self.last_battery >= .5:
                battery = BatteryState()
                battery.header.stamp = msg.header.stamp
                battery.header.frame_id = 'base_link'
                battery.voltage = self.battery_voltage
                battery.present = math.isfinite(battery.voltage)
                self.battery.publish(battery)
                self.last_battery = now
            scan = LaserScan()
            scan.header.stamp = msg.header.stamp
            scan.header.frame_id = 'laser_frame'
            scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, math.tau/359
            scan.range_min, scan.range_max = .1, 7.
            scan.ranges = [3.0]*360
            if self.obstacle is not None:
                ox,oy = self.obstacle[0]-self.x,self.obstacle[1]-self.y
                for i,r in enumerate(scan.ranges):
                    a = self.angle+scan.angle_min+i*scan.angle_increment
                    projection = ox*math.cos(a)+oy*math.sin(a)
                    disc = .035**2 - (ox*ox+oy*oy-projection*projection)
                    if disc >= 0 and projection > 0:
                        scan.ranges[i] = max(.101, projection-math.sqrt(disc))
            if self.rear_unknown:
                half = 50
                scan.ranges = [math.inf]*half + list(scan.ranges[half:-half]) + [math.inf]*half
            if not self.lose_scan and now-self.last_scan >= self.scan_period:
                self.scan.publish(scan)
                self.last_scan = now
            pending = latest_request(self.ticket_dir,self.last_seq)
            if pending is not None and not (self.hold_stop and pending[1]['action']=='stop'):
                self.last_seq, request = pending
                ticket = request['id']
                self.actions.append(request['action'])
                if request['action'] == 'recover_stop':
                    self.recovery_request = request
                arm = request['action']=='arm'
                atomic(self.ticket_dir/f'response-{ticket}.json',{'id':ticket,'accepted':arm or self.stop_accepted,
                       'ack_ns':time.time_ns(), 'state':'SESSION' if arm else
                       'DISARMED' if self.stop_accepted else 'STOP_UNCONFIRMED'})
        t = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation = p.orientation
        self.tf.sendTransform(t)

    def wait(self, match, sec):
        deadline = time.monotonic()+sec
        while time.monotonic() < deadline:
            found = match()
            if found:
                return found
            rclpy.spin_once(self, timeout_sec=.05)
        raise RuntimeError(f'Timed out; last events: {self.events[-8:]}')

    def point(self, x, y):
        msg = PointStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x, msg.point.y = x, y
        self.click.publish(msg)

    def test(self):
        self.wait(lambda: self.grid and self.click.get_subscription_count() and
                  any(e['event']=='ready' for e in self.events), 20)
        grid = self.grid
        index = next(i for i,v in enumerate(grid.data) if v == 100)
        res = grid.info.resolution
        self.point(grid.info.origin.position.x + (index%grid.info.width+.5)*res,
                   grid.info.origin.position.y + (index//grid.info.width+.5)*res)
        self.wait(lambda: any(e.get('reason')=='occupied cell' for e in self.events), 2)
        if self.actions or any(e['event'] in ('submitted', 'first_command') for e in self.events):
            raise RuntimeError('Obstacle click started a goal')
        results = []
        for num, goal in enumerate(((.32, 0.), (.20, -.08)), 1):
            if self.exchange:
                self.wait(lambda: next(e['event'] for e in reversed(self.events) if e['event'] in ('ready','unavailable')) == 'ready',2)
            self.point(*goal)
            self.wait(lambda: next((e for e in self.events if e['goal'] == num and e['event'] == 'finished'), None), 18)
            events = {e['event']: e for e in self.events if e['goal']==num}
            error = math.dist(goal, (self.x,self.y))
            if (events['finished']['action_status'] != 4 or error > .036 or
                    events['submitted']['elapsed_ms'] > 50 or events['first_command']['elapsed_ms'] > 650):
                raise RuntimeError(f'Goal {num}: error {error:.3f}, events {events}')
            results.append({'goal':num, 'dispatch_ms': events['submitted']['elapsed_ms'],
                            'plan_ms':events['path']['elapsed_ms'], 'first_command_ms':events['first_command']['elapsed_ms'],
                            'error_mm':round(error*1000, 1)})
        self.wait(lambda: self.v == self.w == 0., 1)
        result = {'pass': True, 'occupied_click_rejected':True, 'same_session':results, 'stopped':True}
        if self.exchange:
            self.wait(lambda: next(e['event'] for e in reversed(self.events) if e['event'] in ('ready','unavailable')) == 'ready', 2)
            self.point(.30,.05)
            self.wait(lambda: any(e['goal']==3 and e['event']=='first_forwarded' for e in self.events), 3)
            self.lose_odom = True
            self.wait(lambda: any(e['goal']==3 and e['event']=='stopped' for e in self.events), 2)
            if self.actions != ['arm','stop']*3 or not any(e['goal']==3 and e['event']=='motion_interrupted' for e in self.events):
                raise RuntimeError(f'Failed to stop on odom loss: {self.actions}')
            result['odom_loss_stops'] = True
            result['fake_gateway_first_forward_ms'] = [e['elapsed_ms'] for e in self.events if e['event']=='first_forwarded']
        print(json.dumps(result, indent=2), flush=True)

    def test_reverse(self):
        self.x, self.y, self.angle = 0., 0., 0.
        self.wait(lambda: self.grid and self.click.get_subscription_count() and
                  any(e['event']=='ready' for e in self.events), 20)

        def click_after_ready(x, y):
            self.wait(lambda: self.events[-1]['event']=='ready', 3)
            self.commands.clear()
            self.point(x, y)

        def wait_for(goal, event, seconds):
            return self.wait(lambda: next((e for e in self.events if e['goal']==goal and e['event']==event), None), seconds)

        click_after_ready(-.22, 0.)
        first = wait_for(1, 'first_forwarded', 3)
        result = wait_for(1, 'finished', 12)
        wait_for(1, 'stopped', 2)
        assert wait_for(1,'submitted',1)['travel'] == 'reverse', self.events
        assert first['linear_mm_s'] < 0 and abs(first['angular_rad_s']) < .01, first
        assert result['action_status'] == 4 and math.hypot(self.x+.22,self.y) <= .036, result
        assert abs(self.angle) < .03 and all(x < 0 for x,_ in self.commands), self.commands
        rear = {'first_mm_s':first['linear_mm_s'],'yaw_deg':round(math.degrees(self.angle),2),'x_mm':round(1000*self.x,1)}

        click_after_ready(self.x, self.y+.22)
        first = wait_for(2, 'first_forwarded', 3)
        assert wait_for(2,'submitted',1)['travel'] == 'forward', self.events
        assert first['linear_mm_s'] == 0 and first['angular_rad_s'] > .6, first
        assert wait_for(2,'finished',12)['action_status'] == 4, self.events
        wait_for(2, 'stopped', 2)

        click_after_ready(self.x-.22*math.cos(self.angle), self.y-.22*math.sin(self.angle))
        first = wait_for(3, 'first_forwarded', 3)
        assert wait_for(3,'submitted',1)['travel'] == 'reverse' and first['linear_mm_s'] < 0, first
        self.lose_scan = True
        assert wait_for(3,'motion_interrupted',2)['io']['scan_age_ms'] > 350., self.events
        assert wait_for(3,'finished',2)['action_status'] == 5, self.events
        wait_for(3, 'stopped', 2)
        assert self.actions == ['arm','stop']*3, self.actions
        print(json.dumps({'reverse_reached':rear,'side_still_rotates':True,'scan_loss_stops_reverse':True}),flush=True)


    def test_retry(self):
        def event(goal, name):
            return next((e for e in reversed(self.events) if (e['goal'], e['event']) == (goal, name)), None)

        def wait_for(goal, name, sec=3):
            return self.wait(lambda: event(goal, name), sec)

        def offer():
            return read_offer(self.exchange)

        def request(token, stamp=None):
            atomic(self.exchange/f'retry-request-{token}.json', {'requested_ns': time.time_ns() if stamp is None else stamp})

        def quiet(seconds, expected):
            deadline = time.monotonic()+seconds
            self.wait(lambda: time.monotonic() >= deadline, seconds+.2)
            assert self.actions == expected, self.actions

        def interrupt(goal, coords, sensor, *, hold=False, stop_accepted=True):
            self.point(*coords)
            wait_for(goal, 'first_forwarded')
            self.wait(lambda: abs(self.v) > .03, 3)
            self.hold_stop, self.stop_accepted = hold, stop_accepted
            setattr(self, 'lose_'+sensor, True)
            reason = wait_for(goal, 'motion_interrupted')['io']['blocked_by']
            assert reason == ['lidar_stale' if sensor == 'scan' else 'odom_stale'], reason
            assert wait_for(goal, 'finished')['action_status'] == 5
            assert offer() is None

        self.x, self.y, self.angle = 0., 0., 0.
        self.wait(lambda: self.grid and self.cancel.get_subscription_count() and self.click.get_subscription_count()
                  and event(0, 'ready'), 20)
        target = (.42, 0.)
        interrupt(1, target, 'scan', hold=True)
        request('0'*32)  # No issued token: a request during STOP cannot be queued.
        self.lose_scan = False
        quiet(.30, ['arm'])
        assert offer() is None
        self.hold_stop = False
        wait_for(1, 'stopped')
        first = self.wait(offer, 3)
        assert first['goal'] == 1, first
        request(first['token'], time.time_ns()-2_000_000_000)
        quiet(.30, ['arm','stop'])
        self.lose_scan = True  # A published offer also expires if feedback goes away.
        self.wait(lambda: offer() is None, 2)
        request(first['token'])
        self.lose_scan = False
        second = self.wait(offer, 3)
        assert second['token'] != first['token'], second
        quiet(.35, ['arm','stop'])
        at_stop = (self.x, self.y)
        assert at_stop[0] > .025, at_stop
        old_plans = len(self.plans)
        assert request_retry(self.exchange, second)
        wait_for(2, 'first_forwarded')
        request(second['token'])  # Duplicate request cannot create a new goal.
        assert wait_for(2, 'finished', 12)['action_status'] == 4
        wait_for(2, 'ready')
        error = math.dist(target, (self.x, self.y))
        assert error <= .036, error
        first_path = self.plans[old_plans].poses[0].pose.position
        assert math.dist(at_stop, (first_path.x, first_path.y)) <= .035, (at_stop, first_path)
        quiet(.25, ['arm','stop']*2)

        interrupt(3, (.78, 0.), 'odom')
        wait_for(3, 'stopped')
        self.lose_odom = False
        occupied_offer = self.wait(offer, 3)
        # SLAM changes the map after the failed goal. Retry must check the new grid.
        grid = self.grid
        i = math.floor((.78-grid.info.origin.position.x)/grid.info.resolution)
        j = math.floor(-grid.info.origin.position.y/grid.info.resolution)
        grid.data[j*grid.info.width+i] = 100
        self.publish_map.publish(grid)
        quiet(.20, ['arm','stop']*3)
        assert request_retry(self.exchange, occupied_offer)
        assert wait_for(3, 'rejected')['reason'] == 'occupied cell', self.events
        quiet(.25, ['arm','stop']*3)

        interrupt(4, (.10, 0.), 'scan')
        wait_for(4, 'stopped')
        self.lose_scan = False
        canceled_offer = self.wait(offer, 3)
        self.cancel.publish(Empty())
        self.wait(lambda: offer() is None, 2)
        assert not request_retry(self.exchange, canceled_offer)
        request(canceled_offer['token'])
        quiet(.35, ['arm','stop']*4)
        self.point(.10, 0.)
        wait_for(5, 'first_forwarded')
        self.cancel.publish(Empty())
        wait_for(5, 'stopped')
        assert wait_for(5, 'finished')['action_status'] == 5
        quiet(.35, ['arm','stop']*5)
        assert offer() is None

        interrupt(6, (-.20, 0.), 'scan')
        wait_for(6, 'stopped')
        self.lose_scan = False
        superseded = self.wait(offer, 3)
        self.point(.10, 0.)
        wait_for(7, 'first_forwarded')
        assert offer() is None and not request_retry(self.exchange, superseded)
        request(superseded['token'])
        self.cancel.publish(Empty())
        wait_for(7, 'stopped')
        assert wait_for(7, 'finished')['action_status'] == 5
        quiet(.35, ['arm','stop']*7)
        assert offer() is None

        interrupt(8, (-.20, 0.), 'scan', stop_accepted=False)
        wait_for(8, 'stop_unconfirmed')
        self.lose_scan = False
        quiet(.35, ['arm','stop']*8)
        assert offer() is None and event(8, 'ready') is None
        # With two readers and a positive STOP ACK, keep motion locked until
        # only one command reader remains. Do not resume the interrupted goal.
        ghost = self.create_subscription(TwistStamped, '/robot/cmd_vel_stamped', lambda msg: None,
                                         qos_profile_sensor_data)
        self.stop_accepted = True
        wait_for(8, 'link_recovering')
        self.wait(lambda: self.recovery_request, 2)
        assert self.recovery_request['restart_agent'] is True
        quiet(.35, ['arm','stop']*8+['recover_stop'])
        assert offer() is None and event(8, 'ready') is None
        self.destroy_subscription(ghost)
        wait_for(8, 'link_recovered')
        wait_for(8, 'ready')
        quiet(.30, ['arm','stop']*8+['recover_stop'])
        assert offer() is None and self.v==self.w==0.
        print('LINK PASS: authenticated STOP, unique-reader recovery in the same session, no automatic ARM', flush=True)
        print(json.dumps({'retry_reached_error_mm': round(error*1000, 1),
                          'replanned_from_stop': True, 'no_retry_until_stop_and_fresh': True,
                          'stale_and_duplicate_requests_ignored': True, 'current_map_checked': True,
                          'manual_cancel_and_new_goal_clear_retry': True, 'unconfirmed_stop_blocks_retry': True}), flush=True)


    def test_parked_recovery(self):
        def event(name, start=0):
            return next((e for e in self.events[start:] if e['goal']==0 and e['event']==name),None)

        def quiet(seconds, actions):
            until = time.monotonic()+seconds
            self.wait(lambda: time.monotonic() >= until, seconds+1)
            assert self.actions == actions and not self.commands, self.actions

        def duplicate():
            return self.create_subscription(TwistStamped, '/robot/cmd_vel_stamped', lambda msg: None,
                                            qos_profile_sensor_data)

        self.wait(lambda: event('ready'), 20)
        start = len(self.events)
        ghost = duplicate()
        self.report_base(0, armed=True)
        self.wait(lambda: (e:=event('unavailable', start)) and
                  'duplicate_command_readers' in e['io']['blocked_by'], 3)
        quiet(.85, [])
        self.lose_scan = True
        quiet(.40, [])
        self.report_base(0)
        quiet(.75, [])
        assert not event('link_recovering', start) and not event('ready', start)
        self.lose_scan = False
        recovery = self.wait(lambda: event('link_recovering', start), 3)
        assert recovery['cause'] == 'parked_duplicate_readers' and recovery['restart_agent']
        self.wait(lambda: self.recovery_request, 2)
        # Replay the real Agent restart: the old DDS readers remain after the
        # former 8 s limit. Keep the robot parked while discovery catches up.
        self.lose_odom = True
        second_ghost = duplicate()
        quiet(12., ['recover_stop'])
        assert not event('link_recovery_failed', start) and not event('ready', start)
        self.lose_odom = False
        self.report_base(0)
        quiet(9.5, ['recover_stop'])
        assert not event('link_recovered', start) and not event('ready', start)
        self.destroy_subscription(ghost)
        self.destroy_subscription(second_ghost)
        quiet(.9, ['recover_stop'])
        assert not event('link_recovered', start), 'old parked diagnostic accepted'
        self.report_base(0)
        self.wait(lambda: event('link_recovered', start), 3)
        self.wait(lambda: event('ready', start), 3)
        assert self.actions == ['recover_stop'] and not self.commands

        # Later independent reconnect: reject the host STOP acknowledgement.
        start = len(self.events)
        self.stop_accepted = False
        ghost = duplicate()
        self.report_base(0)
        failure = self.wait(lambda: event('link_recovery_failed', start), 4)
        assert failure['stop_confirmed'] is False
        self.destroy_subscription(ghost)
        quiet(.85, ['recover_stop']*2)
        assert not event('link_recovered', start) and not event('ready', start)
        print('PARKED LINK PASS: duplicate recovery only with fresh parked feedback; '
              'no ARM, release only on STOP ACK and a fresh single reader', flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--test', action='store_true')
    p.add_argument('--test-avoid', choices=('detour','detour-offset','detour-near','retreat','blocked-rear','feedback-loss','cancel','stop-no-ack','rear-unknown','goal-transient','goal-occupied','goal-wait-cancel','rear-transient','rear-resume','rear-resume-no-ack','route-hold','route-switch',
                                           'retreat-late','retreat-limit','retreat-no-ack','retreat-no-progress',
                                           'reverse-detour','two-retreats','two-retreats-limit','rear-escape','rear-escape-no-ack'))
    p.add_argument('--exchange-dir')
    p.add_argument('--ticket-dir')
    p.add_argument('--test-reverse', action='store_true')
    p.add_argument('--test-retry', action='store_true')
    p.add_argument('--test-parked-recovery', action='store_true')
    p.add_argument('--test-web', action='store_true')
    p.add_argument('--test-web-manual', action='store_true')
    p.add_argument('--turn-trial', action='store_true', help='expect the short 0.72 rad/s manual profile')
    args = p.parse_args()
    rclpy.init()
    node = Model(args.exchange_dir, args.ticket_dir)
    try:
        if args.test_avoid:
            from test_auto_avoid import test
            test(node, args.test_avoid)
        elif args.test_web or args.test_web_manual:
            from test_web import test
            test(node, manual_enabled=args.test_web_manual, turn_trial=args.turn_trial)
        elif args.test_retry:
            node.test_retry()
        elif args.test_parked_recovery:
            node.test_parked_recovery()
        elif args.test_reverse:
            node.test_reverse()
        elif args.test:
            node.test()
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()



