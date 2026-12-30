"""Read-only ROS view and nearby snapshots for Nav2 collision diagnostics."""
from collections import deque
import base64
import json
import math
from pathlib import Path
import sys
import time

from geometry_msgs.msg import PolygonStamped
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from control_mailbox import atomic


BATTERY_STALE_NS = 2_000_000_000
BATTERY_CLOCK_SKEW_NS = 250_000_000
SCAN_OVERLAY_NS = 650_000_000


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def pose2d(t):
    return t.translation.x,t.translation.y,yaw(t.rotation)


def ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


class Grid:
    def __init__(self):
        self.data = None
        self.rev = 0
        self.dirty = False

    def full(self, msg):
        m = msg.info
        if msg.header.frame_id != 'map' or len(msg.data) != m.width*m.height:
            return
        self.geometry = [m.width,m.height,m.resolution,m.origin.position.x,m.origin.position.y,yaw(m.origin.orientation)]
        self.data = bytearray(v & 255 for v in msg.data)
        self.dirty = True

    def patch(self, msg):
        if self.data is None or msg.header.frame_id != 'map':
            return
        w,h,*_ = self.geometry
        if not (0 <= msg.x <= w-msg.width and 0 <= msg.y <= h-msg.height and len(msg.data) == msg.width*msg.height):
            return
        for i in range(msg.height):
            start,j = (msg.y+i)*w+msg.x,i*msg.width
            self.data[start:start+msg.width] = bytearray(v & 255 for v in msg.data[j:j+msg.width])
        self.dirty = True

    def snapshot(self):
        if self.data is not None:
            return {'geometry':self.geometry, 'rev':self.rev, 'data':base64.b64encode(self.data).decode('ascii')}

    def write(self, file):
        if self.dirty:
            self.rev += 1
            atomic(file, self.snapshot())
            self.dirty = False


class View(Node):
    def __init__(self, directory, controller_log):
        super().__init__('click_web_view')
        self.directory,self.controller_log = directory,controller_log
        self.offset = 0
        self.map,self.cost,self.global_cost = Grid(),Grid(),Grid()
        self.cost_write_at = self.global_write_at = 0
        self.battery_at, self.battery_voltage = 0, None
        self.scans = deque(maxlen=8)
        self.scan_pose = None
        self.scan_rx_ns = 0
        self.last_localization_log = None
        self.scan_at = self.arc_at = self.footprint_at = 0
        self.laser,self.plan,self.arc,self.footprint = [],[],[],[]
        self.events = deque(maxlen=30)
        self.fault_occurrence = 0
        self.collision_goal = None
        self.recent = deque(maxlen=12)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,self)
        latched = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid,'/demo_nav/map',self.map.full,latched)
        self.create_subscription(OccupancyGridUpdate,'/demo_nav/map_updates',self.map.patch,10)
        for name, grid in (('local_costmap',self.cost),('global_costmap',self.global_cost)):
            topic = f'/demo_nav/{name}/costmap'
            self.create_subscription(OccupancyGrid,topic,grid.full,latched)
            self.create_subscription(OccupancyGridUpdate,topic+'_updates',grid.patch,10)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(BatteryState,'/battery_state',self.on_battery,qos_profile_sensor_data)
        self.create_subscription(NavPath,'/demo_nav/plan',self.on_plan,5)
        self.create_subscription(NavPath,'/demo_nav/lookahead_collision_arc',self.on_arc,5)
        self.create_subscription(PolygonStamped,'/demo_nav/local_costmap/published_footprint',self.on_footprint,5)
        self.create_subscription(String,'/nav_click/status',self.on_event,
                                 QoSProfile(depth=20,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.15,self.tick)

    def on_event(self,msg):
        event = json.loads(msg.data)
        if event['event'] not in ('ready','waiting','unavailable','starting'):
            self.events.append(event)
        if event['event'] == 'submitted':
            if not self.plan or self.plan[0] < event.get('at_ns',0)-100_000_000:
                self.plan = []
            self.arc,self.arc_at = [],0

    def on_battery(self,msg):
        stamp = ns(msg.header.stamp)
        if not self.battery_at < stamp <= time.time_ns()+BATTERY_CLOCK_SKEW_NS:
            return
        self.battery_at = stamp
        self.battery_voltage = (msg.voltage if msg.present and math.isfinite(msg.voltage)
                                and msg.voltage > 0. else None)

    def on_scan(self,msg):
        if ns(msg.header.stamp) > self.scan_at:
            self.scans.append(msg)
            self.scan_rx_ns = time.time_ns()

    def scan_points(self):
        for m in reversed(self.scans):
            if ns(m.header.stamp) <= self.scan_at:
                return
            stamp = Time.from_msg(m.header.stamp)
            t = self.transform(m.header.frame_id, stamp)
            if t is not None:
                scan_pose = self.transform('base_link', stamp)
                if scan_pose is not None:
                    break
        else:
            return  # Wait for the transform with the scan's own timestamp.
        x,y,a = t
        self.laser = [[round(x+r*math.cos(a+m.angle_min+i*m.angle_increment),3),
                       round(y+r*math.sin(a+m.angle_min+i*m.angle_increment),3)]
                      for i,r in enumerate(m.ranges) if m.range_min <= r <= m.range_max and math.isfinite(r)]
        self.scan_at = ns(m.header.stamp)
        self.scan_pose = scan_pose

    def lookup(self, target, source, stamp=None):
        try:
            return self.tf.lookup_transform(target,source,stamp if stamp is not None else Time())
        except TransformException:
            return None

    def transform(self, source, stamp=None):
        if source == 'map':
            return 0.,0.,0.
        tf = self.lookup('map',source,stamp)
        return pose2d(tf.transform) if tf is not None else None

    def log_localization(self, now, pose):
        tick = time.monotonic()
        if self.last_localization_log is not None and tick-self.last_localization_log < .5:
            return
        self.last_localization_log = tick
        stamp = Time.from_msg(pose.header.stamp) if pose is not None else None
        correction = self.lookup('map','odom',stamp) if stamp is not None else None
        local = self.lookup('odom','base_link',stamp)
        sample = {'ns':now, 'pose_ns':stamp.nanoseconds if stamp is not None else None,
                  'odom_ns':ns(local.header.stamp) if local is not None else None,
                  'map_to_base':pose2d(pose.transform) if pose is not None else None,
                  'map_to_odom':pose2d(correction.transform) if correction is not None else None,
                  'odom_to_base':pose2d(local.transform) if local is not None else None,
                  'scan_source_ns':ns(self.scans[-1].header.stamp) if self.scans else None,
                  'scan_rx_ns':self.scan_rx_ns or None,
                  'scan_projected_ns':self.scan_at or None}
        try:
            with (self.directory/'localization.jsonl').open('a', encoding='ascii') as out:
                out.write(json.dumps(sample)+'\n')
        except OSError:
            pass

    def points(self, frame, values):
        t = self.transform(frame)
        if t is None:
            return []
        x,y,a = t
        c,s = math.cos(a),math.sin(a)
        return [[round(x+p.x*c-p.y*s,3),round(y+p.x*s+p.y*c,3)] for p in values]

    def on_plan(self,msg):
        self.plan = (time.time_ns(),self.points(msg.header.frame_id,[p.pose.position for p in msg.poses]))

    def on_arc(self,msg):
        self.arc = self.points(msg.header.frame_id,[p.pose.position for p in msg.poses])
        self.arc_at = time.time_ns()

    def on_footprint(self,msg):
        self.footprint = self.points(msg.header.frame_id,msg.polygon.points)
        self.footprint_at = time.time_ns()

    def collision_snapshot(self):
        try:
            with self.controller_log.open('rb') as f:
                f.seek(self.offset)
                while line := f.readline():
                    if not line.endswith(b'\n'):
                        break
                    self.offset = f.tell()
                    if b'detected collision ahead' in line:
                        nav_file = self.directory/'web-nav.json'
                        nav = json.loads(nav_file.read_text(encoding='ascii')) if nav_file.exists() else {}
                        serial = nav.get('serial')
                        snapshot = {'ns':time.time_ns(), 'goal':serial,
                                    'log':line.decode(errors='replace').strip(), 'frame':self.recent[-1],
                                    'positions':[f['pose'] for f in self.recent if f['pose']],
                                    'map':self.map.snapshot(), 'costmap':self.cost.snapshot(),
                                    'global_costmap':self.global_cost.snapshot()}
                        atomic(self.directory/'web-collision.json', snapshot)
                        if isinstance(serial, int) and serial > 0 and '--archive-collisions' in sys.argv:
                            atomic(self.directory/f'web-collision-{serial:06d}.json', snapshot)
                        self.collision_goal = serial
        except (OSError, ValueError):
            pass

    def fault_snapshot(self, now):
        try:
            nav = json.loads((self.directory/'web-nav.json').read_text(encoding='ascii'))
            base = (nav.get('bridge') or {}).get('base') or {}
            occurrence = base.get('occurrence') or 0
            if occurrence <= self.fault_occurrence or not base.get('faults'):
                return
            atomic(self.directory/'web-fault.json', {'ns':now, 'goal':base['goal'], 'base':base,
                   'frame':self.recent[-1], 'positions':[f['pose'] for f in self.recent if f['pose']],
                   'map':self.map.snapshot(), 'costmap':self.cost.snapshot(),
                   'global_costmap':self.global_cost.snapshot()})
            self.fault_occurrence = occurrence
        except (OSError, ValueError):
            pass

    def tick(self):
        self.scan_points()
        now = time.time_ns()
        pose = self.lookup('map','base_link')
        self.log_localization(now, pose)
        scan_visible = bool(self.laser and 0 <= now-self.scan_at < SCAN_OVERLAY_NS)
        frame = {'ns':now,'pose':pose2d(pose.transform) if pose is not None else None,
                 'scan':self.laser if scan_visible else [],
                 'scan_pose':self.scan_pose if scan_visible else None,
                 'scan_age_ms':round((now-self.scan_at)/1e6) if self.scan_at else None,
                 'plan':self.plan[1] if self.plan else [], 'arc':self.arc if now-self.arc_at < 750_000_000 else [],
                 'footprint':self.footprint if now-self.footprint_at < 1_000_000_000 else [],
                 'battery':{'voltage_v':self.battery_voltage,
                            'fresh':now-self.battery_at < BATTERY_STALE_NS} if self.battery_at else None,
                 'events':list(self.events),
                 'collision':(self.directory/'web-collision.json').exists(), 'collision_goal':self.collision_goal,
                 'fault_snapshot':(self.directory/'web-fault.json').exists()}
        try:
            self.map.write(self.directory/'web-map.json')
            # Browser overlays are copies; Nav2 continues to consume its grids at the configured rate.
            if self.cost.dirty and now-self.cost_write_at >= 500_000_000:
                self.cost.write(self.directory/'web-costmap.json')
                self.cost_write_at = now
            if self.global_cost.dirty and now-self.global_write_at >= 500_000_000:
                self.global_cost.write(self.directory/'web-global-costmap.json')
                self.global_write_at = now
            frame.update(map_rev=self.map.rev,cost_rev=self.cost.rev,global_cost_rev=self.global_cost.rev)
            self.recent.append(frame)
            self.collision_snapshot()
            self.fault_snapshot(now)
            atomic(self.directory/'web-frame.json',frame)
        except OSError:
            pass


def main():
    rclpy.init()
    view = View(Path(sys.argv[1]),Path(sys.argv[2]))
    try:
        rclpy.spin(view)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        view.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
