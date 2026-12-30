"""Opt-in, causal ROS odometry overlay for the 35% low-speed turn trial."""
from bisect import bisect_right
from collections import deque
import math
import statistics
import time

NS = 1_000_000_000
MAX_GAP = 100_000_000
WAIT_FOR_IMU = 30_000_000
TRIAL_TOPIC = '/imu_trial/odom'


def stamp(msg):
    return msg.header.stamp.sec*NS + msg.header.stamp.nanosec


def wrap(a):
    return math.remainder(a, 2*math.pi)


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def sinc(a):
    return math.sin(a)/a if abs(a)>1e-8 else 1.


def ramp(x):
    return max(0., min(1., x))


def wheel_step(prev, curr):
    a, x, y, h = prev
    b, u, v, k = curr
    dt = (b-a)/NS
    dh = wrap(k-h)
    c, s = math.cos(h+dh/2), math.sin(h+dh/2)
    dx, dy = u-x, v-y
    return dt, (dx*c+dy*s)/sinc(dh/2), dy*c-dx*s, dh


def weight(dt, ds, dh):
    if not 0 < dt <= .10:
        return 0.
    return .35*ramp((abs(dh/dt)-.20)/.35)*ramp((.04-abs(ds/dt))/.02)


def gyro_angle(samples, start, end, bias):
    """Trapezoidal integral over source stamps; never extrapolate or cross a gap."""
    times = [row[0] for row in samples]
    i = bisect_right(times, start)-1
    j = bisect_right(times, end)-1
    if i<0 or j<0 or times[j]<end and j+1>=len(times):
        return None
    last = j if times[j]==end else j+1
    area = 0.
    for k in range(i,last):
        a, z0 = samples[k]; b, z1 = samples[k+1]
        if b-a>MAX_GAP:
            return None
        lo, hi = max(a,start), min(b,end)
        zlo = z0+(z1-z0)*(lo-a)/(b-a)
        zhi = z0+(z1-z0)*(hi-a)/(b-a)
        area += ((zlo+zhi)/2-bias)*(hi-lo)/NS
    return area


class TrialOdom:
    def __init__(self, node, on_odom):
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        self.node, self.on_odom = node, on_odom
        self.pub = node.create_publisher(Odometry, TRIAL_TOPIC, 5)
        self.imu_sub = node.create_subscription(Imu, '/imu/data_raw', self.imu, qos_profile_sensor_data)
        self.timer = node.create_timer(.01, self.flush)
        self.gyro = deque(maxlen=120)
        self.pending = deque()
        self.prev = self.pose = self.bias = self.quiet_since = None
        self.used = self.fallback = self.total = 0
        self.last_report = time.monotonic()
        print('IMU trial enabled: up to 35% Z gyro on slow turns; raw /odom remains the safety input', flush=True)

    def imu(self, msg):
        t, z = stamp(msg), msg.angular_velocity.z
        if t>0 and msg.header.frame_id=='imu_link' and math.isfinite(z) and (not self.gyro or t>self.gyro[-1][0]):
            self.gyro.append((t,z))
            if self.pending:
                self.flush()

    def odom(self, msg):
        t = stamp(msg)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        quat = (q.x,q.y,q.z,q.w)
        if (t<=0 or (msg.header.frame_id,msg.child_frame_id)!=('odom','base_link') or
            not all(math.isfinite(v) for v in (p.x,p.y,p.z,*quat)) or
            not math.isclose(sum(v*v for v in quat),1.,abs_tol=.001)):
            return
        if self.pending and t<=self.pending[-1][1][0] or self.prev and t<=self.prev[0]:
            return
        self.pending.append((msg,(t,p.x,p.y,yaw(q)),time.monotonic_ns()))
        self.flush()

    def calibrate(self, stamp_ns, dt, ds, dh, msg):
        twist = msg.twist.twist
        if not (0<dt<=.10 and abs(ds)<.0005 and abs(dh)<.003 and
                abs(twist.linear.x)<.01 and abs(twist.angular.z)<.04):
            self.quiet_since = None
            return
        if self.quiet_since is None:
            self.quiet_since = stamp_ns
        if stamp_ns-self.quiet_since < int(1.5*NS):
            return
        still = [z for t,z in self.gyro if stamp_ns-int(1.5*NS)<=t<=stamp_ns]
        if len(still)>=20 and sorted(map(abs,still))[int(.9*(len(still)-1))]<.035:
            self.bias=statistics.median(still)
            print(f'IMU trial bias ready: {self.bias:+.4f} rad/s from {len(still)} stationary samples', flush=True)

    def flush(self):
        while self.pending:
            msg, curr, added = self.pending[0]
            t, x, y, h = curr
            if self.prev is None:
                self.pose = (x,y,h)
            else:
                dt, ds, lateral, dh = wheel_step(self.prev,curr)
                if self.bias is None:
                    self.calibrate(t,dt,ds,dh,msg)
                gain = weight(dt,ds,dh)
                gyro = gyro_angle(list(self.gyro),self.prev[0],t,self.bias) if gain and self.bias is not None else None
                if (gain and gyro is None and self.bias is not None and
                    (not self.gyro or self.gyro[-1][0]<t) and time.monotonic_ns()-added<WAIT_FOR_IMU):
                    break
                if gain and gyro is None:
                    self.fallback+=1
                elif gain:
                    dh+=gain*(gyro-dh)
                    msg.twist.twist.angular.z=dh/dt
                    self.used+=1
                self.total+=1
                u,v,k=self.pose
                mid=k+dh/2
                along=ds*sinc(dh/2)
                self.pose=(u+along*math.cos(mid)-lateral*math.sin(mid),
                           v+along*math.sin(mid)+lateral*math.cos(mid),wrap(k+dh))
            self.prev = curr
            self.pending.popleft()
            pos, q = msg.pose.pose.position, msg.pose.pose.orientation
            pos.x,pos.y,angle=self.pose
            q.x=q.y=0.
            q.z,q.w=math.sin(angle/2),math.cos(angle/2)
            # Keep the original source stamp, including wheel-only fallback.
            self.pub.publish(msg)
            self.on_odom(msg)
        if time.monotonic()-self.last_report>=3.:
            print(f'IMU trial: bias_ready={self.bias is not None} applied={self.used} wheel_fallback={self.fallback} total={self.total}',flush=True)
            self.last_report = time.monotonic()
