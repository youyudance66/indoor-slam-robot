"""Bounded forward stopping policy. No ROS or hardware access in this module."""
from dataclasses import dataclass
import math

COMMAND_M_S = .09
LIMIT_S = 1.10
TARGET_M = .030
TRAVEL_LIMIT_M = .034
SIDE_LIMIT_M = .010
YAW_LIMIT_RAD = math.radians(5)
MAX_AGE_NS = 180_000_000
# Offline starting estimate; record actual coast and refine only after the first trial.
BRAKE_LEAD_S = .10
START_FRONT_M = .380


def has_front_room(geometry):
    distance=geometry.get('forward_m')
    return isinstance(distance,(int,float)) and math.isfinite(distance) and distance > START_FRONT_M


@dataclass(frozen=True)
class ForwardSample:
    x: float
    y: float
    yaw: float
    speed: float
    stamp_ns: int

    def fresh(self, now_ns):
        return (0 <= now_ns-self.stamp_ns <= MAX_AGE_NS
                and all(map(math.isfinite,(self.x,self.y,self.yaw,self.speed))))


@dataclass(frozen=True)
class Decision:
    reason: str
    distance_m: float | None = None
    side_m: float | None = None
    yaw_rad: float | None = None
    predicted_m: float | None = None


class ForwardStop:
    time_limit_s = LIMIT_S
    target_m = TARGET_M
    travel_limit_m = TRAVEL_LIMIT_M

    def __init__(self, home):
        self.home=home
        self.c,self.s=math.cos(home.yaw),math.sin(home.yaw)
        self.finished=None

    def project(self, sample):
        dx,dy=sample.x-self.home.x,sample.y-self.home.y
        return (dx*self.c+dy*self.s, -dx*self.s+dy*self.c,
                math.remainder(sample.yaw-self.home.yaw,math.tau))

    def evaluate(self, sample, now_ns, elapsed):
        if self.finished is not None:
            return self.finished
        if sample is None or not sample.fresh(now_ns) or sample.stamp_ns < self.home.stamp_ns:
            self.finished=Decision('odom_invalid')
            return self.finished
        x,y,yaw=self.project(sample)
        age=(now_ns-sample.stamp_ns)/1e9
        predicted=x+max(0.,sample.speed)*(age+BRAKE_LEAD_S)
        if (x<-.005 or math.hypot(x,y)>=self.travel_limit_m
                or abs(y)>SIDE_LIMIT_M or abs(yaw)>YAW_LIMIT_RAD):
            reason='pose_limit'
        elif not math.isfinite(elapsed) or not 0 <= elapsed < self.time_limit_s:
            reason='time_limit'
        elif predicted>=self.target_m:
            reason='distance_reached'
        else:
            reason='continue'
        result=Decision(reason,x,y,yaw,predicted)
        if reason!='continue':
            self.finished=result
        return result


class Forward100Stop(ForwardStop):
    time_limit_s = 3.00
    target_m = .100
    travel_limit_m = .110
    minimum_final_m = .095
