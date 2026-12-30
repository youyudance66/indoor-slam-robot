"""Bounded ROS observer: subscribes only, sends no requests or motion commands."""
import argparse,json,math,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, BatteryState
from diagnostic_msgs.msg import DiagnosticArray
from telemetry_validation import TelemetryValidation

def record(topic, msg):
    h = msg.header
    out = {'stamp_ns': h.stamp.sec*1_000_000_000+h.stamp.nanosec,
           'frame_id': h.frame_id, 'serialized_bytes': len(serialize_message(msg))}
    if topic == 'odom':
        pos,q,t = msg.pose.pose.position,msg.pose.pose.orientation,msg.twist.twist
        out.update(child_frame_id=msg.child_frame_id,position=[pos.x,pos.y,pos.z],quaternion=[q.x,q.y,q.z,q.w],twist=[t.linear.x,t.linear.y,t.linear.z,t.angular.x,t.angular.y,t.angular.z],pose_covariance=list(msg.pose.covariance))
    elif topic == 'imu':
        a,g=msg.linear_acceleration,msg.angular_velocity
        out.update(accel=[a.x,a.y,a.z],gyro=[g.x,g.y,g.z],orientation_covariance=list(msg.orientation_covariance))
    elif topic == 'battery':
        out.update(voltage=msg.voltage,present=msg.present,unknown_fields_nan=all(math.isnan(x) for x in [msg.temperature,msg.current,msg.charge,msg.capacity,msg.design_capacity,msg.percentage]))
    else:
        out.update(values={v.key:v.value for s in msg.status for v in s.values},levels=[int.from_bytes(s.level,"little") if isinstance(s.level,bytes) else int(s.level) for s in msg.status])
    return out

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--seconds',type=float,default=20);parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--allow-motion', action='store_true', help='omit stationary odometry/IMU thresholds')
    args=parser.parse_args()
    if not 5 <= args.seconds <= 120: parser.error('seconds must be in 5..120')
    validation=TelemetryValidation(allow_motion=args.allow_motion);rclpy.init();node=rclpy.create_node('robot_telemetry_observer')
    subscriptions=[]
    for key,topic,typ in [('odom','/odom',Odometry),('imu','/imu/data_raw',Imu),('battery','/battery_state',BatteryState),('diagnostics','/diagnostics',DiagnosticArray)]:
        def cb(message,key=key):
            now_ns=time.time_ns();item=record(key,message);item['received_ns']=now_ns;item['age_ms']=(now_ns-item['stamp_ns'])/1e6
            validation.accept(key,item,now_ns/1e9)
        subscriptions.append(node.create_subscription(typ,topic,cb,qos_profile_sensor_data))
    start=time.monotonic()
    try:
        while time.monotonic()-start < args.seconds:rclpy.spin_once(node,timeout_sec=0.1)
    finally:
        result=validation.summary();result['duration_seconds']=time.monotonic()-start
        for topic in ('odom','imu','battery'):
            if result['counts'][topic] < args.seconds*8:
                result['errors'].append(topic+': observed rate below 8Hz over bounded session')
        result['passed']=result['passed'] and not result['errors']
        def clean(value):
            if isinstance(value,float) and not math.isfinite(value):return None
            if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
            if isinstance(value,list):return [clean(v) for v in value]
            return value
        args.out.parent.mkdir(parents=True,exist_ok=True);args.out.write_text(json.dumps(clean(result),indent=2,allow_nan=False)+'\n')
        from collections import Counter
        print(json.dumps({k:v for k,v in result.items() if k not in ('samples','errors')} | {'error_counts':dict(Counter(result['errors']))}),flush=True)
        node.destroy_node();rclpy.shutdown()
    return 0 if result['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
