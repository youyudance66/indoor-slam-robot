"""Verify the largest wheel trace DiagnosticArray fits the pinned XRCE transport."""
import re
from pathlib import Path
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.serialization import serialize_message

root=Path(__file__).resolve().parents[2]
text=(root/'esp32/main/ros_messages.c').read_text(encoding='utf-8')
keys=re.search(r'\*keys\[\]=\{([^}]+)\}',text).group(1)
keys=re.findall(r'"([a-z0-9_]+)"', keys)
lengths=[1,5,1,5,1,1,1,17,17,10,10,10,10,10,5,5,5,5,5,1,584]
assert len(keys)==len(lengths) and keys[-1]=='wheel_trace_v1'
msg=DiagnosticArray(status=[DiagnosticStatus(level=bytes([1]), name='robot_base/telemetry',
                    hardware_id='stm32f103_esp32s3', message='read-only telemetry OK',
                    values=[KeyValue(key=k,value='0'*n) for k,n in zip(keys,lengths)])])
size=len(serialize_message(msg))
assert size+32<=1400, size
print(f'Largest wheel trace diagnostics: {size} bytes CDR; at least {1400-size} bytes spare in XRCE MTU.')
