"""Validate read-only ROS telemetry; fixture results never imply hardware acceptance."""
import math
class TelemetryValidation:
    def __init__(self, *, allow_motion=False):
        self.allow_motion = allow_motion
        self.records = {key: [] for key in ('odom', 'imu', 'battery', 'diagnostics')}
        self.errors = []
        self.startup_diagnostics = 0
    def accept(self, topic, item, now):
        stamp = item['stamp_ns']
        if topic == 'diagnostics' and stamp == 0:
            self.startup_diagnostics += 1
            return
        records = self.records[topic]
        if stamp <= 1_000_000_000_000_000_000 or not -0.1 <= now - stamp / 1e9 <= 0.75:
            self.errors.append(topic + ': epoch/age invalid')
        if records and stamp <= records[-1]['stamp_ns']:
            self.errors.append(topic + ': non-increasing stamp')
        if topic == 'odom':
            if item['frame_id'] != 'odom' or item['child_frame_id'] != 'base_link':
                self.errors.append('odom: frame mismatch')
            if not all(math.isfinite(x) for x in item['position'] + item['quaternion'] + item['twist']):
                self.errors.append('odom: nonfinite value')
            if abs(sum(x*x for x in item['quaternion']) - 1) > 1e-4:
                self.errors.append('odom: nonunit quaternion')
            if not self.allow_motion and max(abs(x) for x in item['twist']) > 0.01:
                self.errors.append('odom: expected stationary sample')
            if item['pose_covariance'][0] <= 0 or item['pose_covariance'][14] < 1000:
                self.errors.append('odom: covariance mismatch')
        elif topic == 'imu':
            if item['frame_id'] != 'imu_link' or item['orientation_covariance'][0] != -1:
                self.errors.append('imu: frame/orientation mismatch')
            norm = math.sqrt(sum(x*x for x in item['accel']))
            if not math.isfinite(norm) or not all(math.isfinite(x) for x in item['gyro']):
                self.errors.append('imu: nonfinite SI values')
            elif not self.allow_motion and (not 8 <= norm <= 12 or any(abs(x) > 0.2 for x in item['gyro'])):
                self.errors.append('imu: implausible stationary SI values')
        elif topic == 'battery':
            if item['frame_id'] != 'base_link' or not 6 <= item['voltage'] <= 8.6 or not item['unknown_fields_nan']:
                self.errors.append('battery: values/frame mismatch')
        elif topic == 'diagnostics':
            values = item['values']
            if values.get('arm') != '0' or values.get('faults') != '0' or values.get('uart_link') != '1' or values.get('epoch_synced') != '1':
                self.errors.append('diagnostics: stationary link gate mismatch')
        records.append(item)
    def summary(self):
        counts = {key: len(value) for key, value in self.records.items()}
        enough = all(counts[key] >= 30 for key in ('odom', 'imu', 'battery')) and counts['diagnostics'] >= 3
        return {'passed': enough and not self.errors, 'counts': counts, 'errors': self.errors,
                'startup_diagnostics': self.startup_diagnostics, 'samples': self.records}
