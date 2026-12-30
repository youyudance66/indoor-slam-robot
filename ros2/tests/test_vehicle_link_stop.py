"""Offline replay of the ESP32 stops through diagnostic, ticket and navigation bridge."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from live_control import LiveControl
from drive_stop_report import decode

MS = 1_000_000
NOW = 1_797_168_615_327_000_000


class VehicleStopTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name)
        self.node = Mock(serial=14, active=True)
        self.node.create_publisher.return_value.get_subscription_count.return_value = 1
        self.abort = Mock()
        self.live = LiveControl(self.node, self.folder, self.abort)
        self.live.state = 'driving'
        self.live.was_forwarded = True
        self.live.owner = self.live.bound_owner = b'controller'
        self.live.first_forwarded_ns = NOW - 9_800*MS
        self.live.odom_ns = self.live.scan_ns = self.live.cmd_ns = NOW-30*MS
        self.live.emit = Mock()
        self.clock = patch('live_control.time.time_ns', return_value=NOW)
        self.now = self.clock.start()
        self.addCleanup(self.clock.stop)

    def receive_stop(self, reason=18, age=349, phase=5, synced='1'):
        msg = DiagnosticArray(status=[DiagnosticStatus(name='robot_base/drive_stop', values=[
            KeyValue(key='drive_stop_v1', value=f'31,308990,{age},{reason},{phase},5,48,9,0'),
            KeyValue(key='epoch_synced', value=synced)])])
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(NOW-30*MS,1_000_000_000)
        self.live.wheel_feedback(msg)

    def respond(self, state='DISARMED', *, elapsed=20, accepted=True, ack=None,
                ticket_override=None, odom_age=30):
        ticket, *_ = self.live.vehicle_stop
        (self.folder/f'response-{ticket}.json').write_text(json.dumps({
            'id':ticket_override or ticket, 'ack_ns':NOW+elapsed*MS if ack is None else ack,
            'accepted':accepted, 'state':state}))
        self.now.return_value = NOW+elapsed*MS
        self.live.scan_ns = self.live.cmd_ns = self.now.return_value-30*MS
        self.live.odom_ns = self.now.return_value-odom_age*MS
        self.live.tick()

    def actions(self):
        return [json.loads(f.read_text())['action'] for f in sorted(self.folder.glob('request-*.json'))]

    def test_valid_stop_waits_for_authenticated_disarm_then_uses_existing_stop(self):
        self.receive_stop()
        self.receive_stop()  # Retained/repeated diagnostic cannot issue another status request.
        self.assertEqual(self.actions(), ['status'])
        self.abort.assert_not_called()
        self.respond()
        self.assertEqual(self.actions(), ['status', 'stop'])
        self.assertEqual(self.live.state, 'stopping')
        self.abort.assert_called_once()
        self.assertEqual(self.abort.call_args.args, ('ESP32 link stop confirmed',))
        self.assertEqual(self.abort.call_args.kwargs['vehicle_stop']['reason'], 'EPOCH_SHIFT')
        self.assertEqual((self.live.emit.call_args.args[0].linear.x, self.live.emit.call_args.args[0].angular.z), (0.,0.))

    def test_real_race_reports_confirmed_stop_without_losing_sensor_retry(self):
        self.receive_stop(reason=19)
        self.respond(elapsed=318, odom_age=315)
        self.assertEqual(self.actions(), ['status', 'stop'])
        self.abort.assert_called_once()
        self.assertEqual(self.abort.call_args.args, ('ESP32 link stop confirmed',))
        self.assertEqual(self.abort.call_args.kwargs['blocked_by'], ['odom_stale'])
        self.assertTrue(self.abort.call_args.kwargs['retryable'])
        self.assertEqual(self.abort.call_args.kwargs['vehicle_stop']['reason'], 'ROS_PROGRESS_TIMEOUT')

    def test_feedback_grace_does_not_mask_a_confirmed_vehicle_stop(self):
        self.receive_stop(reason=19)
        self.respond(elapsed=318, odom_age=296)
        self.assertEqual(self.actions(), ['status', 'stop'])
        self.assertEqual(self.live.state, 'stopping')
        self.abort.assert_called_once()
        self.assertEqual(self.abort.call_args.args, ('ESP32 link stop confirmed',))

    def test_stale_feedback_stops_even_if_status_missing(self):
        self.receive_stop(reason=19)
        self.respond(elapsed=318, odom_age=315, ticket_override='wrong')
        self.assertEqual(self.actions(), ['status', 'stop'])
        self.abort.assert_called_once()
        self.assertEqual(self.abort.call_args.args, ('feedback or controller stopped updating',))
        self.assertTrue(self.abort.call_args.kwargs['retryable'])

    def test_previous_goal_and_normal_stops_do_not_request_status(self):
        self.live.first_forwarded_ns = NOW-100*MS
        self.receive_stop()
        self.assertEqual(self.actions(), [])
        self.live.drive_stop.saved.clear()
        self.live.first_forwarded_ns = NOW-5_000*MS
        self.receive_stop(reason=1)
        self.assertEqual(self.actions(), [])
        self.abort.assert_not_called()

    def test_reports_without_sync_or_for_manual_input_do_not_cancel_navigation(self):
        self.receive_stop(synced='0')
        self.live.manual = True
        self.receive_stop()
        self.assertEqual(self.actions(), [])
        self.abort.assert_not_called()

    def test_unconfirmed_wrong_or_delayed_reply_keeps_existing_behavior(self):
        self.receive_stop(reason=2)  # Legacy firmware supplies the generic reason.
        self.respond(ticket_override='wrong')
        self.respond(state='ACTIVE')
        self.abort.assert_not_called()
        self.live.drive_stop.saved.clear()
        self.receive_stop()
        self.respond(elapsed=521)
        self.assertEqual(self.actions(), ['status','status'])
        self.abort.assert_not_called()
        self.assertEqual(self.live.state, 'driving')

    def test_reply_cannot_cancel_a_different_goal(self):
        self.receive_stop()
        self.node.serial += 1
        self.respond()
        self.abort.assert_not_called()
        self.assertIsNone(self.live.vehicle_stop)

    def test_wire_reason_codes_remain_backward_compatible(self):
        reasons = {2:'LINK_LOST',16:'ROS_OFFLINE',17:'EPOCH_INVALID',18:'EPOCH_SHIFT',
                   19:'ROS_PROGRESS_TIMEOUT',20:'WIFI_OFFLINE'}
        for number, name in reasons.items():
            self.assertEqual(decode(f'31,308990,349,{number},5,5,48,9,0')['reason'],name)
        self.assertIsNone(decode('31,308990,349,21,5,5,48,9,0'))


if __name__ == '__main__':
    unittest.main()
