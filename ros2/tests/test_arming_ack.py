"""Deterministic tests for a Windows reply arriving during a WSL mailbox read."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import Twist

from live_control import LiveControl

NS = 1_000_000


class ArmingAckTests(unittest.TestCase):
    def tick_with_reply(self, *, prior_command_ms, ack_offset_ms, reply_override=None):
        before = 1_000 * NS
        finished = before
        node = Mock()
        node.create_publisher.return_value.get_subscription_count.return_value = 1
        faults = Mock()
        with tempfile.TemporaryDirectory() as directory:
            control = LiveControl(node, directory, faults)
            control.state = 'arming'
            control.ticket = 'motion-ticket'
            control.owner = control.bound_owner = b'nav-owner'
            control.request_at_ns, control.until = before-50*NS, before+300*NS
            control.odom_ns = control.scan_ns = before-30*NS
            control.cmd_ns = before-prior_command_ms*NS
            control.latest = Twist()
            control.latest.linear.x = .05
            control.emit = Mock()

            def read_reply(*args, **kwargs):
                nonlocal finished
                finished = before+35*NS
                return json.dumps({'id':control.ticket, 'accepted':True, 'state':'SESSION',
                                   'ack_ns':before+ack_offset_ms*NS, **(reply_override or {})})

            with patch('live_control.time.time_ns', side_effect=lambda: finished):
                with patch.object(Path,'read_text',side_effect=read_reply):
                    control.tick()
                if control.state == 'driving':
                    # Unsent pre-ACK command stays discarded; a new command can run.
                    control.emit.assert_not_called()
                    command = Twist()
                    command.linear.x = .04
                    control.accept_command(command,finished)
                    control.emit.assert_called_once_with(command,finished)
        return control, faults

    def test_ack_arriving_during_read_uses_fresh_clock(self):
        control, faults = self.tick_with_reply(prior_command_ms=20, ack_offset_ms=15)
        self.assertEqual(control.state,'driving')
        faults.assert_not_called()

    def test_expired_after_read_never_forwards(self):
        control, faults = self.tick_with_reply(prior_command_ms=104, ack_offset_ms=15)
        self.assertEqual(control.state,'stopping')
        self.assertIn('cmd_stale',faults.call_args.kwargs['blocked_by'])
        self.assertTrue(all(call.args[0].linear.x == call.args[0].angular.z == 0.
                            for call in control.emit.call_args_list))

    def test_ack_later_than_read_never_forwards(self):
        control, faults = self.tick_with_reply(prior_command_ms=20, ack_offset_ms=45)
        self.assertEqual(control.state,'stopping')
        faults.assert_called_once_with('wireless ARM not confirmed')
        self.assertTrue(all(call.args[0].linear.x == call.args[0].angular.z == 0.
                            for call in control.emit.call_args_list))

    def test_unsigned_defaults_are_not_reported_as_esp32_rejection(self):
        for state, reason in [('ARM_NO_REPLY', 'wireless ARM no reply'),
                              ('ARM_INVALID_REPLY', 'invalid wireless ARM reply'),
                              ('ARM_NOT_SENT', 'wireless ARM not sent')]:
            with self.subTest(state=state):
                control, faults = self.tick_with_reply(prior_command_ms=20, ack_offset_ms=15,
                    reply_override={'accepted':False, 'state':state})
                self.assertEqual(control.state, 'stopping')
                faults.assert_called_once_with(reason, arm_state=state)

    def test_authenticated_negative_arm_reply_is_reported_as_esp32_rejection(self):
        control, faults = self.tick_with_reply(prior_command_ms=20, ack_offset_ms=15,
                    reply_override={'action':'arm', 'accepted':False, 'state':'DISARMED'})
        self.assertEqual(control.state, 'stopping')
        faults.assert_called_once_with('ESP32 rejected ARM', arm_state='DISARMED')


if __name__ == '__main__':
    unittest.main()
