import csv
from pathlib import Path
import socket
import tempfile
import threading
import unittest
from xrce_relay import xrce_observation, relay, TimingLog

# Real loopback frames from the project's pinned native client and Humble Agent.
CREATE = bytes.fromhex('8000000000011000585243450100010fa50328018100fc01')
PING = bytes.fromhex('8100000002010800000afffd02000000')
PONG = bytes.fromhex('8100000006011c00000afffd0001010d585243450100010f00010d000100000000000000')
NO_SESSION = bytes.fromhex('8000000006011c00000afffd0000010d585243450100010f00010d000100000000000000')


class RelayTest(unittest.TestCase):
    def test_replies_go_back_to_the_client_that_sent_each_datagram(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as agent, \
             socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as first, \
             socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as second, \
             socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as front:
            for sock in (agent, first, second, front):
                sock.bind(('127.0.0.1', 0))
                sock.settimeout(2)
            ready = threading.Event()
            output = {}
            def process():
                output.update(relay(front, '127.0.0.1', agent.getsockname(), 3, ready.set))
            worker = threading.Thread(target=process, daemon=True)
            worker.start()
            self.assertTrue(ready.wait(1))
            first.sendto(b'first', front.getsockname())
            a, sender_a = agent.recvfrom(64)
            second.sendto(b'second', front.getsockname())
            b, sender_b = agent.recvfrom(64)
            self.assertNotEqual(sender_a, sender_b)
            agent.sendto(b, sender_b)
            agent.sendto(a, sender_a)
            self.assertEqual(first.recvfrom(64), (b'first', front.getsockname()))
            self.assertEqual(second.recvfrom(64), (b'second', front.getsockname()))
            worker.join(4)
            self.assertEqual((output['to_agent'], output['to_robot']), (2,2))

    def test_agent_probe_requires_the_right_envelope_and_direction(self):
        self.assertEqual(xrce_observation(CREATE, 'robot_to_agent'), (128, 'create_client', '0xA5032801'))
        self.assertEqual(xrce_observation(PING, 'robot_to_agent'), (129, 'request', ''))
        self.assertEqual(xrce_observation(PONG, 'agent_to_robot'), (129, 'reply_session_known', ''))
        self.assertEqual(xrce_observation(NO_SESSION, 'agent_to_robot'), (128, 'reply_session_unknown', ''))
        self.assertEqual(xrce_observation(PING, 'agent_to_robot'), (None, '', ''))
        self.assertEqual(xrce_observation(PONG[:-1], 'agent_to_robot'), (None, '', ''))
        self.assertEqual(xrce_observation(PONG[:8]+bytes.fromhex('000b')+PONG[10:], 'agent_to_robot'), (None, '', ''))

    def test_timing_captures_both_directions_without_payload(self):
        with tempfile.TemporaryDirectory() as tmp, \
             socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as agent, \
             socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot, \
             socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as front:
            for sock in (agent, robot, front):
                sock.bind(('127.0.0.1', 0))
                sock.settimeout(2)
            path = Path(tmp)/'xrce_timing.tsv'
            timing = TimingLog(path)
            ready = threading.Event()
            worker = threading.Thread(target=relay, args=(front, '127.0.0.1', agent.getsockname(), .6, ready.set),
                                      kwargs={'timing':timing}, daemon=True)
            try:
                worker.start()
                self.assertTrue(ready.wait(1))
                robot.sendto(b'private-probe', front.getsockname())
                data, sender = agent.recvfrom(64)
                self.assertEqual(data, b'private-probe')
                agent.sendto(b'reply', sender)
                self.assertEqual(robot.recvfrom(64)[0], b'reply')
                robot.sendto(PING, front.getsockname())
                self.assertEqual(agent.recvfrom(64), (PING, sender))
                agent.sendto(PONG, sender)
                self.assertEqual(robot.recvfrom(64)[0], PONG)
                worker.join(2)
                self.assertFalse(worker.is_alive())
            finally:
                timing.close()
            text = path.read_text(encoding='ascii')
            self.assertNotIn('private-probe', text)
            records=list(csv.DictReader(text.splitlines(), delimiter='\t'))
            self.assertNotIn(PONG.hex(), text)
            self.assertEqual([x['direction'] for x in records], ['robot_to_agent','agent_to_robot']*2)
            self.assertEqual([x['bytes'] for x in records], ['13','5','16','36'])
            self.assertEqual([x['probe'] for x in records], ['', '', 'request', 'reply_session_known'])
            self.assertEqual([x['xrce_session'] for x in records], ['', '', '129', '129'])
            self.assertEqual([x['relay_agent_port'] for x in records], ['', '', str(sender[1]), str(sender[1])])
            self.assertTrue(all(x['forwarded']=='1' and int(x['forward_us'])>=0 for x in records))


if __name__ == '__main__':
    unittest.main()
