"""Keep the exact validated ingress record used by ROS for guard replay."""
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import MagicMock, patch

from capture_lidar import HEADER, REDUNDANT_HEADER
import scan_windows
from scan_timing import decode_pipe_record


class WirelessCaptureTest(unittest.TestCase):
    def test_saves_the_forwarded_datagram_and_ingress_time_only(self):
        peer = ('127.0.0.1', 4321)
        valid = HEADER.pack(b'LDR2', 7, 21, 723, 0, 0, 0, 0) + b'\xaa\x55'
        sock = MagicMock()
        sock.recvfrom.side_effect = [(valid, ('127.0.0.2', 4321)), (b'bad', peer), (valid, peer)]
        child = MagicMock()
        child.poll.side_effect = (None, None, None, 0)
        child.wait.return_value = child.returncode = 0
        with TemporaryDirectory() as d:
            data = Path(d) / 'lidar_wire.tsv'
            with patch.object(sys, 'argv',
                              ['scan_windows.py', '--bind', peer[0], '--source', peer[0], '--wire-out', str(data)]), \
                 patch.object(scan_windows.socket, 'socket') as factory, \
                 patch.object(scan_windows.time, 'time_ns', side_effect=(101, 102, 103)), \
                 patch.object(scan_windows.subprocess, 'check_output', return_value=b'/tmp/tools\n'), \
                 patch.object(scan_windows.subprocess, 'Popen') as popen:
                factory.return_value.__enter__.return_value = sock
                popen.return_value.__enter__.return_value = child
                self.assertEqual(scan_windows.main(), 0)
                record = data.read_bytes()
                child.stdin.write.assert_called_once_with(record)
                self.assertEqual(decode_pipe_record(record), (valid, 103))

    def test_wire_retains_arrival_order_and_pipe_receives_corrected_order(self):
        peer = ('127.0.0.1', 4321)
        def payload(seq):
            return HEADER.pack(b'LDR2', 7, seq, seq*27, 0, 0, 0, 0) + b'\xaa\x55'
        sock, child = MagicMock(), MagicMock()
        sock.recvfrom.side_effect = [(payload(seq),peer) for seq in (10,12,11)]
        child.poll.side_effect = (None,None,None,0)
        child.wait.return_value = child.returncode = 0
        with TemporaryDirectory() as d:
            data = Path(d) / 'lidar_wire.tsv'
            with patch.object(sys,'argv',['scan_windows.py','--source',peer[0],'--wire-out',str(data)]), \
                 patch.object(scan_windows.socket,'socket') as factory, \
                 patch.object(scan_windows.time,'time_ns',side_effect=(101,102,103)), \
                 patch.object(scan_windows.time,'monotonic_ns',return_value=100), \
                 patch.object(scan_windows.subprocess,'check_output',return_value=b'/tmp/tools\n'), \
                 patch.object(scan_windows.subprocess,'Popen') as popen:
                factory.return_value.__enter__.return_value = sock
                popen.return_value.__enter__.return_value = child
                self.assertEqual(scan_windows.main(),0)
            raw = [decode_pipe_record(line) for line in data.read_bytes().splitlines()]
            forwarded = [decode_pipe_record(call.args[0]) for call in child.stdin.write.call_args_list]
            self.assertEqual(raw,[(payload(10),101),(payload(12),102),(payload(11),103)])
            self.assertEqual(forwarded,[raw[0],raw[2],raw[1]])

    def test_bundles_recover_one_loss_without_replaying_a_late_original(self):
        peer = ('127.0.0.1', 4321)
        def payload(seq):
            return HEADER.pack(b'LDR2', 7, seq, seq*27, 0, 0, 0, 0) + bytes([seq])
        def bundle(seq):
            primary, previous = payload(seq), payload(seq-1)
            return REDUNDANT_HEADER.pack(b'LDR3',len(primary),len(previous)) + primary + previous
        wire = [bundle(10),bundle(12),bundle(11),bundle(13)]
        sock, child = MagicMock(), MagicMock()
        sock.recvfrom.side_effect = [(row,peer) for row in wire]
        child.poll.side_effect = (None,None,None,None,0)
        child.wait.return_value = child.returncode = 0
        with TemporaryDirectory() as d:
            data = Path(d) / 'lidar_wire.tsv'
            with patch.object(sys,'argv',['scan_windows.py','--source',peer[0],'--wire-out',str(data)]), \
                 patch.object(scan_windows.socket,'socket') as factory, \
                 patch.object(scan_windows.time,'time_ns',side_effect=(101,102,103,104)), \
                 patch.object(scan_windows.time,'monotonic_ns',return_value=100), \
                 patch.object(scan_windows.subprocess,'check_output',return_value=b'/tmp/tools\n'), \
                 patch.object(scan_windows.subprocess,'Popen') as popen:
                factory.return_value.__enter__.return_value = sock
                popen.return_value.__enter__.return_value = child
                self.assertEqual(scan_windows.main(),0)
            raw = [decode_pipe_record(line) for line in data.read_bytes().splitlines()]
            forwarded = [decode_pipe_record(call.args[0]) for call in child.stdin.write.call_args_list]
            self.assertEqual(raw,list(zip(wire,(101,102,103,104))))
            self.assertEqual(forwarded,[(payload(10),101),(payload(11),102),(payload(12),102),(payload(13),104)])


if __name__ == '__main__':
    unittest.main()
