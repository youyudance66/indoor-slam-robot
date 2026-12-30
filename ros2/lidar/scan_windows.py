"""Receive robot lidar UDP on Windows and pass it locally to WSL's ROS 2 bench."""
import argparse
import json
from contextlib import nullcontext
from pathlib import Path
import socket
import subprocess
import time

from capture_lidar import decode_wire_datagram
from scan_timing import DatagramOrder, encode_pipe_record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', default='10.90.77.10')
    parser.add_argument('--source', default='10.90.77.96')
    parser.add_argument('--port', type=int, default=8888)
    parser.add_argument('--shared-ros', action='store_true', help='use the control Agent ROS graph')
    parser.add_argument('--out', type=Path)
    parser.add_argument('--wire-out', type=Path, help='save validated UDP bytes and host ingress timestamps')
    duration = parser.add_mutually_exclusive_group()
    duration.add_argument('--continuous', action='store_true')
    duration.add_argument('--seconds', type=int, default=12, choices=range(8, 121), metavar='8..120')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error('port must be in 1..65535')
    wsl = ['wsl.exe', '-d', 'Ubuntu-22.04', '--exec']
    def as_wsl(path):
        return subprocess.check_output([*wsl, 'wslpath', '-a', '-u', str(path.resolve())]).decode('utf-8').strip()
    tools = as_wsl(Path(__file__).parent)
    command = [*wsl, 'bash', tools + '/run_scan.sh']
    if args.shared_ros:
        command.append('--shared-ros')
    command.extend([tools + '/scan_ros.py', '--stdin'])
    if args.out:
        command.extend(['--out', as_wsl(args.out)])
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx:
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
        rx.bind((args.bind, args.port))
        print(f'Windows listening at {args.bind}:{args.port} for {args.source}; forwarding to ROS 2 via stdin', flush=True)
        wire = args.wire_out.open('xb', buffering=0) if args.wire_out else nullcontext()
        with wire as archive, subprocess.Popen(command, stdin=subprocess.PIPE, bufsize=0) as child:
            began = None
            deadline = time.monotonic() + 10
            order = DatagramOrder()
            redundant = 0

            def forward(records):
                for record in records:
                    child.stdin.write(record)

            try:
                while time.monotonic() < deadline and child.poll() is None:
                    forward(order.drain(time.monotonic_ns()))
                    due = order.deadline
                    rx.settimeout(.25 if due is None else max(.001, (due-time.monotonic_ns())/1e9))
                    try:
                        payload, peer = rx.recvfrom(2048)
                        received_ns = time.time_ns()
                        received_mono_ns = time.monotonic_ns()
                    except socket.timeout:
                        continue
                    if peer[0] != args.source:
                        continue
                    try:
                        (primary, chunk), backup = decode_wire_datagram(payload)
                    except ValueError:
                        continue
                    if began is None:
                        began = time.monotonic()
                        deadline = float('inf') if args.continuous else began + args.seconds
                        print(f'Live lidar packets from {peer[0]}', flush=True)
                    if archive is not None:
                        archive.write(encode_pipe_record(payload, received_ns))
                    record = encode_pipe_record(primary, received_ns)
                    previous = None
                    if backup is not None:
                        redundant += 1
                        # Preserve the ESP32 source time in the inner record.
                        # Its first observed host time is the bundle's arrival.
                        previous = encode_pipe_record(backup[0], received_ns)
                    forward(order.feed(chunk.boot, chunk.sequence, record, received_mono_ns, backup=previous))
            except BrokenPipeError:
                pass
            finally:
                print("Lidar UDP relay: " + json.dumps(dict(redundant_datagrams=redundant,
                      recovered_sequences=order.recovered)), flush=True)
                child.stdin.close()
                try:
                    child.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
                    raise
            return child.returncode


if __name__ == '__main__':
    raise SystemExit(main())


