"""UDP relay from the known ESP32 endpoint to the local WSL Agent."""
import argparse
from collections import Counter
import ipaddress
import json
from pathlib import Path
import queue
import selectors
import socket
import threading
import time


PING_OBJECT = bytes.fromhex('000afffd')  # Request 10, Agent object ID


def xrce_observation(packet, direction):
    """Recognize the installed client's Agent probes and session creation."""
    if len(packet) < 8 or packet[1] != 0:
        return None, '', ''
    session = packet[0]
    offset = 4 if session >= 0x80 else 8
    if len(packet) < offset + 8:
        return None, '', ''
    kind, flags = packet[offset:offset + 2]
    size = int.from_bytes(packet[offset + 2:offset + 4], 'little')
    body = offset + 4
    if body + size != len(packet):
        return None, '', ''
    if (direction == 'robot_to_agent' and kind == 0 and size >= 16
            and packet[body:body + 4] == b'XRCE'):
        # The client key also appears in the Agent log; WSL can rewrite source ports.
        return session, 'create_client', '0x'+packet[body + 8:body + 12].hex().upper()
    if packet[body:body + 4] != PING_OBJECT:
        return None, '', ''
    endian = 'little' if flags & 1 else 'big'
    if (direction == 'robot_to_agent' and kind == 2 and size == 8
            and int.from_bytes(packet[body + 4:body + 8], endian) == 2):  # INFO_ACTIVITY
        return session, 'request', ''
    if direction == 'agent_to_robot' and kind == 6 and size >= 6:
        # INFO BaseObjectReply holds result status and implementation status.
        # Project Agent sets the latter if it recognizes the client session.
        result, implementation = packet[body + 4:body + 6]
        if result == 0 and implementation in (0, 1):
            return session, ('reply_session_known' if implementation else 'reply_session_unknown'), ''
        return session, 'reply_other_status', ''
    return None, '', ''


class TimingLog:
    """Optional bounded metadata queue; disk writes stay out of the relay loop."""
    fields = ('index\trx_ns\tforward_us\tdirection\trobot_port\tbytes\tforwarded'
              '\tprobe\txrce_session\trelay_agent_port\tclient_key\n')

    def __init__(self, path):
        self.stream = path.open('x', encoding='ascii', newline='\n')
        self.rows = queue.Queue(maxsize=4096)
        self.index = self.dropped = 0
        self.finished = threading.Event()
        self.worker = threading.Thread(target=self.write_rows, daemon=True)
        self.worker.start()

    def note(self, rx, received_mono, direction, port, packet, forwarded, agent_socket):
        self.index += 1
        delay = (time.monotonic_ns()-received_mono)//1000
        session, probe, client_key = xrce_observation(packet, direction)
        relay_port = ''
        if probe and agent_socket is not None:
            try:
                relay_port = agent_socket.getsockname()[1]
            except OSError:
                pass  # A failed lookup must not affect the relay or erase the observation.
        row = (self.index, rx, delay, direction, port, len(packet), int(forwarded),
               probe, session if session is not None else '', relay_port, client_key)
        try:
            self.rows.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def write_rows(self):
        try:
            with self.stream as out:
                out.write(self.fields)
                out.flush()
                while not self.finished.is_set() or not self.rows.empty():
                    try:
                        first = self.rows.get(timeout=.10)
                    except queue.Empty:
                        continue
                    batch = [first]
                    for _ in range(127):
                        try:
                            batch.append(self.rows.get_nowait())
                        except queue.Empty:
                            break
                    out.write(''.join('\t'.join(map(str, row))+'\n' for row in batch))
                    out.flush()
        except OSError as exc:
            print(f'Relay timing could not be fully saved: {exc}', flush=True)

    def close(self):
        self.finished.set()
        self.worker.join(timeout=1)


def relay(front, allowed_ip, agent, seconds, ready=lambda: None, *, timing=None):
    stats = Counter(to_agent=0, to_robot=0, ignored=0, io_errors=0)
    connections = {}
    with selectors.DefaultSelector() as loop:
        def remove(peer):
            sock, _ = connections.pop(peer)
            loop.unregister(sock)
            sock.close()

        front.setblocking(False)
        loop.register(front, selectors.EVENT_READ)
        end = time.monotonic() + seconds
        ready()
        try:
            while (remaining := end-time.monotonic()) > 0:
                for key, _ in loop.select(min(remaining, .2)):
                    now = time.monotonic()
                    peer = key.data
                    traced = agent_socket = None
                    sent = False
                    try:
                        if peer is None:
                            packet, peer = front.recvfrom(65535)
                            origin = (time.time_ns(), time.monotonic_ns()) if timing else None
                            if peer[0] != allowed_ip or not 1 <= len(packet) <= 2048 or packet.startswith(b'LDR2'):
                                stats['ignored'] += 1
                                continue
                            if timing:
                                traced = (*origin, 'robot_to_agent', peer[1], packet)
                            if peer not in connections:
                                if len(connections) >= 16:
                                    remove(min(connections, key=lambda p: connections[p][1]))
                                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                                try:
                                    sock.connect(agent)
                                    sock.setblocking(False)
                                    loop.register(sock, selectors.EVENT_READ, peer)
                                except OSError:
                                    sock.close()
                                    raise
                            else:
                                sock, _ = connections[peer]
                            connections[peer] = (sock, now)
                            agent_socket = sock
                            sock.send(packet)
                            sent = True
                            stats['to_agent'] += 1
                        elif peer in connections and connections[peer][0] is key.fileobj:
                            packet = key.fileobj.recv(65535)
                            origin = (time.time_ns(), time.monotonic_ns()) if timing else None
                            if not 1 <= len(packet) <= 2048:
                                stats['ignored'] += 1
                                continue
                            if timing:
                                traced = (*origin, 'agent_to_robot', peer[1], packet)
                                agent_socket = key.fileobj
                            front.sendto(packet, peer)
                            sent = True
                            connections[peer] = (key.fileobj, now)
                            stats['to_robot'] += 1
                    except OSError:
                        stats['io_errors'] += 1
                    finally:
                        if traced is not None:
                            timing.note(*traced, sent, agent_socket)
                now = time.monotonic()
                for peer, (_, activity) in list(connections.items()):
                    if now - activity > 12:
                        remove(peer)
        finally:
            for peer in list(connections):
                remove(peer)
    return dict(stats)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--agent', type=ipaddress.IPv4Address, required=True)
    p.add_argument('--bind', type=ipaddress.IPv4Address, default='10.90.77.10')
    p.add_argument('--source', type=ipaddress.IPv4Address, default='10.90.77.96')
    duration = p.add_mutually_exclusive_group()
    duration.add_argument('--continuous', action='store_true')
    duration.add_argument('--seconds', type=int, default=46, choices=range(5, 121), metavar='5..120')
    p.add_argument('--timing-log', type=Path, help='save relay timing and Agent probe/session metadata')
    args = p.parse_args()
    if args.bind.is_unspecified or args.agent.is_unspecified or args.source.is_unspecified:
        p.error('explicit endpoints are required')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as front:
        front.bind((str(args.bind), 8888))
        timing = TimingLog(args.timing_log) if args.timing_log else None
        try:
            report=relay(front, str(args.source), (str(args.agent), 18888), float('inf') if args.continuous else args.seconds,
                         lambda: print('Relay ready on UDP 8888', flush=True), timing=timing)
        finally:
            if timing:
                timing.close()
                if timing.dropped:
                    print(f'Timing queue dropped {timing.dropped} rows', flush=True)
    print(json.dumps(report), flush=True)
    return not (report['to_agent'] and report['to_robot'] and not report['io_errors'])

if __name__ == '__main__':
    raise SystemExit(main())

