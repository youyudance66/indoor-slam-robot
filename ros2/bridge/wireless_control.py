"""Explicit authenticated actions for the robot, separate from ROS velocity."""
import argparse
import hmac
from ipaddress import IPv4Address
import json
from pathlib import Path
import secrets
import socket
import struct
import sys

PORT = 8890
KEY_PATH = Path(__file__).resolve().parents[1] / 'build' / 'wireless_private' / 'operator.key'
HEADER = struct.Struct('!4sBBB16s16s')
OPERATIONS = {'status': 1, 'arm': 2, 'stop': 3}
STATES = ('STOPPING', 'DISARMED', 'SESSION', 'ARM', 'WAIT_INPUT', 'ACTIVE')


class ProtocolError(ValueError):
    pass


def exchange(address, key, action, *, port=PORT, timeout=0.8):
    if len(key) != 32:
        raise ProtocolError('Expected a 32-byte operator key')
    op = OPERATIONS[action]
    client = secrets.token_bytes(16)

    def encode(kind, server):
        data = HEADER.pack(b'RWC1', kind, op, 0, client, server)
        return data + hmac.digest(key, data, 'sha256')

    def decode(data, kinds):
        body, tag = data[:HEADER.size], data[HEADER.size:]
        if len(body) != HEADER.size or not hmac.compare_digest(tag, hmac.digest(key, body, 'sha256')):
            raise ProtocolError('Invalid response authentication')
        magic, kind, actual_op, state, actual_client, server = HEADER.unpack(body)
        if magic != b'RWC1' or kind not in kinds or actual_op != op or actual_client != client:
            raise ProtocolError('Response does not match this request')
        return kind, state, server

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout)
        sock.connect((str(IPv4Address(address)), port))
        sock.send(encode(1, bytes(16)))
        _, state, server = decode(sock.recv(128), (2,))
        if state or not any(server):
            raise ProtocolError('Invalid challenge')
        # An ARM with a lost response is deliberately never retried automatically.
        sock.send(encode(3, server))
        kind, state, echoed = decode(sock.recv(128), (4, 5))
    if echoed != server or not 1 <= state <= len(STATES):
        raise ProtocolError('Invalid result state or challenge')
    return {'action': action, 'accepted': kind == 4, 'state': STATES[state-1]}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--robot', type=IPv4Address, required=True)
    p.add_argument('--key-file', type=Path, default=KEY_PATH)
    p.add_argument('--confirm-arm', action='store_true')
    p.add_argument('action', choices=OPERATIONS)
    a = p.parse_args()
    if a.action == 'arm' and not a.confirm_arm:
        p.error('ARM requires --confirm-arm; check the local setup before enabling')
    try:
        result = exchange(a.robot, a.key_file.read_bytes(), a.action)
    except (OSError, ValueError) as error:
        print(f'Wireless action not confirmed: {error}', file=sys.stderr)
        return 1
    print(json.dumps(result))
    return not result['accepted']


if __name__ == '__main__':
    raise SystemExit(main())