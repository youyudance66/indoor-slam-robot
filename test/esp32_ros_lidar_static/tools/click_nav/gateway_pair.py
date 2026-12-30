"""Collect ESP32 gateway echo measurements; never sends a packet to the robot."""
import argparse
import base64
from collections import Counter
from ipaddress import IPv4Address
from pathlib import Path
import socket
import struct
import time

PORT = 8891
PACKET = struct.Struct('<4s4sI16I')
MS = 1_000_000


def decode(data):
    magic, target, run, *items = PACKET.unpack(data)
    address = IPv4Address(target)
    if magic != b'GWP1' or address.is_unspecified or address.is_multicast:
        raise ValueError('unknown gateway packet')
    samples = []
    for i in range(0, 16, 4):
        seq, finish, elapsed, timeout = items[i:i+4]
        if seq == finish == elapsed == timeout == 0:
            continue
        if not (1 <= seq <= 720 and (seq-1)%4 == i//4 and 0 <= elapsed <= min(1000,finish)
                and timeout in (0,1)):
            raise ValueError('invalid sample')
        samples.append((seq, finish, elapsed, timeout))
    if not samples or max(s[0] for s in samples)-min(s[0] for s in samples) >= 4:
        raise ValueError('invalid history')
    return str(address), run, samples


def summarize(path, lidar, windows_probes, windows):
    lines = Counter()
    samples = {}
    for line in path.read_bytes().splitlines():
        try:
            received, payload = line.split(b'\t',1)
            ns = int(received)
            if not 0 < ns < 2**63:
                raise ValueError('invalid receipt')
            gateway, run, group = decode(base64.b64decode(payload,validate=True))
            lines['packets'] += 1
            for seq, finish, elapsed, timeout in group:
                key = (gateway,run,seq)
                if key in samples:
                    a,b,c,_ = samples[key]
                    if (a,b,c) != (finish,elapsed,timeout):
                        lines['conflicting_samples'] += 1
                    continue
                samples[key] = (finish,elapsed,timeout,ns)
        except (ValueError,struct.error):
            lines['invalid_packets'] += 1
    rtts = sorted(elapsed for _,elapsed,timeout,_ in samples.values() if timeout==0)
    result = dict(lines, samples=len(samples), timeouts=sum(v[2] for v in samples.values()),
                  sessions=len({(g,r) for g,r,_ in samples}), gateways=sorted({g for g,_,_ in samples}))
    if not result['samples']:
        return dict(result, alignment='no_esp_gateway_reports')
    result['rtt_ms'] = (dict(min=rtts[0],p50=rtts[(len(rtts)-1)//2],p95=rtts[(len(rtts)-1)*95//100],
                             max=rtts[-1]) if rtts else None)
    result['sequence_ranges'] = []
    for gateway, run in sorted({(g,r) for g,r,_ in samples}):
        seqs = sorted(s for g,r,s in samples if (g,r)==(gateway,run))
        result['sequence_ranges'].append({'run_id':run,'gateway':gateway,'first':seqs[0],'last':seqs[-1],
                                          'missing_inside':seqs[-1]-seqs[0]+1-len(seqs)})
    if lines['conflicting_samples'] or result['sessions']!=1 or len({chunk.boot for _,chunk in lidar})!=1:
        return dict(result, alignment='requires_one_esp_and_lidar_session_without_conflicts')
    if set(result['gateways']) != {g for *_,g in windows_probes}:
        return dict(result, alignment='windows_and_esp_gateway_not_confirmed_same')
    # Same uptime clock as lidar; minimum observed delay is unknown. This gives
    # estimated placement, not a synchronized one-way latency or proof of overlap.
    offsets = sorted(t - c.uptime_ms*MS for t,c in lidar)
    offset = offsets[0]
    if any(offset+v[0]*MS > v[3]+10*MS for v in samples.values()):
        return dict(result, alignment='inconsistent_esp_uptime_and_receive_time')
    result['alignment'] = 'estimated_from_esp_lidar_uptime'
    result['windows'] = []
    covered = 0
    for w in windows:
        a,b = w['overlap_start_ns'],w['overlap_end_ns']
        comparable = []
        for (_,_,seq),(done,elapsed,timeout,_) in sorted(samples.items()):
            end = offset+done*MS
            start = end-elapsed*MS
            # Include nearby probes for continuity; flag only the estimated overlaps.
            if start < b+250*MS and end >= a-250*MS:
                comparable.append({'sequence':seq,'start_offset_ms':round((start-a)/MS,2),
                                   'finish_offset_ms':round((end-a)/MS,2),'elapsed_ms':elapsed,
                                   'timeout':bool(timeout),'estimated_overlap':start < b and end >= a})
        overlapping = sum(s['estimated_overlap'] for s in comparable)
        covered += bool(overlapping)
        result['windows'].append({'overlap_start_ns':a,'overlap_ms':w['overlap_ms'],
                                  'estimated_esp_probe_overlap_count':overlapping,
                                  'esp_samples':comparable,'windows_samples':w['gateway_probes']})
    result['window_coverage'] = {'shared_windows_ge_120ms':len(windows),
                                 'with_estimated_esp_probe_overlap':covered}
    return result


def collect(bind, robot, out, finish):
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as rx:
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        rx.bind((str(bind),PORT))
        rx.settimeout(.2)
        with out.open('xb',buffering=0) as capture:
            print('ESP gateway listener ready',flush=True)
            while not finish.exists():
                try:
                    data, peer = rx.recvfrom(2048)
                    ns = time.time_ns()
                except socket.timeout:
                    continue
                if peer[0] == str(robot):
                    capture.write(str(ns).encode('ascii')+b'\t'+base64.b64encode(data)+b'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind',required=True,type=IPv4Address)
    parser.add_argument('--robot',required=True,type=IPv4Address)
    parser.add_argument('--out',required=True,type=Path)
    parser.add_argument('--finish',required=True,type=Path)
    args=parser.parse_args()
    collect(args.bind,args.robot,args.out,args.finish)


if __name__=='__main__': main()
