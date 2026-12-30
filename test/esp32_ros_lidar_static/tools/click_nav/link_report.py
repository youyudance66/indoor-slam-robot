"""Correlate optional link recordings from a saved navigation run. Never opens sockets."""
import argparse
from bisect import bisect_left, bisect_right
import csv
from collections import Counter
from contextlib import closing
import json
from pathlib import Path
import re
import sqlite3
import sys

PROBE = Path(__file__).resolve().parents[3] / 'esp32_lidar_probe' / 'tools'
sys.path.insert(0, str(PROBE))
from capture_lidar import decode_wire_datagram
from scan_timing import decode_pipe_record
from gateway_pair import summarize as summarize_gateway_pair
from drive_stop_report import read_stops


def ms(ns):
    return round(ns/1e6, 2)


def intervals(stamps):
    return sorted(((b-a, a) for a,b in zip(stamps,stamps[1:]) if b>a), reverse=True)


def context_at(stamps, ns):
    i=bisect_right(stamps,ns)
    before=stamps[i-1] if i>0 else None
    after=stamps[i] if i<len(stamps) else None
    return {'last_age_ms':ms(ns-before) if before is not None else None,
            'next_after_ms':ms(after-ns) if after is not None else None,
            'gap_ms':ms(after-before) if before is not None and after is not None else None}


def load_bag(path):
    result={}
    for part in sorted(path.glob('*.db3')):
        with closing(sqlite3.connect(part.resolve().as_uri()+'?mode=ro',uri=True)) as db:
            for topic,t in db.execute("SELECT topics.name,timestamp FROM messages JOIN topics ON topics.id=messages.topic_id WHERE topics.name IN ('/scan','/odom','/imu/data_raw','/diagnostics','/robot_probe/heartbeat')"):
                result.setdefault('ros'+topic,[]).append(t)
    return {k:sorted(v) for k,v in result.items()}


def load_hotspot_probes(path):
    rows = []
    if path.is_file():
        with path.open(encoding='ascii', newline='') as f:
            for row in csv.DictReader(f, delimiter='\t'):
                try:
                    sent, returned, status = (int(row[k]) for k in ('sent_ns','returned_ns','status'))
                    rtt = int(row['rtt_ms']) if status == 0 else None
                    if 0 < sent <= returned and row['gateway']:
                        rows.append((sent, returned, status, rtt, row['gateway']))
                except (KeyError, TypeError, ValueError):
                    continue
    return sorted(rows)


def shared_ingress_windows(lidar, xrce, probes, *, ready_ns, stop_windows, min_stream_gap_ms=150):
    def gaps(stream):
        return [(a,b) for a,b in zip(stream,stream[1:]) if b-a >= min_stream_gap_ms*1_000_000]

    lg, xg = gaps(lidar), gaps(xrce)
    windows = []
    i = j = 0
    while i < len(lg) and j < len(xg):
        l0,l1 = lg[i]
        x0,x1 = xg[j]
        start,end = max(l0,x0), min(l1,x1)
        if end-start >= 120_000_000 and (ready_ns is None or start >= ready_ns):
            seen = [(a,b,status,rtt) for a,b,status,rtt,_ in probes if a < end and b >= start]
            windows.append({
                'overlap_start_ns':start, 'overlap_end_ns':end, 'overlap_ms':ms(end-start),
                'windows_lidar_gap_ms':ms(l1-l0), 'windows_robot_to_agent_gap_ms':ms(x1-x0),
                'associated_stop_goals':[s.get('goal') for s in stop_windows
                                          if type(s.get('observed_ns')) is int and start<=s['observed_ns']<=end],
                'gateway_responded_during_overlap':any(status==0 and start<=a<=b<=end
                                                         for a,b,status,_ in seen) if seen else None,
                'gateway_probes':[{'start_offset_ms':ms(a-start), 'completion_offset_ms':ms(b-start),
                                   'status':status, 'rtt_ms':rtt} for a,b,status,rtt in seen],
            })
        if l1 <= x1: i += 1
        if x1 <= l1: j += 1
    return sorted(windows,key=lambda w:w['overlap_ms'],reverse=True)


def probe_summary(probes):
    values = sorted(rtt for _,_,status,rtt,_ in probes if status==0)
    return {'probes':len(probes), 'replies':len(values),
            'rtt_ms':{'p50':values[(len(values)-1)//2], 'p95':values[(len(values)-1)*95//100],
                      'max':values[-1]} if values else None}


def wired_reference(wired, hotspot, windows):
    overlap = [(w['overlap_start_ns'],w['overlap_end_ns']) for w in windows]
    def during(rows):
        return [row for row in rows if any(row[0]<b and row[1]>=a for a,b in overlap)]
    return {'shared_windows':len(overlap),
            'windows_with_entire_ethernet_echo':sum(any(st==0 and a<=t<=r<=b for t,r,st,_,_ in wired)
                                                    for a,b in overlap),
            'ethernet':probe_summary(wired), 'ethernet_during_windows':probe_summary(during(wired)),
            'hotspot_during_windows':probe_summary(during(hotspot))}


def load_agent_events(path):
    if not path.is_file():
        return []
    lines = re.sub(r'\x1b\[[0-9;]*m', '', path.read_text(errors='replace'))
    matches = re.findall(r'\[(\d+)\.(\d+)\][^\n]*?\|\s*session (re-established|established|closed)'
                         r'\s*\|\s*client_key: (0x[0-9a-fA-F]+), address: [^\s]+:(\d+)', lines)
    return sorted(({'at_ns': int(sec)*10**9 + int(frac[:9].ljust(9, '0')),
                    'transition': change, 'client_key': key, 'agent_seen_port': int(port)}
                   for sec, frac, change, key, port in matches), key=lambda e: e['at_ns'])


def match_agent_clients(agent_events, create_ports):
    for e in agent_events:
        ports = sorted(create_ports.get(e['client_key'].lower(), ()))
        e['relay_agent_port'] = ports[0] if len(ports) == 1 else None


def session_recovery(streams, agent_events, ready_events, probe_rows, probe_metadata, timing_complete):
    if not ready_events:
        return []
    scan = streams.get('ros/scan', [])
    odom = streams.get('ros/odom', [])
    established = [e for e in agent_events if e['transition'] == 'established']
    established_times = [e['at_ns'] for e in established]
    reports = []
    for start, end in zip(odom, odom[1:]):
        if start < ready_events[0] or end-start < 1_000_000_000:
            continue
        transitions = [e for e in agent_events if start <= e['at_ns'] <= end]
        prior_index = bisect_right(established_times, start)
        previous = established[prior_index - 1] if prior_index else None
        replacement = next((e for e in transitions if e['transition'] == 'established' and previous
                            and e['client_key'] != previous['client_key']), None)
        close_observed = any(e['transition'] == 'closed' for e in transitions)
        if not close_observed and replacement is None:
            continue
        ready_index = bisect_left(ready_events, end)
        item = {'last_odom_ns': start, 'next_odom_ns': end, 'gap_ms': ms(end-start),
                'scan_messages_during_gap': bisect_left(scan, end)-bisect_right(scan, start),
                'next_ready_ns': ready_events[ready_index] if ready_index < len(ready_events) else None,
                'agent_transitions': transitions, 'agent_close_observed': close_observed,
                'previous_client_key': previous['client_key'] if previous is not None else None}
        if probe_metadata:
            if replacement is not None:
                port = previous.get('relay_agent_port')
                item['previous_client_probes'] = {
                    'relay_agent_port': port, 'no_known_timing_row_gaps': timing_complete,
                    'packets': [dict(row, ms_from_last_odom=ms(row['at_ns']-start)) for row in probe_rows
                                if port is not None and row['relay_agent_port'] == port
                                and start-600_000_000 <= row['at_ns'] <= replacement['at_ns']],
                }
            windows = []
            for transition in transitions:
                if transition['transition'] != 'closed':
                    continue
                t, port = transition['at_ns'], transition.get('relay_agent_port')
                nearby = [row for row in probe_rows if t-600_000_000 <= row['at_ns'] <= t]
                matching = [row for row in nearby if port is not None and row['relay_agent_port'] == port]
                windows.append({'closed_ns': t, 'agent_seen_port': transition['agent_seen_port'],
                                'relay_agent_port': port, 'no_known_timing_row_gaps': timing_complete,
                                'nearby_probe_packets': len(nearby),
                                'matching_probe_packets': [dict(row, ms_before_close=ms(t-row['at_ns']))
                                                           for row in matching]})
            item['probes_before_close'] = windows
        reports.append(item)
    return reports


def report(folder):
    streams=load_bag(folder/'drift_bag')
    result={'session':folder.name,'streams':{},'stop_windows':[], 'agent_sessions_ns':[]}
    wire=folder/'lidar_wire.txt'
    rows=[]
    if wire.is_file():
        bad=redundant=largest_datagram=0
        primary_sequences, backup_sequences = set(), set()
        seen_boots = set()
        with wire.open('rb') as data:
            for line in data:
                try:
                    packet,t=decode_pipe_record(line)
                    (_,primary), backup=decode_wire_datagram(packet)
                    rows.append((t,primary))
                    primary_sequences.add((primary.boot,primary.sequence))
                    largest_datagram=max(largest_datagram,len(packet))
                    if backup is not None:
                        redundant+=1
                        if primary.boot in seen_boots:
                            previous=backup[1]
                            backup_sequences.add((previous.boot,previous.sequence))
                    seen_boots.add(primary.boot)
                except ValueError:
                    bad+=1
        streams['windows_lidar'] = sorted(t for t,_ in rows)
        jumps=sorted(((b-a,a,old,new) for (a,old),(b,new) in zip(rows,rows[1:]) if b>a),key=lambda x:x[0],reverse=True)
        result['lidar_wire']={'unreadable_lines':bad,'boots':sorted(seen_boots),
            'redundant_datagrams':redundant,'largest_datagram_bytes':largest_datagram,
            'sequences_available_only_as_backup':len(backup_sequences-primary_sequences),
            'largest_pair_gaps':[{'start_ns':a,'arrival_ms':ms(dt),'sequence_before':x.sequence,'sequence_after':y.sequence,
                'source_delta_ms':(y.uptime_ms-x.uptime_ms)&0xffffffff if x.boot==y.boot else None,
                'esp_counters_before':x.counters,'esp_counters_after':y.counters} for dt,a,x,y in jumps[:6]]}
    scan_log=folder/'scan.log'
    if scan_log.is_file():
        for match in re.findall(r'^Lidar UDP relay: (.+)$',scan_log.read_text(errors='replace'), re.M):
            try: result['lidar_relay']=json.loads(match)
            except ValueError: pass
    timing=folder/'xrce_timing.tsv'
    probe_rows, probe_metadata, timing_complete, create_ports = [], False, False, {}
    if timing.is_file():
        last=0; missing=failed=bad=0; delays=[]; robot_ports=set()
        with timing.open(encoding='ascii',newline='') as log:
            reader=csv.DictReader(log,delimiter='\t')
            fields = set(reader.fieldnames or ())
            probe_metadata = {'probe', 'xrce_session', 'relay_agent_port'} <= fields
            for row in reader:
                try:
                    direction=row['direction']; index,t,delay,port,ok=(int(row[k]) for k in ('index','rx_ns','forward_us','robot_port','forwarded'))
                    if direction not in ('robot_to_agent','agent_to_robot') or index<=last or ok not in (0,1):
                        raise ValueError('invalid relay metadata')
                except (TypeError, ValueError, KeyError):
                    bad+=1; continue
                missing+=index-last-1; last=index; failed+=not ok; robot_ports.add(port)
                streams.setdefault('windows_xrce_'+direction,[]).append(t)
                if ok: delays.append(delay)
                if 'client_key' in fields and row.get('probe') == 'create_client' and ok:
                    try:
                        key = row['client_key'].lower()
                        if re.fullmatch(r'0x[0-9a-f]{8}', key):
                            create_ports.setdefault(key, set()).add(int(row['relay_agent_port']))
                    except (AttributeError, TypeError, ValueError):
                        bad += 1
                if probe_metadata and row.get('probe') in ('request', 'reply_session_known', 'reply_session_unknown', 'reply_other_status'):
                    try:
                        probe_rows.append({'at_ns': t, 'kind': row['probe'], 'robot_port': port,
                                           'xrce_session': int(row['xrce_session']),
                                           'relay_agent_port': int(row['relay_agent_port']) if row['relay_agent_port'] else None,
                                           'forwarded': bool(ok)})
                    except (TypeError, ValueError):
                        bad+=1
        timing_complete = last > 0 and not (missing or bad)
        delays.sort()
        result['xrce_relay']={'missing_indices':missing,'unreadable_rows':bad,'failed_forwards':failed,'robot_ports':sorted(robot_ports),
                              'forward_us_p95':delays[int(.95*(len(delays)-1))] if delays else None,
                              'forward_us_max':delays[-1] if delays else None,
                              'agent_probe_metadata':probe_metadata}
        if probe_metadata:
            result['xrce_relay']['agent_probe_counts'] = dict(Counter(row['kind'] for row in probe_rows))
    agent_events = load_agent_events(folder/'agent.log')
    match_agent_clients(agent_events, create_ports)
    result['agent_sessions_ns'] = [e['at_ns'] for e in agent_events if e['transition'] == 'established']
    result['agent_session_events'] = agent_events
    for k,values in streams.items():
        values.sort(); gaps=intervals(values)
        result['streams'][k]={'samples':len(values),'gaps_ge_200ms':sum(dt>=200_000_000 for dt,_ in gaps),
            'largest_gaps':[{'start_ns':a,'gap_ms':ms(dt)} for dt,a in gaps[:5]]}
    source=folder/'events.jsonl'
    ready_events = []
    navigation = {}
    if source.is_file():
        for line in source.read_text(encoding='utf-8').splitlines():
            try: e=json.loads(line)
            except ValueError: continue
            if type(e.get('goal')) is int and type(e.get('at_ns')) is int:
                if e.get('event') == 'submitted':
                    navigation[e['goal']] = [e['at_ns'], None]
                elif e.get('event') == 'finished' and e['goal'] in navigation:
                    navigation[e['goal']][1] = e['at_ns']
            if e.get('event')=='ready' and type(e.get('at_ns')) is int:
                ready_events.append(e['at_ns'])
            if e.get('event')!='motion_interrupted': continue
            io=e.get('io',{}); at=io.get('observed_ns')
            result['stop_windows'].append({'goal':e.get('goal'),'observed_ns':at,'event_ns':e.get('at_ns'),
                'blocked_by':io.get('blocked_by'), 'series':{k:context_at(v,at) for k,v in streams.items()} if type(at) is int else None})
    vehicle_stops = read_stops(folder)
    for stop in vehicle_stops:
        at = stop['estimated_stop_ns']
        stop['navigation_goal'] = next((goal for goal, (start, finish) in navigation.items()
                                       if finish is not None and start <= at <= finish), None)
    result['vehicle_control_stops'] = vehicle_stops
    ready_events.sort()
    first_ready = ready_events[0] if ready_events else None
    result['odom_session_recovery'] = session_recovery(streams, agent_events, ready_events, probe_rows,
                                                      probe_metadata, timing_complete)
    probes = load_hotspot_probes(folder/'hotspot_probe.tsv')
    result['hotspot_gateway'] = {'replies':sum(status==0 for _,_,status,_,_ in probes),
                                 'probes':len(probes), 'addresses':sorted({gw for *_,gw in probes})}
    shared = shared_ingress_windows(streams.get('windows_lidar', []),
                                    streams.get('windows_xrce_robot_to_agent', []), probes,
                                    ready_ns=first_ready, stop_windows=result['stop_windows'])
    result['shared_ingress'] = {'ready_ns':first_ready, 'count':len(shared), 'largest_windows':shared[:10]}
    gateway_wire=folder/'esp_gateway_wire.txt'
    wired_probe=folder/'wired_probe.tsv'
    if gateway_wire.is_file() or wired_probe.is_file():
        # This is an offline diagnostic window, separate from the regular link report and motion gates.
        paired_windows = shared_ingress_windows(streams.get('windows_lidar', []),
                            streams.get('windows_xrce_robot_to_agent', []), probes,
                            ready_ns=first_ready, stop_windows=result['stop_windows'], min_stream_gap_ms=120)
        if gateway_wire.is_file():
            result['esp_gateway_pair'] = summarize_gateway_pair(gateway_wire,rows,probes,paired_windows)
        if wired_probe.is_file():
            result['wired_reference'] = wired_reference(load_hotspot_probes(wired_probe),probes,paired_windows)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    args=parser.parse_args()
    if not args.session.is_dir(): parser.error('session directory not found')
    result=report(args.session)
    target=args.session/'link_summary.json'
    target.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print(f'Link summary: {target}')


if __name__=='__main__':
    main()
