"""Read both live static robot streams, then stop the Agent and relay."""
import argparse
from datetime import datetime
import gzip
import ipaddress
import json
from pathlib import Path
import subprocess
import sys
import time

WSL = ['wsl.exe', '-d', 'Ubuntu-22.04', '--exec']
PROJECT=Path(__file__).resolve().parents[1]
CONTROL=PROJECT.parent/'esp32_ros_control'/'tools'
LIDAR=PROJECT.parent/'esp32_lidar_probe'/'tools'
RELAY_SECONDS = 42
AGENT_SECONDS = 52


def shared_ros(*command):
    setup = ('source /opt/ros/humble/setup.bash; '
             'export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0; '
             'export FASTRTPS_DEFAULT_PROFILES_FILE="${ROBOT_MICROROS_ROOT:-$HOME/robot_microros}/fastdds-loopback.xml"; '
             'exec "$@"')
    return [*WSL, 'bash', '-c', setup, 'bash', *command]


def as_wsl(path):
    return subprocess.check_output([*WSL, 'wslpath', '-a', '-u', str(path.resolve())]).decode('utf-8').strip()


def wait_for(proc, path, marker, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if marker in path.read_text(encoding='utf-8', errors='replace'):
            return
        if proc.poll() is not None:
            raise RuntimeError(f'{path.name}: process ended before {marker}')
        time.sleep(.1)
    raise RuntimeError(f'{path.name}: no {marker} after {seconds} seconds')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--agent', required=True, type=ipaddress.IPv4Address)
    p.add_argument('--bind', default='10.90.77.10', type=ipaddress.IPv4Address)
    p.add_argument('--source', default='10.90.77.96', type=ipaddress.IPv4Address)
    p.add_argument('--tf-mount', type=Path, help='also publish the host TF chain using this ROS parameter file')
    p.add_argument('--slam-params', type=Path, help='also generate and save a live static map; requires --tf-mount')
    args = p.parse_args()
    if args.slam_params is not None and (args.tf_mount is None or not args.slam_params.is_file()):
        p.error('--slam-params must name a config file and requires --tf-mount')
    if args.tf_mount is not None and not args.tf_mount.is_file():
        p.error(f'TF mount file does not exist: {args.tf_mount}')
    out = PROJECT/'build'/datetime.now().strftime('hardware_relay_%Y%m%d_%H%M%S')
    out.mkdir(parents=True)
    print('Static hardware logs:', out, flush=True)
    children=[]
    def start(name, command):
        path=out/(name+'.log')
        with path.open('w', encoding='utf-8') as log:
            proc=subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        children.append(proc)
        return proc, path

    result={'passed': False, 'mode': 'live_static', 'failure': None}
    try:
        agent_started = time.monotonic()
        agent, agent_log = start('agent', [*WSL, 'timeout', '--kill-after=3s', f'{AGENT_SECONDS}s',
            'bash', as_wsl(CONTROL/'run_agent.sh'), '18888'])
        wait_for(agent,agent_log,'running...',7)
        relay, relay_log = start('relay', [sys.executable, '-B', str(PROJECT/'tools'/'xrce_relay.py'),
            '--agent', str(args.agent), '--bind', str(args.bind), '--source', str(args.source), '--seconds', str(RELAY_SECONDS)])
        wait_for(relay,relay_log,'Relay ready',4)
        relay_deadline = time.monotonic() + RELAY_SECONDS
        wait_for(agent,agent_log,'create_client',9)
        print('ESP32 DDS session reached WSL; beginning paired capture.', flush=True)
        time.sleep(3)
        if args.tf_mount is not None:
            tf, tf_log = start('tf', [*WSL, 'timeout', '--preserve-status', '--signal=INT', '32s',
                'bash', as_wsl(LIDAR/'run_scan.sh'), '--shared-ros', as_wsl(PROJECT/'tools'/'robot_tf.py'),
                '--ros-args', '--params-file', as_wsl(args.tf_mount)])
            wait_for(tf, tf_log, 'Robot TF ready', 6)
            wait_for(tf, tf_log, 'Published stamped odom TF', 6)
            result['tf_published_odom'] = True
            result['tf_mount'] = str(args.tf_mount.resolve())
        if args.slam_params is not None:
            slam, slam_log = start('slam_toolbox', shared_ros('timeout', '--kill-after=3s', '33s',
                '/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node', '--ros-args',
                '--params-file', as_wsl(args.slam_params)))
            wait_for(slam, slam_log, 'Using solver plugin', 7)
            pose_path = out/'robot_pose.json'
            pose, _ = start('map_pose', shared_ros('timeout', '--kill-after=2s', '21s',
                'python3', '-B', as_wsl(PROJECT/'tools'/'capture_map_pose.py'), '--out', as_wsl(pose_path)))
            saver, _ = start('map_saver', shared_ros('timeout', '--kill-after=3s', '23s',
                '/opt/ros/humble/lib/nav2_map_server/map_saver_cli', '-f', as_wsl(out/'static_local_map'),
                '--free', '0.19',  # Preserve PGM gray (205) as unknown when Nav2 reloads.
                '--ros-args', '-p', 'save_map_timeout:=18.0'))
        tele, _ = start('telemetry', [*WSL, 'timeout', '26s', 'bash', as_wsl(CONTROL/'run_telemetry_observer.sh'),
                                     '--seconds', '18', '--out', as_wsl(out/'telemetry.json')])
        scan, _ = start('windows_scan', [sys.executable,'-B',str(LIDAR/'scan_windows.py'),
                 '--bind',str(args.bind),'--source',str(args.source),'--port','8889','--shared-ros','--out',str(out/'scan')])
        result['telemetry_exit'] = tele.wait(timeout=27)
        result['scan_exit'] = scan.wait(timeout=8)
        tele_data=json.loads((out/'telemetry.json').read_text())
        scan_data=json.loads((out/'scan'/'summary.json').read_text())
        result.update(telemetry_counts=tele_data['counts'],errors=sorted(set(tele_data['errors'])),
                      scans=scan_data['scans_received'],scan_hz=scan_data['scan_hz'],radar_packets=scan_data['wire']['valid_packets'])
        if tele_data['passed'] and scan_data['passed']:
            with gzip.open(out/'scan'/'scans.json.gz','rt') as f:
                received=json.load(f)['received_ns']
            odom=[sample['received_ns'] for sample in tele_data['samples']['odom']]
            lower=max(odom[0],received[0]); upper=min(odom[-1],received[-1]);
            result['overlap_s']=round(max(0,upper-lower)/1e9,3)
            result['scans_during_overlap']=sum(lower<=s<=upper for s in received)
            result['odom_during_overlap']=sum(lower<=s<=upper for s in odom)
            result['passed']=not result['telemetry_exit'] and not result['scan_exit'] and result['overlap_s']>=8
        else:
            result['failure']='Individual stream checks did not both pass'
        if args.slam_params is not None:
            result['map_saver_exit'] = saver.wait(timeout=10)
            map_files = [out/f'static_local_map.{ext}' for ext in ('yaml', 'pgm')]
            map_created = (result['map_saver_exit'] == 0 and
                           all(p.is_file() and p.stat().st_size > 0 for p in map_files) and
                           'Registering sensor' in slam_log.read_text(encoding='utf-8', errors='replace'))
            result['map_files'] = [p.name for p in map_files] if map_created else []
            result['pose_exit'] = pose.wait(timeout=5)
            if result['pose_exit'] == 0 and pose_path.is_file():
                result['robot_pose'] = pose_path.name
            else:
                result['passed'] = False
                result['failure'] = result['failure'] or 'SLAM robot pose unavailable; see map_pose.log'
            if not map_created:
                result['passed'] = False
                result['failure'] = result['failure'] or 'SLAM did not register the lidar and save a map'
        # The relay writes its counters at the end of its own timed run.
        result['relay_exit'] = relay.wait(timeout=max(0, relay_deadline - time.monotonic()) + 4)
        relay_lines = relay_log.read_text().splitlines()
        result['relay'] = json.loads(relay_lines[-1]) if len(relay_lines) >= 2 else None
        if result['relay_exit'] != 0 or result['relay'] is None:
            result['passed'] = False
            result['failure'] = result['failure'] or 'UDP relay did not report a clean bidirectional run'
        elif not result['passed'] and result['failure'] is None:
            result['failure'] = 'Collectors exited unsuccessfully or overlapped for less than 8 seconds'
    except (RuntimeError, OSError, subprocess.TimeoutExpired, ValueError) as exc:
        result['passed']=False; result['failure']=str(exc)
    finally:
        cleanup_errors = []
        for child in reversed(children):
            try:
                if child is children[0]:
                    # Allow the bounded Linux job to close the socket even if its TERM handler stalls.
                    result['agent_exit'] = child.wait(timeout=max(4, AGENT_SECONDS + 12 - (time.monotonic() - agent_started)))
                elif child.poll() is None:
                    child.terminate()
                    child.wait(timeout=4)
            except (OSError, subprocess.TimeoutExpired) as exc:
                cleanup_errors.append(str(exc))
                if child.poll() is None:
                    try:
                        child.kill()
                        child.wait(timeout=4)
                    except (OSError, subprocess.TimeoutExpired) as kill_exc:
                        cleanup_errors.append(str(kill_exc))
        if cleanup_errors:
            result['passed'] = False
            result['cleanup_errors'] = cleanup_errors
            result['failure'] = result['failure'] or 'A collector did not exit cleanly'
        (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2),flush=True)
    return not result['passed']

if __name__ == '__main__':
    raise SystemExit(main())
