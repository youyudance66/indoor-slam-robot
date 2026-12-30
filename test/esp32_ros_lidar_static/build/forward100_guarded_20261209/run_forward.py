"""Wireless preflight (default) or one supervised, continuous 100 mm forward trial."""
import argparse
from datetime import datetime
from ipaddress import IPv4Address, IPv4Interface
import json
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
NAV = HERE.parent / 'nav_follow_short_20261201'
sys.path[:0] = [str(HERE.parents[1]/'tools'), str(NAV), str(HERE.parents[2]/'esp32_ros_lidar_wheeltrace'/'tools')]
from check_live import CONTROL, LIDAR, PROJECT, WSL, as_wsl, shared_ros, wait_for
from sequence import run_sequence
from forward_stop import has_front_room
from wireless_control import KEY_PATH, exchange

HOST, ROBOT = '10.94.16.10', '10.94.16.96'
IMAGE = 'fe520e3c7a88f623c568eed4206a297c5d4ab9a56aa4a01a2c32c202f4c3445b'


def wsl_agent_address():
    """Use the current Windows–WSL internal subnet, independent of the robot hotspot."""
    rows = subprocess.check_output([
        'powershell.exe', '-NoProfile', '-NonInteractive', '-Command',
        "Get-NetIPAddress -AddressFamily IPv4 -InterfaceAlias 'vEthernet (WSL)' -ErrorAction Stop | "
        "ForEach-Object { '{0}/{1}' -f $_.IPAddress, $_.PrefixLength }",
    ], text=True, timeout=12)
    hosts = {IPv4Interface(row.strip()) for row in rows.splitlines() if row.strip()}
    interfaces = json.loads(subprocess.check_output([*WSL, 'ip', '-j', '-4', 'address', 'show', 'up'], timeout=12))
    subnets = [host.network for host in hosts if not host.ip.is_link_local and not host.ip.is_loopback]
    own_ips = {host.ip for host in hosts}
    candidates = {IPv4Address(addr['local']) for iface in interfaces for addr in iface.get('addr_info', ())
                  if addr['scope'] == 'global'}
    matching = [address for address in candidates - own_ips if any(address in subnet for subnet in subnets)]
    if len(matching) != 1:
        raise RuntimeError('Could not identify one WSL Agent IPv4 on the Windows internal WSL subnet')
    return str(matching[0])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trial', action='store_true', help='run one supervised trial; never retries motion')
    p.add_argument('--left', action='store_true', help='select in-place left turn instead of straight forward')
    p.add_argument('--verified-image', help='SHA-256 of the app-only image just flashed and verified by the operator')
    mounting = p.add_mutually_exclusive_group()
    mounting.add_argument('--on-ground-clear-local-supervisor', action='store_true')
    mounting.add_argument('--wheels-suspended', action='store_true',
                          help='left trial with both wheels off the floor and a local supervisor; identical interlocks')
    args = p.parse_args()
    if args.left or args.wheels_suspended:
        p.error('The 100 mm image runner is only for supervised on-ground forward motion')
    supervised = args.on_ground_clear_local_supervisor
    if args.trial and (args.verified_image != IMAGE or not supervised):
        p.error('Trial requires the verified candidate SHA-256 and a supervised setup')
    if not args.trial and (args.verified_image is not None or supervised):
        p.error('Motion options require --trial; no action taken')
    if args.wheels_suspended and not args.left:
        p.error('Suspended-wheel setup is only supported for the left profile')
    profile = 'forward'
    kind = 'bench' if args.wheels_suspended else 'trial' if args.trial else 'readonly'
    name = datetime.now().strftime('forward100_'+kind+'_%Y%m%d_%H%M%S_%f')
    runtime = PurePosixPath('/tmp') / name
    out = Path(r'\\wsl.localhost\Ubuntu-22.04\tmp') / name
    archive = PROJECT/'build'/name
    subprocess.run([*WSL, 'mkdir', str(runtime)], check=True, timeout=20)
    print('Trace directory:', archive, flush=True)
    result = dict(mode='straight_forward' if args.trial else 'read_only_preflight', profile=profile,
                  setup='wheels_suspended' if args.wheels_suspended else 'ground' if args.trial else 'read_only',
                  passed=False)
    children = []
    services = []
    key = None

    def start(label, command):
        path = out/(label+'.log')
        with path.open('w', encoding='utf-8') as log:
            child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        children.append((label, child))
        return child, path

    def check_services():
        for label, proc in services:
            if proc.poll() is not None:
                raise RuntimeError(f'{label} stopped; see {label}.log')

    def action(operation):
        if operation != 'status' and not args.trial:
            raise RuntimeError('Read-only preflight permits STATUS only')
        ns = time.time_ns()
        with (out/'wireless_actions.jsonl').open('a', encoding='utf-8') as f:
            try:
                reply = exchange(ROBOT, key, operation, timeout=.4)
            except (OSError, ValueError) as exc:
                f.write(json.dumps(dict(action=operation, sent_ns=ns, error=str(exc)))+'\n')
                raise
            reply.update(sent_ns=ns, ack_ns=time.time_ns())
            f.write(json.dumps(reply)+'\n')
        return reply

    def prearm(_):
        data = json.loads((out/'ready.json').read_text(encoding='ascii'))
        now = time.time_ns()
        age = now-data['ns']
        wheel_age = now-data['baseline']['stamp_ns']
        # Leave time for a single ARM round trip; ROS still checks 650 ms at go.
        good = (abs(age) <= 1_500_000_000 and data['steady_s'] >= 5
                and data['profile'] == profile and data['laser']['clear'] and has_front_room(data['laser'])
                and data['command_publishers'] == int(args.trial)
                and (not args.trial or 0 <= wheel_age <= 420_000_000))
        return {**data, 'wheel_age_ms_at_prearm': wheel_age/1e6, 'passed': good}

    try:
        key = KEY_PATH.read_bytes()
        status = action('status')
        if not status['accepted'] or status['state'] != 'DISARMED':
            raise RuntimeError('Robot must be DISARMED')
        agent_ip = wsl_agent_address()
        result['wsl_agent_ip'] = agent_ip
        agent, log = start('agent', [*WSL, 'timeout', '--kill-after=2s', '75s',
                                    'bash', as_wsl(CONTROL/'run_agent.sh'), '18888'])
        wait_for(agent, log, 'running...', 8)
        relay, log = start('relay', [sys.executable, '-B', str(NAV/'transport_relay.py'),
                                    '--agent', agent_ip, '--source', ROBOT, '--bind', HOST, '--seconds', '68',
                                    '--wire-out', str(out/'xrce_wire.jsonl'), '--stop-file', str(out/'relay.finish')])
        wait_for(relay, log, 'Relay ready', 5)
        wait_for(agent, out/'agent.log', 'create_datareader', 15)
        scan, log = start('scan', [sys.executable, '-B', str(LIDAR/'scan_windows.py'),
                                  '--bind', HOST, '--source', ROBOT, '--port', '8889', '--shared-ros', '--seconds', '60',
                                  '--wire-out', str(out/'lidar_wire.tsv')])
        wait_for(scan, log, 'Live lidar packets', 8)
        passive, log = start('passive', shared_ros('timeout', '--kill-after=2s', '50s', 'python3', '-B',
                             as_wsl(NAV/'passive_observer.py'), str(runtime), 'persistent', '47',
                             *(['--allow-trial-publisher'] if args.trial else [])))
        wait_for(passive, log, 'Observer ready', 8)
        services = children.copy()
        observer_mode = ('left' if args.trial else 'left-read-only') if args.left else ('trial' if args.trial else 'read-only')
        observer, _ = start('ros', shared_ros('timeout', '--kill-after=2s', '46s', 'python3', '-B',
                            as_wsl(HERE/'forward_ros.py'), str(runtime), observer_mode))
        result.update(run_sequence(out, observer, action, args.trial, check_services, phases=('forward',),
                                   prearm_check=prearm, retry_stop=True, require_observer_ack=args.trial))
        if args.trial and result['passed'] and not result['legs']['forward']['confirmed']['passed']:
            result.update(passed=False, failure=f'Confirmed stopped; closed-loop {profile} criteria not met')
    except (Exception, KeyboardInterrupt) as exc:
        result.update(passed=False, failure=f'{type(exc).__name__}: {exc}')
    finally:
        if key is not None and 'final_status' not in result:
            try:
                result['final_status'] = action('status')
            except (OSError, ValueError) as exc:
                result['final_status_error'] = f'{type(exc).__name__}: {exc}'
        for marker in ('abort', 'readers.finish', 'relay.finish'):
            (out/marker).touch()
        for label, child in reversed(children):
            if child.poll() is None and label in ('relay', 'passive', 'ros'):
                try:
                    child.wait(timeout=2.5)
                except subprocess.TimeoutExpired:
                    pass
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=2.)
        (out/'summary.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
        shutil.copytree(out, archive)
        print(json.dumps(result, indent=2), flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
