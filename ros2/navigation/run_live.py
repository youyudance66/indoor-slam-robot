"""Bring up the phone-hotspot link and a navigation view once; ARM only after a valid goal.

Windows owns the authenticated UDP exchange. ROS requests it over a per-run
local directory. No wireless ARM is retried automatically.
"""
import argparse
from control_mailbox import atomic, latest_request
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import sys
import tempfile
import time
import webbrowser

from retry_mailbox import read_json

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
sys.path[:0] = [str(PROJECT/'bringup'), str(PROJECT/'bridge')]
from check_live import CONTROL, LIDAR, WSL, as_wsl, shared_ros, wait_for
from host_network import HOST, ROBOT, wsl_agent_address
from wireless_control import KEY_PATH, exchange


# 启动实车前经独立认证控制口确认停车状态，启动流程本身不向车发送运动速度。
def require_disarmed(robot, key):
    # Retry the read-only exchange, never ARM or a non-DISARMED reply.
    for _ in range(3):
        try:
            status = exchange(robot,key,'status',timeout=.35)
        except TimeoutError:
            continue
        if status.get('accepted') and status.get('state') == 'DISARMED':
            return
        raise SystemExit(f'Car {robot}: startup requires authenticated DISARMED; received {status.get("state")}.')
    raise SystemExit(f'Car {robot}: no STATUS reply. Check robot power and the phone hotspot; Navigation was not started.')


def confirm_link_stop(robot, key, until, superseded):
    """Query authenticated STATUS only; yield promptly to a newer ticket."""
    result = {'accepted':False, 'state':'STATUS_UNCONFIRMED'}
    while not superseded():
        remaining = (until-time.time_ns())/1e9
        if remaining <= .03:
            break
        try:
            reply = exchange(robot,key,'status',timeout=min(.10, remaining))
            if reply.get('accepted') is True and reply.get('state') != 'STOPPING':
                return reply
        except (OSError, ValueError):
            pass
        time.sleep(.02)
    return result


def request_arm(robot, key):
    try:
        return exchange(robot,key,'arm',timeout=.15)
    except TimeoutError:
        state = 'ARM_NO_REPLY'
    except ValueError:
        state = 'ARM_INVALID_REPLY'
    except OSError:
        state = 'ARM_IO_ERROR'
    return {'accepted':False, 'state':state}


def stop_robot(robot, key):
    try:
        stop = exchange(robot,key,'stop',timeout=.20)
        if stop.get('state') == 'DISARMED' and stop.get('accepted'):
            return stop
    except (OSError, ValueError):
        pass
    end = time.monotonic()+.75
    while time.monotonic()<end:
        try:
            status = exchange(robot,key,'status',timeout=.15)
            if status.get('state') == 'DISARMED' and status.get('accepted'):
                return status
        except (OSError, ValueError):
            pass
        time.sleep(.04)
    return {'accepted':False, 'state':'STOP_UNCONFIRMED'}


def restart_owned_agent(session, agent, ticket, until):
    try:
        trigger = session/'agent-restart.tmp'
        trigger.write_bytes((ticket+'\n').encode('ascii'))
        trigger.replace(session/'agent-restart')
        while time.time_ns() < until and agent.poll() is None:
            try:
                if (session/'agent-restarted').read_text(encoding='ascii').strip() == ticket:
                    return True
            except FileNotFoundError:
                pass
            time.sleep(.08)
    except OSError:
        pass
    return False


def ros_session():
    # Keep the ROS executor, Nav2 logs and web snapshots on the Linux filesystem.
    bus = subprocess.check_output([*WSL, 'mktemp', '-d', '/tmp/ros-click-live.XXXXXXXX'],
                                  text=True, timeout=30).strip()
    path = PurePosixPath(bus)
    if path.parent != PurePosixPath('/tmp') or not path.name.startswith('ros-click-live.'):
        raise RuntimeError('Unexpected WSL session path')
    windows = Path(r'\\wsl.localhost' + '\\' + WSL[2]) / 'tmp' / path.name
    if not windows.is_dir():
        raise RuntimeError(f'Cannot open navigation files from Windows: {windows}')
    return bus, windows


def archive_ros_session(session, out):
    try:
        shutil.copytree(session, out, dirs_exist_ok=True, ignore=shutil.ignore_patterns('*.tmp'))
    except OSError as exc:
        print(f'Navigation log export incomplete ({exc}); WSL logs: {session}', flush=True)


# Windows 入口负责协调本机网页、雷达与 UDP 中继，以及 WSL 内的 Agent 和 ROS 导航进程。
def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('map', type=Path, nargs='?', help='optional saved map; default is online SLAM')
    p.add_argument('--observe-seconds', type=int, default=0, help='run briefly without RViz, ARM or motion')
    p.add_argument('--web', action='store_true', help='use the local HTML interface instead of RViz')
    keyboard = p.add_mutually_exclusive_group()
    keyboard.add_argument('--manual', action='store_true', default=None, help='enable keyboard control (default with --web)')
    keyboard.add_argument('--auto-only', dest='manual', action='store_false', help='disable keyboard control for this web session')
    p.add_argument('--imu-trial', action='store_true', help='use the opt-in slow-turn odometry overlay')
    p.add_argument('--auto-avoid', action='store_true', help='opt-in dynamic obstacle replan and bounded recovery')
    p.add_argument('--turn-trial', action='store_true', help='short manual in-place turns at 0.72 rad/s; requires web keyboard control')
    p.add_argument('--record-wired-control', action='store_true', help='measure an existing Ethernet gateway as a stationary timing reference')
    p.add_argument('--record-esp-gateway', action='store_true', help='capture the diagnostic app in observe-only link mode')
    p.add_argument('--record-link', action='store_true', help='record Windows lidar/relay and ROS feedback timing')
    p.add_argument('--record-lidar-wire', action='store_true', help='save raw lidar UDP and Windows receive times')
    p.add_argument('--record-localization', action='store_true',
                   help='record scan, odom, IMU and transforms for offline SLAM replay')
    p.add_argument('--host',default=HOST)
    p.add_argument('--robot',default=ROBOT)
    p.add_argument('--confirm-demo-image',action='store_true',help='ESP32 demo image flashed; car is on the supervised floor')
    a = p.parse_args()
    if a.manual is not None and not a.web:
        p.error('--manual and --auto-only require --web')
    if a.record_esp_gateway and not (a.record_link and a.observe_seconds > 0):
        p.error('--record-esp-gateway requires observe-only --record-link')
    if a.record_wired_control and not (a.record_link and a.observe_seconds > 0):
        p.error('--record-wired-control requires observe-only --record-link')
    if a.imu_trial and (a.map or not (a.web or a.observe_seconds)):
        p.error('--imu-trial requires online mapping in web or observe-only mode')
    manual = a.web and a.manual is not False
    if a.turn_trial and not manual:
        p.error('--turn-trial requires web keyboard control (use --web)')
    if a.auto_avoid and (not a.web or a.turn_trial or a.observe_seconds):
        p.error('--auto-avoid requires a web drive session without --turn-trial')
    if a.web and a.observe_seconds:
        p.error('--web and --observe-seconds are separate modes')
    if a.web and a.map:
        p.error('--web uses online mapping; omit the saved map')
    if (a.record_localization or a.record_link) and a.map:
        p.error('Link and localization recording require online mapping; omit the saved map')
    if a.observe_seconds < 0:
        p.error('--observe-seconds cannot be negative')
    if not a.confirm_demo_image and not a.observe_seconds:
        p.error('Use --confirm-demo-image after flashing the demo ESP32 app')
    if a.map is not None and not a.map.is_file():
        p.error('Map does not exist')
    key = KEY_PATH.read_bytes()
    require_disarmed(a.robot,key)
    out = Path(tempfile.mkdtemp(prefix='ros_click_live_'))
    ticket_dir = as_wsl(out)
    bus, session = ros_session()
    print(f'Demo logs: {out}',flush=True)
    children = []
    might_be_armed = False
    last_seq = 0

    def launch(name, command, screen=False, *, windowless=False):
        path = out/(name+'.log')
        with path.open('wb') as log:
            child = subprocess.Popen(command, stdout=None if screen else log,
                                     stderr=None if screen else subprocess.STDOUT,
                                     creationflags=subprocess.CREATE_NO_WINDOW if windowless else 0)
        children.append((name,child))
        return child, path

    try:
        if a.record_esp_gateway:
            esp_gateway, gateway_log = launch('esp_gateway', [sys.executable, '-B', str(HERE/'gateway_pair.py'),
                '--bind', a.host, '--robot', a.robot, '--out', str(out/'esp_gateway_wire.txt'),
                '--finish', str(out/'finish')])
            wait_for(esp_gateway, gateway_log, 'ESP gateway listener ready', 4)
        ip = wsl_agent_address()
        agent_profile = as_wsl(HERE/'agent_loopback_recovery.xml')
        agent, log = launch('agent', [*WSL,'env','ROBOT_AGENT_FASTDDS_PROFILE='+agent_profile,
                                     'bash',as_wsl(HERE/'agent_session.sh'),bus,
                                     as_wsl(CONTROL/'run_agent.sh'),'18888',ticket_dir])
        wait_for(agent,log,'running...',8)
        timing = ['--timing-log', str(out/'xrce_timing.tsv')] if a.record_link else []
        relay, log = launch('relay',[sys.executable,'-B',str(CONTROL/'xrce_relay.py'),
                    '--agent',ip,'--bind',a.host,'--source',a.robot,'--continuous',*timing])
        wait_for(relay,log,'Relay ready',4)
        if a.record_link:
            try:
                launch('hotspot_probe', [sys.executable, '-B', str(HERE/'hotspot_probe.py'),
                                         '--source', a.host, '--out', str(out/'hotspot_probe.tsv'),
                                         '--finish', str(out/'finish')])
            except OSError as exc:
                print(f'Hotspot measurements unavailable: {exc}', flush=True)
        if a.record_wired_control:
            try:
                launch('wired_probe', [sys.executable, '-B', str(HERE/'hotspot_probe.py'),
                       '--source', a.host, '--wired-control', '--out', str(out/'wired_probe.tsv'),
                       '--finish', str(out/'finish')])
            except OSError as exc:
                print(f'Ethernet reference unavailable: {exc}', flush=True)
        capture = ['--wire-out',str(out/'lidar_wire.txt')] if a.record_lidar_wire or a.record_link else []
        launch('scan',[sys.executable,'-B',str(LIDAR/'scan_windows.py'),'--bind',a.host,'--source',a.robot,
                       '--port','8889','--shared-ros','--continuous',*capture])
        trial_tf = ['-p', 'imu_trial:=true'] if a.imu_trial else []
        launch('tf',shared_ros('python3','-B',as_wsl(PROJECT/'frames'/'robot_tf.py'),'--ros-args','--params-file',
                as_wsl(PROJECT/'config'/'laser_mount.yaml'), *trial_tf))
        mode, map_arg = ('live', as_wsl(a.map)) if a.map else ('live-slam', '-')
        observation = ['--observe-only'] if a.observe_seconds else []
        manual_flags = ['--manual'] if manual else []
        trial_flags = ['--turn-trial'] if a.turn_trial else []
        web_flags = ['--web', *manual_flags, *trial_flags] if a.web else []
        recording = ['--record-localization'] if a.record_localization or a.record_link or a.imu_trial else []
        if a.imu_trial:
            print('IMU trial: low-speed turning, up to 35%; normal command guards remain active.',flush=True)
        if a.turn_trial:
            print('Manual turn trial: left/right 0.72 rad/s, 1.8 s per press.', flush=True)
        launch('nav2',shared_ros('env','FASTRTPS_DEFAULT_PROFILES_FILE='+as_wsl(HERE/'nav_loopback.xml'),
               'NAV_TICKET_DIR='+ticket_dir, 'NAV_IMU_TRIAL='+('1' if a.imu_trial else '0'),
               'NAV_AUTO_AVOID='+('1' if a.auto_avoid else '0'),
               'bash',as_wsl(HERE/'run.sh'),mode,map_arg,'--no-rviz' if observation or a.web else '--rviz',bus,*observation,*web_flags,*recording),screen=True)
        if a.web:
            child, log = launch('web', [sys.executable,'-B',str(HERE/'web_server.py'),str(session),*manual_flags],windowless=True)
            wait_for(child,log,'http://127.0.0.1:',4)
            url = read_json(session/'web-url.json')['url']
            print('Web navigation: '+url+'  (Ctrl+C to close)',flush=True)
            webbrowser.open(url)
        if not observation and not a.web:
            try:
                launch('retry_window', [sys.executable, '-B', str(HERE/'retry_window.py'), str(session)], windowless=True)
            except OSError as exc:
                print(f'Retry window unavailable: {exc}',flush=True)
        if observation:
            print('Observe only: no ARM or motion.',flush=True)
        elif a.map:
            print('RViz: set 2D Pose Estimate once, then use Publish Point after ready.',flush=True)
        elif not a.web:
            print('RViz: online mapping starts automatically; use Publish Point after ready.',flush=True)
        retry_exit_reported = False
        deadline = time.monotonic()+a.observe_seconds if observation else None
        while deadline is None or time.monotonic() < deadline:
            if (out/'finish').exists():
                print('Navigation shutdown requested.',flush=True)
                return
            for name, child in children:
                if (code := child.poll()) is not None:
                    if name in ('hotspot_probe', 'wired_probe'):
                        continue  # Optional diagnostics cannot stop navigation.
                    if name == 'retry_window':
                        if not retry_exit_reported:
                            print(f'Retry window exited (status {code}); see {out / (name + ".log")}',flush=True)
                            retry_exit_reported = True
                        continue
                    if name == 'nav2' and code == 0:
                        print('RViz closed; stopping navigation.',flush=True)
                        return
                    raise SystemExit(f'{name} exited (status {code}); see {out / (name + ".log")}')
            if observation:
                time.sleep(.05)
                continue
            pending = latest_request(out,last_seq)
            if pending is not None:
                last_seq, request = pending
                ticket = request['id']
                action = request['action']
                result = {'accepted':False, 'state':'REJECTED'}
                if action == 'stop' or (action == 'recover_stop' and time.time_ns() <= request['until']):
                    result = stop_robot(a.robot,key)
                    might_be_armed = not (result.get('accepted') and result.get('state') == 'DISARMED')
                    if action == 'recover_stop' and not might_be_armed and request.get('restart_agent') is True:
                        # A restart is allowed only after authenticated DISARMED. This directory
                        # belongs to the process launched above, never another Agent or ROS session.
                        if not restart_owned_agent(session, agent, ticket, request['until']):
                            result = {**result, 'accepted':False, 'state':'AGENT_RESTART_UNCONFIRMED',
                                      'stop_confirmed':True}
                elif action == 'status' and might_be_armed:
                    result = confirm_link_stop(a.robot,key,request['until'],
                                               lambda: latest_request(out,last_seq) is not None)
                elif action == 'arm':
                    if not might_be_armed and time.time_ns() <= request['until']:
                        might_be_armed = True  # A lost reply is ambiguous; force STOP before any new ARM.
                        result = request_arm(a.robot,key)
                    else:
                        result = {'accepted':False, 'state':'ARM_NOT_SENT'}
                atomic(out/f'response-{ticket}.json', {'id':ticket, 'ack_ns':time.time_ns(), **result})
                print(f'{action.upper()}: {result["state"]}',flush=True)
            time.sleep(.010)
    except KeyboardInterrupt:
        pass
    finally:
        # Do not depend on the WSL share (or log export) for the final wireless STOP.
        disarmed = not might_be_armed
        if might_be_armed:
            result = stop_robot(a.robot,key)
            disarmed = result.get('accepted') and result.get('state') == 'DISARMED'
            print('STOP: '+result['state'],flush=True)
        try:
            (out/'finish').touch()
        except OSError:
            pass
        for name, child in reversed(children):
            if name == 'nav2' and child.poll() is None:
                try:
                    child.wait(timeout=2)  # Let run.sh stop its Linux children before exporting the logs.
                except subprocess.TimeoutExpired:
                    pass
            if child.poll() is None:
                child.terminate()
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        try:
            if a.record_esp_gateway or a.record_wired_control:
                try:
                    require_disarmed(a.robot, key)
                except (SystemExit,OSError,ValueError) as exc:
                    disarmed = False
                    print(f'Final authenticated STATUS not confirmed: {exc}', flush=True)
                else:
                    print('Final authenticated STATUS: DISARMED', flush=True)
            atomic(out/'shutdown.json', {'disarmed': disarmed})
        except OSError:
            pass
        archive_ros_session(session, out)
        if a.record_link:
            try:
                subprocess.run([sys.executable, '-B', str(HERE/'link_report.py'), str(out)], check=True, timeout=8)
            except (OSError, subprocess.SubprocessError) as exc:
                print(f'Link summary unavailable ({exc}); raw recordings: {out}', flush=True)


if __name__ == '__main__':
    main()


