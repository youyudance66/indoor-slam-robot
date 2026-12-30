"""Original authenticated one-shot sequencer with the 100 mm host completion deadline."""
import json
import time

def run_sequence(out, observer, action, on_ground, check_services, *, phases=('forward', 'reverse'),
                 monitor_status=False, box_check=None, retry_stop=False, prearm_check=None,
                 require_observer_ack=False):
    result = {'mode': 'straight_trace' if on_ground else 'read_only_preflight', 'passed': False, 'legs': {}}
    attempted = False

    def wait_marker(name, seconds, status_samples=None):
        deadline = time.monotonic() + seconds
        poll_status = time.monotonic()+.12
        while time.monotonic() < deadline:
            check_services()
            if observer.poll() is not None:
                raise RuntimeError(f'ROS observer exited before {name}; see ros.log')
            if (out / name).is_file():
                return
            if status_samples is not None and time.monotonic() >= poll_status:
                try:
                    status_samples.append(action('status'))
                except (OSError, ValueError):
                    pass  # Logged by action(); telemetry and bounded publisher still control this run.
                poll_status = time.monotonic()+.11
            time.sleep(0.025)
        raise RuntimeError(f'No {name} confirmation')

    def disarmed(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                response = action('status')
                if response['accepted'] and response['state'] == 'DISARMED':
                    return response
            except (OSError, ValueError):
                pass
            time.sleep(0.075)
        raise RuntimeError('Wireless DISARMED status could not be confirmed')

    try:
        result['initial_status'] = disarmed(1.5)
        wait_marker('ready', 36)
        result['ready_status'] = disarmed(1.5)
        if box_check is not None:
            result['fixed_box'] = box_check(out)
            if not result['fixed_box'].get('wire', {}).get('passed'):
                raise RuntimeError('Raw fixed-box preflight did not pass; no ARM')
        if prearm_check is not None:
            result['distance_prearm'] = prearm_check(out)
            if not result['distance_prearm']['passed']:
                raise RuntimeError('Continuous odometry and raw lidar check did not pass; no ARM')
        if on_ground:
            if require_observer_ack:
                wait_marker('passive.command_ready', 2.0)
                result['observer_command_graph'] = json.loads((out / 'passive.command_ready').read_text())
                confirmed = result['observer_command_graph']
                if (confirmed.get('command_publishers') != 1
                        or confirmed.get('node_name') != 'wireless_straight_trace'
                        or confirmed.get('node_namespace') != '/'
                        or confirmed.get('topic_type') != 'geometry_msgs/msg/TwistStamped'
                        or not confirmed.get('endpoint_gid')):
                    raise RuntimeError('Independent observer did not confirm the trial publisher; no ARM')
            for phase in phases:
                check_services()
                if observer.poll() is not None:
                    raise RuntimeError('ROS observer exited before ARM')
                leg = result['legs'][phase] = {}
                attempted = True  # ARM may have taken effect even without its reply.
                leg['arm'] = action('arm')
                if not leg['arm']['accepted'] or leg['arm']['state'] != 'SESSION':
                    raise RuntimeError(f'{phase}: wireless ARM failed')
                (out / f'{phase}.go').touch()
                samples = leg.setdefault('status_samples', []) if monitor_status else None
                wait_marker(f'{phase}.done', 4.05, samples)
                try:
                    leg['stop'] = action('stop')
                except (OSError, ValueError) as exc:
                    if not retry_stop:
                        raise
                    leg['first_stop_error'] = f'{type(exc).__name__}: {exc}'
                    leg['stop'] = action('stop')
                if not leg['stop']['accepted']:
                    raise RuntimeError(f'{phase}: wireless STOP failed')
                leg['disarmed'] = disarmed(2.0)
                stop_marker = out / f'{phase}.stop'
                stop_marker.with_suffix('.tmp').write_text(str(leg['disarmed']['ack_ns']), encoding='ascii')
                stop_marker.with_suffix('.tmp').replace(stop_marker)
                wait_marker(f'{phase}.verified', 3.7)
                leg['confirmed'] = json.loads((out / f'{phase}.verified').read_text())
                attempted = False
                print(f'{phase}: DISARMED, fresh wheel counts stable and both targets/PWM zero.', flush=True)
        (out / 'finish').touch()
        if observer.wait(timeout=3.0) != 0:
            raise RuntimeError('ROS observer did not finish cleanly; see ros.log')
        result['final_status'] = disarmed(1.5)
        result['passed'] = True
    except (Exception, KeyboardInterrupt) as exc:
        result['failure'] = f'{type(exc).__name__}: {exc}'
    finally:
        if not result['passed']:
            (out / 'abort').touch()
        if attempted:
            try:
                result['fallback_stop'] = action('stop')
                result['fallback_status'] = disarmed(2.0)
            except (Exception, KeyboardInterrupt) as exc:
                result['fallback_error'] = f'{type(exc).__name__}: {exc}'
    return result
