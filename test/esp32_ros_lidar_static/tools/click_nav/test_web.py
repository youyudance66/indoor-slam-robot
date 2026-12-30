"""Browser protocol against the real Nav2 stack in the private test namespace."""
import base64
import json
import time
from threading import Thread
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from web_server import Server


def test(model, *, manual_enabled=False, turn_trial=False):
    def event(number, event_name):
        return next((e for e in model.events if e['goal']==number and e['event']==event_name),None)

    with Server(model.exchange,0,'sim',manual=manual_enabled) as server:
        worker = Thread(target=server.serve_forever,daemon=True)
        worker.start()
        try:
            origin = 'http://'+server.host

            def get(path):
                with urlopen(origin+path, timeout=2) as f:
                    return json.load(f)

            def command(data, expected=202, bad_origin=False):
                stamp = get('/api/state')
                req = Request(origin+'/api/command', json.dumps(data).encode(), {
                    'Content-Type':'application/json', 'Origin':'http://example.test' if bad_origin else origin,
                    'X-View-Token':stamp['token']})
                allowed = (expected,) if isinstance(expected, int) else expected
                try:
                    with urlopen(req, timeout=2) as f:
                        assert f.status in allowed, f.status
                except HTTPError as e:
                    assert e.code in allowed, e.read()

            def ready(number):
                model.wait(lambda: (s:=get('/api/state'))['nav'].get('ready') and s['nav']['serial']==number and
                           s['view_online'] and all(s['view'].get(k) for k in ('cost_rev','global_cost_rev','map_rev','scan')), 20)

            model.x,model.y,model.angle = 0.,0.,0.
            ready(0)
            initial = get('/api/state')
            assert initial['manual_enabled'] is manual_enabled
            if not manual_enabled:
                assert not initial['nav']['manual_ready']
                command({'serial':0,'action':'manual','press':'a'*32,'direction':'forward'},409)
                command({'serial':0,'action':'manual_stop','press':'a'*32},409)
            with urlopen(origin+'/', timeout=2) as page:
                assert b'<canvas' in page.read()
            # While we briefly withhold scans, the red live pose may turn, but
            # the orange pose must stay attached to the previously projected scan.
            model.wait(lambda: (v:=get('/api/state')['view']).get('scan_pose') and
                       abs(v['scan_pose'][2]) < .01, 3)
            model.lose_scan, model.angle = True, .6
            model.wait(lambda: (v:=get('/api/state')['view']).get('scan_pose') and
                       abs(v['scan_pose'][2]) < .01 and abs(v['pose'][2]-.6) < .01, 1)
            model.lose_scan = False
            model.wait(lambda: (v:=get('/api/state')['view']).get('scan_pose') and
                       abs(v['scan_pose'][2]-.6) < .01, 3)
            sample = model.wait(lambda: next((r for r in (
                json.loads(line) for line in (model.exchange/'localization.jsonl').read_text().splitlines())
                if r.get('odom_to_base') and r.get('map_to_odom') and abs(r['odom_to_base'][2]-.6) < .01),None), 3)
            assert sample['pose_ns'] == sample['odom_ns'] and abs(sample['map_to_odom'][2]) < .01
            model.angle = 0.
            model.wait(lambda: (v:=get('/api/state')['view']).get('scan_pose') and
                       abs(v['scan_pose'][2]) < .01 and abs(v['pose'][2]) < .01, 3)
            print('VIEW PASS: scan and sampling pose stay paired; logs separate map correction and odometry', flush=True)
            m = get('/api/map')
            assert m['geometry'][0] > 0 and get('/api/costmap')['geometry'][0] > 0
            global_cost = get('/api/global-costmap')
            assert global_cost['geometry'] == m['geometry']
            # On the test room's center row the wall ends at column 2.
            # Keep the hard clearance and clear the former outer strip 16 cm away.
            for layer in (get('/api/costmap'), global_cost):
                cols,rows,*_ = layer['geometry']
                row = base64.b64decode(layer['data'])[(rows//2)*cols:][:cols]
                assert row[2] == 100 and row[4] == 99 and 0 < row[8] < 99 and row[10] == 0, list(row[:12])
            cols,rows,res,x0,y0,_ = m['geometry']

            def obstacle_costs():
                # The front face of this temporary object is at x=.135 on the center row.
                i, j = int((.135-x0)/res), int((0.-y0)/res)
                return tuple(base64.b64decode(get(path)['data'])[j*cols+i]
                             for path in ('/api/costmap','/api/global-costmap'))

            model.obstacle = (.17,0.)
            model.wait(lambda: obstacle_costs()==(100,100), 3)
            # New pose puts that old mark inside the former .10 m raytrace minimum.
            # Simulate a new valid return farther down the now open corridor.
            model.x, model.obstacle = .07, None
            model.wait(lambda: obstacle_costs()==(0,0), 4)
            model.x = 0.
            model.wait(lambda: abs(get('/api/state')['view']['pose'][0])<.005, 3)
            assert not model.actions
            print('COSTMAP PASS: near transient cleared from local and global layers', flush=True)

            for column, reason in ((2,'occupied cell'), (4,'blocked by costmap')):
                command({'serial':0,'action':'point','x':x0+(column+.5)*res,'y':y0+(rows//2+.5)*res})
                model.wait(lambda: any(e.get('reason')==reason for e in model.events), 3)
            command({'serial':0,'action':'point','x':.38,'y':0},403,bad_origin=True)
            command({'serial':0,'action':'point','x':1e1000,'y':0},400)
            command({'serial':3,'action':'cancel'},409)
            command({'serial':0,'action':'point','x':9,'y':9})
            model.wait(lambda: any(e.get('reason')=='outside map' for e in model.events),3)
            assert not model.actions
            command({'serial':0,'action':'point','x':.38,'y':0})
            model.wait(lambda: event(1,'first_forwarded'),4)
            model.lose_scan = True
            model.wait(lambda: event(1,'stopped'),4)
            finished = model.wait(lambda: event(1,'finished'), 4)
            cancellation = finished['cancellation']
            assert finished['action_status'] == 5 and cancellation['source'] == 'bridge'
            assert cancellation['io']['blocked_by'] == ['lidar_stale']
            assert cancellation['io']['since_callback_ms']['scan'] > 300.
            assert not get('/api/state')['retry']
            command({'serial':1,'action':'retry','offer':'0'*32},409)
            model.lose_scan = False
            ready(1)
            session = model.wait(lambda: get('/api/state')['retry'],3)
            command({'serial':1,'action':'retry','offer':'f'*32},409)
            command({'serial':1,'action':'retry','offer':session['token']})
            model.wait(lambda: event(2,'first_forwarded'),4)
            finished = model.wait(lambda: event(2,'finished'),14)
            assert finished['action_status']==4, finished
            ready(2)
            assert model.actions==['arm','stop']*2, model.actions
            command({'serial':2,'action':'pose','x':.65,'y':0,'yaw':.1})
            model.wait(lambda: event(3,'first_forwarded'),4)
            command({'serial':3,'action':'cancel'})
            model.wait(lambda: event(3,'stopped'),4)
            finished = model.wait(lambda: event(3,'finished'),4)
            assert finished['action_status'] == 5 and finished['cancellation'] == {'source':'operator'}
            ready(3)
            command({'serial':3,'action':'point','x':.93,'y':0})
            model.wait(lambda: event(4,'first_forwarded'),4)
            model.obstacle = (model.x+.19,model.y)
            model.wait(lambda: event(4,'stopped'),9)
            assert model.wait(lambda: event(4,'finished'),4)['action_status'] == 6
            model.wait(lambda: get('/api/state')['view'].get('collision'),4)
            collision = get('/api/collision')
            assert collision['goal']==4 and collision['frame']['pose'] and collision['map'] and collision['costmap'], collision.keys()
            assert collision['global_costmap']['geometry'] == m['geometry']
            assert len(collision['positions']) >= 2 and model.actions==['arm','stop']*4
            model.obstacle = None
            ready(4)
            command({'serial':4,'action':'point','x':.35,'y':-.54})
            model.wait(lambda: event(5,'first_forwarded'),4)
            model.report_base(4)
            locked = model.wait(lambda: (s:=get('/api/state'))['nav'].get('bridge',{}).get('base') and s, 3)
            assert locked['nav']['bridge']['base']['faults']==4
            stopped = model.wait(lambda: event(5,'stopped'),4)
            assert stopped and event(5,'motion_interrupted')['reason']=='STM32 fault latched'
            model.wait(lambda: get('/api/state')['view'].get('fault_snapshot'),4)
            fault = get('/api/fault')
            assert fault['goal']==5 and fault['base']['faults']==4 and not fault['base']['armed'] and fault['frame']['pose']
            assert get('/api/collision')['goal']==4  # The board snapshot doesn't overwrite the Nav2 snapshot.
            model.report_base(0,age=700,level=3)
            until = time.monotonic()+.4
            model.wait(lambda: time.monotonic()>until,1)
            assert not get('/api/state')['nav']['ready'] and not get('/api/state')['retry']
            command({'serial':5,'action':'point','x':.35,'y':-.63},409)
            model.point(.35,-.63)
            model.wait(lambda: event(5,'rejected'),4)
            assert model.actions==['arm','stop']*5, model.actions
            model.report_base(0)
            ready(5)
            assert get('/api/state')['nav']['bridge']['base']['faults']==0
            assert get('/api/fault')['base']['faults']==4  # Historical evidence survives a confirmed clear.
            if manual_enabled:
                def manual_ready():
                    return get('/api/state')['nav'].get('manual_ready')

                def manual(direction, press):
                    return {'serial':5,'action':'manual','press':press*32,'direction':direction}

                def no_more_motion():
                    return len(model.actions) >= 12 and model.actions[-1]=='stop' and model.v==model.w==0.

                model.x,model.y,model.angle = 0.,0.,0.
                # Let both the view and the 10 Hz control node observe the relocated model.
                after_reset = time.monotonic()+.20
                model.wait(lambda: time.monotonic() >= after_reset and manual_ready() and
                           all(abs(v)<.025 for v in get('/api/state')['view']['pose']), 4)
                drive = manual('forward','a')
                command(drive)
                model.wait(lambda: model.v > 0 and get('/api/state')['nav'].get('manual_press'), 1)
                command({'serial':5,'action':'point','x':.4,'y':0},409)
                command({'serial':5,'action':'manual_stop','press':drive['press']})
                command(drive,409)  # A delayed heartbeat must never restart a released press.
                model.wait(no_more_motion, 2)
                model.wait(manual_ready, 2)
                assert model.actions==['arm','stop']*6
                assert any(e.get('reason')=='released' for e in model.events if e['event']=='manual_stopped')

                command(manual('left','b'))  # No renewal: imitate a closed or unresponsive page.
                model.wait(lambda: model.w > 0., 1)
                assert abs(model.w-(.72 if turn_trial else .65)) < 1e-6, model.w
                model.wait(lambda: len(model.actions)==14 and no_more_motion(), 2)
                model.wait(manual_ready, 2)
                assert any(e.get('reason')=='lease_expired' and e.get('lease_age_ms',0)>=250.
                           for e in model.events if e['event']=='manual_stopped')

                def near_wall(x):
                    model.x,model.y,model.angle = x,0.,0.
                    after_reset = time.monotonic()+.20
                    model.wait(lambda: time.monotonic() >= after_reset and manual_ready() and
                               abs(get('/api/state')['view']['pose'][0]-x)<.005, 3)

                # Free at 45 mm of projection; the old 100 mm check blocked here.
                near_wall(-1.30)
                drive = manual('back','c')
                command(drive)
                model.wait(lambda: model.v < 0., 1)
                renew_at = time.monotonic()

                def blocked_while_holding():
                    nonlocal renew_at
                    nav = get('/api/state')['nav']
                    if nav.get('manual_reason')=='manual_blocked':
                        return nav
                    if nav['manual_press'] and time.monotonic() >= renew_at:
                        command(drive, (202,409))  # The obstacle stop can race this renewal.
                        renew_at = time.monotonic()+.08

                blocked = model.wait(blocked_while_holding, 2)['manual_detail']
                assert blocked['direction']=='back' and blocked['cause']=='occupied_cell', blocked
                model.wait(lambda: len(model.actions)==16 and no_more_motion(), 2)
                assert -1.36 < model.x < -1.30, model.x  # Stop before the padded footprint reaches the wall.

                # Release the previous key even if the obstacle already stopped the car.
                command({'serial':5,'action':'manual_stop','press':drive['press']})
                # At x=-1.36 the 45 mm reverse projection leaves 45 mm to the wall.
                near_wall(-1.36)
                command(manual('back','d'))
                stopped = model.wait(lambda: (nav:=get('/api/state')['nav']).get('manual_last')=='d'*32 and
                                     nav.get('manual_reason')=='manual_blocked' and nav, 2)
                detail = stopped['manual_detail']
                assert detail['direction']=='back' and detail['cause']=='occupied_cell' and detail['cell_cost']==254, detail
                assert 0 <= detail['costmap_age_ms'] <= 500 and 0 <= detail['pose_age_ms'] <= 500, detail
                assert model.actions==['arm','stop']*8  # No ARM request at a blocked start.
                print('CLEARANCE PASS: reverse started in the old blocked strip, stopped at the wall, '
                      'and refused a closer start without ARM', flush=True)

                if turn_trial:
                    near_wall(0.)  # Free footprint for a complete trial pulse.
                    turn = manual('right','e')
                    command(turn)
                    model.wait(lambda: model.w < 0., 1)
                    assert abs(model.w+.72) < 1e-6, model.w
                    renew_at = time.monotonic()

                    def trial_ended():
                        nonlocal renew_at
                        nav = get('/api/state')['nav']
                        if nav.get('manual_reason')=='turn_trial_complete':
                            return True
                        if time.monotonic() >= renew_at:
                            command(turn, (202,409))
                            renew_at = time.monotonic()+.08
                        return False

                    model.wait(trial_ended, 3)
                    model.wait(lambda: model.actions==['arm','stop']*9 and model.w==0., 2)
                    model.wait(manual_ready, 2)
                    command(turn,409)  # A continued hold cannot start another pulse.
                    assert all(abs(e['angular_rad_s']) <= .65 for e in model.events
                               if e['event']=='first_forwarded')
                    print('TURN TRIAL PASS: +/-0.72, automatic limit unchanged, hold stops and cannot restart', flush=True)

            def battery_matches(voltage, fresh):
                b = get('/api/state')['view'].get('battery')
                return b and b['fresh'] is fresh and (b['voltage_v'] is None if voltage is None else
                        b['voltage_v'] is not None and abs(b['voltage_v']-voltage) < .001)

            model.wait(lambda: battery_matches(8.13, True), 2)
            model.battery_voltage = None
            model.wait(lambda: battery_matches(8.13, False), 3)
            model.battery_voltage = float('nan')
            model.wait(lambda: battery_matches(None, True), 2)
            model.battery_voltage = 7.91
            model.wait(lambda: battery_matches(7.91, True), 2)
            model.x, model.y, model.angle = 0., 0., 0.
            model.wait(lambda: abs(get('/api/state')['view']['pose'][0])<.02, 3)
            ready(5)
            prior = len(model.actions)
            command({'serial':5,'action':'point','x':.38,'y':0})
            model.wait(lambda: event(6,'first_forwarded'),4)
            report = DiagnosticArray(status=[DiagnosticStatus(name='robot_base/drive_stop', values=[
                KeyValue(key='drive_stop_v1',value='31,308990,0,18,5,5,48,9,0'),
                KeyValue(key='epoch_synced',value='1')])])
            report.header.stamp = model.get_clock().now().to_msg()
            simulated_stop = time.monotonic()
            model.diag.publish(report)
            stopped = model.wait(lambda: event(6,'finished'), 2)
            assert time.monotonic()-simulated_stop < 2 and stopped['action_status']==5, stopped
            assert stopped['cancellation']['io']['vehicle_stop']['reason']=='EPOCH_SHIFT', stopped
            model.wait(lambda: event(6,'stopped'),2)
            assert model.actions[prior:]==['arm','status','stop'], model.actions
            ready(6)
            print('LINK STOP PASS: active goal canceled after a read-only DISARMED reply, reason retained, ready resumes', flush=True)
            keyboard = 'release/lease/interlock/obstacle' if manual_enabled else 'disabled by default'
            print('WEB PASS: costmaps, goals, retry, operator cancel, collision stop, STM32 latch, battery; keyboard: '+keyboard, flush=True)
        finally:
            server.shutdown()
            worker.join()
