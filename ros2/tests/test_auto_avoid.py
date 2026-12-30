"""Real Humble planner/controller with an isolated differential-drive model."""
from copy import deepcopy
import json
import math
import time

from clearance_params import PADDED_RADIUS_M


def test(model, scenario):
    def event(name):
        return next((e for e in model.events if e['event']==name and e['goal']==1), None)

    def finished():
        return event('finished')

    detour = scenario in ('detour', 'detour-offset', 'detour-near')
    goal_wait = scenario in ('goal-transient', 'goal-occupied', 'goal-wait-cancel')
    route_test = scenario in ('route-hold', 'route-switch')
    if detour or goal_wait or route_test or scenario == 'reverse-detour':
        model.x = model.y = model.angle = 0.
        model.scan_period = .1  # Match the vehicle's roughly 10 Hz complete scans.
    model.wait(lambda: model.grid and any(e['event']=='ready' for e in model.events), 20)
    original_map = deepcopy(model.grid)
    if scenario == 'stop-no-ack':
        model.stop_accepted = False
    if scenario == 'reverse-detour':
        model.point(-.62, 0.)
        model.wait(lambda: model.x < -.055 and any(v<0 for v,w in model.commands), 5)
        assert event('submitted')['travel'] == 'reverse'
        model.obstacle = (-.32, 0.)
        model.wait(lambda: event('avoid_submitted') or finished(), 8)
        assert event('avoid_pausing')['travel'] == 'reverse', model.events
        assert event('avoid_submitted')['travel'] == 'forward' and event('stopped'), model.events
        model.wait(finished, 25)
        assert finished()['action_status'] == 4 and model.x < -.57, (model.x, finished())
        model.wait(lambda: model.actions == ['arm','stop','arm','stop'], 3)
        assert not event('avoid_backing')
        print('AVOID PASS: reverse hit an obstacle, parked, turned and detoured to the original goal', flush=True)
        return

    model.point(.62, .0)
    model.wait(lambda: model.x > .032 and any(v>0 for v,w in model.commands), 6)
    if goal_wait:
        # Real scan obstacle covers the original goal while that goal is far
        # outside the short retreat trigger. The static occupancy map stays free.
        model.obstacle = (.62, 0.)
        model.wait(lambda: event('avoid_goal_waiting') or finished(), 6)
        assert event('avoid_goal_waiting') and not finished(), model.events
        model.wait(lambda: event('stopped'), 3)
        assert model.actions == ['arm','stop'] and not event('avoid_replanning')
        if scenario == 'goal-wait-cancel':
            from std_msgs.msg import Empty
            model.cancel.publish(Empty())
            stopped = model.wait(lambda: event('avoid_stopped'), 2)
            assert stopped['reason'] == 'operator'
        elif scenario == 'goal-occupied':
            stopped = model.wait(lambda: event('avoid_stopped'), 5)
            assert stopped['reason'] == 'goal_wait_timeout' and stopped['detail']['goal_state'] == 'blocked', stopped
        else:
            model.obstacle = None
            replan = model.wait(lambda: event('avoid_replanning'), 4)
            assert replan['trigger'] == 'goal_cleared' and replan['at_ns'] > event('stopped')['at_ns']
            model.wait(finished, 18)
            assert finished()['action_status'] == 4 and model.x > .57, (model.x, finished())
            model.wait(lambda: model.actions.count('stop')==2, 3)
        assert not event('avoid_backing') and all(v>=0 for v,w in model.commands)
        assert model.actions == ['arm','stop']*(2 if scenario=='goal-transient' else 1), model.actions
        print(f'AVOID PASS: {scenario} retains the exact goal until clear, timeout or cancel', flush=True)
        return
    if route_test:
        # This cylinder leaves a symmetric choice. Then perturb the costs near
        # the chosen side without occupying its footprint, or close that side.
        model.obstacle = (.30, 0.)
        def side(path):
            ys = [p.pose.position.y for p in path.poses if .24 < p.pose.position.x < .36]
            return (1 if sum(ys)>0 else -1) if ys and abs(sum(ys)/len(ys))>.065 else 0
        def chosen():
            return next((p for p in reversed(model.plans) if side(p)), None)
        path = model.wait(lambda: chosen() or finished(), 5)
        sign = side(path)
        assert sign != 0 and model.x < .15, (sign, model.x)
        boundary = len(model.plans)
        grid = deepcopy(original_map)
        o, res = grid.info.origin.position, grid.info.resolution
        if scenario == 'route-switch':
            for j in range(grid.info.height):
                for i in range(grid.info.width):
                    x, y = o.x+(i+.5)*res, o.y+(j+.5)*res
                    if abs(x-.30)<.013 and sign*y>.015:
                        grid.data[j*grid.info.width+i] = 100
        else:
            # Add a point inside the inflation fringe, outside the disk sweep.
            p = min(path.poses, key=lambda p: abs(p.pose.position.x-.30)).pose.position
            i, j = int((p.x-o.x)/res), int((p.y+sign*.10-o.y)/res)
            grid.data[j*grid.info.width+i] = 100
        grid.header.stamp = model.get_clock().now().to_msg()
        model.publish_map.publish(grid)
        model.wait(finished, 25)
        assert finished()['action_status'] == 4 and model.x > .57, (model.x, finished())
        later = [side(p) for p in model.plans[boundary:] if side(p)]
        assert later == ([-sign] if scenario == 'route-switch' else []), (sign, later)
        assert not any(v<0 for v,w in model.commands)
        print(f'AVOID PASS: {scenario}, selected side {sign}, later sides {later}', flush=True)
        return

    if detour:
        # Time from presenting a live obstacle, with the original goal still active.
        commands = []
        on_command = model.on_command
        def record(msg):
            commands.append((time.monotonic(), msg.linear.x, msg.angular.z, model.x, model.y))
            on_command(msg)
        model.on_command = record
        started = time.monotonic()
        plan_boundary = len(model.plans)
        model.obstacle = (.24 if scenario == 'detour-near' else .30,
                          .055 if scenario == 'detour-offset' else 0.)
        def bypass():
            return any(any(abs(pose.pose.position.y)>.065 for pose in p.poses) for p in model.plans[plan_boundary:])
        model.wait(lambda: bypass() or finished(), 10)
        replan_ms = (time.monotonic()-started)*1000
        model.wait(finished, 25)
        assert finished()['action_status']==4 and model.x>.57, (model.x,finished())
        assert bypass() and all(v>=0 for _,v,_,_,_ in commands), model.events
        arms = 2 if event('avoid_pausing') else 1
        model.wait(lambda: sum(e['event']=='stopped' and e['goal']==1 for e in model.events)==arms, 3)
        assert model.actions==['arm','stop']*arms, model.actions
        assert scenario == 'detour-near' or arms == 1, model.actions
        ox,oy = model.obstacle
        clearance = min(math.hypot(x-ox,y-oy)-.035-PADDED_RADIUS_M for _,_,_,x,y in commands)
        assert clearance >= 0., f'model footprint enters obstacle by {-clearance:.3f} m'
        # Ignore normal deceleration near the goal. Count intervals without a
        # forward command above 5 mm/s, including in-place turns and command gaps.
        transit = [(t,v,w) for t,v,w,x,_ in commands if x<.51]
        forward_times = [started, *(t for t,v,w in transit if v>.005), transit[-1][0]]
        longest = max(b-a for a,b in zip(forward_times,forward_times[1:]))
        print('DETOUR METRICS '+json.dumps(dict(scenario=scenario, new_path_ms=round(replan_ms,1),
            longest_forward_gap_ms=round(longest*1000,1), rearmed=arms>1,
            min_clearance_mm=round(clearance*1000,1),
            rotate_only_commands=sum(abs(v)<=.005 and abs(w)>.02 for _,v,w in transit),
            max_forward_mm_s=round(max(v for _,v,_ in transit)*1000,1), settle_seconds=round(
                finished()['elapsed_ms']/1000,2))), flush=True)
        print('AVOID PASS: a live scan obstacle changes the path and reaches the same goal without reverse', flush=True)
        return

    # Occupancy wall across both side routes. Simulated occupancy changes mimic
    # a planner obstruction; laser returns still independently guard backing.
    def publish(grid):
        grid.header.stamp = model.get_clock().now().to_msg()
        model.publish_map.publish(grid)

    def block_front():
        grid = deepcopy(original_map)
        origin, res = grid.info.origin.position, grid.info.resolution
        wall = int((model.x+.11-origin.x)/res)
        for j in range(grid.info.height):
            grid.data[j*grid.info.width+wall] = 100
        publish(grid)

    block_front()
    if scenario in ('rear-unknown', 'rear-transient', 'blocked-rear'):
        # Introduce the rear obstacle once the front blockage has stopped the
        # model. This isolates the reverse veto from the initial path failure.
        model.wait(lambda: event('stopped') or finished(), 10)
        assert event('stopped') and not finished(), model.events
    if scenario in ('rear-unknown','rear-transient'):
        model.rear_unknown = True
    if scenario == 'blocked-rear':
        # Put the cylinder in the swept rear corridor in body coordinates.
        # Its near face is 110 mm away: visible to the scan and inside the
        # 80 mm retreat plus the padded footprint, even with the new radius.
        model.obstacle = (model.x-.145*math.cos(model.angle),
                          model.y-.145*math.sin(model.angle))
    if scenario in ('rear-unknown','rear-transient'):
        model.wait(lambda: event('avoid_rear_waiting') or finished(), 11)
        assert event('avoid_rear_waiting') and not event('avoid_backing'), model.events
        assert model.actions == ['arm','stop'] and not any(v<0 for v,w in model.commands), model.actions
        if scenario == 'rear-transient':
            model.rear_unknown = False
    model.wait(lambda: event('avoid_backing') or event('avoid_stopped') or finished(), 14)
    if scenario == 'stop-no-ack':
        assert event('avoid_stopped') and event('avoid_stopped')['reason']=='stop_or_feedback_unconfirmed'
        assert model.actions==['arm','stop'] and not any(v<0 for v,w in model.commands)
        print('AVOID PASS: without authenticated STOP there is no replan restart or reverse', flush=True)
        return
    assert event('avoid_replanning'), model.events
    if scenario in ('blocked-rear','rear-unknown'):
        expected = 'rear_obstacle' if scenario == 'blocked-rear' else 'rear_coverage'
        assert event('avoid_stopped') and event('avoid_stopped')['reason']==expected, model.events
        assert not event('avoid_backing') and all(v>=0 for v,w in model.commands)
        print(f'AVOID PASS: {scenario} vetoes reverse', flush=True)
        return
    assert event('avoid_backing'), model.events
    assert model.actions[:2]==['arm','stop'], model.actions
    if scenario == 'feedback-loss':
        model.wait(lambda: any(v<0 for v,w in model.commands), 3)
        model.lose_scan=True
        model.wait(lambda: event('avoid_stopped'), 3)
        model.wait(lambda: model.actions[-1]=='stop', 3)
        assert not event('avoid_backed') and model.actions==['arm','stop','arm','stop'], model.actions
        print('AVOID PASS: scan loss cuts reverse and prevents restarting the original target', flush=True)
        return
    if scenario == 'cancel':
        from std_msgs.msg import Empty
        model.wait(lambda: any(v<0 for v,w in model.commands), 3)
        model.cancel.publish(Empty())
        model.wait(lambda: event('avoid_stopped'), 3)
        model.wait(lambda: model.actions[-1]=='stop', 3)
        assert event('avoid_stopped')['reason']=='operator' and not event('avoid_backed')
        assert model.actions==['arm','stop','arm','stop'], model.actions
        print('AVOID PASS: operator cancel stops reverse without resuming', flush=True)
        return
    hold_reverse = scenario in ('retreat-no-progress', 'rear-resume')
    if hold_reverse:
        original_command = model.on_command
        def stall(msg):
            original_command(msg)
            if hold_reverse and msg.linear.x < 0.:
                model.v = 0.
        model.on_command = stall
    model.wait(lambda: any(v<0 for v,w in model.commands), 3)
    if scenario in ('rear-escape','rear-escape-no-ack'):
        # The retreat is already moving when a new rear observation arrives.
        angle = model.angle
        model.obstacle = (model.x-.148*math.cos(angle), model.y-.148*math.sin(angle))
        if scenario == 'rear-escape-no-ack':
            model.stop_accepted = False
        model.wait(lambda: event('avoid_rear_escape'), 4)
        publish(original_map)  # Now there is a forward escape.
        if scenario == 'rear-escape-no-ack':
            stopped = model.wait(lambda: event('avoid_stopped'), 4)
            assert stopped['reason'] == 'stop_or_feedback_unconfirmed', stopped
            assert model.actions == ['arm','stop','arm','stop'] and not finished()
            print('AVOID PASS: a rear obstacle holds motion if authenticated STOP does not return', flush=True)
            return
        escape = model.wait(lambda: next((e for e in model.events if e.get('trigger')=='rear_escape'), None), 5)
        assert sum(e['event']=='stopped' and e['at_ns']<escape['at_ns'] for e in model.events) == 2
        model.wait(finished, 22)
        assert finished()['action_status'] == 4 and model.x > .57, (model.x,finished())
        model.wait(lambda: model.actions == ['arm','stop']*3, 3)
        assert sum(e['event']=='avoid_backing' for e in model.events) == 1
        print('AVOID PASS: a new obstacle stops reverse; only the checked forward route may restart', flush=True)
        return
    if scenario in ('retreat-limit','retreat-no-progress'):
        stopped = model.wait(lambda: event('avoid_stopped'), 5)
        reason = 'retreat_distance_limit' if scenario == 'retreat-limit' else 'retreat_timeout'
        assert stopped['reason'] == reason, stopped
        travel = stopped['detail']['travel_mm']
        assert (80 <= travel <= 86 if scenario == 'retreat-limit' else travel == 0), stopped
        if scenario == 'retreat-no-progress':
            elapsed = (stopped['at_ns']-event('avoid_backing')['at_ns'])/1e9
            assert 3.85 <= elapsed <= 4.25, elapsed
        model.wait(lambda: model.actions == ['arm','stop','arm','stop'], 3)
        assert not event('avoid_backed')
        print(f'AVOID PASS: {reason}, {travel} mm, no restart without a route', flush=True)
        return
    if scenario in ('rear-resume','rear-resume-no-ack'):
        if scenario == 'rear-resume-no-ack':
            model.stop_accepted = False
        else:
            # Reproduce the field run: a late gap in coverage plus a parked
            # recheck that ends after the old three-second wall-clock limit.
            model.wait(lambda: time.time_ns()-event('avoid_backing')['at_ns'] >= 2_550_000_000, 3)
        model.rear_unknown = True
        model.wait(lambda: event('avoid_rear_waiting'), 3)
        assert event('avoid_rear_waiting')['resume']
        model.wait(lambda: model.actions==['arm','stop','arm','stop'], 3)
        if scenario == 'rear-resume':
            model.wait(lambda: time.time_ns()-event('avoid_backing')['at_ns'] >= 3_180_000_000, 2)
        model.rear_unknown = False
        if scenario == 'rear-resume-no-ack':
            stopped = model.wait(lambda: event('avoid_stopped'), 3)
            assert stopped['reason']=='stop_or_feedback_unconfirmed' and not event('avoid_backed'), model.events
            assert not any(e['event']=='avoid_backing' and e.get('resumed') for e in model.events)
            assert model.actions == ['arm','stop','arm','stop'], model.actions
            print('AVOID PASS: a retreat cannot resume without confirmed STOP', flush=True)
            return
        def resumed_or_stopped():
            return next((e for e in model.events if e['event']=='avoid_backing' and e.get('resumed')),
                        event('avoid_stopped'))
        resumed = model.wait(resumed_or_stopped, 3)
        assert resumed['event']=='avoid_backing', resumed
        assert resumed['at_ns']-event('avoid_backing')['at_ns'] > 3_000_000_000, resumed
        assert 950 <= resumed['reverse_budget_ms'] <= 1500, resumed
        assert model.actions[:4] == ['arm','stop','arm','stop']
        hold_reverse = False
    # The newly observed passage can appear early or later in the same retreat.
    plan_boundary = len(model.plans)
    retreat_x = model.x
    model.wait(lambda: model.x < retreat_x-(.034 if scenario=='retreat-late' else .008 if scenario.startswith('two-retreats') else .013), 4)
    if scenario == 'retreat-no-ack':
        model.stop_accepted = False
    original_map.header.stamp = model.get_clock().now().to_msg()
    model.publish_map.publish(original_map)
    backed=model.wait(lambda: event('avoid_backed'), 4)
    assert backed['reason'] == 'forward_route_clear' and 10 <= backed['travel_mm'] < 80, backed
    assert len(model.plans) == plan_boundary, 'preview path leaked to the operator/controller route topic'
    if scenario == 'retreat-no-ack':
        stopped = model.wait(lambda: event('avoid_stopped'), 4)
        assert stopped['reason'] == 'stop_or_feedback_unconfirmed'
        assert model.actions == ['arm','stop','arm','stop'] and not finished()
        print('AVOID PASS: confirmed forward route still needs authenticated STOP before restart', flush=True)
        return
    if scenario.startswith('two-retreats'):
        model.wait(lambda: sum(e['event']=='first_forwarded' for e in model.events) == 2, 7)
        block_front()  # The newly resumed forward route now fails again.
        second = model.wait(lambda: next((e for e in model.events if e['event']=='avoid_backing' and
                           e.get('attempt')==2), None), 9)
        assert 0 < second['max_distance_mm'] < 80, second
        if scenario == 'two-retreats-limit':
            stopped = model.wait(lambda: event('avoid_stopped'), 6)
            assert stopped['reason']=='retreat_distance_limit' and 80<=stopped['detail']['travel_mm']<=86, stopped
            model.wait(lambda: model.actions == ['arm','stop']*4, 3)
            assert not finished()
            print(f"AVOID PASS: second retreat stops at cumulative {stopped['detail']['travel_mm']} mm", flush=True)
            return
        second_x = model.x
        model.wait(lambda: model.x < second_x-.008, 4)
        publish(original_map)
        model.wait(lambda: sum(e['event']=='avoid_backed' for e in model.events) == 2, 5)
        model.wait(finished, 22)
        assert finished()['action_status'] == 4 and model.x > .57, (model.x,finished())
        model.wait(lambda: model.actions == ['arm','stop']*5, 3)
        print(f"AVOID PASS: new blockage triggered a second reverse with {second['max_distance_mm']} mm remaining", flush=True)
        return
    model.wait(finished, 22)
    assert finished()['action_status']==4 and model.x>.57, (model.x,finished())
    replans = [e for e in model.events if e['event']=='avoid_replanning']
    assert len(replans)==2 and replans[1]['after_retreat'], model.events
    segments = 4 if scenario == 'rear-resume' else 3
    model.wait(lambda: model.actions == ['arm','stop']*segments, 3)
    model.wait(lambda: sum(e['event']=='stopped' and e['goal']==1 for e in model.events)==segments, 3)
    print(f"AVOID PASS: retreat ended after {backed['travel_mm']} mm; parked and reached original goal", flush=True)
