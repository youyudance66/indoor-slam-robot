"""Generate a minimal Humble configuration for one resident Nav2 stack."""
import os
from pathlib import Path
import sys
import yaml

from clearance_params import COLLISION_HORIZON_S, FOOTPRINT_PADDING_M, ROBOT_RADIUS_M

out, map_file, mode = sys.argv[1:]
stock = yaml.safe_load(Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml').read_text())
ns = '/demo_nav'
plan, live = mode == 'plan', mode == 'live'
slam = mode == 'live-slam'
drive = live or slam or mode == 'test-drive'
auto_avoid = drive and os.environ.get('NAV_AUTO_AVOID') == '1'
items = ['planner_server', 'global_costmap']
if plan or live:
    items += ['amcl']
if not plan:
    items += ['controller_server', 'local_costmap', 'bt_navigator', 'behavior_server']
params = {k: stock[k] for k in items}
for k in items:
    params[k].get(k, params[k])['ros__parameters']['use_sim_time'] = False
p = params['planner_server']['ros__parameters']
p.update(expected_planner_frequency=4. if auto_avoid else 1.)
p['GridBased'].update(plugin='nav2_smac_planner/SmacPlanner2D', tolerance=0., allow_unknown=False, smooth_path=False)
for name in ('local_costmap', 'global_costmap'):
    if name not in params:
        continue
    g = params[name][name]['ros__parameters']
    g.update(global_frame='map', rolling_window=False, track_unknown_space=True, resolution=.02,
             robot_radius=ROBOT_RADIUS_M, footprint_padding=FOOTPRINT_PADDING_M, update_frequency=10.0,
             publish_frequency=10.0, plugins=['static_layer', 'inflation_layer'])
    g['static_layer']['map_topic'] = ns+'/map'
    # Trim the outer cost gradient; preserve the footprint and occupied-cell checks.
    g['inflation_layer'].update(inflation_radius=.12, cost_scaling_factor=14.)
    g.pop('voxel_layer', None)
    g.pop('obstacle_layer', None)
    if drive:
        g['plugins'].insert(1, 'obstacle_layer')
        g['obstacle_layer'] = {'plugin':'nav2_costmap_2d::ObstacleLayer', 'observation_sources':'scan',
            'scan':{'topic':'/scan','data_type':'LaserScan','clearing':True,'marking':True,
                    'max_obstacle_height':2.0,
                    # Clear all cells traversed by a measured return, including a
                    # previously marked cell the car has approached within 10 cm of.
                    # Empty bins in the M1C1 scan are not observations of free space.
                    'inf_is_valid':False, 'obstacle_min_range':.10, 'obstacle_max_range':2.,
                    'raytrace_min_range':0., 'raytrace_max_range':2.5}}
if plan or live:
    # Match the real robot_tf.py tree (odom -> base_link -> laser_frame).
    params['amcl']['ros__parameters'].update(base_frame_id='base_link', scan_topic='/scan',
                                           map_topic=ns+'/map', always_reset_initial_pose=True)
if not plan:
    params['bt_navigator']['ros__parameters'].update(odom_topic=ns+'/odom', wait_for_service_timeout=3000)
    if drive:
        params['bt_navigator']['ros__parameters'].update(odom_topic='/odom',
            default_nav_to_pose_bt_xml=str(Path(__file__).with_name(
                'avoid_replan.xml' if auto_avoid else 'drive_once.xml')))
    c = params['controller_server']['ros__parameters']
    c.update(odom_topic=ns+'/odom', controller_frequency=20., failure_tolerance=0.)
    if drive:
        c['odom_topic'] = '/odom'
        c['controller_plugins'] = ['FollowPath', 'ReversePath']
    c['general_goal_checker'].update(xy_goal_tolerance=.035, yaw_goal_tolerance=.09)
    if drive:
        c['general_goal_checker']['yaw_goal_tolerance'] = 3.141593
    c['progress_checker'].update(required_movement_radius=.008, movement_time_allowance=5.)
    if drive:
        c['progress_checker'].update(plugin='nav2_controller::PoseProgressChecker', required_movement_angle=.08)
    c['FollowPath'].update(max_vel_x=.09, max_speed_xy=.09, max_vel_theta=.65, acc_lim_x=.4,
        decel_lim_x=-.4, acc_lim_theta=1.5, decel_lim_theta=-1.5, vx_samples=13, vy_samples=1,
        vtheta_samples=21, sim_time=1., linear_granularity=.015, xy_goal_tolerance=.035,
        trans_stopped_velocity=.012, debug_trajectory_details=False)
    c['FollowPath'].update({'PathAlign.forward_point_distance':.06,'GoalAlign.forward_point_distance':.06,'BaseObstacle.scale':.6})
    if drive:
        c['FollowPath'] = {
            'plugin':'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            'desired_linear_vel':.09, 'lookahead_dist':.10, 'min_lookahead_dist':.06,
            'max_lookahead_dist':.15, 'use_velocity_scaled_lookahead_dist':False,
            # Follow moderate bends while moving in the avoidance profile.
            # Sharper turns still rotate in place; the bridge and collision limits stay unchanged.
            'use_rotate_to_heading':True, 'rotate_to_heading_min_angle':.65 if auto_avoid else .50,
            # Humble RPP limits each rotate-to-heading command around measured yaw rate.
            # Permit the existing .65 rad/s ceiling in one 20 Hz cycle from rest;
            # otherwise zero odometry repeatedly clamps it to .10 rad/s.
            'rotate_to_heading_angular_vel':.65, 'max_angular_accel':.65*c['controller_frequency'],
            'allow_reversing':False, 'min_approach_linear_velocity':.045,
            'approach_velocity_scaling_dist':.10, 'regulated_linear_scaling_min_radius':.14,
            'regulated_linear_scaling_min_speed':.045, 'use_cost_regulated_linear_velocity_scaling':False,
            'use_collision_detection':True, 'max_allowed_time_to_collision_up_to_carrot':COLLISION_HORIZON_S,
            'transform_tolerance':.26,
        }
        c['ReversePath'] = {**c['FollowPath'], 'use_rotate_to_heading':False,
                            'rotate_to_heading_min_angle':.50, 'allow_reversing':True}
names = ['map_server', 'amcl', 'planner_server'] if plan else [
    'map_server', 'planner_server', 'controller_server', 'behavior_server', 'bt_navigator']
if live:
    names.insert(1, 'amcl')
if slam:
    names.remove('map_server')
else:
    params['map_server'] = {'ros__parameters': {'yaml_filename': str(Path(map_file).resolve())}}
params['lifecycle_manager'] = {'ros__parameters': {'autostart': True, 'node_names': names, 'bond_timeout': 4.}}
Path(out).write_text(yaml.safe_dump({'demo_nav': params}, sort_keys=False))




