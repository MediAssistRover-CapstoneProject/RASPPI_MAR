"""Offline navigation preparation; measured dimensions are supplied by the operator."""
import copy
import json
import math
from .configuration import validate_config
from .footprint import NAVIGATION_PADDING_M


def footprint_rectangle(front, rear, left, right):
    values = (front, rear, left, right)
    if any(type(v) not in (int, float) or not math.isfinite(v) or not 0.05 <= v <= 5 for v in values):
        raise ValueError("Each measured extent must be finite and within 0.05..5 metres")
    return [[front, left], [-rear, left], [-rear, -right], [front, -right]]


def nav2_params(base, controller, footprint, speed=0.05, angular=0.3, mecanum=False, fast_mapping=False, fast_navigation=False, position_then_spin=False, footprint_planner=False, forward_only=False, position_only=False, path_tracking=False, full_footprint_search=False, holonomic_move=False, reverse_limit=0.):
    if holonomic_move and (not mecanum or not footprint_planner or fast_mapping
                           or forward_only or path_tracking or full_footprint_search):
        raise ValueError('Holonomic MOVE requires the saved-map Mecanum footprint controller')
    if forward_only and fast_mapping:raise ValueError('Forward only is for saved-map MOVE, not exploration')
    if position_only and (position_then_spin or fast_mapping):raise ValueError('Position-only MOVE cannot also align final heading or explore')
    if path_tracking and not (forward_only and (position_only or position_then_spin)):
        raise ValueError('Regulated path tracking requires forward MOVE with a separate arrival phase')
    if full_footprint_search and (not footprint_planner or fast_mapping):
        raise ValueError('Full footprint search requires saved-map footprint planning')
    forward_pivot=full_footprint_search and mecanum and path_tracking
    limit = 1.00 if (fast_mapping or fast_navigation) and mecanum else .25
    yaw_limit = 2. if mecanum and fast_navigation else (1.2 if mecanum and fast_mapping else (.8 if mecanum else .6))
    if not 0 < speed <= limit or not 0 < angular <= yaw_limit:
        raise ValueError(f"Navigation limits: 0 < linear <= {limit} m/s; 0 < angular <= {yaw_limit} rad/s; hardware caps also apply")
    result = copy.deepcopy(base)
    result.update(copy.deepcopy(controller))
    result['amcl']['ros__parameters']['set_initial_pose'] = False
    result['amcl']['ros__parameters']['scan_topic'] = '/scan_raw'
    for name in ('local_costmap', 'global_costmap'):
        costmap = result[name][name]['ros__parameters']
        costmap.pop('robot_radius', None)
        costmap['footprint'] = json.dumps(footprint)
        costmap['footprint_padding'] = NAVIGATION_PADDING_M
        costmap['inflation_layer']['inflation_radius'] = max(0.3, costmap['inflation_layer'].get('inflation_radius', 0.3))
        if not fast_mapping:
            # A broad cost gradient prefers corridor clearance over wall-hugging shortcuts.
            costmap['inflation_layer'].update(inflation_radius=max(.45,costmap['inflation_layer']['inflation_radius']),
                                             cost_scaling_factor=3.0)
        for layer_name in ('obstacle_layer','voxel_layer'):
            layer=costmap.get(layer_name)
            if not layer:continue
            if layer_name=='voxel_layer':layer['publish_voxel_map']=False
            for source in layer.get('observation_sources','').split():
                scan=layer.get(source,{})
                # Rays must clear at least as far as they can mark, or moving objects leave ghosts.
                scan['raytrace_max_range']=max(scan.get('raytrace_max_range',3.),scan.get('obstacle_max_range',2.5)+.5)
                if not fast_mapping and scan.get('data_type','LaserScan')=='LaserScan':
                    # Dynamic hits live in RAM; fresh no-return rays clear a
                    # departed person without erasing the static saved map.
                    scan.update(marking=True,clearing=True,observation_persistence=0.,inf_is_valid=True)
    ctl = result['controller_server']['ros__parameters']
    follow = ctl['FollowPath']
    if follow.get('plugin') != 'dwb_core::DWBLocalPlanner':
        raise ValueError('Expected installed Hiwonder DWB profile; do not replace an unknown controller silently')
    # Keep lateral travel slower for saved-map MOVE than for exploration.
    lateral = speed if mecanum and fast_mapping else min(speed,.15) if holonomic_move else 0.0
    reverse = min(speed,reverse_limit) if holonomic_move else speed if mecanum and not forward_only else 0.
    if not 0. <= reverse <= speed:
        raise ValueError('Invalid reverse velocity limit')
    follow.update(min_vel_x=-reverse, min_vel_y=-lateral, max_vel_x=speed, max_vel_y=lateral,
                  max_speed_xy=speed, max_vel_theta=angular,
                  min_speed_xy=min(.025,speed), min_speed_theta=min(.10,angular),
                  trans_stopped_velocity=0.01, vy_samples=5 if lateral else 1,xy_goal_tolerance=.05)
    if mecanum:
        # Keep the extra Y search bounded on Pi; do not multiply the vendor's
        # 20x20 sampling by seven while also publishing trajectory debug data.
        follow.update(vx_samples=10,vtheta_samples=13,debug_trajectory_details=False)
        # A holonomic chassis can translate along the path without pointing its
        # nose at each segment. Keep PathDist/GoalDist and final RotateToGoal,
        # but remove competing differential-drive forward-point heading costs.
        if fast_mapping:
            follow.update({'PathAlign.scale':0.,'GoalAlign.scale':0.})
        else:
            follow.update({'PathAlign.scale':24.,'GoalAlign.scale':16.})
    if not fast_mapping:
        result['planner_server']['ros__parameters']['expected_planner_frequency']=1.0
        for name in ('local_costmap','global_costmap'):
            costmap=result[name][name]['ros__parameters']
            costmap['filters']=list(dict.fromkeys([*costmap.get('filters',[]),'mar_keepout']))
            costmap['mar_keepout']={'plugin':'nav2_costmap_2d::KeepoutFilter',
                                  'enabled':True,'filter_info_topic':('/mediassist/keepout_local_info'
                                      if name=='local_costmap' else '/mediassist/keepout_info')}
    # DWB's centre-point BaseObstacle critic alone does not check the cart polygon.
    follow['critics'] = ['ObstacleFootprint' if x == 'BaseObstacle' else x for x in follow['critics']]
    follow.pop('BaseObstacle.scale', None)
    if 'ObstacleFootprint' not in follow['critics']:follow['critics'].insert(0,'ObstacleFootprint')
    follow['ObstacleFootprint.scale'] = 1.0
    ctl['progress_checker'].update(required_movement_radius=0.1, movement_time_allowance=20.0)
    # Exploration goals are observation viewpoints, not delivery docking poses.
    # Avoid spending time aligning tightly at every frontier in a small room.
    xy_tolerance=.10 if fast_mapping else .05
    yaw_tolerance=.35 if fast_mapping else .10
    ctl['general_goal_checker'].update(xy_goal_tolerance=xy_tolerance,yaw_goal_tolerance=yaw_tolerance)
    follow['xy_goal_tolerance']=xy_tolerance
    if position_then_spin:
        if fast_mapping:raise ValueError('Position then spin is for saved-map MOVE only')
        # Finish translation first; one separate collision-checked Spin owns
        # final yaw. Competing GoalAlign/RotateToGoal caused near-goal dithering.
        ctl['general_goal_checker'].update(xy_goal_tolerance=.08,yaw_goal_tolerance=math.pi,stateful=True)
        ctl['progress_checker'].update(required_movement_radius=.04,movement_time_allowance=20.)
        follow['xy_goal_tolerance']=.08
        follow['critics']=[v for v in follow['critics'] if v!='RotateToGoal']
        follow['GoalAlign.scale']=0.
        behavior=result.setdefault('behavior_server',{}).setdefault('ros__parameters',{})
        behavior.update(min_rotational_vel=.1,max_rotational_vel=angular,rotational_acc_lim=1.2)
    if position_only:
        # Finish inside the bare body's inscribed radius, independently of yaw.
        ctl['general_goal_checker'].update(xy_goal_tolerance=.06,yaw_goal_tolerance=math.pi,stateful=True)
        ctl['progress_checker'].update(required_movement_radius=.04,movement_time_allowance=20.)
    if forward_only and not path_tracking:
        # The installed Nav2 shim aligns the chassis with the path before DWB
        # takes over. It does not own final heading: that remains one Spin.
        follow.update(plugin='nav2_rotation_shim_controller::RotationShimController',
            primary_controller='dwb_core::DWBLocalPlanner',angular_dist_threshold=.55,
            forward_sampling_distance=.25,rotate_to_heading_angular_vel=min(.4,angular),
            max_angular_accel=1.2,simulate_ahead_time=.5,rotate_to_goal_heading=False,
            vx_samples=13,sim_time=1.2)
        follow.update({'PathAlign.forward_point_distance':.25,'PathDist.scale':24.,'GoalDist.scale':32.})
    ctl.update(min_x_velocity_threshold=.001,min_y_velocity_threshold=.001,
               min_theta_velocity_threshold=.001,speed_limit_topic='/mediassist/navigation_speed_limit')
    follow.update(acc_lim_x=.40,decel_lim_x=-.6,acc_lim_y=.40 if mecanum else 0.,
                  decel_lim_y=-.6 if mecanum else 0.,acc_lim_theta=1.2,decel_lim_theta=-1.8)
    result['velocity_smoother']['ros__parameters'].update(
        max_velocity=[speed, lateral, angular], min_velocity=[-reverse, -lateral, -angular],
        scale_velocities=True, smoothing_frequency=20.,
        max_accel=[.40,.40 if mecanum else 0.,1.2],max_decel=[-.6,-.6 if mecanum else 0.,-1.8],velocity_timeout=.25)
    if fast_mapping and mecanum:
        follow.update(acc_lim_theta=2.4,decel_lim_theta=-3.2)
        result['velocity_smoother']['ros__parameters']['max_accel'][2]=2.4
        result['velocity_smoother']['ros__parameters']['max_decel'][2]=-3.2
    result['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    result['planner_server']['ros__parameters']['GridBased']['tolerance'] = .05
    planner=result['planner_server']['ros__parameters']['GridBased']
    if not fast_mapping:
        if planner.get('plugin','nav2_navfn_planner/NavfnPlanner') not in ('nav2_navfn_planner/NavfnPlanner','nav2_navfn_planner::NavfnPlanner'):
            raise ValueError('Expected installed Navfn planner for saved-map navigation')
        # Shortest cost on the current grid includes obstacle clearance, not just Euclidean length.
        planner['use_astar']=True
        if footprint_planner:
            # SE2 search checks the oriented rectangle instead of assuming a
            # circumscribed disc fits every door. Keep the existing planner ID.
            result['planner_server']['ros__parameters']['GridBased']={
                'plugin':'nav2_smac_planner/SmacPlannerHybrid','tolerance':.025,'allow_unknown':False,
                'downsample_costmap':False,'angle_quantization_bins':72,
                'motion_model_for_search':'DUBIN' if forward_only else 'REEDS_SHEPP','minimum_turning_radius':.20,
                'reverse_penalty':2.,'change_penalty':0.,'non_straight_penalty':1.2,
                'cost_penalty':2.,'max_iterations':1000000,'max_on_approach_iterations':1000,
                'max_planning_time':5.,'cache_obstacle_heuristic':False,'smooth_path':True,
                'analytic_expansion_ratio':3.5,'lookup_table_size':5.}
            if full_footprint_search and mecanum:
                # M1 can pivot; do not impose a car-like 20 cm turning radius.
                # Two 2.5 cm grid cells keep finite Dubins primitives, while
                # SE2 still collision-checks the complete cargo rectangle.
                result['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']=.05
            if (position_only or path_tracking or holonomic_move) and not full_footprint_search:
                # A position target must not require a Dubins terminal heading
                # or a last-metre loop. Smac 2D smooths a cost-aware grid path;
                # the local controller still checks the oriented real footprint.
                result['planner_server']['ros__parameters']['GridBased']={
                    'plugin':'nav2_smac_planner/SmacPlanner2D','tolerance':.025,
                    'allow_unknown':False,'downsample_costmap':False,
                    'max_iterations':200000,'max_on_approach_iterations':500,
                    'max_planning_time':2.,'cost_travel_multiplier':1.5,
                    'use_final_approach_orientation':True,
                    'smoother':{'max_iterations':500,'tolerance':1.e-8,
                                'w_data':.15,'w_smooth':.35,'do_refinement':True}}
                if holonomic_move:
                    # Preserve the grid's straight segments through narrow bends.
                    result['planner_server']['ros__parameters']['GridBased']['smoother'].update(
                        max_iterations=0,do_refinement=False)
            if forward_pivot:
                # The M1 faces each straight segment and pivots where the entire
                # padded rectangle can turn. Prefer the lower inflation cost
                # before committing a wall-side shortcut. Footprint checks
                # and the bounded search's checked direct fallback remain in force.
                result['planner_server']['ros__parameters']['GridBased']={
                    'plugin':'mar_navigation::ForwardPivotPlanner','max_planning_time':2.,
                    'max_iterations':200000,'rotation_cost':.10,'cost_penalty':2.4,'pivot_penalty':.08,
                    'goal_tolerance':.025,'direct_cost_threshold':115.,
                    'respect_goal_heading':False}
            if forward_pivot:
                # The native controller owns the actual remaining turn sweep.
                # Its local view must include saved walls as well as live sensors.
                local=result['local_costmap']['local_costmap']['ros__parameters']
                local['plugins']=list(dict.fromkeys(['static_layer',*local.get('plugins',[])]))
                local.setdefault('static_layer',{}).update(plugin='nav2_costmap_2d::StaticLayer',
                    enabled=True,map_topic='/map',map_subscribe_transient_local=True)
            result['global_costmap']['global_costmap']['ros__parameters'].update(rolling_window=False,track_unknown_space=True)
            for name in ('global_costmap','local_costmap'):
                costmap=result[name][name]['ros__parameters']
                costmap['filters']=list(dict.fromkeys([*costmap.get('filters',[]),'mar_keepout_inflation']))
                costmap['mar_keepout_inflation']={'plugin':'nav2_costmap_2d::InflationLayer',
                    'enabled':True,'inflation_radius':.45,'cost_scaling_factor':3.0}
    if holonomic_move:
        # Let the chassis translate around a corner before turning. DWB checks
        # each sampled trajectory against the actual padded body in the costmap.
        for critic in ('PathDist','GoalDist','Twirling','PreferForward'):
            if critic not in follow['critics']:follow['critics'].append(critic)
        follow['critics']=[critic for critic in follow['critics']
                           if critic not in ('RotateToGoal','GoalAlign','PathAlign')]
        follow.update({'PathDist.scale':32.,'GoalDist.scale':20.,'Twirling.scale':12.})
        # Prefer a straight approach only when candidate costs are close. Humble's
        # GoalDist uses 0.5 * resolution * scale per cell, so 0.10 costs less
        # than one 2.5 cm cell. A clear reverse/side route can still win.
        # Twirling already scores turns. Do not penalize pure rotation twice.
        follow.update({'PreferForward.scale':.10,'PreferForward.penalty':1.,
                       'PreferForward.strafe_x':min(.02, .8*follow['min_speed_xy']),
                       'PreferForward.strafe_theta':follow['min_speed_theta'],
                       'PreferForward.theta_scale':0.})
        follow.update(vx_samples=11,vy_samples=5,vtheta_samples=7,
                      sim_time=1.,linear_granularity=.025,angular_granularity=.08)
        ctl.update(failure_tolerance=2.,controller_frequency=15.)
        # Stop translation inside the final 8 cm pose check. Keep the last
        # 2 cm for settling and verify the actual position after braking.
        follow['xy_goal_tolerance']=.06
        ctl['general_goal_checker'].update(xy_goal_tolerance=.06,yaw_goal_tolerance=math.pi,stateful=True)
        ctl['progress_checker'].update(required_movement_radius=.04,movement_time_allowance=20.)
        # Local trajectories also check mapped walls beyond live sensor coverage.
        local=result['local_costmap']['local_costmap']['ros__parameters']
        # Humble ObstacleFootprint multiplies scale by costmap resolution,
        # unlike BaseObstacle. Keep the vendor's effective .02 cost weight:
        # excessive inflation cost made legal reverse trajectories beat progress.
        resolution=local.get('resolution',.1)  # Costmap2DROS default when omitted.
        if type(resolution) not in (int,float) or not math.isfinite(resolution) or resolution<=0.:
            raise ValueError('Local costmap resolution must be finite and positive')
        follow['ObstacleFootprint.scale']=.02/resolution
        plugins=list(local.get('plugins',[]))
        if not any(local.get(name,{}).get('plugin')=='nav2_costmap_2d::StaticLayer' for name in plugins):
            local['plugins']=['mar_static',*plugins]
            local['mar_static']={'plugin':'nav2_costmap_2d::StaticLayer','map_subscribe_transient_local':True}
        result['global_costmap']['global_costmap']['ros__parameters']['update_frequency']=2.
    if path_tracking:
        # Replace the sampled DWB + per-replan rotation shim as one unit.
        # RPP follows a forward carrot and regulates speed/footprint collision
        # continuously; it does not receive one new motor goal per path point.
        ctl['controller_frequency']=20.0
        # A 0.3 s controller failure window expires before the next 1 Hz
        # global replan or 5 Hz costmap clearing cycle can resolve a blockage.
        # Nav2 publishes zero velocity throughout this bounded wait.
        ctl['failure_tolerance']=2.0
        # Fresh dynamic obstacles must reach the planner before its retry
        # window expires. Publication remains at the vendor's lower UI rate.
        result['global_costmap']['global_costmap']['ros__parameters']['update_frequency']=2.0
        # Keep planner approximation + controller stop radius inside the
        # worker's 8/10 cm measured arrival window, with room for TF settling.
        ctl['general_goal_checker'].update(xy_goal_tolerance=.04,yaw_goal_tolerance=math.pi,stateful=True)
        ctl['FollowPath']={
            'plugin':'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            # The old 18 cm / 0.5 s carrot amplified centimetre-scale pose
            # corrections into alternating turns on an otherwise clear path.
            # Keep a bounded preview; footprint collision checking still owns
            # narrow corners rather than silently cutting through the wall.
            'desired_linear_vel':speed,'lookahead_dist':.35,
            'min_lookahead_dist':.28,'max_lookahead_dist':.50,'lookahead_time':.90,
            'use_velocity_scaled_lookahead_dist':True,'use_interpolation':True,
            'transform_tolerance':.2,'allow_reversing':False,
            # Ordinary bends are followed as forward arcs; reserve in-place
            # heading recovery for a substantial turn, not small path updates.
            'use_rotate_to_heading':True,'rotate_to_heading_min_angle':.75,
            'rotate_to_heading_angular_vel':min(1.,angular),'max_angular_accel':1.8,
            'min_approach_linear_velocity':min(.12,speed),
            'approach_velocity_scaling_dist':.45,
            'use_regulated_linear_velocity_scaling':True,
            # Bound normal bend yaw before the velocity smoother would clamp
            # just angular.z and widen the requested arc into an obstacle.
            'regulated_linear_scaling_min_radius':max(.4,speed/angular),
            'regulated_linear_scaling_min_speed':min(.08,speed),
            'use_cost_regulated_linear_velocity_scaling':True,
            'cost_scaling_dist':.22,'cost_scaling_gain':.8,
            'inflation_cost_scaling_factor':3.,'use_collision_detection':True,
            'max_allowed_time_to_collision_up_to_carrot':1.,
            'max_robot_pose_search_dist':2.}
        if forward_pivot:
            # A blocked pivot should hand off to local replanning promptly,
            # inside the worker's unchanged 3 s command freshness watchdog.
            ctl['failure_tolerance']=.35
            ctl['FollowPath'].update(plugin='mar_navigation::ForwardPivotController',
                pivot_xy_tolerance=.015,pivot_heading_tolerance=.04,pivot_linear_deceleration=.6,
                path_entry_heading_tolerance=.12,approach_velocity_scaling_dist=.15,
                use_rotate_to_heading=False,pivot_heading_gain=1.8,pivot_heading_damping=.3,
                pivot_settle_heading_tolerance=.10,pivot_reanchor_tolerance=.06)
        # Align decisively before forward travel; preserve smooth curvature
        # corrections while moving. Do not increase exploration spin speed.
        smoother=result['velocity_smoother']['ros__parameters']
        smoother['max_accel'][2]=1.8
        smoother['max_decel'][2]=-1.8
    navigator=result.get('bt_navigator',{}).get('ros__parameters',{})
    if 'plugin_lib_names' in navigator:
        for plugin in ('nav2_recovery_node_bt_node','nav2_clear_costmap_service_bt_node','nav2_wait_action_bt_node',
                       'nav2_is_path_valid_condition_bt_node'):
            if plugin not in navigator['plugin_lib_names']:navigator['plugin_lib_names'].append(plugin)
        if (forward_only or holonomic_move) and 'mar_commit_navigation_path_bt_node' not in navigator['plugin_lib_names']:
            navigator['plugin_lib_names'].append('mar_commit_navigation_path_bt_node')
    return result


def add_group(cfg, group_id, endpoint_ids, revision=1):
    cfg = copy.deepcopy(cfg)
    if not group_id or type(revision) is not int or revision < 1:
        raise ValueError('Non-empty group ID and positive revision required')
    if not 1 <= len(endpoint_ids) <= cfg['navigation']['max_candidates'] or len(endpoint_ids) != len(set(endpoint_ids)):
        raise ValueError('Invalid or duplicate group members')
    if not set(endpoint_ids) <= set(cfg['endpoints']):
        raise ValueError('Group contains an endpoint absent from this map')
    cfg['endpoint_groups'][group_id] = {'map_id': cfg['map_id'], 'revision': revision, 'endpoint_ids': endpoint_ids}
    return validate_config(cfg)


def native_turn_authority(runtime, hardware):
    """Verify one collision-check owner before disabling the legacy turn predictor."""
    if runtime.get('native_turn_checked') is not True:
        return False
    from pathlib import Path
    import yaml
    from .contracts import StepError
    try:
        params=yaml.safe_load(Path(runtime['nav2_params']).read_text())
        controller=params['controller_server']['ros__parameters']['FollowPath']
        if (runtime.get('controller')!='REGULATED_PURSUIT' or not runtime.get('full_footprint_search')
                or controller.get('plugin')!='mar_navigation::ForwardPivotController'):
            raise ValueError()
        expected=footprint_rectangle(**hardware['motion']['lidar_braking']['footprint'])
        for name in ('global_costmap','local_costmap'):
            layer=params[name][name]['ros__parameters']
            if (json.loads(layer['footprint'])!=expected
                    or abs(layer['footprint_padding']-NAVIGATION_PADDING_M)>1e-8):
                raise ValueError()
        local=params['local_costmap']['local_costmap']['ros__parameters']
        static=local['static_layer']
        if ('static_layer' not in local['plugins'] or static.get('enabled',True) is not True
                or static.get('plugin') not in ('nav2_costmap_2d::StaticLayer','nav2_costmap_2d/StaticLayer')):
            raise ValueError()
        return True
    except (OSError,ValueError,KeyError,TypeError):
        raise StepError('NATIVE_TURN_COSTMAP_NOT_CONFIGURED') from None
