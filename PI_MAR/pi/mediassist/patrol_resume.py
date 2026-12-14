"""Stationary checks before re-planning an interrupted patrol MOVE."""
import asyncio
import logging
import math
import time


def pose_of(state):
    sample = state.get('map_pose') or {}
    pose = sample.get('value') or {}
    values = tuple(pose.get(key) for key in ('x_m', 'y_m', 'yaw_rad'))
    if sample.get('fresh') is True and all(type(x) in (int, float) and math.isfinite(x) for x in values):
        return values
    return None


def change(first, last):
    angle = last[2] - first[2]
    return math.hypot(last[0] - first[0], last[1] - first[1]), abs(math.atan2(math.sin(angle), math.cos(angle)))


def fresh_costmap(grid, after, now, frame=None):
    if grid is None or not grid.header.frame_id or (frame and grid.header.frame_id != frame):
        return False
    stamp = grid.header.stamp.sec + grid.header.stamp.nanosec * 1e-9
    info = grid.metadata
    return (after < stamp <= now and now - stamp <= 1.5 and math.isfinite(info.resolution)
            and info.resolution > 0 and 0 < info.size_x * info.size_y == len(grid.data))


def pause_key(step, context):
    # A cancelled observation resumes at SENSE, followed by a different MOVE.
    return (step['jobId'], context['session_id'], context['initialization_revision'])


def remember_pause(adapter, step):
    """Called after physical stop confirmation. An intervening drive invalidates the comparison."""
    context = getattr(adapter, 'active_navigation_context', None)
    params = step.get('params', {})
    if not context or not ((step['stepType'] == 'MOVE' and params.get('mode') == 'PATROL')
            or (step['stepType'] == 'EXECUTE_SENSING' and params.get('sensing_type') == 'PATROL_FALL')):
        return
    prior = getattr(adapter, 'patrol_pause', None)
    if prior and prior[0] == pause_key(step, context):
        # A second interruption during preflight must not move the reference.
        return
    state = adapter.telemetry()
    pose = pose_of(state)
    if pose is not None and state.get('localization', {}).get('initialization_revision') == context['initialization_revision']:
        adapter.patrol_pause = (pause_key(step, context), pose)


def fresh_localization(quality, observed_after, ros_now):
    if quality.get('ready') is not True or quality.get('reason') != 'LOCALIZED':
        return False
    metrics = quality.get('metrics')
    stamp = quality.get('observed_at_sec')
    if (not isinstance(metrics, dict) or type(quality.get('stable_scans')) is not int
            or type(stamp) not in (int,float) or not observed_after <= stamp <= ros_now):
        return False
    for field, limit in (('scan_age_sec', .6), ('pose_age_sec', 2.)):
        age = metrics.get(field)
        if (type(age) not in (int, float) or not 0 <= age <= limit
                or not observed_after <= stamp - age <= ros_now
                or ros_now - (stamp - age) > limit):
            return False
    return True


async def verify_resume(adapter, step):
    """Use new scan-aligned localization and both Nav2 grids. Never reset the map or clear obstacles."""
    context = adapter.active_navigation_context
    key = pause_key(step, context)
    pause = getattr(adapter, 'patrol_pause', None)
    baseline = pause[1] if pause and pause[0] == key else None
    endpoint = step['params']['endpoint_id']
    started = time.monotonic()
    observed_after = adapter.node.get_clock().now().nanoseconds / 1e9
    deadline = adapter._localization_wait_deadline(started + 6.)
    first_scan = stable_since = reference = None
    last_reason = None
    logging.info('PATROL_RESUME_CHECK job=%s endpoint=%s visit=%s baseline=%s',
                 step['jobId'], endpoint, step['visitNo'], baseline)
    # No pre-interruption path may be displayed as the new plan.
    with adapter.lock:
        adapter.latest_navigation_path = None
    adapter.navigation_plan_receipt = None
    while True:
        adapter.hold_navigation_velocity()
        adapter._check_graph()
        state = adapter.telemetry()
        adapter.require_navigation_reseed_if_jumped(state, 'LOCALIZATION_LOST')
        ready = adapter._navigation_context(allow_localization_pause=True, state=state)
        now = time.monotonic()
        ros_now = adapter.node.get_clock().now().nanoseconds / 1e9
        with adapter.lock:
            quality, received = adapter.samples.get('localization_status', ({}, -math.inf))
        odom = state.get('odom_speed') or {}
        pose = pose_of(state)
        reason = None
        if (pose is None or not adapter._localization_recovery_ready(ready, state)
                or quality.get('ready') is not True or quality.get('reason') != 'LOCALIZED'
                or received < started or not 0 <= now - received <= .6):
            reason = 'WAIT_LOCALIZATION'
        elif not (type(odom.get('value')) in (int, float) and 0 <= odom['value'] <= .01
                  and type(odom.get('age_sec')) in (int, float) and 0 <= odom['age_sec'] <= .5):
            reason = 'WAIT_STATIONARY'
        elif not fresh_localization(quality, observed_after, ros_now):
            reason = 'WAIT_SCAN_AMCL'
        elif baseline is not None:
            distance, yaw = change(baseline, pose)
            # Same single-jump limits as QualityGate, accumulated over a stop
            # without an intervening motion lease. A slow drift can evade
            # per-frame checks even when the pose remains marked fresh.
            if distance > .30 or yaw > .40:
                reason = 'PAUSED_POSE_CHANGED'
        if reason is not None:
            stable_since = None
        else:
            if stable_since is not None:
                dx, da = change(reference, pose)
                if dx > .04 or da > .08:
                    stable_since = None
            if stable_since is None:
                reference, stable_since = pose, now
                first_scan, grid_after = quality['stable_scans'], ros_now
            if now - stable_since < .5 or quality['stable_scans'] < first_scan + 2:
                reason = 'WAIT_STABLE_SCANS'
            elif not fresh_costmap(adapter.resume_global_costmap, grid_after, ros_now, adapter.cfg['ros']['map_frame']):
                reason = 'WAIT_GLOBAL_COSTMAP'
            elif not fresh_costmap(adapter.local_alignment_costmap, grid_after, ros_now, 'odom'):
                reason = 'WAIT_LOCAL_COSTMAP'
        if now >= deadline:
            reason = reason or 'DEADLINE'
            code = 'LOCALIZATION_RECOVERY_TIMEOUT'
            if reason == 'PAUSED_POSE_CHANGED':
                with adapter.lock:
                    adapter.pose_reseed_revision = context['initialization_revision']
                code = 'LOCALIZATION_LOST'
            logging.warning('PATROL_RESUME_BLOCKED job=%s endpoint=%s reason=%s pose=%s baseline=%s',
                            step['jobId'], endpoint, reason, pose, baseline)
            raise adapter._localization_wait_error(code, endpoint,
                    'POSE_RESEED_REQUIRED' if reason == 'PAUSED_POSE_CHANGED' else reason, state)
        if reason is None:
            logging.info('PATROL_RESUME_READY job=%s endpoint=%s wait_ms=%d pose=%s',
                         step['jobId'], endpoint, round((now - started) * 1000), pose)
            return
        if reason != last_reason:
            logging.info('PATROL_RESUME_WAIT job=%s reason=%s', step['jobId'], reason)
            last_reason = reason
        await asyncio.sleep(.1)
