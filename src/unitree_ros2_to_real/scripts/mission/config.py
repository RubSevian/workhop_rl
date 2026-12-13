## @file config.py
# @brief Load and validate the mission, geometry and operation configuration before runtime admission.
from pathlib import Path
import math
import xml.etree.ElementTree as ET
import yaml




## @brief Require the complete target-binding schema, finite positive geometry and a valid voxel
#   count/fraction.
# @param options Validated feature-specific options from the selected configuration.
# @return The computed or retained `cfg` value.
# @throws ValueError when `target_binding must be a mapping`.
# @throws ValueError when `target_binding requires all configured fields`.
# @throws ValueError when `target_binding.enabled must be boolean`.
# @throws ValueError when the explicit error branch is reached.
# @throws ValueError when `invalid target_binding.min_target_voxels`.
def validate_target_binding(options):
    if not isinstance(options,dict):raise ValueError('target_binding must be a mapping')
    cfg=dict(options)
    required={'enabled','finger_length_m','finger_height_m','voxel_size_m','min_target_voxels','min_target_fraction'}
    if set(cfg)!=required:raise ValueError('target_binding requires all configured fields')
    if type(cfg['enabled']) is not bool:raise ValueError('target_binding.enabled must be boolean')
    for key in ('finger_length_m','finger_height_m','voxel_size_m'):
        if type(cfg[key]) not in (int,float) or not math.isfinite(cfg[key]) or not 0<cfg[key]<=.2:
            raise ValueError('invalid target_binding.'+key)
    if type(cfg['min_target_voxels']) is not int or cfg['min_target_voxels']<1:
        raise ValueError('invalid target_binding.min_target_voxels')
    fraction=cfg['min_target_fraction']
    if type(fraction) not in (int,float) or not math.isfinite(fraction) or not 0<fraction<=1:
        raise ValueError('invalid target_binding.min_target_fraction')
    return cfg



## @brief Validate and resolve the configuration switch for environmental collision checks.
# @param collision Collision configuration section used to resolve the requested checks.
# @return The computed or retained `enabled` value.
# @throws ValueError when `collision.environment_enabled must be a boolean`.
def environment_checks_enabled(collision):
    enabled = collision['environment_enabled']
    if type(enabled) is not bool:
        raise ValueError('collision.environment_enabled must be a boolean')
    return enabled

## @brief Validate and resolve the configuration switch for held-object collision checks.
# @param collision Collision configuration section used to resolve the requested checks.
# @return The computed or retained `enabled` value.
# @throws ValueError when `collision.payload_enabled must be a boolean`.
def payload_checks_enabled(collision):
    enabled = collision['payload_enabled']
    if type(enabled) is not bool:
        raise ValueError('collision.payload_enabled must be a boolean')
    return enabled

## @brief Explicit staged commissioning, never physical qualification evidence.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `test_mode`, `operator_trial`.
# @param enabled Explicit configuration/trial switch to validate before selecting the corresponding policy.
# @return The computed or retained `cfg` value.
# @throws ValueError when `operator_trial must be boolean`.
# @throws ValueError when `operator_trial requires test_mode=full`.
def apply_operator_trial(cfg, enabled):
    """Explicit staged commissioning, never physical qualification evidence."""
    if type(enabled) is not bool:raise ValueError('operator_trial must be boolean')
    if enabled and cfg['test_mode']!='full':raise ValueError('operator_trial requires test_mode=full')
    cfg['operator_trial']=enabled
    return cfg


## @brief Inspect explicit retreat-qualification configuration without treating a trial flag as physical
#   evidence.
# @param collision Collision configuration section used to resolve the requested checks.
# @return Boolean result of the stated validation predicate.
def physical_retreat_qualified(collision):
    return (collision.get('retreat_physical_clearance_validated') is True
            and isinstance(collision.get('retreat_physical_clearance_evidence'),str)
            and bool(collision['retreat_physical_clearance_evidence'].strip()))

## @brief Normalize configured self-collision link pairs and reject malformed entries.
# @param collision Collision configuration section used to resolve the requested checks.
# @param name Source, topic, operation or field identifier selecting the retained state entry.
# @return The computed or retained `result` value.
# @throws ValueError when the explicit error branch is reached.
def self_collision_pairs(collision, name):
    pairs = collision.get(name, [])
    if not isinstance(pairs, list):
        raise ValueError(name+' must be a list of link pairs')
    result = set()
    for pair in pairs:
        if (not isinstance(pair, list) or len(pair) != 2
                or any(not isinstance(link, str) or not link for link in pair)
                or pair[0] == pair[1]):
            raise ValueError('invalid '+name+' link pair')
        key = frozenset(pair)
        if key in result:
            raise ValueError('duplicate '+name+' link pair')
        result.add(key)
    return result

## @brief Resolve the explicitly excluded self-collision pairs from the shared pair parser.
# @param collision Collision configuration section used to resolve the requested checks.
# @return The result produced by `self_collision_pairs` after the preceding validation/projection steps.
def ignored_self_collision_pairs(collision):
    return self_collision_pairs(collision, 'ignored_self_collision_pairs')

## @brief Resolve link pairs permitted only under the configured zero-contact policy.
# @param collision Collision configuration section used to resolve the requested checks.
# @return The result produced by `self_collision_pairs` after the preceding validation/projection steps.
def allowed_zero_contact_pairs(collision):
    return self_collision_pairs(collision, 'allowed_zero_contact_pairs')

## @brief Generate the configured bounded joint-1 search angles in their prescribed order.
# @param search Whether this sample sequence is part of the bounded search motion.
# @return The computed or retained `[search['joint1_start_rad'] - i * search['joint1_step_rad'] for i in
#   range(entry)] + [search['joint1_min_rad'] + i * search['joint1_step_rad'] for i in range(count)]` value.
def search_angles(search):
    count=round((search['joint1_max_rad']-search['joint1_min_rad'])/search['joint1_step_rad'])+1
    entry=round((search['joint1_start_rad']-search['joint1_min_rad'])/search['joint1_step_rad'])
    return ([search['joint1_start_rad']-i*search['joint1_step_rad'] for i in range(entry)]
            +[search['joint1_min_rad']+i*search['joint1_step_rad'] for i in range(count)])

## @brief Reject invalid RRT enable flags, joint ranges, extension/shortcut budgets, seeds and optional
#   timeouts.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `get`.
# @throws ValueError when `rrt_connect.enabled must be boolean`.
# @throws ValueError when the explicit error branch is reached.
# @throws ValueError when `invalid rrt_connect.timeout_s`.
def validate_rrt_config(cfg):
    if not isinstance(cfg, dict) or type(cfg.get('enabled')) is not bool:
        raise ValueError('rrt_connect.enabled must be boolean')
    for key in ('range_rad',):
        value = cfg.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError('invalid rrt_connect.' + key)
    for key, minimum in (('max_extensions', 1), ('shortcut_checks', 0), ('seed', 0)):
        value = cfg.get(key)
        if type(value) is not int or value < minimum:
            raise ValueError('invalid rrt_connect.' + key)
    value = cfg.get('timeout_s')
    if value is not None and (type(value) not in (int, float) or not math.isfinite(value) or value <= 0):
        raise ValueError('invalid rrt_connect.timeout_s')


## @brief Load the selected YAML and validate mission, frames, planning, collision and execution settings.
# @param path Input/output file or resource path explicitly selected by the caller.
# @param workspace Workspace root used to resolve configured relative paths.
# @return The computed or retained `cfg` value.
# @throws ValueError when `invalid publisher check period/maximum age`.
# @throws ValueError when `invalid coordinator publisher check period/maximum age`.
# @throws ValueError when `local_height_filters_enabled must be boolean`.
# @throws ValueError when `invalid test_mode`.
# @throws ValueError when `invalid object_class_aliases`.
def load(path, workspace):
    cfg = yaml.safe_load(Path(path).read_text())['go2_mission']
    if __package__:
        from .compute_admission import acceptance_timeout,request_max_age
    else:
        # ROS launch also loads this file directly, outside the mission package.
        import importlib.util
        spec = importlib.util.spec_from_file_location('mission_compute_admission', Path(__file__).with_name('compute_admission.py'))
        admission = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(admission)
        acceptance_timeout = admission.acceptance_timeout
        request_max_age = admission.request_max_age
    mode=cfg.get('task_mode','grasp')
    if mode not in ('grasp','christmas'):raise ValueError('invalid task_mode')
    if mode=='christmas':
        box=cfg.get('christmas',{})
        q=box.get('scan_joints_rad')
        if not isinstance(q,list) or len(q)!=6 or any(type(v) not in (int,float) or not math.isfinite(v) for v in q):
            raise ValueError('CHRISTMAS_SCAN_POSE_REQUIRED: six measured joint angles in radians')
        margin=box.get('face_clearance_m')
        if type(margin) not in (int,float) or not math.isfinite(margin) or not .005<=margin<=.05:
            raise ValueError('CHRISTMAS_FACE_CLEARANCE_MUST_BE_5_TO_50_MM')
    acceptance_timeout(cfg)
    request_max_age(cfg)
    period=cfg['execution']['publisher_check_period_s']
    age=cfg['execution']['publisher_check_max_age_s']
    if (type(period) not in (int,float) or type(age) not in (int,float)
            or not math.isfinite(period) or not math.isfinite(age) or not 0<period<age<=.5):
        raise ValueError('invalid publisher check period/maximum age')
    period=cfg['execution']['coordinator_publisher_check_period_s']
    age=cfg['execution']['coordinator_publisher_check_max_age_s']
    if (type(period) not in (int,float) or type(age) not in (int,float)
            or not math.isfinite(period) or not math.isfinite(age) or not 0<period<age<=1.):
        raise ValueError('invalid coordinator publisher check period/maximum age')
    cfg['target_binding']=validate_target_binding(cfg['target_binding'])
    if type(cfg['local_height_filters_enabled']) is not bool:
        raise ValueError('local_height_filters_enabled must be boolean')
    if cfg['test_mode'] not in ('full','ready_observe'):
        raise ValueError('invalid test_mode')
    aliases=cfg['object_class_aliases']
    if not isinstance(aliases,list) or any(not isinstance(name,str) or not name.strip() for name in aliases):
        raise ValueError('invalid object_class_aliases')
    if cfg['version'] != 1:
        raise ValueError('unsupported mission config')
    for key, value in cfg['paths'].items():
        cfg['paths'][key] = str((Path(workspace) / value).absolute())
    if mode=='christmas':
        joints=ET.parse(cfg['paths']['arm_urdf']).getroot()
        for i,value in enumerate(q,1):
            limit=joints.find("joint[@name='joint%d']/limit"%i)
            if limit is None or not float(limit.get('lower'))<=value<=float(limit.get('upper')):
                raise ValueError('CHRISTMAS_SCAN_JOINT_OUT_OF_RANGE:'+str(i))
    deployment=yaml.safe_load(Path(cfg['paths']['deployment']).read_text())['real_deployment']
    navigation=yaml.safe_load(Path(cfg['paths']['navigation']).read_text())
    # This module is also loaded directly by launch via importlib (no package).
    for key, maximum in (('arm_r3_status_ttl_s', .50), ('nav_readiness_ttl_s', .50), ('mission_health_ttl_s', .50), ('r3_status_ttl_s', .50), ('nav_status_ttl_s', .60), ('perception_status_ttl_s', 1.50)):
        value=cfg['execution'][key]
        if type(value) not in (int,float) or not math.isfinite(value) or not 0<value<=maximum:
            raise ValueError('invalid execution.'+key)
    legs_age=cfg['frames']['leg_feedback_max_age_s']
    nav_mission_ttl=navigation['bridge']['mission_health_timeout_s']
    if (type(nav_mission_ttl) not in (int,float)
            or nav_mission_ttl!=cfg['execution']['mission_health_ttl_s']):
        raise ValueError('mission_health_ttl_s must match navigation.bridge.mission_health_timeout_s')
    if type(legs_age) not in (int,float) or not math.isfinite(legs_age) or not 0<legs_age<=.5:
        raise ValueError('invalid frames.leg_feedback_max_age_s (maximum 0.5 s)')
    arm_age=cfg['frames']['arm_feedback_max_age_s']
    if type(arm_age) not in (int,float) or not math.isfinite(arm_age) or not 0<arm_age<=.5:
        raise ValueError('invalid frames.arm_feedback_max_age_s (maximum 0.5 s)')
    cfg['limits']={'legs_age_s':legs_age,'sensor_age_s':navigation['bridge'].get('tf_timeout_s',navigation['bridge']['sensor_timeout_s']),
                   'arm_age_s':arm_age,
                   'tf_position_tolerance_m':navigation['bridge']['tf_pair_position_tolerance_m'],
                   'tf_quaternion_tolerance':navigation['bridge']['tf_pair_quaternion_tolerance']}
    # Never feed malformed limits to search/timers, even in read-only mode.
    for group in ('search', 'refinement', 'settle', 'execution'):
        for key, value in cfg[group].items():
            if group == 'refinement' and key in ('enabled','full_view_enabled'):
                if type(value) is not bool:raise ValueError('invalid refinement.enabled')
                continue
            if group == 'execution' and key in ('detection_debug_enabled','diagnostic_recording_enabled','short_journal_enabled','automatic_retreat'):
                if type(value) is not bool:raise ValueError('invalid execution.'+key)
                continue
            if group == 'execution' and key == 'arm_state_transport':
                if value not in ('yaml','typed'):
                    raise ValueError('invalid execution.arm_state_transport')
                continue
            if group == 'search' and key == 'mode':
                continue
            if value is None and (group,key) in {('search','timeout_s'),('execution','state_timeout_s'),('execution','mission_timeout_s'),('execution','navigation_timeout_s')}:
                continue
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f'invalid {group}.{key}')
            if key not in ('joint1_min_rad','joint1_start_rad') and value <= 0:
                raise ValueError(f'nonpositive {group}.{key}')
    if 'rrt_connect' in cfg['compute']:
        validate_rrt_config(cfg['compute']['rrt_connect'])
    generations=cfg['compute']['grasp_generation_count']
    if type(generations) is not int or not 1<=generations<=3:
        raise ValueError('compute.grasp_generation_count must be an integer in [1,3]')
    budget=cfg['compute'].get('grasp_generation_budget_s')
    if budget is not None and (type(budget) not in (int,float) or not math.isfinite(budget) or budget<=0):
        raise ValueError('compute.grasp_generation_budget_s must be null or finite and positive')
    nice=cfg['compute']['inference_nice']
    if type(cfg['compute']['collision_process']) is not bool:
        raise ValueError('compute.collision_process must be boolean')
    if type(nice) is not int or not 0<=nice<=19:raise ValueError('compute.inference_nice must be in [0,19]')
    if type(cfg['compute']['cpu_threads']) is not int or cfg['compute']['cpu_threads']<1:
        raise ValueError('compute.cpu_threads must be a positive integer')
    if type(cfg['compute']['grasp_full_diagnostics']) is not bool:
        raise ValueError('compute.grasp_full_diagnostics must be boolean')
    if type(cfg['compute']['grasp_debug_enabled']) is not bool:
        raise ValueError('compute.grasp_debug_enabled must be boolean')
    startup=cfg['startup']
    if type(startup['camera_probe_frames']) is not int or startup['camera_probe_frames']<1:
        raise ValueError('startup.camera_probe_frames must be positive integer')
    for key in ('camera_probe_timeout_s','camera_stop_timeout_s','model_timeout_s','shutdown_timeout_s'):
        if type(startup[key]) not in (int,float) or not math.isfinite(startup[key]) or startup[key]<=0:
            raise ValueError('invalid startup.'+key)
    scan = cfg['search']
    mode = scan.get('mode', 'stop_and_observe')
    if mode == 'continuous':
        raise ValueError('search.mode continuous is reserved but not implemented; use stop_and_observe')
    if mode != 'stop_and_observe':
        raise ValueError('invalid search.mode')
    if scan['joint1_min_rad'] >= scan['joint1_max_rad'] or type(scan['max_attempts']) is not int:
        raise ValueError('invalid bounded scan')
    intervals = (scan['joint1_max_rad']-scan['joint1_min_rad'])/scan['joint1_step_rad']
    entry=(scan['joint1_start_rad']-scan['joint1_min_rad'])/scan['joint1_step_rad']
    if (not math.isclose(intervals,round(intervals),abs_tol=1e-9)
            or not math.isclose(entry,round(entry),abs_tol=1e-9)
            or len(search_angles(scan))!=scan['max_attempts']):
        raise ValueError('scan limits/step/attempts disagree')
    if not scan['joint1_min_rad']<=scan['joint1_start_rad']<=scan['joint1_max_rad']:
        raise ValueError('search start outside sweep bounds')
    for path in ('arm_urdf', 'full_urdf'):
        limit = ET.parse(cfg['paths'][path]).getroot().find("joint[@name='joint1']/limit")
        if limit is None or not (float(limit.get('lower')) <= scan['joint1_min_rad']
                                 < scan['joint1_max_rad'] <= float(limit.get('upper'))):
            raise ValueError('search exceeds joint1 limits in '+path)
    observations=scan['observations'];confirmations=scan.get('confirmation_frames',observations)
    if (type(observations) is not int or type(confirmations) is not int
            or not 1<=confirmations<=observations<=5):
        raise ValueError('search requires 1 <= confirmation_frames <= observations <= 5')
    if cfg['refinement']['full_view_enabled']:
        for key,maximum in (('frame_margin_fraction',.24),):
            value=cfg['refinement'].get(key)
            if type(value) not in (int,float) or not math.isfinite(value) or not 0<value<=maximum:
                raise ValueError('invalid refinement.'+key)
    if not 3 <= cfg['refinement']['fresh_frames'] <= 5:
        raise ValueError('refinement requires 3-5 fresh frames')
    if cfg['settle']['min_stable_s'] < 5 or cfg['settle']['timeout_s'] <= cfg['settle']['min_stable_s']:
        raise ValueError('settle requires >=5 seconds and a longer finite timeout')
    for key in ('max_state_skew_s', 'continuity_translation_m', 'continuity_rotation_rad'):
        value=cfg['frames'][key]
        if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
            raise ValueError('invalid frames.'+key)
    if cfg['frames']['max_state_skew_s']>.05:
        raise ValueError('frames.max_state_skew_s exceeds live/clock limit 0.05')
    for key,maximum in (('camera_body_window_s',.2),('camera_body_translation_m',.015),
            ('camera_body_rotation_rad',math.radians(2)),('camera_joint_skew_s',.15)):
        if key in cfg['frames']:
            value=cfg['frames'][key]
            if type(value) not in (int,float) or not math.isfinite(value) or not 0<value<=maximum:
                raise ValueError('invalid frames.'+key)
    bracket_keys=('camera_body_window_s','camera_body_translation_m','camera_body_rotation_rad')
    if any(k in cfg['frames'] for k in bracket_keys) and not all(k in cfg['frames'] for k in bracket_keys):
        raise ValueError('incomplete camera body bracket configuration')
    for key in ('odometry_buffer_size','tf_lookup_attempts_per_tick'):
        if type(cfg['frames'][key]) is not int or cfg['frames'][key]<1:
            raise ValueError('invalid frames.'+key)
    size=cfg['frames']['scene_pair_batch_size']
    budget=cfg['frames']['scene_pair_batch_budget_s']
    if (type(size) is not int or not 1<=size<=32 or type(budget) not in (int,float)
            or not math.isfinite(budget) or not 0<budget<=.05):
        raise ValueError('invalid frames scene pair batch')
    history=cfg['frames']['odometry_history_s']
    depth=cfg['frames']['arm_history_depth']
    if type(depth) is not int or not 1<=depth<=400:
        raise ValueError('frames.arm_history_depth must be in [1,400]')
    arm_tolerance=cfg['collision']['arm_joint_measurement_tolerance_rad']
    if type(arm_tolerance) not in (int,float) or not math.isfinite(arm_tolerance) or not 0<=arm_tolerance<=math.radians(2)+1e-12:
        raise ValueError('invalid collision.arm_joint_measurement_tolerance_rad')
    grip_tolerance=cfg['collision']['gripper_closed_measurement_tolerance_rad']
    if type(grip_tolerance) not in (int,float) or not math.isfinite(grip_tolerance) or not 0<=grip_tolerance<=math.radians(5)+1e-12:
        raise ValueError('invalid collision.gripper_closed_measurement_tolerance_rad')
    if type(cfg['collision']['retreat_physical_clearance_validated']) is not bool:
        raise ValueError('collision.retreat_physical_clearance_validated must be boolean')
    if not isinstance(cfg['collision']['retreat_physical_clearance_evidence'],str):
        raise ValueError('collision.retreat_physical_clearance_evidence must be string')
    for section,key in (('execution','state_timeout_s'),('execution','mission_timeout_s'),
                        ('execution','navigation_timeout_s'),('search','timeout_s'),('collision','check_timeout_s')):
        value=cfg[section][key]
        if value is not None and (type(value) not in (int,float) or not math.isfinite(value) or value<=0):
            raise ValueError('invalid optional timeout '+section+'.'+key)
    state_timeout=cfg['execution']['state_timeout_s']
    result_ttl=cfg['execution']['detection_result_ttl_s']
    if type(result_ttl) not in (int,float) or not math.isfinite(result_ttl) or result_ttl<=0:
        raise ValueError('invalid execution.detection_result_ttl_s')
    recovery=cfg['execution']['observation_recovery_timeout_s']
    retry=cfg['execution']['observation_retry_delay_s']
    if not 0<retry<recovery or (state_timeout is not None and recovery>state_timeout):
        raise ValueError('observation recovery must be bounded by state_timeout_s')
    candidates=cfg['execution']['camera_admission_candidates']
    if type(candidates) is not int or not 1<=candidates<=8:
        raise ValueError('execution.camera_admission_candidates must be in [1,8]')
    attempts=cfg['execution']['camera_admission_attempts']
    if type(attempts) is not int or not 1<=attempts<=10:
        raise ValueError('execution.camera_admission_attempts must be in [1,10]')
    if cfg['frames']['leg_state_transport'] not in ('raw','native_batch'):
        raise ValueError('frames.leg_state_transport must be raw/native_batch')
    for key,default,upper in [('leg_collector_period_ms',20,100),('leg_collector_capacity',512,1000)]:
        value=cfg['frames'].get(key,default)
        if type(value) is not int or not 1<=value<=upper:raise ValueError('Invalid frames.'+key)
    depth=cfg['frames']['scene_receive_depth']
    if type(depth) is not int or not 1<=depth<=400:
        raise ValueError('frames.scene_receive_depth must be in [1,400]')
    if type(cfg['frames']['tf_index_enabled']) is not bool:
        raise ValueError('frames.tf_index_enabled must be boolean')
    if type(history) not in (int,float) or not math.isfinite(history) or history<cfg['limits']['sensor_age_s']:
        raise ValueError('frames.odometry_history_s must cover sensor_age_s')
    margin = cfg['collision']['margin_m']
    environment_checks_enabled(cfg['collision'])
    payload_checks_enabled(cfg['collision'])
    verification=cfg['grasp_verification']
    if type(verification.get('max_attempts',2)) is not int or verification.get('max_attempts',2)!=2:
        raise ValueError('grasp_verification.max_attempts must be 2')
    if verification.get('mode') not in ('stub','torque_width'):raise ValueError('unsupported grasp_verification.mode')
    control=cfg['gripper_torque_control']
    if control.get('mode')!='measured_contact':raise ValueError('unsupported gripper_torque_control.mode')
    for key in ('kp','kd','close_speed_rad_s','contact_torque_nm','hold_gain_rad_s_per_nm','hold_deadband_nm','max_target_lead_rad'):
        v=control.get(key)
        if type(v) not in (int,float) or not math.isfinite(v) or v<=0:raise ValueError('invalid gripper_torque_control.'+key)
    if control['hold_deadband_nm']>=control['contact_torque_nm']:raise ValueError('invalid gripper hold deadband')
    a=cfg['grasp_assessment']
    if verification.get('mode')=='torque_width':
        for key in ('contact_torque_nm','min_grasp_width_m','confirmation_duration_s'):
            v=a.get(key)
            if type(v) not in (int,float) or not math.isfinite(v) or v<=0:raise ValueError('invalid grasp_assessment.'+key)
    duration=verification.get('close_duration_s')
    if type(duration) not in (int,float) or not math.isfinite(duration) or duration<=0 or (state_timeout is not None and duration>=state_timeout):
        raise ValueError('invalid grasp_verification.close_duration_s')
    if type(cfg['collision']['broadphase_enabled']) is not bool:
        raise ValueError('collision.broadphase_enabled must be a boolean')
    for key,default in (('broadphase_padding_m',1e-9),):
        value=cfg['collision'].get(key,default)
        if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
            raise ValueError('invalid collision.'+key)
    if type(margin) not in (int, float) or not math.isfinite(margin) or margin <= 0:
        raise ValueError('collision margin must be a finite positive distance in metres')
    if ignored_self_collision_pairs(cfg['collision']) & allowed_zero_contact_pairs(cfg['collision']):
        raise ValueError('conflicting self-collision pair rules')
    if (not math.isfinite(cfg['collision']['sample_max_joint_step_rad'])
            or cfg['collision']['sample_max_joint_step_rad']<=0
            or (state_timeout is not None and cfg['execution']['max_plan_duration_s']>state_timeout)):
        raise ValueError('invalid collision sampling/owner duration cap')
    return cfg

## @brief Collect configuration conditions that block physical mission admission.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `collision`, `test_mode`, `get`, `execution`, `frames`, `paths`.
# @return The computed or retained `result` value.
def blockers(cfg):
    environment = environment_checks_enabled(cfg['collision'])
    result = []
    if cfg.get('task_mode') != 'christmas' and cfg['test_mode']=='full' and not physical_retreat_qualified(cfg['collision']) and cfg.get('operator_trial') is not True and cfg['execution'].get('automatic_retreat') is not True:
        result.append('physical_retreat_clearance_unqualified')
    if cfg['frames']['vehicle_to_mount'] is None:
        result.append('vehicle_to_mount_missing')
    for key in (('floor_z_in_map_m',) if environment else ()) + (('payload_box_m', 'payload_tcp_xyz_m') if payload_checks_enabled(cfg['collision']) else ()):
        if cfg['collision'][key] is None:
            result.append(key + '_missing')
    for name in ('grasp_root', 'grasp_config', 'sdk_config', 'deployment', 'arm_urdf',
                 'full_urdf', 'description_root', 'hand_eye', 'python', 'graspnet_root'):
        if not Path(cfg['paths'][name]).exists():
            result.append('missing_' + name)
    if environment and not cfg['collision'].get('scene_revision'):result.append('scene_revision_missing')
    return result
