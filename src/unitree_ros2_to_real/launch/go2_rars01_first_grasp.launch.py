## @file go2_rars01_first_grasp.launch.py
# @brief One launch; default is inspection only (no owners, sensors or motor commands).
"""One launch; default is inspection only (no owners, sensors or motor commands)."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import time
import importlib.util
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, LogInfo
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory, get_package_prefix

## @brief Resolve deployment settings and release the selected physical/inspection launch only through
#   verified preload completion.
# @param context Measured planning context or launch context consumed by this adapter.
# @return Ordered list of `*cpu_status`, `*monitors`, `*collectors`, `coordinator`, `perception`. Ordered
#   list of `*cpu_status`, `*monitors`, `RegisterEventHandler(OnProcessIO(target_action=perception,
#   on_stdout=on_preload_output))`, `perception`.
# @throws ValueError when `explicit true/false required`.
# @throws ValueError when `invalid test_mode`.
# @throws ValueError when `operator_trial must be true/false`.
# @throws RuntimeError when the explicit error branch is reached.
# @throws ValueError when `architecture_monitor must be true/false`.
def _launch(context):
    get=lambda key:LaunchConfiguration(key).perform(context)
    workspace = Path(get('workspace')).expanduser().resolve()
    mission_path = get('mission_config_path')
    if not mission_path:
        mission_path = subprocess.check_output(
            ['/usr/bin/python3', str(workspace / 'tools/environment/deployment.py'),
             '--root', str(workspace), 'render'], text=True).strip()
    share=Path(get_package_share_directory('unitree_legged_real'))
    spec=importlib.util.spec_from_file_location('mission_config',Path(get_package_prefix('unitree_legged_real'))/'lib/unitree_legged_real/mission/config.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    cfg=module.load(mission_path,workspace)
    if get('physical') not in ('true','false') or get('start_arm_owner') not in ('true','false'):raise ValueError('explicit true/false required')
    mode=get('test_mode')
    if mode not in ('','full','ready_observe'):raise ValueError('invalid test_mode')
    if mode:cfg['test_mode']=mode
    trial=LaunchConfiguration('operator_trial',default='false').perform(context)
    if trial not in ('true','false'):raise ValueError('operator_trial must be true/false')
    module.apply_operator_trial(cfg,trial=='true')
    physical=get('physical')=='true'
    failures=module.blockers(cfg)
    if physical and (not cfg['physical_enabled'] or failures):
        raise RuntimeError('PHYSICAL_NOT_READY: '+', '.join(failures+([] if cfg['physical_enabled'] else ['mission_physical_disabled'])))
    monitor_enabled=LaunchConfiguration('architecture_monitor',default='false').perform(context)
    if monitor_enabled not in ('true','false'):raise ValueError('architecture_monitor must be true/false')
    monitor_path=LaunchConfiguration('monitor_jsonl',default='').perform(context)
    if not monitor_path:monitor_path=str(Path(os.environ.get('SIM2REAL_RUNTIME_DIR',str(workspace/'.local/state')))/'architecture_monitor'/('snapshots_'+str(time.time_ns())+'.jsonl'))
    monitors=[Node(package='unitree_legged_real',executable='architecture_monitor.py',
                   arguments=['--jsonl',monitor_path],output='screen')] if monitor_enabled=='true' else []
    params=dict(mission_config_path=mission_path,workspace=str(workspace),physical=physical,test_mode=mode,operator_trial=trial=='true',
                arm_state_transport=cfg['execution'].get('arm_state_transport','yaml'))
    python = cfg['paths']['python']
    perception_prefix = shlex.quote(python)
    relay_prefix = None
    cpu_status = []
    cpu = LaunchConfiguration('sensor_relay_cpu', default='').perform(context)
    if cpu:
        if not cpu.isascii() or not cpu.isdecimal():
            raise ValueError('sensor_relay_cpu must be a nonnegative CPU number')
        relay_cpu = int(cpu)
        allowed = os.sched_getaffinity(0)
        if relay_cpu not in allowed or len(allowed) < 2:
            raise ValueError(f'sensor_relay_cpu={relay_cpu} requires at least one other available CPU; allowed: {sorted(allowed)}')
        taskset = shutil.which('taskset')
        if taskset is None:
            raise RuntimeError('sensor_relay_cpu requires taskset')
        perception_cpus = ','.join(str(core) for core in sorted(allowed - {relay_cpu}))
        relay_prefix = shlex.join([taskset, '--cpu-list', str(relay_cpu)])
        perception_prefix = shlex.join([taskset, '--cpu-list', perception_cpus, python])
        cpu_status = [LogInfo(msg=f'Mission CPU affinity: sensor relay={relay_cpu}, perception={perception_cpus}')]
    coordinator=Node(package='unitree_legged_real',executable='grasp_mission.py',parameters=[params],output='screen')
    perception=Node(package='unitree_legged_real',executable='grasp_perception.py',prefix=perception_prefix,parameters=[params],output='screen',additional_env=dict(PYTHONUNBUFFERED='1',**{key:str(cfg['compute']['cpu_threads']) for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS')}))
    collectors=[]
    if cfg['frames'].get('leg_state_transport','raw')=='native_batch':
        collectors=[Node(package='unitree_legged_real',executable='scene_leg_collector',parameters=[dict(
            publish_period_ms=cfg['frames']['leg_collector_period_ms'],pending_capacity=cfg['frames']['leg_collector_capacity'])],output='screen')]
    if not physical:return [*cpu_status,*monitors,*collectors,coordinator,perception]
    actions=[*collectors,coordinator]
    # No second arm SDK client. Reusing an already-running owner is allowed only
    # if it reports the mission-capable contract (checked before R3 takeover).
    if get('start_arm_owner')=='true':
        owner=cfg['owner']
        actions.append(Node(package='unitree_legged_real',executable='rars_r3_owner',parameters=[dict(
            mission_config_path=mission_path,workspace=str(workspace),test_mode=mode,operator_trial=trial=='true',
            sdk_config_path=cfg['paths']['sdk_config'],config_path=cfg['paths']['deployment'],
            read_only=False,connect_serial=True,device_path=owner['device_path'],
            fast_state_enabled=cfg['execution'].get('arm_state_transport','yaml')=='typed',
            lock_directory=str(workspace/owner['lock_directory']),
            journal_path=str(workspace/owner['journal_path']))],output='screen'))
    nav_share=Path(get_package_share_directory('go2_navigation_bridge'))
    navigation = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav_share/'launch/real_navigation.launch.py')),
        launch_arguments=dict(stage='far',rviz='false',observe_only='false',profile_path=cfg['paths']['navigation']).items())
    if relay_prefix is not None:
        # Scope the prefix to the relay within NAV.
        navigation = GroupAction([navigation], launch_configurations={
            'launch-prefix': relay_prefix, 'launch-prefix-filter': r'^transform_everything$'})
    actions.append(navigation)
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/go2_rars01_r3_commissioning.launch.py')),
        launch_arguments=dict(operation_profile='christmas' if cfg.get('task_mode') == 'christmas' else 'full_navigation_mission',config_path=cfg['paths']['deployment'],
            arm_state_transport=cfg['execution'].get('arm_state_transport','yaml'),navigation_state_transport='typed',
            model_path=os.environ.get('SIM2REAL_POLICY_FILE',str(workspace/'weights/policy_3.pt')),network_interface=get('network_interface'),controlled_stop_lie_down_trial=LaunchConfiguration('controlled_stop_lie_down_trial',default='').perform(context)).items()))
    actions.append(Node(package='robot_state_publisher',executable='robot_state_publisher',name='rars01_state_publisher',
        parameters=[dict(robot_description=Path(cfg['paths']['arm_description']).read_text())],
        remappings=[('/joint_states','/rars01/joint_states')],output='screen'))
    mount=cfg['frames']['vehicle_to_mount']
    actions.append(Node(package='tf2_ros',executable='static_transform_publisher',name='rars01_vehicle_mount',arguments=[
        '--frame-id',cfg['frames']['navigation'],'--child-frame-id','arm_mount_link',
        *[value for key,number in zip(('--x','--y','--z','--roll','--pitch','--yaw'),mount['xyz_m']+mount['rpy_rad']) for value in (key,str(number))]]))
    import numpy as np
    from scipy.spatial.transform import Rotation
    matrix=np.load(cfg['paths']['hand_eye'],allow_pickle=False)['T_result']
    quaternion=Rotation.from_matrix(matrix[:3,:3]).as_quat()
    actions.append(Node(package='tf2_ros',executable='static_transform_publisher',name='rars01_eye_in_hand',arguments=[
        '--frame-id',cfg['frames']['tcp'],'--child-frame-id',cfg['frames']['optical'],
        *[value for key,number in zip(('--x','--y','--z','--qx','--qy','--qz','--qw'),list(matrix[:3,3])+list(quaternion)) for value in (key,str(number))]]))
    # Heavy preload precedes NAV/owner startup. Completion only starts their
    # processes; their existing live readiness and operator takeover still gate motion.
    startup_spec=importlib.util.spec_from_file_location('mission_startup',Path(get_package_prefix('unitree_legged_real'))/'lib/unitree_legged_real/mission/startup.py')
    startup=importlib.util.module_from_spec(startup_spec);startup_spec.loader.exec_module(startup)
    release=startup.StartupRelease()
    ## @brief Consume preload stdout and release dependent launch actions only after the verified completion
    #   marker.
    # @param event Observed event or retained journal-event identifier.
    # @return Ordered list of `LogInfo(msg='Preload checks passed; starting NAV and controllers. Camera
    #   standby.')`, `*actions`. Ordered list of zero entries.
    def on_preload_output(event):
        if release.feed(event.text):
            return [LogInfo(msg='Preload checks passed; starting NAV and controllers. Camera standby.'),*actions]
        return []
    return [*cpu_status,*monitors,RegisterEventHandler(OnProcessIO(target_action=perception,on_stdout=on_preload_output)),perception]

## @brief Build the configured ROS launch description without executing it in this function.
# @return The result produced by `LaunchDescription` after the preceding validation/projection steps.
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('workspace',default_value=os.environ.get('SIM2REAL_WORKSPACE',str(Path.home()/'go2_diploma/sim2real'))),
        DeclareLaunchArgument('mission_config_path',default_value='',
                              description='Explicit mission YAML; empty renders the selected workspace deployment'),
        DeclareLaunchArgument('physical',default_value='false'),
        DeclareLaunchArgument('test_mode',default_value='',description='full or ready_observe diagnostic; empty uses YAML'),
        DeclareLaunchArgument('operator_trial',default_value='false',
                              description='Request manual retreat approval for full mode only when execution.automatic_retreat=false. The planned speed is unchanged.'),
        DeclareLaunchArgument('controlled_stop_lie_down_trial',default_value='',description='Existing R3 commissioning descent override; empty uses profile, never validation'),
        DeclareLaunchArgument('architecture_monitor',default_value='false',description='Read-only transition events and complete received-status journal; disabled for timing tests'),
        DeclareLaunchArgument('monitor_jsonl',default_value='',description='Snapshot JSONL path; empty creates a session file under the configured state directory'),
        DeclareLaunchArgument('sensor_relay_cpu', default_value=os.environ.get('SIM2REAL_SENSOR_RELAY_CPU', ''),
                              description='Optional sensor relay CPU number; empty inherits the normal affinity'),
        DeclareLaunchArgument('start_arm_owner',default_value='true'),
        DeclareLaunchArgument('network_interface',default_value=os.environ.get('SIM2REAL_NETWORK_INTERFACE','enP8p1s0')),
        OpaqueFunction(function=_launch)])
