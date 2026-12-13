#!/usr/bin/env python3
## @file staged_startup_test.py
# @brief Offline startup/cache/camera lifecycle regressions; no ROS or hardware.
"""Offline startup/cache/camera lifecycle regressions; no ROS or hardware."""
import copy
from pathlib import Path
from deployment_test_config import mission_config_path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch, Mock
import numpy as np
SCRIPTS=Path(__file__).resolve().parents[1]/'scripts'
sys.path.insert(0,str(SCRIPTS))
from mission.startup import StartupRelease,MARKER,verified
from mission.solid import MeshSolid
from mission.planning import Planning, CameraPump

## @brief Expose a closed tetrahedron mesh for transport-free collision-backend startup checks.
class Shape:
    num_tris=4
    ## @brief Compute vertices using `np.array` and the supplied data.
    # @return The result produced by `np.array` after the preceding validation/projection steps.
    def vertices(self):return np.array([[0,0,0],[1,0,0],[0,1,0],[0,0,1.]])
    ## @brief Return the selected oriented tetrahedron face for the synthetic closed-mesh fixture.
    # @param i Synthetic i used to exercise this fixture specified acceptance/rejection branch.
    # @return Three vertex indices of one outward-oriented tetrahedron face.
    def tri_indices(self,i):return [(0,2,1),(0,1,3),(0,3,2),(1,2,3)][i]

## @brief Simulate camera open/close/acquisition state for startup, standby and bounded shutdown checks.
class Camera:
    ## @brief Build isolated Camera test state for `K`, `closed`, `last_frame_timing`, `reads`.
    def __init__(self):
        self.K=np.eye(3);self.closed=False;self.last_frame_timing=None;self.reads=0
    ## @brief Record open state in `self.closed`.
    def open(self):self.closed=False
    ## @brief Release the resources owned by this component and stop its background work.
    def close(self):self.closed=True
    ## @brief Simulate an open 4x4 RGB-D camera acquisition with a short delay and a fresh system-clock
    #   source stamp.
    # @return Pair of zero-filled RGB uint8 and depth uint16 arrays with 4x4 image shape.
    def get_frame(self):
        assert not self.closed
        time.sleep(.003);self.reads+=1
        stamp=time.time_ns()
        self.last_frame_timing={'color_system_ns':stamp,'depth_system_ns':stamp,'color_global_ns':stamp,'depth_global_ns':stamp}
        return np.zeros((4,4,3),dtype=np.uint8),np.zeros((4,4),dtype=np.uint16)

## @brief Check staged startup contracts, including planning worker creates camera lifecycle before lowering
#   priority, camera stop waits for in progress probe and leaves no open camera, controlled stop closes only
#   task inference and keeps geometry.
class StartupTests(unittest.TestCase):
    ## @brief Verify that planning worker creates camera lifecycle before lowering priority.
    def test_planning_worker_creates_camera_lifecycle_before_lowering_priority(self):
        import threading
        from grasp_perception import Perception
        from mission.compute_scheduling import inference_thread_status
        baseline=inference_thread_status();seen={}
        node=SimpleNamespace(cfg={'compute':{'inference_nice':min(19,baseline['nice']+5)}},
            backend=None,startup_checks={},get_logger=lambda:Mock())
        ## @brief Supply the synthetic backend behavior used by this regression fixture; delegates to
        #   `lifecycle.call`.
        # @param cfg Synthetic configuration mapping selecting the fixture scenario.
        # @param kwargs Additional named values forwarded unchanged or attached to the diagnostic record.
        # @throws RuntimeError when `synthetic initialization failure`.
        def backend(cfg,**kwargs):
            lifecycle=kwargs['camera_lifecycle'];seen['lifecycle']=lifecycle
            seen['camera']=lifecycle.call(inference_thread_status)
            seen['planner']=inference_thread_status()
            raise RuntimeError('synthetic initialization failure')
        with patch('mission.planning.Planning',side_effect=backend):
            worker=threading.Thread(target=lambda:Perception.work(node))
            worker.start();worker.join(5)
        self.assertFalse(worker.is_alive())
        self.assertEqual(seen['camera']['nice'],baseline['nice'])
        self.assertEqual(seen['planner']['nice'],min(19,baseline['nice']+5))
        self.assertIn('synthetic initialization failure',node.reason)
        with self.assertRaises(RuntimeError):seen['lifecycle'].call(lambda:None)

    ## @brief Verify that camera stop waits for in progress probe and leaves no open camera.
    # @throws errors[0] when the explicit error branch is reached.
    def test_camera_stop_waits_for_in_progress_probe_and_leaves_no_open_camera(self):
        import threading
        from mission.camera_lifecycle import CameraLifecycle
        p=Planning.__new__(Planning)
        p.cfg={'startup':{'camera_probe_frames':1,'camera_probe_timeout_s':2.,'camera_stop_timeout_s':1.,
                         'camera_frame_wait_timeout_s':1.,'camera_ipc_poll_s':.02},'execution':{'camera_max_age_s':2.}}
        p.grasp={'camera':{'fps':30,'processing_mode':'continuous'}}
        p.camera=None;p.camera_mode='standby';p.camera_error='';p.startup_checks={}
        p.camera_lifecycle=CameraLifecycle()
        entered=threading.Event();release=threading.Event();closed=threading.Event();errors=[]
        camera=Camera()
        ## @brief Hold camera construction at the explicit test barrier until released, then return the
        #   shared fake camera.
        # @param args Additional positional values forwarded to the existing callable or retained by this
        #   fixture.
        # @param kwargs Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return The shared synthetic camera after the construction barrier is released.
        # @throws RuntimeError when `test did not release probe`.
        def make_camera(*args,**kwargs):
            entered.set()
            if not release.wait(2):raise RuntimeError('test did not release probe')
            return camera
        ## @brief Supply the synthetic start behavior used by this regression fixture; delegates to
        #   `p.resume_camera`.
        def start():
            try:p.resume_camera()
            except BaseException as error:errors.append(error)
        ## @brief Supply the synthetic stop behavior used by this regression fixture; delegates to
        #   `p.pause_camera`.
        def stop():
            try:p.pause_camera();closed.set()
            except BaseException as error:errors.append(error)
        starter=threading.Thread(target=start);stopper=threading.Thread(target=stop)
        try:
            with patch('mission.camera_process.CameraProcess',side_effect=make_camera):
                starter.start();self.assertTrue(entered.wait(2))
                stopper.start();self.assertFalse(closed.wait(.03))
                release.set();starter.join(3);stopper.join(3)
            self.assertFalse(starter.is_alive());self.assertFalse(stopper.is_alive())
            if errors:raise errors[0]
            self.assertTrue(camera.closed);self.assertIsNone(p.camera)
            self.assertEqual(p.camera_mode,'standby')
        finally:
            release.set();starter.join(3)
            if stopper.ident is not None:stopper.join(3)
            p.camera_lifecycle.close()

    ## @brief Verify that controlled stop closes only task inference and keeps geometry.
    def test_controlled_stop_closes_only_task_inference_and_keeps_geometry(self):
        from unittest.mock import Mock
        p=Planning.__new__(Planning);p._closed=False
        p.worker=SimpleNamespace(close=Mock(),is_alive=lambda:False)
        p.camera=SimpleNamespace(close=Mock());camera=p.camera
        p.camera_mode='active';p.yolo_worker=SimpleNamespace(close=lambda force:None);p.last_detection=object()
        p.startup_checks=dict.fromkeys(('geometry','yolo','graspnet','camera'),True)
        p.stop_task_perception()
        p.worker.close.assert_called_once_with(force=True);camera.close.assert_called_once()
        self.assertIsNone(p.camera);self.assertTrue(p.sensors_ready())
        p.startup_checks['geometry']=False;self.assertFalse(p.sensors_ready())

    ## @brief Supply the synthetic perception mock behavior used by this regression fixture; delegates to
    #   `Perception.__new__`.
    # @return The computed or retained `node` value.
    def perception_mock(self):
        from grasp_perception import Perception
        from unittest.mock import Mock
        import queue,threading
        node=Perception.__new__(Perception)
        node.cfg={'execution':{'heartbeat_ttl_s':.25,'compute_acceptance_timeout_s':2.,'compute_request_max_age_s':1.}}
        node.controlled_stop=False;node.vision_cancel_complete=False;node.vision_reloading=False
        node.r3_output_stopped=True;node.r3_phase='';node.r3_state='';node.last_r3_stamp=0;node.cancel_thread=None
        node.backend=SimpleNamespace(collision=SimpleNamespace(work_deadline_ns=None),stop_task_perception=Mock(),
            startup_checks=dict.fromkeys(('geometry','yolo','graspnet','camera'),True),_preload_perception=Mock())
        node.busy=False;node.stop_event=threading.Event();node.last_request=0;node.request_session=''
        from mission.compute_cancel import ComputeCancellation
        node.compute_cancel=ComputeCancellation()
        node.jobs=queue.Queue(1);node.completed=queue.Queue(1);node.receipts=Mock();node.short_journal=None
        from mission.publisher_cache import EndpointCache
        node.publisher_cache=EndpointCache(('/go2/mission/status','/go2/locomotion_status','/state_estimation'),.5)
        node.lock=threading.Lock();node.odom_owner_gid=None
        node.body_source=SimpleNamespace(provider=SimpleNamespace(last=None,fault=''))
        node.get_publishers_info_by_topic=Mock(return_value=[SimpleNamespace(endpoint_gid=b'fixture-owner')])
        node.refresh_publisher_cache()
        node.count_publishers=Mock(return_value=1);node.get_logger=Mock(return_value=Mock())
        return node

    ## @brief Verify that camera starts in worker during checked scan motion and closes on cancel.
    def test_camera_starts_in_worker_during_checked_scan_motion_and_closes_on_cancel(self):
        import json
        n=self.perception_mock();n.camera_intent_stamp=0;n.camera_wanted=False
        n.backend.camera_mode='standby'
        ## @brief Record start state in `n.backend.camera_mode`.
        def start():n.backend.camera_mode='active'
        ## @brief Record stop state in `n.backend.camera_mode`.
        def stop():n.backend.camera_mode='standby'
        from unittest.mock import Mock
        n.backend.resume_camera=Mock(side_effect=start)
        n.backend.pause_camera=Mock(side_effect=stop)
        ## @brief Project the currently retained state and diagnostic counters without performing a new
        #   measurement.
        # @param state Measured or synthetic component state supplied to the stated validation/projection
        #   path.
        # @param pending Current pending operation identity and dispatch state.
        def status(state,pending=None):
            n.mission_status(SimpleNamespace(data=json.dumps(dict(
                session_id='test',observed_ns=time.monotonic_ns(),state=state,pending=pending))))
        status('BASE_SETTLE')
        n.service_camera_intent()
        status('ARM_SCAN_POSE',dict(kind='compute',operation='scan_pose'))
        n.service_camera_intent()
        n.backend.resume_camera.assert_not_called()
        status('ARM_SCAN_POSE',dict(kind='motion',operation='scan_pose'))
        n.backend.resume_camera.assert_not_called() # Callback never opens camera.
        n.service_camera_intent()
        n.backend.resume_camera.assert_called_once()
        status('ARM_SEARCH');n.service_camera_intent()
        n.backend.resume_camera.assert_called_once()
        n.camera_intent_stamp=time.monotonic_ns()-int(1e9)
        n.service_camera_intent()
        n.backend.pause_camera.assert_not_called() # Do not cycle hardware on a late heartbeat.
        status('BLOCKED');n.service_camera_intent()
        n.backend.pause_camera.assert_called_once()
        status('ARM_SCAN_POSE',dict(kind='motion',operation='scan_pose'));n.service_camera_intent()
        self.assertEqual(n.backend.resume_camera.call_count,2)
        status('RETURN_HOME');n.service_camera_intent()
        self.assertEqual(n.backend.pause_camera.call_count,2)

    ## @brief Verify that perception x stale status and home permissions.
    def test_perception_x_stale_status_and_home_permissions(self):
        import json
        n=self.perception_mock()
        ## @brief Project the currently retained state and diagnostic counters without performing a new
        #   measurement.
        # @param state Measured or synthetic component state supplied to the stated validation/projection
        #   path.
        # @param phase Current controller/mission phase used to interpret diagnostics or admission.
        # @param stamp Original source timestamp retained by the surrounding adapter.
        def status(state,phase,stamp):
            n.r3_status(SimpleNamespace(data=json.dumps(dict(state=state,phase=phase,observed_ns=stamp))))
        status('CONTROLLED_STOP','ARM_RETURN_HOME',time.monotonic_ns()-int(1e9))
        self.assertFalse(n.controlled_stop);n.backend.stop_task_perception.assert_not_called()
        n.busy=True;status('CONTROLLED_STOP','ARM_RETURN_HOME',time.monotonic_ns());n.cancel_thread.join(1.)
        self.assertTrue(n.vision_cancel_complete);self.assertTrue(n.controlled_stop)
        self.assertEqual(n.backend.collision.cancel_reason,'CONTROLLED_STOP');self.assertIsNone(n.backend.collision.work_deadline_ns);n.backend.stop_task_perception.assert_called_once()
        n.busy=False
        ## @brief Supply the synthetic request behavior used by this regression fixture; delegates to
        #   `n.request`.
        # @param i I supplied to `n.request` and `json.dumps` by this helper.
        # @param operation Named compute or motion operation within the current mission phase.
        def request(i,operation):
            n.request(SimpleNamespace(data=json.dumps(dict(id=i,operation=operation,session_id='session',navigation_session_id='nav',owner_session_id='arm',goal_revision=1,observed_ns=time.monotonic_ns()))))
        request(1,'detect');self.assertTrue(n.jobs.empty())
        request(2,'home');self.assertEqual(n.jobs.get_nowait()['operation'],'home');n.busy=False
        status('CONTROLLED_STOP','PD_CAPTURE',time.monotonic_ns());request(3,'home');self.assertTrue(n.jobs.empty())
        # B never starts model reload, and duplicate/stale status never repeats cancel.
        status('EMERGENCY_FAULT','FAULT',time.monotonic_ns());n.resume_task_perception();n.backend._preload_perception.assert_not_called()
        n.backend.stop_task_perception.assert_called_once()

    ## @brief Verify that perception repreload only after output stop and new fault wins.
    def test_perception_repreload_only_after_output_stop_and_new_fault_wins(self):
        n=self.perception_mock();n.controlled_stop=n.vision_cancel_complete=True
        n.request_session='retired';n.last_request=12
        n.r3_state='SYSTEM_HOLD';n.last_r3_stamp=time.monotonic_ns()
        n.backend._preload_perception.side_effect=lambda report:n.backend.startup_checks.update(dict.fromkeys(('yolo','graspnet','camera'),True))
        n.resume_task_perception();n.backend._preload_perception.assert_called_once()
        self.assertFalse(n.controlled_stop);self.assertFalse(n.vision_reloading);self.assertEqual(n.request_session,'')
        n=self.perception_mock();n.controlled_stop=n.vision_cancel_complete=True
        n.r3_state='SYSTEM_HOLD';n.last_r3_stamp=time.monotonic_ns()-int(1e9)
        n.resume_task_perception();n.backend._preload_perception.assert_not_called()
        n.last_r3_stamp=time.monotonic_ns()
        ## @brief Record preload state in `n.r3_state`.
        # @param report Diagnostic callback or explicit report path selected by the enclosing operation.
        def preload(report):n.r3_state='EMERGENCY_FAULT'
        n.backend._preload_perception.side_effect=preload
        n.resume_task_perception();self.assertTrue(n.controlled_stop);n.backend.stop_task_perception.assert_called_once()

    ## @brief Verify that nice only changes compute thread.
    def test_nice_only_changes_compute_thread(self):
        import os,threading
        from mission.compute_scheduling import inference_thread_nice
        original=os.getpriority(os.PRIO_PROCESS,threading.get_native_id());observed=[]
        worker=threading.Thread(target=lambda:observed.append(inference_thread_nice(min(19,original+5))))
        worker.start();worker.join()
        self.assertEqual(observed,[min(19,original+5)])
        self.assertEqual(os.getpriority(os.PRIO_PROCESS,threading.get_native_id()),original)

    ## @brief Verify that shutdown runtime error is not confused with operational fault.
    def test_shutdown_runtime_error_is_not_confused_with_operational_fault(self):
        from mission import ros_main
        from unittest.mock import Mock
        import signal
        handlers={};destroy=Mock()
        ## @brief Record install state in `handlers[sig]`.
        # @param sig Received operating-system signal number; the handler only records shutdown intent.
        # @param handler Synthetic handler used to exercise this fixture specified acceptance/rejection
        #   branch.
        def install(sig,handler):handlers[sig]=handler
        ## @brief Supply the synthetic interrupted spin behavior used by this regression fixture; delegates
        #   to `handlers[signal.SIGINT]`.
        # @param node ROS node or compatible offline fixture providing the interfaces used by this helper.
        # @throws RuntimeError when `interrupted take_message conversion`.
        def interrupted_spin(node):
            try:handlers[signal.SIGINT]()
            except KeyboardInterrupt:pass
            raise RuntimeError('interrupted take_message conversion')
        with patch.object(ros_main.rclpy,'init'),patch.object(ros_main.rclpy,'try_shutdown'),patch.object(ros_main.signal,'signal',side_effect=install),patch.object(ros_main.rclpy,'spin',side_effect=interrupted_spin),patch.object(ros_main.os,'_exit') as exit_process:
            ros_main.spin(lambda:SimpleNamespace(destroy_node=destroy))
        destroy.assert_called_once()
        exit_process.assert_called_once_with(0)
        with patch.object(ros_main.rclpy,'init'),patch.object(ros_main.rclpy,'try_shutdown'),patch.object(ros_main.signal,'signal'),patch.object(ros_main.rclpy,'spin',side_effect=RuntimeError('real fault')):
            with self.assertRaisesRegex(RuntimeError,'real fault'):
                ros_main.spin(lambda:SimpleNamespace(destroy_node=lambda:None))

    ## @brief Verify that perception shutdown joins worker and closes backend.
    def test_perception_shutdown_joins_worker_and_closes_backend(self):
        try:
            from grasp_perception import Perception
            from rclpy.node import Node
        except ImportError:self.skipTest('ROS message environment not sourced')
        import threading,queue
        calls=[];ready=threading.Event()
        ## @brief Record backend closure in the perception worker shutdown regression.
        class Backend:
            ## @brief Build isolated Backend test state for `startup_checks`, `collision`, `worker`.
            # @param args Additional positional values forwarded to the existing callable or retained by
            #   this fixture.
            # @param kwargs Additional named values forwarded unchanged or attached to the diagnostic
            #   record.
            def __init__(self,*args,**kwargs):
                self.startup_checks=dict.fromkeys(('geometry','yolo','graspnet','camera'),True)
                self.collision=SimpleNamespace(work_deadline_ns=None)
                self.worker=SimpleNamespace(close=lambda force:calls.append('inference stopped'))
            ## @brief Release the resources owned by this component and stop its background work.
            def close(self):calls.append('backend closed')
        node=Perception.__new__(Perception)
        node.cfg={'startup':{'shutdown_timeout_s':1.},'execution':{'detection_debug_enabled':False,'diagnostic_recording_enabled':False},'compute':{'inference_nice':0,'grasp_debug_enabled':False}};node.backend=None;node.startup_checks={}
        from mission.compute_cancel import ComputeCancellation
        node.compute_cancel=ComputeCancellation()
        node.stop_event=threading.Event();node.jobs=queue.Queue(1);node.completed=queue.Queue(1);node.receipts=Mock();node.short_journal=None
        node.get_logger=lambda:SimpleNamespace(info=lambda msg:ready.set(),error=lambda msg:None,warning=lambda msg:None)
        with patch.dict(sys.modules,{'mission.planning':SimpleNamespace(Planning=Backend)}),patch.object(Node,'destroy_node',return_value=True):
            node.worker_thread=threading.Thread(target=node.work)
            node.worker_thread.start();self.assertTrue(ready.wait(1.))
            node.destroy_node()
        self.assertFalse(node.worker_thread.is_alive());self.assertIsNone(node.backend)
        # Idle work can reach finally before destroy_node closes the inference worker.
        # Both resources must close and the thread must be joined, in either order.
        self.assertCountEqual(calls,['inference stopped','backend closed'])

    ## @brief Verify that shutdown unblocks inference before join and is repeatable.
    def test_shutdown_unblocks_inference_before_join_and_is_repeatable(self):
        from grasp_perception import Perception
        from rclpy.node import Node
        import threading,queue
        # A blocked inference call must be released by close, not by join timeout.
        entered=threading.Event();released=threading.Event();calls=[];warnings=[]
        ## @brief Release the resources owned by this component and stop its background work.
        # @param force Force supplied to `self.assertTrue` by this helper.
        def close(force):
            self.assertTrue(force)
            if not released.is_set():calls.append('inference stopped');released.set()
        backend=SimpleNamespace(collision=SimpleNamespace(),worker=SimpleNamespace(close=close))
        node=Perception.__new__(Perception)
        node.backend=backend;node.cfg={'startup':{'shutdown_timeout_s':1.}}
        node.stop_event=threading.Event();node.jobs=queue.Queue();node.completed=queue.Queue()
        node.get_logger=lambda:SimpleNamespace(warning=warnings.append)
        ## @brief Supply the synthetic blocked work behavior used by this regression fixture; delegates to
        #   `entered.set`.
        def blocked_work():
            entered.set()
            if released.wait(2.):calls.append('backend closed')
        node.worker_thread=threading.Thread(target=blocked_work)
        node.worker_thread.start();self.assertTrue(entered.wait(1.))
        with patch.object(Node,'destroy_node',return_value=True):
            node.destroy_node();node.destroy_node()
        self.assertFalse(node.worker_thread.is_alive());self.assertIsNone(node.backend)
        self.assertEqual(warnings,[])
        self.assertEqual(calls,['inference stopped','backend closed'])

    ## @brief Verify that close releases models even if camera close fails.
    def test_close_releases_models_even_if_camera_close_fails(self):
        calls=[]
        p=Planning.__new__(Planning);p._closed=False
        p.yolo_worker=SimpleNamespace(close=lambda force:None);p.last_detection=object()
        p.camera=SimpleNamespace(close=lambda:(_ for _ in ()).throw(RuntimeError('camera stop')))
        p.worker=SimpleNamespace(close=lambda force:calls.append('worker closed'))
        with self.assertRaisesRegex(RuntimeError,'PERCEPTION_CLOSE_FAILED'):p.close()
        self.assertEqual(calls,['worker closed'])
        self.assertIsNone(p.camera);self.assertIsNone(p.worker);self.assertIsNone(p.yolo_worker);self.assertIsNone(p.last_detection)
        p.close();self.assertEqual(calls,['worker closed'])

    ## @brief Verify that launch constructs only preload until verified output.
    def test_launch_constructs_only_preload_until_verified_output(self):
        try:
            from launch import LaunchContext
            from launch.events.process import ProcessIO
            from launch.actions import GroupAction, IncludeLaunchDescription, RegisterEventHandler
            from launch.descriptions import Executable
            from launch.utilities import perform_substitutions
            from launch_ros.actions import Node
        except ImportError:self.skipTest('ROS launch environment not sourced')
        import importlib.util
        import launch.logging
        log_dir=self.enterContext(tempfile.TemporaryDirectory())
        launch.logging.launch_config.log_dir=log_dir
        root=SCRIPTS.parents[4]
        spec=importlib.util.spec_from_file_location('staged_launch',SCRIPTS.parent/'launch/go2_rars01_first_grasp.launch.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        context=LaunchContext()
        context.launch_configurations.update(workspace=str(root),physical='true',test_mode='ready_observe',start_arm_owner='true',
            architecture_monitor='true',network_interface='enP8p1s0',mission_config_path=str(mission_config_path()))
        pinned_context = LaunchContext()
        pinned_context.launch_configurations.update(context.launch_configurations, sensor_relay_cpu='5')
        # Test this checkout's launch/config pair, independently of the active
        # installed baseline. Actions are only constructed, never executed.
        prefix=Path(self.enterContext(tempfile.TemporaryDirectory()))
        package_lib=prefix/'lib/unitree_legged_real'
        package_lib.mkdir(parents=True)
        (package_lib/'mission').symlink_to(SCRIPTS/'mission',target_is_directory=True)
        with patch.object(module,'get_package_prefix',return_value=str(prefix)),patch.object(module,'get_package_share_directory',return_value=str(SCRIPTS.parent)):
            actions=module._launch(context)
            inspection = LaunchContext()
            inspection.launch_configurations.update(context.launch_configurations, physical='false',
                                                     architecture_monitor='false', mission_config_path='')
            expected_config = context.launch_configurations['mission_config_path']
            with patch.object(module.subprocess, 'check_output', return_value=expected_config + '\n') as render, \
                    patch.object(module, 'Node', side_effect=lambda **kwargs: kwargs):
                inspection_actions = module._launch(inspection)
            render.assert_called_once_with(['/usr/bin/python3', str(root / 'tools/environment/deployment.py'),
                                            '--root', str(root), 'render'], text=True)
            self.assertEqual(inspection_actions[-1]['parameters'][0]['mission_config_path'], expected_config)
            with patch.object(module.os, 'sched_getaffinity', return_value={0, 3, 5}), \
                    patch.object(module.shutil, 'which', return_value='/usr/bin/taskset'):
                pinned_actions = module._launch(pinned_context)
                invalid_context = LaunchContext()
                invalid_context.launch_configurations.update(context.launch_configurations, sensor_relay_cpu='4')
                with self.assertRaisesRegex(ValueError, 'sensor_relay_cpu=4'):
                    module._launch(invalid_context)
        self.assertEqual(len(actions),3)
        self.assertIsInstance(actions[0],Node) # diagnostic monitor starts before preload
        self.assertIn('architecture_monitor.py',str(actions[0].node_executable))
        self.assertIsInstance(actions[1],RegisterEventHandler);self.assertIsInstance(actions[2],Node)
        handler=actions[1].event_handler
        ## @brief Compute output using `handler.handle` and the supplied data.
        # @param data Status/measurement mapping accepted by the surrounding adapter.
        # @return The result produced by `handler.handle` after the preceding validation/projection steps.
        def output(data):
            event=ProcessIO(action=actions[2],name='preload',cmd=[],cwd=None,env=None,pid=1,text=data,fd=1)
            self.assertTrue(handler.matches(event));return handler.handle(event,context)
        self.assertEqual(output(b'INITIALIZING:camera_probe\n'),[])
        self.assertEqual(output(MARKER[:10].encode()),[])
        released=output((MARKER[10:]+'\n').encode())
        self.assertGreaterEqual(len(released),7)
        self.assertEqual(output((MARKER+'\n').encode()),[])
        self.assertFalse(any(isinstance(action, GroupAction) for action in released))
        perception = pinned_actions[-1]
        prefix = perform_substitutions(pinned_context, perception.process_description.prefix)
        import shlex
        self.assertEqual(shlex.split(prefix)[:3], ['/usr/bin/taskset', '--cpu-list', '0,3'])
        pinned_handler = pinned_actions[-2].event_handler
        event = ProcessIO(action=perception, name='preload', cmd=[], cwd=None, env=None, pid=1,
                          text=(MARKER+'\n').encode(), fd=1)
        group, = (action for action in pinned_handler.handle(event, pinned_context) if isinstance(action, GroupAction))
        for action in group.get_sub_entities():
            if isinstance(action, IncludeLaunchDescription):
                for executable, expected in (
                    ('transform_everything', ['/usr/bin/taskset', '--cpu-list', '5', 'transform_everything']),
                    ('pointlio_mapping', ['pointlio_mapping']),
                ):
                    description = Executable(cmd=[executable])
                    description.prepare(pinned_context, action)
                    self.assertEqual(description.final_cmd, expected)
            else:
                action.execute(pinned_context)
        self.assertNotIn('launch-prefix', pinned_context.launch_configurations)
        # Only the scoped configuration actions were executed.

    ## @brief Verify that launch releases once only on complete marker.
    def test_launch_releases_once_only_on_complete_marker(self):
        r=StartupRelease()
        self.assertFalse(r.feed(b'INITIALIZING:collision_geometry\n'))
        self.assertFalse(r.feed(('prefix '+MARKER+'\n').encode()))
        self.assertFalse(r.feed(MARKER[:10].encode()))
        self.assertTrue(r.feed((MARKER[10:]+'\n').encode()))
        self.assertFalse(r.feed((MARKER+'\n').encode()))
        for missing in ('geometry','yolo','graspnet','camera'):
            checks=dict(geometry=True,yolo=True,graspnet=True,camera=True)
            self.assertTrue(verified(checks));checks[missing]=False
            self.assertFalse(verified(checks))

    ## @brief Verify that cache roundtrip invalidation and corruption.
    def test_cache_roundtrip_invalidation_and_corruption(self):
        with tempfile.TemporaryDirectory() as root:
            mesh=Path(root)/'mesh';mesh.write_bytes(b'mesh v1')
            cache=Path(root)/'cache'
            a,hit=MeshSolid.cached(Shape(),cache,mesh,[1,1,1],'test')
            self.assertFalse(hit)
            with patch.object(MeshSolid,'__init__',side_effect=AssertionError('rebuild')):
                b,hit=MeshSolid.cached(Shape(),cache,mesh,[1,1,1],'test')
            self.assertTrue(hit)
            for point in ([.1,.1,.1],[2,2,2]):self.assertEqual(a.contains(point),b.contains(point))
            next(cache.glob('*.npz')).write_bytes(b'corrupted')
            _,hit=MeshSolid.cached(Shape(),cache,mesh,[1,1,1],'test');self.assertFalse(hit)
            mesh.write_bytes(b'mesh v2')
            _,hit=MeshSolid.cached(Shape(),cache,mesh,[1,1,1],'test');self.assertFalse(hit)
            _,hit=MeshSolid.cached(Shape(),cache,mesh,[2,1,1],'test');self.assertFalse(hit)
            _,hit=MeshSolid.cached(Shape(),cache,mesh,[2,1,1],'new-version');self.assertFalse(hit)

    ## @brief Verify that camera probe standby resume and dead worker.
    def test_camera_probe_standby_resume_and_dead_worker(self):
        p=Planning.__new__(Planning)
        p.cfg={'startup':{'camera_probe_frames':3,'camera_probe_timeout_s':1.,'camera_stop_timeout_s':2.,'camera_frame_wait_timeout_s':1.,'camera_ipc_poll_s':.02},'execution':{'camera_max_age_s':.6}}
        p.grasp={'camera':{'fps':30,'processing_mode':'continuous'}}
        p.camera=None;p.camera_mode='unverified';p.camera_error=''
        p.startup_checks=dict(geometry=True,yolo=True,graspnet=True,camera=True)
        p.worker=SimpleNamespace(is_alive=lambda:True);p.yolo_worker=SimpleNamespace(is_alive=lambda:True)
        cameras=[]
        # Probe lifecycle is tested at the process facade boundary here;
        # real spawn/IPC and blocked SDK calls have their own camera_process_test.
        ## @brief Create and retain a synthetic camera and wrap it with the real acquisition-pump lifecycle.
        # @param cfg Synthetic configuration mapping selecting the fixture scenario.
        # @param start_timeout Synthetic start timeout used to exercise this fixture specified
        #   acceptance/rejection branch.
        # @param stop_timeout Maximum camera-child stop wait in seconds.
        # @param mode Configured camera/adapter processing mode.
        # @param kwargs Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return Real CameraPump wrapping a newly retained synthetic camera.
        def make_camera(cfg, start_timeout, stop_timeout, mode, **kwargs):
            c=Camera();cameras.append(c);return CameraPump(c,stop_timeout,mode,1.)
        with patch('mission.camera_process.CameraProcess',side_effect=make_camera):
            p.resume_camera();self.assertTrue(p.sensors_ready())
            first_stamp=p.camera.last_frame_timing['color_system_ns']
            p.pause_camera();self.assertTrue(cameras[0].closed);self.assertIsNone(p.camera)
            reads=cameras[0].reads;time.sleep(.02);self.assertEqual(reads,cameras[0].reads)
            self.assertTrue(p.sensors_ready())
            p.resume_camera();self.assertGreater(p.camera.last_frame_timing['color_system_ns'],first_stamp)
            self.assertEqual(len(cameras),2)
            p.pause_camera()
        p.worker.is_alive=lambda:False;self.assertFalse(p.sensors_ready())

    ## @brief Verify that camera repeated frames do not pass probe.
    def test_camera_repeated_frames_do_not_pass_probe(self):
        p=Planning.__new__(Planning)
        p.cfg={'startup':{'camera_probe_frames':3,'camera_probe_timeout_s':.05,'camera_stop_timeout_s':2.,'camera_frame_wait_timeout_s':1.,'camera_ipc_poll_s':.02},'execution':{'camera_max_age_s':.6}}
        p.grasp={'camera':{'fps':30,'processing_mode':'continuous'}};p.camera=None;p.camera_mode='unverified';p.camera_error=''
        p.startup_checks=dict(geometry=True,yolo=True,graspnet=True,camera=False)
        camera=Camera();original=camera.get_frame;stamp=time.time_ns()
        ## @brief Supply the synthetic repeated behavior used by this regression fixture; delegates to
        #   `original`.
        # @return The computed or retained `frames` value.
        def repeated():
            frames=original();camera.last_frame_timing={'color_system_ns':stamp,'depth_system_ns':stamp,'color_global_ns':stamp,'depth_global_ns':stamp};return frames
        camera.get_frame=repeated
        with patch('mission.camera_process.CameraProcess',
                   side_effect=lambda cfg,start_timeout,stop_timeout,mode,**kwargs:CameraPump(camera,stop_timeout,mode,1.)):
            with self.assertRaisesRegex(ValueError,'CAMERA_PROBE_TIMEOUT'):p.resume_camera()
        self.assertEqual(p.camera_mode,'failed');self.assertTrue(camera.closed)

    ## @brief Verify that camera retry discards expired frame without hiding fault.
    def test_camera_retry_discards_expired_frame_without_hiding_fault(self):
        from unittest.mock import Mock
        p=Planning.__new__(Planning)
        p.cfg={'execution':{'camera_admission_attempts':3,'camera_admission_candidates':1}}
        p.compute_metrics={};p.collision=SimpleNamespace(check_deadline=Mock())
        result=object()
        p._frame_once=Mock(side_effect=[ValueError('RGBD_STALE_OR_REPEATED'),result])
        self.assertIs(p.frame(object()),result)
        self.assertEqual(p.compute_metrics['camera_admission_discarded'],1)
        self.assertEqual(p._frame_once.call_count,2)
        p._frame_once=Mock(side_effect=ValueError('ODOMETRY_TIME_RESET'))
        with self.assertRaisesRegex(ValueError,'ODOMETRY_TIME_RESET'):p.frame(object())
        self.assertEqual(p._frame_once.call_count,1)
        p._frame_once=Mock(side_effect=ValueError('RGBD_STALE_OR_REPEATED'))
        with self.assertRaisesRegex(ValueError,'RGBD_STALE'):p.frame(object())
        self.assertEqual(p._frame_once.call_count,3)
        p.collision.check_deadline=Mock(side_effect=ValueError('DEADLINE'))
        p._frame_once=Mock()
        with self.assertRaisesRegex(ValueError,'DEADLINE'):p.frame(object())
        p._frame_once.assert_not_called()

if __name__=='__main__':unittest.main()
