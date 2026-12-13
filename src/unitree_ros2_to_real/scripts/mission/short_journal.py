## @file short_journal.py
# @brief Bounded event-only journal. No measurements, image arrays or control decisions.
"""Bounded event-only journal. No measurements, image arrays or control decisions."""
import copy
import os
import math
import json
from pathlib import Path
import queue
import threading
import time
from .terminal_status import terminal_lines


## @brief Replace nonfinite numeric diagnostic values with a JSON-safe representation recursively.
# @param value Measured/configured value checked or projected by this helper. Reads `items`.
# @return Recursively sanitized dictionary/list/scalar; nonfinite float values become None, and other
#   scalar values remain unchanged.
def finite(value):
    if isinstance(value,dict):return {key:finite(item) for key,item in value.items()}
    if isinstance(value,(tuple,list)):return [finite(item) for item in value]
    if isinstance(value,float) and not math.isfinite(value):return None
    return value


## @brief Extract bounded request-result metrics without logging images, full plans or solver histories.
# @param metrics Bounded planning/callback measurements used only for diagnostics.
# @return New dictionary with `target_center`, `target_shape`, `collision_profile`, `request_to_worker_s`,
#   `live_validation_elapsed_s`, `trajectory_build_elapsed_s`, `elapsed_s`, `ik_summary`, `scheduling`,
#   `camera_resume_elapsed_s`, `frame_capture_wait_s`, `camera_timing`, `frame_scene_wait_s`,
#   `frame_scene_rejections`, `target_view`, `refinement`, `grasp_generations`, `rrt_connect`,
#   `refinement_path_attempts`, `generation_novel_candidates`, `last_scene_rejection`, `yolo_elapsed_s`,
#   `yolo_worker_timing`, `stages`, `filter_counts`, `target_binding`, `graspnet_target_roi`,
#   `failed_ik_count`, `failed_ik`, `failed_ik_omitted`, `grasp_rejections`, `collision_rejections` fields.
def compute_summary(metrics):
    failed=[]
    calls=metrics.get('ik_calls',[])
    for call in calls:
        if call.get('success') is not False:continue
        margins=zip(call.get('lower_margin_rad',[]),call.get('upper_margin_rad',[]))
        near=[dict(joint=index+1,lower_margin_rad=low,upper_margin_rad=high)
              for index,(low,high) in enumerate(margins) if min(low,high)<=.025]
        failed.append({key:call.get(key) for key in ('candidate','stage','waypoint',
            'reason','termination','target_pose6d','position_error_m','orientation_error_rad',
            'position_tolerance_m','orientation_tolerance_rad','attempt_count')})
        failed[-1]['near_joint_limits']=near
        if call.get('attempts'):failed[-1]['last_attempt_reason']=call['attempts'][-1].get('reason')
    return dict(target_center=metrics.get('target_center',{}),target_shape=metrics.get('target_shape',{}),collision_profile=metrics.get('collision_profile',{}),
        request_to_worker_s=metrics.get('request_to_worker_s'),
        live_validation_elapsed_s=metrics.get('live_validation_elapsed_s'),
        trajectory_build_elapsed_s=metrics.get('trajectory_build_elapsed_s'),
        elapsed_s=metrics.get('elapsed_s'),ik_summary=metrics.get('ik_summary',{}),scheduling=metrics.get('scheduling',{}),
        camera_resume_elapsed_s=metrics.get('camera_resume_elapsed_s'),
        frame_capture_wait_s=metrics.get('frame_capture_wait_s'),
        camera_timing=metrics.get('camera_timing',{}),
        frame_scene_wait_s=metrics.get('frame_scene_wait_s'),
        frame_scene_rejections=metrics.get('frame_scene_rejections',{}),
        target_view=metrics.get('target_view',{}),refinement=metrics.get('refinement',{}),
        grasp_generations=metrics.get('grasp_generations',[]),
        rrt_connect=metrics.get('rrt_connect',[]),
        refinement_path_attempts=metrics.get('refinement_path_attempts',[]),
        generation_novel_candidates=metrics.get('generation_novel_candidates'),
        last_scene_rejection=metrics.get('last_scene_rejection',{}),
        yolo_elapsed_s=metrics.get('yolo_elapsed_s'),
        yolo_worker_timing=metrics.get('yolo_worker_timing',{}),
        stages=[dict({key:stage.get(key) for key in ('stage','status','elapsed_s','thread_cpu_s','reason','scheduling')},
                     collision_worker_cpu_s=stage.get('collision_profile',{}).get('thread_cpu_s'),
                     collision_worker_wall_s=stage.get('collision_profile',{}).get('elapsed_s'))
                for stage in metrics.get('planning_stages',[])],
        filter_counts=dict(metrics.get('grasp_filter_counts',{})),
        target_binding=metrics.get('target_binding',{}),
        graspnet_target_roi=metrics.get('graspnet_target_roi',{}),
        failed_ik_count=len(failed),failed_ik=failed[:64],
        failed_ik_omitted=max(0,len(failed)-64),
        grasp_rejections=metrics.get('grasp_rejections',[])[:64],
        collision_rejections=metrics.get('collision_rejections',[])[:32])


## @brief Write bounded event-only diagnostic records independently of mission authority and measurements.
class ShortJournal:
    ## @brief Create the bounded asynchronous event writer and optional terminal renderer.
    # @param directory Directory for bounded asynchronous diagnostics or cached geometry.
    # @param component Diagnostic component identity written to the event journal.
    # @param session Identity of this component execution session.
    # @param max_bytes Maximum persisted event-journal size in bytes.
    # @param terminal Optional terminal stream; reporting failures must not grant or revoke control
    #   authority.
    def __init__(self,directory,component,session,max_bytes=10*1024*1024,terminal=None):
        self.path=Path(directory)/(component+'_'+str(session)+'.jsonl')
        self.component=component;self.session=session;self.max_bytes=max_bytes
        self.terminal=terminal;self.terminal_error='';self.phase_state=None;self.phase_since=None
        self.queue=queue.Queue(maxsize=512);self.stop=threading.Event()
        self.previous=None;self.error='';self.dropped=0;self.written=0;self.bytes=0
        self.limit_reached=False
        self.thread=threading.Thread(target=self._write,daemon=True,name='short-journal')
        self.thread.start()

    ## @brief Queue one event without blocking the caller or exceeding the configured journal limit.
    # @param event Observed event or retained journal-event identifier.
    # @param details Additional named values forwarded unchanged or attached to the diagnostic record.
    def put(self,event,**details):
        if self.stop.is_set():return
        if self.limit_reached:self.dropped+=1;return
        row=dict(event=event,component=self.component,session_id=self.session,
                 monotonic_ns=time.monotonic_ns(),wall_ns=time.time_ns(),**details)
        try:self.queue.put_nowait(row)
        except queue.Full:self.dropped+=1

    ## @brief Record meaningful mission/operation changes while retaining original phase timing.
    # @param engine Pure mission engine whose accepted samples and queued effects are inspected.
    # @param now Current host-monotonic time in seconds, unless the surrounding simulation callback
    #   supplies its own clock.
    def transition(self,engine,now):
        pending=engine.pending or {};owner=engine.inputs.get('owner',{})
        assessment=owner.get('grasp_assessment','UNKNOWN')
        key=(engine.state,engine.reason,pending.get('id'),pending.get('kind'),
             pending.get('operation'),assessment)
        if key==self.previous:return
        self.previous=key
        previous_duration=None
        if engine.state!=self.phase_state:
            if self.phase_since is not None:previous_duration=now-self.phase_since
            self.phase_state=engine.state;self.phase_since=engine.entered
        perception=engine.inputs.get('perception',{})
        runtime=perception.get('runtime_readiness',{})
        self.put('mission_state',state=engine.state,reason=engine.reason,
            previous_phase_duration_s=previous_duration,
            phase_elapsed_s=now-engine.entered,goal_revision=engine.revision,
            pending={k:pending.get(k) for k in ('id','kind','operation')},
            grasp_assessment=assessment,
            full_attempt=getattr(engine,'full_attempt',1),
            attempt_scan_started_ns=getattr(engine,'attempt_scan_started_ns',None),
            attempt_history=copy.deepcopy(getattr(engine,'attempt_history',[])),
            base_motion_window=copy.deepcopy(getattr(engine,'base_motion_window',None)),
            stale_input_diagnostic=copy.deepcopy(getattr(engine,'stale_input_diagnostic',None)),
            invalid_input_diagnostic=copy.deepcopy(getattr(engine,'invalid_input_diagnostic',None)),
            anchor_recovery=engine.anchor_diagnostic() if hasattr(engine,"anchor_diagnostic") else None,
            camera={key:runtime.get(key) for key in ('ready','reason','color_age_s','depth_age_s',
                'ipc_health_age_s','ipc_timing','acquisition','scheduling')})

    ## @brief Record one identified compute completion using its bounded metrics summary.
    # @param request Identified compute/service request for the current operation.
    # @param result Completed planning or diagnostic result to validate, project or record.
    # @param metrics Bounded planning/callback measurements used only for diagnostics.
    def compute(self,request,result,metrics):
        self.put('compute_result',request_id=request['id'],
            mission_session_id=request.get('session_id'),operation=request['operation'],
            navigation_session_id=request.get('navigation_session_id'),
            goal_revision=request.get('goal_revision'),ok=bool(result.get('ok')),
            found=result.get('found',(result.get('observation') or {}).get('found')),
            reason=result.get('reason',''),summary=compute_summary(metrics))

    ## @brief Record a planning-stage boundary for the exact request identity.
    # @param request Identified compute/service request for the current operation.
    # @param stage Planning/health stage label retained in diagnostics.
    def stage(self,request,stage):
        self.put('planning_stage',request_id=request['id'],mission_session_id=request.get('session_id'),
            operation=request['operation'],**{key:stage.get(key) for key in
            ('stage','status','elapsed_s','reason','candidate_cost','input_points')})

    ## @brief Project the currently retained state and diagnostic counters without performing a new
    #   measurement.
    # @return New dictionary with `path`, `written`, `dropped`, `error`, `terminal_error`, `limit_reached`
    #   fields.
    def status(self):
        return dict(path=str(self.path),written=self.written,dropped=self.dropped,
                    error=self.error,terminal_error=self.terminal_error,limit_reached=self.limit_reached)

    ## @brief Write queued event lines and terminal messages while isolating diagnostic I/O failures.
    def _write(self):
        try:
            self.path.parent.mkdir(parents=True,exist_ok=True)
            with self.path.open('x',encoding='utf-8',buffering=65536) as output:
                last_flush=time.monotonic()
                while not self.stop.is_set() or not self.queue.empty():
                    try:row=self.queue.get(timeout=.1)
                    except queue.Empty:row=None
                    if row is not None and not self.limit_reached:
                        encoded=json.dumps(finite(row),ensure_ascii=False,allow_nan=False)+'\n'
                        size=len(encoded.encode('utf-8'))
                        if self.bytes+size>self.max_bytes:
                            self.limit_reached=True;self.dropped+=1
                        else:
                            output.write(encoded);self.bytes+=size;self.written+=1
                            if self.terminal is not None:
                                try:
                                    for line in terminal_lines(row):print(line,file=self.terminal,flush=True)
                                except (OSError,ValueError) as error:
                                    self.terminal_error=str(error);self.terminal=None
                    if time.monotonic()-last_flush>=1.:
                        output.flush();last_flush=time.monotonic()
                output.flush()
        except Exception as error:self.error=str(error)

    ## @brief Release the resources owned by this component and stop its background work.
    def close(self):
        self.stop.set();self.thread.join(timeout=2.)
        if self.thread.is_alive():self.error=self.error or 'SHORT_JOURNAL_CLOSE_TIMEOUT'


## @brief Resolve the selected bounded journal path and enablement from mission configuration.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `execution`.
# @param workspace Workspace root used to resolve configured relative paths.
# @param component Diagnostic component identity written to the event journal.
# @param session Identity of this component execution session.
# @return Configured event journal initialized with startup context, or None when short-journal recording
#   is disabled.
def make_short_journal(cfg,workspace,component,session):
    import sys
    if not cfg['execution']['short_journal_enabled']:return None
    journal=ShortJournal(Path(os.environ.get('SIM2REAL_RUNTIME_DIR',str(Path(workspace)/'.local/state')))/'short_journal',component,session,terminal=sys.stdout)
    journal.put('start',camera_max_age_s=cfg['execution'].get('camera_max_age_s'),mode='events_only')
    return journal
