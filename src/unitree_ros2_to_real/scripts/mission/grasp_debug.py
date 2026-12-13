## @file grasp_debug.py
# @brief One replaceable RGB-D/candidate snapshot; asynchronous and diagnostic only.
"""One replaceable RGB-D/candidate snapshot; asynchronous and diagnostic only."""
import json
from pathlib import Path
import queue
import threading
import numpy as np
from .leg_plan_trace import diagnostic_json

STAGES={'decoded':'decoded_grasps','cloud':'pre_bbox_grasps','bbox':'bbox_grasps',
        'width':'width_grasps','depth':'grasps'}

## @brief Persist replaceable RGB-D/grasp diagnostics outside the planning admission path.
class GraspDebug:
    ## @brief Create bounded RGB-D/candidate and arm-snapshot diagnostic writers.
    # @param directory Directory for bounded asynchronous diagnostics or cached geometry.
    def __init__(self,directory):
        from .arm_debug import ArmDebug
        self.arm = ArmDebug(directory)
        self.path=Path(directory)/'latest.npz'
        self.error='';self.dropped=0;self.closed=False
        self.queue=queue.Queue(maxsize=1)
        self.thread=threading.Thread(target=self._write,daemon=True,name='grasp-snapshot')
        self.thread.start()

    ## @brief Queue an isolated grasp snapshot with its measured image and request provenance.
    # @param color RGB image, or rendering colour when used by a plotting helper.
    # @param depth Measured depth image retained with its capture timing.
    # @param K Camera intrinsic matrix for projecting the measured RGB-D observation.
    # @param result Completed planning or diagnostic result to validate, project or record.
    # @param metadata Diagnostic provenance attached to the measured snapshot.
    def submit(self,color,depth,K,result,metadata):
        if self.closed:return
        try:
            meta=dict(metadata,counts=result.get('filter_counts',{}),parameters=result.get('filter_parameters',{}),target_binding=result.get('target_binding',{}),cloud_collision_details=result.get('cloud_collision_details',[]))
            data=dict(color=color.copy(),rgbd_depth_mm=depth.copy(),K=np.asarray(K).copy(),
                metadata=np.array(json.dumps(meta,default=diagnostic_json)))
            for stage,key in STAGES.items():
                # Missing stage data is an error, not a misleading empty stage.
                data[stage]=np.asarray(result.get('depth_grasps',result[key]) if stage=='depth' else result[key]).copy().reshape(-1,17)
            if 'depth_adjusted_grasps' in result:data['depth_adjusted']=np.asarray(result['depth_adjusted_grasps']).copy().reshape(-1,17)
            if 'width_adjusted_grasps' in result:data['width_adjusted']=np.asarray(result['width_adjusted_grasps']).copy().reshape(-1,17)
            if 'target_mask' in result:data['target_mask']=np.asarray(result['target_mask'],dtype=bool).copy()
            if 'target_binding' in result:data['target_binding']=np.asarray(result['grasps']).copy().reshape(-1,17)
            self.queue.put_nowait(data)
        except queue.Full:self.dropped+=1
        except Exception as error:self.error=str(error)

    ## @brief Replace saved grasp arrays and metadata on the diagnostic writer thread.
    def _write(self):
        try:
            self.path.parent.mkdir(parents=True,exist_ok=True)
            while True:
                data=self.queue.get()
                if data is None:return
                temp=self.path.with_suffix('.tmp')
                with temp.open('wb') as stream:np.savez_compressed(stream,**data)
                temp.replace(self.path)
        except Exception as error:self.error=str(error)

    ## @brief Release the resources owned by this component and stop its background work.
    def close(self):
        self.arm.close()
        self.closed=True
        try:self.queue.put_nowait(None)
        except queue.Full:
            # Drain the pending last snapshot on shutdown before the sentinel.
            ## @brief Finalize the retained run observations and release this evaluator work.
            def finish():
                while self.thread.is_alive():
                    try:self.queue.put(None,timeout=.1);return
                    except queue.Full:pass
            threading.Thread(target=finish,daemon=True).start()
        self.thread.join(timeout=2.)
