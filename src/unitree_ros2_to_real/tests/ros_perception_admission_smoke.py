#!/usr/bin/env python3
## @file ros_perception_admission_smoke.py
# @brief Real DDS admission, physical=false, no models, SDK, controllers or motion.
"""Real DDS admission, physical=false, no models, SDK, controllers or motion."""
import json
import argparse
from pathlib import Path
import sys
import tempfile
import time
import yaml
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[5]
sys.path[:0]=[str(ROOT/'scripts'),str(Path(__file__).resolve().parents[1]/'scripts')]
from replay_support import require_isolated


## @brief Parse the command-line options and run the explicitly invoked component entry point.
# @details Uses existing ROS endpoints `/rars01/mission/compute_receipt`, `/rars01/mission/compute`.
def main():
    require_isolated()
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--installed',action='store_true')
    args=parser.parse_args()
    if args.installed:
        sys.path.insert(0,str(ROOT/'install_mission/unitree_legged_real/lib/unitree_legged_real'))
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from go2_scene_interfaces.msg import SceneLegBatch
    from unitree_go.msg import LowState
    from grasp_perception import Perception
    raw=yaml.safe_load((ROOT/'repos/rars01_graspnet/config/jetson_orin_nano.yaml').read_text())
    raw['go2_mission']['execution'].update(short_journal_enabled=False,diagnostic_recording_enabled=False)
    with tempfile.TemporaryDirectory() as directory:
        cfg=Path(directory)/'config.yaml';cfg.write_text(yaml.safe_dump(raw))
        rclpy.init(args=['--ros-args','-p','mission_config_path:='+str(cfg),'-p','workspace:='+str(ROOT),'-p','physical:=false'])
        node=Perception();probe=rclpy.create_node('isolated_admission_probe')
        for timer in node.timers:timer.cancel()
        executor=SingleThreadedExecutor();executor.add_node(node);executor.add_node(probe)
        receipts=[]
        probe.create_subscription(String,'/rars01/mission/compute_receipt',lambda m:receipts.append(json.loads(m.data)),10)
        publishers={topic:probe.create_publisher(SceneLegBatch if topic=='/go2/scene/leg_samples' else
            LowState if topic=='/lowstate' else String,topic,10) for topic in node.publisher_cache.topics}
        ## @brief Supply the synthetic spin until behavior used by this regression fixture; delegates to
        #   `time.monotonic`.
        # @param predicate Selector deciding which named geometry bounds contribute to the diagnostic
        #   extent.
        # @param seconds Synthetic seconds used to exercise this fixture specified acceptance/rejection
        #   branch.
        def spin_until(predicate,seconds=3.):
            end=time.monotonic()+seconds
            while time.monotonic()<end and not predicate():executor.spin_once(timeout_sec=.01)
            assert predicate()
        try:
            spin_until(lambda:all(node.count_publishers(t)==1 for t in node.publisher_cache.topics)
                       and node.receipts.get_subscription_count()>0)
            assert node.backend is None and node.worker_thread is None
            # Admission-only fake: no execute(), camera or motor capabilities.
            node.backend=SimpleNamespace()
            for index,age,expected in ((1,.27,'ACCEPTED'),(2,1.1,'REQUEST_STALE')):
                request=dict(id=index,session_id='probe',navigation_session_id='nav',owner_session_id='arm',
                    goal_revision=1,operation='approach',observed_ns=time.monotonic_ns()-round(age*1e9))
                publishers['/rars01/mission/compute'].publish(String(data=json.dumps(request)))
                spin_until(lambda:len(receipts)>=index)
                assert receipts[-1]['reason']==expected,receipts[-1]
                if expected=='ACCEPTED':
                    assert node.jobs.get_nowait()['id']==index
                    node.busy=False
                else:assert node.jobs.empty()
            duplicate=probe.create_publisher(String,'/rars01/mission/compute',10)
            spin_until(lambda:node.count_publishers('/rars01/mission/compute')==2)
            request.update(id=3,observed_ns=time.monotonic_ns())
            publishers['/rars01/mission/compute'].publish(String(data=json.dumps(request)))
            spin_until(lambda:len(receipts)>=3)
            assert receipts[-1]['reason']=='PUBLISHER_NOT_UNIQUE:/rars01/mission/compute:2',receipts[-1]
            assert node.jobs.empty()
            probe.destroy_publisher(duplicate)
            print('PASS '+('INSTALLED ' if args.installed else '')+'real DDS: 270ms accepted; >1s rejected; duplicate publisher rejected; no execution')
        finally:
            node.backend=None
            executor.shutdown();probe.destroy_node();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
