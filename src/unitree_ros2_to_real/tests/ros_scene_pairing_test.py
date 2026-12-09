#!/usr/bin/env python3
## @file ros_scene_pairing_test.py
# @brief In-process TF replay; no rclpy.init, ROS graph, hardware or actuator output.
"""In-process TF replay; no rclpy.init, ROS graph, hardware or actuator output."""
import copy
import contextlib
import json
import queue
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
SCRIPTS=Path(__file__).resolve().parents[1]/'scripts'
sys.path.insert(0,str(SCRIPTS))
ROOT=Path(__file__).resolve().parents[5]
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from mission.config import load
from mission.scene import BodyPose, SceneBuffer, validate_scene_data
from mission.ros_scene import ROSBodySource, BodyTransformBuffer, TransformListener
from mission.collision import Collision
CFG=load(ROOT/'repos/rars01_graspnet/config/jetson_orin_nano.yaml',ROOT)


## @brief Supply the synthetic odom behavior used by this regression fixture; delegates to `Odometry`.
# @param stamp Original source timestamp retained by the surrounding adapter.
# @return The computed or retained `m` value.
def odom(stamp):
    m=Odometry();m.header.stamp=Time(nanoseconds=stamp).to_msg()
    m.header.frame_id='camera_init';m.child_frame_id='aft_mapped';m.pose.pose.orientation.w=1.
    return m


## @brief Supply the synthetic tf behavior used by this regression fixture; delegates to `TransformStamped`.
# @param parent Synthetic parent used to exercise this fixture specified acceptance/rejection branch.
# @param child Synthetic child used to exercise this fixture specified acceptance/rejection branch.
# @param stamp Original source timestamp retained by the surrounding adapter.
# @return The computed or retained `m` value.
def tf(parent,child,stamp=0):
    m=TransformStamped();m.header.frame_id=parent;m.child_frame_id=child
    m.header.stamp=Time(nanoseconds=stamp).to_msg();m.transform.rotation.w=1.
    return m


## @brief Check ros scene pairing contracts, including zero wait lookup matches stock buffer results and
#   exceptions, explicit wait keeps stock buffer behavior, pending dds batches retain exact pairs without
#   timer backlog.
class PairingTests(unittest.TestCase):
    ## @brief Verify that zero wait lookup matches stock buffer results and exceptions.
    def test_zero_wait_lookup_matches_stock_buffer_results_and_exceptions(self):
        for stamp in (self.now-100_000_000,self.now):
            transform=tf('camera_init','aft_mapped',stamp)
            transform.transform.translation.x=(stamp-self.now)/1e9
            self.buffer.set_transform(transform,'test')
        for target,source in (('map','vehicle'),('map','missing'),('missing','vehicle'),('','vehicle')):
            for stamp in (0,self.now,self.now-50_000_000,self.now+1,self.now-200_000_000):
                outcomes=[]
                for lookup in (lambda:Buffer.lookup_transform(self.buffer,target,source,Time(nanoseconds=stamp)),
                               lambda:self.buffer.lookup_transform(target,source,Time(nanoseconds=stamp))):
                    try:outcomes.append(lookup())
                    except TransformException as error:outcomes.append((type(error),str(error)))
                self.assertEqual(outcomes[0],outcomes[1],(target,source,stamp))
        self.buffer.clear()
        with self.assertRaises(TransformException):self.buffer.lookup_transform('map','vehicle',Time())

    ## @brief Verify that explicit wait keeps stock buffer behavior.
    def test_explicit_wait_keeps_stock_buffer_behavior(self):
        timeout=Duration(seconds=.01);at=Time(nanoseconds=self.now);result=object()
        with patch.object(Buffer,'lookup_transform',return_value=result) as lookup:
            self.assertIs(self.buffer.lookup_transform('map','vehicle',at,timeout),result)
            lookup.assert_called_once_with('map','vehicle',at,timeout)

    ## @brief Construct a fresh isolated fixture for each regression case.
    def setUp(self):
        self.now=10**12
        self.cfg=copy.deepcopy(CFG)
        self.cfg['frames']['max_state_skew_s']=.05 # Unit cases below exercise 50 ms selection.
        self.buffer=BodyTransformBuffer(self.cfg['frames']['odometry_buffer_size'])
        self.buffer.set_transform_static(tf('map','camera_init'),'test')
        self.buffer.set_transform_static(tf('aft_mapped','vehicle'),'test')
        self.node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=self.now)),
                     get_publishers_info_by_topic=lambda topic:[NS(endpoint_gid=[1]*16)])
        with patch('mission.ros_scene.BodyTransformBuffer',return_value=self.buffer),patch('mission.ros_scene.TransformListener'):
            self.source=ROSBodySource(self.node,self.cfg)
        self.scene=SceneBuffer(self.cfg)
        self.clock=patch('mission.ros_scene.time.monotonic_ns',side_effect=lambda:self.now)
        self.clock.start();self.addCleanup(self.clock.stop)

    ## @brief Supply the synthetic live behavior used by this regression fixture; delegates to
    #   `self.scene.arm`.
    # @param stamp Original source timestamp retained by the surrounding adapter.
    # @param owner Measured arm-owner status, including feedback validity, sessions and grip evidence.
    def live(self,stamp=None,owner='arm'):
        stamp=self.now if stamp is None else stamp
        self.scene.arm([0.]*7,stamp,owner);self.scene.leg([0.]*12,stamp)

    ## @brief Compute body using `BodyPose` and the supplied data.
    # @param stamp Original source timestamp retained by the surrounding adapter.
    # @return The result produced by `BodyPose` after the preceding validation/projection steps.
    def body(self,stamp):
        return BodyPose(stamp,stamp,'nav','tf',np.eye(4).tolist(),np.eye(4).tolist())

    ## @brief Verify that pending dds batches retain exact pairs without timer backlog.
    def test_pending_dds_batches_retain_exact_pairs_without_timer_backlog(self):
        from collections import deque
        ## @brief Drain queued synthetic DDS samples through the subscription inbox interface.
        class Inbox:
            ## @brief Build isolated Inbox test state for `rows`.
            # @param rows Rows supplied to `deque` by this helper.
            def __init__(self,rows):self.rows=deque(rows)
            ## @brief Enter the owned resource scope.
            # @return The computed or retained `self` value.
            def __enter__(self):return self
            ## @brief Leave the synthetic inbox scope; its no-op exit preserves normal exception
            #   propagation.
            # @param args Additional positional values forwarded to the existing callable or retained by
            #   this fixture.
            def __exit__(self,*args):pass
            ## @brief Supply the synthetic take message behavior used by this regression fixture; delegates
            #   to `self.rows.popleft`.
            # @param args Additional positional values forwarded to the existing callable or retained by
            #   this fixture.
            # @return The selected success/available result or the explicit fallback from the conditional
            #   branch.
            def take_message(self,*args):return (self.rows.popleft(),None) if self.rows else None
        stamps=[self.now-20_000_000+i*1_000_000 for i in range(21)]
        odometry=[odom(stamp) for stamp in stamps]
        sub=NS(handle=Inbox(odometry[1:]),msg_type=Odometry,raw=False)
        self.source.push_batch(sub,odometry[0])
        self.assertEqual(self.source.last_input_stamp,stamps[-1])
        self.assertEqual(self.source.receive_stats,dict(callbacks=1,messages=21,max_batch=21))
        # Actual TF listener callback with a fake DDS inbox; no ROS graph.
        tf_messages=[TFMessage(transforms=[tf('camera_init','aft_mapped',stamp)]) for stamp in stamps]
        subscriptions={}
        ## @brief Supply the synthetic subscribe behavior used by this regression fixture; delegates to
        #   `NS`.
        # @param kind Trajectory/effect category selecting the existing validation or rendering path.
        # @param topic ROS topic whose source ownership or data is being inspected.
        # @param callback Existing callback to invoke with currently queued data.
        # @param qos Synthetic qos used to exercise this fixture specified acceptance/rejection branch.
        # @param kw Additional named values forwarded unchanged or attached to the diagnostic record.
        # @return The computed or retained `result` value.
        def subscribe(kind,topic,callback,qos,**kw):
            result=NS(handle=Inbox(tf_messages[1:] if topic=='/tf' else []),msg_type=kind,raw=False)
            subscriptions[topic]=result
            return result
        node=NS(create_subscription=subscribe,destroy_subscription=lambda sub:None)
        listener=TransformListener(self.buffer,node,32)
        listener.callback(tf_messages[0])
        self.assertEqual(listener.messages,21)
        self.assertEqual(listener.callbacks,1)
        selected=self.source.select('nav')
        self.assertEqual(selected.ros_ns,stamps[-1])
        self.assertEqual(selected.mono_ns,stamps[-1])
        self.assertEqual(self.buffer.received_count(),21)

    ## @brief Verify that index matches history through duplicate revisions and eviction.
    def test_index_matches_history_through_duplicate_revisions_and_eviction(self):
        buffer=BodyTransformBuffer(8)
        for i in range(150):
            # Duplicate stamps, latest arrival wins; evict older revisions.
            m=tf('camera_init','aft_mapped',self.now+(i//3)*1_000_000)
            m.transform.translation.x=i*.0001
            buffer.set_transform(m,'test')
            expected={buffer.sample_key(t):t for t in buffer.samples}
            self.assertEqual(len(expected),buffer.received_count())
            self.assertLessEqual(buffer.received_count(),8)
            for key,value in expected.items():self.assertIs(value,buffer.received_at(key))
            expired=(self.now-1,'camera_init','aft_mapped')
            self.assertIsNone(buffer.received_at(expired))

    ## @brief Verify that delayed tf with continuous new odometry.
    def test_delayed_tf_with_continuous_new_odometry(self):
        ready=0
        start=self.now
        for i in range(100):
            self.now=start+i*10_000_000;self.live()
            message=odom(self.now);self.source.push(message)
            if i>=8:self.buffer.set_transform(tf('camera_init','aft_mapped',self.now-80_000_000),'test')
            if i%2:continue
            body=self.source.select('nav')
            if body:self.scene.bodies.append(body)
            if i>=8:
                validate_scene_data(self.scene.snapshot(self.now).data(),self.cfg,self.now,'nav','arm')
                ready+=1
                with self.assertRaises(TransformException):self.source.read(message,'nav')
        self.assertEqual(ready,46)
        self.assertLessEqual(len(self.source.pending),self.cfg['frames']['odometry_buffer_size'])
        self.assertAlmostEqual(self.source.diagnostics['selected_age_s'],.08)

    ## @brief Verify that tf arriving before odometry.
    def test_tf_arriving_before_odometry(self):
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.source.push(odom(self.now))
        self.assertEqual(self.source.select('nav').ros_ns,self.now)

    ## @brief Verify that oldest pair only visits needed timestamp groups.
    def test_oldest_pair_only_visits_needed_timestamp_groups(self):
        from collections import deque
        ## @brief Count queue traversal while preserving normal ordered deque iteration.
        class CountedQueue(deque):
            visited=0
            ## @brief Expose the retained Counted Queue operation through the Python iteration/call
            #   protocol.
            # @return Iterator yielding queued messages in order while incrementing the visited counter for
            #   each consumed item.
            def __iter__(self):
                for message in super().__iter__():
                    self.visited+=1
                    yield message
        stamps=[self.now-100_000_000+i*1_000_000 for i in range(100)]
        for stamp in stamps:
            self.source.push(odom(stamp))
            self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        self.source.pending=CountedQueue(self.source.pending,maxlen=512)
        selected=self.source.select('nav',oldest_first=True)
        self.assertEqual(selected.ros_ns,stamps[0])
        self.assertLessEqual(self.source.pending.visited,2)

    ## @brief Verify that oldest pair tries newest revision then matching older revision.
    def test_oldest_pair_tries_newest_revision_then_matching_older_revision(self):
        stamp=self.now-10_000_000
        for position in (.01,.02):
            message=odom(stamp);message.pose.pose.position.x=position
            self.source.push(message)
        self.source.push(odom(self.now))
        transform=tf('camera_init','aft_mapped',stamp)
        transform.transform.translation.x=.01
        self.buffer.set_transform(transform,'test')
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        selected=self.source.select('nav',oldest_first=True)
        self.assertEqual(selected.ros_ns,stamp)
        self.assertAlmostEqual(selected.map_vehicle[0][3],.01)

    ## @brief Verify that slow scene tick retains intermediate verified pairs.
    def test_slow_scene_tick_retains_intermediate_verified_pairs(self):
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.source.push(odom(self.now));initial=self.source.select('nav')
        self.assertIsNotNone(initial)
        start=self.now
        stamps=[start+i*10_000_000 for i in range(1,22)]
        for stamp in stamps:
            self.source.push(odom(stamp));self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        self.now=stamps[-1]
        selected=self.source.select_many('nav')
        self.assertEqual([b.ros_ns for b in selected],stamps)
        self.assertEqual([b.mono_ns for b in selected],stamps)
        self.assertEqual(self.source.select_many('nav'),[])
        self.assertEqual(initial.ros_ns,start)

    ## @brief Verify that consumed pending rows are pruned but future revisions and clock guards remain.
    def test_consumed_pending_rows_are_pruned_but_future_revisions_and_clock_guards_remain(self):
        start=self.now
        for i in range(300):
            stamp=start-(300-i)*1_000_000
            self.source.push(odom(stamp))
            self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        previous=self.source.select('nav')
        self.assertIsNotNone(previous)
        unpaired=start
        old=odom(unpaired);old.pose.pose.position.x=.01
        current=odom(unpaired);current.pose.pose.position.x=.02
        self.source.push(old);self.source.push(current)
        self.assertIsNone(self.source.select('nav'))
        self.assertEqual(list(self.source.pending),[old,current])
        transform=tf('camera_init','aft_mapped',unpaired);transform.transform.translation.x=.02
        self.buffer.set_transform(transform,'test')
        result=self.source.select_many('nav')
        self.assertEqual([b.ros_ns for b in result],[unpaired])
        self.assertAlmostEqual(result[0].map_vehicle[0][3],.02)
        # Converting a pose cannot renew its time or lose it from the scene.
        self.scene.bodies.extend([previous,*result]);self.live()
        self.assertEqual(self.scene.snapshot(self.now).body.ros_ns,unpaired)
        self.source.select('nav')
        self.assertEqual(len(self.source.pending),0)
        self.assertEqual(self.source.diagnostics['reason'],'READY')
        self.source.push(odom(unpaired-1))
        with self.assertRaisesRegex(ValueError,'ODOMETRY_TIME_RESET'):self.source.select_many('nav')

    ## @brief Verify that continuous input faster than history budget keeps live pose and capture.
    def test_continuous_input_faster_than_history_budget_keeps_live_pose_and_capture(self):
        self.cfg['frames']['max_state_skew_s']=.15
        self.cfg['frames']['scene_pair_batch_budget_s']=.01
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.source.push(odom(self.now));self.scene.bodies.append(self.source.select('nav'))
        self.live();read=self.source.read
        ## @brief Supply the synthetic costly read behavior used by this regression fixture; delegates to
        #   `read`.
        # @param msg Received ROS message; its original header/producer metadata remain authoritative.
        # @param nav Nav supplied to `read` by this helper.
        # @return The computed or retained `body` value.
        def costly_read(msg,nav):
            body=read(msg,nav)
            self.now+=12_000_000 # One verified pair already exceeds history budget.
            return body
        with patch.object(self.source,'read',side_effect=costly_read):
            for _ in range(60):
                start=self.now
                stamps=[start+i*10_000_000 for i in range(1,6)]
                for stamp in stamps:
                    self.source.push(odom(stamp))
                    self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
                    self.live(stamp)
                self.now=stamps[-1]
                selected=self.source.select_many('nav');self.scene.bodies.extend(selected)
                self.assertEqual(selected[-1].ros_ns,stamps[-1],
                    'History work must not starve the newest available exact pair')
                self.assertLessEqual(self.now-selected[-1].mono_ns,50_000_000)
                capture=self.now-40_000_000
                snapshot=self.scene.snapshot(self.now,capture)
                self.assertEqual(snapshot.body.mono_ns,capture)
                self.assertIsNotNone(snapshot.capture_support)

    ## @brief Verify that pair dropout cannot renew freshness.
    def test_pair_dropout_cannot_renew_freshness(self):
        self.live();self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.source.push(odom(self.now));self.scene.bodies.append(self.source.select('nav'))
        original=self.source.provider.last.mono_ns
        for _ in range(int(self.cfg['limits']['sensor_age_s']*100)+1):
            self.now+=10_000_000;self.live();self.source.push(odom(self.now))
            self.assertIsNone(self.source.select('nav'))
        self.assertEqual(self.source.provider.last.mono_ns,original)
        with self.assertRaisesRegex(ValueError,'STALE:body'):self.scene.snapshot(self.now)

    ## @brief Verify that cached odom owner avoids dds queries and rejects expiry.
    def test_cached_odom_owner_avoids_dds_queries_and_rejects_expiry(self):
        from mission.publisher_cache import EndpointCache
        from unittest.mock import Mock
        self.source.owner_cache=EndpointCache(('/state_estimation',),.5)
        self.source.owner_cache.refresh(lambda _:[NS(endpoint_gid=b'one')],lambda:self.now)
        self.node.get_publishers_info_by_topic=Mock(side_effect=AssertionError('unexpected DDS query'))
        self.source.push(odom(self.now));self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.assertEqual(len(self.source.select_many('nav')),1)
        for _ in range(100):self.assertEqual(self.source.select_many('nav'),[])
        self.now+=10_000_000
        self.source.push(odom(self.now));self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.assertEqual(self.source.select_many('nav')[-1].ros_ns,self.now)
        self.node.get_publishers_info_by_topic.assert_not_called()
        self.now+=500_000_001
        self.source.push(odom(self.now));self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        with self.assertRaisesRegex(ValueError,'PUBLISHER_CHECK_STALE'):self.source.select_many('nav')
        self.assertEqual(self.source.provider.fault,'')

    ## @brief Verify that scene history batch has count and elapsed limits.
    def test_scene_history_batch_has_count_and_elapsed_limits(self):
        self.source.provider.last=self.body(self.now)
        self.source.last_input_stamp=self.now+1
        self.cfg['frames']['scene_pair_batch_size']=3
        sample=self.body(self.now+1)
        with patch.object(self.source,'select',return_value=sample) as select:
            self.assertEqual(len(self.source.select_many('nav')),3)
            self.assertEqual(select.call_count,3)
        self.cfg['frames']['scene_pair_batch_size']=32
        self.cfg['frames']['scene_pair_batch_budget_s']=.01
        with patch.object(self.source,'select',return_value=sample) as select,\
                patch('mission.ros_scene.time.monotonic_ns',side_effect=[self.now,self.now+10_000_000,self.now+10_000_001]):
            self.assertEqual(len(self.source.select_many('nav')),1)
            self.assertEqual(select.call_count,1)
        self.assertIsNone(self.source._batch_odom_owner)

    ## @brief Verify that history expiring during lookup does not hide current pair.
    def test_history_expiring_during_lookup_does_not_hide_current_pair(self):
        start=self.now
        self.buffer.set_transform(tf('camera_init','aft_mapped',start),'test')
        self.source.push(odom(start));self.source.select('nav')
        old,current=start+5_000_000,start+2_000_000_000
        for stamp in (old,current):
            self.source.push(odom(stamp));self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        self.now=current;read=self.source.read
        ## @brief Compute delayed using `read` and the supplied data.
        # @param msg Received ROS message; its original header/producer metadata remain authoritative.
        #   Reads `header`.
        # @param nav Nav supplied to `read` by this helper.
        # @return The result produced by `read` after the preceding validation/projection steps.
        def delayed(msg,nav):
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if stamp==old:self.now+=20_000_000
            return read(msg,nav)
        with patch.object(self.source,'read',side_effect=delayed):selected=self.source.select_many('nav')
        self.assertEqual(selected[-1].ros_ns,current)
        self.assertEqual(self.source.provider.fault,'')

    ## @brief Verify that history discontinuity is not hidden by current pair reservation.
    def test_history_discontinuity_is_not_hidden_by_current_pair_reservation(self):
        start=self.now
        self.buffer.set_transform(tf('camera_init','aft_mapped',start),'test')
        self.source.push(odom(start));self.source.select('nav')
        for stamp,x in ((start+10_000_000,.26),(start+20_000_000,0.)):
            message=odom(stamp);message.pose.pose.position.x=x;self.source.push(message)
            transform=tf('camera_init','aft_mapped',stamp);transform.transform.translation.x=x
            self.buffer.set_transform(transform,'test')
        self.now=start+20_000_000
        with self.assertRaisesRegex(ValueError,'ODOMETRY_DISCONTINUITY'):self.source.select_many('nav')
        self.assertEqual(self.source.provider.fault,'ODOMETRY_DISCONTINUITY')

    ## @brief Verify that unusable old tf chains do not starve current exact pair.
    def test_unusable_old_tf_chains_do_not_starve_current_exact_pair(self):
        from mission.ros_scene import PairCandidateMismatch
        start=self.now
        self.buffer.set_transform(tf('camera_init','aft_mapped',start),'test')
        self.source.push(odom(start));self.source.select('nav')
        count=self.cfg['frames']['tf_lookup_attempts_per_tick']+1
        stamps=[start+i*10_000_000 for i in range(1,count+1)]
        for stamp in stamps:
            self.source.push(odom(stamp));self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        self.now=stamps[-1];read=self.source.read
        ## @brief Compute delayed chain using `read` and the supplied data.
        # @param msg Received ROS message; its original header/producer metadata remain authoritative.
        #   Reads `header`.
        # @param nav Nav supplied to `read` by this helper.
        # @return The result produced by `read` after the preceding validation/projection steps.
        # @throws PairCandidateMismatch when `old chain unavailable`.
        def delayed_chain(msg,nav):
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if stamp<stamps[-1]:raise PairCandidateMismatch('old chain unavailable')
            return read(msg,nav)
        with patch.object(self.source,'read',side_effect=delayed_chain):selected=self.source.select_many('nav')
        self.assertEqual([b.ros_ns for b in selected],[stamps[-1]])
        self.assertEqual(selected[0].mono_ns,stamps[-1])
        self.assertEqual(self.source.diagnostics['scene_batch']['current_pair_fallbacks'],1)

    ## @brief Verify that time reset latches and duplicate does not refresh.
    def test_time_reset_latches_and_duplicate_does_not_refresh(self):
        self.source.push(odom(self.now));self.source.push(odom(self.now))
        self.assertEqual(len(self.source.pending),2)
        self.source.push(odom(self.now-1))
        with self.assertRaisesRegex(ValueError,'TIME_RESET'):self.source.select('nav')
        self.assertEqual(self.source.provider.fault,'ODOMETRY_TIME_RESET')

    ## @brief Verify that clock read preemption does not invent monotonic reset.
    def test_clock_read_preemption_does_not_invent_monotonic_reset(self):
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.source.read(odom(self.now),'nav')
        stamp=self.now+4_000_000
        self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        reads=[self.now,self.now+40_000_000,self.now+40_000_000,self.now+40_000_100,
               self.now+40_000_200,self.now+40_000_300,self.now+40_000_300]
        clock=NS(now=lambda:NS(nanoseconds=next(ros)))
        ros=iter([self.now+39_000_000,self.now+40_000_000,self.now+40_000_200])
        with patch('mission.ros_scene.time.monotonic_ns',side_effect=reads),patch.object(self.node,'get_clock',return_value=clock):
            body=self.source.read(odom(stamp),'nav')
        self.assertEqual(body.mono_ns,stamp+50)
        self.assertEqual(self.source.diagnostics['clock_sample_span_ns'],100)
        self.assertEqual(self.source.provider.fault,'')

    ## @brief Verify that ambiguous clock interval cannot renew previous pair.
    def test_ambiguous_clock_interval_cannot_renew_previous_pair(self):
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        previous=self.source.read(odom(self.now),'nav')
        stamp=self.now+1
        self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        clock=NS(now=lambda:NS(nanoseconds=self.now+100))
        with patch('mission.ros_scene.time.monotonic_ns',side_effect=[self.now,self.now+100]*3),patch.object(self.node,'get_clock',return_value=clock):
            with self.assertRaisesRegex(ValueError,'BODY_CLOCK_SAMPLE_UNCERTAIN'):
                self.source.read(odom(stamp),'nav')
        self.assertIs(self.source.provider.last,previous)
        self.assertEqual(self.source.provider.fault,'')

    ## @brief Verify that confirmed mapped time regression still latches.
    def test_confirmed_mapped_time_regression_still_latches(self):
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.source.read(odom(self.now),'nav')
        stamp=self.now+40_000_000
        self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        clock=NS(now=lambda:NS(nanoseconds=self.now+310_000_000))
        with patch('mission.ros_scene.time.monotonic_ns',return_value=self.now+10_000_000),patch.object(self.node,'get_clock',return_value=clock):
            with self.assertRaisesRegex(ValueError,'ODOMETRY_TIME_RESET'):
                self.source.read(odom(stamp),'nav')
        self.assertEqual(self.source.provider.fault,'ODOMETRY_TIME_RESET')

    ## @brief Verify that history and attempts are bounded.
    def test_history_and_attempts_are_bounded(self):
        for i in range(600):self.source.push(odom(self.now+i))
        self.assertEqual(len(self.source.pending),512)
        self.now+=int(self.cfg['limits']['sensor_age_s']*1e9)+1000
        self.assertIsNone(self.source.select('nav'));self.assertEqual(len(self.source.pending),0)
        self.now+=1_000_000_000
        for i in range(20):
            self.source.push(odom(self.now-20+i))
            self.buffer.set_transform(tf('camera_init','aft_mapped',self.now-20+i),'test')
        with patch.object(self.buffer,'lookup_transform',return_value=tf('map','vehicle',self.now)),patch.object(self.source,'read',side_effect=TransformException('delayed')) as read:
            self.assertIsNone(self.source.select('nav'))
            self.assertEqual(read.call_count,self.cfg['frames']['tf_lookup_attempts_per_tick'])

    ## @brief Verify that old coherent geometry with fresh joint streams.
    def test_old_coherent_geometry_with_fresh_joint_streams(self):
        stamp=self.now-350_000_000
        self.live(stamp);self.scene.bodies.append(self.body(stamp));self.live()
        snapshot=self.scene.snapshot(self.now)
        self.assertEqual(snapshot.feedback_ns,stamp)
        self.assertEqual(snapshot.live_feedback_ns,self.now)
        validate_scene_data(snapshot.data(),self.cfg,self.now,'nav','arm')
        collision=Collision.__new__(Collision);collision.cfg=self.cfg;collision.environment_enabled=False
        collision.validated_scene(dict(scene_snapshot=snapshot.data(),navigation_session_id='nav',owner_session_id='arm',map_body=np.eye(4).tolist()),False)
        self.now+=501_000_000
        with self.assertRaisesRegex(ValueError,'STALE:live_arm'):self.scene.snapshot(self.now)
        with self.assertRaisesRegex(ValueError,'STALE'):validate_scene_data(snapshot.data(),self.cfg,self.now,'nav','arm')

    ## @brief Verify that live planning context is not a camera exposure at callback time.
    def test_live_planning_context_is_not_a_camera_exposure_at_callback_time(self):
        import threading
        from grasp_perception import Perception
        stamp=self.now-200_000_000
        self.live(stamp);self.scene.bodies.append(self.body(stamp));self.live()
        node=NS(publisher_cache=NS(reason=lambda _:''),lock=threading.Lock(),scene_buffer=self.scene,cfg=self.cfg,
                body_source=NS(provider=NS(fault='')),scene_error='SCENE_SNAPSHOT_SKEW')
        sample=Perception.sample_context(node,None,None)
        node.publisher_cache.reason=lambda _:'PUBLISHER_CHECK_STALE'
        with self.assertRaisesRegex(ValueError,'PUBLISHER_CHECK_STALE'):Perception.sample_context(node,None,None)
        node.publisher_cache.reason=lambda _:''
        self.assertEqual(sample['capture_ns'],stamp)
        self.assertEqual(sample['feedback_ns'],stamp)
        self.assertEqual(sample['odom_mono_ns'],stamp)
        validate_scene_data(sample['scene_snapshot'],self.cfg,self.now,'nav','arm')
        node.scene_error='ODOMETRY_OWNER_NOT_UNIQUE'
        with self.assertRaisesRegex(ValueError,'OWNER_NOT_UNIQUE'):Perception.sample_context(node,None,None)
        node.scene_error=''
        node.body_source.provider.fault='ODOMETRY_TIME_RESET'
        with self.assertRaisesRegex(ValueError,'TIME_RESET'):Perception.sample_context(node,None,None)

    ## @brief Verify that history does not bypass skew or owner change.
    def test_history_does_not_bypass_skew_or_owner_change(self):
        stamp=self.now-350_000_000
        self.live(stamp-60_000_000);self.scene.bodies.append(self.body(stamp));self.live()
        with self.assertRaisesRegex(ValueError,'SKEW'):self.scene.snapshot(self.now)
        self.scene=SceneBuffer(self.cfg);self.live(stamp);self.scene.bodies.append(self.body(stamp));self.live(owner='new')
        with self.assertRaisesRegex(ValueError,'EPOCH'):self.scene.snapshot(self.now)

    ## @brief Verify that live scene uses newest complete tuple without refreshing it.
    def test_live_scene_uses_newest_complete_tuple_without_refreshing_it(self):
        older=self.now-180_000_000;newer=self.now-100_000_000
        self.live(older);self.live()
        self.scene.bodies.extend([self.body(older),self.body(newer)])
        snapshot=self.scene.snapshot(self.now)
        self.assertEqual(snapshot.body.mono_ns,older)
        self.assertEqual(snapshot.feedback_ns,older)
        self.assertEqual(self.scene.selection['skipped_newer_incomplete'],1)
        validate_scene_data(snapshot.data(),self.cfg,self.now,'nav','arm')
        # Camera-only 150 ms can use the measured older joints, but keeps
        # their real timestamps and the pose at the actual exposure.
        image=self.scene.snapshot(self.now,newer)
        self.assertEqual(image.body.mono_ns,newer)
        self.assertEqual(image.feedback_ns,older)
        self.now+=round(self.cfg['limits']['sensor_age_s']*1e9)+1;self.live()
        with self.assertRaisesRegex(ValueError,'STALE:body'):self.scene.snapshot(self.now)

    ## @brief Verify that complete tuple cannot fall back across epoch.
    def test_complete_tuple_cannot_fall_back_across_epoch(self):
        older=self.now-180_000_000;newer=self.now-100_000_000
        self.live(older);self.live()
        previous=self.body(older)
        current=BodyPose(newer,newer,'new_nav','tf',np.eye(4).tolist(),np.eye(4).tolist())
        self.scene.bodies.extend([previous,current])
        with self.assertRaisesRegex(ValueError,'EPOCH'):self.scene.snapshot(self.now)

    ## @brief Verify that same geometry updates only real stream health not pose lease.
    def test_same_geometry_updates_only_real_stream_health_not_pose_lease(self):
        from mission.core import Mission
        stamp=self.now-200_000_000
        self.live(stamp);self.scene.bodies.append(self.body(stamp));self.live()
        data=dict(self.scene.snapshot(self.now).data(),observed_ns=stamp)
        mission=NS(cfg=self.cfg,inputs={},received={},state='WAIT_GOAL',input_rejections={})
        self.assertTrue(Mission.observe(mission,'scene',data,self.now/1e9))
        lease=mission.received['scene']
        self.now+=100_000_000;self.live()
        refreshed=dict(self.scene.snapshot(self.now).data(),observed_ns=stamp)
        self.assertTrue(Mission.observe(mission,'scene',refreshed,self.now/1e9))
        self.assertEqual(mission.received['scene'],lease)
        self.assertEqual(mission.inputs['scene']['body']['mono_ns'],stamp)
        self.assertEqual(mission.inputs['scene']['live_feedback_ns'],self.now)
        changed=copy.deepcopy(refreshed);changed['q7']=(1.,)*7
        self.assertFalse(Mission.observe(mission,'scene',changed,self.now/1e9))
        future=copy.deepcopy(refreshed);future['live_feedback_ns']=self.now+1_000_000
        self.assertFalse(Mission.observe(mission,'scene',future,self.now/1e9))
        self.now+=501_000_000
        self.assertFalse(Mission.observe(mission,'scene',refreshed,self.now/1e9))

    ## @brief Verify that modelled body epoch and tf mismatch still rejected.
    def test_modelled_body_epoch_and_tf_mismatch_still_rejected(self):
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test');self.source.push(odom(self.now))
        self.source.select('nav');self.now+=10_000_000
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test');self.source.push(odom(self.now))
        with self.assertRaisesRegex(ValueError,'EPOCH'):self.source.select('different-nav')

    ## @brief Verify that both node consumers use the pair buffer.
    def test_both_node_consumers_use_the_pair_buffer(self):
        from grasp_perception import Perception
        from grasp_mission import Coordinator
        output=[];observations={}
        backend=NS(compute_metrics={},readiness=lambda:dict(ready=True,reason='READY'),collision=NS(last_stats={}),sensors_ready=lambda:True,startup_checks=dict(geometry=True,yolo=True,graspnet=True,camera=True),camera_mode='standby')
        perception=NS(publisher_cache=NS(reason=lambda _:'',status=lambda _:{}),cfg=self.cfg,body_source=self.source,scene_buffer=self.scene,
            leg_reader=NS(status=lambda:dict(mode='test',projected=0,fallback=0)),leg_receive_stats={},
            navigation_session='nav',lock=contextlib.nullcontext(),scene_error='',backend=backend,
            reason='READY',busy=False,controlled_stop=False,r3_phase='',vision_cancel_complete=False,vision_reloading=False,last_request=0,request_session='',last_compute={},startup_checks=backend.startup_checks,
            health=NS(publish=lambda msg:output.append(json.loads(msg.data))),completed=queue.Queue(),
            get_logger=lambda:NS(info=lambda text:None))
        with patch('mission.ros_scene.BodyTransformBuffer',return_value=self.buffer),patch('mission.ros_scene.TransformListener'):
            coordinator_source=ROSBodySource(self.node,self.cfg)
        coordinator_scene=SceneBuffer(self.cfg)
        engine=NS(inputs={'nav':{'session_id':'nav'}},received={},state='IDLE',
            observe=lambda name,data,now:observations.update({name:data}))
        coordinator=NS(cfg=self.cfg,body_source=coordinator_source,scene_buffer=coordinator_scene,
            engine=engine,scene_error='',get_logger=lambda:NS(info=lambda text:None))
        perception.odometry_subscription=None;coordinator.odometry_subscription=None
        coordinator.owner_subscription=None
        perception.owner_subscription=None;perception.owner=lambda msg:None
        perception.native_leg_input=None;perception.mission_status_subscription=None
        perception.odom=lambda msg:Perception.odom(perception,msg)
        perception.mission_status=lambda msg:None
        perception.body_source.listener.tf_sub=None
        import threading
        perception.stop_event=threading.Event();perception.traceback_file=None
        perception.health_sequence=0;perception.health_stage_times={}
        perception.health_checkpoint=lambda stage:None
        perception.publish_completed=lambda:Perception.publish_completed(perception)
        start=self.now
        for i in range(100):
            self.now=start+i*10_000_000
            self.live();coordinator_scene.arm([0.]*7,self.now,'arm');coordinator_scene.leg([0.]*12,self.now)
            msg=odom(self.now)
            Perception.odom(perception,msg);Coordinator.base(coordinator,msg)
            if i>=8:self.buffer.set_transform(tf('camera_init','aft_mapped',self.now-80_000_000),'test')
            if i%2:continue
            Perception.tick(perception);Coordinator.refresh_scene(coordinator)
            if i>=8:
                self.assertTrue(output[-1]['ready'],output[-1])
                self.assertEqual(coordinator.scene_error,'')
                validate_scene_data(observations['scene'],self.cfg,self.now,'nav','arm')
        self.assertTrue(output[-1]['tf_pair']['selected_stamp_ns'])
        # Encoded worker output is published only while its request remains live.
        from mission.compute_cancel import ComputeCancellation
        perception.compute_cancel=ComputeCancellation();published=[]
        perception.results=NS(publish=lambda msg:published.append(msg.data))
        request=dict(id=42,session_id='session',operation='scan_pose',observed_ns=self.now)
        perception.compute_cancel.begin(request)
        result=dict(id=42,session_id='session',observed_ns=self.now,ok=True,trajectory={'points':[[0.]*7]*2})
        encoded=json.dumps(result)
        perception.completed.put((result,encoded));Perception.tick(perception)
        self.assertEqual(len(published),1)
        self.assertEqual(json.loads(published[0])['observed_ns'],self.now)
        perception.completed.put((result,encoded))
        perception.compute_cancel.observe(dict(session_id='session',observed_ns=self.now,state='BLOCKED'))
        Perception.tick(perception)
        self.assertEqual(len(published),1)

    ## @brief Verify that odometry tf pose mismatch is reported and not adopted.
    def test_odometry_tf_pose_mismatch_is_reported_and_not_adopted(self):
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        msg=odom(self.now);msg.pose.pose.position.x=1.
        self.source.push(msg)
        self.assertIsNone(self.source.select('nav'))
        self.assertEqual(self.source.diagnostics['candidate_reason'],'TF_ODOMETRY_REVISION_MISMATCH')

    ## @brief Verify that interpolated tf is not a received odometry pair.
    def test_interpolated_tf_is_not_a_received_odometry_pair(self):
        old=self.now-100_000_000
        self.buffer.set_transform(tf('camera_init','aft_mapped',old),'test')
        self.source.push(odom(old))
        self.source.push(odom(self.now-50_000_000))
        newer=tf('camera_init','aft_mapped',self.now);newer.transform.translation.x=.08
        self.buffer.set_transform(newer,'test')
        # tf2 can interpolate this absent sample, but its pose is not the
        # measured zero translation. Select the actual older matching pair.
        self.assertAlmostEqual(self.buffer.lookup_transform('map','aft_mapped',Time(nanoseconds=self.now-50_000_000)).transform.translation.x,.04)
        self.assertEqual(self.source.select('nav').ros_ns,old)

    ## @brief Verify that repeated stamp corrected odometry is retained.
    def test_repeated_stamp_corrected_odometry_is_retained(self):
        wrong=odom(self.now);wrong.pose.pose.position.x=.05
        self.source.push(wrong);self.source.push(odom(self.now))
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.assertEqual(self.source.select('nav').map_vehicle[0][3],0.)

    ## @brief Verify that mismatched new revision keeps original verified pair until expiry.
    def test_mismatched_new_revision_keeps_original_verified_pair_until_expiry(self):
        self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test');self.source.push(odom(self.now))
        body=self.source.select('nav');self.scene.bodies.append(body);self.live()
        self.now+=100_000_000;self.live()
        wrong=odom(self.now);wrong.pose.pose.position.x=.05
        self.source.push(wrong);self.buffer.set_transform(tf('camera_init','aft_mapped',self.now),'test')
        self.assertIsNone(self.source.select('nav'))
        self.assertEqual(self.scene.snapshot(self.now).body,body)
        self.assertGreater(self.source.diagnostics['candidate_position_error_m'],.001)
        self.now+=round(self.cfg['limits']['sensor_age_s']*1e9)+1;self.live()
        self.assertIsNone(self.source.select('nav'))
        with self.assertRaisesRegex(ValueError,'STALE:body'):self.scene.snapshot(self.now)

    ## @brief Verify that changed tf revision in buffer can fall back to older candidate.
    def test_changed_tf_revision_in_buffer_can_fall_back_to_older_candidate(self):
        old=self.now-20_000_000
        for stamp in (old,self.now):
            self.source.push(odom(stamp));self.buffer.set_transform(tf('camera_init','aft_mapped',stamp),'test')
        original=self.source.read
        from mission.ros_scene import PairCandidateMismatch
        ## @brief Compute lookup using `original` and the supplied data.
        # @param msg Received ROS message; its original header/producer metadata remain authoritative.
        #   Reads `header`.
        # @param session Identity of this component execution session.
        # @return The result produced by `original` after the preceding validation/projection steps.
        # @throws PairCandidateMismatch when `TF_ODOMETRY_REVISION_MISMATCH`.
        def lookup(msg,session):
            if msg.header.stamp==Time(nanoseconds=self.now).to_msg():raise PairCandidateMismatch('TF_ODOMETRY_REVISION_MISMATCH')
            return original(msg,session)
        with patch.object(self.source,'read',side_effect=lookup):
            self.assertEqual(self.source.select('nav').ros_ns,old)

if __name__=='__main__':unittest.main()
