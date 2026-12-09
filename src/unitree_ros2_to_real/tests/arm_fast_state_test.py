## @file arm_fast_state_test.py
# @brief Typed/YAML snapshot parity and ownership negatives; no ROS graph or hardware.
"""Typed/YAML snapshot parity and ownership negatives; no ROS graph or hardware."""
import json,math,sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.arm_fast_state import to_mapping,to_mapping_batch,from_mapping,REJECTION_DEFAULTS
from rclpy.serialization import serialize_message,deserialize_message
from rars01_state_interfaces.msg import ArmFastState

## @brief Check arm fast state contracts, including consumers keep same history and latest grip state, batch
#   retains all causal history and latest authority fields, invalid historical schema or text rejects entire
#   batch.
class Tests(unittest.TestCase):
    ## @brief Verify that consumers keep same history and latest grip state.
    def test_consumers_keep_same_history_and_latest_grip_state(self):
        import threading,time
        from unittest.mock import patch
        from grasp_mission import Coordinator
        from grasp_perception import Perception
        from mission.scene import SceneBuffer
        from subscription_batch_test import Handle
        now=time.monotonic_ns()
        cfg={'frames':{'arm_history_depth':32},'execution':{'heartbeat_ttl_s':.25}}
        for feedback in (True,False):
            messages=[]
            for i in range(8):
                value=self.payload()
                value.update(observed_ns=now-(8-i)*1_000_000,frame_received_ns=now-(8-i)*1_000_000,
                    owner_session_id='old' if i<2 else 'new',q=[.01*i]*7,
                    feedback_ready=feedback if i==7 else i%3!=0,
                    gripper_command_active=i<7,grasp_assessment='UNKNOWN' if i==7 else 'GRASPED')
                messages.append(from_mapping(value))
            for consumer,module in ((Coordinator,'grasp_mission'),(Perception,'grasp_perception')):
                outcomes=[]
                for decode in (lambda batch:[to_mapping(m) for m in batch],to_mapping_batch):
                    observed=[]
                    engine=NS(state='IDLE',received={},inputs={},input_rejections={},
                        observe=lambda name,value,at:observed.append(value) or True)
                    node=NS(cfg=cfg,arm_state_transport='typed',owner_topic='owner',topics={'owner':'owner'},
                        gids={'owner':b'a'},gid_since={'owner':0},engine=engine,
                        owner_subscription=NS(handle=Handle(messages[1:]),msg_type=object,raw=False),
                        scene_buffer=SceneBuffer(cfg),home_owner=None,lock=threading.Lock(),backend=None,
                        publisher_cache=NS(unique=lambda *args:True),
                        get_publishers_info_by_topic=lambda _:[NS(endpoint_gid=b'a')],
                        observe_gripper=lambda value:None)
                    with patch(module+'.to_mapping_batch',side_effect=decode),patch(module+'.time.monotonic_ns',return_value=now):
                        if consumer is Coordinator:consumer.observe(node,'owner',messages[0],None)
                        else:consumer.owner(node,messages[0])
                    outcomes.append((list(node.scene_buffer.arms),node.home_owner,observed))
                self.assertEqual(outcomes[0],outcomes[1])
                latest=outcomes[1][2][-1] if consumer is Coordinator else outcomes[1][1]
                self.assertFalse(latest['gripper_command_active'])
                self.assertEqual(latest['grasp_assessment'],'UNKNOWN')

    ## @brief Verify that batch retains all causal history and latest authority fields.
    def test_batch_retains_all_causal_history_and_latest_authority_fields(self):
        rows=[]
        for i in range(32):
            value=self.payload()
            value.update(observed_ns=100+i,frame_received_ns=80+i,
                owner_session_id='old' if i<4 else 'current',feedback_ready=i%5!=0,
                q=[float(i)]*7,mission_error='fault' if i==31 else '',
                gripper_command_active=i<31,grasp_assessment='UNKNOWN' if i==31 else 'GRASPED')
            rows.append(deserialize_message(serialize_message(from_mapping(value)),ArmFastState))
        old=[to_mapping(row) for row in rows];new=to_mapping_batch(rows)
        self.same(old[-1],new[-1])
        for before,after in zip(old[:-1],new[:-1]):
            self.same({key:before[key] for key in after},after)
        rows[0].q[0]=999.
        self.assertEqual(new[0]['q'][0],0.)
        self.assertEqual(new[-1]['mission_error'],'fault')
        self.assertFalse(new[-1]['gripper_command_active'])
        self.same(to_mapping(rows[-1]),to_mapping_batch(rows[-1:])[0])

    ## @brief Verify that invalid historical schema or text rejects entire batch.
    def test_invalid_historical_schema_or_text_rejects_entire_batch(self):
        for index in (0,1,2):
            for field,value,reason in (('schema_version',999,'SCHEMA'),('mission_error','x'*2_000_001,'oversized')):
                rows=[from_mapping(self.payload()) for _ in range(3)]
                setattr(rows[index],field,value)
                with self.assertRaisesRegex(ValueError,reason):to_mapping_batch(rows)

    ## @brief Supply the synthetic payload behavior used by this regression fixture; delegates to
    #   `yaml.safe_load`.
    # @return The computed or retained `value` value.
    def payload(self):
        value=yaml.safe_load((Path(__file__).with_name('fixtures')/'arm_owner_state.yaml').read_text())
        value.update(REJECTION_DEFAULTS)
        value['owner_session_id']='owner-test';value['grasp_assessment']='UNKNOWN';value['grasp_assessment_reason']='';return value
    ## @brief Supply the synthetic same behavior used by this regression fixture; delegates to `isinstance`.
    # @param a Operand used by `isinstance(a, dict)`; keep the coordinate convention and units required by
    #   that expression.
    # @param b Operand used by `self.assertEqual(a.keys(), b.keys())`; keep the coordinate convention and
    #   units required by that expression.
    def same(self,a,b):
        if isinstance(a,dict):
            self.assertEqual(a.keys(),b.keys())
            for k in a:self.same(a[k],b[k])
        elif isinstance(a,list):
            self.assertEqual(len(a),len(b))
            for x,y in zip(a,b):self.same(x,y)
        elif isinstance(a,float) and math.isnan(a):self.assertTrue(math.isnan(b))
        else:self.assertEqual(a,b)
    ## @brief Verify that wire parity and conditional accepted target.
    def test_wire_parity_and_conditional_accepted_target(self):
        for accepted in (False,True):
            a=self.payload()
            if accepted:a.update(accepted_ns=2**63+11,accepted_target=[.125]*6)
            else:a.pop('accepted_ns',None);a.pop('accepted_target',None)
            a['observed_ns']=2**63+1;a['q'][0]=float('nan');a['dq'][1]=float('inf')
            a['torque'][2]=-float('inf')
            msg=deserialize_message(serialize_message(from_mapping(a)),ArmFastState)
            self.same(a,to_mapping(msg))
    ## @brief Verify that all assessment results survive wire transport.
    def test_all_assessment_results_survive_wire_transport(self):
        for state in ('GRASPED','NOT_GRASPED','UNKNOWN'):
            value=self.payload();value.update(grasp_assessment=state,grasp_assessment_reason='sampled torque/width')
            msg=deserialize_message(serialize_message(from_mapping(value)),ArmFastState)
            result=to_mapping(msg)
            self.assertEqual(result['grasp_assessment'],state)
            self.assertEqual(result['grasp_assessment_reason'],value['grasp_assessment_reason'])
            self.assertIsNone(result['object_grasped']) # Preliminary result never becomes physical certainty.

    ## @brief Verify that wire snapshot can be embedded in compute json.
    def test_wire_snapshot_can_be_embedded_in_compute_json(self):
        value=self.payload()
        value.update(accepted_ns=123,accepted_target=[.125]*6)
        msg=deserialize_message(serialize_message(from_mapping(value)),ArmFastState)
        decoded=to_mapping(msg)
        request={'operation':'scan','owner':decoded}
        restored=json.loads(json.dumps(request,allow_nan=False))
        self.assertEqual(restored,request)
        for key in ('motor_ids','motor_id','motor_status'):
            self.assertTrue(all(type(x) is int for x in decoded[key]))
        for key in ('q','dq','torque','accepted_target'):
            self.assertTrue(all(type(x) is float for x in decoded[key]))

    ## @brief Verify that rejection survives typed serialization.
    def test_rejection_survives_typed_serialization(self):
        value=self.payload()
        value.update(rejected_plan_id=2**63+2,rejected_session_id='mission',
            rejected_owner_session_id='owner-test',rejected_navigation_session_id='nav',
            rejected_goal_revision=9,rejected_ns=10**12,rejection_reason='start mismatch')
        self.same(value,to_mapping(deserialize_message(serialize_message(from_mapping(value)),ArmFastState)))

    ## @brief Verify that version rejected.
    def test_version_rejected(self):
        msg=from_mapping(self.payload());msg.schema_version=999
        with self.assertRaisesRegex(ValueError,'SCHEMA'):to_mapping(msg)
    ## @brief Verify that oversized text rejected.
    def test_oversized_text_rejected(self):
        msg=from_mapping(self.payload());msg.mission_error='x'*2_000_001
        with self.assertRaisesRegex(ValueError,'oversized'):to_mapping(msg)
    ## @brief Verify that duplicate and restarted owner not admitted.
    def test_duplicate_and_restarted_owner_not_admitted(self):
        from grasp_mission import Coordinator
        payload=self.payload();payload['observed_ns']=300
        for publishers,old_gid,minimum in [([],None,0),([NS(endpoint_gid=b'a'),NS(endpoint_gid=b'b')],None,0),([NS(endpoint_gid=b'a')],b'a',400)]:
            received={'owner':1};calls=[]
            node=NS(cfg={'frames':{'arm_history_depth':32}},arm_state_transport='typed',topics={'owner':'test'},gids={} if old_gid is None else {'owner':old_gid},gid_since={'owner':minimum},get_publishers_info_by_topic=lambda _:publishers,engine=NS(received=received,state='IDLE',input_rejections={},observe=lambda *x:calls.append(x)))
            Coordinator.observe(node,'owner',from_mapping(payload),None)
            self.assertFalse(calls)
            # Existing valid state survives a delayed sample without renewed
            # receipt time, exactly as on the legacy path; its TTL still ages.
            if old_gid is None:self.assertNotIn('owner',received)
            else:self.assertEqual(received,{'owner':1})

if __name__=='__main__':unittest.main()
