## @file sequence_readiness_wait_test.py
# @brief Exercise actual orchestration with mocked output; no ROS, SDK or actuators.
"""Exercise actual orchestration with mocked output; no ROS, SDK or actuators."""
import os
from pathlib import Path
import subprocess
import shlex
import tempfile


## @brief Verify that actual sequence tick keeps discovery parallel and resets quiet time.
def test_actual_sequence_tick_keeps_discovery_parallel_and_resets_quiet_time():
    package=Path(__file__).resolve().parents[1]
    root=package.parents[3]
    build=root/'build_mission/unitree_legged_real'
    source=(package/'src/go2_r3_commissioning.cpp').read_text()
    body=source.split(' void SequenceTick(SafetyTime now) {',1)[1].split(' void Trigger(',1)[0]
    code=r'''
#include "r3_commissioning.hpp"
#include "output_lease.hpp"
#include <cassert>
#include <memory>
using namespace sim2real;
SafetyTime at(double s){return SafetyTime{}+std::chrono::duration_cast<SafetyClock::duration>(std::chrono::duration<double>(s));}
struct FakeSupervisor {
 bool active=true,released=true,ready=false,fault=false;
 bool remote_sequence_active(){return active;}
 bool SportReleased(SafetyTime){return released;}
 bool preoutput_readiness_waiting(){return !ready&&!fault;}
 R3SequenceAction RemoteSequenceNext(SafetyTime){return ready?R3SequenceAction::ENABLE_OUTPUT:R3SequenceAction::NONE;}
 R3Reply Dispatch(SystemEvent,SafetyTime){return {true,"mock"};}
 void Fault(const std::string&,SafetyTime){fault=true;active=false;}
};
struct FakeWorker{bool busy(){return false;}};
struct FakeRt{bool Ready(){return true;}};
struct FakeMemoryLock{bool ready=true;bool allows_control(){return ready;}};
struct Node {
 FakeSupervisor facts;FakeSupervisor* supervisor_=&facts;
 LowCmdDiscoveryWait wait{20.,.5};LowCmdDiscoveryWait* lowcmd_wait_=&wait;
 FakeWorker worker;FakeWorker* sdk_worker_=&worker;FakeRt* policy_rt_=nullptr;
 FakeMemoryLock memory_lock_;
 bool output_=false,read_only_=false,automatic_sequence_=true,sdk_release_pending_=false;
 size_t publishers=1;int output_calls=0,release_calls=0;
 std::string sequence_message_,network_interface_,output_lock_;
 std::unique_ptr<OutputLease> lease_;
 size_t count_publishers(const char*){return publishers;}
 void StartSdk(bool,SafetyTime){++release_calls;}
 R3Reply SetOutput(bool enabled,SafetyTime){++output_calls;output_=enabled;return {true,"mock output"};}
 void SequenceTick(SafetyTime now){
'''+body+r'''
};
int main(){
 Node unlocked;unlocked.facts.ready=true;unlocked.publishers=0;unlocked.memory_lock_.ready=false;
 unlocked.SequenceTick(at(0));unlocked.SequenceTick(at(1));
 assert(!unlocked.output_&&unlocked.output_calls==0&&!unlocked.wait.active());
 unlocked.memory_lock_.ready=true;unlocked.SequenceTick(at(1.5));assert(!unlocked.output_);
 unlocked.SequenceTick(at(2));assert(unlocked.output_&&unlocked.output_calls==1);
 Node parallel;parallel.SequenceTick(at(0));assert(parallel.wait.active()&&!parallel.output_);
 parallel.publishers=0;parallel.SequenceTick(at(1));assert(!parallel.output_);
 parallel.facts.ready=true;parallel.SequenceTick(at(1.5));
 assert(parallel.output_&&parallel.output_calls==1&&parallel.release_calls==0);
 Node timeout;timeout.facts.ready=true;timeout.SequenceTick(at(0));timeout.SequenceTick(at(20));
 assert(timeout.facts.fault&&!timeout.output_&&timeout.output_calls==0);
 Node quiet;quiet.publishers=0;quiet.facts.ready=true;quiet.SequenceTick(at(0));
 quiet.facts.released=false;quiet.SequenceTick(at(.4));assert(!quiet.output_);
 quiet.facts.released=true;quiet.SequenceTick(at(.5));assert(!quiet.output_);
 quiet.SequenceTick(at(1));assert(quiet.output_&&quiet.output_calls==1);
}
'''
    env=dict(os.environ)
    env['LD_LIBRARY_PATH']=str(build)+':'+env.get('LD_LIBRARY_PATH','')
    flags=(build/'CMakeFiles/r3_commissioning_test.dir/flags.make').read_text()
    includes=shlex.split(next(line.split('=',1)[1] for line in flags.splitlines() if line.startswith('CXX_INCLUDES =')))
    with tempfile.TemporaryDirectory() as tmp:
        cpp=Path(tmp)/'test.cpp';exe=Path(tmp)/'test';cpp.write_text(code)
        subprocess.run(['g++','-std=c++20',str(cpp),*includes,'-I'+str(package/'include'),'-L'+str(build),
            '-lreal_r3_commissioning','-lyaml-cpp','-o',str(exe)],check=True)
        subprocess.run([str(exe)],env=env,check=True)
