/**
 * @file rars_auto_home_test.cpp
 * @brief Rars auto home test assertion fixtures and regression contracts.
 */
#include "rars_auto_home.hpp"
#include "rars_mission_stream.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>
#include <filesystem>
#include <fstream>
#include <unistd.h>
using namespace sim2real;
/**
 * @brief Construct a synthetic steady-clock instant at the supplied elapsed seconds for offline
 *   evidence checks.
 * @param[in] value Value value in the representation given by `double value`.
 * @return The `ArmTime` result computed from the accepted input values.
 */
ArmTime t(double value){return ArmTime{}+std::chrono::duration_cast<ArmClock::duration>(std::chrono::duration<double>(value));}
/**
 * @brief Journal state and value representation used by this component.
 */
struct Journal:AutoHomeJournal {
 int attempts=0,faults=0;bool writable=true;
 /**
  * @brief Record enable attempt.
  * @return Current `writable` value.
  */
 bool RecordEnableAttempt() override{++attempts;return writable;}
 /**
  * @brief Record fault.
  * @return Current `writable` value.
  */
 bool RecordFault(const std::string&) override{++faults;return writable;}
};
/**
 * @brief Transport state and value representation used by this component.
 */
struct Transport:AutoHomeTransport {
 rars_arm::JointState joints;rars_arm::CommunicationStatus comm;
 std::optional<rars_arm::FeedbackFrame> frame;
 std::optional<ArmTime> stream_start;
 ArmTime observed{};
 ArmClock::duration read_delay{};
 uint64_t sequence=0;
 int connects=0,enables=0,sends=0,disables=0;bool connect_ok=true,enable_ok=true,send_ok=true,read_ok=true,reset_on_enable=false,disable_ok=true;
 std::vector<rars_arm::RarsArm::MotorValues> targets;
 /**
  * @brief Construct Transport from the supplied dependencies and initial configuration.
  */
 Transport(){comm.connected=comm.feedback_received=true;for(size_t i=0;i<7;++i){joints.valid[i]=true;joints.motor_id[i]=i+1;joints.error[i]=0;joints.position[i]=.02F;}}
 /**
  * @brief Simulate connection and count the attempted transport operation.
  * @return Current `connect_ok` value.
  */
 bool Connect() override{++connects;comm.connected=connect_ok;return connect_ok;}
 /**
  * @brief Simulate motor enable and optionally invalidate feedback to exercise post-enable
  *   freshness checks.
  * @return Current `enable_ok` value.
  */
 bool Enable() override{++enables;comm.enabled=enable_ok;if(reset_on_enable){read_ok=false;comm.feedback_received=false;}if(enable_ok)joints.error.fill(1);return enable_ok;}
 /**
  * @brief Simulate motor disable and count attempts without interacting with a physical transport.
  * @return Current `disable_ok` value.
  */
 bool Disable() override{++disables;if(disable_ok)comm.enabled=false;return disable_ok;}
 /**
  * @brief Send the supplied command through this interface after its caller-side authority checks.
  * @param[in] target Target value or geometry evaluated by this operation; frame and ordering
  *   follow the declared type.
  * @return Current `send_ok` value.
  */
 bool Send(const rars_arm::RarsArm::MotorValues& target) override{
  ++sends;targets.push_back(target);
  if(send_ok&&!stream_start)stream_start=observed;
  return send_ok;
 }
 std::optional<ArmTime> ControlStreamStartedAt() const override{return stream_start;}
 /**
  * @brief Read the current accepted data through this transport or snapshot interface.
  * @param[in,out] out Out exposing `joints`, `frame`.
  * @param[out] communication Communication/watchdog evidence returned by the transport, with its
  *   original feedback age.
  * @param[out] observed_at Output host-steady-clock time sampled after the transport read.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Read(rars_arm::JointFeedback& out,rars_arm::CommunicationStatus& communication,ArmTime& observed_at) override {
  communication=comm;
  observed_at+=read_delay;
  observed=observed_at;
  if(!read_ok)return false;
  out.joints=joints;
  out.frame=frame?*frame:rars_arm::FeedbackFrame{++sequence,observed_at-comm.feedback_age};
  return true;
 }
 /**
  * @brief Read status from the current stored state.
  * @return Current `comm` value.
  */
 rars_arm::CommunicationStatus Status() const override{return comm;}
 /**
  * @brief Read error from the current stored state.
  * @return The result of `"mock_error"`.
  */
 std::string Error() const override{return "mock_error";}
};
/**
 * @brief Construct the arm HOME fixture with its automatic startup path explicitly enabled.
 * @return Current `c` value.
 */
AutoHomeConfig config(){AutoHomeConfig c;c.enabled=true;return c;}
/**
 * @brief Verify the configured startup delay precedes measured arm HOME readiness.
 * @param c C exposing `Tick`, `status`.
 */
void start(AutoHomeController& c){
 c.Tick(t(0));c.Tick(t(9.999));assert(c.status().state==AutoHomeState::STARTUP_DELAY);
 c.Tick(t(10));c.Tick(t(10.01));assert(!c.status().arm_home_ready);
 c.Tick(t(10.011));assert(c.status().arm_home_ready);
}

// A healthy-looking reply to enable must not authorize the mission or end startup.
void early_enable_feedback(){
 auto cfg=config();cfg.enable_feedback_grace_s=1.5;
 Transport tr;Journal j;AutoHomeController c(cfg,tr,j);
 int provider_calls=0;
 c.SetMissionProvider([&](ArmTime,const AutoHomeStatus&){++provider_calls;return std::nullopt;});
 c.Tick(t(0));c.Tick(t(10));
 tr.frame=rars_arm::FeedbackFrame{1,t(10.010)};
 c.Tick(t(10.200),true,true);
 assert(!c.status().arm_home_ready&&!c.status().feedback_ready&&tr.sends==1&&provider_calls==0);
 assert(c.status().feedback_stamp==t(10.010)&&!c.ReturnHome(t(10.201)));
 tr.read_ok=false;
 for(double now:{10.300,10.400,10.500}){
  c.Tick(t(now),true,true);
  assert(c.status().state==AutoHomeState::HOLD_HOME&&!c.status().feedback_ready&&provider_calls==0);
 }
 tr.read_ok=true;tr.frame=rars_arm::FeedbackFrame{2,t(10.509)};
 c.Tick(t(10.510),true,true);
 assert(c.status().arm_home_ready&&provider_calls==1);
 tr.read_ok=false;
 c.Tick(t(10.700),true,true);
 c.Tick(t(10.770),true,true);
 assert(c.status().state==AutoHomeState::FAULT_LATCHED);
 assert(c.status().last_error=="runtime_feedback_invalid_stale_or_watchdog");
}

void startup_boundaries(){
 auto cfg=config();cfg.enable_feedback_grace_s=1.5;
 Transport tr;Journal j;AutoHomeController c(cfg,tr,j);
 c.Tick(t(0));c.Tick(t(10));
 // A frame arriving between the owner's read and the first SDK send is early.
 tr.stream_start=t(10.205);
 c.Tick(t(10.200),true,true);
 tr.frame=rars_arm::FeedbackFrame{2,t(10.203)};
 c.Tick(t(10.210),true,true);
 assert(c.status().first_accepted_stamp==tr.stream_start&&!c.status().feedback_ready);
 tr.read_ok=false;
 for(double now:{10.4,10.6,10.8,11.,11.2,11.4,11.5}){
  c.Tick(t(now),true,true);
  assert(c.status().state==AutoHomeState::HOLD_HOME&&!c.status().arm_home_ready);
 }
 // The owner measures from enable, even though the SDK started 205 ms later.
 c.Tick(t(11.501),true,true);
 assert(c.status().state==AutoHomeState::FAULT_LATCHED);
 assert(c.status().last_error=="runtime_feedback_invalid_stale_or_watchdog");

 Transport old;Journal j2;AutoHomeController invalid(cfg,old,j2);
 invalid.Tick(t(0));invalid.Tick(t(10));old.stream_start=t(9);
 invalid.Tick(t(10.200),true,true);
 assert(invalid.status().state==AutoHomeState::FAULT_LATCHED);
 assert(invalid.status().last_error=="invalid_home_stream_start");
}
/**
 * @brief Verify startup with the assertions in this regression fixture.
 */
void startup(){
 Transport transport;Journal journal;AutoHomeController c(config(),transport,journal);
 c.Tick(t(0));c.Tick(t(9.999));assert(transport.enables==0&&transport.sends==0);
 c.Tick(t(10));assert(transport.enables==1&&journal.attempts==1&&transport.sends==0);
 for(int i=1;i<=100;++i)c.Tick(t(10+i*.01));
 assert(transport.enables==1);assert(transport.sends>=99&&transport.sends<=100);
 for(const auto& target:transport.targets)for(float value:target)assert(value==0); // includes gripper
 assert(c.status().arm_home_ready&&c.status().joints.position[6]==.02F);
 const auto accepted=c.status().accepted_stamp;c.Tick(t(11.001));assert(c.status().accepted_stamp==accepted);
 Transport delayed;delayed.comm.connected=false;delayed.connect_ok=false;Journal j;AutoHomeController waiting(config(),delayed,j);
 waiting.Tick(t(0));waiting.Tick(t(.2));assert(delayed.connects==1&&delayed.enables==0);
 delayed.connect_ok=true;waiting.Tick(t(1));waiting.Tick(t(1.01));waiting.Tick(t(11.0));assert(delayed.enables==0);
 waiting.Tick(t(11.01));assert(delayed.enables==1);
 Transport reset;Journal jr;AutoHomeController countdown(config(),reset,jr);countdown.Tick(t(0));
 reset.comm.connected=false;reset.connect_ok=false;countdown.Tick(t(9));reset.comm.connected=true;countdown.Tick(t(10));
 countdown.Tick(t(19.999));assert(reset.enables==0);countdown.Tick(t(20));assert(reset.enables==1);
 for(bool stm32:{false,true}){Transport tripped;Journal jt;AutoHomeController c(config(),tripped,jt);start(c);
  if(stm32)tripped.comm.stm32_watchdog_tripped=true;else tripped.comm.watchdog_tripped=true;
  assert(!c.PlannedDisable(true)&&tripped.disables==0&&c.status().state==AutoHomeState::FAULT_LATCHED&&jt.faults==1);
 }
 Transport ro;Journal jro;auto disabled=config();disabled.enabled=false;AutoHomeController readonly(disabled,ro,jro);
 readonly.Tick(t(0));readonly.Tick(t(100));assert(ro.enables==0&&ro.sends==0&&!readonly.status().arm_home_ready);
}
/**
 * @brief Verify readiness with the assertions in this regression fixture.
 */
void readiness(){
 for(int axis=0;axis<7;++axis)for(double sign:{-1.,1.}){
  Transport tr;Journal j;auto cfg=config();
  AutoHomeController c(cfg,tr,j);start(c);
  const double tolerance=cfg.home_tolerance_rad;
  tr.joints.position[axis]=sign*(tolerance-1e-6);c.Tick(t(10.02));assert(c.status().arm_home_ready);
  tr.joints.position[axis]=sign*(tolerance+1e-6);c.Tick(t(10.03));assert(!c.status().arm_home_ready);
 }

 for(int bad=0;bad<10;++bad){Transport tr;Journal j;AutoHomeController c(config(),tr,j);start(c);
  switch(bad){case 0:tr.read_ok=false;break;case 1:tr.joints.error[6]=0;break;
   case 2:tr.joints.error[6]=8;break;case 3:tr.joints.motor_id[6]=6;break;
   case 4:tr.joints.position[6]=std::numeric_limits<float>::quiet_NaN();break;
   case 5:tr.joints.velocity[6]=std::numeric_limits<float>::infinity();break;
   case 6:tr.comm.watchdog_tripped=true;break;case 7:tr.comm.stm32_watchdog_tripped=true;break;
   case 8:tr.comm.connected=false;break;case 9:tr.comm.enabled=false;break;}
  c.Tick(t(11.1));assert(!c.status().arm_home_ready&&c.status().state==AutoHomeState::FAULT_LATCHED);
  const int sent=tr.sends;c.Tick(t(12));c.Tick(t(50));assert(tr.enables==1&&tr.sends==sent);
 }
 Transport far;Journal j;AutoHomeController c(config(),far,j);start(c);
 far.joints.position[6]=.16F;c.Tick(t(10.02));assert(!c.status().arm_home_ready&&c.status().state==AutoHomeState::HOLD_HOME);
 far.joints.position[6]=.05F;c.Tick(t(10.03));assert(c.status().arm_home_ready);
 Transport stale;Journal js;AutoHomeController st(config(),stale,js);start(st);st.Tick(t(10.3));
 assert(st.status().state==AutoHomeState::FAULT_LATCHED&&!st.status().target_fresh);
 Transport failure;Journal jf;AutoHomeController failed(config(),failure,jf);start(failed);
 auto last=failed.status().accepted_stamp;failure.send_ok=false;failed.Tick(t(10.02));
 assert(!failed.status().target_fresh&&!failed.status().arm_home_ready&&failed.status().accepted_stamp==last);
 Transport enablefail;enablefail.enable_ok=false;Journal je;AutoHomeController ef(config(),enablefail,je);
 ef.Tick(t(0));ef.Tick(t(10));ef.Tick(t(20));assert(enablefail.enables==1&&ef.status().state==AutoHomeState::FAULT_LATCHED);
 Transport unwritable;Journal jw;jw.writable=false;AutoHomeController uw(config(),unwritable,jw);uw.Tick(t(0));uw.Tick(t(10));assert(unwritable.enables==1&&uw.status().state==AutoHomeState::HOLD_HOME);
 Transport postenable;postenable.reset_on_enable=true;Journal jp;AutoHomeController pe(config(),postenable,jp);
 pe.Tick(t(0));pe.Tick(t(10));pe.Tick(t(10.2));assert(pe.status().state==AutoHomeState::HOLD_HOME&&!pe.status().arm_home_ready&&postenable.sends==1);
 postenable.read_ok=true;postenable.comm.feedback_received=true;pe.Tick(t(10.3));assert(pe.status().arm_home_ready&&postenable.enables==1);
 Transport grace;grace.reset_on_enable=true;Journal jg;AutoHomeController g(config(),grace,jg);
 g.Tick(t(0));g.Tick(t(10));g.Tick(t(11.1));assert(g.status().state==AutoHomeState::FAULT_LATCHED&&grace.sends==0);
 Transport fifty;Journal j50;auto c50=config();c50.command_rate_hz=50;AutoHomeController hz50(c50,fifty,j50);start(hz50);
 hz50.Tick(t(10.015));assert(fifty.sends==1);hz50.Tick(t(10.02));assert(fifty.sends==2);
 Transport invalid;invalid.joints.valid[6]=false;Journal ji;AutoHomeController iv(config(),invalid,ji);iv.Tick(t(0));iv.Tick(t(10));iv.Tick(t(10.01));assert(invalid.enables==1&&!iv.status().arm_home_ready&&invalid.sends==1);
 iv.Tick(t(11.01));assert(iv.status().state==AutoHomeState::FAULT_LATCHED);
 // Real STM supplies no feedback until enable/stream: countdown must proceed.
 Transport missing;missing.read_ok=false;Journal jm;AutoHomeController miss(config(),missing,jm);miss.Tick(t(0));miss.Tick(t(9.999));assert(missing.enables==0);
 miss.Tick(t(10));assert(missing.enables==1);miss.Tick(t(10.01));assert(missing.sends==1&&!miss.status().arm_home_ready);
 miss.Tick(t(10.02));assert(missing.sends==2&&!miss.status().arm_home_ready);
 missing.read_ok=true;missing.comm.feedback_received=true;miss.Tick(t(10.03));assert(miss.status().arm_home_ready&&missing.enables==1);
 Transport silent;silent.read_ok=false;Journal jsi;AutoHomeController si(config(),silent,jsi);
 si.Tick(t(0));si.Tick(t(10));for(int i=1;i<=110;++i)si.Tick(t(10+i*.01));
 assert(si.status().state==AutoHomeState::FAULT_LATCHED&&!si.status().arm_home_ready&&silent.enables==1);
 const int silent_sends=silent.sends;si.Tick(t(50));assert(silent.sends==silent_sends&&silent.enables==1);
}
/**
 * @brief Verify incomplete startup frame with the assertions in this regression fixture.
 */
void incomplete_startup_frame(){
 // Reproduce real first SDK frame: v2 USB payload exists; no motor CAN IDs yet.
 Transport tr;tr.joints.motor_id.fill(0);tr.joints.valid.fill(false);tr.joints.position.fill(-12.5F);
 Journal j;AutoHomeController c(config(),tr,j);c.Tick(t(0));c.Tick(t(10));c.Tick(t(10.01));
 assert(tr.enables==1&&tr.sends==1&&!c.status().arm_home_ready&&c.status().state==AutoHomeState::HOLD_HOME);
 tr.joints.motor_id[0]=1;tr.joints.valid[0]=true;tr.joints.position[0]=.02F;c.Tick(t(10.02));
 assert(tr.sends==2&&!c.status().arm_home_ready);
 for(size_t i=0;i<7;++i){tr.joints.motor_id[i]=i+1;tr.joints.valid[i]=true;tr.joints.position[i]=.02F;}
 c.Tick(t(10.03));assert(c.status().arm_home_ready&&tr.enables==1);
 // Once complete feedback was established, loss of a motor is not startup grace.
 tr.joints.motor_id[6]=0;tr.joints.valid[6]=false;c.Tick(t(10.04));assert(c.status().state==AutoHomeState::FAULT_LATCHED);
 Transport forever;forever.joints.motor_id.fill(0);forever.joints.valid.fill(false);Journal jf;AutoHomeController f(config(),forever,jf);
 f.Tick(t(0));f.Tick(t(10));for(int i=1;i<=110;++i)f.Tick(t(10+i*.01));assert(f.status().state==AutoHomeState::FAULT_LATCHED&&forever.enables==1);
 // Real fault/nonfinite valid data/wrong ID cannot be hidden by incomplete peers.
 for(int bad=0;bad<3;++bad){Transport faulty;faulty.joints.motor_id.fill(0);faulty.joints.valid.fill(false);
  faulty.joints.motor_id[0]=bad==2?7:1;faulty.joints.valid[0]=true;
  if(bad==0)faulty.joints.error[0]=8;if(bad==1)faulty.joints.position[0]=std::numeric_limits<float>::quiet_NaN();
  Journal jf2;AutoHomeController fc(config(),faulty,jf2);fc.Tick(t(0));fc.Tick(t(10));
  if(bad==0)faulty.joints.error[0]=8; // Mock Enable sets normal status.
  fc.Tick(t(10.01));assert(fc.status().state==AutoHomeState::FAULT_LATCHED&&faulty.sends==0);
 }
}
/**
 * @brief Verify external timer jitter with the assertions in this regression fixture.
 */
void external_timer_jitter(){
 Transport tr;Journal j;AutoHomeController c(config(),tr,j);c.Tick(t(0),true,true);c.Tick(t(10),true,true);
 for(int i=1;i<=100;++i){const double jitter=i%2?.0002:-.0002;c.Tick(t(10+i*.01+jitter),true,true);}
 assert(tr.sends==100&&c.status().successful_sends==100&&tr.enables==1&&c.status().arm_home_ready);
 assert(c.status().last_send_gap_ms>9&&c.status().last_send_gap_ms<11);
 assert(c.status().max_send_gap_ms<11);
 const auto count=c.status().successful_sends;tr.send_ok=false;c.Tick(t(11.01),true,true);
 assert(c.status().successful_sends==count&&c.status().state==AutoHomeState::FAULT_LATCHED);
 // A delayed external callback sends once, without a catch-up burst.
 Transport slow;Journal js;AutoHomeController s(config(),slow,js);s.Tick(t(0),true,true);s.Tick(t(10),true,true);
 s.Tick(t(10.01),true,true);s.Tick(t(10.09),true,true);assert(slow.sends==2);
}
/**
 * @brief Verify journal with the assertions in this regression fixture.
 */
void journal(){
 auto directory=std::filesystem::temp_directory_path()/("rars-journal-"+std::to_string(getpid()));std::filesystem::create_directory(directory);
 const auto path=(directory/"state").string();
 auto bytes=[&]{std::ifstream f(path);return std::string(std::istreambuf_iterator<char>(f),{});};
 // Prior fault, same-boot attempt, and malformed historical record do not
 // prevent an explicit new session. Enable still occurs once per session.
 for(const std::string record:{"FAULT\nboot1\nruntime_watchdog\n","ENABLE_ATTEMPT\nboot1\n","invalid journal bytes"}) {
  {std::ofstream f(path);f<<record;}
  FileAutoHomeJournal logger(path,"boot1");Transport tr;AutoHomeController c(config(),tr,logger);
  assert(bytes()==record);c.Tick(t(0));assert(tr.enables==0);
  c.Tick(t(10));assert(tr.enables==1);c.Tick(t(10.01));c.Tick(t(10.011));assert(c.status().arm_home_ready);
  assert(bytes()=="ENABLE_ATTEMPT\nboot1\n");
  tr.comm.watchdog_tripped=true;c.Tick(t(10.02));
  assert(c.status().state==AutoHomeState::FAULT_LATCHED&&c.status().last_error=="runtime_watchdog");
  const int sends=tr.sends;c.Tick(t(100));assert(tr.enables==1&&tr.sends==sends);
  assert(bytes()=="FAULT\nboot1\nruntime_watchdog\n");
 }
 std::filesystem::remove_all(directory);
}

/**
 * @brief Verify control ports with the assertions in this regression fixture.
 */
void control_ports(){
 Transport tr;Journal j;AutoHomeController home(config(),tr,j);assert(!home.ReturnHome(t(0))&&tr.enables==0);start(home);
 const auto sends=tr.sends;assert(home.ReturnHome(t(10.011))&&home.ReturnHome(t(10.012))&&tr.enables==1&&tr.sends==sends);
 assert(!home.EmergencyDisable()&&tr.disables==0&&home.status().state==AutoHomeState::HOLD_HOME);
 auto c=config();c.emergency_disable_enabled=true;Transport eligible;Journal je;AutoHomeController arm(c,eligible,je);start(arm);
 assert(arm.EmergencyDisable()&&arm.EmergencyDisable()&&eligible.disables==1);const auto before=eligible.sends;
 arm.Tick(t(11));assert(arm.status().state==AutoHomeState::FAULT_LATCHED&&eligible.sends==before&&eligible.enables==1&&!arm.ReturnHome(t(11)));
 c.enabled=false;Transport ro;Journal jr;AutoHomeController readonly(c,ro,jr);assert(!readonly.EmergencyDisable()&&ro.disables==0);
}
/**
 * @brief Verify mission startup home with the assertions in this regression fixture.
 */
void mission_startup_home(){
 Transport tr;Journal j;AutoHomeController home(config(),tr,j);
 MissionStreamConfig cfg;cfg.lower.fill(-3);cfg.upper.fill(3);cfg.velocity.fill(1);
 MissionStream stream(cfg);
 home.SetMissionProvider([&](ArmTime now,const AutoHomeStatus& status)->std::optional<AutoHomeController::Command>{
  if(!stream.has_command())return std::nullopt;
  return stream.Tick(now,status,true);
 });
 tr.joints.position[0]=.5;home.Tick(t(0));home.Tick(t(10));home.Tick(t(10.01));
 assert(tr.targets.back()[0]==0&&!stream.has_command());
 assert(!stream.home6(home.status(),.15));
 tr.joints.position[0]=.05;home.Tick(t(10.02));
 assert(tr.targets.back()[0]==0&&stream.home6(home.status(),.15));
 // A rejected plan must not seize startup HOME.
 std::vector<std::array<float,7>> bad(2,tr.joints.position);bad[0][0]=2;
 assert(!stream.Start(1,"move",bad,t(10.02),home.status())&&!stream.has_command());
 home.Tick(t(10.03));assert(tr.targets.back()[0]==0);
 // First admitted plan transfers ownership; cancellation keeps its measured hold.
 std::vector<std::array<float,7>> path(2,tr.joints.position);
 assert(stream.Start(1,"move",path,t(10.03),home.status())&&stream.has_command());
 home.Tick(t(10.04));assert(tr.targets.back()[0]==.05f);
 tr.joints.position[0]=.06;stream.Cancel(home.status(),"test cancel");
 home.Tick(t(10.05));assert(tr.targets.back()[0]==.05f);
 assert(stream.home6(home.status(),.15)); // Within this legacy fixture tolerance.
 assert(!stream.home6(home.status(),.02)); // Outside a stricter, independent HOME tolerance.
}
/**
 * @brief Verify planned disable with the assertions in this regression fixture.
 */
void planned_disable(){
 Transport tr;Journal j;AutoHomeController c(config(),tr,j);start(c);
 assert(!c.PlannedDisable(false)&&tr.disables==0&&!c.planned_disable_attempted());
 const auto measured=c.status().joints.position;const auto stamp=c.status().accepted_stamp;
 assert(c.PlannedDisable(true)&&tr.disables==1&&j.faults==0&&c.status().state==AutoHomeState::PLANNED_DISABLED);
 assert(c.status().joints.position==measured&&c.status().accepted_stamp==stamp&&!c.status().arm_home_ready&&!c.status().target_fresh);
 const int sends=tr.sends;tr.read_ok=false;tr.comm.connected=false;
 for(int n=0;n<50;++n)c.Tick(t(20+n));
 assert(tr.enables==1&&tr.sends==sends&&c.status().state==AutoHomeState::PLANNED_DISABLED);
 assert(c.PlannedDisable(true)&&tr.disables==1&&!c.ReturnHome(t(80)));
 Transport failed;failed.disable_ok=false;Journal jf;AutoHomeController f(config(),failed,jf);start(f);
 assert(!f.PlannedDisable(true)&&f.status().state==AutoHomeState::PLANNED_DISABLE_FAILED&&jf.faults==0);
 const int before=failed.sends;f.Tick(t(100));assert(failed.sends==before&&failed.enables==1);assert(!f.PlannedDisable(true)&&failed.disables==1);
 Transport fault;Journal jfault;AutoHomeController prior(config(),fault,jfault);start(prior);prior.Fault("prior_fault");
 assert(!prior.PlannedDisable(true)&&fault.disables==0&&prior.status().state==AutoHomeState::FAULT_LATCHED);
 for(bool stm32:{false,true}){Transport tripped;Journal jt;AutoHomeController c(config(),tripped,jt);start(c);
  if(stm32)tripped.comm.stm32_watchdog_tripped=true;else tripped.comm.watchdog_tripped=true;
  assert(!c.PlannedDisable(true)&&tripped.disables==0&&c.status().state==AutoHomeState::FAULT_LATCHED&&jt.faults==1);
 }
 Transport ro;Journal jro;AutoHomeConfig cfg;AutoHomeController read_only(cfg,ro,jro);assert(!read_only.PlannedDisable(true)&&ro.disables==0);
 auto emergency=config();emergency.emergency_disable_enabled=true;Transport b;Journal jb;AutoHomeController ctl(emergency,b,jb);start(ctl);assert(ctl.PlannedDisable(true));assert(ctl.EmergencyDisable());assert(ctl.status().state==AutoHomeState::FAULT_LATCHED&&jb.faults==1);
}
/**
 * @brief Verify measured disable with the assertions in this regression fixture.
 */
void measured_disable(){
 Transport tr;Journal j;AutoHomeController c(config(),tr,j);start(c);
 assert(c.PlannedDisable(true,t(11)));
 c.Tick(t(11.01));assert(!c.planned_disable_physically_confirmed());
 tr.joints.error[0]=0;c.Tick(t(11.02));
 assert(!c.status().motors_enabled&&!c.planned_disable_physically_confirmed());
 tr.joints.error.fill(0);tr.comm.feedback_age=std::chrono::milliseconds(100);
 c.Tick(t(11.03));assert(!c.planned_disable_physically_confirmed()); // old feedback
 tr.comm.feedback_age=std::chrono::milliseconds(0);
 c.Tick(t(11.04));assert(c.planned_disable_physically_confirmed());
 tr.joints.valid[6]=false;c.Tick(t(11.05));assert(!c.planned_disable_physically_confirmed());
 tr.joints.valid[6]=true;tr.joints.error[6]=8;c.Tick(t(11.06));assert(!c.planned_disable_physically_confirmed());
 tr.joints.error[6]=0;c.Tick(t(11.07));assert(c.planned_disable_physically_confirmed());
 tr.read_ok=false;c.Tick(t(12));assert(!c.planned_disable_physically_confirmed());
 assert(tr.disables==1&&tr.enables==1);
}
/**
 * @brief Verify feedback frame identity with the assertions in this regression fixture.
 */
void feedback_frame_identity(){
 Transport tr;Journal journal;AutoHomeController home(config(),tr,journal);start(home);
 GraspAssessmentConfig geometry;geometry.enabled=true;
 MeasuredGripperControl gripper({},geometry,0.,1.,100.,.1);
 tr.joints.position[6]=.7F;
 tr.frame=rars_arm::FeedbackFrame{100,t(10.019)};
 tr.comm.valid_frames=100;
 home.Tick(t(10.02),true,true);
 assert(home.status().feedback_stamp==tr.frame->received_at&&home.status().feedback_sequence==100);
 gripper.Begin(t(10.02),home.status());
 assert(gripper.Update(t(10.02),home.status(),true,false));
 const double first_target=gripper.target();
 ArmTime provider_time;
 home.SetMissionProvider([&](ArmTime now,const AutoHomeStatus& status)->std::optional<AutoHomeController::Command>{
  provider_time=now;
  gripper.Update(now,status,true,false);
  return std::nullopt;
 });
 // The callback is delayed, and the receiver advances beyond the decoded frame.
 // The SDK's latest-frame age belongs to frame 104, not the decoded frame 101.
 tr.read_delay=std::chrono::milliseconds(31);
 tr.frame=rars_arm::FeedbackFrame{101,t(10.029)};
 tr.comm.valid_frames=104;
 tr.comm.feedback_age=std::chrono::milliseconds(29);
 home.Tick(t(10.03),true,true);
 assert(provider_time==t(10.03)+tr.read_delay);
 assert(home.status().feedback_stamp==tr.frame->received_at&&home.status().feedback_sequence==101);
 assert(home.status().communication.valid_frames==104&&std::abs(home.status().feedback_age_s-.032)<1e-8);
 assert(!gripper.failed()&&gripper.target()<first_target);
 // A frame received after timer entry is valid as of the post-read observation.
 tr.frame=rars_arm::FeedbackFrame{105,t(10.07)};
 home.Tick(t(10.06),true,true);
 assert(home.status().feedback_ready&&home.status().feedback_stamp==tr.frame->received_at&&!gripper.failed());
 const double last_target=gripper.target();
 tr.read_ok=false;
 tr.comm.valid_frames=200;
 home.Tick(t(10.08),true,true);
 assert(home.status().feedback_sequence==105&&home.status().feedback_stamp==tr.frame->received_at);
 assert(!gripper.failed()&&gripper.target()==last_target);
 home.Tick(t(10.2),true,true);
 assert(gripper.failed()&&gripper.reason()=="FEEDBACK_INVALID_OR_STALE");
 home.Tick(t(10.4),true,true);
 assert(!home.status().feedback_ready&&home.status().state==AutoHomeState::FAULT_LATCHED);
}
/**
 * @brief Verify delayed read deadlines with the assertions in this regression fixture.
 */
void delayed_read_deadlines(){
 for(bool return_home:{false,true}){
  Transport transport;Journal journal;AutoHomeController home(config(),transport,journal);start(home);
  const auto sends=transport.sends;
  const auto accepted=home.status().accepted_stamp;
  transport.read_delay=std::chrono::milliseconds(260);
  if(return_home){
   assert(!home.ReturnHome(t(10.02)));
   assert(!home.status().target_fresh&&transport.sends==sends);
  }else{
   home.Tick(t(10.02),true,true);
   assert(home.status().state==AutoHomeState::FAULT_LATCHED);
   assert(home.status().last_error=="home_target_stream_stale");
   assert(home.status().accepted_stamp==accepted&&transport.sends==sends);
  }
 }
 Transport transport;Journal journal;AutoHomeController home(config(),transport,journal);start(home);
 transport.read_delay=std::chrono::milliseconds(31);
 home.Tick(t(10.02),true,true);
 assert(home.status().accepted_stamp==t(10.02)+transport.read_delay);
 assert(std::abs(home.status().last_send_gap_ms-41.)<1e-6);
}
/**
 * @brief Run the assertions and fixtures for rars auto home contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(){startup_boundaries();early_enable_feedback();delayed_read_deadlines();feedback_frame_identity();measured_disable();planned_disable();mission_startup_home();control_ports();startup();readiness();incomplete_startup_frame();external_timer_jitter();journal();std::cout<<"PASS AUTO HOME mock: coherent feedback and command deadlines under delay, delay/reconnect, enable once, seven zeros, continuous stream, measured readiness, stale/send/disabled/ID/NaN/watchdogs, per-session fault latch and restart without journal guard; no hardware\n";}
