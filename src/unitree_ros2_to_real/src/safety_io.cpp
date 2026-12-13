/**
 * @file safety_io.cpp
 * @brief Safety io component implementation and executable support.
 */
#include "safety_io.hpp"
#include <cmath>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <bit>
#include "gamepad.hpp"

namespace sim2real {
static_assert(sizeof(unitree::common::xKeySwitchUnion)==2);
static_assert(sizeof(unitree::common::xRockerBtnDataStruct)==40);
static_assert(sizeof(unitree::common::REMOTE_DATA_RX)==40);
static_assert(offsetof(unitree::common::xRockerBtnDataStruct,btn)==2);
static_assert(offsetof(unitree::common::xRockerBtnDataStruct,lx)==4);
namespace {
/**
 * @brief Require original evidence age to be nonnegative and within the seconds timeout.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @param[in] stamp Stamp value in the representation given by `SafetyTime stamp`.
 * @param[in] timeout Configured timeout in the duration type or units of this interface.
 * @return The result of `age>=0 && age<=timeout`.
 */
bool FreshAge(SafetyTime now, SafetyTime stamp, double timeout) {
 const double age=std::chrono::duration<double>(now-stamp).count();
 return age>=0 && age<=timeout;
}
/**
 * @brief Load a named finite strictly positive scalar from YAML.
 * @param[in] value Value value in the representation given by `double value`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
void Positive(double value) {
 if(!std::isfinite(value)||value<=0) throw std::invalid_argument("Timeout/hold must be finite and positive");
}
constexpr std::array<const char*,16> buttons{"R1","L1","start","select","R2","L2","F1","F2","A","B","X","Y","up","right","down","left"};
}
/**
 * @brief Construct RemoteSafety from the supplied dependencies and initial configuration.
 * @param[in] hold_s Time value in seconds used for hold.
 * @param[in] stale_s Time value in seconds used for stale.
 */
RemoteSafety::RemoteSafety(double hold_s,double stale_s):hold_s_(hold_s),stale_s_(stale_s) { Positive(hold_s);Positive(stale_s); }
/**
 * @brief Validate and retain a newly received input while preserving ordering information.
 * @param[in] raw Raw value in the representation given by `std::span<const uint8_t> raw`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return Current `valid_` value.
 */
bool RemoteSafety::Receive(std::span<const uint8_t> raw,SafetyTime now) {
 if(seen_ && (!valid_ || !FreshAge(now,stamp_,stale_s_))) holding_=false;
 seen_=true; stamp_=now; valid_=false;
 status_.button_mask=0; status_.decoded_buttons.clear();
 status_.lx=status_.rx=status_.ly=0;
 if(raw.size()==40) {
  unitree::common::REMOTE_DATA_RX rx{};
  std::memcpy(&rx.RF_RX,raw.data(),40);
  const auto& r=rx.RF_RX;
  valid_=std::isfinite(r.lx)&&std::isfinite(r.rx)&&std::isfinite(r.ry)&&std::isfinite(r.L2)&&std::isfinite(r.ly);
  if(valid_) {
   status_.lx=r.lx;status_.rx=r.rx;status_.ly=r.ly;
   status_.button_mask=r.btn.value;
   for(unsigned i=0;i<16;++i) if(r.btn.value&(uint16_t(1)<<i)) {
    if(!status_.decoded_buttons.empty()) status_.decoded_buttons+='+';
    status_.decoded_buttons+=buttons[i];
   }
   chord_=(r.btn.value & takeover_button_mask)==takeover_button_mask;
   if(!chord_) { holding_=false; fired_=false; }
   else if(!holding_ && !fired_) { holding_=true; hold_start_=now; }
  }
 }
 if(!valid_) { chord_=false; holding_=false; }
 status_.remote_valid=valid_; status_.remote_age_ms=0;
 status_.takeover_hold_active=holding_;
 status_.takeover_request_latched=fired_;
 return valid_;
}
/**
 * @brief Re-evaluate remote age and consume a fresh qualified held takeover chord once.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool RemoteSafety::Poll(SafetyTime now) {
 status_.remote_age_ms=seen_?std::chrono::duration<double,std::milli>(now-stamp_).count():-1;
 status_.remote_valid=seen_&&valid_&&FreshAge(now,stamp_,stale_s_);
 if(!status_.remote_valid) holding_=false;
 status_.takeover_hold_active=holding_;
 if(status_.remote_valid && chord_ && holding_ && !fired_ &&
    std::chrono::duration<double>(now-hold_start_).count()>=hold_s_) {
  fired_=true; holding_=false;
  status_.takeover_hold_active=false; status_.takeover_request_latched=true;
  return true;
 }
 status_.takeover_request_latched=fired_;
 return false;
}
/**
 * @brief Return the diagnostic label for the low-level safety state.
 * @param[in] s S value in the representation given by `SafetyState s`.
 * @return The formatted or selected text value defined by this operation.
 */
const char* StateName(SafetyState s) {
 switch(s) {
 case SafetyState::DISARMED:return "DISARMED";
 case SafetyState::TAKEOVER_REQUESTED:return "TAKEOVER_REQUESTED";
 case SafetyState::PRECHECK:return "PRECHECK";
 case SafetyState::SPORT_RELEASE_REQUIRED:return "SPORT_RELEASE_REQUIRED";
 case SafetyState::SPORT_RELEASE_VERIFIED:return "SPORT_RELEASE_VERIFIED";
 case SafetyState::HOLD_READY:return "HOLD_READY";
 case SafetyState::RL_READY:return "RL_READY";
 case SafetyState::FAULT_LATCHED:return "FAULT_LATCHED";
 } return "UNKNOWN";
}
/**
 * @brief Collect the currently unsatisfied readiness or authority conditions.
 * @return Current `out` value.
 */
std::vector<std::string> SafetyReadiness::Blockers() const {
 std::vector<std::string> out;
 /**
  * @def CHECK
  * @brief Append a readiness-member name when its boolean value is false.
  * @param x Boolean readiness member whose token spelling is the blocker diagnostic.
  */
 #define CHECK(x) if(!x) out.emplace_back(#x)
 CHECK(model_loaded); CHECK(config_valid); CHECK(lowstate_fresh); CHECK(motor_state_valid);
 CHECK(remote_fresh); CHECK(arm_feedback_ready); CHECK(arm_target_ready); CHECK(transport_ready);
 CHECK(explicit_output_enable); CHECK(no_fault);
 #undef CHECK
 return out;
}
/**
 * @brief Construct SafetyFsm from the supplied dependencies and initial configuration.
 * @param[in] timeout Configured timeout in the duration type or units of this interface.
 */
SafetyFsm::SafetyFsm(double timeout):sport_timeout_s_(timeout) { Positive(timeout); }
/**
 * @brief Replace the configured sport timeout.
 * @param[in] timeout_s Maximum permitted wait or age in seconds.
 */
void SafetyFsm::SetSportTimeout(double timeout_s) { Positive(timeout_s); sport_timeout_s_=timeout_s; }
/**
 * @brief Record takeover intent from DISARMED when no fault is latched.
 */
void SafetyFsm::TakeoverRequest() { if(!fault_ && state_==SafetyState::DISARMED) state_=SafetyState::TAKEOVER_REQUESTED; }
/**
 * @brief Observe sport mode.
 * @param[in] mode Mode value in the representation given by `SportMode mode`.
 * @param[in] received Received value in the representation given by `SafetyTime received`.
 */
void SafetyFsm::ObserveSportMode(SportMode mode,SafetyTime received) { sport_=mode;sport_seen_=true;sport_stamp_=received; }
/**
 * @brief Require actually observed Sport RELEASED evidence within its original receipt-age limit.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return The result of
 *   `sport_seen_&&sport_==SportMode::RELEASED&&FreshAge(now,sport_stamp_,sport_timeout_s_)`.
 */
bool SafetyFsm::Released(SafetyTime now) const { return sport_seen_&&sport_==SportMode::RELEASED&&FreshAge(now,sport_stamp_,sport_timeout_s_); }
/**
 * @brief Latch the supplied failure and revoke the affected control authority.
 */
void SafetyFsm::Fault() { fault_=true;state_=SafetyState::FAULT_LATCHED; }
/**
 * @brief Return to DISARMED only when no fault is latched.
 */
void SafetyFsm::Disarm() { if(!fault_) state_=SafetyState::DISARMED; }
/**
 * @brief Collect the currently unsatisfied readiness or authority conditions.
 * @param[in] r R exposing `Blockers`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return Current `out` value.
 */
std::vector<std::string> SafetyFsm::Blockers(const SafetyReadiness& r,SafetyTime now) const {
 auto out=r.Blockers();
 if(!Released(now)) out.emplace_back("sport_mode_release_verified");
 if(fault_) out.emplace_back("fault_latched");
 if(state_==SafetyState::DISARMED) out.emplace_back("takeover_not_requested");
 return out;
}
/**
 * @brief Update this episode from the supplied measurements and return its current decision.
 * @param[in] r R exposing `no_fault`, `Blockers`, `explicit_output_enable`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 */
void SafetyFsm::Update(const SafetyReadiness& r,SafetyTime now) {
 if(!r.no_fault) Fault();
 if(fault_ || state_==SafetyState::DISARMED) return;
 if(state_==SafetyState::TAKEOVER_REQUESTED) { state_=SafetyState::PRECHECK;return; }
 // Output intent is deliberately separate from input prechecks.
 auto inputs=r.Blockers(); std::erase(inputs,std::string("explicit_output_enable"));
 if(!inputs.empty()) { state_=SafetyState::PRECHECK;return; }
 if(!Released(now)) { state_=SafetyState::SPORT_RELEASE_REQUIRED;return; }
 if(state_!=SafetyState::SPORT_RELEASE_VERIFIED && state_!=SafetyState::HOLD_READY && state_!=SafetyState::RL_READY) {
  state_=SafetyState::SPORT_RELEASE_VERIFIED;return;
 }
 if(!r.explicit_output_enable) { state_=SafetyState::SPORT_RELEASE_VERIFIED;return; }
 if(state_!=SafetyState::RL_READY) state_=SafetyState::HOLD_READY;
}
/**
 * @brief Require a ready output phase, complete readiness and fresh verified Sport-release
 *   evidence.
 * @param[in] r R exposing `Blockers`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return The result of
 *   `!fault_&&(state_==SafetyState::HOLD_READY||state_==SafetyState::RL_READY)&&r.Blockers().empty()&&Released(now)`.
 */
bool SafetyFsm::AllowsOutput(const SafetyReadiness& r,SafetyTime now) const {
 return !fault_&&(state_==SafetyState::HOLD_READY||state_==SafetyState::RL_READY)&&r.Blockers().empty()&&Released(now);
}
/**
 * @brief Request RL operation only after all profile and freshness gates pass.
 * @param[in] r R value in the representation given by `const SafetyReadiness& r`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool SafetyFsm::RequestRl(const SafetyReadiness& r,SafetyTime now) {
 if(state_!=SafetyState::HOLD_READY||!AllowsOutput(r,now)) return false;
 state_=SafetyState::RL_READY;return true;
}
/**
 * @brief Convert a low-state validation rejection to its stable diagnostic string.
 * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
 *   invalidated.
 * @return The formatted or selected text value defined by this operation.
 */
const char* LowStateRejectionName(LowStateRejection reason) {
 switch(reason) {
 case LowStateRejection::NONE:return "";
 case LowStateRejection::ARRAY_SIZE:return "array_size";
 case LowStateRejection::NONFINITE_MOTOR:return "nonfinite_motor";
 case LowStateRejection::NONFINITE_QUATERNION:return "nonfinite_quaternion";
 case LowStateRejection::ZERO_QUATERNION:return "zero_quaternion";
 case LowStateRejection::NONFINITE_GYRO:return "nonfinite_gyro";
 } return "unknown";
}
/**
 * @brief Construct LowStateReader from the supplied dependencies and initial configuration.
 * @param[in] timeout Configured timeout in the duration type or units of this interface.
 */
LowStateReader::LowStateReader(double timeout):timeout_s_(timeout) { Positive(timeout); }
/**
 * @brief Validate and retain a newly received input while preserving ordering information.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool LowStateReader::Receive(const unitree_go::msg::LowState& msg,SafetyTime now) {
 LowStateSnapshot next{};next.received=now;
 auto reject=[&](LowStateRejection reason){next.rejection=reason;snapshot_=next;return false;};
 if(msg.motor_state.size()!=20||msg.wireless_remote.size()!=40) return reject(LowStateRejection::ARRAY_SIZE);
 for(size_t i=0;i<msg.motor_state.size();++i) {
  if(!std::isfinite(msg.motor_state[i].q)||!std::isfinite(msg.motor_state[i].dq)) return reject(LowStateRejection::NONFINITE_MOTOR);
  if(i<12) {
   next.motor_q[i]=msg.motor_state[i].q;next.motor_dq[i]=msg.motor_state[i].dq;
   next.policy_q[io_motor_to_policy[i]]=next.motor_q[i];next.policy_dq[io_motor_to_policy[i]]=next.motor_dq[i];
  }
 }
 double norm=0;
 for(float q:msg.imu_state.quaternion) { if(!std::isfinite(q)) return reject(LowStateRejection::NONFINITE_QUATERNION);norm+=double(q)*q; }
 if(norm<1e-16) return reject(LowStateRejection::ZERO_QUATERNION);
 for(float v:msg.imu_state.gyroscope) if(!std::isfinite(v)) return reject(LowStateRejection::NONFINITE_GYRO);
 const auto& q=msg.imu_state.quaternion;
 next.quaternion_xyzw={q[1],q[2],q[3],q[0]};next.gyro=msg.imu_state.gyroscope;
 next.valid=true;snapshot_=next;return true;
}
/**
 * @brief Check that the accepted measurement remains within its configured age limit.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return The result of `snapshot_.valid&&FreshAge(now,snapshot_.received,timeout_s_)`.
 */
bool LowStateReader::Fresh(SafetyTime now) const { return snapshot_.valid&&FreshAge(now,snapshot_.received,timeout_s_); }
/**
 * @brief Report milliseconds since the original accepted low-state receipt, or -1 without a valid
 *   snapshot.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return The result of
 *   `snapshot_.valid?std::chrono::duration<double,std::milli>(now-snapshot_.received).count():-1`.
 */
double LowStateReader::AgeMs(SafetyTime now) const { return snapshot_.valid?std::chrono::duration<double,std::milli>(now-snapshot_.received).count():-1; }
/**
 * @brief Format low-state age, freshness, validation and retained motor/IMU evidence for
 *   inspection.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return The result of `o.str()`.
 */
std::string LowStateReader::Diagnostic(SafetyTime now) const {
 std::ostringstream o;o<<"lowstate_age_ms="<<AgeMs(now)<<" fresh="<<Fresh(now)<<" rejection="<<LowStateRejectionName(snapshot_.rejection);
 if(!snapshot_.valid) return o.str();
 o<<" quaternion_xyzw=";for(float v:snapshot_.quaternion_xyzw)o<<v<<',';
 o<<" gyro=";for(float v:snapshot_.gyro)o<<v<<',';
 for(size_t i=0;i<12;++i) o<<"\n motor["<<i<<"] "<<policy_joint_names[io_motor_to_policy[i]]<<" q="<<snapshot_.motor_q[i]<<" dq="<<snapshot_.motor_dq[i];
 return o.str();
}
/**
 * @brief Serialize the native LowCmd packet layout used by CRC generation and transmission.
 * @param[in] c C exposing `head`, `level_flag`, `frame_reserve`, `sn`, `version`.
 * @return Current `b` value.
 */
LowCmdBytes SerializeLowCmd(const unitree_go::msg::LowCmd& c) {
 LowCmdBytes b{};
 auto u32=[&](size_t at,uint32_t v){for(int j=0;j<4;++j)b[at+j]=uint8_t(v>>(8*j));};
 auto f32=[&](size_t at,float v){u32(at,std::bit_cast<uint32_t>(v));};
 b[0]=c.head[0];b[1]=c.head[1];b[2]=c.level_flag;b[3]=c.frame_reserve;
 for(int j=0;j<2;++j){u32(4+4*j,c.sn[j]);u32(12+4*j,c.version[j]);}
 b[20]=uint8_t(c.bandwidth);b[21]=uint8_t(c.bandwidth>>8);
 for(size_t i=0;i<20;++i) {
  const size_t at=24+36*i;const auto& m=c.motor_cmd[i];b[at]=m.mode;
  f32(at+4,m.q);f32(at+8,m.dq);f32(at+12,m.tau);f32(at+16,m.kp);f32(at+20,m.kd);
  for(int j=0;j<3;++j)u32(at+24+4*j,m.reserve[j]);
 }
 b[744]=c.bms_cmd.off;for(int j=0;j<3;++j)b[745+j]=c.bms_cmd.reserve[j];
 std::copy(c.wireless_remote.begin(),c.wireless_remote.end(),b.begin()+748);
 std::copy(c.led.begin(),c.led.end(),b.begin()+788);
 std::copy(c.fan.begin(),c.fan.end(),b.begin()+800);b[802]=c.gpio;
 u32(804,c.reserve);u32(808,c.crc);return b;
}
/**
 * @brief Compute the protocol CRC over the native Go2 command payload.
 * @param[in] bytes Bytes value in the representation given by `std::span<const uint8_t> bytes`.
 * @return Current `crc` value.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
uint32_t Go2Crc(std::span<const uint8_t> bytes) {
 if(bytes.size()%4) throw std::invalid_argument("CRC requires complete little-endian words");
 uint32_t crc=0xffffffffU;
 for(size_t i=0;i<bytes.size();i+=4) {
  uint32_t word=uint32_t(bytes[i])|(uint32_t(bytes[i+1])<<8)|(uint32_t(bytes[i+2])<<16)|(uint32_t(bytes[i+3])<<24);
  for(int bit=31;bit>=0;--bit) {
   const bool high=(crc&0x80000000U)!=0;crc<<=1;
   if(high)crc^=0x04c11db7U;
   if(word&(uint32_t(1)<<bit))crc^=0x04c11db7U;
  }
 }return crc;
}
/**
 * @brief Build a leg command packet from the selected target, gains and current output policy.
 * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
 *   the interface.
 * @param[in] kp Position-control gains in the declared motor order.
 * @param[in] kd Velocity-control gains in the declared motor order.
 * @return Current `cmd` value.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
unitree_go::msg::LowCmd MakeLowCmd(const std::array<float,12>& q,const std::array<float,12>& kp,const std::array<float,12>& kd) {
 unitree_go::msg::LowCmd cmd{};cmd.head={0xfe,0xef};cmd.level_flag=0xff;
 for(size_t i=0;i<20;++i) {
  auto& m=cmd.motor_cmd[i];m.mode=1;m.q=2.146E9F;m.dq=16000.F;m.tau=0;m.kp=0;m.kd=0;m.reserve={0,0,0};
  if(i<12) {
   if(!std::isfinite(q[i])||std::abs(q[i])>3.5F||!std::isfinite(kp[i])||kp[i]<0||!std::isfinite(kd[i])||kd[i]<0)
    throw std::invalid_argument("Nonfinite/out-of-contract LowCmd target or gains");
   m.q=q[i];m.dq=0;m.kp=kp[i];m.kd=kd[i];
  }
 }
 const auto bytes=SerializeLowCmd(cmd);cmd.crc=Go2Crc(std::span(bytes).first(808));return cmd;
}
/**
 * @brief Build the bounded passive motor packet used by the output shutdown path.
 * @return Current `cmd` value.
 */
unitree_go::msg::LowCmd MakePassiveLowCmd() {
 auto cmd=MakeLowCmd({}, {}, {});
 // Unused motor entries already carry the proven PosStopF/VelStopF convention.
 const auto sentinel=cmd.motor_cmd[12];
 for(size_t i=0;i<12;++i){auto& m=cmd.motor_cmd[i];m.mode=0x00;m.q=sentinel.q;m.dq=sentinel.dq;m.kp=0;m.kd=0;m.tau=0;}
 const auto bytes=SerializeLowCmd(cmd);cmd.crc=Go2Crc(std::span(bytes).first(808));return cmd;
}
/**
 * @brief Send the supplied command through this interface after its caller-side authority checks.
 * @param[in] cmd Cmd exposing `motor_cmd`.
 * @param[in] fsm Fsm exposing `AllowsOutput`.
 * @param[in] r R value in the representation given by `const SafetyReadiness& r`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool ActuatorTransport::Send(const unitree_go::msg::LowCmd& cmd,const SafetyFsm& fsm,const SafetyReadiness& r,SafetyTime now) {
 if(!Ready()||!fsm.AllowsOutput(r,now))return false;
 // Accept only a complete freshly constructed position+gains packet.
 std::array<float,12> q{},kp{},kd{};
 for(size_t i=0;i<12;++i){q[i]=cmd.motor_cmd[i].q;kp[i]=cmd.motor_cmd[i].kp;kd[i]=cmd.motor_cmd[i].kd;}
 try { if(SerializeLowCmd(MakeLowCmd(q,kp,kd))!=SerializeLowCmd(cmd))return false; }
 catch(const std::exception&){return false;}
 return Transmit(cmd);
}
} // namespace sim2real
