/**
 * @file read_only_lowstate_source.cpp
 * @brief Read only lowstate source component implementation and executable support.
 */
// Synthetic replay transport only: links messages/rclcpp, no SDK/controller.
#include "isolated_replay.hpp"
#include <rclcpp/rclcpp.hpp>
#include <unitree_go/msg/low_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <array>
#include <vector>
#include <fstream>
#include <filesystem>
#include <chrono>
#include <thread>
#include <cmath>
#include <cstring>
#include <ctime>
#include <cerrno>
#include <algorithm>
#include <atomic>
#include <exception>
#include <sched.h>
#include <sys/resource.h>
using Ns=int64_t;
/**
 * @brief Read or convert the clock value used by this timing interface.
 * @return The result of `Ns(t.tv_sec)*1000000000+t.tv_nsec`.
 */
static Ns now(){timespec t{};clock_gettime(CLOCK_MONOTONIC,&t);return Ns(t.tv_sec)*1000000000+t.tv_nsec;}
/**
 * @brief Sleep to an absolute CLOCK_MONOTONIC deadline while respecting ROS shutdown and
 *   interruption.
 * @param[in] deadline Deadline value in the representation given by `Ns deadline`.
 * @return The result of `rclcpp::ok()`.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
static bool sleep_until(Ns deadline){timespec t{deadline/1000000000,deadline%1000000000};int rc;do{rc=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,nullptr);}while(rc==EINTR&&rclcpp::ok());if(rc&&rc!=EINTR)throw std::runtime_error("absolute sleep failed");return rclcpp::ok();}
// Arm JSON/reliable publication must never execute on the 2 ms source thread.
// Stop and join even when LowState publication throws during shutdown.
/**
 * @brief Arm worker state and value representation used by this component.
 */
struct ArmWorker {
 std::atomic<bool> stop{false};
 std::exception_ptr error;
 std::thread thread;
 /**
  * @brief Release the resources owned by this ArmWorker instance.
  */
 ~ArmWorker(){stop.store(true);if(thread.joinable())thread.join();}
};
// Opt-in for the isolated synthetic source only. DDS and arm threads are
// created BEFORE this scope; only the bounded 2 ms producer changes policy.
/**
 * @brief Source scheduling state and value representation used by this component.
 */
struct SourceScheduling {
 bool active=false;
 int policy=0,priority=0;
 /**
  * @brief Construct SourceScheduling from the supplied dependencies and initial configuration.
  * @param[in] fifo Whether fifo is selected for this operation.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  */
 explicit SourceScheduling(bool fifo) {
  sched_param before{};
  if(sched_getscheduler(0)!=SCHED_OTHER || sched_getparam(0,&before)!=0 || before.sched_priority!=0)
   throw std::runtime_error("source must start as SCHED_OTHER/0");
  if(fifo){sched_param p{};p.sched_priority=10;
   if(sched_setscheduler(0,SCHED_FIFO,&p)!=0)throw std::runtime_error("source FIFO10 admission failed");
   active=true;
  }
  sched_param current{};
  policy=sched_getscheduler(0);
  if(sched_getparam(0,&current)!=0){Restore();throw std::runtime_error("source scheduler observation failed");}
  priority=current.sched_priority;
 }
 /**
  * @brief Demote this active replay source to SCHED_OTHER and clear its scheduling-activation
  *   state.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  */
 void Restore() {
  if(active){sched_param p{};
   if(sched_setscheduler(0,SCHED_OTHER,&p)!=0)throw std::runtime_error("source FIFO10 demotion failed");
   active=false;
  }
 }
 /**
  * @brief Release the resources owned by this SourceScheduling instance.
  */
 ~SourceScheduling(){if(active){sched_param p{};if(sched_setscheduler(0,SCHED_OTHER,&p)!=0)fprintf(stderr,"source demotion failed during unwind\n");}}
};
/**
 * @brief Frame state and value representation used by this component.
 */
struct Frame {uint64_t recorded_ns;std::array<float,31> values;};
/**
 * @brief Row state and value representation used by this component.
 */
struct Row {uint64_t sequence,frame,recorded_ns,skipped;Ns expected,begin,end;};
/**
 * @brief Read frames.
 * @param[in] path Path geometry or filesystem path handled by this operation, as identified by its
 *   declared type.
 * @return Current `result` value.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
static std::vector<Frame> read_frames(const char* path) {
 std::ifstream f(path,std::ios::binary);char magic[8]{};uint64_t count=0;
 f.read(magic,8);f.read(reinterpret_cast<char*>(&count),8);
 if(std::memcmp(magic,"GO2LSA1",8)||!count||count>100000)throw std::runtime_error("invalid bounded measured-frame file");
 std::vector<Frame> result(count);
 for(auto& r:result){f.read(reinterpret_cast<char*>(&r.recorded_ns),8);f.read(reinterpret_cast<char*>(r.values.data()),31*4);for(float x:r.values)if(!std::isfinite(x))throw std::runtime_error("nonfinite measured frame");}
 if(!f||f.peek()!=EOF)throw std::runtime_error("truncated/trailing frame data");return result;
}
/**
 * @brief Format explicitly synthetic replay arm evidence using the supplied original nanosecond
 *   timestamp.
 * @param[in] stamp Stamp value in the representation given by `Ns stamp`.
 * @return The formatted or selected text value defined by this operation.
 */
static std::string arm_json(Ns stamp) {
 const auto s=std::to_string(stamp);
 return "{\"synthetic_replay\":true,\"observed_ns\":"+s+",\"frame_received_ns\":"+s+",\"accepted_ns\":"+s+
 ",\"common_feedback_age_s\":0,\"feedback_ready\":true,\"measured_q\":[0,0,0,0,0,0],\"measured_dq\":[0,0,0,0,0,0],\"motor_ids\":[1,2,3,4,5,6],\"valid\":[true,true,true,true,true,true],\"static_hold\":true,\"arm_emergency_validated\":false,\"arm_home_ready\":true,\"motor_id\":[1,2,3,4,5,6,7],\"motor_status\":[1,1,1,1,1,1,1],\"valid7\":[true,true,true,true,true,true,true],\"q\":[0,0,0,0,0,0,0],\"dq\":[0,0,0,0,0,0,0],\"home_target\":[0,0,0,0,0,0,0],\"connected\":true,\"enabled_local\":true,\"watchdog_tripped\":false,\"stm32_watchdog_tripped\":false,\"owner_state\":\"HOLD_HOME\",\"target_valid\":true,\"accepted_target\":[0,0,0,0,0,0]}";
}
/**
 * @brief Initialize this executable and run the rclcpp component with its configured interfaces.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
int main(int argc,char** argv){try{
 sim2real::RequireIsolatedReplay();
 if(argc!=5 && argc!=6)throw std::runtime_error("usage: read_only_lowstate_source frames.bin seconds start.ns NEW_OUTPUT_DIR [fifo10]");
 const bool fifo=argc==6;
 if(fifo){
  if(std::string(argv[5])!="fifo10")throw std::runtime_error("only explicit fifo10 source scheduling is supported");
  rlimit limit{};
  if(getrlimit(RLIMIT_RTPRIO,&limit)!=0 || limit.rlim_cur<10)
   throw std::runtime_error("source FIFO10 requires inherited RLIMIT_RTPRIO>=10");
 }
 const double seconds=std::stod(argv[2]);if(!std::isfinite(seconds)||seconds<5||seconds>570)throw std::runtime_error("seconds must be 5..570");
 const auto frames=read_frames(argv[1]);const std::filesystem::path output=argv[4],start_file=argv[3];
 std::vector<Row> rows;rows.reserve(size_t(seconds*500)+2);std::vector<std::array<Ns,3>> arms;arms.reserve(size_t(seconds*100)+2);
 rclcpp::init(argc,argv);auto node=std::make_shared<rclcpp::Node>("isolated_measured_lowstate_source");
 auto publisher=node->create_publisher<unitree_go::msg::LowState>("/lowstate",rclcpp::SensorDataQoS().keep_last(1));
 auto arm=node->create_publisher<std_msgs::msg::String>("/rars01/commissioning/state",rclcpp::QoS(1));
 std::ofstream(output/"low_source.ready")<<"ready\n";
 const auto timeout=now()+30000000000LL;Ns begin=0;
 while(rclcpp::ok()&&now()<timeout){std::ifstream f(start_file);if(f>>begin)break;std::this_thread::sleep_for(std::chrono::milliseconds(10));}
 if(!begin)throw std::runtime_error("no replay start deadline");
 const Ns period=2000000,end=begin+Ns(std::llround(seconds*1e9));uint64_t index=0,skipped_total=0;
 ArmWorker worker;
 worker.thread=std::thread([&]{try{
  Ns due=begin;std_msgs::msg::String arm_message;
  while(!worker.stop.load() && due<end && sleep_until(due)){
   const auto stamp=now();if(stamp>=end || worker.stop.load())break;
   // Skip elapsed deadlines instead of generating a catch-up burst.
   due=begin+((stamp-begin)/10000000)*10000000;
   arm_message.data=arm_json(stamp);const auto a=now();
   arm->publish(arm_message);arms.push_back({due,a,now()});
   due+=10000000;
  }
 }catch(...){worker.error=std::current_exception();worker.stop.store(true);}});
 SourceScheduling scheduling(fifo);
 unitree_go::msg::LowState message;uint64_t last_frame=UINT64_MAX;
 while(rclcpp::ok() && !worker.stop.load()) {
  Ns due=begin+Ns(index)*period;if(due>=end||!sleep_until(due))break;
  const auto woke=now();const uint64_t skipped=std::max<Ns>(0,(woke-due)/period);
  index+=skipped;skipped_total+=skipped;due=begin+Ns(index)*period;if(due>=end)break;
  const auto frame=uint64_t(std::max<Ns>(0,now()-begin)/20000000)%frames.size();const auto& sample=frames[frame];
  if(frame!=last_frame){for(int i=0;i<12;++i){message.motor_state[i].q=sample.values[i];message.motor_state[i].dq=sample.values[12+i];}
   for(int i=0;i<4;++i)message.imu_state.quaternion[i]=sample.values[24+(i==0?3:i-1)];
   for(int i=0;i<3;++i)message.imu_state.gyroscope[i]=sample.values[28+i];last_frame=frame;}
  message.tick=uint32_t(index+1);const auto pub_begin=now();publisher->publish(message);const auto pub_end=now();
  rows.push_back({index+1,frame,sample.recorded_ns,skipped,due,pub_begin,pub_end});++index;
 }
 scheduling.Restore();
 worker.stop.store(true);worker.thread.join();
 if(worker.error)std::rethrow_exception(worker.error);
 const auto finished=now();
 std::ofstream(output/"source_scheduler.json")<<"{\"requested_fifo10\":"<<(fifo?"true":"false")
  <<",\"policy\":"<<scheduling.policy<<",\"priority\":"<<scheduling.priority
  <<",\"terminal_policy\":"<<sched_getscheduler(0)<<"}\n";
 {std::ofstream f(output/"low_source.csv");f<<"sequence,frame_index,recorded_sample_ns,expected_send_ns,publish_begin_ns,publish_end_ns,publish_duration_ns,skipped_deadlines,source_lateness_ns,repeated_measurement\n";uint64_t previous=UINT64_MAX;
  for(auto& r:rows){f<<r.sequence<<','<<r.frame<<','<<r.recorded_ns<<','<<r.expected<<','<<r.begin<<','<<r.end<<','<<r.end-r.begin<<','<<r.skipped<<','<<r.begin-r.expected<<','<<(r.frame==previous)<<'\n';previous=r.frame;}}
 {std::ofstream f(output/"arm_source.csv");f<<"expected_send_ns,publish_begin_ns,publish_end_ns\n";for(auto& r:arms)f<<r[0]<<','<<r[1]<<','<<r[2]<<'\n';}
 std::ofstream(output/"low_source.done")<<"{\"begin_ns\":"<<begin<<",\"end_ns\":"<<end<<",\"finished_ns\":"<<finished<<",\"published\":"<<rows.size()<<",\"skipped_deadlines\":"<<skipped_total<<",\"synthetic_arm\":true,\"physical_sample_period_ns\":20000000}\n";
 rclcpp::shutdown();return 0;
 }catch(const std::exception& e){fprintf(stderr,"Read-only source failed closed: %s\n",e.what());if(rclcpp::ok())rclcpp::shutdown();return 1;}}
