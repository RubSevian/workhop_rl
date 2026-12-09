/**
 * @file r3_policy_timing.cpp
 * @brief R3 policy timing assertion fixtures and regression contracts.
 */
#include "real_controller_core.hpp"
#include "process_memory_lock.hpp"
#include "policy_process.hpp"
#include "policy_thread.hpp"
#include <ATen/Parallel.h>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <numeric>
#include <filesystem>
#include <fstream>
#include <thread>
#include <cmath>
#include <stdexcept>
/**
 * @brief Print current CPU frequencies and thermal readings with the measurement-stage label.
 * @param[in] stage Stage text used by this operation.
 */
void Sensors(const char* stage) {
 namespace fs=std::filesystem;std::cout<<"sensors="<<stage<<'\n';
 for(const auto& e:fs::directory_iterator("/sys/devices/system/cpu")) {
  const auto p=e.path()/"cpufreq/scaling_cur_freq";if(fs::exists(p)){std::ifstream f(p);std::string value;f>>value;std::cout<<p.string()<<'='<<value<<'\n';}
 }
 for(const auto& e:fs::directory_iterator("/sys/class/thermal")) {
  const auto temp=e.path()/"temp",type=e.path()/"type";
  if(fs::exists(temp)&&fs::exists(type)){std::ifstream t(temp),n(type);std::string v,k;t>>v;n>>k;std::cout<<"temperature_mC["<<k<<"]="<<v<<'\n';}
 }
}
/**
 * @brief Run the assertions and fixtures for r3 policy timing contracts.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
int main(int argc,char** argv) {
 try {
  sim2real::InitializePolicyProcess(argv);
  if(argc!=4&&argc!=5)throw std::invalid_argument("config model samples [--lock-memory] required");
  const bool memory_required=argc==5;
  if(memory_required&&std::string(argv[4])!="--lock-memory")throw std::invalid_argument("Unknown memory mode");
  size_t samples=std::stoul(argv[3]);if(samples<1000||samples>100000)throw std::invalid_argument("samples must be 1000..100000");
  at::set_num_threads(1);at::set_num_interop_threads(1);torch::InferenceMode inference;
  sim2real::RealControllerCore core;core.Load(argv[1],argv[2]);auto& a=core.agent();
  a.obs.dof_pos=a.params.default_dof_pos.clone();a.ResetPolicyState();
  sim2real::InitializePolicyThread();
  for(int i=0;i<100;++i)if(!torch::isfinite(a.Act()).all().item<bool>())throw std::runtime_error("Invalid warm-up");
  std::vector<double> latency,arrival;size_t misses=0,loop_misses=0;
  latency.reserve(samples);arrival.reserve(samples);
  sim2real::ProcessMemoryLock memory;memory.Require(memory_required);
  if(memory_required) {
   sim2real::PrefaultControlStack();memory.Activate();sim2real::PrefaultControlStack();
   for(int i=0;i<20;++i)if(!torch::isfinite(a.Act()).all().item<bool>())throw std::runtime_error("Invalid locked warm-up");
   memory.VerifyAndPublish();
  }
  const auto locked=sim2real::ReadMemoryLockEvidence();
  std::cout<<"memory_locked="<<memory.ready()<<" virtual_kib="<<locked.virtual_kib
   <<" resident_kib="<<locked.resident_kib<<" locked_kib="<<locked.locked_kib
   <<" swap_kib="<<locked.swap_kib<<" limit_bytes="<<locked.limit_bytes<<std::endl;
  Sensors("before");
  rusage before{},after{};getrusage(RUSAGE_SELF,&before);
  const auto period=std::chrono::milliseconds(20);auto scheduled=std::chrono::steady_clock::now();
  for(size_t i=0;i<samples;++i) {
   std::this_thread::sleep_until(scheduled);const auto started=std::chrono::steady_clock::now();
   const auto action=a.Act();if(!torch::isfinite(action).all().item<bool>())throw std::runtime_error("Invalid inference");
   const auto ended=std::chrono::steady_clock::now();
   const double ms=std::chrono::duration<double,std::milli>(ended-started).count();
   const double end_ms=std::chrono::duration<double,std::milli>(ended-scheduled).count();
   latency.push_back(ms);arrival.push_back(end_ms);misses+=ms>=20;loop_misses+=end_ms>=20;
   scheduled+=period;
   // Never burst through missed schedules; report them, resynchronize next period.
   if(ended>scheduled)scheduled=ended+period;
   // Keep filesystem diagnostics outside the measured fault-counter window.
  }
  getrusage(RUSAGE_SELF,&after);
  auto stats=[&](const char* name,std::vector<double> v,size_t failed){
   const double mean=std::accumulate(v.begin(),v.end(),0.)/v.size();std::sort(v.begin(),v.end());
   auto p=[&](double x){return v[std::min(v.size()-1,size_t(std::ceil(x*v.size()))-1)];};
   std::cout<<name<<" samples="<<v.size()<<" mean_ms="<<mean<<" p95_ms="<<p(.95)<<" p99_ms="<<p(.99)
    <<" p99.9_ms="<<p(.999)<<" max_ms="<<v.back()<<" deadline_misses="<<failed<<'/'<<v.size()<<" period_ms=20\n";
  };
  stats("agent_compute",latency,misses);stats("scheduled_loop_end",arrival,loop_misses);Sensors("after");
  std::cout<<"measured_minor_faults="<<after.ru_minflt-before.ru_minflt
   <<" measured_major_faults="<<after.ru_majflt-before.ru_majflt<<'\n';
  std::cout<<"CPU only; no ROS/serial/LowCmd; deadline review required before RL_ACTIVE\n";
  return 0; // Diagnostic records misses; strict R2 threshold is unchanged.
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
