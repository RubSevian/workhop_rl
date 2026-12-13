/**
 * @file control_latency.cpp
 * @brief Control latency component implementation and executable support.
 */
#include "control_latency.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <system_error>
#include <sys/syscall.h>
#include <unistd.h>

namespace sim2real {
namespace {
/**
 * @brief Reject a failed regression assertion with the diagnostic implemented by this fixture.
 * @param[in] result Result value in the representation given by `int result`.
 * @throws std::system_error when its explicit validation or runtime guard fails.
 */
void Check(int result) { if(result)throw std::system_error(result,std::generic_category()); }
/**
 * @brief Read the selected POSIX clock in nanoseconds, returning -1 if the clock read fails.
 * @param[in] clock Clock value in the representation given by `clockid_t clock`.
 * @return The `int64_t` result computed from the accepted input values.
 */
int64_t Clock(clockid_t clock) noexcept {
  timespec t{};if(clock_gettime(clock,&t))return -1;
  return int64_t(t.tv_sec)*1000000000+t.tv_nsec;
}
}
/**
 * @brief Construct PriorityMutex from the supplied dependencies and initial configuration.
 */
PriorityMutex::PriorityMutex() {
  pthread_mutexattr_t attr;
  Check(pthread_mutexattr_init(&attr));
  const int protocol=pthread_mutexattr_setprotocol(&attr,PTHREAD_PRIO_INHERIT);
  const int result=protocol?protocol:pthread_mutex_init(&mutex_,&attr);
  pthread_mutexattr_destroy(&attr);
  Check(result);
}
/**
 * @brief Release the resources owned by this PriorityMutex instance.
 */
PriorityMutex::~PriorityMutex(){pthread_mutex_destroy(&mutex_);}
/**
 * @brief Acquire the priority-inheriting control mutex.
 */
void PriorityMutex::lock(){Check(pthread_mutex_lock(&mutex_));}
/**
 * @brief Release the control mutex owned by the current execution path.
 */
void PriorityMutex::unlock() noexcept {if(pthread_mutex_unlock(&mutex_))std::terminate();}
/**
 * @brief Read the host monotonic control clock in nanoseconds.
 * @return The result of `Clock(CLOCK_MONOTONIC)`.
 */
int64_t ControlMonotonicNs() noexcept {return Clock(CLOCK_MONOTONIC);}
/**
 * @brief Read the current thread CPU clock in nanoseconds.
 * @return The result of `Clock(CLOCK_THREAD_CPUTIME_ID)`.
 */
int64_t ControlCpuNs() noexcept {return Clock(CLOCK_THREAD_CPUTIME_ID);}
/**
 * @brief Read the current Linux thread identifier for control diagnostics.
 * @return Current `tid` value.
 */
int ControlTid() noexcept {thread_local const int tid=int(syscall(SYS_gettid));return tid;}
/**
 * @brief Construct ControlLatency from the supplied dependencies and initial configuration.
 * @param[in] path Path geometry or filesystem path handled by this operation, as identified by its
 *   declared type.
 * @param[in] capacity Capacity value in the representation given by `size_t capacity`.
 * @param[in] seconds Seconds value in the representation given by `double seconds`.
 * @param[in] flush_ms Time value in milliseconds used for flush.
 * @param[in] writer_idle_ms Time value in milliseconds used for writer idle.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
ControlLatency::ControlLatency(const std::string& path,size_t capacity,double seconds,int flush_ms,int writer_idle_ms)
 :flush_ms_(flush_ms),writer_idle_ms_(writer_idle_ms) {
  if(capacity<256||capacity>65536||!std::isfinite(seconds)||seconds<=0||seconds>600||flush_ms<1||flush_ms>1000||writer_idle_ms<1||writer_idle_ms>1000)
    throw std::invalid_argument("Invalid control_latency YAML configuration");
  capacity_=capacity;queue_=std::make_unique<Cell[]>(capacity);
  for(size_t i=0;i<capacity;++i)queue_[i].sequence.store(i,std::memory_order_relaxed);
  deadline_=ControlMonotonicNs()+int64_t(seconds*1e9);
  file_=fopen(path.c_str(),"w");if(!file_)throw std::runtime_error("Cannot open control latency trace: "+path);
  fprintf(file_,"kind,site,tid,begin_ns,acquired_ns,end_ns,cpu_ns,expected_ns,actual_ns\n");fflush(file_);
  try{writer_=std::thread([this]{Write();});}catch(...){fclose(file_);throw;}
}
/**
 * @brief Release the resources owned by this ControlLatency instance.
 */
ControlLatency::~ControlLatency(){enabled_=false;stop_=true;if(writer_.joinable())writer_.join();}
/**
 * @brief Submit a bounded work or diagnostic record without waiting for its eventual completion.
 * @param[in] s S value in the representation given by `ControlLatencySample s`.
 */
void ControlLatency::Submit(ControlLatencySample s) noexcept {
  if(!enabled())return;
  if(s.end>=deadline_){enabled_=false;return;}
  // Bounded MPSC queue: producers never block on a logger mutex or disk.
  auto pos=tail_.load(std::memory_order_relaxed);
  for(int attempt=0;attempt<16;++attempt){
    auto& cell=queue_[pos%capacity_];
    const auto seq=cell.sequence.load(std::memory_order_acquire);
    if(seq==pos){
      if(tail_.compare_exchange_weak(pos,pos+1,std::memory_order_relaxed)){
        cell.sample=s;cell.sequence.store(pos+1,std::memory_order_release);return;
      }
    }else if(seq<pos){break;}else pos=tail_.load(std::memory_order_relaxed);
  }
  ++dropped_;
}
/**
 * @brief Drain retained records to the owned diagnostic output stream.
 */
void ControlLatency::Write() {
  std::array<ControlLatencySample,256> batch;
  auto flushed=ControlMonotonicNs();
  for(;;) {
    size_t count=0;
    while(count<batch.size()){
      auto& cell=queue_[head_%capacity_];
      if(cell.sequence.load(std::memory_order_acquire)!=head_+1)break;
      batch[count++]=cell.sample;
      cell.sequence.store(head_+capacity_,std::memory_order_release);++head_;
    }
    for(size_t i=0;i<count;++i){const auto& s=batch[i];
      fprintf(file_,"%d,%d,%d,%lld,%lld,%lld,%lld,%lld,%lld\n",s.kind,s.site,s.tid,
        (long long)s.begin,(long long)s.acquired,(long long)s.end,(long long)s.cpu_ns,(long long)s.expected,(long long)s.actual);}
    const auto now=ControlMonotonicNs();
    if(now-flushed>=int64_t(flush_ms_)*1000000){fflush(file_);flushed=now;}
    if(ferror(file_)){enabled_=false;break;}
    if(now>=deadline_)enabled_=false;
    if(!count){if((stop_||!enabled())&&head_==tail_.load())break;std::this_thread::sleep_for(std::chrono::milliseconds(writer_idle_ms_));}
  }
  // Final metadata is machine readable and also present in native status.
  fprintf(file_,"# dropped=%llu\n",(unsigned long long)dropped());
  fclose(file_);
}
/**
 * @brief Construct ControlScope from the supplied dependencies and initial configuration.
 * @param trace Optional latency recorder; a disabled recorder is replaced with null. Initializes
 *   `trace_`.
 * @param[in] kind Kind value in the representation given by `int kind`.
 * @param[in] site Site value in the representation given by `int site`.
 * @param[in] expected Expected value in the representation given by `int64_t expected`.
 * @param[in] actual Actual value in the representation given by `int64_t actual`.
 */
ControlScope::ControlScope(ControlLatency* trace,int kind,int site,int64_t expected,int64_t actual) noexcept
 :trace_(trace&&trace->enabled()?trace:nullptr) {
  if(trace_){sample_={kind,site,ControlTid(),ControlMonotonicNs(),0,0,0,expected,actual};cpu_=ControlCpuNs();}
}
/**
 * @brief Release the resources owned by this ControlScope instance.
 */
ControlScope::~ControlScope(){if(trace_){sample_.end=ControlMonotonicNs();sample_.cpu_ns=ControlCpuNs()-cpu_;trace_->Submit(sample_);}}
/**
 * @brief Construct ControlLock from the supplied dependencies and initial configuration.
 * @param mutex Control mutex referenced by this scoped lock. Initializes `mutex_`.
 * @param trace Optional latency recorder; a disabled recorder is replaced with null. Initializes
 *   `trace_`.
 * @param[in] site Site value in the representation given by `int site`.
 */
ControlLock::ControlLock(PriorityMutex& mutex,ControlLatency* trace,int site)
 :mutex_(mutex),trace_(trace&&trace->enabled()?trace:nullptr) {
  if(trace_){sample_={1,site,ControlTid(),ControlMonotonicNs()};cpu_=ControlCpuNs();}
  mutex_.lock();if(trace_)sample_.acquired=ControlMonotonicNs();
}
/**
 * @brief Release the resources owned by this ControlLock instance.
 */
ControlLock::~ControlLock(){
  if(trace_){sample_.end=ControlMonotonicNs();sample_.cpu_ns=ControlCpuNs()-cpu_;}
  mutex_.unlock(); // Never queue diagnostic data while owning the control lock.
  if(trace_)trace_->Submit(sample_);
}
} // namespace sim2real
