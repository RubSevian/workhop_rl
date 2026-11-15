#pragma once

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <sys/resource.h>

namespace sim2real {
struct MemoryLockEvidence {
  uint64_t virtual_kib=0, resident_kib=0, locked_kib=0, swap_kib=0;
  uint64_t limit_bytes=0;
};

inline MemoryLockEvidence ReadMemoryLockEvidence() {
  MemoryLockEvidence result;
  std::ifstream input("/proc/self/status");
  std::string line;
  unsigned found=0;
  while(std::getline(input,line)) {
    std::istringstream fields(line);
    std::string name,unit;uint64_t value;
    if(!(fields>>name>>value>>unit)||unit!="kB")continue;
    if(name=="VmSize:"){result.virtual_kib=value;found|=1;}
    if(name=="VmRSS:"){result.resident_kib=value;found|=2;}
    if(name=="VmLck:"){result.locked_kib=value;found|=4;}
    if(name=="VmSwap:"){result.swap_kib=value;found|=8;}
  }
  rlimit limit{};
  if(found!=15||getrlimit(RLIMIT_MEMLOCK,&limit)!=0)
    throw std::runtime_error("MEMORY_LOCK_EVIDENCE_UNAVAILABLE");
  result.limit_bytes=limit.rlim_cur;
  return result;
}

// Touch the worker's own stack before entering the timed loop. The pages
// remain mapped after return; MCL_ONFAULT alone does not populate them.
[[gnu::noinline]] inline void PrefaultControlStack() {
  volatile unsigned char stack[256*1024];
  for(size_t i=0;i<sizeof(stack);i+=4096)stack[i]=0;
  stack[sizeof(stack)-1]=0;
}

class ProcessMemoryLock {
 public:
  void Require(bool required){required_=required;}
  bool required()const{return required_;}
  bool ready()const{return ready_.load(std::memory_order_acquire);}
  bool allows_control()const{return !required_||ready();}
  MemoryLockEvidence evidence()const{return ready()?evidence_:MemoryLockEvidence{};}

  void Activate() {
    if(!required_||activated_)return;
    const auto before=ReadMemoryLockEvidence();
    if(mlockall(MCL_CURRENT|MCL_FUTURE|MCL_ONFAULT)!=0) {
      const int error=errno;
      throw std::runtime_error("MEMORY_LOCK_FAILED errno="+std::to_string(error)+
        " ("+std::strerror(error)+") VmSize_kib="+std::to_string(before.virtual_kib)+
        " VmRSS_kib="+std::to_string(before.resident_kib)+
        " memlock_limit_bytes="+std::to_string(before.limit_bytes)+
        "; raise the launch process LimitMEMLOCK (deployment: 6 GiB); output remains disabled");
    }
    activated_=true;
  }

  // Repeat after warm-up on the real worker, before its guardian registration.
  // Only startup code calls this, before ready is visible to other threads.
  void VerifyAndPublish() {
    if(!required_)return;
    if(!activated_||ready())throw std::runtime_error("MEMORY_LOCK_STARTUP_PROTOCOL_INVALID");
    const auto value=ReadMemoryLockEvidence();
    if(!value.locked_kib||value.swap_kib||value.locked_kib<value.resident_kib)
      throw std::runtime_error("MEMORY_LOCK_INCOMPLETE: locked/resident/swap evidence refused; output remains disabled");
    evidence_=value;
    ready_.store(true,std::memory_order_release);
  }

 private:
  bool required_=false,activated_=false;
  std::atomic<bool> ready_{false};
  MemoryLockEvidence evidence_{};
};
} // namespace sim2real
