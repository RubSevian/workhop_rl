/**
 * @file process_memory_lock_test.cpp
 * @brief Process memory lock test assertion fixtures and regression contracts.
 */
#include "process_memory_lock.hpp"
#include <cassert>
#include <functional>
#include <iostream>
#include <sys/wait.h>
#include <unistd.h>

using namespace sim2real;
/**
 * @brief Run a memory-lock test in an isolated child process and require normal successful exit.
 * @param[in] test Callable invoked by this operation for test.
 */
void Child(const std::function<void()>& test) {
  const auto pid=fork();assert(pid>=0);
  if(!pid){test();_exit(0);}
  int status=0;assert(waitpid(pid,&status,0)==pid);
  assert(WIFEXITED(status)&&WEXITSTATUS(status)==0);
}
/**
 * @brief Run the assertions and fixtures for process memory lock contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main() {
  ProcessMemoryLock disabled;
  assert(disabled.allows_control()&&!disabled.ready());
  disabled.Activate();assert(!disabled.ready());
  Child([] {
    ProcessMemoryLock lock;lock.Require(true);
    assert(!lock.allows_control());
    bool refused=false;try{lock.VerifyAndPublish();}catch(const std::runtime_error&){refused=true;}
    assert(refused&&!lock.ready());
    const rlimit limit{0,0};assert(setrlimit(RLIMIT_MEMLOCK,&limit)==0);
    refused=false;try{lock.Activate();}catch(const std::runtime_error& error){refused=std::string(error.what()).find("MEMORY_LOCK_FAILED")!=std::string::npos;}
    assert(refused&&!lock.allows_control());
  });
  Child([] {
    ProcessMemoryLock lock;lock.Require(true);
    PrefaultControlStack();lock.Activate();
    assert(!lock.allows_control()); // Lock success alone is not startup admission.
    auto* pages=static_cast<volatile unsigned char*>(mmap(nullptr,1024*1024,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS,-1,0));
    assert(pages!=MAP_FAILED);
    for(size_t i=0;i<1024*1024;i+=4096)pages[i]=1;
    PrefaultControlStack();lock.VerifyAndPublish();
    assert(lock.allows_control()&&lock.ready());
    const auto memory=lock.evidence();
    assert(memory.locked_kib>=memory.resident_kib&&memory.swap_kib==0);
    assert(memory.locked_kib>=1024);
    assert(munmap(const_cast<unsigned char*>(pages),1024*1024)==0);
  });
  std::cout<<"PASS memory locking: real syscall, future mapping, startup refusal and no admission before verification\n";
}
