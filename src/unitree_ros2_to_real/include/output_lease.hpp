/**
 * @file output_lease.hpp
 * @brief Output lease interfaces, state and value helpers.
 */
#pragma once
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include <string>
namespace sim2real {
/**
 * @brief Process-scoped exclusive ownership of the physical command-output path.
 */
class OutputLease {
 public:
 /**
  * @brief Construct OutputLease from the supplied dependencies and initial configuration.
  * @param[in] path Path geometry or filesystem path handled by this operation, as identified by its
  *   declared type.
  */
 explicit OutputLease(const std::string& path) {
  if(path.empty())return;
  const int fd=open(path.c_str(),O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
  if(fd<0)return;
  if(flock(fd,LOCK_EX|LOCK_NB)!=0){close(fd);return;}fd_=fd;
 }
 /**
  * @brief Release the resources owned by this OutputLease instance.
  */
 ~OutputLease(){if(fd_>=0){flock(fd_,LOCK_UN);close(fd_);}}
 OutputLease(const OutputLease&)=delete;OutputLease& operator=(const OutputLease&)=delete;
 /**
  * @brief Read acquired from the current stored state.
  * @return The result of `fd_>=0`.
  */
 bool acquired() const {return fd_>=0;}
 private:int fd_=-1;
};
} // namespace sim2real
