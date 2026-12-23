#pragma once
#include "tdt_navigation/command.hpp"
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <array>
#include <cmath>
#include <cstring>
#include <system_error>

namespace tdt_navigation {
// NV1 bytes 0..31. The SP serial owner verifies freshness and appends CRC16.
inline std::array<uint8_t,32> nv1Payload(const Command& c) {
  static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559 &&
                __BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__);
  std::array<uint8_t,32> b{'N','V',1,0};
  const auto sequence=static_cast<uint32_t>(c.sequence);
  std::memcpy(b.data()+4,&sequence,4);
  std::memcpy(b.data()+8,&c.stamp_ns,8);
  if(!c.valid || c.stamp_ns<=0 || c.expires_ns<=c.stamp_ns ||
     c.expires_ns-c.stamp_ns>100000000 || !std::isfinite(c.gimbal_yaw_map) ||
     !std::isfinite(c.vx) || !std::isfinite(c.vy) || std::hypot(c.vx,c.vy)>2.5+1e-12)
    return b;
  const double cs=std::cos(c.gimbal_yaw_map), sn=std::sin(c.gimbal_yaw_map);
  const float vx=cs*c.vx+sn*c.vy, vy=-sn*c.vx+cs*c.vy;
  if(std::hypot(vx,vy)>2.5f) return b;
  b[3]=1;
  std::memcpy(b.data()+16,&c.expires_ns,8);
  std::memcpy(b.data()+24,&vx,4);
  std::memcpy(b.data()+28,&vy,4);
  return b;
}

class Nv1Output {
 public:
  explicit Nv1Output(const std::string& name) {
    sockaddr_un addr{};
    addr.sun_family=AF_UNIX;
    if(name.empty() || name.size()+3>=sizeof addr.sun_path || name.find(char(0))!=std::string::npos)
      throw std::invalid_argument("invalid navigation_socket");
    std::memcpy(addr.sun_path+1,name.data(),name.size());
    const auto len=offsetof(sockaddr_un,sun_path)+1+name.size();
    std::memcpy(addr.sun_path+1+name.size(),".tx",3);
    fd_=socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
    if(fd_<0 || bind(fd_,reinterpret_cast<sockaddr*>(&addr),len+3)<0 ||
       connect(fd_,reinterpret_cast<sockaddr*>(&addr),len)<0) {
      const int err=errno;
      if(fd_>=0) close(fd_);
      throw std::system_error(err,std::generic_category(),"NV1: check vision listener and duplicate publishers");
    }
  }
  Nv1Output(const Nv1Output&)=delete;
  Nv1Output& operator=(const Nv1Output&)=delete;
  ~Nv1Output(){close(fd_);}
  void submit(const Command& c) {
    const auto b=nv1Payload(c);
    if(send(fd_,b.data(),b.size(),MSG_DONTWAIT|MSG_NOSIGNAL)!=ssize_t(b.size())){
      last_submission=0;
      throw std::system_error(errno,std::generic_category(),"NV1 submission failed");
    }
    last_submission=c.stamp_ns;
  }
  Time last_submission=0; // local delivery only, never an MCU acknowledgement
 private:
  int fd_=-1;
};
}
