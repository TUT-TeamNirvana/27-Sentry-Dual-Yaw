#include "io/gimbal/gimbal.hpp"
namespace host {
#include "io/gimbal/nv1.h"
}
using host::NV1_SIZE;
#include "tools/crc.hpp"
#include "nv1_output.hpp"
#include <cassert>
#include <fstream>
#include <future>
#include <poll.h>
#include <pty.h>
using namespace tdt_navigation;
using namespace std::chrono_literals;
extern "C" {
#include "pc_usb_link.h"
extern uint32_t test_tick;
}

static PcUsbSnapshot receive(const uint8_t *bytes,size_t length,uint32_t tick) {
  test_tick=tick;
  if(length) PcUsbReceiveISR(bytes,length);
  PcUsbTaskStep();
  PcUsbSnapshot snapshot{};
  PcUsbRead(&snapshot);
  return snapshot;
}
static uint64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}
static void read_exact(int fd,uint8_t *p,size_t count) {
  while(count) {
    pollfd f{fd,POLLIN,0};
    assert(poll(&f,1,500)==1);
    auto n=read(fd,p,count);
    assert(n>0);
    count-=n;
    p+=n;
  }
}
int main() {
  static_assert(sizeof(io::VisionToGimbal)==37);
  static_assert(sizeof(io::GimbalToVision)==43);
  int master,slave;
  char path[128];
  termios tty{};
  cfmakeraw(&tty);
  assert(openpty(&master,&slave,path,&tty,nullptr)==0);
  const auto name="nv1-test-"+std::to_string(getpid());
  std::ofstream("test.yaml")<<"com_port: "<<path<<"\ncom_baudrate: 921600\nnavigation_socket: "<<name<<"\n";
  io::GimbalToVision feedback{};
  feedback.q[0]=1;
  feedback.crc16=tools::get_crc16(reinterpret_cast<uint8_t*>(&feedback),41);
  auto pulse=[&]{assert(write(master,&feedback,sizeof feedback)==sizeof feedback);};
  auto future=std::async(std::launch::async,[]{return std::make_unique<io::Gimbal>("test.yaml");});
  for(int i=0;i<100 && future.wait_for(5ms)!=std::future_status::ready;++i)pulse();
  assert(future.wait_for(200ms)==std::future_status::ready);
  auto owner=future.get();
  PcUsbInit();
  static_assert(NV1_FRAME_BYTES==NV1_SIZE && NV1_MAX_TTL_NS==100000000);
  auto output=std::make_unique<Nv1Output>(name);
  Command c{};
  c.sequence=UINT32_MAX;c.valid=true;c.vx=1;c.gimbal_yaw_map=M_PI/2;
  auto stamp=[&]{c.stamp_ns=now_ns();c.expires_ns=c.stamp_ns+100000000;};
  owner->send(io::VisionToGimbal{});
  stamp();output->submit(c);pulse();
  uint8_t stream[37+NV1_SIZE];
  read_exact(master,stream,sizeof stream);
  assert(!memcmp(stream,"SP",2)&&tools::check_crc16(stream,37));
  assert(!memcmp(stream+37,"NV",2)&&tools::check_crc16(stream+37,NV1_SIZE));
  auto r=receive(stream,sizeof stream,10);
  // 71ea039+: 按 USB 帧尾接收时间计算 TTL，不依赖主机 Unix 对时。
  assert(r.command_count==1 && !r.nav_clock_synced && r.nav_count==1 && r.nav_valid);
  assert(r.nav_seq==UINT32_MAX && std::abs(r.nav_vx)<1e-6 && r.nav_vy==-1);
  assert(r.nav_expires_ns==uint64_t(c.expires_ns) && r.nav_local_deadline_us==110000);
  for(unsigned split=0;split<=sizeof stream;++split){
    PcUsbInit();
    receive(stream,split,10);
    r=receive(stream+split,sizeof stream-split,11);
    const uint64_t end_ms=(split==sizeof stream)?10ULL:11ULL;
    assert(r.command_count==1 && r.nav_count==1 && r.nav_valid && !r.nav_clock_synced);
    assert(r.nav_seq==UINT32_MAX && std::abs(r.nav_vx)<1e-6 && r.nav_vy==-1);
    assert(r.nav_expires_ns==uint64_t(c.expires_ns) && r.nav_local_deadline_us==end_ms*1000ULL+100000ULL);
  }
  r=receive(stream+37,NV1_SIZE,60);
  assert(r.nav_count==1 && g_pc_usb_debug.nv1_rejected==1);
  float x,y;
  test_tick=109;assert(PcUsbReadNavVelocity(&x,&y) && y==-1);
  test_tick=110;assert(!PcUsbReadNavVelocity(&x,&y) && x==0 && y==0);

  // 序号回绕与最新帧覆盖。
  uint8_t packet[NV1_SIZE];
  auto submit=[&](uint32_t tick){
    stamp();output->submit(c);pulse();read_exact(master,packet,sizeof packet);
    return receive(packet,sizeof packet,tick);
  };
  ++c.sequence;c.gimbal_yaw_map=-M_PI/2;
  r=submit(110);
  assert(r.nav_valid && r.nav_seq==0 && r.nav_vy==1 && r.nav_local_deadline_us==210000);
  ++c.sequence;stamp();output->submit(c);
  ++c.sequence;c.valid=false;
  r=submit(130);
  assert(!r.nav_valid && r.nav_seq==2 && g_pc_usb_debug.nv1_revoke_frames==1);
  for(int i=16;i<32;i++)assert(packet[i]==0);

  // 重新启动导航后，旧序号不得自动重建基线。
  output.reset();output=std::make_unique<Nv1Output>(name);
  c.sequence=1;c.valid=true;c.gimbal_yaw_map=0;
  r=submit(140);
  assert(!r.nav_valid && r.nav_seq==2);
  PcUsbResetNavSession();
  receive(nullptr,0,141);
  r=submit(150);
  assert(r.nav_valid && r.nav_seq==1 && r.nav_vx==1 && r.nav_vy==0);

  // 入队积压超过 100ms 必须拒收，且推进序号基线防止重放续期。
  ++c.sequence;stamp();output->submit(c);pulse();read_exact(master,packet,sizeof packet);
  test_tick=160;
  PcUsbReceiveISR(packet,sizeof packet);
  r=receive(nullptr,0,260);
  assert(!r.nav_valid && r.nav_seq==1 && g_pc_usb_debug.nv1_rejected>=1);
  r=receive(packet,sizeof packet,261);
  assert(!r.nav_valid);

  // USB 断开重连应立即失效并重置会话。
  ++c.sequence;r=submit(270);
  assert(r.nav_valid && r.nav_seq==3);
  PcUsbDisconnectISR();
  assert(!PcUsbReadNavVelocity(&x,&y) && x==0 && y==0);
  receive(nullptr,0,271);
  c.sequence=0;r=submit(280);
  assert(r.nav_valid && r.nav_seq==0 && r.nav_vx==1 && r.nav_vy==0);

  // 9f52f18+: 2.3 m/s 必须端到端放行，>2.5 m/s 必须被拒绝。
  ++c.sequence;c.vx=2.3f;c.vy=0.0f;r=submit(281);
  assert(r.nav_valid && r.nav_seq==1 && std::abs(r.nav_vx-2.3f)<1e-5f && r.nav_vy==0.0f);
  c.vx=1.0f;

  packet[24]^=1;
  r=receive(packet,sizeof packet,282);
  assert(!r.nav_valid && g_pc_usb_debug.nv1_nv_crc_errors==1);
  for(float bad:{NAN,INFINITY,2.6f}){
    auto invalid=c;invalid.vx=bad;
    assert(nv1Payload(invalid)[3]==0);
    auto local=nv1Payload(c);
    memcpy(local.data()+24,&bad,4);
    host::Nv1Command decoded{};
    assert(!host::nv1_decode(local.data(),&decoded));
  }
  // 过期帧不得写入串口。随后 SP 标记帧确认接收线程已完成该轮处理。
  c.stamp_ns=now_ns()-200000000;c.expires_ns=c.stamp_ns+100000000;
  output->submit(c);feedback.bullet_count=17;
  feedback.crc16=tools::get_crc16(reinterpret_cast<uint8_t*>(&feedback),41);
  pulse();
  auto deadline=std::chrono::steady_clock::now()+500ms;
  while(owner->state().bullet_count!=17 && std::chrono::steady_clock::now()<deadline)
    std::this_thread::yield();
  assert(owner->state().bullet_count==17);
  owner->send(io::VisionToGimbal{});
  read_exact(master,stream,37);
  assert(!memcmp(stream,"SP",2)&&tools::check_crc16(stream,37));
  owner.reset();close(slave);close(master);
  puts("PASS SP37 + NV1/34 (rx-ttl), 72 splits, latest, CRC, backlog, expiry, reset, disconnect, wrap and timeout");
}
