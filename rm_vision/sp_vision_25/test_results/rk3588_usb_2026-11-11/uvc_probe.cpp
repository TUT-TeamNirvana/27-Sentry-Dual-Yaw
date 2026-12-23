#include <libusb.h>
#include <array>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

using Control=std::array<unsigned char,26>; // The cameras advertise UVC 1.00.
static uint32_t get32(const Control& b,int p){return uint32_t(b[p])|(uint32_t(b[p+1])<<8)|(uint32_t(b[p+2])<<16)|(uint32_t(b[p+3])<<24);}
static void put32(Control& b,int p,uint32_t v){for(int i=0;i<4;++i)b[p+i]=(v>>(8*i))&255;}
static int query(libusb_device_handle*h,int request,int selector,Control&b){return libusb_control_transfer(h,request==1?0x21:0xa1,request,selector<<8,1,b.data(),b.size(),1000);}
static void log(const std::string&stage,int rc,const Control&b){
 std::cout<<stage<<','<<rc<<','<<int(b[2])<<','<<int(b[3])<<','<<get32(b,4)<<','<<get32(b,18)<<','<<get32(b,22)<<',';
 for(auto v:b)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(v);
 std::cout<<std::dec<<'\n';
}
int main(int argc,char**argv){
 if(argc!=2&&argc!=3)return 2;
 const bool attach_only=argc==3&&std::string(argv[2])=="--attach-driver";
 if(argc==3&&!attach_only)return 2;
 const int port=std::stoi(argv[1]);libusb_context*ctx=nullptr;libusb_device_handle*h=nullptr;
 bool claimed0=false,claimed1=false,saved=false;Control original{};int result=0;
 try{
  if(libusb_init(&ctx)<0)throw std::runtime_error("libusb_init");
  libusb_device**list=nullptr;const auto count=libusb_get_device_list(ctx,&list);
  if(count<0)throw std::runtime_error("enumeration failed");
  for(ssize_t i=0;i<count;++i){
   libusb_device_descriptor d{};libusb_get_device_descriptor(list[i],&d);uint8_t ports[8]{};
   const int depth=libusb_get_port_numbers(list[i],ports,8);
   if(d.idVendor==0x0bda&&d.idProduct==0x5856&&libusb_get_bus_number(list[i])==1&&depth==3&&ports[0]==1&&ports[1]==2&&ports[2]==port){
    const int rc=libusb_open(list[i],&h);if(rc<0){libusb_free_device_list(list,1);throw std::runtime_error(libusb_error_name(rc));}break;
   }
  }
  libusb_free_device_list(list,1);if(!h)throw std::runtime_error("requested stable USB port not found");
  if(attach_only){
   int active=libusb_kernel_driver_active(h,0);
   if(active<0)throw std::runtime_error(libusb_error_name(active));
   if(!active){const int rc=libusb_attach_kernel_driver(h,0);std::cerr<<"attach_control_driver="<<rc<<'\n';if(rc<0)throw std::runtime_error(libusb_error_name(rc));}
   const int control=libusb_kernel_driver_active(h,0),stream=libusb_kernel_driver_active(h,1);
   std::cout<<"port="<<port<<" control_driver_active="<<control<<" streaming_driver_active="<<stream<<'\n';
   if(control!=1||stream!=1)throw std::runtime_error("UVC driver restoration verification failed");
   libusb_close(h);libusb_exit(ctx);return 0;
  }
  int rc=libusb_set_auto_detach_kernel_driver(h,1);if(rc<0)throw std::runtime_error(libusb_error_name(rc));
  rc=libusb_claim_interface(h,0);if(rc<0)throw std::runtime_error(libusb_error_name(rc));claimed0=true;
  rc=libusb_claim_interface(h,1);if(rc<0)throw std::runtime_error(libusb_error_name(rc));claimed1=true;
  rc=libusb_set_interface_alt_setting(h,1,0);if(rc<0)throw std::runtime_error(libusb_error_name(rc));
  std::cout<<"stage,transfer_result,format,frame,interval_100ns,max_frame_bytes,max_payload_bytes,raw_hex\n";
  rc=query(h,0x81,1,original);log("original_GET_CUR_PROBE",rc,original);if(rc!=26)throw std::runtime_error("GET_CUR PROBE length mismatch");saved=true;
  for(int request:{0x82,0x83,0x87}){Control b{};rc=query(h,request,1,b);log("capability_"+std::to_string(request),rc,b);}
  for(uint32_t size:{512u,768u,1024u}){
   Control requested=original;requested[0]=1;requested[1]=0;requested[2]=1;requested[3]=2;
   put32(requested,4,1000000);put32(requested,18,4160000);put32(requested,22,size);
   rc=query(h,1,1,requested);log("SET_CUR_PROBE_"+std::to_string(size),rc,requested);
   if(rc!=26){result=1;continue;}
   Control accepted{};rc=query(h,0x81,1,accepted);log("GET_CUR_PROBE_"+std::to_string(size),rc,accepted);
   if(rc!=26)result=1;
  }
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';result=1;}
 if(h){
  if(saved){const int rc=query(h,1,1,original);log("RESTORE_PROBE",rc,original);if(rc!=26)result=1;}
  if(claimed1){const int rc=libusb_release_interface(h,1);std::cerr<<"release_interface1="<<rc<<'\n';if(rc<0)result=1;}
  if(claimed0){const int rc=libusb_release_interface(h,0);std::cerr<<"release_interface0="<<rc<<'\n';if(rc<0)result=1;}
  libusb_close(h);
 }
 if(ctx)libusb_exit(ctx);
 return result;
}
