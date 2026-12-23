#include "GxIAPI.h"
#include <iostream>
#include <stdexcept>
#include <chrono>
#include <string>
void ck(GX_STATUS s,const char* name) { if(s){char msg[1024]={};size_t len=sizeof(msg);GX_STATUS e;GXGetLastError(&e,msg,&len);throw std::runtime_error(std::string(name)+" status="+std::to_string(s)+" "+msg);} }
int main(int argc, char** argv){try{
ck(GXInitLib(),"init");uint32_t count=0;ck(GXUpdateDeviceList(&count,1000),"enumerate");std::cout<<"device_count="<<count<<std::endl;if(!count)return 2;
GX_DEV_HANDLE h=nullptr;ck(GXOpenDeviceByIndex(1,&h),"open");
for(auto item:{std::pair<GX_FEATURE_ID_CMD,const char*>(GX_INT_WIDTH_MAX,"width_max"),{GX_INT_HEIGHT_MAX,"height_max"},{GX_INT_WIDTH,"width"},{GX_INT_HEIGHT,"height"},{GX_INT_PAYLOAD_SIZE,"payload_bytes"}}){int64_t v;ck(GXGetInt(h,item.first,&v),item.second);std::cout<<item.second<<"="<<v<<std::endl;}
int64_t pf;ck(GXGetEnum(h,GX_ENUM_PIXEL_FORMAT,&pf),"pixel_format");std::cout<<"pixel_format="<<pf<<std::endl;
GX_FLOAT_RANGE r;ck(GXGetFloatRange(h,GX_FLOAT_ACQUISITION_FRAME_RATE,&r),"fps_range");std::cout<<"fps_min="<<r.dMin<<" fps_max="<<r.dMax<<std::endl;
GX_FLOAT_RANGE er;ck(GXGetFloatRange(h,GX_FLOAT_EXPOSURE_TIME,&er),"exposure_range");std::cout<<"exposure_min_us="<<er.dMin<<" exposure_max_us="<<er.dMax<<std::endl;
ck(GXSetEnum(h,GX_ENUM_EXPOSURE_AUTO,GX_EXPOSURE_AUTO_OFF),"exposure_auto_off");
ck(GXSetFloat(h,GX_FLOAT_EXPOSURE_TIME,2000),"exposure_2000us");
ck(GXSetEnum(h,GX_ENUM_ACQUISITION_FRAME_RATE_MODE,GX_ACQUISITION_FRAME_RATE_MODE_ON),"frame_rate_mode");
ck(GXSetFloat(h,GX_FLOAT_ACQUISITION_FRAME_RATE,argc>2 ? std::stod(argv[2]) : r.dMax),"request_max_fps");
double actual=0;ck(GXGetFloat(h,GX_FLOAT_CURRENT_ACQUISITION_FRAME_RATE,&actual),"current_acquisition_frame_rate");std::cout<<"current_allowed_acquisition_fps="<<actual<<std::endl;

GX_DS_HANDLE ds=nullptr;ck(GXGetDataStreamHandleFromDev(h,1,&ds),"stream_handle");
for(const char* key:{"StreamTransferSize","StreamTransferNumberUrb"}) {GX_INT_VALUE v;auto st=GXGetIntValue(ds,key,&v);std::cout<<key<<" status="<<st;if(!st)std::cout<<" value="<<v.nCurValue<<" min="<<v.nMin<<" max="<<v.nMax;std::cout<<std::endl;}
int64_t limit=0;auto lst=GXGetInt(h,GX_INT_DEVICE_LINK_THROUGHPUT_LIMIT,&limit);std::cout<<"link_throughput_limit_status="<<lst<<" bytes_per_s="<<limit<<std::endl;
if(argc>1 && std::string(argv[1])=="stream") {
 ck(GXSetEnum(h,GX_ENUM_TRIGGER_MODE,GX_TRIGGER_MODE_OFF),"trigger_off");
 ck(GXSetAcqusitionBufferNumber(h,6),"buffer_count");
 ck(GXStreamOn(h),"stream_on");
 using C=std::chrono::steady_clock; auto start=C::now(),first=start,last=start;size_t good=0,bad=0,timeouts=0,gaps=0;uint64_t prev=0;
 while(std::chrono::duration<double>(C::now()-start).count()<10) {PGX_FRAME_BUFFER f=nullptr;GX_STATUS st=GXDQBuf(h,&f,1000);if(st==GX_STATUS_TIMEOUT){timeouts++;continue;}ck(st,"dequeue");if(f->nStatus==GX_FRAME_STATUS_SUCCESS){auto now=C::now();if(!good)first=now;else if(f->nFrameID>prev+1)gaps+=f->nFrameID-prev-1;prev=f->nFrameID;last=now;good++;}else bad++;ck(GXQBuf(h,f),"requeue");}
 std::cout<<"sdk_good="<<good<<" sdk_bad="<<bad<<" timeouts="<<timeouts<<" frame_id_gaps="<<gaps;if(good>1)std::cout<<" sdk_receive_fps="<<(good-1)/std::chrono::duration<double>(last-first).count();std::cout<<std::endl;
 GXStreamOff(h);
 if(good<2 || bad || timeouts || gaps){GXCloseDevice(h);GXCloseLib();return 3;}
}
GXCloseDevice(h);GXCloseLib();return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;GXCloseLib();return 1;}}
