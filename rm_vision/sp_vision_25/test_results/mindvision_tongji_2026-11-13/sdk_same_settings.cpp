#include <CameraApi.h>
#include <iostream>
#include <stdexcept>
#include <chrono>
void check(CameraSdkStatus s,const char* what) {if(s!=CAMERA_STATUS_SUCCESS)throw std::runtime_error(std::string(what)+" status="+std::to_string(s));}
int main(int argc,char**argv){CameraHandle h=-1;try{
 check(CameraSdkInit(1),"CameraSdkInit"); tSdkCameraDevInfo dev[8]={};int count=8;
 check(CameraEnumerateDevice(dev,&count),"CameraEnumerateDevice");std::cout<<"device_count="<<count<<std::endl;if(count!=1)return 2;
 std::cout<<"product="<<dev[0].acProductName<<" serial="<<dev[0].acSn<<" sdk_driver="<<dev[0].acDriverVersion<<" port="<<dev[0].acPortType<<std::endl;
 check(CameraInit(&dev[0],-1,-1,&h),"CameraInit");tSdkCameraCapbility cap={};check(CameraGetCapability(h,&cap),"CameraGetCapability");
 std::cout<<"width_max="<<cap.sResolutionRange.iWidthMax<<" height_max="<<cap.sResolutionRange.iHeightMax<<std::endl;
 tSdkImageResolution r={};check(CameraGetImageResolution(h,&r),"CameraGetImageResolution");std::cout<<"current_resolution="<<r.iWidth<<"x"<<r.iHeight<<" preset="<<r.iIndex<<std::endl;
 for(int i=0;i<cap.iImageSizeDesc;i++){auto a=cap.pImageSizeDesc[i];std::cout<<"preset="<<a.iIndex<<" size="<<a.iWidth<<"x"<<a.iHeight<<std::endl;}
 int speed=-1;check(CameraGetFrameSpeed(h,&speed),"CameraGetFrameSpeed");std::cout<<"current_speed_index="<<speed<<" speed_modes="<<cap.iFrameSpeedDesc<<std::endl;
 for(int i=0;i<cap.iFrameSpeedDesc;i++)std::cout<<"speed_index="<<cap.pFrameSpeedDesc[i].iIndex<<" description="<<cap.pFrameSpeedDesc[i].acDescription<<std::endl;
 int trigger=-1;check(CameraGetTriggerMode(h,&trigger),"CameraGetTriggerMode");std::cout<<"trigger_mode="<<trigger<<std::endl;
 double exp=0;check(CameraGetExposureTime(h,&exp),"CameraGetExposureTime");std::cout<<"exposure_us="<<exp<<std::endl;
 if(argc>1 && std::string(argv[1])=="stream") {
  check(CameraSetAeState(h,FALSE),"CameraSetAeState");
  check(CameraSetExposureTime(h,2000.0),"CameraSetExposureTime");
  check(CameraSetGamma(h,50),"CameraSetGamma");
  check(CameraSetIspOutFormat(h,CAMERA_MEDIA_TYPE_BGR8),"CameraSetIspOutFormat");
  check(CameraSetTriggerMode(h,0),"CameraSetTriggerMode");
  check(CameraSetFrameSpeed(h,1),"CameraSetFrameSpeed");
  int actual_speed=-1,actual_trigger=-1;double actual_exp=0;
  check(CameraGetFrameSpeed(h,&actual_speed),"read speed");
  check(CameraGetTriggerMode(h,&actual_trigger),"read trigger");
  check(CameraGetExposureTime(h,&actual_exp),"read exposure");
  std::cout<<"effective_speed="<<actual_speed<<" trigger="<<actual_trigger<<" exposure_us="<<actual_exp<<std::endl;
  check(CameraPlay(h),"CameraPlay");
  using C=std::chrono::steady_clock;auto start=C::now(),first=start,last=start;int good=0,timeouts=0,errors=0;int width=0,height=0;
  while(std::chrono::duration<double>(C::now()-start).count()<10) {
   tSdkFrameHead frame={};BYTE* data=nullptr;auto status=CameraGetImageBuffer(h,&frame,&data,100);
   if(status==CAMERA_STATUS_TIME_OUT){std::cerr<<"get_buffer_status="<<status<<std::endl;timeouts++;break;}
   if(status!=CAMERA_STATUS_SUCCESS){std::cerr<<"get_buffer_status="<<status<<std::endl;errors++;break;}
   auto t=C::now();if(!good)first=t;last=t;good++;width=frame.iWidth;height=frame.iHeight;
   check(CameraReleaseImageBuffer(h,data),"CameraReleaseImageBuffer");
  }
  tSdkFrameStatistic stat={};check(CameraGetFrameStatistic(h,&stat),"CameraGetFrameStatistic");
  std::cout<<"sdk_good="<<good<<" timeouts="<<timeouts<<" errors="<<errors<<" dimensions="<<width<<"x"<<height<<" total="<<stat.iTotal<<" capture="<<stat.iCapture<<" lost="<<stat.iLost;
  if(good>1)std::cout<<" sdk_receive_fps="<<(good-1)/std::chrono::duration<double>(last-first).count();std::cout<<std::endl;
  check(CameraUnInit(h),"CameraUnInit");return good>1 && errors==0 && timeouts==0 ? 0:3;
 }
 check(CameraUnInit(h),"CameraUnInit");return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;if(h!=-1)CameraUnInit(h);return 1;}}
