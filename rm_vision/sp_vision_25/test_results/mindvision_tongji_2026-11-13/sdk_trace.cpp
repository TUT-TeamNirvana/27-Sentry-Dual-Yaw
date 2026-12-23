#include <CameraApi.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
using C=std::chrono::steady_clock;
struct Trace{FILE*f=nullptr;unsigned count=0;Trace(){const char*p=std::getenv("SDK_TRACE");if(p){f=fopen(p,"w");if(f)fprintf(f,"call,host_end_s,duration_ms,status,width,height,sdk_timestamp_0p1ms\n");}}~Trace(){if(f)fclose(f);}void write(const char*name,C::time_point begin,int status,tSdkFrameHead*h){if(!f||count++>=100000)return;auto end=C::now();fprintf(f,"%s,%.9f,%.6f,%d,%d,%d,%u\n",name,std::chrono::duration<double>(end.time_since_epoch()).count(),std::chrono::duration<double,std::milli>(end-begin).count(),status,h&&status==0?h->iWidth:0,h&&status==0?h->iHeight:0,h&&status==0?h->uiTimeStamp:0);if(status||count%100==0)fflush(f);}};
static Trace trace;
extern "C" CameraSdkStatus __real_CameraGetImageBuffer(CameraHandle,tSdkFrameHead*,BYTE**,UINT);
extern "C" CameraSdkStatus __real_CameraImageProcess(CameraHandle,BYTE*,BYTE*,tSdkFrameHead*);
extern "C" CameraSdkStatus __real_CameraReleaseImageBuffer(CameraHandle,BYTE*);
extern "C" CameraSdkStatus __wrap_CameraGetImageBuffer(CameraHandle c,tSdkFrameHead*h,BYTE**b,UINT timeout){auto begin=C::now();auto r=__real_CameraGetImageBuffer(c,h,b,timeout);trace.write("get",begin,r,h);return r;}
extern "C" CameraSdkStatus __wrap_CameraImageProcess(CameraHandle c,BYTE*in,BYTE*out,tSdkFrameHead*h){auto begin=C::now();auto r=__real_CameraImageProcess(c,in,out,h);trace.write("process",begin,r,h);return r;}
extern "C" CameraSdkStatus __wrap_CameraReleaseImageBuffer(CameraHandle c,BYTE*b){auto begin=C::now();auto r=__real_CameraReleaseImageBuffer(c,b);trace.write("release",begin,r,nullptr);return r;}
