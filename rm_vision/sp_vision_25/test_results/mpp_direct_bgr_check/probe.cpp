#include <rk_mpi.h>
#include <mpp_buffer.h>
#include <mpp_packet.h>
#include <mpp_frame.h>
#include <mpp_task.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <fstream>
#include <iostream>
#include <iterator>
#include <cstring>
#include <stdexcept>
static void ck(MPP_RET r,const char*s){if(r)throw std::runtime_error(std::string(s)+" status="+std::to_string(r));}
int main(int argc,char**argv){
 if(argc!=4)return 2;
 MppCtx ctx=nullptr;MppApi*api=nullptr;MppBufferGroup group=nullptr;MppBuffer in=nullptr,out=nullptr;MppPacket pkt=nullptr;MppFrame frame=nullptr;
 int result=1;bool submitted=false,completed=false;
 try{
  std::ifstream f(argv[1],std::ios::binary);if(!f)throw std::runtime_error("input unavailable");
  std::vector<unsigned char> jpeg((std::istreambuf_iterator<char>(f)),{});auto ref=cv::imdecode(jpeg,cv::IMREAD_COLOR);if(ref.empty())throw std::runtime_error("bad JPEG");
  MppFrameFormat fmt=static_cast<MppFrameFormat>(std::stoul(argv[2],nullptr,0));
  ck(mpp_create(&ctx,&api),"create");ck(mpp_init(ctx,MPP_CTX_DEC,MPP_VIDEO_CodingMJPEG),"init");
  auto control=api->control(ctx,MPP_DEC_SET_OUTPUT_FORMAT,&fmt);std::cout<<"requested="<<int(fmt)<<" control="<<control<<std::endl;ck(control,"output format");
  ck(mpp_buffer_group_get_internal(&group,MPP_BUFFER_TYPE_DRM),"group");
  ck(mpp_buffer_get(group,&in,jpeg.size()+4096),"input");
  // Oversize for all tested layouts, including a misreported 32-bit output.
  size_t bytes=size_t((ref.cols+63)&~63)*size_t((ref.rows+63)&~63)*8+65536;
  ck(mpp_buffer_get(group,&out,bytes),"output");
  ck(mpp_buffer_sync_begin(in),"sync input");memcpy(mpp_buffer_get_ptr(in),jpeg.data(),jpeg.size());ck(mpp_buffer_sync_end(in),"sync input end");
  ck(mpp_buffer_sync_begin(out),"sync output init");memset(mpp_buffer_get_ptr(out),0xa5,bytes);ck(mpp_buffer_sync_end(out),"sync output init end");
  ck(mpp_packet_init_with_buffer(&pkt,in),"packet");mpp_packet_set_length(pkt,jpeg.size());ck(mpp_frame_init(&frame),"frame");mpp_frame_set_buffer(frame,out);
  MppTask task=nullptr;ck(api->poll(ctx,MPP_PORT_INPUT,static_cast<MppPollType>(2000)),"input poll");ck(api->dequeue(ctx,MPP_PORT_INPUT,&task),"input dequeue");
  ck(mpp_task_meta_set_packet(task,KEY_INPUT_PACKET,pkt),"set packet");ck(mpp_task_meta_set_frame(task,KEY_OUTPUT_FRAME,frame),"set frame");ck(api->enqueue(ctx,MPP_PORT_INPUT,task),"submit");submitted=true;
  ck(api->poll(ctx,MPP_PORT_OUTPUT,static_cast<MppPollType>(2000)),"output poll");ck(api->dequeue(ctx,MPP_PORT_OUTPUT,&task),"output dequeue");
  MppFrame got=nullptr;ck(mpp_task_meta_get_frame(task,KEY_OUTPUT_FRAME,&got),"get frame");
  auto actual=mpp_frame_get_fmt(got);auto hs=mpp_frame_get_hor_stride(got),vs=mpp_frame_get_ver_stride(got);auto err=mpp_frame_get_errinfo(got),discard=mpp_frame_get_discard(got);
  std::cout<<"actual="<<int(actual)<<" width="<<mpp_frame_get_width(got)<<" height="<<mpp_frame_get_height(got)<<" stride="<<hs<<" vstride="<<vs<<" err="<<err<<" discard="<<discard<<std::endl;
  ck(api->enqueue(ctx,MPP_PORT_OUTPUT,task),"output return");
  ck(api->poll(ctx,MPP_PORT_INPUT,static_cast<MppPollType>(2000)),"completion poll");ck(api->dequeue(ctx,MPP_PORT_INPUT,&task),"completion dequeue");ck(api->enqueue(ctx,MPP_PORT_INPUT,task),"completion return");completed=true;
  ck(mpp_buffer_sync_ro_begin(out),"sync read");
  std::ofstream raw(std::string(argv[3])+".raw",std::ios::binary);raw.write(static_cast<char*>(mpp_buffer_get_ptr(out)),bytes);raw.close();
  int channels=(fmt==MPP_FMT_BGR888 || fmt==MPP_FMT_RGB888)?3:4;
  bool layout=actual==fmt && !err && !discard && hs>=unsigned(ref.cols*channels) && vs>=unsigned(ref.rows) && size_t(hs)*vs<=bytes;
  if(layout){
   cv::Mat image(ref.rows,ref.cols,CV_MAKETYPE(CV_8U,channels),mpp_buffer_get_ptr(out),hs),bgr;
   if(channels==3){if(fmt==MPP_FMT_RGB888)cv::cvtColor(image,bgr,cv::COLOR_RGB2BGR);else bgr=image;}
   else if(fmt==MPP_FMT_BGRA8888)cv::cvtColor(image,bgr,cv::COLOR_BGRA2BGR);else throw std::runtime_error("comparison format not implemented");
   cv::Mat diff;cv::absdiff(ref,bgr,diff);auto mean=cv::mean(diff);double maxval=0;cv::minMaxLoc(diff.reshape(1),nullptr,&maxval);
   std::cout<<"MAE="<<(mean[0]+mean[1]+mean[2])/3<<" max="<<maxval<<std::endl; if(!cv::imwrite(std::string(argv[3])+".png",bgr))throw std::runtime_error("PNG write failed");result=0;
  }else{std::cerr<<"Requested packed output layout NOT verified"<<std::endl;result=3;}
  ck(mpp_buffer_sync_ro_end(out),"sync read end");
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;}
 if(ctx)mpp_destroy(ctx);
 if(pkt)mpp_packet_deinit(&pkt);
 if(frame&&(!submitted||completed))mpp_frame_deinit(&frame);
 if(out)mpp_buffer_put(out);if(in)mpp_buffer_put(in);if(group)mpp_buffer_group_put(group);
 return result;
}
