from pathlib import Path
import hashlib,json
root=Path('test_results/mpp_rgb_vs_rga');root.mkdir(exist_ok=True)
source=Path('io/usbcamera/mpp_decoder.cpp').read_text()
def rep(s,a,b):
 assert s.count(a)==1,a
 return s.replace(a,b)
base='#include "bench_metrics.hpp"\n'+source
base=rep(base,'if (!mpp_buffer_get_ptr(input_))','const auto bench_mpp_begin=std::chrono::steady_clock::now();\n    if (!mpp_buffer_get_ptr(input_))')
base=rep(base,'if (!valid) return {};','bench::decode.mpp_us=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-bench_mpp_begin).count();\n    if (!valid) return {};\n    const auto bench_color_begin=std::chrono::steady_clock::now();')
base=rep(base,'lease->synced=true;','bench::decode.rga_us=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-bench_color_begin).count();\n    lease->synced=true;')
(root/'rga_decoder.cpp').write_text(base)
rgb='#include <opencv2/imgproc.hpp>\n'+base
rgb=rep(rgb,'if (imcheckHeader() != IM_STATUS_SUCCESS) throw std::runtime_error("RGA header/library version mismatch");','// Direct RGB output: no RGA setup.')
rgb=rep(rgb,'check(mpp_init(ctx_, MPP_CTX_DEC, MPP_VIDEO_CodingMJPEG), "MJPEG init");','check(mpp_init(ctx_, MPP_CTX_DEC, MPP_VIDEO_CodingMJPEG), "MJPEG init");\n      MppFrameFormat output_format=MPP_FMT_RGB888;\n      check(api_->control(ctx_, MPP_DEC_SET_OUTPUT_FORMAT, &output_format), "RGB888 output format");')
a=rgb.index('      yuv_handle_ = importbuffer_fd(');b=rgb.index('      rgb_ = ',a);rgb=rgb[:a]+rgb[b:]
a=rgb.index('        slot.handle = importbuffer_fd(');b=rgb.index('\n      }',a);rgb=rgb[:a]+rgb[b:]
rgb=rep(rgb,'hs >= width && vs >= height','hs >= width*3 && vs >= height')
rgb=rep(rgb,'(format == MPP_FMT_YUV420SP || format == MPP_FMT_YUV422SP)','format == MPP_FMT_RGB888')
rgb=rep(rgb,'size_t(hs) * vs <= yuv_bytes_ / 2','size_t(hs) * vs <= yuv_bytes_')
a=rgb.index('    const int src_format = ');b=rgb.index('    if (mpp_buffer_sync_ro_begin(rgb_',a)
rgb=rgb[:a]+'''    if (mpp_buffer_sync_ro_begin(yuv_) != MPP_OK) fail("RGB read sync failed");
    auto buffer=rgb_->slots[lease->index].buffer;
    if (mpp_buffer_sync_begin(buffer) != MPP_OK) fail("BGR write sync failed");
    cv::Mat src(height,width,CV_8UC3,mpp_buffer_get_ptr(yuv_),hs);
    cv::Mat dst(height,width,CV_8UC3,mpp_buffer_get_ptr(buffer),rgb_stride_);
    cv::cvtColor(src,dst,cv::COLOR_RGB2BGR);
    if (mpp_buffer_sync_end(buffer) != MPP_OK) fail("BGR write sync end failed");
    if (mpp_buffer_sync_ro_end(yuv_) != MPP_OK) fail("RGB read sync end failed");
'''+rgb[b:]
rgb=rep(rgb,'make_mpp_decoder(const DecoderOptions & options)','make_rgb_decoder(const DecoderOptions & options)')
(root/'rgb_decoder.cpp').write_text(rgb)
(root/'source_hashes.json').write_text(json.dumps({'baseline_source_sha256':hashlib.sha256(source.encode()).hexdigest(),'baseline_commit':'6ca5ea2','method':'Test-only copies; identical MPP task and lease code, output format and conversion differ'},indent=2)+'\n')
