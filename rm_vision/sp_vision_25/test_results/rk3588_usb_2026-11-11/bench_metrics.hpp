#pragma once
#include <cstdint>
namespace bench {
struct DecodeMetrics { int64_t mpp_us=0, rga_us=0; bool pool_empty=false, invalid=false; };
struct CaptureMetrics { uint32_t flags=0; int64_t raw_timestamp_us=0; uint64_t error_buffers=0, empty_buffers=0; };
extern thread_local DecodeMetrics decode;
extern thread_local CaptureMetrics capture;
}
