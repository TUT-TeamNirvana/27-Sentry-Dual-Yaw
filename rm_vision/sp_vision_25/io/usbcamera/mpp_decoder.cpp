// Adapted from gaoyuheng123/rm_vision rm_camera; see THIRD_PARTY.md.
#define MODULE_TAG "sp_camera"
#include "decoder.hpp"
#include "detail/green_gain.hpp"
#include "detail/jpeg_layout.hpp"
#include "detail/mpp_ownership.hpp"
#include <rk_mpi.h>
#include <mpp_buffer.h>
#include <mpp_frame.h>
#include <mpp_packet.h>
#include <mpp_task.h>
#include <im2d.hpp>
#include <rga.h>
#include <atomic>
#include <chrono>
#include <climits>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace sp_camera {
namespace {
void check(MPP_RET result, const char * what) {
  if (result != MPP_OK) throw std::runtime_error(std::string("MPP: ") + what);
}
size_t aligned(unsigned n) { return (size_t(n) + 15u) & ~size_t(15u); }
size_t multiply(size_t a, size_t b) {
  if (b && a > SIZE_MAX / b) throw std::invalid_argument("decoder geometry overflows");
  return a * b;
}
struct DmaPool {
  struct Slot { MppBuffer buffer = nullptr; rga_buffer_handle_t handle = 0; bool busy = false; };
  MppBufferGroup group = nullptr;
  std::vector<Slot> slots;
  size_t bytes = 0;
  int sync_end_error = 0;
  std::mutex mutex;
  ~DmaPool() {
    for (auto & slot : slots) {
      if (slot.handle) releasebuffer_handle(slot.handle);
      if (slot.buffer) mpp_buffer_put(slot.buffer);
    }
    if (group) mpp_buffer_group_put(group);
  }
};
struct Lease final : Buffer {
  std::shared_ptr<DmaPool> pool;
  size_t index;
  bool synced = false;
  bool writable = false;
  Lease(std::shared_ptr<DmaPool> p, size_t i) : pool(std::move(p)), index(i) {}
  ~Lease() override {
    auto & slot = pool->slots[index];
    const auto result = !synced ? MPP_OK
      : (writable ? mpp_buffer_sync_end(slot.buffer) : mpp_buffer_sync_ro_end(slot.buffer));
    std::lock_guard<std::mutex> lock(pool->mutex);
    release_mpp_rgb_slot(slot.busy, pool->sync_end_error, result);
  }
  const uint8_t * data() const override { return static_cast<const uint8_t *>(mpp_buffer_get_ptr(pool->slots[index].buffer)); }
  size_t size() const override { return pool->bytes; }
};
class MppDecoder final : public Decoder {
  DecoderOptions options_;
  MppCtx ctx_ = nullptr;
  MppApi * api_ = nullptr;
  MppBufferGroup group_ = nullptr;
  MppBuffer input_ = nullptr, yuv_ = nullptr;
  rga_buffer_handle_t yuv_handle_ = 0;
  std::shared_ptr<DmaPool> rgb_;
  MppPacket packet_ = nullptr;
  MppFrame frame_ = nullptr;
  MppOwnership ownership_;
  bool poisoned_ = false;
  size_t yuv_bytes_ = 0, rgb_stride_ = 0, rgb_height_ = 0;
  std::atomic<uint16_t> green_gain_q7_{kNeutralGreenGainQ7};
  void cleanup() noexcept {
    // mpp_destroy joins the worker; reset does not quiesce an MJPEG task.
    if (ctx_) { mpp_destroy(ctx_); ctx_ = nullptr; }
    if (packet_) mpp_packet_deinit(&packet_);
    if (frame_ && ownership_.frame_owned_by_caller()) mpp_frame_deinit(&frame_);
    frame_ = nullptr;
    if (yuv_handle_) { releasebuffer_handle(yuv_handle_); yuv_handle_ = 0; }
    if (input_) { mpp_buffer_put(input_); input_ = nullptr; }
    if (yuv_) { mpp_buffer_put(yuv_); yuv_ = nullptr; }
    if (group_) { mpp_buffer_group_put(group_); group_ = nullptr; }
    rgb_.reset();
  }
  MppTask take(MppPortType port, std::chrono::steady_clock::time_point deadline) {
    auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
    if (left <= 0) return nullptr;
    if (api_->poll(ctx_, port, static_cast<MppPollType>(left)) != MPP_OK) return nullptr;
    MppTask task = nullptr;
    if (api_->dequeue(ctx_, port, &task) != MPP_OK) return nullptr;
    return task;
  }
  [[noreturn]] void fail(const char * message) { poisoned_ = true; throw std::runtime_error(message); }
 public:
  explicit MppDecoder(const DecoderOptions & o) : options_(o) {
    if (!o.width || !o.height || (o.width & 1) || (o.height & 1) || !o.pool_size ||
        !o.input_capacity || o.input_capacity > INT_MAX || o.timeout_ms <= 0 || o.timeout_ms > 8000)
      throw std::invalid_argument("invalid MPP geometry, pool, capacity or timeout");
    green_gain_q7_.store(green_gain_to_q7(o.green_gain), std::memory_order_relaxed);
    const auto ws = aligned(o.width), hs = aligned(o.height);
    yuv_bytes_ = multiply(multiply(ws, hs), 4);
    rgb_stride_ = multiply(ws, 3); rgb_height_ = hs;
    const auto rgb_bytes = multiply(rgb_stride_, hs);
    if (ws > INT_MAX || hs > INT_MAX || yuv_bytes_ > INT_MAX || rgb_bytes > INT_MAX || rgb_stride_ > UINT32_MAX)
      throw std::invalid_argument("MPP/RGA allocation exceeds supported size");
    try {
      if (imcheckHeader() != IM_STATUS_SUCCESS) throw std::runtime_error("RGA header/library version mismatch");
      check(mpp_create(&ctx_, &api_), "create");
      check(mpp_init(ctx_, MPP_CTX_DEC, MPP_VIDEO_CodingMJPEG), "MJPEG init");
      check(mpp_buffer_group_get_internal(&group_, MPP_BUFFER_TYPE_DRM), "DMA group");
      check(mpp_buffer_get(group_, &input_, o.input_capacity), "input allocation");
      check(mpp_buffer_get(group_, &yuv_, yuv_bytes_), "YUV allocation");
      if (mpp_buffer_get_size(yuv_) > INT_MAX) throw std::runtime_error("YUV allocation exceeds RGA import limit");
      yuv_handle_ = importbuffer_fd(mpp_buffer_get_fd(yuv_), static_cast<int>(mpp_buffer_get_size(yuv_)));
      if (!yuv_handle_) throw std::runtime_error("RGA YUV import failed");
      rgb_ = std::make_shared<DmaPool>(); rgb_->bytes = rgb_bytes;
      check(mpp_buffer_group_get_internal(&rgb_->group, MPP_BUFFER_TYPE_DRM | MPP_BUFFER_FLAGS_CACHABLE), "RGB DMA group");
      rgb_->slots.resize(o.pool_size);
      for (auto & slot : rgb_->slots) {
        check(mpp_buffer_get(rgb_->group, &slot.buffer, rgb_bytes), "RGB allocation");
        if (mpp_buffer_get_size(slot.buffer) > INT_MAX) throw std::runtime_error("RGB allocation exceeds RGA import limit");
        slot.handle = importbuffer_fd(mpp_buffer_get_fd(slot.buffer), static_cast<int>(mpp_buffer_get_size(slot.buffer)));
        if (!slot.handle || !mpp_buffer_get_ptr(slot.buffer)) throw std::runtime_error("RGA RGB import/map failed");
      }
    } catch (...) { cleanup(); throw; }
  }
  ~MppDecoder() override { cleanup(); }
  void set_green_gain(double gain) override {
    green_gain_q7_.store(green_gain_to_q7(gain), std::memory_order_relaxed);
  }
  std::shared_ptr<const Buffer> decode(const std::vector<uint8_t> & jpeg,
      uint32_t width, uint32_t height, uint32_t & stride) override {
    if (poisoned_) throw std::runtime_error("MPP context is isolated after an error");
    if (width != options_.width || height != options_.height) throw std::runtime_error("geometry changed");
    uint32_t jw=0, jh=0;
    const bool valid_jpeg = !jpeg.empty() && jpeg.size() <= options_.input_capacity &&
      baseline_jpeg_dimensions(jpeg, jw, jh) && jw == width && jh == height;
    std::shared_ptr<Lease> lease;
    {
      std::lock_guard<std::mutex> lock(rgb_->mutex);
      if (rgb_->sync_end_error != MPP_OK) {
        throw std::runtime_error("MPP RGB CPU sync end failed (status " + std::to_string(rgb_->sync_end_error) +
          "); RGB pool isolated");
      }
      if (!valid_jpeg) return {};
      for (size_t i=0; i<rgb_->slots.size(); ++i) if (!rgb_->slots[i].busy) {
        rgb_->slots[i].busy=true;
        try { lease=std::make_shared<Lease>(rgb_, i); } catch (...) { rgb_->slots[i].busy=false; throw; }
        break;
      }
    }
    if (!lease) return {};
    if (!mpp_buffer_get_ptr(input_)) fail("MPP input map failed");
    if (mpp_buffer_sync_begin(input_) != MPP_OK) fail("MPP input CPU sync begin failed");
    std::memcpy(mpp_buffer_get_ptr(input_), jpeg.data(), jpeg.size());
    if (mpp_buffer_sync_end(input_) != MPP_OK) fail("MPP input CPU sync end failed");
    if (mpp_packet_init_with_buffer(&packet_, input_) != MPP_OK) fail("MPP packet init failed");
    mpp_packet_set_length(packet_, jpeg.size());
    if (mpp_frame_init(&frame_) != MPP_OK) fail("MPP frame init failed");
    mpp_frame_set_buffer(frame_, yuv_);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(options_.timeout_ms);
    MppTask task = take(MPP_PORT_INPUT, deadline);
    if (!task) fail("MPP input wait timeout; context isolated");
    if (mpp_task_meta_set_packet(task, KEY_INPUT_PACKET, packet_) != MPP_OK ||
        mpp_task_meta_set_frame(task, KEY_OUTPUT_FRAME, frame_) != MPP_OK) {
      MppPacket p=nullptr; MppFrame f=nullptr;
      mpp_task_meta_get_packet(task, KEY_INPUT_PACKET, &p);
      mpp_task_meta_get_frame(task, KEY_OUTPUT_FRAME, &f);
      fail("MPP task metadata failed; context isolated");
    }
    if (api_->enqueue(ctx_, MPP_PORT_INPUT, task) != MPP_OK) {
      MppPacket p=nullptr; MppFrame f=nullptr;
      mpp_task_meta_get_packet(task, KEY_INPUT_PACKET, &p);
      mpp_task_meta_get_frame(task, KEY_OUTPUT_FRAME, &f);
      fail("MPP task enqueue failed; context isolated");
    }
    ownership_.submitted();
    task = take(MPP_PORT_OUTPUT, deadline);
    if (!task) fail("MPP output wait timeout; context isolated");
    // The only submitted frame is now in this client-held output task. Worker
    // shutdown does not clean held tasks, even if metadata extraction fails.
    ownership_.output_taken();
    const bool sync_ok = mpp_buffer_sync_ro_end(yuv_) == MPP_OK;
    MppFrame out=nullptr;
    if (mpp_task_meta_get_frame(task, KEY_OUTPUT_FRAME, &out) != MPP_OK || out != frame_)
      fail("MPP unexpected output frame; context isolated");
    if (api_->enqueue(ctx_, MPP_PORT_OUTPUT, task) != MPP_OK) fail("MPP output task return failed");
    task = take(MPP_PORT_INPUT, deadline);
    if (!task) fail("MPP input completion timeout; context isolated");
    MppPacket done=nullptr;
    if (mpp_task_meta_get_packet(task, KEY_INPUT_PACKET, &done) != MPP_OK || done != packet_)
      fail("MPP unexpected input packet; context isolated");
    if (api_->enqueue(ctx_, MPP_PORT_INPUT, task) != MPP_OK) fail("MPP input task return failed");
    mpp_packet_deinit(&packet_);
    if (!sync_ok) fail("MPP YUV CPU sync end failed");
    const auto format=mpp_frame_get_fmt(frame_);
    const auto hs=mpp_frame_get_hor_stride(frame_), vs=mpp_frame_get_ver_stride(frame_);
    const bool valid = !mpp_frame_get_errinfo(frame_) && !mpp_frame_get_discard(frame_) && !mpp_frame_get_info_change(frame_) &&
      mpp_frame_get_width(frame_) == width && mpp_frame_get_height(frame_) == height &&
      mpp_frame_get_buffer(frame_) == yuv_ && hs >= width && vs >= height && !(hs % 16) && !(vs % 2) &&
      !mpp_frame_get_offset_x(frame_) && !mpp_frame_get_offset_y(frame_) &&
      size_t(hs) * vs <= yuv_bytes_ / 2 && (format == MPP_FMT_YUV420SP || format == MPP_FMT_YUV422SP);
    mpp_frame_deinit(&frame_);
    if (!valid) return {};
    const int src_format = format == MPP_FMT_YUV420SP ? RK_FORMAT_YCbCr_420_SP : RK_FORMAT_YCbCr_422_SP;
    auto src = wrapbuffer_handle(yuv_handle_, width, height, src_format, hs, vs);
    auto dst = wrapbuffer_handle(rgb_->slots[lease->index].handle, width, height, RK_FORMAT_BGR_888,
                                 static_cast<int>(rgb_stride_/3), static_cast<int>(rgb_height_));
    im_rect rect{};
    if (imcheck(src, dst, rect, rect) != IM_STATUS_NOERROR) fail("RGA rejected frame layout");
    if (imcvtcolor(src, dst, src_format, RK_FORMAT_BGR_888, IM_YUV_TO_RGB_BT601_FULL, 1) != IM_STATUS_SUCCESS)
      fail("RGA color conversion failed");
    const uint16_t g_q7 = green_gain_q7_.load(std::memory_order_relaxed);
    if (g_q7 != kNeutralGreenGainQ7) {
      if (mpp_buffer_sync_begin(rgb_->slots[lease->index].buffer) != MPP_OK)
        fail("RGB CPU RW sync begin failed");
      apply_bgr_green_gain_inplace(
        static_cast<uint8_t *>(mpp_buffer_get_ptr(rgb_->slots[lease->index].buffer)),
        width, height, static_cast<uint32_t>(rgb_stride_), g_q7);
      lease->writable = true;
    } else {
      if (mpp_buffer_sync_ro_begin(rgb_->slots[lease->index].buffer) != MPP_OK)
        fail("RGB CPU sync begin failed");
      lease->writable = false;
    }
    lease->synced = true;
    stride = static_cast<uint32_t>(rgb_stride_);
    return lease;
  }
};
}
std::unique_ptr<Decoder> make_mpp_decoder(const DecoderOptions & options) { return std::make_unique<MppDecoder>(options); }
}
