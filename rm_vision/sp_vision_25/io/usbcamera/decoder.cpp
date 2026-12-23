// Adapted from gaoyuheng123/rm_vision rm_camera; see THIRD_PARTY.md.
#include "decoder.hpp"
#include "detail/green_gain.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <atomic>
#include <mutex>
#include <stdexcept>
namespace sp_camera {
namespace {
class Software final : public Decoder {
  struct Memory final : Buffer {
    std::vector<uint8_t> bytes;
    const uint8_t * data() const override { return bytes.data(); }
    size_t size() const override { return bytes.size(); }
  };
  struct Pool { std::mutex mutex; std::vector<std::shared_ptr<Memory>> slots; };
  std::shared_ptr<Pool> pool_ = std::make_shared<Pool>();
  std::atomic<uint16_t> green_gain_q7_{kNeutralGreenGainQ7};
 public:
  explicit Software(const DecoderOptions & options) {
    if (!options.pool_size) throw std::invalid_argument("RGB pool must not be empty");
    green_gain_q7_.store(green_gain_to_q7(options.green_gain), std::memory_order_relaxed);
    for (size_t i = 0; i < options.pool_size; ++i) pool_->slots.push_back(std::make_shared<Memory>());
  }
  void set_green_gain(double gain) override {
    green_gain_q7_.store(green_gain_to_q7(gain), std::memory_order_relaxed);
  }
  std::shared_ptr<const Buffer> decode(const std::vector<uint8_t> & jpeg,
      uint32_t width, uint32_t height, uint32_t & stride) override {
    std::shared_ptr<Memory> slot;
    { std::lock_guard<std::mutex> lock(pool_->mutex);
      for (auto & candidate : pool_->slots) if (candidate.use_count() == 1) { slot = candidate; break; }
    }
    if (!slot) return {};
    cv::Mat image;
    try { image = cv::imdecode(jpeg, cv::IMREAD_COLOR); }
    catch (const cv::Exception &) { return {}; }
    if (image.empty()) return {};
    if (image.cols != static_cast<int>(width) || image.rows != static_cast<int>(height))
      throw std::runtime_error("JPEG dimensions differ from negotiated geometry");
    stride = static_cast<uint32_t>(image.step);
    slot->bytes.assign(image.data, image.data + size_t(stride)*height);
    apply_bgr_green_gain_inplace(
      slot->bytes.data(), width, height, stride, green_gain_q7_.load(std::memory_order_relaxed));
    return slot;
  }
};
}
#ifdef SP_CAMERA_HAS_MPP
std::unique_ptr<Decoder> make_mpp_decoder(const DecoderOptions & options);
#endif
std::unique_ptr<Decoder> make_decoder(const std::string & backend, const DecoderOptions & options) {
  if (backend == "software") return std::make_unique<Software>(options);
  if (backend == "mpp") {
#ifdef SP_CAMERA_HAS_MPP
    return make_mpp_decoder(options);
#else
    throw std::runtime_error("MPP decoder is not available in this build");
#endif
  }
  throw std::invalid_argument("unknown decoder backend: " + backend);
}
}
