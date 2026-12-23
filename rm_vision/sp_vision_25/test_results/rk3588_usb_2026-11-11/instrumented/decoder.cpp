#include "bench_metrics.hpp"
// Adapted from gaoyuheng123/rm_vision rm_camera; see THIRD_PARTY.md.
#include "decoder.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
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
 public:
  explicit Software(size_t count) {
    if (!count) throw std::invalid_argument("RGB pool must not be empty");
    for (size_t i = 0; i < count; ++i) pool_->slots.push_back(std::make_shared<Memory>());
  }
  std::shared_ptr<const Buffer> decode(const std::vector<uint8_t> & jpeg,
      uint32_t width, uint32_t height, uint32_t & stride) override {
    std::shared_ptr<Memory> slot;
    { std::lock_guard<std::mutex> lock(pool_->mutex);
      for (auto & candidate : pool_->slots) if (candidate.use_count() == 1) { slot = candidate; break; }
    }
    if (!slot) { bench::decode.pool_empty=true; return {}; }
    cv::Mat image;
    try { image = cv::imdecode(jpeg, cv::IMREAD_COLOR); }
    catch (const cv::Exception &) { bench::decode.invalid=true; return {}; }
    if (image.empty()) { bench::decode.invalid=true; return {}; }
    if (image.cols != static_cast<int>(width) || image.rows != static_cast<int>(height))
      throw std::runtime_error("JPEG dimensions differ from negotiated geometry");
    stride = static_cast<uint32_t>(image.step);
    slot->bytes.assign(image.data, image.data + size_t(stride)*height);
    return slot;
  }
};
}
#ifdef SP_CAMERA_HAS_MPP
std::unique_ptr<Decoder> make_mpp_decoder(const DecoderOptions & options);
#endif
std::unique_ptr<Decoder> make_decoder(const std::string & backend, const DecoderOptions & options) {
  if (backend == "software") return std::make_unique<Software>(options.pool_size);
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
