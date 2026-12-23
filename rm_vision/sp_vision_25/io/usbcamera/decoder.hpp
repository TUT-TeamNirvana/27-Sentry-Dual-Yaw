#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "buffer.hpp"
namespace sp_camera {
class Decoder {
 public:
  virtual ~Decoder() = default;
  // Output owner remains valid until the final consumer releases it. Empty means pool exhausted.
  virtual std::shared_ptr<const Buffer> decode(
    const std::vector<uint8_t> & jpeg, uint32_t width, uint32_t height, uint32_t & stride) = 0;
  virtual void set_green_gain(double gain) = 0;
};
struct DecoderOptions {
  size_t pool_size = 3;
  uint32_t width = 0, height = 0;
  size_t input_capacity = 8 * 1024 * 1024;
  int timeout_ms = 100;
  double green_gain = 1.0;
};
std::unique_ptr<Decoder> make_decoder(const std::string & backend, const DecoderOptions & options);
inline std::unique_ptr<Decoder> make_decoder(const std::string & backend, size_t pool_size = 3) {
  DecoderOptions options; options.pool_size = pool_size; return make_decoder(backend, options);
}
}
