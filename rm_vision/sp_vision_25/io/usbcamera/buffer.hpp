#pragma once
#include <cstddef>
#include <cstdint>
namespace sp_camera {
struct Buffer {
  virtual ~Buffer() = default;
  virtual const uint8_t * data() const = 0;
  virtual size_t size() const = 0;
};
}
