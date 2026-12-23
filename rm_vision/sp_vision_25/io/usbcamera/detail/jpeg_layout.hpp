// Adapted from gaoyuheng123/rm_vision rm_camera; see THIRD_PARTY.md.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>
namespace sp_camera {
// Read dimensions before handing untrusted compressed data to the hardware parser.
// Only baseline sequential JPEG is accepted; entropy data is not parsed here.
inline bool baseline_jpeg_dimensions(const std::vector<uint8_t> & bytes, uint32_t & width, uint32_t & height) {
  if (bytes.size() < 4 || bytes[0] != 0xff || bytes[1] != 0xd8) return false;
  size_t pos = 2;
  while (pos < bytes.size()) {
    if (bytes[pos++] != 0xff) return false;
    while (pos < bytes.size() && bytes[pos] == 0xff) ++pos;
    if (pos == bytes.size()) return false;
    const uint8_t marker = bytes[pos++];
    if (marker == 0xda || marker == 0xd9 || marker == 0x00 || marker == 0xd8) return false;
    if (marker == 0x01 || (marker >= 0xd0 && marker <= 0xd7)) continue;
    if (bytes.size() - pos < 2) return false;
    const size_t length = size_t(bytes[pos]) * 256 + bytes[pos + 1];
    if (length < 2 || length > bytes.size() - pos) return false;
    const bool sof = marker >= 0xc0 && marker <= 0xcf && marker != 0xc4 && marker != 0xc8 && marker != 0xcc;
    if (sof) {
      if (marker != 0xc0 || length < 8 || bytes[pos + 2] != 8) return false;
      const size_t components = bytes[pos + 7];
      if (!components || length != 8 + 3 * components) return false;
      const uint32_t h = uint32_t(bytes[pos+3])*256 + bytes[pos+4];
      const uint32_t w = uint32_t(bytes[pos+5])*256 + bytes[pos+6];
      if (!w || !h) return false;
      width=w; height=h; return true;
    }
    pos += length;
  }
  return false;
}
}
