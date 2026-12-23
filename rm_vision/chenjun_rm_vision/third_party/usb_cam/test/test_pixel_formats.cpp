// Copyright 2023 Evan Flynn
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Evan Flynn nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


#include <gtest/gtest.h>

#include <linux/videodev2.h>

#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "usb_cam/formats/pixel_format_base.hpp"
#include "usb_cam/formats/mjpeg.hpp"
#include "usb_cam/usb_cam.hpp"

namespace
{
struct TestStamp
{
  std::int32_t sec = 0;
  std::uint32_t nanosec = 0;
};

struct TestHeader
{
  TestStamp stamp;
};

struct TestImageMetadata
{
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  TestHeader header;
};
}  // namespace

TEST(test_pixel_formats, pixel_format_base_class) {
  auto test_pix_fmt = usb_cam::formats::default_pixel_format();

  EXPECT_EQ(test_pix_fmt.name(), "yuyv");
  EXPECT_EQ(test_pix_fmt.v4l2(), V4L2_PIX_FMT_YUYV);
  EXPECT_EQ(test_pix_fmt.channels(), 2);
  EXPECT_EQ(test_pix_fmt.bit_depth(), 8);
  EXPECT_EQ(test_pix_fmt.requires_conversion(), false);

  EXPECT_EQ(test_pix_fmt.is_bayer(), false);
  // TOOD(flynneva): should this be true for `yuyv`?
  EXPECT_EQ(test_pix_fmt.is_color(), false);
  EXPECT_EQ(test_pix_fmt.is_mono(), false);
}

TEST(test_pixel_formats, capture_dimensions_are_not_resized)
{
  usb_cam::parameters_t parameters;
  parameters.image_width = 640;
  parameters.image_height = 480;
  const auto dimensions = usb_cam::resolve_image_dimensions(parameters, usb_cam::utils::IO_METHOD_MMAP);
  EXPECT_EQ(dimensions.capture_width, 640);
  EXPECT_EQ(dimensions.capture_height, 480);
}

TEST(test_pixel_formats, validates_image_and_camera_info_contract)
{
  TestImageMetadata image;
  image.width = 800;
  image.height = 650;
  image.header.stamp.sec = 10;
  image.header.stamp.nanosec = 20;
  TestImageMetadata camera_info;
  camera_info.width = 800;
  camera_info.height = 650;
  camera_info.header = image.header;

  EXPECT_NO_THROW(usb_cam::validate_image_camera_info_pair(image, camera_info));

  camera_info.height = 640;
  EXPECT_THROW(
    usb_cam::validate_image_camera_info_pair(image, camera_info),
    std::invalid_argument);
  camera_info.height = 650;
  ++camera_info.header.stamp.nanosec;
  EXPECT_THROW(
    usb_cam::validate_image_camera_info_pair(image, camera_info),
    std::invalid_argument);
}
