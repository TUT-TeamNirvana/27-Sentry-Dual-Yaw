# Source attribution

`decoder.cpp`, `mpp_decoder.cpp`, `decoder.hpp` and `detail/` were adapted from
`gaoyuheng123/rm_vision`, branch `feat/multicamera-search`, baseline `cf3c720`,
`rm_camera` sources. The adapted module emits BGR and has no ROS dependency.
Upstream: https://github.com/gaoyuheng123/rm_vision

The source repository is distributed under this license:

MIT License

Copyright (c) 2022 ChenJun

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.


## libuvc adapter

`uvc_capture.cpp` promotes the repository's small-endpoint experiment into the
camera interface. libuvc itself is fetched separately at commit
`f1434af4b7040988de716b8b95f85d4d58c0219f` from https://github.com/libuvc/libuvc
and retains its upstream licenses. libusb is linked as a system dependency.
The production module has no dependency on the experiment result directories.
