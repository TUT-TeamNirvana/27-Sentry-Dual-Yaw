# Source Attribution

`armor.hpp`, `detector.hpp`, `detector.cpp`, `number_classifier.hpp`,
`number_classifier.cpp`, and `assets/rm_detector/{mlp.onnx,label.txt}` were
adapted from `chenjunnn/rm_auto_aim`, `armor_detector` package, at commit
`f244d0e296327d73171311ec50bf5f88856077b1` (as vendored in sibling `rm_vision`
at `cf3c720`).

Upstream: https://github.com/chenjunnn/rm_auto_aim

## Local Modifications

1. Removed ROS 2 (`rclcpp`, `auto_aim_interfaces`) dependencies; replaced
   `DebugLights`/`DebugArmors` messages with plain C++ structs.
2. Adapted image channel handling from RGB to BGR (3 locations: grayscale
   conversion in `Detector::preprocessImage`, red/blue channel sum in
   `Detector::findLights`, and ROI grayscale conversion in
   `NumberClassifier::extractNumbers`) to match `sp_vision_25` camera output
   (RK3588 MPP/RGA `RK_FORMAT_BGR_888`, software USB decoder, Hikrobot, and
   MindVision) without full-frame `cvtColor`.
3. Renamed namespace from `rm_auto_aim` to `rm_detector` to avoid symbol
   collision with `sp_vision_25`'s `auto_aim::Detector` and `auto_aim::Armor`.
4. Added YAML configuration loading (`config.hpp`/`config.cpp`) and a
   `sp_vision_25` adapter (`sp_adapter.hpp`/`sp_adapter.cpp`) mapping
   `rm_detector::Armor` to `auto_aim::Armor`.

## Upstream License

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
