#include <cassert>
#include <cmath>
#include <limits>
#include <vector>
#include "usb_cam/raw_frame.hpp"
#include "usb_cam/capture_clock.hpp"
#include "rm_search/latest_frame.hpp"
#include "rm_search/frame_gate.hpp"
#include "rm_vision_interfaces/handoff_policy.hpp"
int main() {
  // A 20 ms old hardware frame keeps its age across forward/backward wall-clock steps.
  for (const int64_t epoch_now : {1000000000LL, 1001000000LL, 999000000LL}) {
    const auto epoch_stamp = usb_cam::capture_epoch_us(9980000LL, 10000000LL, epoch_now);
    assert(epoch_now - epoch_stamp == 20000LL);
  }
  usb_cam::RawFrame raw;
  const unsigned char jpeg[] = {0xff, 0xd8, 0x12, 0x34, 0xff, 0xd9};
  raw.assign(jpeg, sizeof(jpeg));
  assert(raw.data().size() == sizeof(jpeg));
  assert(raw.data().front() == 0xff && raw.data().back() == 0xd9);
  raw.assign(jpeg, 2);
  assert(raw.data().size() == 2);
  assert(raw.data()[1] == 0xd8);
  rm_search::LatestFrame<std::vector<unsigned char>> latest;
  latest.put(std::make_shared<std::vector<unsigned char>>(1, 1));
  latest.put(std::make_shared<std::vector<unsigned char>>(1, 2));
  auto newest = latest.take(std::chrono::milliseconds(0));
  assert(newest && newest->at(0) == 2);
  assert(!latest.take(std::chrono::milliseconds(0)));
  latest.put(newest);
  latest.clear();
  assert(!latest.take(std::chrono::milliseconds(0)));

  rm_search::FrameGate gate(10.0);
  auto generation = gate.generation();
  assert(!gate.accept(10.1, 10.2, generation));
  gate.set_enabled(true, 11.0);
  generation = gate.generation();
  assert(!gate.accept(10.9, 11.1, generation));
  assert(gate.accept(11.01, 11.1, generation));
  assert(!gate.accept(11.01, 12.0, generation));
  assert(!gate.accept(12., 11.1, generation));
  gate.set_enabled(false, 11.2);
  assert(!gate.accept(11.1, 11.2, generation));
  gate.set_enabled(true, 11.3);
  assert(!gate.accept(11.4, 11.4, generation));
  assert(!gate.accept(11.2, 11.4, gate.generation()));
  assert(gate.accept(11.31, 11.4, gate.generation()));
  rm_vision::StampOrder order;
  assert(order.accept(100., 100.));
  assert(!order.accept(100., 100.01));
  assert(order.accept(1., 1.));
  assert(!order.accept(100., 1.01));
  using rm_vision::handoff_matches;
  assert(handoff_matches("1", "1", -3.1, 3.1, .2, false));
  assert(!handoff_matches("2", "1", 0., 0., .2, false));
  assert(!handoff_matches("1", "1", 1., 0., .2, false));
  assert(handoff_matches("1", "1", 1., 0., .2, true));
  assert(!handoff_matches("1", "1", std::numeric_limits<double>::quiet_NaN(), 0., .2, true));
}
