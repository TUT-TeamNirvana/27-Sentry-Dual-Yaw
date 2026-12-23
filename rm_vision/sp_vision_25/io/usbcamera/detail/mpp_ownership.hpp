// Adapted from gaoyuheng123/rm_vision rm_camera; see THIRD_PARTY.md.
#pragma once
namespace sp_camera {
// A submitted frame belongs to the MPP worker/queue until extracted from output.
// In every state packet and backing buffers stay live until the context has stopped.
class MppOwnership {
 public:
  void submitted() { frame_queued_ = true; }
  void output_taken() { frame_queued_ = false; }
  bool frame_owned_by_caller() const { return !frame_queued_; }
 private:
  bool frame_queued_ = false;
};

// Called under the pool mutex. MPP returns zero on success.
inline void release_mpp_rgb_slot(bool & busy, int & sync_end_error, int result) noexcept {
  // A failed CPU sync end leaves this slot unavailable until pool teardown.
  busy = result != 0;
  if (sync_end_error == 0) sync_end_error = result;
}
}
