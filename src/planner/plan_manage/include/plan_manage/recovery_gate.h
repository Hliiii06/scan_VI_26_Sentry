#pragma once
#include <cstdint>

namespace scan_planner
{
// Persists independently of FSM transitions. A path update alone never releases the stop.
class RecoveryGate
{
public:
  void seed(uint64_t serial) { serial_ = serial; }
  bool waiting() const { return waiting_; }
  uint64_t id() const { return id_; }
  bool begin()
  {
    if (waiting_) return false;
    if (++serial_ == 0) ++serial_;
    id_ = serial_;
    waiting_ = true;
    return true;
  }
  bool matches(uint64_t id) const { return waiting_ && id != 0 && id == id_; }
  bool resolve(uint64_t id)
  {
    if (!matches(id)) return false;
    waiting_ = false;
    return true;
  }
  void cancel() { waiting_ = false; }  // Keep the serial so old replies remain invalid.
private:
  uint64_t serial_{0}, id_{0};
  bool waiting_{false};
};
}  // namespace scan_planner
