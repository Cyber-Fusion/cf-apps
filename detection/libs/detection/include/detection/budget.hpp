// The detector's share of the GPU, enforced before each inference (a GPU is
// shared with whatever else the board runs, and nothing preempts an inference
// once it runs): a replenishing budget of GPU time a second, a minimum interval between
// inferences, and a reservation of the recent cost taken before one is
// admitted, settled with the measured cost after. An overrun delays what
// follows; nothing catches up.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>

namespace detection {

/// Admits inferences inside a share of the GPU's time.
class GpuBudget {
public:
  /// The share and its shape.
  struct Limits {
    /// GPU time a second, ms: 20 % of the GPU.
    double ms_per_second = 200.0;
    /// About ten inferences a second, a 10 Hz timer's jitter allowed, s.
    double min_interval_s = 0.09;
    /// What may be spent at once (one inference and its margin), ms.
    double burst_ms = 30.0;
  };

  explicit GpuBudget(Limits limits)
      : limits_(limits), tokens_(limits.burst_ms) {}
  GpuBudget() : GpuBudget(Limits{}) {}

  /// Whether an inference may start at `now` (s, any monotonic clock); if so,
  /// its expected cost is reserved and `settle` must follow.
  bool admit(double now) {
    refill(now);
    if (now - last_start_ < limits_.min_interval_s)
      return false;
    // Never more than the burst: one slow inference must not lock the detector
    // out for good.
    const double reserve = std::min(expected_ms(), limits_.burst_ms);
    if (tokens_ < reserve)
      return false;
    tokens_ -= reserve;
    reserved_ = reserve;
    last_start_ = now;
    return true;
  }

  /// The measured cost of the admitted inference (CUDA events, contention
  /// included), ms; 0 when nothing reached the GPU.
  void settle(double gpu_ms) {
    tokens_ += reserved_ - gpu_ms;
    reserved_ = 0.0;
    recent_[next_] = gpu_ms;
    next_ = (next_ + 1) % kRecent;
    count_ = std::min(count_ + 1, kRecent);
  }

  /// A conservative cost: the slowest of the recent inferences (10 ms before
  /// any).
  double expected_ms() const {
    return count_ == 0
               ? 10.0
               : *std::max_element(recent_.begin(), recent_.begin() + count_);
  }

  double tokens_ms() const { return tokens_; }

private:
  static constexpr std::size_t kRecent = 20;

  void refill(double now) {
    if (last_refill_ >= 0.0)
      tokens_ = std::min(limits_.burst_ms, tokens_ + (now - last_refill_) *
                                                         limits_.ms_per_second);
    last_refill_ = now;
  }

  Limits limits_;
  double tokens_;
  double reserved_ = 0.0;
  double last_refill_ = -1.0;
  double last_start_ = -1e9;
  std::array<double, kRecent> recent_{};
  std::size_t next_ = 0, count_ = 0;
};

} // namespace detection
