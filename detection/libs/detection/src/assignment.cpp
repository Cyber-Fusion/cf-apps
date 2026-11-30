#include "detection/assignment.hpp"

#include <algorithm>
#include <limits>

namespace detection {

std::vector<double> &Assignment::costs(std::size_t rows, std::size_t cols) {
  rows_ = rows;
  cols_ = cols;
  cost_.assign(rows * cols, kNoMatch);
  return cost_;
}

const std::vector<int> &Assignment::solve() {
  match_.assign(rows_, -1);
  const std::size_t n = std::max(rows_, cols_);
  if (rows_ == 0 || cols_ == 0)
    return match_;
  // Padding rows and columns cost less than a forbidden pair, so a forbidden
  // pair is never taken over leaving a row unmatched.
  const auto c = [&](std::size_t i, std::size_t j) {
    return i < rows_ && j < cols_ ? cost_[i * cols_ + j] : kNoMatch / 10.0;
  };
  u_.assign(n + 1, 0.0);
  v_.assign(n + 1, 0.0);
  p_.assign(n + 1, 0);
  way_.assign(n + 1, 0);
  for (std::size_t i = 1; i <= n; ++i) {
    p_[0] = i;
    std::size_t j0 = 0;
    minv_.assign(n + 1, std::numeric_limits<double>::infinity());
    used_.assign(n + 1, 0);
    do {
      used_[j0] = 1;
      const std::size_t i0 = p_[j0];
      double delta = std::numeric_limits<double>::infinity();
      std::size_t j1 = 0;
      for (std::size_t j = 1; j <= n; ++j) {
        if (used_[j])
          continue;
        const double cur = c(i0 - 1, j - 1) - u_[i0] - v_[j];
        if (cur < minv_[j]) {
          minv_[j] = cur;
          way_[j] = j0;
        }
        if (minv_[j] < delta) {
          delta = minv_[j];
          j1 = j;
        }
      }
      for (std::size_t j = 0; j <= n; ++j) {
        if (used_[j]) {
          u_[p_[j]] += delta;
          v_[j] -= delta;
        } else {
          minv_[j] -= delta;
        }
      }
      j0 = j1;
    } while (p_[j0] != 0);
    do {
      const std::size_t j1 = way_[j0];
      p_[j0] = p_[j1];
      j0 = j1;
    } while (j0 != 0);
  }
  for (std::size_t j = 1; j <= n; ++j) {
    const std::size_t i = p_[j];
    if (i >= 1 && i - 1 < rows_ && j - 1 < cols_ &&
        cost_[(i - 1) * cols_ + (j - 1)] < kNoMatch)
      match_[i - 1] = static_cast<int>(j - 1);
  }
  return match_;
}

} // namespace detection
