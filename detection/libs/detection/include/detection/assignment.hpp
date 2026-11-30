// The minimum-cost one-to-one assignment of rows to columns (Hungarian, O(n^3)
// with potentials), with scratch kept across calls so a steady state allocates
// nothing.
#pragma once

#include <cstddef>
#include <vector>

namespace detection {

/// Solves rows-to-columns assignments over a cost matrix where `kNoMatch`
/// forbids a pair.
class Assignment {
public:
  /// A cost at or above this is no match.
  static constexpr double kNoMatch = 1e9;

  /// The cost matrix, `rows` by `cols`, row-major; resized and filled with
  /// `kNoMatch`.
  std::vector<double> &costs(std::size_t rows, std::size_t cols);
  /// Solves the matrix last given to `costs`: for each row, its column or -1.
  const std::vector<int> &solve();

private:
  std::size_t rows_ = 0, cols_ = 0;
  std::vector<double> cost_, u_, v_, minv_;
  std::vector<std::size_t> p_, way_;
  std::vector<char> used_;
  std::vector<int> match_;
};

} // namespace detection
