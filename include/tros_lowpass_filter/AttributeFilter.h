// Copyright (c) 2026，D-Robotics.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef INCLUDE_ATTRIBUTEFILTER_H_
#define INCLUDE_ATTRIBUTEFILTER_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <map>
#include <vector>

namespace tros {

/**
 * @brief Sliding window smoother for numeric target attributes.
 *
 * - kMedian: median of the last N values, used for continuous attributes such as age.
 * - kMajority: majority vote of the last N rounded values, used for discrete
 *   attributes such as gender. On ties the previous output is kept, so an
 *   occasional wrong prediction does not flip the result.
 *
 * The window is forced to an odd size (window <= 1 disables smoothing) so that
 * neither mode has a tie once the window is full.
 */
class AttributeFilter {
 public:
  enum class Mode {
    kMedian,
    kMajority,
  };

  AttributeFilter(Mode mode, size_t window_size)
    : mode_(mode) {
    if (window_size <= 1) {
      window_size_ = 1;
    } else if (window_size % 2 == 0) {
      window_size_ = window_size + 1;
    } else {
      window_size_ = window_size;
    }
  }

  double Filter(double value) {
    if (window_size_ <= 1) {
      return value;
    }

    window_.push_back(value);
    while (window_.size() > window_size_) {
      window_.pop_front();
    }

    double out_value = value;
    if (mode_ == Mode::kMedian) {
      out_value = Median();
    } else {
      out_value = Majority();
    }
    last_output_ = out_value;
    has_output_ = true;
    return out_value;
  }

  size_t WindowSize() const {
    return window_size_;
  }

 private:
  double Median() {
    std::vector<double> sorted(window_.begin(), window_.end());
    std::sort(sorted.begin(), sorted.end());
    return sorted[sorted.size() / 2];
  }

  double Majority() {
    std::map<long long, size_t> votes;
    for (const auto& value : window_) {
      votes[static_cast<long long>(std::llround(value))]++;
    }

    long long best_value = static_cast<long long>(std::llround(window_.back()));
    size_t best_count = 0;
    for (const auto& vote : votes) {
      if (vote.second > best_count) {
        best_count = vote.second;
        best_value = vote.first;
      } else if (vote.second == best_count && has_output_ &&
                 static_cast<long long>(std::llround(last_output_)) == vote.first) {
        best_value = vote.first;
      }
    }
    return static_cast<double>(best_value);
  }

  Mode mode_;
  size_t window_size_ = 1;
  std::deque<double> window_;
  double last_output_ = 0.0;
  bool has_output_ = false;
};

}  // namespace tros

#endif  // INCLUDE_ATTRIBUTEFILTER_H_
