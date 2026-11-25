#pragma once
#include <cmath>
#include <stdexcept>
#include <vector>

namespace arm_native {

class NearestIndex {
 public:
  explicit NearestIndex(int dof) : dof_(dof) {}

  int add(const std::vector<double>& q) {
    if (static_cast<int>(q.size()) != dof_) throw std::runtime_error("dof mismatch");
    const int idx = size_;
    data_.insert(data_.end(), q.begin(), q.end());
    ++size_;
    return idx;
  }

  int nearest(const std::vector<double>& q) const {
    if (size_ <= 0) throw std::runtime_error("empty NearestIndex");
    int best = 0;
    double best_d = 1e300;
    for (int i = 0; i < size_; ++i) {
      double d = 0.0;
      for (int k = 0; k < dof_; ++k) {
        const double diff = data_[static_cast<size_t>(i * dof_ + k)] - q[static_cast<size_t>(k)];
        d += diff * diff;
      }
      if (d < best_d) {
        best_d = d;
        best = i;
      }
    }
    return best;
  }

  std::vector<double> get(int i) const {
    std::vector<double> q(static_cast<size_t>(dof_));
    for (int k = 0; k < dof_; ++k) q[static_cast<size_t>(k)] = data_[static_cast<size_t>(i * dof_ + k)];
    return q;
  }

  int size() const { return size_; }

 private:
  int dof_{0};
  int size_{0};
  std::vector<double> data_;
};

}  // namespace arm_native
