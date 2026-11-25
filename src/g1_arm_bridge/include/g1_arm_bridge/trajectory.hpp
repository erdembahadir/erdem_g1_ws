// Time-based cubic-Hermite interpolation of a joint trajectory (positions + optional velocities).
#pragma once
#include <algorithm>
#include <cstddef>
#include <vector>

namespace g1_arm_bridge {

struct TrajPoint {
  double t{0.0};
  std::vector<double> q;
  std::vector<double> v;  // may be empty
};

class JointTrajectory {
 public:
  void clear() { pts_.clear(); seg_ = 0; }
  bool empty() const { return pts_.empty(); }
  void add(TrajPoint p) { pts_.push_back(std::move(p)); }
  double duration() const { return pts_.empty() ? 0.0 : pts_.back().t; }
  const std::vector<double> &finalPosition() const { return pts_.back().q; }
  const std::vector<double> &firstPosition() const { return pts_.front().q; }

  // q, dq resized to the number of joints. Before the first point: hold it; after the last: hold it with dq = 0.
  void sample(double t, std::vector<double> &q, std::vector<double> &dq) {
    const std::size_t n = pts_.front().q.size();
    q.assign(n, 0.0); dq.assign(n, 0.0);
    if (t <= pts_.front().t || pts_.size() == 1) { q = pts_.front().q; return; }
    if (t >= pts_.back().t) { q = pts_.back().q; return; }
    if (seg_ >= pts_.size() - 1 || t < pts_[seg_].t) seg_ = 0;
    while (seg_ + 1 < pts_.size() - 1 && t >= pts_[seg_ + 1].t) ++seg_;
    const TrajPoint &a = pts_[seg_], &b = pts_[seg_ + 1];
    const double h = b.t - a.t;
    if (h <= 1e-9) { q = b.q; return; }
    const double s = (t - a.t) / h, s2 = s * s, s3 = s2 * s;
    for (std::size_t j = 0; j < n; ++j) {
      const double fd = (b.q[j] - a.q[j]) / h;
      const double v0 = a.v.size() == n ? a.v[j] : fd, v1 = b.v.size() == n ? b.v[j] : fd;
      q[j] = (2 * s3 - 3 * s2 + 1) * a.q[j] + (s3 - 2 * s2 + s) * h * v0 + (-2 * s3 + 3 * s2) * b.q[j] + (s3 - s2) * h * v1;
      dq[j] = ((6 * s2 - 6 * s) * a.q[j] + (-6 * s2 + 6 * s) * b.q[j]) / h + (3 * s2 - 4 * s + 1) * v0 + (3 * s2 - 2 * s) * v1;
    }
  }

 private:
  std::vector<TrajPoint> pts_;
  std::size_t seg_{0};
};

}  // namespace g1_arm_bridge
