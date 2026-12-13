#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include "rtctrl/model/trajectory.hpp"
#include "rtctrl/model/zvs_trajectory.hpp"

namespace rtctrl::model {

// A recorded motion as ONE function of time. Its frames, evenly spaced,
// are smoothed (zero-phase moving averages: a taught motion's frames are
// whole encoder counts), and a cubic spline at rest at both ends passes
// through the smoothed values. Position, rate and acceleration are that
// spline's value and its first and second derivatives, so the three agree
// with each other everywhere: the rate is continuous and so is the
// acceleration (piecewise linear between the frames).
//
// A recording need not begin or end at rest (a taught motion often starts
// while the hand is already moving the arm). Before the smoothing, each
// end is extended by `rest_frames` copies of its own frame: the motion
// then leaves its first posture, and reaches its last, from rest with no
// acceleration to speak of, so a controller that holds the first frame
// can hand over to it without a jump in rate or acceleration. The rests
// are part of the motion: its duration and frames() include them.
//
// Played `speed` times faster, the position is the spline's at speed x t,
// the rate speed times and the acceleration speed^2 times the spline's.
// Sampling before 0 gives the first frame and after the duration the last
// one, both at rest. sample() does not allocate.
class SplineTrajectory : public Trajectory {
 public:
  struct Options {
    int smooth_window = 5;  // [frames] odd, >= 1
    int smooth_passes = 3;  // >= 0; 0 leaves the frames as they are
    int rest_frames = 20;   // >= 0; added at each end before the smoothing
    double speed = 1.0;     // > 0
  };

  // frames[k][j]: joint j at time k x dt. Throws on fewer than two frames,
  // frames of different or zero width, a value that is not finite, a dt or
  // a speed that is not positive and finite, an even or non-positive
  // window, and negative passes or rest frames.
  SplineTrajectory(const std::vector<std::vector<double>>& frames, double dt,
                   const Options& options)
      : dt_(dt), speed_(options.speed), rest_frames_(options.rest_frames) {
    if (frames.size() < 2) {
      throw std::invalid_argument("SplineTrajectory: fewer than two frames");
    }
    if (!(dt > 0.0) || !std::isfinite(dt)) {
      throw std::invalid_argument("SplineTrajectory: invalid frame spacing");
    }
    if (!(options.speed > 0.0) || !std::isfinite(options.speed)) {
      throw std::invalid_argument("SplineTrajectory: invalid speed");
    }
    if (options.smooth_window < 1 || options.smooth_window % 2 == 0 ||
        options.smooth_passes < 0 || options.rest_frames < 0) {
      throw std::invalid_argument("SplineTrajectory: invalid smoothing");
    }
    width_ = frames.front().size();
    if (width_ == 0) {
      throw std::invalid_argument("SplineTrajectory: empty frames");
    }
    const std::size_t rest = static_cast<std::size_t>(options.rest_frames);
    const std::size_t n = frames.size();
    y_.assign(width_, std::vector<double>(n + 2 * rest));
    for (std::size_t k = 0; k < n; ++k) {
      if (frames[k].size() != width_) {
        throw std::invalid_argument("SplineTrajectory: frames differ in width");
      }
      for (std::size_t j = 0; j < width_; ++j) {
        if (!std::isfinite(frames[k][j])) {
          throw std::invalid_argument("SplineTrajectory: a value is not finite");
        }
        y_[j][rest + k] = frames[k][j];
      }
    }
    for (std::vector<double>& column : y_) {
      for (std::size_t k = 0; k < rest; ++k) {
        column[k] = column[rest];
        column[rest + n + k] = column[rest + n - 1];
      }
    }
    for (std::vector<double>& column : y_) {
      for (int pass = 0; pass < options.smooth_passes; ++pass) {
        column = averaged(column, options.smooth_window);
      }
    }
    m_.reserve(width_);
    for (const std::vector<double>& column : y_) {
      m_.push_back(secondDerivatives(column, dt_));
    }
  }

  // The frames of a .zvs motion, which must be evenly spaced (every
  // frame's duration but the last within 1e-9 s of the first's).
  static SplineTrajectory fromZvs(const ZvsTrajectory& zvs,
                                  const Options& options) {
    std::vector<std::vector<double>> frames;
    frames.reserve(zvs.frames());
    for (std::size_t k = 0; k < zvs.frames(); ++k) {
      frames.push_back(zvs.frame(k));
    }
    return SplineTrajectory(frames, evenSpacing(zvs.frameTimes()), options);
  }

  // The common spacing of frame times; throws when there are fewer than
  // two or when a spacing is off the first one by more than 1e-9 s.
  static double evenSpacing(const std::vector<double>& times) {
    if (times.size() < 2) {
      throw std::invalid_argument("SplineTrajectory: fewer than two frames");
    }
    const double dt = times[1] - times[0];
    for (std::size_t k = 1; k < times.size(); ++k) {
      if (!(std::fabs(times[k] - times[k - 1] - dt) <= 1e-9)) {
        throw std::invalid_argument(
            "SplineTrajectory: the frames are not evenly spaced");
      }
    }
    return dt;
  }

  int size() const override { return static_cast<int>(width_); }
  double duration() const override {
    return dt_ * static_cast<double>(y_.front().size() - 1) / speed_;
  }
  // The frames the spline passes through, the rests at both ends included.
  std::size_t frames() const { return y_.front().size(); }
  int restFrames() const { return rest_frames_; }
  // The smoothed value the spline passes through: joint j, frame k.
  double knot(std::size_t j, std::size_t k) const { return y_.at(j).at(k); }

  void sample(double t, zVec q, zVec dq = nullptr,
              zVec ddq = nullptr) const override {
    if (zVecSizeNC(q) != size() ||
        (dq != nullptr && zVecSizeNC(dq) != size()) ||
        (ddq != nullptr && zVecSizeNC(ddq) != size())) {
      throw std::invalid_argument("SplineTrajectory::sample: wrong width");
    }
    const std::size_t last = y_.front().size() - 1;
    const double s = t * speed_;  // time on the recording's own scale
    const bool before = !(s >= 0.0);
    const bool after = s > dt_ * static_cast<double>(last);
    if (before || after) {
      for (std::size_t j = 0; j < width_; ++j) {
        zVecElemNC(q, static_cast<int>(j)) = before ? y_[j].front()
                                                     : y_[j].back();
        if (dq != nullptr) zVecElemNC(dq, static_cast<int>(j)) = 0.0;
        if (ddq != nullptr) zVecElemNC(ddq, static_cast<int>(j)) = 0.0;
      }
      return;
    }
    const std::size_t i =
        std::min(static_cast<std::size_t>(s / dt_), last - 1);
    const double b = s / dt_ - static_cast<double>(i);  // 0..1 in the piece
    const double a = 1.0 - b;
    const double h = dt_;
    for (std::size_t j = 0; j < width_; ++j) {
      const double y0 = y_[j][i], y1 = y_[j][i + 1];
      const double m0 = m_[j][i], m1 = m_[j][i + 1];
      zVecElemNC(q, static_cast<int>(j)) =
          a * y0 + b * y1 +
          ((a * a * a - a) * m0 + (b * b * b - b) * m1) * h * h / 6.0;
      if (dq != nullptr) {
        zVecElemNC(dq, static_cast<int>(j)) =
            speed_ * ((y1 - y0) / h - (3.0 * a * a - 1.0) * h * m0 / 6.0 +
                      (3.0 * b * b - 1.0) * h * m1 / 6.0);
      }
      if (ddq != nullptr) {
        zVecElemNC(ddq, static_cast<int>(j)) =
            speed_ * speed_ * (a * m0 + b * m1);
      }
    }
  }

 private:
  // One centered moving average over `window` frames; past either end the
  // end value stands in, so a motion at rest there stays where it is.
  static std::vector<double> averaged(const std::vector<double>& y,
                                      int window) {
    const long n = static_cast<long>(y.size());
    const long half = window / 2;
    std::vector<double> out(y.size());
    for (long k = 0; k < n; ++k) {
      double sum = 0.0;
      for (long d = -half; d <= half; ++d) {
        sum += y[static_cast<std::size_t>(std::clamp(k + d, 0L, n - 1))];
      }
      out[static_cast<std::size_t>(k)] = sum / static_cast<double>(window);
    }
    return out;
  }

  // The cubic spline's second derivatives at the frames, for zero rate at
  // both ends (a tridiagonal system, solved by elimination).
  static std::vector<double> secondDerivatives(const std::vector<double>& y,
                                               double h) {
    const std::size_t n = y.size();
    std::vector<double> diag(n, 4.0), rhs(n), m(n);
    diag.front() = 2.0;
    diag.back() = 2.0;
    rhs.front() = 6.0 * (y[1] - y[0]) / (h * h);
    rhs.back() = -6.0 * (y[n - 1] - y[n - 2]) / (h * h);
    for (std::size_t k = 1; k + 1 < n; ++k) {
      rhs[k] = 6.0 * (y[k + 1] - 2.0 * y[k] + y[k - 1]) / (h * h);
    }
    // every off-diagonal element is 1
    for (std::size_t k = 1; k < n; ++k) {
      const double w = 1.0 / diag[k - 1];
      diag[k] -= w;
      rhs[k] -= w * rhs[k - 1];
    }
    m[n - 1] = rhs[n - 1] / diag[n - 1];
    for (std::size_t k = n - 1; k-- > 0;) {
      m[k] = (rhs[k] - m[k + 1]) / diag[k];
    }
    return m;
  }

  double dt_;
  double speed_;
  int rest_frames_;
  std::size_t width_ = 0;
  std::vector<std::vector<double>> y_;  // [joint][frame] smoothed values
  std::vector<std::vector<double>> m_;  // [joint][frame] second derivatives
};

}  // namespace rtctrl::model
