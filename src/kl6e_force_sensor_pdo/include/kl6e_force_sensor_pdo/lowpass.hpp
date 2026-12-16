#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace kl6e_pdo {
// Same time-aware first-order filter as the Python SDO publisher. No ROS or bus calls.
class WrenchLowPass {
public:
  explicit WrenchLowPass(double cutoff_hz=1., double reset_gap_sec=.5)
    : cutoff_hz_(cutoff_hz), reset_gap_sec_(reset_gap_sec) {
    if (!std::isfinite(cutoff_hz_) || cutoff_hz_<=0 ||
        !std::isfinite(reset_gap_sec_) || reset_gap_sec_<=0)
      throw std::invalid_argument("lowpass_cutoff_hz and lowpass_reset_gap_sec must be finite and positive");
  }

  std::array<double,6> update(const std::array<float,6>& input, int64_t stamp_ns) {
    for (const auto value:input)
      if (!std::isfinite(value)) throw std::invalid_argument("six finite force/torque values required");
    if (stamp_ns<0 || (initialized_ && stamp_ns<=stamp_ns_))
      throw std::invalid_argument("filter acquisition monotonic timestamp must strictly increase");
    const double dt=initialized_ ? (stamp_ns-stamp_ns_)/1e9 : 0.;
    if (!initialized_ || dt>reset_gap_sec_) {
      if (initialized_) ++gap_resets_;
      for (std::size_t i=0;i<values_.size();++i) values_[i]=input[i];
      alpha_=1.;
    } else {
      constexpr double tau=6.283185307179586476925286766559;
      alpha_=-std::expm1(-tau*cutoff_hz_*dt);
      for (std::size_t i=0;i<values_.size();++i)
        values_[i]=(1.-alpha_)*values_[i]+alpha_*input[i];
    }
    initialized_=true;
    stamp_ns_=stamp_ns;
    return values_;
  }

  // A new acquisition process must not inherit the previous process's filter history.
  void reset() { initialized_=false; }
  double alpha() const { return alpha_; }
  uint64_t gap_resets() const { return gap_resets_; }
private:
  double cutoff_hz_, reset_gap_sec_, alpha_=1.;
  bool initialized_=false;
  int64_t stamp_ns_=0;
  uint64_t gap_resets_=0;
  std::array<double,6> values_{};
};
}  // namespace kl6e_pdo
