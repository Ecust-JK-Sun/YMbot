#ifndef SUPER_LIO_IMU_INTERVAL_H
#define SUPER_LIO_IMU_INTERVAL_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>

namespace LI2Sup {

struct ImuInterval {
  std::size_t head = 0;
  std::size_t tail = 0;
  double fraction = 0.0;
  double elapsed = 0.0;
};

template <typename States>
bool findImuInterval(const States& states, double query_time,
                     ImuInterval& interval, double max_span = 0.2) {
  if (states.size() < 2 || !std::isfinite(query_time) ||
      !std::isfinite(states.front().time) || !std::isfinite(states.back().time) ||
      query_time < states.front().time || query_time > states.back().time) {
    return false;
  }
  auto upper = std::upper_bound(
      states.begin(), states.end(), query_time,
      [](double time, const auto& state) { return time < state.time; });
  if (upper == states.begin()) {
    return false;
  }
  const auto tail = upper == states.end() ? std::prev(upper) : upper;
  const auto head = std::prev(tail);
  const double span = tail->time - head->time;
  const double elapsed = query_time - head->time;
  if (!std::isfinite(span) || !std::isfinite(elapsed) || span <= 0.0 ||
      span > max_span || elapsed < 0.0 || elapsed > span) {
    return false;
  }
  interval.head = static_cast<std::size_t>(std::distance(states.begin(), head));
  interval.tail = static_cast<std::size_t>(std::distance(states.begin(), tail));
  interval.fraction = elapsed / span;
  interval.elapsed = elapsed;
  return true;
}

}  // namespace LI2Sup

#endif
