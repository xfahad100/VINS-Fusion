#pragma once
#include "wire.hpp"
#include "timing.hpp"

namespace navbridge {
// Selection is independent of feature quality. Bad observations must still
// reach the health machine; scheduling must never select only healthy frames.
inline bool select_recent_feature(const Header &candidate, const Header &previous,
                                  uint64_t now, uint64_t max_age, uint64_t max_gap,
                                  bool imu_endpoint_available) {
    return imu_endpoint_available && candidate.session == previous.session &&
        candidate.generation == previous.generation && candidate.resets == previous.resets &&
        candidate.sensor_ns > previous.sensor_ns &&
        candidate.sensor_ns-previous.sensor_ns <= max_gap &&
        timestamp_recent(now,candidate.capture_ns,max_age);
}
} // namespace navbridge
