#pragma once
// What to do when the solved pose jumps between two camera frames.
//
// Before: one jumped frame reset the estimator at once. Logs of 6 Dec 2026 (drone carried by
// hand, 12,600 smooth frames) show a burst of three jumped frames within 0.35 s, each returning
// to the old track on the next frame; the reset then cost 12 s of position on the ground and
// would have cost the rest of the flight in the air.
//
// Now, with tolerance_s > 0: a jumped frame is still reported as a fault and is not published
// (the health machine goes to Degraded and needs recovery_s of good frames to come back), but
// the estimator keeps running. It resets only when jumps keep coming: an "episode" starts at the
// first jump, ends after quiet_s without a jump, and forces a reset once it has lasted
// tolerance_s. tolerance_s = 0 keeps the previous behaviour exactly.
#include <cstdint>

namespace navbridge {
struct JumpTolerance {
    double tolerance_s = 0; // 0 = reset on the first jump (previous behaviour)
    double quiet_s = 2;     // an episode ends after this long without a jump
    double first = -1, last = -1; // start of the current episode and its latest jump; -1 = none
    uint32_t in_episode = 0;      // jumps in the current episode
    uint32_t episodes = 0, total = 0; // since the last reset(), for the log

    void reset() {
        first = last = -1;
        in_episode = 0;
        episodes = total = 0;
    }
    bool active() const { return first >= 0; }
    double episode_s() const { return first >= 0 ? last - first : 0; }
    // One call per solved frame. Returns true when the estimator must reset now.
    bool update(double now, bool jump) {
        if (first >= 0 && now - last >= quiet_s) {
            first = last = -1;
            in_episode = 0;
        }
        if (!jump)
            return false;
        ++total;
        if (tolerance_s <= 0)
            return true;
        if (first < 0) {
            first = now;
            ++episodes;
        }
        last = now;
        ++in_episode;
        return now - first >= tolerance_s;
    }
};
inline bool jump_tolerance_valid(double tolerance_s) { return tolerance_s == 0 || (tolerance_s >= 0.2 && tolerance_s <= 10); }
} // namespace navbridge
