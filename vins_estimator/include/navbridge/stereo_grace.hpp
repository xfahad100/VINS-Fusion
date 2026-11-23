#pragma once
// VINS only (not part of the shared wire/health headers).
//
// The health check wants at least min_stereo corners that carry a stereo depth.
// In a far scene the tracker has none to give: every corner arrives left-only.
// The estimator keeps running on those (left-image tracks plus the IMU), but
// with nothing near the camera its position slowly loses its anchor. So the
// depth-count condition may be unmet for a limited time instead of at once:
//
//   * a frame with enough depth corners, taken while the output is Healthy,
//     starts (or restarts) the allowance;
//   * after that the count may stay low for up to grace_s seconds, provided
//     the estimator really is receiving corners to run on (at least
//     min_features per frame, with or without depth). A tracker that does not
//     send left-only corners therefore gets no allowance;
//   * there is no allowance during start-up, warm-up or recovery: becoming
//     Healthy still takes the full count for the whole dwell time;
//   * grace_s = 0 restores the previous rule (low count = not good, at once).
//
// Every other check (tracked corners, survival, solver residual, speed, jumps,
// input timing) applies unchanged during the allowance.
namespace navbridge {
class StereoGrace {
    double last_enough = -1; // time of the last Healthy frame with enough depth corners

  public:
    double grace_s = 3;
    void reset() { last_enough = -1; }
    // Is the depth-count condition satisfied for this frame?
    // `healthy`: the output state before this frame. `enough_corners`: this
    // frame delivered at least min_features corners to the estimator.
    bool ok(double now, int stereo, int min_stereo, bool healthy, bool enough_corners) {
        if (stereo >= min_stereo) {
            last_enough = healthy ? now : -1;
            return true;
        }
        if (!healthy || !enough_corners)
            last_enough = -1; // the allowance ends here and is not resumed
        return in_grace(now);
    }
    // True while a low count is being tolerated (for logs).
    bool in_grace(double now) const {
        return grace_s > 0 && last_enough >= 0 && now >= last_enough && now - last_enough <= grace_s;
    }
    // Seconds since the last Healthy frame with enough depth corners; -1 if none.
    double low_for(double now) const { return last_enough < 0 ? -1 : now - last_enough; }
};
} // namespace navbridge
