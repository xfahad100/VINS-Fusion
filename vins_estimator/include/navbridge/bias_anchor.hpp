#pragma once
#include <algorithm>
#include <cmath>

namespace navbridge {
// Accelerometer-bias anchor and standstill keyframes. Both are OFF unless set in navigation.conf.
//
// Why: with the camera still (on the ground, tied down, hovering in place) the solver cannot tell a
// horizontal accelerometer bias from a small tilt error, so nothing holds the bias estimate. With the
// motors running it then walks away (0.8 -> 3.8 m/s^2 in 10 s in the 2026-11-24 logs) although a real
// sensor bias cannot change by that much in seconds.
//
// The anchor adds one residual per frame: (accelerometer bias - reference) / frame_sigma.
// `sigma` is the tolerance for the window as a whole: N frames that share one bias are held with
// sigma in total, whatever N is (each frame uses sigma * sqrt(N)).
struct BiasAnchor {
    double sigma = 0;                 // m/s^2; 0 = off
    double reference[3] = {0, 0, 0};  // m/s^2, IMU frame
    bool enabled() const { return sigma > 0; }
    double frame_sigma(int frames) const { return sigma * std::sqrt(double(std::max(1, frames))); }
};
// 0 = off; otherwise a tolerance the solver can use without swamping every other term.
inline bool bias_anchor_sigma_valid(double sigma) {
    return std::isfinite(sigma) && (sigma == 0 || (sigma >= 0.05 && sigma <= 5));
}
// One speed-bias block is [velocity(3) accelerometer bias(3) gyroscope bias(3)].
// residuals: 3 values. jacobian (may be null): row-major 3 x 9.
inline void bias_anchor_evaluate(const double *speed_bias, const double *reference, double frame_sigma,
                                 double *residuals, double *jacobian) {
    const double weight = 1.0 / frame_sigma;
    for (int k = 0; k < 3; ++k)
        residuals[k] = (speed_bias[3 + k] - reference[k]) * weight;
    if (jacobian) {
        for (int i = 0; i < 27; ++i)
            jacobian[i] = 0;
        for (int k = 0; k < 3; ++k)
            jacobian[k * 9 + 3 + k] = weight;
    }
}

// Standstill keyframes. Without parallax VINS keeps replacing the newest frame and merges its IMU
// samples into one link (second-newest pair). After 10 s that link is left out of the solve and the
// newest two frames are tied to the rest of the window by vision only. With a limit set, a frame
// becomes a keyframe as soon as the merged link would be longer than the limit, so every link stays
// short and none is dropped. link_s: length of the link the newest frame would be merged into;
// newest_s: IMU time of the newest frame.
inline bool keyframe_interval_valid(double limit_s) {
    return std::isfinite(limit_s) && (limit_s == 0 || (limit_s >= 0.2 && limit_s <= 9));
}
inline bool keyframe_due(double link_s, double newest_s, double limit_s) {
    return limit_s > 0 && std::isfinite(link_s) && std::isfinite(newest_s) && link_s + newest_s > limit_s;
}
} // namespace navbridge
