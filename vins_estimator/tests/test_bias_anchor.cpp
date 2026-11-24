// Accelerometer-bias anchor and standstill-keyframe rule (navbridge/bias_anchor.hpp).
// Pure arithmetic: no Ceres or Eigen needed, so this runs in tests/run.sh on any machine.
#include "navbridge/bias_anchor.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

using namespace navbridge;

static bool near(double a, double b, double tol = 1e-9) { return std::abs(a - b) <= tol; }

// Cost (0.5 * sum r^2) of `frames` frames that all carry the same bias offset.
static double window_cost(const BiasAnchor &anchor, int frames, const double offset[3]) {
    double sb[9] = {0.3, -0.2, 0.1, anchor.reference[0] + offset[0], anchor.reference[1] + offset[1],
                    anchor.reference[2] + offset[2], 0.01, 0.02, -0.03};
    double cost = 0, r[3];
    for (int i = 0; i < frames; ++i) {
        bias_anchor_evaluate(sb, anchor.reference, anchor.frame_sigma(frames), r, nullptr);
        cost += 0.5 * (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    }
    return cost;
}

int main() {
    // Off by default; on only with a positive sigma.
    BiasAnchor off;
    assert(!off.enabled() && off.sigma == 0);
    BiasAnchor a;
    a.sigma = 0.5;
    assert(a.enabled());

    // Accepted settings: 0 (off) or 0.05 .. 5; never negative, tiny, huge or non-finite.
    assert(bias_anchor_sigma_valid(0) && bias_anchor_sigma_valid(0.05) && bias_anchor_sigma_valid(0.5) &&
           bias_anchor_sigma_valid(5));
    assert(!bias_anchor_sigma_valid(-0.1) && !bias_anchor_sigma_valid(0.01) && !bias_anchor_sigma_valid(5.01));
    assert(!bias_anchor_sigma_valid(std::numeric_limits<double>::quiet_NaN()) &&
           !bias_anchor_sigma_valid(std::numeric_limits<double>::infinity()));

    // Residual: only the accelerometer-bias entries (3..5) count; velocity and gyro bias are ignored.
    {
        const double ref[3] = {0.1, -0.2, 0.05};
        double sb[9] = {5, -6, 7, 0.6, 0.3, -0.45, 9, 9, 9}, r[3], j[27];
        bias_anchor_evaluate(sb, ref, 0.5, r, j);
        assert(near(r[0], (0.6 - 0.1) / 0.5) && near(r[1], (0.3 + 0.2) / 0.5) && near(r[2], (-0.45 - 0.05) / 0.5));
        // Jacobian against finite differences, every one of the 9 inputs.
        for (int c = 0; c < 9; ++c) {
            double plus[9], minus[9], rp[3], rm[3];
            for (int k = 0; k < 9; ++k) plus[k] = minus[k] = sb[k];
            const double h = 1e-6;
            plus[c] += h; minus[c] -= h;
            bias_anchor_evaluate(plus, ref, 0.5, rp, nullptr);
            bias_anchor_evaluate(minus, ref, 0.5, rm, nullptr);
            for (int row = 0; row < 3; ++row)
                assert(near(j[row * 9 + c], (rp[row] - rm[row]) / (2 * h), 1e-6));
        }
        // Exactly three non-zero entries, on the bias columns.
        int nonzero = 0;
        for (int i = 0; i < 27; ++i) nonzero += j[i] != 0;
        assert(nonzero == 3 && near(j[0 * 9 + 3], 2) && near(j[1 * 9 + 4], 2) && near(j[2 * 9 + 5], 2));
        // At the reference the residual is zero.
        double at[9] = {1, 2, 3, ref[0], ref[1], ref[2], 4, 5, 6};
        bias_anchor_evaluate(at, ref, 0.5, r, nullptr);
        assert(r[0] == 0 && r[1] == 0 && r[2] == 0);
        // A null Jacobian pointer is allowed (Ceres asks for residuals only).
        bias_anchor_evaluate(sb, ref, 0.5, r, nullptr);
    }

    // sigma is the tolerance for the window as a whole: a bias one sigma off costs 0.5 in total
    // (one standard deviation) whether the window holds 1, 2 or 11 frames.
    {
        const double one_sigma[3] = {a.sigma, 0, 0};
        for (int frames : {1, 2, 11})
            assert(near(window_cost(a, frames, one_sigma), 0.5, 1e-12));
        const double three_sigma[3] = {0, 0, 3 * a.sigma};
        assert(near(window_cost(a, 11, three_sigma), 4.5, 1e-12));
        assert(near(a.frame_sigma(11), 0.5 * std::sqrt(11.0)) && near(a.frame_sigma(0), 0.5) && near(a.frame_sigma(-3), 0.5));
    }

    // Standstill keyframes: off at 0; due only once the merged link would be LONGER than the limit.
    assert(!keyframe_due(100, 0.05, 0));
    assert(!keyframe_due(0.90, 0.05, 1.0));
    assert(!keyframe_due(0.5, 0.5, 1.0)); // exactly at the limit is not yet over it
    assert(!keyframe_due(0.95, 0.05, 1.0 + 1e-9));
    assert(keyframe_due(0.96, 0.05, 1.0));
    assert(keyframe_due(25, 0.05, 1.0));
    assert(!keyframe_due(std::numeric_limits<double>::quiet_NaN(), 0.05, 1.0));
    assert(!keyframe_due(1, std::numeric_limits<double>::infinity(), 1.0));
    // Standing still at 20 frames/s with a 1 s limit: a keyframe every 19th or 20th frame (the link
    // restarts already holding the keyframe's own 0.05 s), the link never passes the limit, and so
    // never reaches the 10 s at which VINS leaves it out.
    {
        double link = 0, longest = 0;
        int keyframes = 0, since = 0, min_gap = 1 << 30, max_gap = 0;
        for (int frame = 0; frame < 20 * 60; ++frame) {
            const double newest = 0.05;
            ++since;
            if (keyframe_due(link, newest, 1.0)) {
                ++keyframes;
                min_gap = since < min_gap ? since : min_gap;
                max_gap = since > max_gap ? since : max_gap;
                since = 0;
                link = newest; // the newest frame's samples become the next link
            } else {
                link += newest; // merged into the link before it
            }
            longest = link > longest ? link : longest;
        }
        assert(keyframes >= 60 && keyframes <= 64 && min_gap >= 19 && max_gap <= 20);
        assert(longest <= 1.0 + 1e-9 && longest < 10);
    }
    // Accepted settings: 0 (off) or 0.2 .. 9, always under the 10 s rule.
    assert(keyframe_interval_valid(0) && keyframe_interval_valid(0.2) && keyframe_interval_valid(1) &&
           keyframe_interval_valid(9));
    assert(!keyframe_interval_valid(0.1) && !keyframe_interval_valid(9.5) && !keyframe_interval_valid(-1) &&
           !keyframe_interval_valid(std::numeric_limits<double>::quiet_NaN()));

    std::puts("PASS bias anchor and standstill keyframes");
    return 0;
}
