// The depth-count allowance together with the real health state machine.
#include "navbridge/health.hpp"
#include "navbridge/stereo_grace.hpp"
#include <cassert>
#include <iostream>
#include <vector>
using namespace navbridge;

struct Run {
    HealthMachine m;
    StereoGrace g;
    double t = 0;
    bool reset = false;
    // One solved frame, as captureNavOutput() evaluates it; everything except the depth count is fine.
    // `received` = corners that reached the estimator; by default the tracker sends the left-only ones too.
    State frame(int stereo, int tracked = 60, int received = -1) {
        t += 0.05;
        if (received < 0)
            received = tracked;
        const bool stereo_ok = g.ok(t, stereo, m.limits.min_stereo, m.state == State::Healthy,
                                    received >= m.limits.min_features);
        const bool good = tracked >= m.limits.min_features && stereo_ok;
        if (m.update(t, true, true, good)) {
            reset = true;
            m.reset();
            g.reset(); // clearState()
        }
        return m.state;
    }
    // Good frames until Healthy; the dwell is 2 s = 40 frames (41 or 42 calls with rounding).
    int until_healthy(int stereo = 20) {
        int n = 0;
        while (frame(stereo) != State::Healthy && n < 1000)
            ++n;
        return n + 1;
    }
    State frames(int n, int stereo, int tracked = 60) {
        State s = m.state;
        for (int i = 0; i < n; ++i)
            s = frame(stereo, tracked);
        return s;
    }
};

int main() {
    // 1. Start-up is unchanged: Healthy needs the full count for the whole warm-up.
    {
        Run far;
        for (int i = 0; i < 200; ++i) { // 10 s of left-only corners: never Healthy, never an allowance
            assert(far.frame(0) != State::Healthy);
            assert(!far.g.in_grace(far.t) && far.g.low_for(far.t) == -1);
        }
        Run r;
        assert(r.frame(20) == State::Warming);
        r.frames(20, 20);
        assert(r.frame(3) == State::Degraded && !r.reset); // one low frame during warm-up: not good
        assert(!r.g.in_grace(r.t));
        const int n = r.until_healthy(); // only after 2 s of uninterrupted good frames
        assert(n >= 40 && n <= 42);
    }
    // 2. Healthy, then the scene goes far for 2.5 s and comes back: stays Healthy throughout.
    {
        Run r;
        assert(r.frames(45, 20) == State::Healthy);
        for (int i = 0; i < 50; ++i) {
            assert(r.frame(0) == State::Healthy);
            assert(r.g.in_grace(r.t));
        }
        assert(r.frames(20, 20) == State::Healthy && !r.reset);
        // the allowance is renewed by the good frames: another 2.5 s is tolerated
        assert(r.frames(50, 2) == State::Healthy && !r.reset);
    }
    // 3. Healthy, then far for good: Healthy for grace_s, Degraded, and reset after failure_s more.
    {
        Run r;
        assert(r.frames(45, 20) == State::Healthy);
        const double start = r.t;
        int healthy = 0, degraded = 0;
        while (!r.reset) {
            const State s = r.frame(0);
            if (s == State::Healthy)
                ++healthy;
            else if (s == State::Degraded)
                ++degraded;
            assert(r.t - start < 6);
        }
        assert(healthy == 60);                         // 3.0 s at 20 Hz
        if (degraded < 38 || degraded > 41) std::cerr << "degraded=" << degraded << " t=" << r.t - start << "\n";
        assert(degraded >= 38 && degraded <= 41);      // then failure_s = 2 s (the failing frame itself is not counted)
        assert(r.t - start > 4.95 && r.t - start < 5.15);
        assert(r.m.state == State::Reinitializing && !r.g.in_grace(r.t));
        // after the reset there is no allowance left over
        assert(r.frame(20) != State::Healthy && r.frame(0) != State::Healthy && !r.g.in_grace(r.t));
    }
    // 4. grace_s = 0 is the previous rule: the first low frame is "not good".
    {
        Run r;
        r.g.grace_s = 0;
        assert(r.frames(45, 20) == State::Healthy);
        assert(r.frame(9) == State::Degraded);
        const int n = r.until_healthy(); // recovery_s
        assert(n >= 40 && n <= 42);
    }
    // 5. No allowance while recovering: a low frame during recovery restarts the recovery dwell.
    {
        Run r;
        assert(r.frames(45, 20) == State::Healthy);
        assert(r.frame(20, 5) == State::Degraded);  // another check fails (too few tracked corners)
        assert(r.frames(20, 20) == State::Degraded); // recovering, 1 s so far
        assert(r.frame(0) == State::Degraded && !r.g.in_grace(r.t)); // low count: not tolerated here
        const int n = r.until_healthy(); // the dwell started again after the low frame
        assert(n >= 40 && n <= 42 && !r.reset);
    }
    // 6. The allowance covers the depth count only: too few tracked corners still degrades at once.
    {
        Run r;
        assert(r.frames(45, 20) == State::Healthy);
        assert(r.frame(0) == State::Healthy);
        assert(r.frame(0, 10) == State::Degraded);
        // ...and it does not come back while Degraded, even though less than grace_s has passed
        assert(r.frame(0) == State::Degraded && !r.g.in_grace(r.t));
    }
    // 7. Longer allowance from the config; time going backwards never extends it.
    {
        Run r;
        r.g.grace_s = 10;
        assert(r.frames(45, 20) == State::Healthy);
        assert(r.frames(199, 0) == State::Healthy);
        assert(r.frames(3, 0) == State::Degraded);
        StereoGrace g;
        assert(g.ok(100, 20, 10, true, true) && g.ok(101, 0, 10, true, true));
        assert(!g.ok(99, 0, 10, true, true));
        assert(g.ok(103, 0, 10, true, true) && !g.ok(103.01, 0, 10, true, true));
        assert(std::abs(g.low_for(103.5) - 3.5) < 1e-9);
    }
    // 8. The exact threshold: min_stereo itself is enough; one less starts the clock.
    {
        StereoGrace g;
        assert(g.ok(1, 10, 10, true, true) && !g.in_grace(5));
        assert(g.ok(2, 9, 10, true, true) && g.in_grace(2));
        assert(g.ok(4, 9, 10, true, true));   // 3 s after t=1
        assert(!g.ok(4.1, 9, 10, true, true));
    }
    // 10. The allowance starts with a Healthy frame that has enough depth corners, not earlier:
    //     a low frame straight after the frame that completed warm-up is not tolerated.
    {
        Run r;
        r.until_healthy();
        assert(r.m.state == State::Healthy && !r.g.in_grace(r.t));
        assert(r.frame(0) == State::Degraded);
        Run s;
        s.until_healthy();
        assert(s.frame(20) == State::Healthy && s.frame(0) == State::Healthy); // one Healthy good frame first
    }
    // 9. A tracker that sends only corners with depth (the previous tracker, or left_only_max = 0):
    //    when the depth corners go, the estimator receives almost nothing, so there is no allowance.
    {
        Run r;
        assert(r.frames(45, 20) == State::Healthy);
        assert(r.frame(4, 60, 4) == State::Degraded && !r.g.in_grace(r.t)); // 4 corners received
        Run s;
        assert(s.frames(45, 20) == State::Healthy);
        assert(s.frame(0, 60, 60) == State::Healthy);                       // left-only corners arrive
        assert(s.frame(0, 60, 14) == State::Degraded && !s.g.in_grace(s.t)); // ...then too few of them
        assert(s.frame(0, 60, 60) == State::Degraded);                       // not resumed
    }
    std::cout << "PASS: stereo grace: start-up unchanged, short far scene tolerated, long far scene fails after "
                 "grace+failure time, grace 0 = previous rule, no grace in recovery, other checks unaffected, "
                 "no grace without left-only corners\n";
}
