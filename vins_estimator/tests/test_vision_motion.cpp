// The stereo-picture motion check and the pose-jump tolerance, without the estimator.
#include "navbridge/health.hpp"
#include "navbridge/pose_jumps.hpp"
#include "navbridge/vision_motion.hpp"
#include <cassert>
#include <iostream>
#include <random>
using namespace navbridge;

static const double F = 266.13, B = 0.07529; // the OAK-D's rectified focal length (px) and baseline (m)
struct V3 {
    double x, y, z;
};
static V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static double len(V3 a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
struct Rot {
    double m[3][3];
};
static Rot axis_angle(V3 axis, double angle) {
    const double n = len(axis);
    const double x = axis.x / n, y = axis.y / n, z = axis.z / n, c = std::cos(angle), s = std::sin(angle), k = 1 - c;
    return {{{c + x * x * k, x * y * k - z * s, x * z * k + y * s},
             {y * x * k + z * s, c + y * y * k, y * z * k - x * s},
             {z * x * k - y * s, z * y * k + x * s, c + z * z * k}}};
}
static V3 mul_t(const Rot &r, V3 v) { // R^T v
    return {r.m[0][0] * v.x + r.m[1][0] * v.y + r.m[2][0] * v.z, r.m[0][1] * v.x + r.m[1][1] * v.y + r.m[2][1] * v.z,
            r.m[0][2] * v.x + r.m[1][2] * v.y + r.m[2][2] * v.z};
}
// What the tracker would send for world point X seen from a camera at `c` with orientation `r`
// (camera axes in the world): exact, or with pixel and disparity noise as on the real camera.
static bool observe(uint32_t id, V3 X, const Rot &r, V3 c, std::mt19937 *rng, StereoPoint &out, double max_range = 6.0) {
    const V3 p = mul_t(r, X - c);
    if (p.z < 0.2)
        return false;
    double xl = p.x / p.z, yl = p.y / p.z, disparity_px = F * B / p.z;
    if (std::abs(xl) > 1.15 || std::abs(yl) > 0.72) // outside the 640x400 picture
        return false;
    if (rng) {
        std::normal_distribution<double> pixel(0, 0.3), disp(0, 0.3);
        xl += pixel(*rng) / F;
        yl += pixel(*rng) / F;
        disparity_px = std::round((disparity_px + disp(*rng)) * 8) / 8; // 1/8-pixel steps, as the camera gives
        if (disparity_px < 0.5)
            return false;
    }
    return stereo_point(id, xl, yl, xl - disparity_px / F, B, out, max_range);
}
// A room: points on walls and furniture 1-4.5 m around the origin.
static std::vector<V3> room(std::mt19937 &rng, int n, double near = 1.0, double far = 4.5) {
    std::uniform_real_distribution<double> az(-3.14159, 3.14159), el(-0.5, 0.5), dist(near, far);
    std::vector<V3> pts;
    for (int i = 0; i < n; ++i) {
        const double a = az(rng), e = el(rng), d = dist(rng);
        pts.push_back({d * std::cos(e) * std::sin(a), d * std::sin(e), d * std::cos(e) * std::cos(a)});
    }
    return pts;
}
static std::vector<StereoPoint> view(const std::vector<V3> &world, const Rot &r, V3 c, std::mt19937 *rng, size_t cap = 50,
                                     double max_range = 6.0) {
    std::vector<StereoPoint> out;
    for (size_t i = 0; i < world.size() && out.size() < cap; ++i) {
        StereoPoint p;
        if (observe(uint32_t(i + 1), world[i], r, c, rng, p, max_range))
            out.push_back(p);
    }
    return out;
}
static void flat(const Rot &r, double out[9]) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            out[3 * i + j] = r.m[i][j];
}
static void pair_up(const std::vector<StereoPoint> &f, const std::vector<StereoPoint> &g, std::vector<StereoPoint> &a,
                    std::vector<StereoPoint> &b) {
    a.clear(), b.clear();
    for (const auto &p : f)
        for (const auto &q : g)
            if (p.id == q.id) {
                a.push_back(p);
                b.push_back(q);
            }
}

int main() {
    std::mt19937 rng(20261206);
    // === 1. The eigenvector routine ==============================================================
    for (int trial = 0; trial < 200; ++trial) {
        std::uniform_real_distribution<double> u(-3, 3);
        double a[4][4], keep[4][4], v[4];
        for (int i = 0; i < 4; ++i)
            for (int j = i; j < 4; ++j)
                a[i][j] = a[j][i] = keep[i][j] = keep[j][i] = u(rng);
        vision_detail::largest_eigenvector4(a, v);
        double av[4] = {0, 0, 0, 0}, lambda = 0;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                av[i] += keep[i][j] * v[j];
        for (int i = 0; i < 4; ++i)
            lambda += v[i] * av[i];
        for (int i = 0; i < 4; ++i)
            assert(std::abs(av[i] - lambda * v[i]) < 1e-9); // an eigenvector
        for (int probe = 0; probe < 20; ++probe) {          // and of the largest eigenvalue
            double x[4], n = 0, r = 0;
            for (double &c : x)
                c = u(rng), n += c * c;
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j)
                    r += x[i] * keep[i][j] * x[j];
            assert(r / n <= lambda + 1e-9);
        }
    }
    // === 2. One corner -> one 3-D point ==========================================================
    {
        StereoPoint p;
        assert(stereo_point(7, 0.2, -0.1, 0.2 - B / 2.0, B, p) && p.id == 7);
        assert(std::abs(p.z - 2.0) < 1e-12 && std::abs(p.x - 0.4) < 1e-12 && std::abs(p.y + 0.2) < 1e-12);
        assert(!stereo_point(1, 0.2, 0, 0.2, B, p));           // no disparity
        assert(!stereo_point(1, 0.2, 0, 0.3, B, p));           // negative disparity
        assert(!stereo_point(1, 0.2, 0, 0.2 - B / 0.21, B, p)); // 0.21 m: the false edge depth
        assert(stereo_point(1, 0.2, 0, 0.2 - B / 0.3, B, p));   // 0.3 m is kept
        assert(!stereo_point(1, 0.2, 0, 0.2 - B / 6.5, B, p)); // beyond 6 m
        assert(stereo_point(1, 0.2, 0, 0.2 - B / 6.5, B, p, 8.0));
        assert(!stereo_point(1, std::nan(""), 0, 0.1, B, p) && !stereo_point(1, 0.2, 0, 0.1, 0, p));
    }
    // === 3. Exact data: the movement and the turn are recovered ==================================
    for (int trial = 0; trial < 200; ++trial) {
        std::uniform_real_distribution<double> u(-1, 1);
        const auto world = room(rng, 400);
        const Rot r1 = axis_angle({u(rng), u(rng) + 2, u(rng)}, u(rng));
        const V3 c1{0.3 * u(rng), 0.3 * u(rng), 0.3 * u(rng)};
        const double turn = 0.6 * u(rng);
        const Rot dr = axis_angle({u(rng), u(rng), u(rng) + 0.01}, turn);
        Rot r2;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r2.m[i][j] = r1.m[i][0] * dr.m[0][j] + r1.m[i][1] * dr.m[1][j] + r1.m[i][2] * dr.m[2][j];
        const V3 c2 = c1 + V3{0.8 * u(rng), 0.3 * u(rng), 0.8 * u(rng)};
        std::vector<StereoPoint> a, b;
        pair_up(view(world, r1, c1, nullptr, 400), view(world, r2, c2, nullptr, 400), a, b);
        if (a.size() < 10)
            continue;
        const auto fit = fit_camera_motion(a, b, 10);
        assert(fit.valid && fit.used == int(a.size()));
        assert(std::abs(fit.translation_m - len(c2 - c1)) < 1e-7);
        assert(std::abs(fit.rotation_rad - std::abs(turn)) < 1e-7);
        const V3 expect = mul_t(r1, c2 - c1); // the movement as the first camera sees it
        assert(std::abs(fit.centre[0] - expect.x) < 1e-7 && std::abs(fit.centre[1] - expect.y) < 1e-7 &&
               std::abs(fit.centre[2] - expect.z) < 1e-7);
        assert(fit.sigma_m < 1e-6);
    }
    // too few corners, mismatched lists, all corners in one spot
    {
        std::vector<StereoPoint> a(9), b(9), c(12), d(12);
        assert(!fit_camera_motion(a, b, 10).valid && !fit_camera_motion(c, a, 10).valid);
        for (auto &p : c)
            p = {1, 0.5, 0.2, 2.0};
        d = c;
        assert(!fit_camera_motion(c, d, 10).valid);
    }
    // === 4. Real noise: how exact is it, and is sigma honest? ====================================
    // 0.3 px on the corner and on the disparity, 1/8-px disparity steps, at most 50 corners sent.
    {
        int trials = 0, within3 = 0;
        std::vector<double> errors, sigmas;
        for (int trial = 0; trial < 600; ++trial) {
            std::uniform_real_distribution<double> u(-1, 1);
            const auto world = room(rng, 260);
            const Rot r1 = axis_angle({0.1 * u(rng), 1, 0.1 * u(rng)}, 3 * u(rng));
            const V3 c1{0.2 * u(rng), 0.1 * u(rng), 0.2 * u(rng)};
            const Rot dr = axis_angle({0.2 * u(rng), 1, 0.2 * u(rng)}, 0.4 * u(rng)); // up to 23 deg in half a second
            Rot r2;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    r2.m[i][j] = r1.m[i][0] * dr.m[0][j] + r1.m[i][1] * dr.m[1][j] + r1.m[i][2] * dr.m[2][j];
            const V3 c2 = c1 + V3{0.6 * u(rng), 0.15 * u(rng), 0.6 * u(rng)}; // up to ~1.7 m/s over half a second
            std::vector<StereoPoint> a, b;
            pair_up(view(world, r1, c1, &rng), view(world, r2, c2, &rng), a, b);
            if (a.size() < 10)
                continue;
            const auto fit = fit_camera_motion(a, b, 10);
            if (!fit.valid || fit.sigma_m > 0.08)
                continue;
            ++trials;
            const double err = std::abs(fit.translation_m - len(c2 - c1));
            errors.push_back(err);
            sigmas.push_back(fit.sigma_m);
            within3 += err <= 3 * fit.sigma_m;
        }
        std::sort(errors.begin(), errors.end());
        std::sort(sigmas.begin(), sigmas.end());
        std::cout << "  noise test: " << trials << " usable pairs, error median " << errors[errors.size() / 2] << " m, 95% "
                  << errors[errors.size() * 95 / 100] << " m, max " << errors.back() << " m; sigma median "
                  << sigmas[sigmas.size() / 2] << " m; within 3 sigma: " << 100.0 * within3 / trials << "%" << std::endl;
        assert(trials > 300);
        assert(errors[errors.size() / 2] < 0.03 && errors[errors.size() * 95 / 100] < 0.10);
        assert(within3 >= trials * 97 / 100); // sigma is not optimistic
    }
    // === 5. Something moving in the picture (a hand, a person): a minority is left out ===========
    {
        int ok = 0, trials = 0;
        for (int trial = 0; trial < 200; ++trial) {
            std::uniform_real_distribution<double> u(-1, 1);
            const auto world = room(rng, 260);
            const Rot r = axis_angle({0, 1, 0}, 3 * u(rng));
            const V3 c1{0, 0, 0}, c2{0.4, 0.05, 0.2};
            auto f = view(world, r, c1, &rng), g = view(world, r, c2, &rng);
            std::vector<StereoPoint> a, b;
            pair_up(f, g, a, b);
            if (a.size() < 20)
                continue;
            for (size_t i = 0; i < a.size() / 4; ++i) // a quarter of the corners moves 0.5 m on its own
                b[i].x += 0.5, b[i].z += 0.2;
            const auto fit = fit_camera_motion(a, b, 10);
            ++trials;
            ok += fit.valid && std::abs(fit.translation_m - len(c2 - c1)) < 0.12;
        }
        assert(trials > 100 && ok >= trials * 95 / 100);
    }
    // === 6. A whole run at 20 Hz ================================================================
    // carried by hand: 1 m/s along a curve while turning 45 deg/s, like the test of 6 Dec
    auto run = [&](double seconds, double estimator_fault_from, double fault_accel, bool far_scene, int corners,
                   double jump_at, double &tripped_at, int &known_frames, int &mismatch_frames, int &frames) {
        const auto world = far_scene ? room(rng, 400, 10, 18) : room(rng, 400);
        VisionMotion vm;
        MismatchMonitor mon;
        tripped_at = -1;
        known_frames = mismatch_frames = frames = 0;
        for (double t = 0; t < seconds; t += 0.05) {
            const double heading = 0.785 * t;
            const Rot r = axis_angle({0, 1, 0}, heading);
            const V3 c{0.6 * std::sin(1.2 * t), 0.05 * std::sin(2 * t), 0.6 * (1 - std::cos(1.2 * t))};
            V3 est = c;
            if (estimator_fault_from >= 0 && t > estimator_fault_from) {
                const double tau = t - estimator_fault_from;
                est = c + V3{0.5 * fault_accel * tau * tau, 0, 0}; // a steady false acceleration
            }
            if (jump_at >= 0 && std::abs(t - jump_at) < 0.02)
                est = est + V3{-0.4, 0, 0}; // one frame 0.4 m off, back on the next
            const double cam[3] = {est.x, est.y, est.z};
            double rot[9];
            flat(r, rot);
            const auto verdict = vm.update(t, view(world, r, c, &rng, size_t(corners), far_scene ? 30.0 : 6.0), cam, rot);
            ++frames;
            known_frames += verdict.known;
            mismatch_frames += verdict.mismatch;
            if (verdict.known)
                assert(verdict.span_s >= 0.2 - 1e-9 && verdict.span_s <= 0.53 && verdict.corners >= 10);
            if (mon.update(t, verdict.known, verdict.mismatch) && tripped_at < 0)
                tripped_at = t;
        }
    };
    double tripped;
    int known, mismatch, frames;
    // estimator right: the check has a verdict most of the time and never trips
    for (int rep = 0; rep < 20; ++rep) {
        run(20, -1, 0, false, 50, -1, tripped, known, mismatch, frames);
        assert(tripped < 0);
        assert(known > frames * 6 / 10);
        assert(mismatch <= frames / 50);
    }
    // estimator runs away with 2.6 m/s^2 (6 Dec): caught about a second later, not 4.2 s later
    for (int rep = 0; rep < 20; ++rep) {
        run(12, 5.0, 2.6, false, 50, -1, tripped, known, mismatch, frames);
        assert(tripped > 5.5 && tripped < 6.5);
    }
    // a slow drift of 0.5 m/s^2 is caught too, later
    run(14, 5.0, 0.5, false, 50, -1, tripped, known, mismatch, frames);
    std::cout << "  slow drift 0.5 m/s^2 from t=5: tripped at " << tripped << " s (known " << known << " of " << frames << ")" << std::endl;
    assert(tripped > 5.5 && tripped < 8.5);
    // The same positions reported in a frame turned by 40 degrees (a wrong heading that then stays
    // fixed) is not a movement error: relative movement is all that is compared.
    {
        const auto world = room(rng, 400);
        VisionMotion vm;
        MismatchMonitor mon;
        const Rot twist = axis_angle({0, 1, 0}, 0.7);
        bool trip = false;
        for (double t = 0; t < 12; t += 0.05) {
            const Rot r = axis_angle({0, 1, 0}, 0.785 * t);
            const V3 c{0.6 * std::sin(1.2 * t), 0.05 * std::sin(2 * t), 0.6 * (1 - std::cos(1.2 * t))};
            // estimator frame = world turned by `twist`: positions and orientations both turned
            const V3 ce{twist.m[0][0] * c.x + twist.m[0][1] * c.y + twist.m[0][2] * c.z,
                        twist.m[1][0] * c.x + twist.m[1][1] * c.y + twist.m[1][2] * c.z,
                        twist.m[2][0] * c.x + twist.m[2][1] * c.y + twist.m[2][2] * c.z};
            Rot re;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    re.m[i][j] = twist.m[i][0] * r.m[0][j] + twist.m[i][1] * r.m[1][j] + twist.m[i][2] * r.m[2][j];
            const double cam[3] = {ce.x, ce.y, ce.z};
            double rot[9];
            flat(re, rot);
            const auto v = vm.update(t, view(world, r, c, &rng), cam, rot);
            trip = trip || mon.update(t, v.known, v.mismatch);
        }
        assert(!trip);
    }
    // one jumped frame (0.4 m off, back on the next) does not trip it
    for (int rep = 0; rep < 20; ++rep) {
        run(12, -1, 0, false, 50, 6.0, tripped, known, mismatch, frames);
        assert(tripped < 0);
    }
    // far scene (10-18 m): no verdict at all, so no trip even when the estimator is wrong
    run(12, 5.0, 2.6, true, 50, -1, tripped, known, mismatch, frames);
    assert(known == 0 && mismatch == 0 && tripped < 0);
    // fewer than ten corners with depth: no verdict
    run(12, 5.0, 2.6, false, 8, -1, tripped, known, mismatch, frames);
    assert(known == 0 && tripped < 0);
    // === 7. Standing still =======================================================================
    {
        const auto world = room(rng, 400);
        const Rot r = axis_angle({0, 1, 0}, 0.4);
        double rot[9];
        flat(r, rot);
        VisionMotion vm;
        MismatchMonitor mon;
        int knowns = 0;
        bool trip = false;
        double worst = 0;
        for (double t = 0; t < 20; t += 0.05) {
            const double cam[3] = {1, 2, 3};
            const auto v = vm.update(t, view(world, r, {0, 0, 0}, &rng), cam, rot);
            knowns += v.known;
            if (v.known)
                worst = std::max(worst, v.vision_m);
            assert(!v.mismatch);
            trip = trip || mon.update(t, v.known, v.mismatch);
        }
        assert(knowns > 300 && !trip && worst < 0.1);
        // the camera stands still and the estimator drifts away at 1 m/s: caught
        VisionMotion vm2;
        MismatchMonitor mon2;
        double at = -1;
        for (double t = 0; t < 10; t += 0.05) {
            const double drift = t > 4 ? (t - 4) * 1.0 : 0;
            const double cam[3] = {1 + drift, 2, 3};
            const auto v = vm2.update(t, view(world, r, {0, 0, 0}, &rng), cam, rot);
            if (mon2.update(t, v.known, v.mismatch) && at < 0)
                at = t;
        }
        assert(at > 4.4 && at < 5.6);
    }
    // === 8. Bad input ============================================================================
    {
        const auto world = room(rng, 400);
        const Rot r = axis_angle({0, 1, 0}, 0);
        VisionMotion vm;
        const double cam[3] = {0, 0, 0};
        double rot[9];
        flat(r, rot);
        for (double t = 0; t < 1; t += 0.05)
            vm.update(t, view(world, r, {0, 0, 0}, nullptr), cam, rot);
        assert(vm.stored() > 5);
        auto v = vm.update(0.5, view(world, r, {0, 0, 0}, nullptr), cam, rot); // time went back
        assert(!v.known && vm.stored() == 1);
        v = vm.update(0.5, view(world, r, {0, 0, 0}, nullptr), cam, rot); // time stood still
        assert(!v.known && vm.stored() == 1);
        const double bad[3] = {std::nan(""), 0, 0};
        v = vm.update(0.9, view(world, r, {0, 0, 0}, nullptr), bad, rot); // not a number from the estimator
        assert(!v.known && vm.stored() == 1);
        double bad_rot[9];
        flat(r, bad_rot);
        bad_rot[4] = std::nan("");
        v = vm.update(0.95, view(world, r, {0, 0, 0}, nullptr), cam, bad_rot);
        assert(!v.known && vm.stored() == 1);
        auto dup = view(world, r, {0, 0, 0}, nullptr);
        const size_t unique = dup.size();
        dup.insert(dup.end(), dup.begin(), dup.end()); // every id twice
        vm.reset();
        vm.update(1.0, dup, cam, rot);
        v = vm.update(1.3, dup, cam, rot);
        assert(v.known && v.corners == int(unique) && v.vision_m < 1e-6);
        v = vm.update(2.5, dup, cam, rot); // the old frames are too old: no verdict, no crash
        assert(!v.known);
        v = vm.update(2.8, {}, cam, rot);  // no corners at all
        assert(!v.known);
    }
    // === 9. The monitor ==========================================================================
    {
        MismatchMonitor m;
        assert(!m.update(0, true, true) && !m.update(0.25, true, true) && !m.update(0.45, true, true));
        assert(m.update(0.5, true, true) && m.trips == 1); // has lasted hold_s
        assert(!m.update(0.55, true, true));               // reported once
        assert(!m.update(0.6, true, false) && !m.tripped); // agreement clears it
        assert(!m.update(0.7, true, true) && !m.update(1.0, false, false) && !m.update(1.1, false, true));
        assert(m.update(1.25, true, true) && m.trips == 2); // frames without a verdict did not clear it
        m.reset();
        assert(!m.update(0, true, true) && !m.update(1.2, false, false));
        assert(!m.update(1.3, true, true)); // more than forget_s without a verdict: starts again
        assert(!m.update(1.7, true, true) && m.update(1.8, true, true));
        assert(vision_hold_valid(0.5) && !vision_hold_valid(0.1) && !vision_hold_valid(6));
    }
    // === 10. The tracker losing its corners ======================================================
    {
        TrackBreak tb;
        const uint32_t sixth[] = {117, 112, 20, 131, 129, 117, 105, 115, 113, 114, 105, 22, 109, 118}; // 6 Dec, once a second
        int breaks = 0;
        for (uint32_t n : sixth)
            breaks += tb.update(n);
        assert(breaks == 2 && tb.count == 2);
        const uint32_t flight[] = {106, 97, 83, 109, 93, 97, 77, 61, 61, 58, 63, 95, 60, 65, 57, 40, 91}; // 5 Dec flight
        tb = TrackBreak();
        for (uint32_t n : flight)
            assert(!tb.update(n));
        tb = TrackBreak();
        assert(!tb.update(30) && !tb.update(5)); // too few before: no verdict
        assert(!tb.update(100));
        tb.reset();
        assert(!tb.update(10)); // after a reset the first frame is never a break
        assert(!tb.update(100) && tb.update(39) && !tb.update(16)); // 39 < 40, 16 of 39: previous too small
    }
    // === 11. Pose jumps: tolerated in a burst, not when they keep coming ==========================
    {
        JumpTolerance old; // tolerance 0 = previous behaviour
        assert(old.tolerance_s == 0 && !old.update(1.0, false) && old.update(1.05, true) && old.total == 1);
        JumpTolerance j;
        j.tolerance_s = 2;
        // 6 Dec, 14:53:03: three jumped frames within 0.35 s
        assert(!j.update(10.00, false) && !j.update(10.05, true) && !j.update(10.10, true) && !j.update(10.15, false));
        assert(!j.update(10.25, true) && !j.update(10.30, true) && j.active() && j.in_episode == 4);
        assert(std::abs(j.episode_s() - 0.25) < 1e-9);
        for (double t = 10.35; t < 12.26; t += 0.05)
            assert(!j.update(t, false) && j.active());
        assert(!j.update(12.31, false) && !j.active() && j.episodes == 1 && j.total == 4); // 2 s of quiet: over
        // jumps that keep coming, every fourth frame (5 Dec flight): reset after tolerance_s
        double reset_at = -1;
        for (int k = 0; k < 200 && reset_at < 0; ++k) {
            const double t = 20 + 0.05 * k;
            if (j.update(t, k % 4 == 0))
                reset_at = t;
        }
        assert(std::abs(reset_at - 22.0) < 1e-9 && j.episodes == 2);
        // far apart but never 2 s of quiet: still one episode
        j.reset();
        assert(!j.update(0, true) && !j.update(1.9, true) && j.update(3.8, true));
        j.reset();
        assert(!j.update(0, true) && !j.update(2.0, true) && j.episodes == 2); // 2.0 s of quiet ended the first
        assert(jump_tolerance_valid(0) && jump_tolerance_valid(2) && !jump_tolerance_valid(0.1) && !jump_tolerance_valid(11));
    }
    // === 12. Together with the health machine, as captureNavOutput uses them =====================
    {
        auto step = [](HealthMachine &h, JumpTolerance &j, double now, bool jump) {
            const bool jump_reset = j.update(now, jump);
            return h.update(now, true, true, !jump, jump_reset);
        };
        // previous behaviour: the first jump fails the estimator
        HealthMachine h;
        JumpTolerance j;
        double t = 0;
        for (; t < 5; t += 0.05)
            assert(!step(h, j, t, false));
        assert(h.state == State::Healthy);
        assert(step(h, j, t, true) && h.state == State::Failed);
        // with a tolerance: the burst of 6 Dec costs 2 s of "not healthy" and no reset
        HealthMachine h2;
        JumpTolerance j2;
        j2.tolerance_s = 2;
        j2.quiet_s = h2.limits.recovery_s;
        const uint32_t generation = h2.generation;
        for (t = 0; t < 5; t += 0.05)
            assert(!step(h2, j2, t, false));
        assert(h2.state == State::Healthy);
        const double burst[] = {5.00, 5.05, 5.20, 5.25, 5.30};
        double healthy_again = -1;
        for (t = 5.0; t < 9; t += 0.05) {
            bool jump = false;
            for (double b : burst)
                jump = jump || std::abs(t - b) < 0.01;
            assert(!step(h2, j2, t, jump));
            if (t >= 5.0 - 1e-9 && t < 5.31)
                assert(h2.state == State::Degraded);
            if (healthy_again < 0 && t > 5.31 && h2.state == State::Healthy)
                healthy_again = t;
        }
        assert(healthy_again > 7.3 && healthy_again < 7.45 && h2.generation == generation);
        // jumps that keep coming: never healthy in between, reset 2 s after the first
        HealthMachine h3;
        JumpTolerance j3;
        j3.tolerance_s = 2;
        j3.quiet_s = h3.limits.recovery_s;
        for (t = 0; t < 5; t += 0.05)
            assert(!step(h3, j3, t, false));
        double failed_at = -1;
        int k = 0;
        for (t = 5.0; t < 9 && failed_at < 0; t += 0.05, ++k) {
            if (step(h3, j3, t, k % 4 == 0))
                failed_at = t;
            else
                assert(h3.state == State::Degraded);
        }
        assert(failed_at > 6.99 && failed_at < 7.21 && h3.state == State::Failed); // the jump at 7.0 or the next one
    }
    std::cout << "PASS: vision motion: eigenvector, stereo point, exact fit, real noise and honest sigma, moving objects, "
                 "20 Hz runs (right, runaway, drift, single jump, far scene, few corners), standstill, bad input, "
                 "monitor, tracker break, pose-jump tolerance, with the health machine\n";
}
