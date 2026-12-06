#pragma once
// An independent check of the estimator's motion, from the stereo picture alone.
//
// Why: on 6 Dec 2026 (drone carried by hand in a room, up to 50 corners with depth at 1-4 m) the
// tracker lost almost all corners in one frame. The estimator went unhealthy for 2 s, came back
// "healthy" with quality 92-100, and then its speed ran from 2 to 9.7 m/s in 3 s while the room
// in front of the camera hardly moved. That was published for 4.2 s before the pose-jump check
// stopped it. Nothing in the estimator's own figures (residual, bias, corner counts) showed it.
//
// What this does: every corner with a stereo depth is a 3-D point in the left camera frame. The
// same corners seen about half a second apart give the camera's movement directly (a rigid fit
// of the two point sets), with no IMU and no history, so it cannot be wrong in the same way as
// the estimator's state. That movement (a vector in the earlier camera frame) is compared with
// the movement the estimator reports between the same two frames, turned into the same frame.
// Comparing vectors, not only lengths, also catches an error across the direction of travel.
//
// What it cannot do: it needs about ten corners within a few metres. Over a far scene (5 Dec
// flight: depth corners at 10-18 m) it gives no verdict, and the caller must not read "no
// verdict" as agreement.
//
// No Eigen here on purpose, so that it can be tested without the estimator
// (tests/test_vision_motion.cpp).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

namespace navbridge {
struct StereoPoint {
    uint32_t id = 0;
    double x = 0, y = 0, z = 0; // metres in the left camera frame, z along the optical axis
};
// One corner of a rectified stereo pair: normalized left x,y and normalized right x.
// Depth = baseline / (xl - xr). Corners outside [min_range, max_range] are left out: nearer
// ones are not scene (the false edge depth of 5 Dec was 0.21-0.28 m), farther ones carry
// almost no information about a half-second movement.
inline bool stereo_point(uint32_t id, double xl, double yl, double xr, double baseline_m, StereoPoint &out,
                         double max_range_m = 6.0, double min_range_m = 0.3) {
    const double d = xl - xr;
    if (!(baseline_m > 0) || !std::isfinite(xl) || !std::isfinite(yl) || !std::isfinite(d) || !(d > 0))
        return false;
    const double z = baseline_m / d;
    if (!(z >= min_range_m) || !(z <= max_range_m))
        return false;
    out.id = id;
    out.x = xl * z;
    out.y = yl * z;
    out.z = z;
    return true;
}

namespace vision_detail {
// Eigenvector of the largest eigenvalue of a symmetric 4x4 matrix (cyclic Jacobi). `a` is used up.
inline void largest_eigenvector4(double a[4][4], double v[4]) {
    double e[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    double scale = 0;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            scale += a[i][j] * a[i][j];
    for (int sweep = 0; sweep < 40 && scale > 0; ++sweep) {
        double off = 0;
        for (int p = 0; p < 4; ++p)
            for (int q = p + 1; q < 4; ++q)
                off += a[p][q] * a[p][q];
        if (off <= 1e-26 * scale)
            break;
        for (int p = 0; p < 4; ++p)
            for (int q = p + 1; q < 4; ++q) {
                if (a[p][q] == 0)
                    continue;
                const double theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
                const double t = (theta >= 0 ? 1.0 : -1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1));
                const double c = 1 / std::sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < 4; ++k) {
                    const double kp = a[k][p], kq = a[k][q];
                    a[k][p] = c * kp - s * kq;
                    a[k][q] = s * kp + c * kq;
                }
                for (int k = 0; k < 4; ++k) {
                    const double pk = a[p][k], qk = a[q][k];
                    a[p][k] = c * pk - s * qk;
                    a[q][k] = s * pk + c * qk;
                }
                for (int k = 0; k < 4; ++k) {
                    const double kp = e[k][p], kq = e[k][q];
                    e[k][p] = c * kp - s * kq;
                    e[k][q] = s * kp + c * kq;
                }
            }
    }
    int best = 0;
    for (int i = 1; i < 4; ++i)
        if (a[i][i] > a[best][best])
            best = i;
    double n = 0;
    for (int k = 0; k < 4; ++k) {
        v[k] = e[k][best];
        n += v[k] * v[k];
    }
    n = std::sqrt(n);
    for (int k = 0; k < 4; ++k)
        v[k] = n > 0 ? v[k] / n : (k == 0 ? 1.0 : 0.0);
}
} // namespace vision_detail

struct MotionFit {
    bool valid = false;
    double translation_m = 0; // how far the camera centre moved between the two frames
    double centre[3] = {0, 0, 0}; // that movement as a vector, in the camera frame of `a`
    double rotation_rad = 0;  // how far the camera turned
    double sigma_m = 0;       // rough one-sigma of translation_m, from the fit's own residuals
    int used = 0;             // corners the fit rests on after outliers were left out
};
// Rigid fit b = R a + t of the same corners in two frames (Horn's closed form), weighted by
// depth accuracy (the error of a stereo depth grows with depth squared) and repeated twice
// without the corners that fit worst (something moving in the scene, a wrong match).
// a[i] and b[i] must be the same corner.
inline MotionFit fit_camera_motion(const std::vector<StereoPoint> &a, const std::vector<StereoPoint> &b,
                                   int min_points) {
    MotionFit out;
    const size_t n = a.size();
    if (n != b.size() || int(n) < min_points || min_points < 4)
        return out;
    std::vector<double> w(n), res(n);
    std::vector<char> on(n, 1);
    for (size_t i = 0; i < n; ++i) {
        const double za = std::max(0.3, a[i].z), zb = std::max(0.3, b[i].z);
        w[i] = 1.0 / (za * za * za * za + zb * zb * zb * zb);
    }
    double R[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, t[3] = {0, 0, 0}, q[4] = {1, 0, 0, 0};
    double ca[3] = {0, 0, 0}, sum_w = 0;
    int used = 0;
    for (int pass = 0; pass < 3; ++pass) {
        double cb[3] = {0, 0, 0};
        ca[0] = ca[1] = ca[2] = 0;
        sum_w = 0;
        used = 0;
        for (size_t i = 0; i < n; ++i)
            if (on[i]) {
                sum_w += w[i];
                ca[0] += w[i] * a[i].x, ca[1] += w[i] * a[i].y, ca[2] += w[i] * a[i].z;
                cb[0] += w[i] * b[i].x, cb[1] += w[i] * b[i].y, cb[2] += w[i] * b[i].z;
                ++used;
            }
        if (used < min_points || !(sum_w > 0))
            return out;
        for (int k = 0; k < 3; ++k)
            ca[k] /= sum_w, cb[k] /= sum_w;
        double S[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
        for (size_t i = 0; i < n; ++i)
            if (on[i]) {
                const double pa[3] = {a[i].x - ca[0], a[i].y - ca[1], a[i].z - ca[2]};
                const double pb[3] = {b[i].x - cb[0], b[i].y - cb[1], b[i].z - cb[2]};
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        S[r][c] += w[i] * pa[r] * pb[c];
            }
        double N[4][4] = {
            {S[0][0] + S[1][1] + S[2][2], S[1][2] - S[2][1], S[2][0] - S[0][2], S[0][1] - S[1][0]},
            {S[1][2] - S[2][1], S[0][0] - S[1][1] - S[2][2], S[0][1] + S[1][0], S[2][0] + S[0][2]},
            {S[2][0] - S[0][2], S[0][1] + S[1][0], -S[0][0] + S[1][1] - S[2][2], S[1][2] + S[2][1]},
            {S[0][1] - S[1][0], S[2][0] + S[0][2], S[1][2] + S[2][1], -S[0][0] - S[1][1] + S[2][2]}};
        vision_detail::largest_eigenvector4(N, q);
        const double q0 = q[0], qx = q[1], qy = q[2], qz = q[3];
        R[0][0] = 1 - 2 * (qy * qy + qz * qz), R[0][1] = 2 * (qx * qy - qz * q0), R[0][2] = 2 * (qx * qz + qy * q0);
        R[1][0] = 2 * (qx * qy + qz * q0), R[1][1] = 1 - 2 * (qx * qx + qz * qz), R[1][2] = 2 * (qy * qz - qx * q0);
        R[2][0] = 2 * (qx * qz - qy * q0), R[2][1] = 2 * (qy * qz + qx * q0), R[2][2] = 1 - 2 * (qx * qx + qy * qy);
        for (int r = 0; r < 3; ++r)
            t[r] = cb[r] - (R[r][0] * ca[0] + R[r][1] * ca[1] + R[r][2] * ca[2]);
        // residual of every corner (also of those left out, so that they can come back)
        std::vector<double> scaled;
        scaled.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            double d2 = 0;
            const double pa[3] = {a[i].x, a[i].y, a[i].z}, pb[3] = {b[i].x, b[i].y, b[i].z};
            for (int r = 0; r < 3; ++r) {
                const double d = pb[r] - (R[r][0] * pa[0] + R[r][1] * pa[1] + R[r][2] * pa[2] + t[r]);
                d2 += d * d;
            }
            res[i] = d2;
            if (on[i])
                scaled.push_back(std::sqrt(d2 * w[i]));
        }
        if (pass == 2)
            break;
        std::nth_element(scaled.begin(), scaled.begin() + scaled.size() / 2, scaled.end());
        const double limit = 3.0 * scaled[scaled.size() / 2] + 1e-12;
        int kept = 0;
        for (size_t i = 0; i < n; ++i) {
            on[i] = std::sqrt(res[i] * w[i]) <= limit;
            kept += on[i];
        }
        if (kept < min_points)
            return out;
    }
    double chi = 0, spread = 0;
    for (size_t i = 0; i < n; ++i)
        if (on[i]) {
            chi += w[i] * res[i];
            const double pa[3] = {a[i].x - ca[0], a[i].y - ca[1], a[i].z - ca[2]};
            spread += w[i] * (pa[0] * pa[0] + pa[1] * pa[1] + pa[2] * pa[2]);
        }
    spread /= sum_w;
    const double centre2 = ca[0] * ca[0] + ca[1] * ca[1] + ca[2] * ca[2];
    if (!(spread > 1e-6) || !std::isfinite(chi))
        return out; // all corners in one spot: the turn cannot be told from the movement
    // Residuals give the noise level; the centroid of `used` corners is that much more exact; a
    // small error in the fitted turn moves the answer by (distance to the corners) x (that error).
    const double unit = chi / std::max(1, 3 * used - 6);
    out.sigma_m = std::sqrt(3.0 * unit / sum_w) * std::sqrt(1.0 + centre2 / spread);
    out.translation_m = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
    for (int k = 0; k < 3; ++k) // b = R a + t puts the later camera centre at a = -R^T t
        out.centre[k] = -(R[0][k] * t[0] + R[1][k] * t[1] + R[2][k] * t[2]);
    out.rotation_rad = 2 * std::acos(std::min(1.0, std::abs(q[0])));
    out.used = used;
    out.valid = std::isfinite(out.translation_m) && std::isfinite(out.sigma_m);
    return out;
}

struct VisionVerdict {
    bool known = false;    // the picture could measure the movement
    bool mismatch = false; // known, and the estimator disagrees by more than allowed_m
    double vision_m = 0, estimator_m = 0; // camera movement over span_s: from the picture, from the estimator
    double difference_m = 0;              // length of the difference of the two movement vectors
    double sigma_m = 0, allowed_m = 0, span_s = 0;
    int corners = 0;
};
class VisionMotion {
    struct Frame {
        double t = 0;
        std::array<double, 3> camera{{0, 0, 0}};
        std::array<double, 9> rotation{{1, 0, 0, 0, 1, 0, 0, 0, 1}}; // world <- camera, row by row
        std::vector<StereoPoint> points; // sorted by id, ids unique
    };
    std::deque<Frame> frames;

  public:
    double window_s = 0.5;    // compare with the frame about this long ago
    double min_span_s = 0.2;  // never with a frame newer than this
    int min_corners = 10;     // corners with depth seen in both frames
    double max_sigma_m = 0.08; // a less exact fit gives no verdict
    // Allowed difference = tolerance_m + 3 sigma + tolerance_ratio x (movement from the picture).
    double tolerance_m = 0.15, tolerance_ratio = 0.3;

    void reset() { frames.clear(); }
    size_t stored() const { return frames.size(); }
    // One call per solved frame: its time, its corners with depth, and where the estimator puts
    // the left camera: centre (world frame) and orientation (world <- camera, row by row). Only
    // the movement between two such frames is used, never the position itself.
    VisionVerdict update(double t, std::vector<StereoPoint> points, const double camera_world[3],
                         const double camera_rotation[9]) {
        VisionVerdict out;
        std::sort(points.begin(), points.end(), [](const StereoPoint &l, const StereoPoint &r) { return l.id < r.id; });
        points.erase(std::unique(points.begin(), points.end(),
                                 [](const StereoPoint &l, const StereoPoint &r) { return l.id == r.id; }),
                     points.end());
        if (!std::isfinite(t) || (!frames.empty() && t <= frames.back().t))
            frames.clear(); // time stood still or went back: start again
        while (!frames.empty() && t - frames.front().t > window_s + 0.03)
            frames.pop_front();
        bool camera_ok = std::isfinite(camera_world[0]) && std::isfinite(camera_world[1]) &&
                         std::isfinite(camera_world[2]);
        for (int k = 0; k < 9; ++k)
            camera_ok = camera_ok && std::isfinite(camera_rotation[k]);
        for (const auto &f : frames) { // oldest first: the longest span that works
            if (!camera_ok || t - f.t < min_span_s - 1e-9)
                break;
            std::vector<StereoPoint> a, b;
            size_t i = 0, j = 0;
            while (i < f.points.size() && j < points.size()) {
                if (f.points[i].id < points[j].id)
                    ++i;
                else if (points[j].id < f.points[i].id)
                    ++j;
                else {
                    a.push_back(f.points[i++]);
                    b.push_back(points[j++]);
                }
            }
            if (int(a.size()) < min_corners)
                continue;
            const auto fit = fit_camera_motion(a, b, min_corners);
            if (!fit.valid || fit.sigma_m > max_sigma_m)
                continue;
            // the estimator's movement between the two frames, in the earlier camera's frame
            const double world[3] = {camera_world[0] - f.camera[0], camera_world[1] - f.camera[1],
                                     camera_world[2] - f.camera[2]};
            double d2 = 0, e2 = 0;
            for (int k = 0; k < 3; ++k) {
                const double est = f.rotation[k] * world[0] + f.rotation[3 + k] * world[1] + f.rotation[6 + k] * world[2];
                e2 += est * est;
                d2 += (est - fit.centre[k]) * (est - fit.centre[k]);
            }
            out.known = true;
            out.vision_m = fit.translation_m;
            out.estimator_m = std::sqrt(e2);
            out.difference_m = std::sqrt(d2);
            out.sigma_m = fit.sigma_m;
            out.span_s = t - f.t;
            out.corners = fit.used;
            out.allowed_m = tolerance_m + 3 * fit.sigma_m + tolerance_ratio * fit.translation_m;
            out.mismatch = out.difference_m > out.allowed_m;
            break;
        }
        if (std::isfinite(t) && camera_ok) {
            Frame now;
            now.t = t;
            now.camera = {{camera_world[0], camera_world[1], camera_world[2]}};
            for (int k = 0; k < 9; ++k)
                now.rotation[k] = camera_rotation[k];
            now.points = std::move(points);
            frames.push_back(std::move(now));
        }
        return out;
    }
};

// A single disagreeing frame proves nothing (one jumped pose gives one). The check trips when
// the disagreement has lasted hold_s. Frames without a verdict neither clear nor confirm it,
// but after forget_s without any verdict it starts again.
struct MismatchMonitor {
    double hold_s = 0.5, forget_s = 1.0;
    double since = -1, last_known = -1;
    bool tripped = false;
    uint32_t trips = 0;
    void reset() {
        since = last_known = -1;
        tripped = false;
        trips = 0;
    }
    double held_s() const { return since >= 0 && last_known >= since ? last_known - since : 0; }
    // Returns true once, at the moment the disagreement has lasted hold_s.
    bool update(double t, bool known, bool mismatch) {
        if (since >= 0 && last_known >= 0 && t - last_known > forget_s) {
            since = -1;
            tripped = false;
        }
        if (!known)
            return false;
        last_known = t;
        if (!mismatch) {
            since = -1;
            tripped = false;
            return false;
        }
        if (since < 0)
            since = t;
        if (!tripped && t - since >= hold_s) {
            tripped = true;
            ++trips;
            return true;
        }
        return false;
    }
};

// The tracker lost most of its corners from one frame to the next (6 Dec: 112 -> 20 and
// 105 -> 22, the only two such frames in 15 minutes; both were followed by a wrong estimate).
// After that nothing connects the old frames to the new ones.
struct TrackBreak {
    double max_ratio = 0.4; // fewer than this share of the previous count
    uint32_t min_previous = 40;
    uint32_t previous = 0, count = 0;
    void reset() { previous = 0; }
    bool update(uint32_t tracked) {
        const bool broke = previous >= min_previous && double(tracked) < max_ratio * double(previous);
        previous = tracked;
        if (broke)
            ++count;
        return broke;
    }
};
inline bool vision_hold_valid(double hold_s) { return hold_s >= 0.2 && hold_s <= 5; }
} // namespace navbridge
