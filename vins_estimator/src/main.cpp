/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *
 * Author: Qin Tong (qintonguav@gmail.com)
 *******************************************************/

#include "estimator/estimator.h"
#include "estimator/parameters.h"
#include "navbridge/config.hpp"
#include "navbridge/session_log.hpp"
#include "utility/visualization.h"
#include <atomic>
#include <csignal>
#include <iostream>
#include <netinet/in.h>
#include <poll.h>

std::atomic<bool> gogogo{true};
int pub_sock = -1;
struct sockaddr_in pub_addr{};
std::mutex pub_address_mutex;
static volatile sig_atomic_t stop_requested = 0, stop_signal = 0;
static void stop(int signal_number) {
    stop_signal = signal_number;
    stop_requested = 1;
}
int main(int argc, char **argv) {
    int imu_fd = -1, features_fd = -1, status_fd = -1;
    std::string imu_path, feature_path, status_path;
    try {
        if (argc < 2 || argc > 3) {
            std::cerr << "usage: vins_fusion oak_d.yaml [navigation.conf]\n";
            return 1;
        }
        // The session log starts first so that every later message, including a failure to start, is recorded.
        const char *const conf_path = argc == 3 ? argv[2] : "config/navigation.conf";
        navbridge::Config c(conf_path);
        navbridge::start_session_log("vins_fusion", navbridge::read_log_options(c));
        navbridge::logf(navbridge::LogLevel::Info, "main", "starting: yaml=%s conf=%s", argv[1], conf_path);
        Estimator estimator;
        readParameters(argv[1]);
        if (!USE_IMU || !STEREO)
            throw std::runtime_error("navigation bridge requires calibrated stereo plus IMU");
        auto &l = estimator.nav_health.limits;
        l.warmup_s = c.number("warmup_s", 2, 1, 30);
        l.recovery_s = c.number("recovery_s", 2, 1, 30);
        l.failure_s = c.number("failure_s", 2, 0.5, 10);
        l.max_age_s = c.number("max_sensor_age_s", 0.2, 0.05, 0.25);
        l.max_imu_gap_s = c.number("max_imu_gap_s", 0.025, 0.01, 0.05);
        l.max_feature_gap_s = c.number("max_feature_gap_s", 0.15, 0.06, 0.25);
        l.max_speed = c.number("max_speed_mps", 15, 1, 50);
        l.max_accel = c.number("max_accel_mps2", 25, 1, 100);
        l.max_gyro = c.number("max_gyro_radps", 8, 1, 30);
        l.max_acc_bias = c.number("max_acc_bias_mps2", 2.5, 0.1, 5);
        l.max_gyro_bias = c.number("max_gyro_bias_radps", 0.5, 0.01, 1);
        l.max_position_error = c.number("max_position_prediction_error_m", 0.5, 0.05, 2);
        l.max_attitude_step = c.number("max_attitude_step_deg", 28.6, 1, 90) * navbridge::pi / 180;
        l.max_residual_rms = c.number("max_solver_residual_rms", 5, 0.1, 100);
        l.min_features = int(c.number("min_features", 15, 5, 120));
        l.min_stereo = int(c.number("min_stereo", 10, 5, 120));
        l.min_survival = c.number("min_survival", 0.3, 0, 1);
        estimator.nav_stereo_grace.grace_s = c.number("stereo_grace_s", 3, 0, 600);
        // Optional. The defaults keep the previous behaviour: a pose jump resets at once, and the
        // picture check and the tracker-break rule only report (see config/navigation.conf).
        estimator.nav_jumps.tolerance_s = c.number("pose_jump_tolerance_s", 0, 0, 10);
        estimator.nav_jumps.quiet_s = l.recovery_s;
        estimator.nav_vision_enforce = c.boolean("vision_check_enforce", false);
        estimator.nav_vision_monitor.hold_s = c.number("vision_check_hold_s", 0.5, 0.2, 5);
        estimator.nav_vision.tolerance_m = c.number("vision_check_tolerance_m", 0.15, 0.05, 2);
        estimator.nav_vision.tolerance_ratio = c.number("vision_check_tolerance_ratio", 0.3, 0.05, 2);
        estimator.nav_track_break_restart = c.boolean("tracking_break_restart", false);
        // Both off at 0 (the default). See config/navigation.conf and navbridge/bias_anchor.hpp.
        estimator.nav_bias_anchor.sigma = c.number("acc_bias_anchor_sigma_mps2", 0, 0, 5);
        if (!navbridge::bias_anchor_sigma_valid(estimator.nav_bias_anchor.sigma))
            throw std::runtime_error("invalid config number acc_bias_anchor_sigma_mps2 (0 = off, otherwise 0.05 to 5)");
        estimator.nav_keyframe_max_interval_s = c.number("keyframe_max_interval_s", 0, 0, 9);
        if (!navbridge::keyframe_interval_valid(estimator.nav_keyframe_max_interval_s))
            throw std::runtime_error("invalid config number keyframe_max_interval_s (0 = off, otherwise 0.2 to 9)");
        estimator.nav_solver_threads = int(c.number("solver_threads", 2, 1, 4));
        imu_path = c.text("imu_socket", "/tmp/chobits_imu");
        feature_path = c.text("feature_socket", "/tmp/chobits_features");
        status_path = c.text("tracking_socket", "/tmp/chobits_tracking");
        const auto pose_path = c.text("pose_socket", "/tmp/chobits_server");
        c.finish();
        navbridge::logf(navbridge::LogLevel::Info, "main",
                        "config ok: warmup_s=%.2f recovery_s=%.2f failure_s=%.2f max_sensor_age_s=%.3f max_imu_gap_s=%.3f "
                        "max_feature_gap_s=%.3f min_features=%d min_stereo=%d stereo_grace_s=%.1f solver_threads=%d "
                        "max_acc_bias_mps2=%.2f acc_bias_anchor_sigma_mps2=%.2f keyframe_max_interval_s=%.2f "
                        "imu=%s features=%s tracking=%s pose=%s",
                        l.warmup_s, l.recovery_s, l.failure_s, l.max_age_s, l.max_imu_gap_s, l.max_feature_gap_s,
                        l.min_features, l.min_stereo, estimator.nav_stereo_grace.grace_s,
                        estimator.nav_solver_threads, l.max_acc_bias, estimator.nav_bias_anchor.sigma,
                        estimator.nav_keyframe_max_interval_s, imu_path.c_str(), feature_path.c_str(),
                        status_path.c_str(), pose_path.c_str());
        navbridge::logf(navbridge::LogLevel::Info, "main",
                        "config ok: pose_jump_tolerance_s=%.2f vision_check_enforce=%d vision_check_hold_s=%.2f "
                        "vision_check_tolerance_m=%.2f vision_check_tolerance_ratio=%.2f tracking_break_restart=%d "
                        "max_speed_mps=%.1f max_position_prediction_error_m=%.2f",
                        estimator.nav_jumps.tolerance_s, int(estimator.nav_vision_enforce),
                        estimator.nav_vision_monitor.hold_s, estimator.nav_vision.tolerance_m,
                        estimator.nav_vision.tolerance_ratio, int(estimator.nav_track_break_restart), l.max_speed,
                        l.max_position_error);
        imu_fd = navbridge::bind_unix(imu_path);
        features_fd = navbridge::bind_unix(feature_path);
        status_fd = navbridge::bind_unix(status_path);
        pub_sock = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port = htons(8800);
        if (pub_sock < 0 || bind(pub_sock, reinterpret_cast<sockaddr *>(&a), sizeof(a)))
            throw std::runtime_error("debug UDP port 8800");
        signal(SIGINT, stop);
        signal(SIGTERM, stop);
        registerPub(pose_path);
        estimator.setParameter();
        navbridge::StreamGuard guards[3];
        uint64_t tracker_session = 0, rejected = 0, last_report = 0;
        uint64_t logged_rejected = 0, last_rejected_log = 0, last_alive_log = 0;
        std::set<uint64_t> retired;
        uint32_t tracker_generation = 0, tracker_resets = 0;
        while (!stop_requested) {
            pollfd fds[4] = {{imu_fd, POLLIN, 0},
                             {features_fd, POLLIN, 0},
                             {status_fd, POLLIN, 0},
                             {pub_sock, POLLIN, 0}};
            if (poll(fds, 4, 50) < 0 && errno != EINTR)
                throw std::runtime_error("sensor poll");
            for (int channel = 0; channel < 3; ++channel)
                if (fds[channel].revents & POLLIN)
                    for (int batch = 0; batch < 64; ++batch) {
                        uint8_t data[navbridge::max_datagram];
                        ssize_t n = navbridge::receive_packet(fds[channel].fd, data, sizeof(data));
                        if (n < 0)
                            break;
                        navbridge::Packet p;
                        std::string why;
                        bool changed = false;
                        const uint64_t now = navbridge::monotonic_ns();
                        const auto expected = channel == 0
                                                  ? navbridge::Kind::Imu
                                                  : (channel == 1 ? navbridge::Kind::Features
                                                                  : navbridge::Kind::TrackerStatus);
                        if (n > ssize_t(sizeof(data)) ||
                            !navbridge::decode(data, size_t(n), p, why) || p.h.kind != expected ||
                            retired.count(p.h.session) ||
                            !guards[channel].accept(p.h, now, uint64_t(l.max_age_s * 1e9), why,
                                                    changed, channel == 2)) {
                            ++rejected;
                            continue;
                        }
                        if (tracker_session == p.h.session &&
                            (p.h.generation < tracker_generation || p.h.resets < tracker_resets)) {
                            ++rejected;
                            continue;
                        }
                        if (tracker_session != p.h.session ||
                            tracker_generation != p.h.generation || tracker_resets != p.h.resets) {
                            if (tracker_session && tracker_session != p.h.session)
                                retired.insert(tracker_session);
                            tracker_session = p.h.session;
                            tracker_generation = p.h.generation;
                            tracker_resets = p.h.resets;
                            navbridge::logf(navbridge::LogLevel::Info, "ipc", "tracker session=%llu generation=%u resets=%u",
                                            static_cast<unsigned long long>(tracker_session),
                                            static_cast<unsigned>(tracker_generation),
                                            static_cast<unsigned>(tracker_resets));
                            auto status = p.h;
                            status.flags = 0;
                            estimator.inputTrackerStatus(status);
                        }
                        if (channel == 0) {
                            const auto &x = p.imu;
                            estimator.inputIMU(p.h.sensor_ns * 1e-9,
                                               Vector3d(x.accel[0], x.accel[1], x.accel[2]),
                                               Vector3d(x.gyro[0], x.gyro[1], x.gyro[2]), p.h);
                        } else if (channel == 1) {
                            map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> frame;
                            for (const auto &fp : p.features.points) {
                                Eigen::Matrix<double, 7, 1> x;
                                x << fp.left[0], fp.left[1], 1, fp.left[2], fp.left[3], fp.left[4],
                                    fp.left[5];
                                frame[int(fp.id)].emplace_back(0, x);
                                // A left-only corner (no stereo depth, e.g. a far scene) has no
                                // camera-1 observation. The estimator handles that case itself:
                                // it adds stereo factors only where one exists.
                                if (!navbridge::has_right(fp))
                                    continue;
                                x << fp.right[0], fp.right[1], 1, fp.right[2], fp.right[3],
                                    fp.right[4], fp.right[5];
                                frame[int(fp.id)].emplace_back(1, x);
                            }
                            estimator.inputFeature(p.h.sensor_ns * 1e-9, frame, p.h,
                                                   p.features.stats);
                        } else
                            estimator.inputTrackerStatus(p.h);
                    }
            if (fds[3].revents & POLLIN) {
                char request[8];
                sockaddr_in client{};
                socklen_t len = sizeof(client);
                if (recvfrom(pub_sock, request, sizeof(request), MSG_DONTWAIT,
                             reinterpret_cast<sockaddr *>(&client), &len) >= 0) {
                    std::lock_guard<std::mutex> lock(pub_address_mutex);
                    pub_addr = client;
                }
            }
            const auto now = navbridge::monotonic_ns();
            if (now - last_report > 1000000000) {
                last_report = now;
                std::cout << "VINS IPC rejected=" << rejected
                          << " tracker_session=" << tracker_session << '\n';
                // Rejected packets are logged when the count moves (at most every 5 s); a liveness line every 30 s.
                if (rejected != logged_rejected && now - last_rejected_log >= 5000000000ULL) {
                    navbridge::logf(navbridge::LogLevel::Warn, "ipc", "rejected %llu IPC packet(s) since last report (total %llu)",
                                    static_cast<unsigned long long>(rejected - logged_rejected),
                                    static_cast<unsigned long long>(rejected));
                    logged_rejected = rejected;
                    last_rejected_log = now;
                }
                if (now - last_alive_log >= 30000000000ULL) {
                    navbridge::logf(navbridge::LogLevel::Info, "main", "alive: rejected=%llu tracker_session=%llu log_dropped=%llu",
                                    static_cast<unsigned long long>(rejected),
                                    static_cast<unsigned long long>(tracker_session),
                                    static_cast<unsigned long long>(navbridge::session_log().dropped()));
                    last_alive_log = now;
                }
            }
        }
        gogogo = false;
        navbridge::logf(navbridge::LogLevel::Info, "main", "stop requested (signal %d); shutting down",
                        static_cast<int>(stop_signal));
    } catch (const std::exception &e) {
        gogogo = false;
        std::cerr << "VINS stopped: " << e.what() << '\n';
        navbridge::logf(navbridge::LogLevel::Error, "main", "VINS stopped: %s", e.what());
        navbridge::session_log().stop("fatal error");
        return 1;
    }
    if (imu_fd >= 0) {
        close(imu_fd);
        unlink(imu_path.c_str());
    }
    if (features_fd >= 0) {
        close(features_fd);
        unlink(feature_path.c_str());
    }
    if (status_fd >= 0) {
        close(status_fd);
        unlink(status_path.c_str());
    }
    if (pub_sock >= 0)
        close(pub_sock);
    navbridge::session_log().stop("normal shutdown");
    return 0;
}
