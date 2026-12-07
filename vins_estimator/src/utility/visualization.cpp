/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "visualization.h"
#include "navbridge/posix.hpp"
#include "navbridge/math.hpp"
#include "navbridge/session_log.hpp"
#include <iostream>
#include <sstream>
#include <locale>
#include <algorithm>
#include <netinet/in.h>
static int pose_socket = -1;
static sockaddr_un pose_address{};
static uint64_t session = 0, sequence = 0, send_errors = 0;
extern int pub_sock;
extern sockaddr_in pub_addr;
extern std::mutex pub_address_mutex;
void registerPub(const std::string &path) {
    pose_socket = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (pose_socket < 0)
        throw std::runtime_error("pose socket");
    pose_address = navbridge::unix_addr(path);
    session = navbridge::new_session();
}
void pubOdometry(const Estimator &e) {
    auto h = e.nav_header;
    auto p = e.nav_pose;
    const auto now = navbridge::monotonic_ns();
    h.kind = navbridge::Kind::Pose;
    h.session = session;
    h.sequence = ++sequence;
    h.generation = e.nav_health.generation;
    h.resets = e.nav_health.resets;
    h.sent_ns = now;
    // Only the current solved capture is a measurement. Status uses no old pose.
    if (!(h.flags & navbridge::PoseValid) || p.state != navbridge::State::Healthy) {
        const auto state = e.nav_health.state;
        const auto stats = e.nav_stats;
        const auto faults = p.faults;
        p = navbridge::Pose{};
        p.state = state;
        p.stats = stats;
        p.faults = faults;
        p.quality = state == navbridge::State::Failed ? -1 : 0;
        h.sensor_ns = 0;
        h.capture_ns = now;
        h.flags &= ~uint32_t(navbridge::PoseValid);
    } else {
        // td maps camera capture to the physical IMU state time in both clocks.
        const int64_t offset = int64_t(e.td * 1e9);
        h.sensor_ns = uint64_t(int64_t(h.sensor_ns) + offset);
        h.capture_ns = uint64_t(int64_t(h.capture_ns) + offset);
        if (h.capture_ns > now ||
            now - h.capture_ns > uint64_t(e.nav_health.limits.max_age_s * 1e9)) {
            h.flags &= ~uint32_t(navbridge::PoseValid);
            p = navbridge::Pose{};
            p.state = navbridge::State::Degraded;
            p.stats = e.nav_stats;
            p.faults = e.nav_pose.faults | navbridge::FaultCaptureTime;
            h.sensor_ns = 0;
            h.capture_ns = now;
        }
    }
    if (!navbridge::send_packet(pose_socket, pose_address, navbridge::encode(h, p)))
        ++send_errors;
    static int previous_state = -1;
    static uint32_t previous_faults = ~uint32_t(0), previous_generation = ~uint32_t(0);
    if (sequence % 100 == 0 || previous_state != int(p.state) ||
        previous_faults != p.faults || previous_generation != h.generation) {
        const double capture_age = e.nav_header.sensor_ns && e.nav_header.capture_ns ?
            (int64_t(now) - int64_t(e.nav_header.capture_ns)) * 1e-9 : -1;
        std::ostringstream nav_line;
        nav_line << "VINS NAV state=" << int(p.state) << " generation=" << h.generation
                  << " quality=" << int(p.quality) << " faults=" << p.faults
                  << " flags=" << h.flags << " resets=" << h.resets
                  << " capture_age_s=" << capture_age
                  << " stereo=" << e.nav_stats.stereo << " tracked=" << e.nav_stats.tracked
                  << " survival=" << e.nav_stats.survival << " image_hz=" << e.nav_stats.image_hz
                  << " imu_gap_s=" << e.nav_stats.imu_gap_s
                  << " solver_ok=" << e.nav_solver_ok << " residual_rms=" << e.nav_residual_rms
                  << " speed_mps=" << navbridge::norm(e.nav_pose.v)
                  << " gyro_radps=" << navbridge::norm(e.nav_pose.omega)
                  << " acc_bias=" << e.Bas[std::min(e.frame_count, WINDOW_SIZE)].norm()
                  << " gyro_bias=" << e.Bgs[std::min(e.frame_count, WINDOW_SIZE)].norm()
                  << " pose_ipc_errors=" << send_errors
                  << " jumps=" << e.nav_jumps.total << " jump_episode=" << e.nav_jumps.in_episode
                  << " vision_known=" << int(e.nav_vision_verdict.known)
                  << " vision_m=" << e.nav_vision_verdict.vision_m
                  << " vision_est_m=" << e.nav_vision_verdict.estimator_m
                  << " vision_diff_m=" << e.nav_vision_verdict.difference_m
                  << " vision_allowed_m=" << e.nav_vision_verdict.allowed_m
                  << " vision_n=" << e.nav_vision_verdict.corners
                  << " vision_frames=" << e.nav_vision_frames
                  << " vision_known_frames=" << e.nav_vision_known_frames
                  << " vision_mismatch_frames=" << e.nav_vision_mismatch_frames
                  << " vision_worst=" << e.nav_vision_worst
                  << " vision_trips=" << e.nav_vision_monitor.trips
                  << " track_breaks=" << e.nav_track_break.count
                  // Is the bias tied to the rest of the window? links used / frame pairs, longest link,
                  // last frame a keyframe (2 = made one by keyframe_max_interval_s), anchor setting,
                  // and the bias as a vector in the IMU frame.
                  << " imu_links=" << e.nav_imu_links_used << "/" << e.nav_imu_links_total
                  << " imu_link_s=" << e.nav_imu_link_max_s
                  << " keyframe=" << (e.nav_keyframe_forced ? 2 : e.nav_keyframe ? 1 : 0)
                  << " bias_anchor=" << e.nav_bias_anchor.sigma
                  << " acc_bias_xyz=" << e.Bas[std::min(e.frame_count, WINDOW_SIZE)].x() << ","
                  << e.Bas[std::min(e.frame_count, WINDOW_SIZE)].y() << ","
                  << e.Bas[std::min(e.frame_count, WINDOW_SIZE)].z();
        // Camera-to-IMU placement as the estimator holds it now (it moves only with estimate_extrinsic: 1).
        // ex_dev_deg = angle between it and the configured one; ex0/ex1 = rows of [R|t] for body_T_cam0/1.
        {
            const int cameras = std::min<int>(NUM_OF_CAM, 2);
            if (cameras > 0 && !RIC.empty()) {
                const Eigen::Matrix3d turned = RIC[0].transpose() * e.ric[0];
                nav_line << " ex_dev_deg=" << Eigen::AngleAxisd(turned).angle() * 180.0 / M_PI;
            }
            std::ostringstream ex;
            ex.imbue(std::locale::classic());
            ex.precision(9);
            for (int c = 0; c < cameras; ++c) {
                ex << " ex" << c << "=";
                for (int r = 0; r < 3; ++r)
                    ex << e.ric[c](r, 0) << "," << e.ric[c](r, 1) << "," << e.ric[c](r, 2) << ","
                       << e.tic[c](r) << (r < 2 ? "," : "");
            }
            nav_line << ex.str();
        }
        std::cout << nav_line.str() << std::endl;
        // Same line, timestamped, in this session's log; anything but Healthy is a warning.
        navbridge::log_line(p.state == navbridge::State::Healthy ? navbridge::LogLevel::Info : navbridge::LogLevel::Warn,
                            "nav", nav_line.str());
        previous_state = int(p.state); previous_faults = p.faults; previous_generation = h.generation;
    }
    // Retained legacy debug-only UDP interface, never used for ExternalNav.
    sockaddr_in client{};
    {
        std::lock_guard<std::mutex> lock(pub_address_mutex);
        client = pub_addr;
    }
    if ((h.flags & navbridge::PoseValid) && client.sin_family == AF_INET) {
        double d[] = {0,      p.p[0], p.p[1], p.p[2], p.q[1], p.q[2],
                      p.q[3], p.q[0], p.v[0], p.v[1], p.v[2]};
        sendto(pub_sock, d, sizeof(d), MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&client),
               sizeof(client));
    }
}
