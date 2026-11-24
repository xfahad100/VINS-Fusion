/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "estimator.h"
#include "../utility/visualization.h"
#include <cstdio>
#include "navbridge/session_log.hpp"
#include "navbridge/solver_diagnostics.hpp"
#include "navbridge/feature_schedule.hpp"

extern std::atomic<bool> gogogo;

Estimator::Estimator() : f_manager{Rs} {
    ROS_INFO("init begins");
    initThreadFlag = false;
    clearState(navbridge::ResetStartup);
}

Estimator::~Estimator() {
    if (processThread.joinable()) {
        gogogo = false;
        processThread.join();
        printf("process thread finished\n");
    }
    nav_constructed = false;
    clearState(navbridge::ResetShutdown);
}

navbridge::ResetSnapshot Estimator::resetSnapshot(bool initialized) const {
    navbridge::ResetSnapshot s;
    s.host_ns = navbridge::monotonic_ns();
    s.state = nav_health.state; s.generation = nav_health.generation; s.resets = nav_health.resets;
    s.quality = nav_pose.quality; s.faults = nav_pose.faults; s.flags = nav_header.flags;
    s.sensor_flags = nav_sensor_flags; s.tracker_session = nav_tracker_session;
    s.tracker_status_ns = nav_tracker_status_host;
    s.tracker_generation = nav_tracker_generation; s.tracker_resets = nav_tracker_resets;
    s.image_sensor_s = nav_last_feature_t; s.imu_sensor_s = nav_last_imu_t;
    s.image_capture_ns = nav_last_feature_host; s.imu_capture_ns = nav_last_imu_host;
    s.solved_sensor_ns = nav_header.sensor_ns; s.solved_capture_ns = nav_header.capture_ns;
    s.imu_gap_s = nav_imu_gap; s.last_observation = nav_stats; s.limits = nav_health.limits;
    s.solver_ok = nav_solver_ok; s.residual_rms = nav_residual_rms;
    s.imu_queue = accBuf.size(); s.feature_queue = featureBuf.size();
    s.active_tracks = f_manager.feature.size();
    if (initialized) {
        s.first_imu_pose = initFirstPoseFlag;
        s.solver_phase = int(solver_flag);
        s.metrics_valid = first_imu;
        const int i = std::max(0, std::min(frame_count, WINDOW_SIZE));
        s.speed_mps = Vs[i].norm(); s.acc_bias = Bas[i].norm(); s.gyro_bias = Bgs[i].norm();
        s.gyro_radps = first_imu ? (gyr_0-Bgs[i]).norm() : 0;
        s.numeric_valid = true; s.rotation_valid = true;
        for (int j = 0; j <= i; ++j) {
            s.numeric_valid = s.numeric_valid && Rs[j].allFinite() && Ps[j].allFinite() &&
                Vs[j].allFinite() && Bas[j].allFinite() && Bgs[j].allFinite();
            s.rotation_valid = s.rotation_valid && Rs[j].allFinite() &&
                std::abs(Rs[j].determinant()-1) < .02 &&
                (Rs[j].transpose()*Rs[j]-Matrix3d::Identity()).norm() < .02;
        }
    }
    return s;
}

void Estimator::clearState(uint32_t reason, navbridge::ResetRequest request) {
    std::lock_guard<std::mutex> lock(mBuf);
    // Preserve requests that arrived after the processing thread consumed its
    // Boolean latch. The existing reset still clears these same input queues.
    request.merge(nav_pending_reset);
    navbridge::ResetTrigger trigger;
    trigger.host_ns = navbridge::monotonic_ns(); trigger.tracker_session = nav_tracker_session;
    request.note(reason, trigger);
    if (!request.reasons) request.note(navbridge::ResetUnspecified, trigger);
    const bool actual_reset = nav_constructed;
    const auto before = resetSnapshot(nav_constructed || reason == navbridge::ResetShutdown);
    auto planned = before;
    if (actual_reset) { planned.state = navbridge::State::Reinitializing; ++planned.generation; ++planned.resets; }
    const uint64_t reset_id = ++nav_clear_sequence;
    const auto first_line = navbridge::reset_event("before", reset_id, getpid(), actual_reset, request, before, planned, before);
    std::fprintf(stderr, "%s\n", first_line.c_str()); std::fflush(stderr);
    navbridge::log_line(actual_reset ? navbridge::LogLevel::Warn : navbridge::LogLevel::Info, "reset", first_line);
    if (nav_constructed)
        nav_health.reset();
    nav_constructed = true;
    nav_pose = navbridge::Pose{};
    nav_header = navbridge::Header{};
    nav_have_previous = false;
    nav_solver_ok = false;
    nav_stereo_grace.reset();
    nav_stereo_grace_active = false;
    nav_received = 0;
    nav_jumps.reset();
    nav_vision.reset();
    nav_vision_monitor.reset();
    nav_vision_verdict = navbridge::VisionVerdict{};
    nav_track_break.reset();
    nav_vision_points.clear();
    nav_track_break_now = false;
    nav_imu_links_used = nav_imu_links_total = 0;
    nav_imu_link_max_s = 0;
    nav_keyframe = nav_keyframe_forced = false;
    nav_reset_requested = false;
    nav_pending_reset = navbridge::ResetRequest{};
    nav_last_imu_t = nav_last_feature_t = nav_imu_gap = 0;
    nav_last_imu_host = nav_last_feature_host = 0;
    for (int i = 0; i <= WINDOW_SIZE; ++i)
        Headers[i] = 0;
    while (!accBuf.empty())
        accBuf.pop();
    while (!gyrBuf.empty())
        gyrBuf.pop();
    while (!featureBuf.empty())
        featureBuf.pop_front();

    prevTime = -1;
    curTime = 0;
    openExEstimation = 0;
    initP = Eigen::Vector3d(0, 0, 0);
    initR = Eigen::Matrix3d::Identity();
    inputImageCnt = 0;
    initFirstPoseFlag = false;

    for (int i = 0; i < WINDOW_SIZE + 1; i++) {
        Rs[i].setIdentity();
        Ps[i].setZero();
        Vs[i].setZero();
        Bas[i].setZero();
        Bgs[i].setZero();
        dt_buf[i].clear();
        linear_acceleration_buf[i].clear();
        angular_velocity_buf[i].clear();

        if (pre_integrations[i] != nullptr) {
            delete pre_integrations[i];
        }
        pre_integrations[i] = nullptr;
    }

    for (int i = 0; i < NUM_OF_CAM; i++) {
        tic[i] = Vector3d::Zero();
        ric[i] = Matrix3d::Identity();
    }

    first_imu = false, sum_of_back = 0;
    sum_of_front = 0;
    frame_count = 0;
    solver_flag = INITIAL;
    initial_timestamp = 0;
    for (auto &item : all_image_frame)
        delete item.second.pre_integration;
    all_image_frame.clear();

    if (tmp_pre_integration != nullptr)
        delete tmp_pre_integration;
    if (last_marginalization_info != nullptr)
        delete last_marginalization_info;

    tmp_pre_integration = nullptr;
    last_marginalization_info = nullptr;
    last_marginalization_parameter_blocks.clear();

    f_manager.clearState();

    failure_occur = 0;

    const auto after = resetSnapshot(true);
    const auto last_line = navbridge::reset_event("after", reset_id, getpid(), actual_reset, request, before, after, after);
    std::fprintf(stderr, "%s\n", last_line.c_str()); std::fflush(stderr);
    navbridge::log_line(actual_reset ? navbridge::LogLevel::Warn : navbridge::LogLevel::Info, "reset", last_line);
    // mProcess.unlock();
}

void Estimator::setParameter() {
    // mProcess.lock();
    for (int i = 0; i < NUM_OF_CAM; i++) {
        tic[i] = TIC[i];
        ric[i] = RIC[i];
        cout << " exitrinsic cam " << i << endl << ric[i] << endl << tic[i].transpose() << endl;
    }
    f_manager.setRic(ric);
    ProjectionTwoFrameOneCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    ProjectionTwoFrameTwoCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    ProjectionOneFrameTwoCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    td = TD;
    g = G;
    cout << "set g " << g.transpose() << endl;

    std::cout << "MULTIPLE_THREAD is " << MULTIPLE_THREAD << '\n';
    if (MULTIPLE_THREAD && !initThreadFlag) {
        initThreadFlag = true;
        processThread = std::thread(&Estimator::processMeasurements, this);
    }
    // mProcess.unlock();
}

void Estimator::changeSensorType(int use_imu, int use_stereo) {
    bool restart = false;
    // mProcess.lock();
    if (!use_imu && !use_stereo)
        printf("at least use two sensors! \n");
    else {
        if (USE_IMU != use_imu) {
            USE_IMU = use_imu;
            if (USE_IMU) {
                // reuse imu; restart system
                restart = true;
            } else {
                if (last_marginalization_info != nullptr)
                    delete last_marginalization_info;

                tmp_pre_integration = nullptr;
                last_marginalization_info = nullptr;
                last_marginalization_parameter_blocks.clear();
            }
        }

        STEREO = use_stereo;
        printf("use imu %d use stereo %d\n", USE_IMU, STEREO);
    }
    // mProcess.unlock();
    if (restart) {
        clearState(navbridge::ResetSensorChange);
        setParameter();
    }
}

void Estimator::inputImage(double t, const cv::Mat &_img, const cv::Mat &_img1) {}

void Estimator::inputTrackerStatus(const navbridge::Header &h) {
    std::lock_guard<std::mutex> lock(mBuf);
    if (nav_tracker_session &&
        (nav_tracker_session != h.session || nav_tracker_generation != h.generation ||
         nav_tracker_resets != h.resets)) {
        nav_reset_requested = true;
        const uint32_t reason = (nav_tracker_session != h.session ? navbridge::ResetTrackerSession : 0) |
            (nav_tracker_generation != h.generation ? navbridge::ResetTrackerGeneration : 0) |
            (nav_tracker_resets != h.resets ? navbridge::ResetTrackerCounter : 0);
        navbridge::ResetTrigger trigger;
        trigger.host_ns = navbridge::monotonic_ns(); trigger.capture_ns = h.capture_ns;
        trigger.previous_tracker_session = nav_tracker_session; trigger.tracker_session = h.session;
        nav_pending_reset.note(reason, trigger);
    }
    nav_tracker_session = h.session;
    nav_tracker_generation = h.generation;
    nav_tracker_resets = h.resets;
    nav_tracker_status_host = h.sent_ns;
    nav_sensor_flags = h.flags;
}

void Estimator::inputIMU(double t, const Vector3d &a, const Vector3d &w,
                         const navbridge::Header &h) {
    {
        std::lock_guard<std::mutex> lock(mBuf);
        if (!std::isfinite(t) || !a.allFinite() || !w.allFinite() || t <= nav_last_imu_t) {
            nav_reset_requested = true;
            navbridge::ResetTrigger trigger;
            trigger.host_ns = navbridge::monotonic_ns(); trigger.capture_ns = h.capture_ns;
            trigger.sensor_s = t; trigger.interval_s = t-nav_last_imu_t; trigger.tracker_session = h.session;
            nav_pending_reset.note((!std::isfinite(t) || !a.allFinite() || !w.allFinite() ? navbridge::ResetImuInvalid : 0) |
                (t <= nav_last_imu_t ? navbridge::ResetImuTime : 0), trigger);
            return;
        }
        nav_imu_gap = nav_last_imu_t ? t - nav_last_imu_t : 0;
        if (nav_imu_gap > nav_health.limits.max_imu_gap_s) {
            nav_reset_requested = true;
            navbridge::ResetTrigger trigger;
            trigger.host_ns = navbridge::monotonic_ns(); trigger.capture_ns = h.capture_ns;
            trigger.sensor_s = t; trigger.interval_s = nav_imu_gap; trigger.tracker_session = h.session;
            nav_pending_reset.note(navbridge::ResetImuGap, trigger);
        }
        if (accBuf.size() >= 800) {
            nav_reset_requested = true;
            navbridge::ResetTrigger trigger;
            trigger.host_ns = navbridge::monotonic_ns(); trigger.capture_ns = h.capture_ns;
            trigger.sensor_s = t; trigger.tracker_session = h.session;
            nav_pending_reset.note(navbridge::ResetImuQueue, trigger);
            return;
        }
        nav_last_imu_t = t;
        nav_last_imu_host = h.capture_ns;
        accBuf.emplace(t, a);
        gyrBuf.emplace(t, w);
    }
    // Fast prediction was not published in this fork. Keep solver/prediction state
    // on the processing thread, eliminating its race with nonlinear optimization.
}

void Estimator::inputFeature(double t,
                             const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &f,
                             const navbridge::Header &h, const navbridge::Stats &stats) {
    {
        std::lock_guard<std::mutex> lock(mBuf);
        if (!std::isfinite(t) || t <= nav_last_feature_t) {
            nav_reset_requested = true;
            navbridge::ResetTrigger trigger;
            trigger.host_ns = navbridge::monotonic_ns(); trigger.capture_ns = h.capture_ns;
            trigger.sensor_s = t; trigger.interval_s = t-nav_last_feature_t; trigger.tracker_session = h.session;
            nav_pending_reset.note((!std::isfinite(t) ? navbridge::ResetImageInvalid : 0) |
                (t <= nav_last_feature_t ? navbridge::ResetImageTime : 0), trigger);
            return;
        }
        if (featureBuf.size() >= 8) {
            nav_reset_requested = true;
            navbridge::ResetTrigger trigger;
            trigger.host_ns = navbridge::monotonic_ns(); trigger.capture_ns = h.capture_ns;
            trigger.sensor_s = t; trigger.tracker_session = h.session;
            nav_pending_reset.note(navbridge::ResetImageQueue, trigger);
            return;
        }
        nav_last_feature_t = t;
        nav_last_feature_host = h.capture_ns;
        featureBuf.push_back({t, f, h, stats, navbridge::monotonic_ns()});
    }
    if (!MULTIPLE_THREAD)
        processMeasurements();
}

bool Estimator::getIMUInterval(double t0, double t1, vector<pair<double, Eigen::Vector3d>> &a,
                               vector<pair<double, Eigen::Vector3d>> &w) {
    // Caller holds mBuf. Retain the first sample at/after the interval endpoint.
    if (accBuf.empty() || gyrBuf.size() != accBuf.size() || t1 > accBuf.back().first || t1 <= t0)
        return false;
    while (accBuf.size() > 1 && accBuf.front().first <= t0) {
        accBuf.pop();
        gyrBuf.pop();
    }
    while (accBuf.size() > 1 && accBuf.front().first < t1) {
        a.push_back(accBuf.front());
        w.push_back(gyrBuf.front());
        accBuf.pop();
        gyrBuf.pop();
    }
    if (accBuf.empty())
        return false;
    a.push_back(accBuf.front());
    w.push_back(gyrBuf.front());
    return true;
}

bool Estimator::IMUAvailable(double t) {
    std::lock_guard<std::mutex> lock(mBuf);
    return !accBuf.empty() && t <= accBuf.back().first;
}

void Estimator::processMeasurements() {
    uint64_t last_status = 0, last_pipeline_report = 0, coalesced_frames = 0;
    while (gogogo) {
        FeatureMeasurement feature;
        vector<pair<double, Eigen::Vector3d>> a, w;
        bool have = false, reset = false, sensors = false;
        navbridge::ResetRequest reset_request;
        double imu_gap = 0;
        uint64_t now = 0;
        {
            std::lock_guard<std::mutex> lock(mBuf);
            now = navbridge::monotonic_ns();
            reset = nav_reset_requested;
            nav_reset_requested = false;
            reset_request = nav_pending_reset;
            nav_pending_reset = navbridge::ResetRequest{};
            imu_gap = nav_imu_gap;
            sensors = navbridge::timestamp_recent(now, nav_last_imu_host,
                          uint64_t(nav_health.limits.max_imu_gap_s * 2e9)) &&
                      navbridge::timestamp_recent(now, nav_last_feature_host,
                          uint64_t(nav_health.limits.max_age_s * 1e9)) &&
                      navbridge::timestamp_recent(now, nav_tracker_status_host, 300000000) &&
                      (nav_sensor_flags & (navbridge::CameraOK | navbridge::ImuOK)) ==
                          (navbridge::CameraOK | navbridge::ImuOK);
            if (!reset && !featureBuf.empty()) {
                // Prefer the newest eligible frame when processing falls behind.
                // Never skip IMU: getIMUInterval below still integrates from the
                // last processed time through the chosen frame's endpoint.
                size_t selected = 0;
                if (solver_flag == NON_LINEAR && prevTime >= 0 && nav_header.sensor_ns) {
                    for (size_t i = 1; i < featureBuf.size(); ++i) {
                        const auto &candidate = featureBuf[i];
                        if (navbridge::select_recent_feature(candidate.header, nav_header, now,
                                uint64_t(nav_health.limits.max_age_s*1e9),
                                uint64_t(nav_health.limits.max_feature_gap_s*1e9),
                                !USE_IMU || (!accBuf.empty() && accBuf.back().first >= candidate.t+td)))
                            selected = i;
                    }
                }
                for (size_t i = 0; i < selected; ++i) { featureBuf.pop_front(); ++coalesced_frames; }
                const auto &f = featureBuf.front();
                if (f.header.capture_ns > now ||
                    now - f.header.capture_ns > uint64_t(nav_health.limits.max_age_s * 1e9)) {
                    if (solver_flag == NON_LINEAR) {
                        navbridge::ResetTrigger trigger;
                        trigger.host_ns = now; trigger.capture_ns = f.header.capture_ns;
                        trigger.sensor_s = f.t; trigger.tracker_session = f.header.session;
                        reset_request.note(f.header.capture_ns > now ? navbridge::ResetImageFuture : navbridge::ResetImageStale, trigger);
                    }
                    featureBuf.pop_front();
                    reset = solver_flag == NON_LINEAR;
                } else if (!USE_IMU || (!accBuf.empty() && accBuf.back().first >= f.t + td)) {
                    feature = f;
                    featureBuf.pop_front();
                    curTime = feature.t + td;
                    if (prevTime < 0 && !accBuf.empty())
                        prevTime = std::min(curTime, accBuf.front().first);
                    have = !USE_IMU || getIMUInterval(prevTime, curTime, a, w);
                }
            }
        }
        if (reset) {
            clearState(0, reset_request);
            setParameter();
            ROS_WARN("VINS estimator reset; OS is still running\n");
            pubOdometry(*this);
        } else if (have) {
            nav_header = feature.header;
            nav_stats = feature.stats;
            nav_received = uint32_t(feature.features.size());
            nav_stats.imu_gap_s = std::max(nav_stats.imu_gap_s, imu_gap);
            bool interval_ok = true;
            navbridge::ResetTrigger integration_trigger;
            integration_trigger.host_ns = navbridge::monotonic_ns();
            integration_trigger.capture_ns = feature.header.capture_ns;
            integration_trigger.sensor_s = feature.t; integration_trigger.tracker_session = feature.header.session;
            if (USE_IMU) {
                if (a.empty())
                    interval_ok = false;
                else {
                    if (!initFirstPoseFlag)
                        initFirstIMUPose(a);
                    double previous = prevTime;
                    for (size_t i = 0; i < a.size(); ++i) {
                        const double end = std::min(curTime, a[i].first), dt = end - previous;
                        if (dt < 0 || !std::isfinite(dt) || dt > nav_health.limits.max_imu_gap_s) {
                            interval_ok = false;
                            integration_trigger.sensor_s = a[i].first;
                            integration_trigger.interval_s = dt;
                            break;
                        }
                        if (dt > 0)
                            processIMU(end, dt, a[i].second, w[i].second);
                        previous = end;
                    }
                }
            }
            if (!interval_ok) {
                navbridge::ResetRequest request;
                request.note(navbridge::ResetIntegration, integration_trigger);
                clearState(0, request);
                setParameter();
            } else {
                const auto generation = nav_health.generation;
                noteVisionFrame(feature.features, feature.stats.tracked);
                processImage(feature.features, feature.t);
                if (generation == nav_health.generation) {
                    prevTime = curTime;
                    captureNavOutput();
                }
            }
            pubOdometry(*this);
            last_status = navbridge::monotonic_ns();
            if (last_status-last_pipeline_report >= 1000000000ULL) {
                last_pipeline_report = last_status;
                // Same text to stderr (journald, unchanged) and to this session's log file.
                char pipeline_line[256];
                std::snprintf(pipeline_line, sizeof(pipeline_line),
                    "VINS_PIPELINE sensor_ns=%llu coalesced=%llu enqueue_age_ms=%.3f queue_wait_ms=%.3f processing_ms=%.3f end_age_ms=%.3f",
                    (unsigned long long)feature.header.sensor_ns, (unsigned long long)coalesced_frames,
                    (int64_t(feature.enqueued_ns)-int64_t(feature.header.capture_ns))*1e-6,
                    (int64_t(now)-int64_t(feature.enqueued_ns))*1e-6,
                    (int64_t(last_status)-int64_t(now))*1e-6,
                    (int64_t(last_status)-int64_t(feature.header.capture_ns))*1e-6);
                std::fprintf(stderr, "%s\n", pipeline_line);
                navbridge::log_line(navbridge::LogLevel::Info, "pipeline", pipeline_line);
            }
        } else if (now - last_status > 100000000) {
            last_status = now;
            const bool capture_recent = nav_header.sensor_ns &&
                navbridge::timestamp_recent(now, nav_header.capture_ns,
                    uint64_t(nav_health.limits.max_age_s * 1e9));
            const auto action = nav_health.check_idle(now * 1e-9, sensors,
                                                      solver_flag == NON_LINEAR, capture_recent);
            if (action != navbridge::HealthMachine::IdleAction::None) {
                nav_pose.state = nav_health.state;
                nav_pose.quality = nav_pose.state == navbridge::State::Failed ? -1 : 0;
                nav_pose.faults |= (!sensors ? navbridge::FaultSensorTime : 0) |
                                   (!capture_recent ? navbridge::FaultCaptureTime : 0);
                nav_header.flags &= ~uint32_t(navbridge::PoseValid);
                pubOdometry(*this);
                if (action == navbridge::HealthMachine::IdleAction::Reset) {
                    clearState(navbridge::ResetIdleHealth);
                    setParameter();
                }
            }
        }
        if (!MULTIPLE_THREAD)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// The corners with stereo depth of the frame about to be solved, as 3-D points in the left
// camera frame, for the check in captureNavOutput (navbridge/vision_motion.hpp). The tracker
// sends rectified, normalized coordinates, so depth = baseline / (left x - right x).
void Estimator::noteVisionFrame(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &features,
                                uint32_t tracked) {
    nav_vision_points.clear();
    const double baseline = (tic[1] - tic[0]).norm();
    for (const auto &kv : features) {
        const auto &seen = kv.second;
        if (seen.size() < 2 || seen[0].first != 0 || seen[1].first != 1)
            continue; // a left-only corner has no depth
        navbridge::StereoPoint point;
        if (navbridge::stereo_point(uint32_t(kv.first), seen[0].second(0), seen[0].second(1), seen[1].second(0),
                                    baseline, point))
            nav_vision_points.push_back(point);
    }
    nav_track_break_now = nav_track_break.update(tracked);
}

void Estimator::captureNavOutput() {
    const int i = std::min(frame_count, WINDOW_SIZE);
    const Eigen::Quaterniond q(Rs[i]);
    nav_pose = navbridge::Pose{};
    nav_pose.q = {{q.w(), q.x(), q.y(), q.z()}};
    nav_pose.p = {{Ps[i].x(), Ps[i].y(), Ps[i].z()}};
    nav_pose.v = {{Vs[i].x(), Vs[i].y(), Vs[i].z()}};
    const Eigen::Vector3d omega = gyr_0 - Bgs[i];
    nav_pose.omega = {{omega.x(), omega.y(), omega.z()}};
    const uint64_t now = navbridge::monotonic_ns();
    const bool finite = Rs[i].allFinite() && Ps[i].allFinite() && Vs[i].allFinite() &&
                        omega.allFinite() && Bas[i].allFinite() && Bgs[i].allFinite() &&
                        std::abs(Rs[i].determinant() - 1) < 0.02 &&
                        (Rs[i].transpose() * Rs[i] - Matrix3d::Identity()).norm() < 0.02;
    // Corners with stereo depth may be scarce for a limited time (far scene); see stereo_grace.hpp.
    const bool stereo_ok = nav_stereo_grace.ok(now * 1e-9, int(nav_stats.stereo), nav_health.limits.min_stereo,
                                               nav_health.state == navbridge::State::Healthy,
                                               int(nav_received) >= nav_health.limits.min_features);
    const bool grace_active = stereo_ok && int(nav_stats.stereo) < nav_health.limits.min_stereo;
    if (grace_active != nav_stereo_grace_active) {
        nav_stereo_grace_active = grace_active;
        if (grace_active)
            navbridge::logf(navbridge::LogLevel::Warn, "health",
                            "depth corners below min_stereo (stereo=%u received=%u tracked=%u min_stereo=%d): running on "
                            "left-only corners, tolerated for %.1f s",
                            unsigned(nav_stats.stereo), unsigned(nav_received), unsigned(nav_stats.tracked),
                            nav_health.limits.min_stereo, nav_stereo_grace.grace_s);
        else if (stereo_ok)
            navbridge::logf(navbridge::LogLevel::Info, "health", "depth corners back above min_stereo (stereo=%u received=%u)",
                            unsigned(nav_stats.stereo), unsigned(nav_received));
        else
            navbridge::logf(navbridge::LogLevel::Warn, "health",
                            "depth corners below min_stereo and no allowance left (stereo=%u received=%u tracked=%u)",
                            unsigned(nav_stats.stereo), unsigned(nav_received), unsigned(nav_stats.tracked));
    }
    bool good = finite && nav_solver_ok && nav_residual_rms < nav_health.limits.max_residual_rms &&
                int(nav_stats.tracked) >= nav_health.limits.min_features &&
                stereo_ok &&
                nav_stats.survival >= nav_health.limits.min_survival &&
                nav_stats.imu_gap_s <= nav_health.limits.max_imu_gap_s &&
                nav_stats.image_hz >= 1 / nav_health.limits.max_feature_gap_s &&
                Vs[i].norm() <= nav_health.limits.max_speed &&
                omega.norm() <= nav_health.limits.max_gyro &&
                Bas[i].norm() <= nav_health.limits.max_acc_bias &&
                Bgs[i].norm() <= nav_health.limits.max_gyro_bias;
    bool discontinuity = false;
    if (nav_have_previous && finite && solver_flag == NON_LINEAR) {
        const int64_t delta_ns = int64_t(nav_header.sensor_ns) - int64_t(nav_previous_header.sensor_ns);
        const double dt = delta_ns * 1e-9;
        // Match the scheduler's integer boundary exactly; 150 ms must not fail
        // solely because binary floating conversion rounds it slightly upward.
        if (delta_ns <= 0 || uint64_t(delta_ns) > uint64_t(nav_health.limits.max_feature_gap_s * 1e9))
            good = false;
        else
            discontinuity =
                navbridge::norm(navbridge::sub(
                    navbridge::sub(nav_pose.p, nav_previous_pose.p),
                    navbridge::scale(navbridge::add(nav_pose.v, nav_previous_pose.v), dt / 2))) >
                    nav_health.limits.max_position_error ||
                navbridge::norm(navbridge::sub(nav_pose.v, nav_previous_pose.v)) / dt >
                    nav_health.limits.max_accel ||
                navbridge::angle(nav_pose.q, nav_previous_pose.q) >
                    nav_health.limits.max_attitude_step;
    }
    const bool capture_recent = navbridge::timestamp_recent(now, nav_header.capture_ns,
        uint64_t(nav_health.limits.max_age_s * 1e9));
    const bool sensors =
        (nav_header.flags & (navbridge::CameraOK | navbridge::ImuOK | navbridge::ClockOK)) ==
            (navbridge::CameraOK | navbridge::ImuOK | navbridge::ClockOK) &&
        capture_recent;
    // A jumped pose is never published (good is false below). Whether it also resets the
    // estimator is decided by nav_jumps: at once with pose_jump_tolerance_s = 0 (as before),
    // otherwise only when jumps keep coming for that long.
    const bool jump_reset = nav_jumps.update(now * 1e-9, discontinuity);
    if (discontinuity && !jump_reset && nav_jumps.in_episode == 1)
        navbridge::logf(navbridge::LogLevel::Warn, "health",
                        "pose jump held back, estimator keeps running (reset if jumps go on for %.1f s)",
                        nav_jumps.tolerance_s);
    // The estimator's movement over the last half second against the movement measured from the
    // stereo picture alone. It always reports; it resets only with vision_check_enforce = true.
    bool vision_reset = false;
    nav_vision_verdict = navbridge::VisionVerdict{};
    if (finite && solver_flag == NON_LINEAR) {
        const Eigen::Vector3d camera = Ps[i] + Rs[i] * tic[0];
        const Eigen::Matrix3d camera_r = Rs[i] * ric[0];
        const double camera_p[3] = {camera.x(), camera.y(), camera.z()};
        const double camera_rot[9] = {camera_r(0, 0), camera_r(0, 1), camera_r(0, 2), camera_r(1, 0), camera_r(1, 1),
                                      camera_r(1, 2), camera_r(2, 0), camera_r(2, 1), camera_r(2, 2)};
        const double frame_s = nav_header.sensor_ns * 1e-9;
        nav_vision_verdict = nav_vision.update(frame_s, nav_vision_points, camera_p, camera_rot);
        nav_vision_known_frames += nav_vision_verdict.known ? 1 : 0;
        nav_vision_mismatch_frames += nav_vision_verdict.mismatch ? 1 : 0;
        if (nav_vision_verdict.known && nav_vision_verdict.allowed_m > 0)
            nav_vision_worst_block = std::max(nav_vision_worst_block,
                                              nav_vision_verdict.difference_m / nav_vision_verdict.allowed_m);
        if (++nav_vision_frames % 100 == 0) {
            nav_vision_worst = nav_vision_worst_block;
            nav_vision_worst_block = 0;
        }
        if (nav_vision_monitor.update(frame_s, nav_vision_verdict.known, nav_vision_verdict.mismatch)) {
            vision_reset = nav_vision_enforce;
            navbridge::logf(navbridge::LogLevel::Warn, "health",
                            "vision check: estimator moved %.2f m, the stereo picture says %.2f m (difference %.2f m, "
                            "allowed %.2f m) over %.2f s with %d corners, for %.1f s: %s",
                            nav_vision_verdict.estimator_m, nav_vision_verdict.vision_m,
                            nav_vision_verdict.difference_m, nav_vision_verdict.allowed_m, nav_vision_verdict.span_s,
                            nav_vision_verdict.corners, nav_vision_monitor.held_s(),
                            nav_vision_enforce ? "estimator reset" : "reported only (vision_check_enforce = false)");
        }
    }
    const bool break_now = nav_track_break_now && solver_flag == NON_LINEAR;
    nav_track_break_now = false;
    if (break_now)
        navbridge::logf(navbridge::LogLevel::Warn, "health",
                        "tracker lost most of its corners in one frame (now %u): %s", unsigned(nav_stats.tracked),
                        nav_track_break_restart ? "estimator reset" : "reported only (tracking_break_restart = false)");
    const bool break_reset = break_now && nav_track_break_restart;
    const bool failed = nav_health.update(now * 1e-9, sensors, solver_flag == NON_LINEAR,
                                          good && !discontinuity,
                                          !finite || jump_reset || vision_reset || break_reset);
    nav_pose.state = nav_health.state;
    nav_pose.stats = nav_stats;
    nav_pose.faults = (!sensors ? 1 : 0) | (!good ? 2 : 0) | (!finite ? 4 : 0) |
                      (discontinuity ? 8 : 0) | (!nav_solver_ok ? 16 : 0) |
                      (!capture_recent ? navbridge::FaultCaptureTime : 0);
    if (finite && solver_flag == NON_LINEAR) {
        nav_previous_pose = nav_pose;
        nav_previous_header = nav_header;
        nav_have_previous = true;
    }
    if (nav_pose.state == navbridge::State::Healthy) {
        nav_header.flags |= navbridge::PoseValid;
        nav_pose.quality = int8_t(
            std::max(1, std::min(100, int(50 + 50 * std::min(1.0, double(nav_stats.stereo) / 40) *
                                                   nav_stats.survival))));
    } else {
        nav_header.flags &= ~uint32_t(navbridge::PoseValid);
        nav_pose.quality = failed ? -1 : 0;
    }
    if (failed) {
        pubOdometry(*this);
        clearState(navbridge::ResetPoseHealth |
            (!finite ? navbridge::ResetPoseNumeric : 0) |
            (discontinuity ? navbridge::ResetPoseJump : 0) |
            (vision_reset ? navbridge::ResetVisionMismatch : 0) |
            (break_reset ? navbridge::ResetTrackingBreak : 0));
        setParameter();
    }
}

void Estimator::initFirstIMUPose(vector<pair<double, Eigen::Vector3d>> &accVector) {
    printf("init first imu pose\n");
    if (accVector.empty())
        return;
    initFirstPoseFlag = true;
    // return;
    Eigen::Vector3d averAcc(0, 0, 0);
    int n = (int)accVector.size();
    for(size_t i = 0; i < accVector.size(); i++)
    {
        averAcc = averAcc + accVector[i].second;
    }
    averAcc = averAcc / n;
    printf("averge acc %f %f %f\n", averAcc.x(), averAcc.y(), averAcc.z());
    Matrix3d R0 = Utility::g2R(averAcc);
    double yaw = Utility::R2ypr(R0).x();
    R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
    Rs[0] = R0;
    cout << "init R0 " << endl << Rs[0] << endl;
    //Vs[0] = Vector3d(5, 0, 0);
}

void Estimator::initFirstPose(Eigen::Vector3d p, Eigen::Matrix3d r)
{
    Ps[0] = p;
    Rs[0] = r;
    initP = p;
    initR = r;
}


void Estimator::processIMU(double t, double dt, const Vector3d &linear_acceleration, const Vector3d &angular_velocity)
{
    if(!std::isfinite(dt)||dt<=0||dt>nav_health.limits.max_imu_gap_s)return;
    if (!first_imu)
    {
        first_imu = true;
        acc_0 = linear_acceleration;
        gyr_0 = angular_velocity;
    }

    if (!pre_integrations[frame_count])
    {
        pre_integrations[frame_count] = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};
    }
    if (frame_count != 0)
    {
        pre_integrations[frame_count]->push_back(dt, linear_acceleration, angular_velocity);
        //if(solver_flag != NON_LINEAR)
            tmp_pre_integration->push_back(dt, linear_acceleration, angular_velocity);

        dt_buf[frame_count].push_back(dt);
        linear_acceleration_buf[frame_count].push_back(linear_acceleration);
        angular_velocity_buf[frame_count].push_back(angular_velocity);

        int j = frame_count;         
        Vector3d un_acc_0 = Rs[j] * (acc_0 - Bas[j]) - g;
        Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - Bgs[j];
        Rs[j] *= Utility::deltaQ(un_gyr * dt).toRotationMatrix();
        Vector3d un_acc_1 = Rs[j] * (linear_acceleration - Bas[j]) - g;
        Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
        Ps[j] += dt * Vs[j] + 0.5 * dt * dt * un_acc;
        Vs[j] += dt * un_acc;
    }
    acc_0 = linear_acceleration;
    gyr_0 = angular_velocity; 
}

void Estimator::processImage(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image, const double header)
{
    ROS_DEBUG("new image coming ------------------------------------------");
    ROS_DEBUG("Adding feature points %lu", image.size());
    if (f_manager.addFeatureCheckParallax(frame_count, image, td))
    {
        marginalization_flag = MARGIN_OLD;
        //printf("keyframe\n");
    }
    else
    {
        marginalization_flag = MARGIN_SECOND_NEW;
        //printf("non-keyframe\n");
    }
    // Standstill keyframes (keyframe_max_interval_s, off at 0): without parallax the newest frame's IMU
    // samples are merged into the link before it, which is left out of the solve once it is over 10 s.
    // Make this frame a keyframe instead as soon as that merged link would pass the limit.
    nav_keyframe_forced = false;
    if (USE_IMU && marginalization_flag == MARGIN_SECOND_NEW && solver_flag == NON_LINEAR &&
        frame_count == WINDOW_SIZE && pre_integrations[WINDOW_SIZE - 1] && pre_integrations[WINDOW_SIZE] &&
        navbridge::keyframe_due(pre_integrations[WINDOW_SIZE - 1]->sum_dt, pre_integrations[WINDOW_SIZE]->sum_dt,
                                nav_keyframe_max_interval_s))
    {
        marginalization_flag = MARGIN_OLD;
        nav_keyframe_forced = true;
    }
    nav_keyframe = marginalization_flag == MARGIN_OLD;

    ROS_DEBUG("%s", marginalization_flag ? "Non-keyframe" : "Keyframe");
    ROS_DEBUG("Solving %d", frame_count);
    ROS_DEBUG("number of feature: %d", f_manager.getFeatureCount());
    Headers[frame_count] = header;

    ImageFrame imageframe(image, header);
    imageframe.pre_integration = tmp_pre_integration;
    all_image_frame.insert(make_pair(header, imageframe));
    tmp_pre_integration = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};

    if(ESTIMATE_EXTRINSIC == 2)
    {
        ROS_INFO("calibrating extrinsic param, rotation movement is needed");
        if (frame_count != 0)
        {
            vector<pair<Vector3d, Vector3d>> corres = f_manager.getCorresponding(frame_count - 1, frame_count);
            Matrix3d calib_ric;
            if (initial_ex_rotation.CalibrationExRotation(corres, pre_integrations[frame_count]->delta_q, calib_ric))
            {
                ROS_WARN("initial extrinsic rotation calib success");
                ROS_WARN_STREAM("initial extrinsic rotation: " << endl << calib_ric);
                ric[0] = calib_ric;
                RIC[0] = calib_ric;
                ESTIMATE_EXTRINSIC = 1;
            }
        }
    }

    if (solver_flag == INITIAL)
    {
        // monocular + IMU initilization
        if (!STEREO && USE_IMU)
        {
            if (frame_count == WINDOW_SIZE)
            {
                bool result = false;
                if(ESTIMATE_EXTRINSIC != 2 && (header - initial_timestamp) > 0.1)
                {
                    result = initialStructure();
                    initial_timestamp = header;   
                }
                if(result)
                {
                    optimization();
                    updateLatestStates();
                    solver_flag = NON_LINEAR;
                    slideWindow();
                    ROS_INFO("Initialization finish!");
                }
                else
                    slideWindow();
            }
        }

        // stereo + IMU initilization
        if(STEREO && USE_IMU)
        {
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
            f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
            if (frame_count == WINDOW_SIZE)
            {
                map<double, ImageFrame>::iterator frame_it;
                int i = 0;
                for (frame_it = all_image_frame.begin(); frame_it != all_image_frame.end(); frame_it++)
                {
                    frame_it->second.R = Rs[i];
                    frame_it->second.T = Ps[i];
                    i++;
                }
                solveGyroscopeBias(all_image_frame, Bgs);
                for (int i = 0; i <= WINDOW_SIZE; i++)
                {
                    pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
                }
                optimization();
                updateLatestStates();
                solver_flag = NON_LINEAR;
                slideWindow();
                ROS_INFO("Initialization finish!");
            }
        }

        // stereo only initilization
        if(STEREO && !USE_IMU)
        {
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
            f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
            optimization();

            if(frame_count == WINDOW_SIZE)
            {
                optimization();
                updateLatestStates();
                solver_flag = NON_LINEAR;
                slideWindow();
                ROS_INFO("Initialization finish!");
            }
        }

        if(frame_count < WINDOW_SIZE)
        {
            frame_count++;
            int prev_frame = frame_count - 1;
            Ps[frame_count] = Ps[prev_frame];
            Vs[frame_count] = Vs[prev_frame];
            Rs[frame_count] = Rs[prev_frame];
            Bas[frame_count] = Bas[prev_frame];
            Bgs[frame_count] = Bgs[prev_frame];
        }

    }
    else
    {
        TicToc t_solve;
        if(!USE_IMU)
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
        f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
        optimization();
        set<int> removeIndex;
        outliersRejection(removeIndex);
        f_manager.removeOutlier(removeIndex);
            
        ROS_DEBUG("solver costs: %fms", t_solve.toc());

        if (failureDetection())
        {
            ROS_WARN("failure detection!");
            failure_occur = 1;
            clearState(navbridge::ResetWindowNumeric);
            setParameter();
            ROS_WARN("VINS estimator reinitializing; OS is still running\n");
            return;
        }

        slideWindow();
        f_manager.removeFailures();
        // prepare output of VINS
        key_poses.clear();
        for (int i = 0; i <= WINDOW_SIZE; i++)
            key_poses.push_back(Ps[i]);

        last_R = Rs[WINDOW_SIZE];
        last_P = Ps[WINDOW_SIZE];
        last_R0 = Rs[0];
        last_P0 = Ps[0];
        updateLatestStates();
    }  
}

bool Estimator::initialStructure()
{
    TicToc t_sfm;
    //check imu observibility
    {
        map<double, ImageFrame>::iterator frame_it;
        Vector3d sum_g = Vector3d::Zero();
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {
            double dt = frame_it->second.pre_integration->sum_dt;
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;
            sum_g += tmp_g;
        }
        Vector3d aver_g;
        aver_g = sum_g * 1.0 / ((int)all_image_frame.size() - 1);
        double var = 0;
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {
            double dt = frame_it->second.pre_integration->sum_dt;
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;
            var += (tmp_g - aver_g).transpose() * (tmp_g - aver_g);
            //cout << "frame g " << tmp_g.transpose() << endl;
        }
        var = sqrt(var / ((int)all_image_frame.size() - 1));
        //ROS_WARN("IMU variation %f!", var);
        if(var < 0.25)
        {
            ROS_INFO("IMU excitation not enouth!");
            //return false;
        }
    }
    // global sfm
    Quaterniond Q[frame_count + 1];
    Vector3d T[frame_count + 1];
    map<int, Vector3d> sfm_tracked_points;
    vector<SFMFeature> sfm_f;
    for (auto &it_per_id : f_manager.feature)
    {
        int imu_j = it_per_id.start_frame - 1;
        SFMFeature tmp_feature;
        tmp_feature.state = false;
        tmp_feature.id = it_per_id.feature_id;
        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            Vector3d pts_j = it_per_frame.point;
            tmp_feature.observation.push_back(make_pair(imu_j, Eigen::Vector2d{pts_j.x(), pts_j.y()}));
        }
        sfm_f.push_back(tmp_feature);
    } 
    Matrix3d relative_R;
    Vector3d relative_T;
    int l;
    if (!relativePose(relative_R, relative_T, l))
    {
        ROS_INFO("Not enough features or parallax; Move device around");
        return false;
    }
    GlobalSFM sfm;
    if(!sfm.construct(frame_count + 1, Q, T, l,
              relative_R, relative_T,
              sfm_f, sfm_tracked_points))
    {
        ROS_DEBUG("global SFM failed!");
        marginalization_flag = MARGIN_OLD;
        return false;
    }

    //solve pnp for all frame
    map<double, ImageFrame>::iterator frame_it;
    map<int, Vector3d>::iterator it;
    frame_it = all_image_frame.begin( );
    for (int i = 0; frame_it != all_image_frame.end( ); frame_it++)
    {
        // provide initial guess
        cv::Mat r, rvec, t, D, tmp_r;
        if((frame_it->first) == Headers[i])
        {
            frame_it->second.is_key_frame = true;
            frame_it->second.R = Q[i].toRotationMatrix() * RIC[0].transpose();
            frame_it->second.T = T[i];
            i++;
            continue;
        }
        if((frame_it->first) > Headers[i])
        {
            i++;
        }
        Matrix3d R_inital = (Q[i].inverse()).toRotationMatrix();
        Vector3d P_inital = - R_inital * T[i];
        cv::eigen2cv(R_inital, tmp_r);
        cv::Rodrigues(tmp_r, rvec);
        cv::eigen2cv(P_inital, t);

        frame_it->second.is_key_frame = false;
        vector<cv::Point3f> pts_3_vector;
        vector<cv::Point2f> pts_2_vector;
        for (auto &id_pts : frame_it->second.points)
        {
            int feature_id = id_pts.first;
            for (auto &i_p : id_pts.second)
            {
                it = sfm_tracked_points.find(feature_id);
                if(it != sfm_tracked_points.end())
                {
                    Vector3d world_pts = it->second;
                    cv::Point3f pts_3(world_pts(0), world_pts(1), world_pts(2));
                    pts_3_vector.push_back(pts_3);
                    Vector2d img_pts = i_p.second.head<2>();
                    cv::Point2f pts_2(img_pts(0), img_pts(1));
                    pts_2_vector.push_back(pts_2);
                }
            }
        }
        cv::Mat K = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, 1, 0, 0, 0, 1);     
        if(pts_3_vector.size() < 6)
        {
            cout << "pts_3_vector size " << pts_3_vector.size() << endl;
            ROS_DEBUG("Not enough points for solve pnp !");
            return false;
        }
        if (! cv::solvePnP(pts_3_vector, pts_2_vector, K, D, rvec, t, 1))
        {
            ROS_DEBUG("solve pnp fail!");
            return false;
        }
        cv::Rodrigues(rvec, r);
        MatrixXd R_pnp,tmp_R_pnp;
        cv::cv2eigen(r, tmp_R_pnp);
        R_pnp = tmp_R_pnp.transpose();
        MatrixXd T_pnp;
        cv::cv2eigen(t, T_pnp);
        T_pnp = R_pnp * (-T_pnp);
        frame_it->second.R = R_pnp * RIC[0].transpose();
        frame_it->second.T = T_pnp;
    }
    if (visualInitialAlign())
        return true;
    else
    {
        ROS_INFO("misalign visual structure with IMU");
        return false;
    }

}

bool Estimator::visualInitialAlign()
{
    TicToc t_g;
    VectorXd x;
    //solve scale
    bool result = VisualIMUAlignment(all_image_frame, Bgs, g, x);
    if(!result)
    {
        ROS_DEBUG("solve g failed!");
        return false;
    }

    // change state
    for (int i = 0; i <= frame_count; i++)
    {
        Matrix3d Ri = all_image_frame[Headers[i]].R;
        Vector3d Pi = all_image_frame[Headers[i]].T;
        Ps[i] = Pi;
        Rs[i] = Ri;
        all_image_frame[Headers[i]].is_key_frame = true;
    }

    double s = (x.tail<1>())(0);
    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
    }
    for (int i = frame_count; i >= 0; i--)
        Ps[i] = s * Ps[i] - Rs[i] * TIC[0] - (s * Ps[0] - Rs[0] * TIC[0]);
    int kv = -1;
    map<double, ImageFrame>::iterator frame_i;
    for (frame_i = all_image_frame.begin(); frame_i != all_image_frame.end(); frame_i++)
    {
        if(frame_i->second.is_key_frame)
        {
            kv++;
            Vs[kv] = frame_i->second.R * x.segment<3>(kv * 3);
        }
    }

    Matrix3d R0 = Utility::g2R(g);
    double yaw = Utility::R2ypr(R0 * Rs[0]).x();
    R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
    g = R0 * g;
    //Matrix3d rot_diff = R0 * Rs[0].transpose();
    Matrix3d rot_diff = R0;
    for (int i = 0; i <= frame_count; i++)
    {
        Ps[i] = rot_diff * Ps[i];
        Rs[i] = rot_diff * Rs[i];
        Vs[i] = rot_diff * Vs[i];
    }
    ROS_DEBUG_STREAM("g0     " << g.transpose());
    ROS_DEBUG_STREAM("my R0  " << Utility::R2ypr(Rs[0]).transpose()); 

    f_manager.clearDepth();
    f_manager.triangulate(frame_count, Ps, Rs, tic, ric);

    return true;
}

bool Estimator::relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l)
{
    // find previous frame which contians enough correspondance and parallex with newest frame
    for (int i = 0; i < WINDOW_SIZE; i++)
    {
        vector<pair<Vector3d, Vector3d>> corres;
        corres = f_manager.getCorresponding(i, WINDOW_SIZE);
        if (corres.size() > 20)
        {
            double sum_parallax = 0;
            double average_parallax;
            for (int j = 0; j < int(corres.size()); j++)
            {
                Vector2d pts_0(corres[j].first(0), corres[j].first(1));
                Vector2d pts_1(corres[j].second(0), corres[j].second(1));
                double parallax = (pts_0 - pts_1).norm();
                sum_parallax = sum_parallax + parallax;

            }
            average_parallax = 1.0 * sum_parallax / int(corres.size());
            if(average_parallax * 460 > 30 && m_estimator.solveRelativeRT(corres, relative_R, relative_T))
            {
                l = i;
                ROS_DEBUG("average_parallax %f choose l %d and newest frame to triangulate the whole structure", average_parallax * 460, l);
                return true;
            }
        }
    }
    return false;
}

void Estimator::vector2double()
{
    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        para_Pose[i][0] = Ps[i].x();
        para_Pose[i][1] = Ps[i].y();
        para_Pose[i][2] = Ps[i].z();
        Quaterniond q{Rs[i]};
        para_Pose[i][3] = q.x();
        para_Pose[i][4] = q.y();
        para_Pose[i][5] = q.z();
        para_Pose[i][6] = q.w();

        if(USE_IMU)
        {
            para_SpeedBias[i][0] = Vs[i].x();
            para_SpeedBias[i][1] = Vs[i].y();
            para_SpeedBias[i][2] = Vs[i].z();

            para_SpeedBias[i][3] = Bas[i].x();
            para_SpeedBias[i][4] = Bas[i].y();
            para_SpeedBias[i][5] = Bas[i].z();

            para_SpeedBias[i][6] = Bgs[i].x();
            para_SpeedBias[i][7] = Bgs[i].y();
            para_SpeedBias[i][8] = Bgs[i].z();
        }
    }

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        para_Ex_Pose[i][0] = tic[i].x();
        para_Ex_Pose[i][1] = tic[i].y();
        para_Ex_Pose[i][2] = tic[i].z();
        Quaterniond q{ric[i]};
        para_Ex_Pose[i][3] = q.x();
        para_Ex_Pose[i][4] = q.y();
        para_Ex_Pose[i][5] = q.z();
        para_Ex_Pose[i][6] = q.w();
    }


    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        para_Feature[i][0] = dep(i);

    para_Td[0][0] = td;
}

void Estimator::double2vector()
{
    Vector3d origin_R0 = Utility::R2ypr(Rs[0]);
    Vector3d origin_P0 = Ps[0];

    if (failure_occur)
    {
        origin_R0 = Utility::R2ypr(last_R0);
        origin_P0 = last_P0;
        failure_occur = 0;
    }

    if(USE_IMU)
    {
        Vector3d origin_R00 = Utility::R2ypr(Quaterniond(para_Pose[0][6],
                                                          para_Pose[0][3],
                                                          para_Pose[0][4],
                                                          para_Pose[0][5]).toRotationMatrix());
        double y_diff = origin_R0.x() - origin_R00.x();
        //TODO
        Matrix3d rot_diff = Utility::ypr2R(Vector3d(y_diff, 0, 0));
        if (abs(abs(origin_R0.y()) - 90) < 1.0 || abs(abs(origin_R00.y()) - 90) < 1.0)
        {
            ROS_DEBUG("euler singular point!");
            rot_diff = Rs[0] * Quaterniond(para_Pose[0][6],
                                           para_Pose[0][3],
                                           para_Pose[0][4],
                                           para_Pose[0][5]).toRotationMatrix().transpose();
        }

        for (int i = 0; i <= WINDOW_SIZE; i++)
        {

            Rs[i] = rot_diff * Quaterniond(para_Pose[i][6], para_Pose[i][3], para_Pose[i][4], para_Pose[i][5]).normalized().toRotationMatrix();
            
            Ps[i] = rot_diff * Vector3d(para_Pose[i][0] - para_Pose[0][0],
                                    para_Pose[i][1] - para_Pose[0][1],
                                    para_Pose[i][2] - para_Pose[0][2]) + origin_P0;


                Vs[i] = rot_diff * Vector3d(para_SpeedBias[i][0],
                                            para_SpeedBias[i][1],
                                            para_SpeedBias[i][2]);

                Bas[i] = Vector3d(para_SpeedBias[i][3],
                                  para_SpeedBias[i][4],
                                  para_SpeedBias[i][5]);

                Bgs[i] = Vector3d(para_SpeedBias[i][6],
                                  para_SpeedBias[i][7],
                                  para_SpeedBias[i][8]);
            
        }
    }
    else
    {
        for (int i = 0; i <= WINDOW_SIZE; i++)
        {
            Rs[i] = Quaterniond(para_Pose[i][6], para_Pose[i][3], para_Pose[i][4], para_Pose[i][5]).normalized().toRotationMatrix();
            
            Ps[i] = Vector3d(para_Pose[i][0], para_Pose[i][1], para_Pose[i][2]);
        }
    }

    if(USE_IMU)
    {
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            tic[i] = Vector3d(para_Ex_Pose[i][0],
                              para_Ex_Pose[i][1],
                              para_Ex_Pose[i][2]);
            ric[i] = Quaterniond(para_Ex_Pose[i][6],
                                 para_Ex_Pose[i][3],
                                 para_Ex_Pose[i][4],
                                 para_Ex_Pose[i][5]).normalized().toRotationMatrix();
        }
    }

    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        dep(i) = para_Feature[i][0];
    f_manager.setDepth(dep);

    if(USE_IMU)
        td = para_Td[0][0];

}

bool Estimator::failureDetection() {
    // Hard numeric failure stops before marginalization/sliding can publish it.
    // Tracking, bias and solver failures use configurable time hysteresis in
    // captureNavOutput; do not revive the old one-frame thresholds.
    for (int i = 0; i <= frame_count; ++i)
        if (!Rs[i].allFinite() || !Ps[i].allFinite() || !Vs[i].allFinite() || !Bas[i].allFinite() ||
            !Bgs[i].allFinite())
            return true;
    return false;
}

void Estimator::optimization()
{
    TicToc t_whole, t_prepare;
    static navbridge::SolverDiagnosticSampler diagnostic_sampler(navbridge::solver_diagnostics_enabled());
    const bool diagnostic_sample = diagnostic_sampler.due(navbridge::monotonic_ns());
    navbridge::DiagnosticResidualGroup diagnostic_visual, diagnostic_imu, diagnostic_prior;
    vector2double();

    ceres::Problem problem;
    ceres::LossFunction *loss_function;
    //loss_function = NULL;
    loss_function = new ceres::HuberLoss(1.0);
    //loss_function = new ceres::CauchyLoss(1.0 / FOCAL_LENGTH);
    //ceres::LossFunction* loss_function = new ceres::HuberLoss(1.0);
    for (int i = 0; i < frame_count + 1; i++)
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
        problem.AddParameterBlock(para_Pose[i], SIZE_POSE, local_parameterization);
        if(USE_IMU)
            problem.AddParameterBlock(para_SpeedBias[i], SIZE_SPEEDBIAS);
    }
    if(!USE_IMU)
        problem.SetParameterBlockConstant(para_Pose[0]);

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
        problem.AddParameterBlock(para_Ex_Pose[i], SIZE_POSE, local_parameterization);
        if ((ESTIMATE_EXTRINSIC && frame_count == WINDOW_SIZE && Vs[0].norm() > 0.2) || openExEstimation)
        {
            //ROS_INFO("estimate extinsic param");
            openExEstimation = 1;
        }
        else
        {
            //ROS_INFO("fix extinsic param");
            problem.SetParameterBlockConstant(para_Ex_Pose[i]);
        }
    }
    problem.AddParameterBlock(para_Td[0], 1);

    if (!ESTIMATE_TD || Vs[0].norm() < 0.2)
        problem.SetParameterBlockConstant(para_Td[0]);

    if (last_marginalization_info && last_marginalization_info->valid)
    {
        // construct new marginlization_factor
        MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
        const auto diagnostic_id = problem.AddResidualBlock(marginalization_factor, NULL,
                                 last_marginalization_parameter_blocks);
        if (diagnostic_sample) diagnostic_prior.add(diagnostic_id);
    }
    if(USE_IMU)
    {
        nav_imu_links_used = 0;
        nav_imu_links_total = frame_count;
        nav_imu_link_max_s = 0;
        for (int i = 0; i < frame_count; i++)
        {
            int j = i + 1;
            nav_imu_link_max_s = std::max(nav_imu_link_max_s, pre_integrations[j]->sum_dt);
            if (pre_integrations[j]->sum_dt > 10.0)
                continue;
            ++nav_imu_links_used;
            IMUFactor* imu_factor = new IMUFactor(pre_integrations[j]);
            const auto diagnostic_id = problem.AddResidualBlock(imu_factor, NULL, para_Pose[i], para_SpeedBias[i], para_Pose[j], para_SpeedBias[j]);
            if (diagnostic_sample) diagnostic_imu.add(diagnostic_id);
        }
        // Accelerometer-bias anchor (acc_bias_anchor_sigma_mps2, off at 0). Applied to every frame in
        // the window at solve time only; it is not folded into the marginalization prior, so it is
        // never counted twice.
        if (nav_bias_anchor.enabled())
        {
            const double frame_sigma = nav_bias_anchor.frame_sigma(frame_count + 1);
            for (int i = 0; i <= frame_count; i++)
                problem.AddResidualBlock(new BiasAnchorFactor(nav_bias_anchor.reference, frame_sigma), NULL,
                                         para_SpeedBias[i]);
        }
    }

    int f_m_cnt = 0;
    int feature_index = -1;
    for (auto &it_per_id : f_manager.feature)
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();
        if (it_per_id.used_num < 4)
            continue;
 
        ++feature_index;

        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
        
        Vector3d pts_i = it_per_id.feature_per_frame[0].point;

        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            if (imu_i != imu_j)
            {
                Vector3d pts_j = it_per_frame.point;
                ProjectionTwoFrameOneCamFactor *f_td = new ProjectionTwoFrameOneCamFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                const auto diagnostic_id = problem.AddResidualBlock(f_td, loss_function, para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]);
                if (diagnostic_sample) diagnostic_visual.add(diagnostic_id);
            }

            if(STEREO && it_per_frame.is_stereo)
            {                
                Vector3d pts_j_right = it_per_frame.pointRight;
                if(imu_i != imu_j)
                {
                    ProjectionTwoFrameTwoCamFactor *f = new ProjectionTwoFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                    const auto diagnostic_id = problem.AddResidualBlock(f, loss_function, para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]);
                    if (diagnostic_sample) diagnostic_visual.add(diagnostic_id);
                }
                else
                {
                    ProjectionOneFrameTwoCamFactor *f = new ProjectionOneFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                    const auto diagnostic_id = problem.AddResidualBlock(f, loss_function, para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]);
                    if (diagnostic_sample) diagnostic_visual.add(diagnostic_id);
                }
               
            }
            f_m_cnt++;
        }
    }

    ROS_DEBUG("visual measurement count: %d", f_m_cnt);
    //printf("prepare for ceres: %f \n", t_prepare.toc());

    ceres::Solver::Options options;

    options.linear_solver_type = ceres::DENSE_SCHUR;
    options.num_threads = nav_solver_threads;
    options.trust_region_strategy_type = ceres::DOGLEG;
    options.max_num_iterations = NUM_ITERATIONS;
    //options.use_explicit_schur_complement = true;
    //options.minimizer_progress_to_stdout = true;
    //options.use_nonmonotonic_steps = true;
    if (marginalization_flag == MARGIN_OLD)
        options.max_solver_time_in_seconds = SOLVER_TIME * 4.0 / 5.0;
    else
        options.max_solver_time_in_seconds = SOLVER_TIME;
    TicToc t_solver;
    ceres::Solver::Summary summary;
    const uint64_t diagnostic_solve_start = diagnostic_sample ? navbridge::monotonic_ns() : 0;
    ceres::Solve(options, &problem, &summary);
    nav_solver_ok=summary.IsSolutionUsable()&&std::isfinite(summary.final_cost)&&summary.num_residuals>0;
    nav_residual_rms=nav_solver_ok?std::sqrt(2*summary.final_cost/summary.num_residuals):std::numeric_limits<double>::infinity();
    if (diagnostic_sample) {
        try {
            const uint64_t diagnostic_start = navbridge::monotonic_ns();
            navbridge::SolverDiagnosticContext context;
            context.host_ns = diagnostic_start; context.sensor_ns = nav_header.sensor_ns;
            context.capture_ns = nav_header.capture_ns; context.tracker_session = nav_tracker_session;
            context.generation = nav_health.generation;
            context.state_before_health_update = int(nav_health.state);
            context.residual_limit = nav_health.limits.max_residual_rms;
            const auto event = navbridge::solver_diagnostic_event(problem, diagnostic_visual,
                diagnostic_imu, diagnostic_prior, options, summary, context,
                double(diagnostic_start-diagnostic_solve_start)*1e-9, diagnostic_start*1e-9,
                []() { return navbridge::monotonic_ns()*1e-9; });
            std::fprintf(stderr, "%s\n", event.c_str());
            navbridge::log_line(navbridge::LogLevel::Info, "solver", event);
        } catch (...) {
            std::fprintf(stderr, "VINS_SOLVER_DIAGNOSTIC_ERROR observation unavailable\n");
            navbridge::log_line(navbridge::LogLevel::Error, "solver", "VINS_SOLVER_DIAGNOSTIC_ERROR observation unavailable");
        }
    }
    if(!nav_solver_ok)return;
    //cout << summary.BriefReport() << endl;
    ROS_DEBUG("Iterations : %d", static_cast<int>(summary.iterations.size()));
    //printf("solver costs: %f \n", t_solver.toc());

    double2vector();
    //printf("frame_count: %d \n", frame_count);

    if (frame_count < WINDOW_SIZE)
        return;

    TicToc t_whole_marginalization;
    if (marginalization_flag == MARGIN_OLD) {
        MarginalizationInfo *marginalization_info = new MarginalizationInfo();
        marginalization_info->thread_count = nav_solver_threads;
        vector2double();

        if (last_marginalization_info && last_marginalization_info->valid) {
            vector<int> drop_set;
            for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size());
                 i++) {
                if (last_marginalization_parameter_blocks[i] == para_Pose[0] ||
                    last_marginalization_parameter_blocks[i] == para_SpeedBias[0])
                    drop_set.push_back(i);
            }
            // construct new marginlization_factor
            MarginalizationFactor *marginalization_factor =
                new MarginalizationFactor(last_marginalization_info);
            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                           last_marginalization_parameter_blocks,
                                                                           drop_set);
            marginalization_info->addResidualBlockInfo(residual_block_info);
        }

        if(USE_IMU)
        {
            if (pre_integrations[1]->sum_dt < 10.0)
            {
                IMUFactor* imu_factor = new IMUFactor(pre_integrations[1]);
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(imu_factor, NULL,
                                                                           vector<double *>{para_Pose[0], para_SpeedBias[0], para_Pose[1], para_SpeedBias[1]},
                                                                           vector<int>{0, 1});
                marginalization_info->addResidualBlockInfo(residual_block_info);
            }
        }

        {
            int feature_index = -1;
            for (auto &it_per_id : f_manager.feature)
            {
                it_per_id.used_num = it_per_id.feature_per_frame.size();
                if (it_per_id.used_num < 4)
                    continue;

                ++feature_index;

                int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
                if (imu_i != 0)
                    continue;

                Vector3d pts_i = it_per_id.feature_per_frame[0].point;

                for (auto &it_per_frame : it_per_id.feature_per_frame)
                {
                    imu_j++;
                    if(imu_i != imu_j)
                    {
                        Vector3d pts_j = it_per_frame.point;
                        ProjectionTwoFrameOneCamFactor *f_td = new ProjectionTwoFrameOneCamFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                        ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f_td, loss_function,
                                                                                        vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]},
                                                                                        vector<int>{0, 3});
                        marginalization_info->addResidualBlockInfo(residual_block_info);
                    }
                    if(STEREO && it_per_frame.is_stereo)
                    {
                        Vector3d pts_j_right = it_per_frame.pointRight;
                        if(imu_i != imu_j)
                        {
                            ProjectionTwoFrameTwoCamFactor *f = new ProjectionTwoFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f, loss_function,
                                                                                           vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]},
                                                                                           vector<int>{0, 4});
                            marginalization_info->addResidualBlockInfo(residual_block_info);
                        }
                        else
                        {
                            ProjectionOneFrameTwoCamFactor *f = new ProjectionOneFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f, loss_function,
                                                                                           vector<double *>{para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]},
                                                                                           vector<int>{2});
                            marginalization_info->addResidualBlockInfo(residual_block_info);
                        }
                    }
                }
            }
        }

        TicToc t_pre_margin;
        for (const auto &block : marginalization_info->parameter_block_size) {
            auto address = reinterpret_cast<double *>(block.first);
            if (problem.HasParameterBlock(address) && problem.IsParameterBlockConstant(address))
                marginalization_info->setParameterBlockConstant(address);
        }
        marginalization_info->preMarginalize();
        ROS_DEBUG("pre marginalization %f ms", t_pre_margin.toc());
        
        TicToc t_margin;
        marginalization_info->marginalize();
        ROS_DEBUG("marginalization %f ms", t_margin.toc());

        std::unordered_map<long, double *> addr_shift;
        for (int i = 1; i <= WINDOW_SIZE; i++)
        {
            addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];
            if(USE_IMU)
                addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
        }
        for (int i = 0; i < NUM_OF_CAM; i++)
            addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];

        addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];

        vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);

        if (last_marginalization_info)
            delete last_marginalization_info;
        last_marginalization_info = marginalization_info;
        last_marginalization_parameter_blocks = parameter_blocks;

    } else {
        if (last_marginalization_info &&
            std::count(std::begin(last_marginalization_parameter_blocks), std::end(last_marginalization_parameter_blocks), para_Pose[WINDOW_SIZE - 1]))
        {

            MarginalizationInfo *marginalization_info = new MarginalizationInfo();
        marginalization_info->thread_count = nav_solver_threads;
            vector2double();
            if (last_marginalization_info && last_marginalization_info->valid)
            {
                vector<int> drop_set;
                for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)
                {
                    ROS_ASSERT(last_marginalization_parameter_blocks[i] != para_SpeedBias[WINDOW_SIZE - 1]);
                    if (last_marginalization_parameter_blocks[i] == para_Pose[WINDOW_SIZE - 1])
                        drop_set.push_back(i);
                }
                // construct new marginlization_factor
                MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                               last_marginalization_parameter_blocks,
                                                                               drop_set);

                marginalization_info->addResidualBlockInfo(residual_block_info);
            }

            TicToc t_pre_margin;
            ROS_DEBUG("begin marginalization");
            for (const auto &block : marginalization_info->parameter_block_size) {
            auto address = reinterpret_cast<double *>(block.first);
            if (problem.HasParameterBlock(address) && problem.IsParameterBlockConstant(address))
                marginalization_info->setParameterBlockConstant(address);
        }
        marginalization_info->preMarginalize();
            ROS_DEBUG("end pre marginalization, %f ms", t_pre_margin.toc());

            TicToc t_margin;
            ROS_DEBUG("begin marginalization");
            marginalization_info->marginalize();
            ROS_DEBUG("end marginalization, %f ms", t_margin.toc());
            
            std::unordered_map<long, double *> addr_shift;
            for (int i = 0; i <= WINDOW_SIZE; i++)
            {
                if (i == WINDOW_SIZE - 1)
                    continue;
                else if (i == WINDOW_SIZE)
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];
                    if(USE_IMU)
                        addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
                }
                else
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i];
                    if(USE_IMU)
                        addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i];
                }
            }
            for (int i = 0; i < NUM_OF_CAM; i++)
                addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];

            addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];

            
            vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);
            if (last_marginalization_info)
                delete last_marginalization_info;
            last_marginalization_info = marginalization_info;
            last_marginalization_parameter_blocks = parameter_blocks;
            
        }
    }
    //printf("whole marginalization costs: %f \n", t_whole_marginalization.toc());
    //printf("whole time for ceres: %f \n", t_whole.toc());
}

void Estimator::slideWindow()
{
    TicToc t_margin;
    if (marginalization_flag == MARGIN_OLD)
    {
        double t_0 = Headers[0];
        back_R0 = Rs[0];
        back_P0 = Ps[0];
        if (frame_count == WINDOW_SIZE)
        {
            for (int i = 0; i < WINDOW_SIZE; i++)
            {
                Headers[i] = Headers[i + 1];
                Rs[i].swap(Rs[i + 1]);
                Ps[i].swap(Ps[i + 1]);
                if(USE_IMU)
                {
                    std::swap(pre_integrations[i], pre_integrations[i + 1]);

                    dt_buf[i].swap(dt_buf[i + 1]);
                    linear_acceleration_buf[i].swap(linear_acceleration_buf[i + 1]);
                    angular_velocity_buf[i].swap(angular_velocity_buf[i + 1]);

                    Vs[i].swap(Vs[i + 1]);
                    Bas[i].swap(Bas[i + 1]);
                    Bgs[i].swap(Bgs[i + 1]);
                }
            }
            Headers[WINDOW_SIZE] = Headers[WINDOW_SIZE - 1];
            Ps[WINDOW_SIZE] = Ps[WINDOW_SIZE - 1];
            Rs[WINDOW_SIZE] = Rs[WINDOW_SIZE - 1];

            if(USE_IMU)
            {
                Vs[WINDOW_SIZE] = Vs[WINDOW_SIZE - 1];
                Bas[WINDOW_SIZE] = Bas[WINDOW_SIZE - 1];
                Bgs[WINDOW_SIZE] = Bgs[WINDOW_SIZE - 1];

                delete pre_integrations[WINDOW_SIZE];
                pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};

                dt_buf[WINDOW_SIZE].clear();
                linear_acceleration_buf[WINDOW_SIZE].clear();
                angular_velocity_buf[WINDOW_SIZE].clear();
            }

            if (true || solver_flag == INITIAL) {
                map<double, ImageFrame>::iterator it_0;
                it_0 = all_image_frame.find(t_0);
                if (it_0 != all_image_frame.end()) {
                    for (auto it = all_image_frame.begin(); it != std::next(it_0); ++it)
                        delete it->second.pre_integration;
                    all_image_frame.erase(all_image_frame.begin(), std::next(it_0));
                }
            }
            slideWindowOld();
        }
    } else {
        if (frame_count == WINDOW_SIZE) {
            Headers[frame_count - 1] = Headers[frame_count];
            Ps[frame_count - 1] = Ps[frame_count];
            Rs[frame_count - 1] = Rs[frame_count];

            if(USE_IMU)
            {
                for (unsigned int i = 0; i < dt_buf[frame_count].size(); i++)
                {
                    double tmp_dt = dt_buf[frame_count][i];
                    Vector3d tmp_linear_acceleration = linear_acceleration_buf[frame_count][i];
                    Vector3d tmp_angular_velocity = angular_velocity_buf[frame_count][i];

                    pre_integrations[frame_count - 1]->push_back(tmp_dt, tmp_linear_acceleration, tmp_angular_velocity);

                    dt_buf[frame_count - 1].push_back(tmp_dt);
                    linear_acceleration_buf[frame_count - 1].push_back(tmp_linear_acceleration);
                    angular_velocity_buf[frame_count - 1].push_back(tmp_angular_velocity);
                }

                Vs[frame_count - 1] = Vs[frame_count];
                Bas[frame_count - 1] = Bas[frame_count];
                Bgs[frame_count - 1] = Bgs[frame_count];

                delete pre_integrations[WINDOW_SIZE];
                pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};

                dt_buf[WINDOW_SIZE].clear();
                linear_acceleration_buf[WINDOW_SIZE].clear();
                angular_velocity_buf[WINDOW_SIZE].clear();
            }
            slideWindowNew();
        }
    }
}

void Estimator::slideWindowNew()
{
    sum_of_front++;
    f_manager.removeFront(frame_count);
}

void Estimator::slideWindowOld()
{
    sum_of_back++;

    bool shift_depth = solver_flag == NON_LINEAR ? true : false;
    if (shift_depth)
    {
        Matrix3d R0, R1;
        Vector3d P0, P1;
        R0 = back_R0 * ric[0];
        R1 = Rs[0] * ric[0];
        P0 = back_P0 + back_R0 * tic[0];
        P1 = Ps[0] + Rs[0] * tic[0];
        f_manager.removeBackShiftDepth(R0, P0, R1, P1);
    }
    else
        f_manager.removeBack();
}


void Estimator::getPoseInWorldFrame(Eigen::Matrix4d &T)
{
    T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = Rs[frame_count];
    T.block<3, 1>(0, 3) = Ps[frame_count];
}

void Estimator::getPoseInWorldFrame(int index, Eigen::Matrix4d &T)
{
    T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = Rs[index];
    T.block<3, 1>(0, 3) = Ps[index];
}

double Estimator::reprojectionError(Matrix3d &Ri, Vector3d &Pi, Matrix3d &rici, Vector3d &tici,
                                 Matrix3d &Rj, Vector3d &Pj, Matrix3d &ricj, Vector3d &ticj, 
                                 double depth, Vector3d &uvi, Vector3d &uvj)
{
    Vector3d pts_w = Ri * (rici * (depth * uvi) + tici) + Pi;
    Vector3d pts_cj = ricj.transpose() * (Rj.transpose() * (pts_w - Pj) - ticj);
    Vector2d residual = (pts_cj / pts_cj.z()).head<2>() - uvj.head<2>();
    double rx = residual.x();
    double ry = residual.y();
    return sqrt(rx * rx + ry * ry);
}

void Estimator::outliersRejection(set<int> &removeIndex)
{
    //return;
    int feature_index = -1;
    for (auto &it_per_id : f_manager.feature)
    {
        double err = 0;
        int errCnt = 0;
        it_per_id.used_num = it_per_id.feature_per_frame.size();
        if (it_per_id.used_num < 4)
            continue;
        feature_index ++;
        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
        Vector3d pts_i = it_per_id.feature_per_frame[0].point;
        double depth = it_per_id.estimated_depth;
        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            if (imu_i != imu_j)
            {
                Vector3d pts_j = it_per_frame.point;             
                double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                    Rs[imu_j], Ps[imu_j], ric[0], tic[0],
                                                    depth, pts_i, pts_j);
                err += tmp_error;
                errCnt++;
                //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
            }
            // need to rewrite projecton factor.........
            if(STEREO && it_per_frame.is_stereo)
            {
                
                Vector3d pts_j_right = it_per_frame.pointRight;
                if(imu_i != imu_j)
                {            
                    double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                        Rs[imu_j], Ps[imu_j], ric[1], tic[1],
                                                        depth, pts_i, pts_j_right);
                    err += tmp_error;
                    errCnt++;
                    //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
                }
                else
                {
                    double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                        Rs[imu_j], Ps[imu_j], ric[1], tic[1],
                                                        depth, pts_i, pts_j_right);
                    err += tmp_error;
                    errCnt++;
                    //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
                }       
            }
        }
        double ave_err = err / errCnt;
        if(ave_err * FOCAL_LENGTH > 3)
            removeIndex.insert(it_per_id.feature_id);

    }
}

void Estimator::fastPredictIMU(double t, Eigen::Vector3d linear_acceleration, Eigen::Vector3d angular_velocity)
{
    double dt = t - latest_time;
    if(!std::isfinite(dt)||dt<=0||dt>nav_health.limits.max_imu_gap_s)return;
    latest_time = t;
    Eigen::Vector3d un_acc_0 = latest_Q * (latest_acc_0 - latest_Ba) - g;
    Eigen::Vector3d un_gyr = 0.5 * (latest_gyr_0 + angular_velocity) - latest_Bg;
    latest_Q = latest_Q * Utility::deltaQ(un_gyr * dt);
    Eigen::Vector3d un_acc_1 = latest_Q * (linear_acceleration - latest_Ba) - g;
    Eigen::Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
    latest_P = latest_P + dt * latest_V + 0.5 * dt * dt * un_acc;
    latest_V = latest_V + dt * un_acc;
    latest_acc_0 = linear_acceleration;
    latest_gyr_0 = angular_velocity;
}

void Estimator::updateLatestStates()
{
    mBuf.lock();
    queue<pair<double, Eigen::Vector3d>> tmp_accBuf = accBuf;
    queue<pair<double, Eigen::Vector3d>> tmp_gyrBuf = gyrBuf;
    mBuf.unlock();
    mPropagate.lock();
    latest_time = Headers[frame_count] + td;
    latest_P = Ps[frame_count];
    latest_Q = Rs[frame_count];
    latest_V = Vs[frame_count];
    latest_Ba = Bas[frame_count];
    latest_Bg = Bgs[frame_count];
    latest_acc_0 = acc_0;
    latest_gyr_0 = gyr_0;
    while(!tmp_accBuf.empty())
    {
        double t = tmp_accBuf.front().first;
        Eigen::Vector3d acc = tmp_accBuf.front().second;
        Eigen::Vector3d gyr = tmp_gyrBuf.front().second;
        fastPredictIMU(t, acc, gyr);
        tmp_accBuf.pop();
        tmp_gyrBuf.pop();
    }
    mPropagate.unlock();
}
