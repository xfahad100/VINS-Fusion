#pragma once
#include "health.hpp"
#include <sstream>
#include <utility>

namespace navbridge {
// Diagnostic reasons only. These bits never participate in health decisions
// and are not added to the VNAV wire protocol.
enum ResetReason : uint32_t {
    ResetUnspecified = 1u << 0, ResetStartup = 1u << 1, ResetShutdown = 1u << 2,
    ResetSensorChange = 1u << 3, ResetTrackerSession = 1u << 4,
    ResetTrackerGeneration = 1u << 5, ResetTrackerCounter = 1u << 6,
    ResetImuInvalid = 1u << 7, ResetImuTime = 1u << 8,
    ResetImuGap = 1u << 9, ResetImuQueue = 1u << 10,
    ResetImageInvalid = 1u << 11, ResetImageTime = 1u << 12,
    ResetImageQueue = 1u << 13, ResetImageFuture = 1u << 14,
    ResetImageStale = 1u << 15, ResetIntegration = 1u << 16,
    ResetIdleHealth = 1u << 17, ResetPoseHealth = 1u << 18,
    ResetPoseNumeric = 1u << 19, ResetPoseJump = 1u << 20,
    ResetWindowNumeric = 1u << 21,
    ResetVisionMismatch = 1u << 22, ResetTrackingBreak = 1u << 23
};
inline std::string reset_reason_names(uint32_t bits) {
    const std::pair<uint32_t, const char *> names[] = {
        {ResetUnspecified,"unspecified"},{ResetStartup,"startup"},{ResetShutdown,"shutdown"},
        {ResetSensorChange,"sensor_configuration_changed"},{ResetTrackerSession,"tracker_session_changed"},
        {ResetTrackerGeneration,"tracker_generation_changed"},{ResetTrackerCounter,"tracker_reset_counter_changed"},
        {ResetImuInvalid,"invalid_imu_input"},{ResetImuTime,"nonmonotonic_imu_timestamp"},
        {ResetImuGap,"imu_gap"},{ResetImuQueue,"imu_queue_overflow"},
        {ResetImageInvalid,"invalid_image_timestamp"},{ResetImageTime,"nonmonotonic_image_timestamp"},
        {ResetImageQueue,"feature_queue_overflow"},{ResetImageFuture,"future_image_capture"},
        {ResetImageStale,"stale_image_capture"},{ResetIntegration,"invalid_imu_integration_interval"},
        {ResetIdleHealth,"idle_health_failure"},{ResetPoseHealth,"pose_health_failure"},
        {ResetPoseNumeric,"invalid_pose_or_rotation"},{ResetPoseJump,"pose_discontinuity"},
        {ResetWindowNumeric,"nonfinite_estimator_window"},
        {ResetVisionMismatch,"vision_motion_mismatch"},{ResetTrackingBreak,"tracking_break"}
    };
    std::string result;
    for (const auto &item : names) if (bits & item.first) {
        if (!result.empty()) result += '|';
        result += item.second;
    }
    return result.empty() ? "unspecified" : result;
}
struct ResetTrigger {
    uint64_t host_ns = 0, capture_ns = 0;
    double sensor_s = std::numeric_limits<double>::quiet_NaN();
    double interval_s = std::numeric_limits<double>::quiet_NaN();
    uint64_t previous_tracker_session = 0, tracker_session = 0;
};
struct ResetRequest {
    uint32_t reasons = 0;
    ResetTrigger first, last;
    void note(uint32_t bits, const ResetTrigger &trigger) {
        if (!bits) return;
        if (!reasons) first = trigger;
        reasons |= bits;
        last = trigger;
    }
    void merge(const ResetRequest &other) {
        if (!other.reasons) return;
        if (!reasons || other.first.host_ns < first.host_ns) first = other.first;
        if (!reasons || other.last.host_ns >= last.host_ns) last = other.last;
        reasons |= other.reasons;
    }
};
struct ResetSnapshot {
    uint64_t host_ns = 0, tracker_session = 0, tracker_status_ns = 0, image_capture_ns = 0,
             imu_capture_ns = 0, solved_sensor_ns = 0, solved_capture_ns = 0;
    uint32_t generation = 0, resets = 0, flags = 0, sensor_flags = 0;
    uint32_t tracker_generation = 0, tracker_resets = 0, faults = 0;
    State state = State::Waiting;
    int quality = 0, first_imu_pose = -1, solver_phase = -1;
    size_t imu_queue = 0, feature_queue = 0, active_tracks = 0;
    Stats last_observation;
    HealthLimits limits;
    bool solver_ok = false, numeric_valid = false, rotation_valid = false, metrics_valid = false;
    double image_sensor_s = 0, imu_sensor_s = 0, imu_gap_s = 0,
           residual_rms = 0, speed_mps = 0, gyro_radps = 0, acc_bias = 0, gyro_bias = 0;
};
inline void reset_number(std::ostream &out, double value) {
    if (std::isfinite(value)) out << value;
    else out << "null";
}
inline std::string reset_health_causes(const ResetSnapshot &s) {
    if (!s.metrics_valid) return "not_initialized";
    std::string result;
    const auto add = [&](bool bad, const char *name) {
        if (!bad) return;
        if (!result.empty()) result += '|';
        result += name;
    };
    add(!s.solver_ok,"solver_unusable");
    add(!std::isfinite(s.residual_rms) || s.residual_rms >= s.limits.max_residual_rms,"residual_limit");
    add(s.last_observation.tracked < uint32_t(s.limits.min_features),"low_features");
    add(s.last_observation.stereo < uint32_t(s.limits.min_stereo),"low_stereo");
    add(s.last_observation.survival < s.limits.min_survival,"low_survival");
    add(s.last_observation.image_hz < 1 / s.limits.max_feature_gap_s,"image_rate");
    add(s.last_observation.imu_gap_s > s.limits.max_imu_gap_s,"observation_imu_gap");
    add(!s.numeric_valid,"nonfinite_state"); add(!s.rotation_valid,"invalid_rotation");
    add(s.speed_mps > s.limits.max_speed,"speed_limit");
    add(s.gyro_radps > s.limits.max_gyro,"angular_rate_limit");
    add(s.acc_bias > s.limits.max_acc_bias,"accelerometer_bias_limit");
    add(s.gyro_bias > s.limits.max_gyro_bias,"gyroscope_bias_limit");
    add((s.flags & 7) != 7,"capture_sensor_flags");
    add((s.sensor_flags & 3) != 3,"tracker_sensor_flags");
    add(!timestamp_recent(s.host_ns,s.imu_capture_ns,uint64_t(s.limits.max_imu_gap_s*2e9)),"latest_imu_unavailable");
    add(!timestamp_recent(s.host_ns,s.image_capture_ns,uint64_t(s.limits.max_age_s*1e9)),"latest_image_unavailable");
    add(!timestamp_recent(s.host_ns,s.tracker_status_ns,300000000),"tracker_status_unavailable");
    add(!s.solved_capture_ns,"capture_missing");
    add(s.solved_capture_ns > s.host_ns,"capture_future");
    add(s.solved_capture_ns && s.host_ns >= s.solved_capture_ns &&
        double(s.host_ns - s.solved_capture_ns) * 1e-9 >= s.limits.max_age_s,"capture_expired");
    add((s.faults & 8) != 0,"pose_discontinuity");
    return result.empty() ? "none_at_snapshot" : result;
}
inline std::string reset_event(const char *phase, uint64_t id, int process_id, bool actual_reset,
                               const ResetRequest &request, const ResetSnapshot &previous,
                               const ResetSnapshot &next, const ResetSnapshot &current) {
    std::ostringstream out;
    out.precision(17);
    out << "VINS_RESET {\"phase\":\"" << phase << "\",\"reset_id\":" << id
        << ",\"pid\":" << process_id << ",\"host_ns\":" << current.host_ns
        << ",\"actual_reset\":" << actual_reset << ",\"reason_mask\":" << request.reasons
        << ",\"reason\":\"" << reset_reason_names(request.reasons)
        << "\",\"previous_state\":" << int(previous.state) << ",\"new_state\":" << int(next.state)
        << ",\"previous_generation\":" << previous.generation << ",\"new_generation\":" << next.generation
        << ",\"state\":" << int(current.state) << ",\"generation\":" << current.generation
        << ",\"resets\":" << current.resets << ",\"tracker_session\":" << current.tracker_session
        << ",\"tracker_generation\":" << current.tracker_generation << ",\"tracker_resets\":" << current.tracker_resets
        << ",\"quality\":" << current.quality << ",\"faults\":" << current.faults
        << ",\"flags\":" << current.flags << ",\"sensor_flags\":" << current.sensor_flags
        << ",\"first_imu_pose\":" << current.first_imu_pose << ",\"solver_phase\":" << current.solver_phase
        << ",\"active_tracks\":" << current.active_tracks << ",\"imu_queue\":" << current.imu_queue
        << ",\"feature_queue\":" << current.feature_queue
        << ",\"feature_count\":" << current.last_observation.tracked
        << ",\"stereo_count\":" << current.last_observation.stereo
        << ",\"statistics_source\":\"last_observation\",\"imu_hz\":";
    reset_number(out,current.last_observation.imu_hz);
    out << ",\"last_image_sensor_s\":"; reset_number(out,current.image_sensor_s);
    out << ",\"last_image_capture_ns\":" << current.image_capture_ns
        << ",\"last_imu_sensor_s\":"; reset_number(out,current.imu_sensor_s);
    out << ",\"last_imu_capture_ns\":" << current.imu_capture_ns
        << ",\"tracker_status_ns\":" << current.tracker_status_ns
        << ",\"solved_sensor_ns\":" << current.solved_sensor_ns
        << ",\"solved_capture_ns\":" << current.solved_capture_ns << ",\"capture_age_s\":";
    reset_number(out,current.solved_capture_ns ? (int64_t(current.host_ns)-int64_t(current.solved_capture_ns))*1e-9 :
        std::numeric_limits<double>::quiet_NaN());
    out << ",\"last_imu_gap_s\":"; reset_number(out,current.imu_gap_s);
    out << ",\"solver_ok\":" << current.solver_ok << ",\"residual_rms\":"; reset_number(out,current.residual_rms);
    out << ",\"speed_mps\":"; reset_number(out,current.speed_mps);
    out << ",\"gyro_radps\":"; reset_number(out,current.gyro_radps);
    out << ",\"acc_bias\":"; reset_number(out,current.acc_bias);
    out << ",\"gyro_bias\":"; reset_number(out,current.gyro_bias);
    out << ",\"snapshot_checks\":\"" << reset_health_causes(current) << '"';
    const auto trigger = [&](const char *name, const ResetTrigger &t) {
        out << ",\"" << name << "\":{\"host_ns\":" << t.host_ns << ",\"capture_ns\":" << t.capture_ns
            << ",\"sensor_s\":"; reset_number(out,t.sensor_s);
        out << ",\"interval_s\":"; reset_number(out,t.interval_s);
        out << ",\"previous_tracker_session\":" << t.previous_tracker_session
            << ",\"tracker_session\":" << t.tracker_session << '}';
    };
    trigger("first_trigger",request.first); trigger("last_trigger",request.last);
    out << '}';
    return out.str();
}
} // namespace navbridge
