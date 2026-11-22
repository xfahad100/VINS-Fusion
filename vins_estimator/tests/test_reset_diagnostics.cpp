#include "navbridge/reset_diagnostics.hpp"
#include <cassert>
#include <iostream>
using namespace navbridge;
int main() {
    ResetRequest pending;
    ResetTrigger imu; imu.host_ns=100; imu.sensor_s=12.05; imu.interval_s=.05;
    pending.note(ResetImuGap,imu);
    ResetTrigger tracker; tracker.host_ns=200; tracker.previous_tracker_session=17; tracker.tracker_session=42;
    pending.note(ResetTrackerSession,tracker);
    assert(pending.reasons==(ResetImuGap|ResetTrackerSession));
    assert(pending.first.host_ns==100 && pending.first.interval_s==.05);
    assert(pending.last.previous_tracker_session==17 && pending.last.tracker_session==42);
    ResetRequest later; ResetTrigger queue; queue.host_ns=300;
    later.note(ResetImageQueue,queue);
    pending.merge(later);
    assert(pending.first.host_ns==100 && pending.last.host_ns==300);
    later.merge(pending);
    assert(later.first.host_ns==100 && later.last.host_ns==300 && later.reasons==pending.reasons);
    const auto before_request=pending;
    ResetSnapshot before;
    before.host_ns=1000000000; before.generation=2; before.state=State::Healthy;
    before.tracker_session=42; before.last_observation.tracked=80; before.last_observation.stereo=13;
    before.last_observation.imu_hz=200; before.quality=100; before.flags=15;
    before.metrics_valid=before.numeric_valid=before.rotation_valid=before.solver_ok=true;
    before.sensor_flags=3; before.solved_capture_ns=before.image_capture_ns=990000000;
    before.imu_capture_ns=995000000; before.tracker_status_ns=950000000;
    before.last_observation.survival=1; before.last_observation.image_hz=20;
    before.residual_rms=std::numeric_limits<double>::infinity();
    ResetSnapshot after=before;
    after.host_ns+=100; after.generation=3; after.resets=1; after.state=State::Reinitializing;
    after.quality=0; after.flags=0; after.first_imu_pose=0;
    after.image_capture_ns=after.imu_capture_ns=after.solved_capture_ns=0;
    after.metrics_valid=false;
    for (const auto &line : {reset_event("before",3,123,true,pending,before,after,before),
                             reset_event("after",3,123,true,pending,before,after,after)}) {
        assert(line.find("\"previous_generation\":2,\"new_generation\":3")!=std::string::npos);
        assert(line.find("\"tracker_session\":42")!=std::string::npos);
        assert(line.find("imu_gap")!=std::string::npos && line.find("feature_queue_overflow")!=std::string::npos);
        assert(line.find("\"feature_count\":80,\"stereo_count\":13")!=std::string::npos);
        assert(line.find("\"residual_rms\":null")!=std::string::npos);
        assert(line.find("\"last_image_capture_ns\":")!=std::string::npos);
        assert(line.find("\"last_imu_capture_ns\":")!=std::string::npos);
    }
    assert(pending.reasons==before_request.reasons && pending.first.host_ns==before_request.first.host_ns);
    assert(reset_health_causes(before).find("residual_limit")!=std::string::npos);
    before.last_observation.stereo=9;
    assert(reset_health_causes(before).find("low_stereo")!=std::string::npos);
    before.imu_capture_ns=900000000;
    assert(reset_health_causes(before).find("latest_imu_unavailable")!=std::string::npos);
    assert(reset_health_causes(after)=="not_initialized");
    assert(reset_reason_names(ResetStartup)=="startup" && reset_reason_names(ResetShutdown)=="shutdown");
    std::cout << "PASS: reset reasons coalesce; first/last trigger values survive; snapshots preserve epochs, metrics and valid JSON numbers\n";
}
