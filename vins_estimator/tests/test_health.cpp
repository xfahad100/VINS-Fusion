#include "navbridge/health.hpp"
#include "navbridge/sensors.hpp"
#include <cassert>
#include <iostream>
using namespace navbridge;
int main() {
    // The idle path observes freshness; it cannot turn a fresh measurement
    // into a bad estimator observation, nor advance warmup without a solve.
    HealthMachine idle;
    idle.update(0,true,true,true);
    assert(idle.check_idle(3,true,true,true)==HealthMachine::IdleAction::None);
    assert(idle.state==State::Warming);
    idle.update(3.01,true,true,true);
    assert(idle.state==State::Healthy);
    for (int j=1;j<=200;++j) {
        const double t=3.01+.05*j;
        idle.update(t,true,true,true);
        assert(idle.check_idle(t+.001,true,true,true)==HealthMachine::IdleAction::None);
        assert(idle.state==State::Healthy && idle.generation==0);
    }
    assert(idle.check_idle(14,true,true,false)==HealthMachine::IdleAction::Status);
    assert(idle.state==State::Degraded);
    assert(idle.check_idle(16.01,false,true,false)==HealthMachine::IdleAction::Reset);
    idle.reset();
    assert(idle.generation==1 && idle.resets==1);
    assert(timestamp_recent(100,90,20));
    assert(!timestamp_recent(100,80,20) && !timestamp_recent(100,101,20));
    assert(timestamp_pending(10000000,11000000));
    assert(!timestamp_pending(10000000,12000001));
    assert(!elapsed_since(10000000,11000000,2000000000ULL));
    HealthMachine m;
    m.update(0, false, false, false);
    assert(m.state == State::Waiting);
    m.update(1, true, false, true);
    assert(m.state == State::Initializing);
    m.update(2, true, true, true);
    m.update(4.01, true, true, true);
    assert(m.state == State::Healthy);
    assert(!m.update(4.02, true, true, false));
    assert(m.state == State::Degraded && m.resets == 0);
    m.update(4.03, true, true, true);
    m.update(6.04, true, true, true);
    assert(m.state == State::Healthy);
    m.update(7, false, true, false);
    assert(!m.update(8, false, true, false));
    assert(m.update(9.1, false, true, false));
    assert(m.state == State::Failed);
    m.reset();
    assert(m.resets == 1 && m.generation == 1 && m.state == State::Reinitializing);
    m.update(10, true, false, true);
    m.update(11, true, true, true);
    m.update(13.01, true, true, true);
    assert(m.state == State::Healthy);
    assert(m.update(14, true, true, true, true));
    m.reset();
    assert(m.resets == 2 && m.generation == 2);
    Header h;
    h.session = 10;
    h.sequence = 1;
    h.kind = Kind::Features;
    h.flags = CameraOK | ImuOK | ClockOK;
    h.sensor_ns = 100;
    h.capture_ns = 1000;
    h.sent_ns = 1001;
    Features f;
    f.stats.tracked = 3;
    f.stats.stereo = 3;
    for (int i = 0; i < 3; ++i) {
        Feature x;
        x.id = i;
        x.left[0] = 0.1 * i;
        x.right[0] = 0.1 * i - 0.05;
        x.depth = 1 + i;
        f.points.push_back(x);
    }
    auto data = encode(h, f);
    Packet p;
    std::string why;
    assert(decode(data.data(), data.size(), p, why));
    assert(p.features.points.size() == 3);
    assert(p.features.points[2].id == 2);
    assert(p.features.points[2].left[0] == 0.2);
    data.resize(data.size() - 1);
    assert(!decode(data.data(), data.size(), p, why));
    assert(!valid_interval(0));
    assert(!valid_interval(-.01));
    assert(valid_interval(.005));
    std::cout << "PASS: health initialization, recovery hysteresis, one-frame loss, sustained "
                 "loss, reset generations, multi-feature decode, intervals\n";
}
