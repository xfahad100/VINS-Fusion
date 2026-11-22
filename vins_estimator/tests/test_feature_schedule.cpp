#include "navbridge/feature_schedule.hpp"
#include <cassert>
using namespace navbridge;
int main() {
    Header old, next;
    old.session=next.session=12;old.sensor_ns=1000000000;
    next.sensor_ns=1100000000;next.capture_ns=1950000000;
    const uint64_t now=2000000000,age=200000000,gap=150000000;
    assert(select_recent_feature(next,old,now,age,gap,true));
    assert(!select_recent_feature(next,old,now,age,gap,false));
    next.sensor_ns=1150000000;
    assert(select_recent_feature(next,old,now,age,gap,true));
    ++next.sensor_ns;assert(!select_recent_feature(next,old,now,age,gap,true));
    next.sensor_ns=1100000000;next.capture_ns=1799999999;
    assert(!select_recent_feature(next,old,now,age,gap,true));
    next.capture_ns=now+1;assert(!select_recent_feature(next,old,now,age,gap,true));
    next.capture_ns=1950000000;next.session=13;
    assert(!select_recent_feature(next,old,now,age,gap,true));
    next.session=12;next.generation=1;
    assert(!select_recent_feature(next,old,now,age,gap,true));
    next.generation=0;next.resets=1;
    assert(!select_recent_feature(next,old,now,age,gap,true));
}
