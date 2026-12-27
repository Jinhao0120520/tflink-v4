#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>
#include "../src/h7_pressure_observer.h"
#include "../src/h7_mavlink/h7_ground_dialect/mavlink.h"

int main() {
    // An independent pymavlink common/v2.0 encoder provided this #29 frame.
    const uint8_t wire[] = {
        0xfd,0x0e,0,0,9,42,1,29,0,0,0xe8,3,0,0,0,0xf4,0x7d,0x44,0,0,0,0,0x8c,0x0a,0x14,0x99
    };
    mavlink_message_t msg{};
    mavlink_status_t status{};
    unsigned parsed = 0;
    for (uint8_t b : wire) parsed += mavlink_parse_char(MAVLINK_COMM_0,b,&msg,&status);
    assert(parsed == 1 && msg.msgid == 29 && msg.sysid == 42 && msg.compid == 1);
    mavlink_scaled_pressure_t decoded{};
    mavlink_msg_scaled_pressure_decode(&msg,&decoded);
    assert(decoded.time_boot_ms == 1000 && decoded.press_abs == 1015.8125f);
    assert(MAVLINK_MSG_ID_SCALED_PRESSURE_CRC == 115);
    for (unsigned i = 0; i < sizeof(wire); ++i) {
        const uint8_t b = i == 15 ? wire[i] ^ 1U : wire[i];
        assert(!mavlink_parse_char(MAVLINK_COMM_0,b,&msg,&status));
    }
    const uint8_t ids[] = {0,4,29,31,65,76,84,100,102};
    const uint8_t crc[] = {50,237,115,246,118,152,143,175,158};
    for (unsigned i = 0; i < sizeof(ids); ++i) assert(mavlink_get_msg_entry(ids[i])->crc_extra == crc[i]);
    assert(mavlink_get_msg_entry(331)->crc_extra == 91);

    H7PressureObserver o;
    char v[20], boot[16], age[16];
    assert(!o.requestDue(1000));
    o.format(1000,"null",v,boot,age);
    assert(!std::strcmp(v,"null") && !std::strcmp(boot,"null") && !std::strcmp(age,"null"));
    o.heartbeat(42,100);
    assert(!o.pressure(42,1,1000,1015,100)); // no valid H7 clock yet
    o.attitudeClock(42,1000,100);
    assert(!o.pressure(41,1,1000,1015,101) && !o.pressure(42,2,1000,1015,101));
    assert(!o.pressure(42,1,1000,0,101));
    assert(!o.pressure(42,1,1000,std::numeric_limits<float>::infinity(),101));
    assert(o.pressure(42,1,decoded.time_boot_ms,decoded.press_abs,100));
    assert(!o.pressure(42,1,1000,1000,101));
    assert(!o.pressure(42,1,999,1000,102));
    o.format(110,"",v,boot,age);
    assert(!std::strcmp(v,"1015.8125") && !std::strcmp(boot,"1000") && !std::strcmp(age,"10"));
    assert(!o.requestDue(360) && !o.fresh(1601));
    o.format(1601,"",v,boot,age);
    assert(!*v && !std::strcmp(boot,"1000") && !std::strcmp(age,"1501"));
    assert(o.requestDue(1601) && !o.requestDue(1610));
    o.heartbeat(42,3200); // previous heartbeat was >3 seconds ago
    o.attitudeClock(42,10000,3200);
    assert(!o.pressure(42,1,8000,1000,3200));  // stale source time on arrival
    assert(o.pressure(42,1,10000,1016,3200));
    o.attitudeClock(42,9870,3220);
    o.attitudeClock(42,9940,3250); // two slightly late, advancing samples are not a reboot
    assert(o.fresh(3250) && !o.pressure(42,1,9950,1100,3260));
    o.format(3260,"",v,boot,age);
    assert(!std::strcmp(boot,"10000") && !std::strcmp(v,"1016"));
    o.attitudeClock(42,5500,3265);
    o.attitudeClock(42,5550,3275); // rollback too old to belong to a newly started FC
    assert(!o.pressure(42,1,5560,1100,3280));
    o.attitudeClock(42,10100,3300);
    assert(o.fresh(3300) && !o.pressure(42,1,9980,1000,3300));
    o.attitudeClock(42,20,3350);
    assert(!o.pressure(42,1,20,1000,3350));
    o.attitudeClock(42,270,3600); // confirmed new FC boot with same sysid
    assert(o.pressure(42,1,270,1014.5f,3600));
    o.attitudeClock(42,10200,3650); // delayed old-boot frame cannot reactivate its epoch
    assert(!o.pressure(42,1,10200,1000,3650));
    assert(o.pressure(42,1,320,1014.6f,3650));
    o.heartbeat(43,3700); // source changed
    assert(!o.fresh(3700) && !o.pressure(42,1,321,1015,3700));
    H7PressureObserver paused;
    paused.heartbeat(1,100);
    paused.attitudeClock(1,26000,100);
    assert(paused.pressure(1,1,26000,1020,100) && paused.fresh(100));
    paused.format(6200,"",v,boot,age); // writer regained CPU 6.1 s after entering a DUMP
    assert(!*v && !std::strcmp(age,"6100") && !paused.fresh(6200));

    H7PressureObserver rollover;
    const uint32_t before = 0xffffff00U;
    rollover.heartbeat(1,before);
    rollover.attitudeClock(1,before,before);
    assert(rollover.pressure(1,1,before,1015,before));
    rollover.attitudeClock(1,20,20);
    assert(rollover.pressure(1,1,20,1015.1f,20));
    assert(!rollover.pressure(1,1,before,1015,25));
    assert(rollover.fresh(100));
    H7PressureObserver missing;
    unsigned requests = 0;
    for (uint32_t t = 0; t <= 30000; t += 50) {
        if (t % 1000 == 0) missing.heartbeat(1,t);
        if (missing.requestDue(t)) ++requests;
    }
    assert(requests == 5); // at seconds 1, 3, 7, 15, 23
    for (uint32_t period : {200U,250U}) {
        H7PressureObserver streaming;
        for (uint32_t t = 0; t <= 5000; t += 10) {
            if (t % 1000 == 0) streaming.heartbeat(1,t);
            if (t % 500 == 0) streaming.attitudeClock(1,t,t);
            if (t % period == 0) assert(streaming.pressure(1,1,t,1015,t));
            assert(!streaming.requestDue(t));
        }
    }
    H7PressureObserver responding;
    uint32_t responseDue = 0, lastResponse = 0;
    unsigned confirmed = 0;
    for (uint32_t t = 0; t <= 6000; t += 10) {
        if (t % 1000 == 0) responding.heartbeat(1,t);
        if (t % 500 == 0) responding.attitudeClock(1,t,t);
        if (responseDue && t == responseDue) {
            assert(responding.pressure(1,1,t,1015,t));
            if (confirmed) assert(t - lastResponse >= 250 && t - lastResponse <= 330);
            ++confirmed;
            responseDue = 0;
            lastResponse = t;
        }
        if (responding.requestDue(t)) responseDue = t + 10;
    }
    assert(confirmed >= 15); // >=3 Hz after the startup discovery interval
    std::puts("pressure wire, source, time, validity, requests and output cases passed");
}
