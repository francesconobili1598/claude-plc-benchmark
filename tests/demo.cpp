// Demo trace for the video (added after the freeze, NOT part of the score).
//
// One run of a program on the station: 10 boxes, 120 mm apart; the e-stop is pressed
// 8 scans into the second push, held 0.8 s, released; then Reset and Start, and the run goes on.
// Prints one CSV row per 10 ms scan (same columns as bench.cpp --trace) plus an event column.
//
// Usage: demo > trace.csv

#include "source.hpp"
#include <cstdio>
#include <memory>

using namespace strucpp;
static const long long SCAN_NS = 10000000LL;

struct Demo {
    SIM_RIG rig;
    long long scans = 0;
    const char* event = "";
    void scan() {
        __CURRENT_TIME_NS += SCAN_NS;
        rig();
        ++scans;
        auto& p = rig.PLANT;
        std::printf("%lld,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.1f",
            scans, event, (int)rig.START_PRESSED, (int)rig.STOP_PRESSED, (int)rig.RESET_PRESSED,
            (int)rig.ESTOP_PRESSED, (int)rig.GUARD_OPEN,
            (int)rig.CONVEYOR, (int)rig.PUSHER, (int)rig.GREEN, (int)rig.AMBER, (int)rig.RED,
            (int)rig.FAULT, (int)p.PE_ENTRY, (int)p.PE_LOW, (int)p.PE_HIGH, (int)p.PE_PUSHER,
            (int)p.PUSHER_RETRACTED, (int)p.PUSHER_EXTENDED,
            (int)rig.LANEA_OK + (int)rig.LANEA_WRONG, (int)rig.LANEB_OK + (int)rig.LANEB_WRONG,
            (double)p.PUSHER_POS);
        for (int i = 1; i <= 12; ++i) {
            auto& b = p.BOXES[i];
            if (b.ACTIVE) std::printf(",%d:%.1f:%d", i, (double)b.X, (int)b.TALL);
        }
        std::printf("\n");
        event = "";
    }
    void run(int n) { for (int i = 0; i < n; ++i) scan(); }
    void press(IEC_BOOL& b, const char* ev, int hold = 20) { b = true; event = ev; run(hold); b = false; }
};

int main() {
    auto d = std::make_unique<Demo>();
    auto& r = d->rig;
    std::printf("scan,event,start,stop,reset,estop,guard_open,conveyor,pusher,green,amber,red,fault,"
                "pe_entry,pe_low,pe_high,pe_pusher,retracted,extended,laneA,laneB,pusher_pos,boxes\n");
    const int tall[10] = {0, 1, 0, 1, 1, 0, 1, 0, 0, 1};
    for (int i = 0; i < 10; ++i) r.FEED_TALL[i + 1] = tall[i] != 0;
    r.FEED_COUNT = 10;
    r.FEED_GAP = 120.0;
    d->run(20);
    d->press(r.START_PRESSED, "start");
    int pushes = 0;
    bool prev = false;
    bool estop_done = false;
    for (int k = 0; k < 6000; ++k) {
        bool now = r.PUSHER;
        if (now && !prev) ++pushes;
        prev = now;
        if (!estop_done && pushes == 2) {
            d->run(8);
            r.ESTOP_PRESSED = true; d->event = "estop";
            d->run(80);
            r.ESTOP_PRESSED = false; d->event = "estop_release";
            d->run(40);
            d->press(r.RESET_PRESSED, "reset");
            d->run(20);
            d->press(r.START_PRESSED, "start");
            estop_done = true;
            prev = r.PUSHER;
            continue;
        }
        if (r.LANEA_OK + r.LANEB_OK + r.LANEA_WRONG + r.LANEB_WRONG >= 10) break;
        d->scan();
    }
    d->run(50);
    return 0;
}
