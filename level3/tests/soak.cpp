// Soak test for Level 3 (NOT part of the score): the Level 2 soak plus 15% underweight boxes.
//
// Same plant, same 10 ms scan as bench.cpp, but long random runs: random destinations
// (35% lane 1, 45% lane 2, 20% no read) on both infeeds, random gaps between 50 and 400 mm,
// an operator who empties the chute and the bin before they fill up, and, depending on the
// scenario, random Stop/Start, e-stop/Reset/Start or guard/Reset/Start interruptions.
// Checks, every scan, that nothing that must never happen does (boxes touching, collisions,
// bad pushes, lane 1 moving with the robot in, overflows, wrong lanes, unexpected faults), and
// at the end that every box arrived and every counter matches.
//
// Usage: soak SEED BOXES   prints one line per scenario

#include "source.hpp"
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <memory>

using namespace strucpp;
static const long long SCAN_NS = 10000000LL;

struct Soak {
    ZZSIM_CELLRIG rig;
    std::mt19937 rng;
    int boxes_total = 0, spawned = 0;
    long long scans = 0;
    std::string fail;
    int interruptions = 0;

    Soak(unsigned seed, int n) : rng(seed), boxes_total(n) {}
    double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
    int dest() { double u = uni(0, 1); int d = u < 0.35 ? 1 : (u < 0.80 ? 2 : 0); return uni(0, 1) < 0.15 ? d + 10 : d; }

    void feed() {
        // one box at a time per infeed, each with its own random destination; random gap
        if (rig.FEDA >= rig.FEEDA_COUNT) {
            if (spawned < boxes_total) { rig.FEEDA_DEST[1] = dest(); rig.FEEDA_COUNT = 1; rig.FEDA = 0; rig.FEED_GAP = uni(50, 400); ++spawned; }
            else rig.FEEDA_COUNT = 0;
        }
        if (rig.FEDB >= rig.FEEDB_COUNT) {
            if (spawned < boxes_total) { rig.FEEDB_DEST[1] = dest(); rig.FEEDB_COUNT = 1; rig.FEDB = 0; rig.FEED_GAP = uni(50, 400); ++spawned; }
            else rig.FEEDB_COUNT = 0;
        }
    }
    bool all_fed() { return spawned >= boxes_total && rig.FEDA >= rig.FEEDA_COUNT && rig.FEDB >= rig.FEEDB_COUNT; }
    void scan(bool allow_safety_fault) {
        feed();
        __CURRENT_TIME_NS += SCAN_NS;
        rig();
        ++scans;
        auto& p = rig.PLANT;
        int f = rig.CTRL.FAULT_CODE;
        if (!fail.empty()) return;
        std::string at = " at scan " + std::to_string(scans);
        if (f != 0 && !(allow_safety_fault && (f == 1 || f == 2))) fail = "unexpected fault code " + std::to_string(f) + at;
        else if (p.COLLISIONS) fail = "collision at the merge" + at;
        else if (p.TOUCHES) fail = "boxes touched" + at;
        else if (p.ZONE_DOUBLE) fail = "two boxes in one zone" + at;
        else if (p.BAD_PUSH) fail = "bad push" + at;
        else if (p.BELT_WHILE_OUT) fail = "sorter ran with a pusher out" + at;
        else if (p.ZONE4_ALONE) fail = "Zone 4 drove a box onto the stopped sorter" + at;
        else if (p.LANE1_WHILE_ROBOT) fail = "lane 1 ran with the robot in the zone" + at;
        else if (p.LANE1_OVERFLOW || p.LANE2_OVERFLOW || p.REJECT_OVERFLOW) fail = "overflow" + at;
        else if (p.LANE1_WRONG || p.LANE2_WRONG) fail = "box in the wrong lane" + at;
        else if (p.EMPTY_PICKS) fail = "robot sent to an empty pick position" + at;
        else if (p.UNWEIGHED) fail = "a box left Zone 3 unweighed" + at;
    }
    void run(int n, bool safety) { for (int i = 0; i < n; ++i) scan(safety); }
    void press(IEC_BOOL& b, int hold, bool safety) { b = true; run(hold, safety); b = false; run(5, safety); }
};

static std::string scenario(unsigned seed, int n, int kind) {
    auto s = std::make_unique<Soak>(seed * 10 + kind, n);
    s->run(20, false);
    s->press(s->rig.START_PRESSED, 20, false);
    s->run(300, false);
    long long limit = 60000LL + 600LL * n;
    long long next_event = s->scans + (long long)s->uni(500, 3000);
    auto& p = s->rig.PLANT;
    auto& o = s->rig.CTRL;
    while (s->fail.empty() && s->scans < limit &&
           (!s->all_fed() || p.LINE_BOXES > 0 || p.LANE1_BOXES > 0)) {
        if (kind != 0 && s->scans >= next_event) {
            ++s->interruptions;
            bool safety = (kind == 2 || kind == 3);
            if (kind == 1) {
                s->press(s->rig.STOP_PRESSED, 20, false);
                s->run((int)s->uni(50, 300), false);
            } else {
                IEC_BOOL& b = (kind == 2) ? s->rig.ESTOP_PRESSED : s->rig.GUARD_SORTER_OPEN;
                b = true;
                s->run((int)s->uni(20, 200), true);
                b = false;
                s->run((int)s->uni(20, 200), true);
                s->press(s->rig.RESET_PRESSED, 20, true);
                if (s->fail.empty() && o.FAULT_CODE != 0) s->fail = "Reset did not clear the safety fault";
            }
            s->press(s->rig.START_PRESSED, 20, safety);
            s->run(300, false);
            if (s->fail.empty() && o.MACHINE_STATE != 2) s->fail = "cell did not restart after Start";
            next_event = s->scans + (long long)s->uni(500, 3000);
        } else {
            s->scan(false);
        }
    }
    if (s->fail.empty() && s->scans >= limit) s->fail = "run did not finish";
    s->run(300, false);  // let the robot finish its last handshake
    int arrived = p.LANE1_OK + p.LANE2_OK + p.REJECT_NOREAD + p.REJECT_SORTABLE + p.REJECT_UNDER;
    if (s->fail.empty() && arrived != s->spawned) s->fail = "boxes missing";
    if (s->fail.empty() && (o.COUNT_LANE1 != p.LANE1_OK || o.COUNT_LANE2 != p.LANE2_OK ||
                            o.COUNT_REJECT != p.REJECT_NOREAD + p.REJECT_SORTABLE + p.REJECT_UNDER || o.COUNT_REROUTED != p.REJECT_SORTABLE
                            || o.COUNT_UNDERWEIGHT != p.REJECT_UNDER))
        s->fail = "counters do not match the boxes: l1 " + std::to_string((int)o.COUNT_LANE1) + "/" + std::to_string((int)p.LANE1_OK)
                + " l2 " + std::to_string((int)o.COUNT_LANE2) + "/" + std::to_string((int)p.LANE2_OK)
                + " rej " + std::to_string((int)o.COUNT_REJECT) + "/" + std::to_string((int)(p.REJECT_NOREAD + p.REJECT_SORTABLE))
                + " rer " + std::to_string((int)o.COUNT_REROUTED) + "/" + std::to_string((int)p.REJECT_SORTABLE);
    char buf[400];
    const char* names[] = {"clean", "stop-start", "e-stop", "guard"};
    std::snprintf(buf, sizeof buf, "%s %s boxes=%d lane1=%d lane2=%d noread=%d rerouted=%d underweight=%d interruptions=%d sim_min=%.1f %s",
                  names[kind], s->fail.empty() ? "PASS" : "FAIL", s->spawned, (int)p.LANE1_OK, (int)p.LANE2_OK,
                  (int)p.REJECT_NOREAD, (int)p.REJECT_SORTABLE, (int)p.REJECT_UNDER, s->interruptions, s->scans / 6000.0, s->fail.c_str());
    return buf;
}

int main(int argc, char** argv) {
    unsigned seed = argc > 1 ? (unsigned)std::atoi(argv[1]) : 1;
    int n = argc > 2 ? std::atoi(argv[2]) : 200;
    for (int k = 0; k < 4; ++k) std::printf("%s\n", scenario(seed, n, k).c_str());
    return 0;
}
