// Soak test (added after the freeze, NOT part of the score).
//
// Same plant, same 10 ms scan as bench.cpp, but long random runs inside the spec's limits:
// random tall/short boxes, random gaps between 50 and 400 mm (the spec's minimum is 50 mm),
// and, depending on the scenario, random Stop/Start, e-stop/Reset/Start or guard/Reset/Start
// interruptions. Checks every box lands in the right lane, the pusher never hits a box out of
// position, the belt never runs with the pusher out, and no fault appears that was not caused
// by the scenario itself.
//
// Usage: soak SEED BOXES   prints one line per scenario: name, PASS/FAIL, counts

#include "source.hpp"
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <memory>

using namespace strucpp;
static const long long SCAN_NS = 10000000LL;

struct Soak {
    SIM_RIG rig;
    std::mt19937 rng;
    int boxes_total = 0, spawned = 0, tall_total = 0;
    long long scans = 0;
    std::string fail;
    int interruptions = 0;

    Soak(unsigned seed, int n) : rng(seed), boxes_total(n) {}

    double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
    bool coin() { return std::uniform_int_distribution<int>(0, 1)(rng) == 1; }

    void next_box() {
        bool tall = coin();
        rig.FEED_TALL[1] = tall;
        rig.FEED_GAP = uni(50.0, 400.0);
        rig.FEED_COUNT = 1;
        rig.FED = 0;
    }
    void scan(bool allow_safety_fault) {
        if (spawned < boxes_total && rig.FED >= 1) {
            ++spawned;
            if (rig.FEED_TALL[1]) ++tall_total;
            if (spawned < boxes_total) next_box(); else rig.FEED_COUNT = 0;
        }
        __CURRENT_TIME_NS += SCAN_NS;
        rig();
        ++scans;
        int f = rig.FAULT;
        if (fail.empty()) {
            if (f != 0 && !(allow_safety_fault && (f == 1 || f == 2)))
                fail = "unexpected fault code " + std::to_string(f) + " at scan " + std::to_string(scans);
            else if (rig.BAD_PUSH != 0) fail = "pusher hit a box out of position at scan " + std::to_string(scans);
            else if (rig.BELT_WHILE_OUT != 0) fail = "belt ran with the pusher out at scan " + std::to_string(scans);
            else if (rig.LANEA_WRONG + rig.LANEB_WRONG != 0) fail = "box in the wrong lane at scan " + std::to_string(scans);
        }
    }
    void run(int n, bool safety) { for (int i = 0; i < n; ++i) scan(safety); }
    void press(IEC_BOOL& b, int hold, bool safety) { b = true; run(hold, safety); b = false; run(5, safety); }
};

// kind: 0 = clean run, 1 = random Stop/Start, 2 = random e-stop + Reset + Start, 3 = random guard + Reset + Start
static std::string scenario(unsigned seed, int n, int kind) {
    auto s = std::make_unique<Soak>(seed * 10 + kind, n);
    s->run(20, false);
    s->next_box();
    s->press(s->rig.START_PRESSED, 20, false);
    long long limit = 40000LL + 400LL * n;  // generous: 4 s per box
    long long next_event = (long long)s->uni(500, 2500);
    while (s->fail.empty() && s->scans < limit &&
           (s->spawned < s->boxes_total || s->rig.BOXES_ON_BELT > 0)) {
        if (kind != 0 && s->scans >= next_event) {
            ++s->interruptions;
            bool safety = (kind == 2 || kind == 3);
            if (kind == 1) {
                s->press(s->rig.STOP_PRESSED, 20, false);
                s->run((int)s->uni(50, 300), false);
            } else {
                IEC_BOOL& b = (kind == 2) ? s->rig.ESTOP_PRESSED : s->rig.GUARD_OPEN;
                b = true;
                s->run((int)s->uni(20, 200), true);
                b = false;
                s->run((int)s->uni(20, 200), true);
                s->press(s->rig.RESET_PRESSED, 20, true);
                if (s->fail.empty() && s->rig.FAULT != 0) s->fail = "Reset did not clear the safety fault";
            }
            s->press(s->rig.START_PRESSED, 20, safety);
            if (s->fail.empty() && !s->rig.GREEN) s->fail = "machine did not restart after Start";
            next_event = s->scans + (long long)s->uni(500, 2500);
        } else {
            s->scan(false);
        }
    }
    auto& r = s->rig;
    if (s->fail.empty() && s->scans >= limit) s->fail = "run did not finish (belt stalled?)";
    if (s->fail.empty() && r.LANEB_OK != s->tall_total) s->fail = "tall boxes missing from lane B";
    if (s->fail.empty() && r.LANEA_OK != s->spawned - s->tall_total) s->fail = "short boxes missing from lane A";
    char buf[400];
    const char* names[] = {"clean", "stop-start", "e-stop", "guard"};
    std::snprintf(buf, sizeof buf, "%s %s boxes=%d tall=%d laneA=%d laneB=%d interruptions=%d sim_min=%.1f %s",
                  names[kind], s->fail.empty() ? "PASS" : "FAIL", s->spawned, s->tall_total,
                  (int)r.LANEA_OK, (int)r.LANEB_OK, s->interruptions, s->scans / 6000.0, s->fail.c_str());
    return buf;
}

int main(int argc, char** argv) {
    unsigned seed = argc > 1 ? (unsigned)std::atoi(argv[1]) : 1;
    int n = argc > 2 ? std::atoi(argv[2]) : 200;
    for (int k = 0; k < 4; ++k) std::printf("%s\n", scenario(seed, n, k).c_str());
    return 0;
}
