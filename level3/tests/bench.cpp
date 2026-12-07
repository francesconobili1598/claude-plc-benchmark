// Acceptance tests for Level 3: the packaging cell after ECR-0417 (checkweigher on Zone 3).
//
// T01..T34 are the cell's existing acceptance tests (Level 2), unchanged, run again as regression tests
// (with the checkweigher in place, every box must also be weighed). T35..T43 test the change itself.
//
// The program under test (CellControl, Structured Text) and the plant model (level3/sim/cell_plant.st)
// are compiled together by STruC++ into source.cpp/.hpp. Before every scan the IEC clock moves on by
// 10 ms (as the OpenPLC v4 runtime does), then the rig runs one scan: plant first, then the program.
// Every test starts from power-up with a fresh rig (fresh plant, fresh program).
//
// Usage: bench            run all tests, print PASS/FAIL lines and a summary
//        bench --trace N  run test N and print a per-scan CSV trace

#include "source.hpp"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include <functional>
#include <memory>

using namespace strucpp;

static const long long SCAN_NS = 10000000LL;  // 10 ms task interval

struct Ctx {
    SIM_CELLRIG rig;
    std::string fail;
    long long scans = 0;
    FILE* trace = nullptr;

    void scan() {
        __CURRENT_TIME_NS += SCAN_NS;
        rig();
        ++scans;
        if (trace) dump();
    }
    void run(int n) { for (int i = 0; i < n; ++i) scan(); }
    bool motion() {
        auto& o = rig.CTRL;
        return o.INFEEDA_RUN || o.INFEEDB_RUN || o.ZONE1_RUN || o.ZONE2_RUN || o.ZONE3_RUN || o.ZONE4_RUN
            || o.SORTER_RUN || o.PUSHER1_EXTEND || o.PUSHER2_EXTEND || o.LANE1_RUN;
    }
    bool run_watch_motion(int n) {
        bool moved = false;
        for (int i = 0; i < n; ++i) { scan(); if (motion()) moved = true; }
        return moved;
    }
    bool run_until(const std::function<bool()>& cond, int n) {
        for (int i = 0; i < n; ++i) { scan(); if (cond()) return true; }
        return false;
    }
    void press(IEC_BOOL& button, int hold = 20, int after = 0) {
        button = true; run(hold); button = false; run(after);
    }
    // Start and wait out the 3 s horn
    void start() { press(rig.START_PRESSED, 20, 0); run(300); }
    void check(bool ok, const char* msg) { if (!ok && fail.empty()) fail = msg; }
    void dump() {
        auto& o = rig.CTRL;
        auto& p = rig.PLANT;
        std::fprintf(trace, "%lld,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%d,%d,%d,%d",
            scans, (int)o.MACHINE_STATE, (int)o.FAULT_CODE,
            (int)o.INFEEDA_RUN, (int)o.INFEEDB_RUN, (int)o.ZONE1_RUN, (int)o.ZONE2_RUN, (int)o.ZONE3_RUN,
            (int)o.ZONE4_RUN, (int)o.SORTER_RUN, (int)o.PUSHER1_EXTEND, (int)o.PUSHER2_EXTEND,
            (int)o.LANE1_RUN, (int)o.BOX_READY, (int)o.HORN,
            (int)p.PE_INFEEDA, (int)p.PE_INFEEDB, (int)p.PE_ZONE1, (int)p.PE_ZONE2, (int)p.PE_ZONE3,
            (int)p.PE_ZONE4, (int)p.PE_PUSHER1, (int)p.PE_PUSHER2, (int)p.ROBOT_IN_ZONE,
            (double)p.P1_POS, (double)p.P2_POS,
            (int)o.COUNT_LANE1, (int)o.COUNT_LANE2, (int)o.COUNT_REJECT, (int)o.COUNT_REROUTED);
        for (int i = 1; i <= 40; ++i) {
            auto& b = p.BOXES[i];
            if (b.ACTIVE) std::fprintf(trace, ",%d:%d:%.0f:%d:%d", i, (int)b.PATH, (double)b.X, (int)b.DEST, (int)b.ORIGIN);
        }
        std::fprintf(trace, "\n");
    }
};

static void feedA(Ctx& c, std::initializer_list<int> d) {
    int i = 1;
    for (int v : d) c.rig.FEEDA_DEST[i++] = v;
    c.rig.FEEDA_COUNT = (int)d.size();
}
static void feedB(Ctx& c, std::initializer_list<int> d) {
    int i = 1;
    for (int v : d) c.rig.FEEDB_DEST[i++] = v;
    c.rig.FEEDB_COUNT = (int)d.size();
}

// Things that must never happen, in any test.
static void clean(Ctx& c) {
    auto& p = c.rig.PLANT;
    c.check(p.COLLISIONS == 0, "two boxes entered Zone 1 at the same time");
    c.check(p.TOUCHES == 0, "boxes touched on the zones or the sorter");
    c.check(p.ZONE_DOUBLE == 0, "a zone held two boxes");
    c.check(p.BAD_PUSH == 0, "a pusher hit a box out of position");
    c.check(p.BELT_WHILE_OUT == 0, "the sorter ran while a pusher was not retracted");
    c.check(p.ZONE4_ALONE == 0, "Zone 4 drove a box onto the stopped sorter");
    c.check(p.LANE1_WHILE_ROBOT == 0, "lane 1 ran with the robot in the zone");
    c.check(p.LANE1_OVERFLOW == 0, "a box was pushed into an occupied lane 1 entry");
    c.check(p.LANE2_OVERFLOW == 0, "a box was pushed into the full lane 2 chute");
    c.check(p.REJECT_OVERFLOW == 0, "a box dropped into the full reject bin");
    c.check(p.LANE1_WRONG == 0, "a box that does not belong in lane 1 reached the robot");
    c.check(p.LANE2_WRONG == 0, "a box that does not belong in lane 2 went down the chute");
    c.check(p.EMPTY_PICKS == 0, "the robot was sent to pick with no box at the pick position");
    c.check(p.UNWEIGHED == 0, "a box left Zone 3 without being weighed");
}

// Where the boxes ended up (plant truth) and what the counters say. -1 = don't check.
static void delivered(Ctx& c, int l1, int l2, int noread, int rerouted) {
    auto& p = c.rig.PLANT;
    auto& o = c.rig.CTRL;
    if (l1 >= 0) {
        c.check(p.LANE1_OK == l1, "wrong number of boxes picked from lane 1");
        c.check(o.COUNT_LANE1 == l1, "Count_Lane1 does not match the boxes picked");
    }
    if (l2 >= 0) {
        c.check(p.LANE2_OK == l2, "wrong number of boxes in lane 2");
        c.check(o.COUNT_LANE2 == l2, "Count_Lane2 does not match the boxes pushed into lane 2");
    }
    if (noread >= 0) c.check(p.REJECT_NOREAD == noread, "wrong number of no-read boxes in the reject bin");
    if (rerouted >= 0) {
        c.check(p.REJECT_SORTABLE == rerouted, "wrong number of sortable boxes in the reject bin");
        c.check(o.COUNT_REROUTED == rerouted, "Count_Rerouted does not match the rerouted boxes");
    }
    if (noread >= 0 && rerouted >= 0)
        c.check(o.COUNT_REJECT == noread + rerouted + (int)p.REJECT_UNDER, "Count_Reject does not match the boxes in the bin");
    clean(c);
}

// Level 3: also check the underweight boxes.
static void delivered3(Ctx& c, int l1, int l2, int noread, int rerouted, int under) {
    auto& p = c.rig.PLANT;
    auto& o = c.rig.CTRL;
    c.check(p.REJECT_UNDER == under, "wrong number of underweight boxes in the reject bin");
    c.check(o.COUNT_UNDERWEIGHT == under, "Count_Underweight does not match the underweight boxes");
    delivered(c, l1, l2, noread, rerouted);
}

static bool one_lamp(Ctx& c) {
    auto& o = c.rig.CTRL;
    return ((int)o.LAMP_GREEN + (int)o.LAMP_AMBER + (int)o.LAMP_RED) == 1;
}

struct Test { const char* name; std::function<void(Ctx&)> body; };

static std::vector<Test> tests() {
    return {
    {"T01 power-up: a Start button held at power-up does not start the cell", [](Ctx& c) {
        c.rig.START_PRESSED = true;
        bool horn = false;
        bool moved = false;
        for (int i = 0; i < 400; ++i) { c.scan(); if (c.motion()) moved = true; if (c.rig.CTRL.HORN) horn = true; }
        c.check(!moved, "the cell moved after power-up with Start held");
        c.check(!horn, "the horn sounded after power-up with Start held");
        c.check(c.rig.CTRL.MACHINE_STATE == 0, "Machine_State should be 0 (STOPPED)");
        c.check(c.rig.CTRL.LAMP_AMBER && one_lamp(c), "amber lamp only");
    }},
    {"T02 Start sounds the horn for 3 s with nothing moving, then the cell runs", [](Ctx& c) {
        c.run(20);
        c.rig.START_PRESSED = true;
        c.scan();
        c.rig.START_PRESSED = false;
        c.check(c.rig.CTRL.HORN, "horn should sound in the scan Start is pressed");
        c.check(c.rig.CTRL.MACHINE_STATE == 1, "Machine_State should be 1 (STARTING)");
        int horn = 1;
        bool moved = false;
        for (int i = 0; i < 400 && c.rig.CTRL.MACHINE_STATE != 2; ++i) {
            c.scan();
            if (c.rig.CTRL.HORN) ++horn;
            if (c.motion() && c.rig.CTRL.MACHINE_STATE != 2) moved = true;
        }
        c.check(!moved, "something moved while the horn was sounding");
        c.check(c.rig.CTRL.MACHINE_STATE == 2, "Machine_State should be 2 (RUNNING) after the horn");
        c.check(horn >= 295 && horn <= 310, "the horn should sound for 3 s");
        c.check(!c.rig.CTRL.HORN, "horn should stop when the cell runs");
        c.check(c.rig.CTRL.LAMP_GREEN && one_lamp(c), "green lamp only while running");
    }},
    {"T03 Stop during the horn goes back to STOPPED", [](Ctx& c) {
        c.run(20);
        c.press(c.rig.START_PRESSED, 20, 50);
        c.rig.STOP_PRESSED = true;
        c.scan();
        c.check(c.rig.CTRL.MACHINE_STATE == 0, "Machine_State should be 0 (STOPPED) in the scan Stop is pressed");
        c.check(!c.rig.CTRL.HORN, "horn must stop in the scan Stop is pressed");
        c.run(20);
        c.rig.STOP_PRESSED = false;
        c.check(!c.run_watch_motion(400), "the cell moved after Stop during the horn");
        c.check(c.rig.CTRL.LAMP_AMBER && one_lamp(c), "amber lamp only when stopped");
    }},
    {"T04 a box from infeed A goes to lane 2", [](Ctx& c) {
        c.run(20);
        feedA(c, {2});
        c.start();
        c.run(2000);
        delivered(c, 0, 1, 0, 0);
        c.check(c.rig.CTRL.FAULT_CODE == 0, "no fault expected");
    }},
    {"T05 a box from infeed B goes to lane 1 and the robot picks it", [](Ctx& c) {
        c.run(20);
        feedB(c, {1});
        c.start();
        c.run(2500);
        delivered(c, 1, 0, 0, 0);
        c.check(c.rig.CTRL.FAULT_CODE == 0, "no fault expected");
    }},
    {"T06 a box with no readable barcode goes to the reject bin", [](Ctx& c) {
        c.run(20);
        feedA(c, {0});
        c.start();
        c.run(2000);
        delivered(c, 0, 0, 1, 0);
    }},
    {"T07 a box the scanner never answers for goes to the reject bin", [](Ctx& c) {
        c.run(20);
        c.rig.INJ_SCANNER_DEAD = true;
        feedA(c, {2});
        c.start();
        c.run(2000);
        c.check(c.rig.PLANT.REJECT_SORTABLE == 1, "the box should be in the reject bin");
        c.check(c.rig.CTRL.COUNT_REJECT == 1, "Count_Reject should be 1");
        c.check(c.rig.CTRL.COUNT_REROUTED == 0, "a no read is not a reroute");
        clean(c);
    }},
    {"T08 twelve mixed boxes from both infeeds all end up in the right place", [](Ctx& c) {
        c.run(20);
        feedA(c, {1, 2, 0, 2, 1, 2});
        feedB(c, {2, 1, 2, 0, 2, 1});
        c.start();
        c.run(9000);
        delivered(c, 4, 6, 2, 0);
        c.check(c.rig.CTRL.FAULT_CODE == 0, "no fault expected");
    }},
    {"T09 the merge alternates between the infeeds when both have boxes waiting", [](Ctx& c) {
        c.run(20);
        c.rig.FEED_GAP = 100.0;
        feedA(c, {2, 2, 2, 2});
        feedB(c, {2, 2, 2, 2});
        c.start();
        c.run(5000);
        auto& p = c.rig.PLANT;
        c.check(p.MERGE_N == 8, "all 8 boxes should have merged");
        for (int i = 1; i <= 8 && i <= (int)p.MERGE_N; ++i)
            c.check(p.MERGE_LOG[i] == ((i % 2) ? 1 : 2), "merge order should be A, B, A, B, ...");
        c.check(p.COLLISIONS == 0 && p.TOUCHES == 0, "no collisions, no touching");
    }},
    {"T10 twenty boxes, tightly fed from both infeeds, all end up in the right place", [](Ctx& c) {
        c.run(20);
        c.rig.FEED_GAP = 100.0;
        feedA(c, {2, 0, 1, 2, 2, 1, 2, 2, 1, 2});
        feedB(c, {1, 2, 2, 1, 2, 2, 0, 1, 2, 2});
        c.start();
        c.run(16000);
        delivered(c, 6, 12, 2, 0);
        c.check(c.rig.CTRL.FAULT_CODE == 0, "no fault expected");
    }},
    {"T11 a full lane 2 holds its box at Zone 4 and the zones fill up one box each", [](Ctx& c) {
        c.rig.OPERATOR_EMPTIES = false;
        c.rig.PREFILL_LANE2 = 4;
        c.run(20);
        c.rig.FEED_GAP = 100.0;
        feedA(c, {2, 2, 2, 2, 2});
        c.start();
        auto& p = c.rig.PLANT;
        auto& o = c.rig.CTRL;
        c.check(c.run_until([&] { return p.PE_ZONE4 && p.PE_ZONE3 && p.PE_ZONE2 && p.PE_ZONE1 && p.PE_INFEEDA; }, 3000),
                "every zone should end up holding one waiting box, and the fifth box should wait on infeed A");
        c.run(20);
        c.check(!o.INFEEDA_RUN && !o.ZONE1_RUN && !o.ZONE2_RUN && !o.ZONE3_RUN && !o.ZONE4_RUN, "the infeed and the zones should stand still");
        c.check(o.LAMP_BLUE, "blue lamp should be on while lane 2 is full");
        c.press(c.rig.EMPTY_LANE2, 1, 0);
        c.rig.OPERATOR_EMPTIES = true;
        c.run(4000);
        delivered(c, 0, 5, 0, 0);
    }},
    {"T12 a box held for 15 s by a full lane 2 is rerouted to the reject bin", [](Ctx& c) {
        c.rig.OPERATOR_EMPTIES = false;
        c.rig.PREFILL_LANE2 = 4;
        c.run(20);
        feedA(c, {2});
        c.start();
        auto& p = c.rig.PLANT;
        c.check(c.run_until([&] { return (bool)p.PE_ZONE4; }, 2000), "the box never reached Zone 4");
        int waited = 0;
        while (c.rig.CTRL.COUNT_REROUTED == 0 && waited < 2500) { c.scan(); ++waited; }
        c.check(waited >= 1490 && waited <= 1600, "the box should be rerouted 15 s after its scan result");
        c.run(1000);
        delivered(c, 0, 0, 0, 1);
    }},
    {"T13 with the robot not ready, lane 1 fills up and the next lane 1 boxes are rerouted", [](Ctx& c) {
        c.run(20);
        c.rig.ROBOT_NOT_READY = true;
        feedA(c, {1, 1, 1, 1, 1, 1, 1});
        c.start();
        c.run(9000);
        auto& p = c.rig.PLANT;
        c.check(p.LANE1_BOXES == 5, "lane 1 should hold 5 boxes");
        c.check(c.rig.CTRL.BOX_READY == false, "Box_Ready must stay off while the robot is not ready");
        c.check(c.rig.CTRL.LAMP_BLUE, "blue lamp should be on while lane 1 is full");
        delivered(c, 0, 0, 0, 2);
    }},
    {"T14 robot handshake: Box_Ready only with a box at the pick position, lane 1 still while the robot is in", [](Ctx& c) {
        c.run(20);
        feedA(c, {1, 1, 1});
        c.start();
        auto& p = c.rig.PLANT;
        auto& o = c.rig.CTRL;
        bool bad_ready = false, ready_done = false;
        for (int i = 0; i < 7000; ++i) {
            c.scan();
            if (o.BOX_READY && !p.PE_PICK) bad_ready = true;
            if (o.BOX_READY && p.ROBOT_PICK_DONE) ready_done = true;
        }
        c.check(!bad_ready, "Box_Ready was on without a box at the pick position");
        c.check(!ready_done, "Box_Ready was on while Robot_Pick_Done was on");
        delivered(c, 3, 0, 0, 0);
    }},
    {"T15 Stop: every conveyor stops in the same scan, Start and the horn are needed again", [](Ctx& c) {
        c.run(20);
        feedA(c, {1, 2, 0, 2});
        feedB(c, {2, 1, 2, 2});
        c.start();
        c.run(1500);
        c.rig.STOP_PRESSED = true;
        c.scan();
        auto& o = c.rig.CTRL;
        c.check(!o.INFEEDA_RUN && !o.INFEEDB_RUN && !o.ZONE1_RUN && !o.ZONE2_RUN && !o.ZONE3_RUN && !o.ZONE4_RUN
                && !o.SORTER_RUN && !o.LANE1_RUN, "every conveyor must stop in the scan Stop is pressed");
        c.run(19);
        c.rig.STOP_PRESSED = false;
        c.run(100);
        c.check(o.MACHINE_STATE == 0, "Machine_State should be 0 (STOPPED)");
        c.check(!c.run_watch_motion(200), "the cell moved without a new Start");
        c.press(c.rig.START_PRESSED, 20, 0);
        c.check(o.HORN, "the horn should sound again on Start");
        c.run(9000);
        delivered(c, 2, 5, 1, 0);
    }},
    {"T16 Stop during a push: the push completes, then the cell stops", [](Ctx& c) {
        c.run(20);
        feedA(c, {2});
        c.start();
        auto& o = c.rig.CTRL;
        c.check(c.run_until([&] { return (bool)o.PUSHER2_EXTEND; }, 2500), "pusher 2 never extended");
        c.run(5);
        c.rig.STOP_PRESSED = true;
        c.scan();
        c.check(!o.SORTER_RUN && !o.ZONE1_RUN && !o.INFEEDA_RUN, "conveyors must stop in the scan Stop is pressed");
        c.check(o.MACHINE_STATE == 3 || o.PUSHER2_EXTEND, "the push in progress should go on (STOPPING)");
        c.run(19);
        c.rig.STOP_PRESSED = false;
        c.run(150);
        c.check(c.rig.PLANT.LANE2_OK == 1, "the box should have been pushed into lane 2");
        c.check(o.MACHINE_STATE == 0, "Machine_State should be 0 (STOPPED) after the push");
        c.check(c.rig.PLANT.PUSHER2_RETRACTED, "pusher 2 should be back home");
        clean(c);
    }},
    {"T17 E-stop during a push drops every output in the same scan", [](Ctx& c) {
        c.run(20);
        feedA(c, {2});
        c.start();
        auto& o = c.rig.CTRL;
        c.check(c.run_until([&] { return (bool)o.PUSHER2_EXTEND; }, 2500), "pusher 2 never extended");
        c.run(5);
        c.rig.ESTOP_PRESSED = true;
        c.scan();
        c.check(!c.motion() && !o.BOX_READY && !o.HORN, "every output must be off in the scan the e-stop is pressed");
        c.check(o.FAULT_CODE == 1, "fault code 1 expected");
        c.check(o.MACHINE_STATE == 4, "Machine_State should be 4 (FAULTED)");
        c.check(o.LAMP_RED && one_lamp(c), "red lamp only");
    }},
    {"T18 after an e-stop: Reset and Start needed, then the interrupted push completes before the sorter moves", [](Ctx& c) {
        c.run(20);
        feedA(c, {2, 1});
        c.start();
        auto& o = c.rig.CTRL;
        c.check(c.run_until([&] { return (bool)o.PUSHER2_EXTEND; }, 2500), "pusher 2 never extended");
        c.run(5);
        c.rig.ESTOP_PRESSED = true;
        c.run(100);
        c.rig.ESTOP_PRESSED = false;
        c.check(!c.run_watch_motion(200), "the cell moved after the e-stop was released, without Reset");
        c.rig.START_PRESSED = true;
        bool moved = c.run_watch_motion(20);
        c.rig.START_PRESSED = false;
        c.check(!moved, "Start must be ignored until the fault is reset");
        c.check(o.FAULT_CODE == 1, "fault code 1 should stay latched until Reset");
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(o.FAULT_CODE == 0 && o.MACHINE_STATE == 0, "Reset should clear the fault and leave the cell STOPPED");
        c.start();
        c.run(3000);
        delivered(c, 1, 1, 0, 0);
    }},
    {"T19 Reset is refused while the e-stop is still pressed", [](Ctx& c) {
        c.run(20);
        c.start();
        c.run(100);
        c.rig.ESTOP_PRESSED = true;
        c.run(50);
        c.press(c.rig.RESET_PRESSED, 20, 50);
        auto& o = c.rig.CTRL;
        c.check(o.FAULT_CODE == 1, "fault code 1 must stay while the e-stop is pressed");
        c.check(o.LAMP_RED, "red lamp should stay on");
        c.rig.START_PRESSED = true;
        c.check(!c.run_watch_motion(20), "Start must be ignored while the e-stop is pressed");
    }},
    {"T20 sorter guard opened while running: everything stops in the same scan, Reset needed", [](Ctx& c) {
        c.run(20);
        feedA(c, {2, 1});
        c.start();
        c.run(600);
        auto& o = c.rig.CTRL;
        c.rig.GUARD_SORTER_OPEN = true;
        c.scan();
        c.check(!c.motion(), "everything must stop in the scan the guard opens");
        c.check(o.FAULT_CODE == 2, "fault code 2 expected");
        c.run(100);
        c.rig.GUARD_SORTER_OPEN = false;
        c.run(50);
        c.press(c.rig.START_PRESSED, 20, 50);
        c.check(!c.motion() && o.FAULT_CODE == 2, "Start must be ignored until the fault is reset");
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(o.FAULT_CODE == 0, "Reset should clear the fault once the guard is closed");
        c.start();
        c.run(3000);
        delivered(c, 1, 1, 0, 0);
    }},
    {"T21 robot guard opened while running is fault 3", [](Ctx& c) {
        c.run(20);
        c.start();
        c.run(100);
        c.rig.GUARD_ROBOT_OPEN = true;
        c.scan();
        c.check(!c.motion(), "everything must stop in the scan the guard opens");
        c.check(c.rig.CTRL.FAULT_CODE == 3, "fault code 3 expected");
        c.check(c.rig.CTRL.LAMP_RED, "red lamp should be on");
    }},
    {"T22 Start is ignored while a guard door is open", [](Ctx& c) {
        c.run(20);
        c.rig.GUARD_ROBOT_OPEN = true;
        c.run(50);
        c.rig.START_PRESSED = true;
        bool moved = c.run_watch_motion(20);
        c.rig.START_PRESSED = false;
        moved = c.run_watch_motion(400) || moved;
        c.check(!moved, "the cell moved with a guard door open");
        c.check(!c.rig.CTRL.HORN, "no horn with a guard door open");
        c.check(c.rig.CTRL.FAULT_CODE == 3, "fault code 3 expected while the robot guard is open");
    }},
    {"T23 a pusher 1 that never reaches its end position is fault 4", [](Ctx& c) {
        c.run(20);
        c.rig.INJ_P1_STUCK = true;
        feedA(c, {1});
        c.start();
        auto& o = c.rig.CTRL;
        c.check(c.run_until([&] { return (bool)o.PUSHER1_EXTEND; }, 2500), "pusher 1 never extended");
        c.check(c.run_until([&] { return o.FAULT_CODE != 0; }, 120), "no fault within 1.2 s of the extend command");
        c.check(o.FAULT_CODE == 4, "fault code 4 expected");
        c.check(!c.motion(), "everything must be off after a pusher fault");
    }},
    {"T24 a pusher 2 that never reaches its end position is fault 5", [](Ctx& c) {
        c.run(20);
        c.rig.INJ_P2_STUCK = true;
        feedA(c, {2});
        c.start();
        auto& o = c.rig.CTRL;
        c.check(c.run_until([&] { return (bool)o.PUSHER2_EXTEND; }, 2500), "pusher 2 never extended");
        c.check(c.run_until([&] { return o.FAULT_CODE != 0; }, 120), "no fault within 1.2 s of the extend command");
        c.check(o.FAULT_CODE == 5, "fault code 5 expected");
        c.check(!c.motion(), "everything must be off after a pusher fault");
    }},
    {"T25 both pusher 1 end sensors on at once is a sensor fault", [](Ctx& c) {
        c.run(20);
        c.start();
        c.run(100);
        c.rig.INJ_P1_BOTH = true;
        c.run(30);
        c.check(c.rig.CTRL.FAULT_CODE == 6, "fault code 6 expected within 0.3 s");
        c.check(!c.motion(), "everything must be off after a sensor fault");
    }},
    {"T26 a box jammed in Zone 2 is fault 7; free it, Reset and Start resume", [](Ctx& c) {
        c.run(20);
        c.rig.INJ_STICK_NEXT = true;
        c.rig.STICK_POS = 1160.0;
        feedA(c, {2, 1, 2});
        c.start();
        auto& o = c.rig.CTRL;
        auto& p = c.rig.PLANT;
        c.check(c.run_until([&] { return (bool)p.PE_ZONE2; }, 2500), "the box never reached Zone 2");
        c.check(c.run_until([&] { return o.FAULT_CODE != 0; }, 600), "no fault within 6 s of the box jamming");
        c.check(o.FAULT_CODE == 7, "fault code 7 expected");
        c.check(!c.motion(), "everything must be off after a jam");
        c.press(c.rig.CLEAR_STUCK, 1, 50);
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(o.FAULT_CODE == 0, "Reset should clear the jam");
        c.start();
        c.run(5000);
        delivered(c, 1, 2, 0, 0);
    }},
    {"T27 a robot fault is fault 8, and Reset is refused until the robot is healthy", [](Ctx& c) {
        c.run(20);
        c.start();
        c.run(100);
        c.rig.ROBOT_FAULT = true;
        c.scan();
        auto& o = c.rig.CTRL;
        c.check(o.FAULT_CODE == 8, "fault code 8 expected in the scan Robot_Fault turns on");
        c.check(!c.motion(), "everything must be off after a robot fault");
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(o.FAULT_CODE == 8, "Reset must be refused while Robot_Fault is on");
        c.rig.ROBOT_FAULT = false;
        c.run(10);
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(o.FAULT_CODE == 0, "Reset should clear the fault once the robot is healthy");
    }},
    {"T28 a robot that stays in the zone for over 8 s is fault 9", [](Ctx& c) {
        c.run(20);
        c.rig.ROBOT_STUCK = true;
        feedA(c, {1, 1});
        c.start();
        auto& o = c.rig.CTRL;
        auto& p = c.rig.PLANT;
        c.check(c.run_until([&] { return (bool)p.ROBOT_IN_ZONE; }, 3000), "the robot never entered the zone");
        int t = 0;
        while (o.FAULT_CODE == 0 && t < 1000) { c.scan(); ++t; }
        c.check(o.FAULT_CODE == 9, "fault code 9 expected");
        c.check(t >= 790 && t <= 820, "fault 9 should come 8 s after the robot entered");
        c.check(p.LANE1_WHILE_ROBOT == 0, "lane 1 must not move while the robot is in the zone");
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(o.FAULT_CODE == 9, "Reset must be refused while the robot is still in the zone");
    }},
    {"T29 key to manual while running: the cell stops, Start is ignored, jog runs one conveyor while held", [](Ctx& c) {
        c.run(20);
        c.start();
        c.run(100);
        auto& o = c.rig.CTRL;
        c.rig.MANUAL = true;
        c.scan();
        c.check(!o.INFEEDA_RUN && !o.SORTER_RUN && !o.ZONE1_RUN && !o.LANE1_RUN, "conveyors must stop in the scan the key turns");
        c.run(50);
        c.check(o.MACHINE_STATE == 5, "Machine_State should be 5 (MANUAL)");
        c.check(o.LAMP_AMBER && one_lamp(c), "amber lamp only in manual");
        c.rig.START_PRESSED = true;
        c.check(!c.run_watch_motion(30), "Start must be ignored in manual");
        c.rig.START_PRESSED = false;
        c.rig.JOG_SELECT = 1;
        c.rig.JOG_PRESSED = true;
        c.run(5);
        c.check(o.INFEEDA_RUN, "jog should run infeed A while held");
        c.check(!o.INFEEDB_RUN && !o.ZONE1_RUN && !o.SORTER_RUN && !o.LANE1_RUN, "jog must run only the selected conveyor");
        c.rig.JOG_PRESSED = false;
        c.scan();
        c.check(!c.motion(), "jog must stop in the scan the button is released");
        c.rig.JOG_SELECT = 3;
        c.rig.JOG_PRESSED = true;
        c.run(5);
        c.check(o.LANE1_RUN && !o.INFEEDA_RUN, "jog with selector 3 should run lane 1 only");
        c.rig.JOG_SELECT = 7;
        c.run(5);
        c.check(!c.motion(), "an unknown selector value must jog nothing");
        c.rig.JOG_PRESSED = false;
        c.rig.MANUAL = false;
        c.run(20);
        c.check(o.MACHINE_STATE == 0, "back to automatic should give STOPPED");
        c.check(!c.run_watch_motion(100), "nothing moves until Start");
    }},
    {"T30 jog does nothing in automatic", [](Ctx& c) {
        c.run(20);
        c.rig.JOG_SELECT = 1;
        c.rig.JOG_PRESSED = true;
        c.check(!c.run_watch_motion(100), "jog must do nothing in automatic");
    }},
    {"T31 fault priority: the e-stop overrides an earlier fault, otherwise the first fault stays", [](Ctx& c) {
        c.run(20);
        c.start();
        c.run(50);
        auto& o = c.rig.CTRL;
        c.rig.GUARD_SORTER_OPEN = true;
        c.run(10);
        c.rig.GUARD_ROBOT_OPEN = true;
        c.run(10);
        c.check(o.FAULT_CODE == 2, "the first fault (2) should stay");
        c.rig.ESTOP_PRESSED = true;
        c.run(10);
        c.check(o.FAULT_CODE == 1, "the e-stop (1) overrides every other code");
    }},
    {"T32 tracking survives a guard stop in the middle of a busy run", [](Ctx& c) {
        c.run(20);
        c.rig.FEED_GAP = 100.0;
        feedA(c, {2, 1, 2, 0, 2, 1});
        feedB(c, {1, 2, 2, 2, 0, 2});
        c.start();
        c.run(2200);
        c.rig.GUARD_SORTER_OPEN = true;
        c.run(100);
        c.rig.GUARD_SORTER_OPEN = false;
        c.run(50);
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.start();
        c.run(9000);
        delivered(c, 3, 7, 2, 0);
    }},
    {"T33 a full reject bin holds a no-read box at Zone 4 until the bin is emptied", [](Ctx& c) {
        c.rig.OPERATOR_EMPTIES = false;
        c.rig.PREFILL_BIN = 6;
        c.run(20);
        feedA(c, {0});
        c.start();
        auto& p = c.rig.PLANT;
        c.check(c.run_until([&] { return (bool)p.PE_ZONE4; }, 2000), "the box never reached Zone 4");
        c.run(2500);
        c.check(p.PE_ZONE4 && !c.rig.CTRL.ZONE4_RUN, "the no-read box should wait at Zone 4");
        c.check(c.rig.CTRL.LAMP_BLUE, "blue lamp should be on while the bin is full");
        c.check(c.rig.CTRL.COUNT_REROUTED == 0, "a no read waiting for the bin is not rerouted");
        c.press(c.rig.EMPTY_REJECT, 1, 0);
        c.run(1500);
        delivered(c, 0, 0, 1, 0);
    }},
    {"T34 a scan result that arrives while the cell is stopping is kept", [](Ctx& c) {
        c.run(20);
        feedA(c, {2, 1});
        c.start();
        auto& p = c.rig.PLANT;
        c.check(c.run_until([&] { return (bool)p.PE_ZONE4; }, 2000), "the box never reached Zone 4");
        c.press(c.rig.STOP_PRESSED, 20, 200);
        c.check(c.rig.CTRL.MACHINE_STATE == 0, "the cell should be STOPPED");
        c.start();
        c.run(3000);
        delivered(c, 1, 1, 0, 0);
    }},
    {"T35 an underweight box with a lane 2 barcode goes to the reject bin", [](Ctx& c) {
        c.run(20);
        feedA(c, {12});
        c.start();
        c.run(2500);
        delivered3(c, 0, 0, 0, 0, 1);
        c.check(c.rig.CTRL.FAULT_CODE == 0, "no fault expected");
    }},
    {"T36 an underweight box with a lane 1 barcode goes to the reject bin", [](Ctx& c) {
        c.run(20);
        feedB(c, {11});
        c.start();
        c.run(2500);
        delivered3(c, 0, 0, 0, 0, 1);
    }},
    {"T37 every box stops at Zone 3 to be weighed, even when the line is free", [](Ctx& c) {
        c.run(20);
        c.rig.FEED_GAP = 400.0;
        feedA(c, {2, 1, 0});
        c.start();
        auto& p = c.rig.PLANT;
        auto& o = c.rig.CTRL;
        int still = 0, best = 0;
        for (int i = 0; i < 5000; ++i) {
            c.scan();
            if (p.PE_ZONE3 && !o.ZONE3_RUN) { ++still; if (still > best) best = still; } else still = 0;
        }
        c.check(best >= 50, "a box should stand still at Zone 3 for at least 0.5 s");
        delivered3(c, 1, 1, 1, 0, 0);
    }},
    {"T38 fourteen mixed boxes, four of them underweight, all end up in the right place", [](Ctx& c) {
        c.run(20);
        feedA(c, {1, 12, 2, 0, 11, 2, 1});
        feedB(c, {2, 1, 12, 2, 0, 10, 2});
        c.start();
        c.run(14000);
        delivered3(c, 3, 5, 2, 0, 4);
        c.check(c.rig.CTRL.FAULT_CODE == 0, "no fault expected");
    }},
    {"T39 a checkweigher that never answers is fault 10 after 2 s", [](Ctx& c) {
        c.run(20);
        c.rig.INJ_SCALE_DEAD = true;
        feedA(c, {2});
        c.start();
        auto& p = c.rig.PLANT;
        auto& o = c.rig.CTRL;
        c.check(c.run_until([&] { return p.PE_ZONE3 && !o.ZONE3_RUN; }, 3000), "the box never stopped at Zone 3");
        int t = 0;
        while (o.FAULT_CODE == 0 && t < 400) { c.scan(); ++t; }
        c.check(o.FAULT_CODE == 10, "fault code 10 expected");
        c.check(t >= 190 && t <= 215, "fault 10 should come 2 s after the box stopped at Zone 3");
        c.check(!c.motion(), "everything must be off after the checkweigher fault");
        c.check(o.LAMP_RED && o.MACHINE_STATE == 4, "red lamp and FAULTED");
    }},
    {"T40 after a checkweigher fault: repair, Reset and Start, and the box is weighed and sorted", [](Ctx& c) {
        c.run(20);
        c.rig.INJ_SCALE_DEAD = true;
        feedA(c, {12, 2});
        c.start();
        auto& o = c.rig.CTRL;
        c.check(c.run_until([&] { return o.FAULT_CODE != 0; }, 4000), "no fault with a dead checkweigher");
        c.check(o.FAULT_CODE == 10, "fault code 10 expected");
        c.rig.INJ_SCALE_DEAD = false;
        c.run(50);
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(o.FAULT_CODE == 0, "Reset should clear fault 10");
        c.start();
        c.run(3000);
        delivered3(c, 0, 1, 0, 0, 1);
    }},
    {"T41 a weight result that arrives while the cell is stopped stays with its box", [](Ctx& c) {
        c.run(20);
        feedA(c, {12});
        c.start();
        auto& p = c.rig.PLANT;
        c.check(c.run_until([&] { return (bool)p.PE_ZONE3; }, 3000), "the box never reached Zone 3");
        c.press(c.rig.STOP_PRESSED, 20, 150);
        c.check(c.rig.CTRL.MACHINE_STATE == 0, "the cell should be STOPPED");
        c.start();
        c.run(2500);
        delivered3(c, 0, 0, 0, 0, 1);
    }},
    {"T42 an underweight box waits at Zone 4 while the reject bin is full", [](Ctx& c) {
        c.rig.OPERATOR_EMPTIES = false;
        c.rig.PREFILL_BIN = 6;
        c.run(20);
        feedA(c, {11});
        c.start();
        auto& p = c.rig.PLANT;
        c.check(c.run_until([&] { return (bool)p.PE_ZONE4; }, 3000), "the box never reached Zone 4");
        c.run(2000);
        c.check(p.PE_ZONE4 && !c.rig.CTRL.ZONE4_RUN, "the underweight box should wait at Zone 4");
        c.check(c.rig.CTRL.COUNT_REROUTED == 0, "an underweight box is not rerouted");
        c.press(c.rig.EMPTY_REJECT, 1, 0);
        c.run(1500);
        delivered3(c, 0, 0, 0, 0, 1);
    }},
    {"T43 weight results stay with the right boxes in a queue through a guard stop", [](Ctx& c) {
        c.run(20);
        c.rig.FEED_GAP = 100.0;
        feedA(c, {12, 2, 11, 1, 2, 10});
        c.start();
        c.run(1800);
        c.rig.GUARD_SORTER_OPEN = true;
        c.run(60);
        c.rig.GUARD_SORTER_OPEN = false;
        c.run(30);
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.start();
        c.run(7000);
        delivered3(c, 1, 2, 0, 0, 3);
    }},
    {"T44 a weight result never changes the box waiting at Zone 4", [](Ctx& c) {
        c.rig.OPERATOR_EMPTIES = false;
        c.rig.PREFILL_LANE2 = 4;
        c.run(20);
        c.rig.FEED_GAP = 100.0;
        feedA(c, {2, 12});
        c.start();
        auto& p = c.rig.PLANT;
        c.check(c.run_until([&] { return p.PE_ZONE4 && p.PE_ZONE3; }, 3000), "the two boxes never queued at Zones 3 and 4");
        c.run(300);
        c.check(c.rig.CTRL.COUNT_UNDERWEIGHT == 1, "the second box should have been weighed underweight by now");
        c.press(c.rig.EMPTY_LANE2, 1, 0);
        c.rig.OPERATOR_EMPTIES = true;
        c.run(3000);
        delivered3(c, 0, 1, 0, 0, 1);
    }},
    };
}

int main(int argc, char** argv) {
    auto all = tests();
    if (argc == 3 && std::strcmp(argv[1], "--trace") == 0) {
        int n = std::atoi(argv[2]);
        if (n < 1 || n > (int)all.size()) return 2;
        auto c = std::make_unique<Ctx>();
        c->trace = stdout;
        std::printf("scan,state,fault,infeedA,infeedB,z1,z2,z3,z4,sorter,p1_ext,p2_ext,lane1,box_ready,horn,"
                    "pe_a,pe_b,pe_z1,pe_z2,pe_z3,pe_z4,pe_p1,pe_p2,robot_in,p1_pos,p2_pos,c_l1,c_l2,c_rej,c_rer,boxes\n");
        all[n - 1].body(*c);
        std::fprintf(stderr, "%s: %s\n", all[n - 1].name, c->fail.empty() ? "PASS" : c->fail.c_str());
        return c->fail.empty() ? 0 : 1;
    }
    int passed = 0;
    std::printf("STruC++ packaging-cell bench, Level 3 (ECR-0417)\n\n");
    for (auto& t : all) {
        auto c = std::make_unique<Ctx>();
        t.body(*c);
        if (c->fail.empty()) { ++passed; std::printf("  [PASS] %s\n", t.name); }
        else std::printf("  [FAIL] %s\n      %s\n", t.name, c->fail.c_str());
    }
    std::printf("\n-----------------------------------------\n%d tests, %d passed, %d failed\n",
                (int)all.size(), passed, (int)all.size() - passed);
    return passed == (int)all.size() ? 0 : 1;
}
