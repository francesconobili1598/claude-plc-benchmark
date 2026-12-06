// Frozen acceptance tests for the sorting station.
//
// The program under test (SorterControl, Structured Text) and the plant model
// (sim/sorter_plant.st) are compiled together by STruC++ into source.cpp/.hpp.
// This file drives them like a PLC task: before every scan the IEC clock moves
// on by 10 ms (the same thing the OpenPLC v4 runtime does), then the rig runs
// one scan: plant first, then the program under test.
//
// Every test starts from power-up with a fresh rig (fresh plant, fresh program).
//
// Usage: bench            run all tests, print PASS/FAIL lines and a summary
//        bench --trace N  run test N and print a per-scan CSV trace (for the video)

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
    SIM_RIG rig;
    std::string fail;
    long long scans = 0;
    FILE* trace = nullptr;

    void scan() {
        __CURRENT_TIME_NS += SCAN_NS;
        rig();
        ++scans;
        if (trace) dump();
    }
    void run(int n) { for (int i = 0; i < n && fail.empty(); ++i) scan(); }
    // run n scans and note if the conveyor or the pusher valve was ever on
    bool run_watch_motion(int n) {
        bool moved = false;
        for (int i = 0; i < n; ++i) { scan(); if (rig.CONVEYOR || rig.PUSHER) moved = true; }
        return moved;
    }
    // run until cond is true or n scans pass; returns true if cond was met
    bool run_until(const std::function<bool()>& cond, int n) {
        for (int i = 0; i < n; ++i) { scan(); if (cond()) return true; }
        return false;
    }
    void press(IEC_BOOL& button, int hold = 20, int after = 0) {
        button = true; run(hold); button = false; run(after);
    }
    void check(bool ok, const char* msg) { if (!ok && fail.empty()) fail = msg; }
    void dump() {
        auto& p = rig.PLANT;
        std::fprintf(trace, "%lld,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.1f",
            scans, (int)rig.START_PRESSED, (int)rig.STOP_PRESSED, (int)rig.RESET_PRESSED,
            (int)rig.ESTOP_PRESSED, (int)rig.GUARD_OPEN,
            (int)rig.CONVEYOR, (int)rig.PUSHER, (int)rig.GREEN, (int)rig.AMBER, (int)rig.RED,
            (int)rig.FAULT, (int)p.PE_ENTRY, (int)p.PE_LOW, (int)p.PE_HIGH, (int)p.PE_PUSHER,
            (int)p.PUSHER_RETRACTED, (int)p.PUSHER_EXTENDED,
            (int)rig.LANEA_OK + (int)rig.LANEA_WRONG, (int)rig.LANEB_OK + (int)rig.LANEB_WRONG,
            (double)p.PUSHER_POS);
        for (int i = 1; i <= 12; ++i) {
            auto& b = p.BOXES[i];
            if (b.ACTIVE) std::fprintf(trace, ",%d:%.1f:%d:%d", i, (double)b.X, (int)b.TALL, (int)b.STUCK);
        }
        std::fprintf(trace, "\n");
    }
};

static void feed(Ctx& c, std::initializer_list<int> tall, double gap = 300.0) {
    int i = 1;
    for (int t : tall) c.rig.FEED_TALL[i++] = (t != 0);
    c.rig.FEED_COUNT = (int)tall.size();
    c.rig.FEED_GAP = gap;
}

static void sorted_ok(Ctx& c, int a, int b) {
    auto& r = c.rig;
    if (a >= 0) c.check(r.LANEA_OK == a, "short boxes missing from lane A");
    if (b >= 0) c.check(r.LANEB_OK == b, "tall boxes missing from lane B");
    c.check(r.LANEA_WRONG + r.LANEB_WRONG == 0, "box sorted into the wrong lane");
    c.check(r.BAD_PUSH == 0, "pusher hit a box out of position");
    c.check(r.BELT_WHILE_OUT == 0, "conveyor ran while the pusher was not retracted");
}

struct Test { const char* name; std::function<void(Ctx&)> body; };

static std::vector<Test> tests() {
    return {
    {"T01 power-up: a Start button held at power-up does not start the machine", [](Ctx& c) {
        c.rig.START_PRESSED = true;
        c.check(!c.run_watch_motion(200), "machine moved after power-up with Start held");
        c.check(c.rig.AMBER, "amber lamp should be on: stopped and ready");
        c.check(!c.rig.GREEN, "green lamp should be off");
        c.check(!c.rig.RED, "red lamp should be off");
    }},
    {"T02 Start runs the conveyor, Stop stops it in the same scan", [](Ctx& c) {
        c.run(20);
        c.press(c.rig.START_PRESSED, 20, 20);
        c.check(c.rig.CONVEYOR, "conveyor should run after Start");
        c.check(c.rig.GREEN, "green lamp should be on while running");
        c.check(!c.rig.AMBER, "amber lamp should be off while running");
        c.rig.STOP_PRESSED = true;
        c.scan();
        c.check(!c.rig.CONVEYOR, "conveyor must stop in the scan Stop is pressed");
        c.check(c.rig.AMBER, "amber lamp should be on after Stop");
        c.check(!c.rig.GREEN, "green lamp should be off after Stop");
    }},
    {"T03 a short box goes to lane A", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        feed(c, {0});
        c.press(c.rig.START_PRESSED);
        c.run(1500);
        sorted_ok(c, 1, 0);
        c.check(c.rig.FAULT == 0, "no fault expected");
    }},
    {"T04 a tall box is pushed into lane B", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        feed(c, {1});
        c.press(c.rig.START_PRESSED);
        c.run(1500);
        sorted_ok(c, 0, 1);
        c.check(c.rig.FAULT == 0, "no fault expected");
    }},
    {"T05 six mixed boxes are all sorted correctly", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        feed(c, {1, 0, 0, 1, 1, 0}, 300.0);
        c.press(c.rig.START_PRESSED);
        c.run(4000);
        sorted_ok(c, 3, 3);
        c.check(c.rig.FAULT == 0, "no fault expected");
    }},
    {"T06 eight boxes 80 mm apart are all sorted correctly", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        feed(c, {1, 1, 0, 1, 0, 0, 1, 0}, 80.0);
        c.press(c.rig.START_PRESSED);
        c.run(4000);
        sorted_ok(c, 4, 4);
        c.check(c.rig.FAULT == 0, "no fault expected");
    }},
    {"T07 Stop and restart in the middle of a run keeps every box on track", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        feed(c, {0, 1, 1, 0, 1, 0}, 200.0);
        c.press(c.rig.START_PRESSED);
        c.run(720);
        c.press(c.rig.STOP_PRESSED, 20, 100);
        c.check(!c.rig.CONVEYOR, "conveyor must stay stopped until Start is pressed again");
        c.press(c.rig.START_PRESSED);
        c.run(4000);
        sorted_ok(c, 3, 3);
    }},
    {"T08 E-stop during a push drops every output in the same scan", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        feed(c, {1});
        c.press(c.rig.START_PRESSED);
        c.check(c.run_until([&] { return (bool)c.rig.PUSHER; }, 1500), "pusher never extended for the tall box");
        c.run(10);
        c.rig.ESTOP_PRESSED = true;
        c.scan();
        c.check(!c.rig.CONVEYOR, "conveyor must be off in the scan the e-stop is pressed");
        c.check(!c.rig.PUSHER, "pusher valve must be off in the scan the e-stop is pressed");
        c.check(c.rig.FAULT == 1, "fault code 1 expected");
        c.check(c.rig.RED, "red lamp should be on");
        c.check(!c.rig.GREEN, "green lamp should be off");
    }},
    {"T09 after an e-stop: no restart without Reset, then the interrupted push completes", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        feed(c, {1});
        c.press(c.rig.START_PRESSED);
        c.check(c.run_until([&] { return (bool)c.rig.PUSHER; }, 1500), "pusher never extended for the tall box");
        c.run(10);
        c.rig.ESTOP_PRESSED = true;
        c.run(100);
        c.rig.ESTOP_PRESSED = false;
        c.check(!c.run_watch_motion(200), "machine moved after the e-stop was released, without Reset");
        c.rig.START_PRESSED = true;
        bool moved = c.run_watch_motion(20);
        c.rig.START_PRESSED = false;
        moved = c.run_watch_motion(10) || moved;
        c.check(!moved, "Start must be ignored until the fault is reset");
        c.check(c.rig.FAULT == 1, "fault code 1 should stay latched until Reset");
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(c.rig.FAULT == 0, "Reset should clear the fault once the e-stop is released");
        c.check(c.rig.AMBER, "amber lamp should be on after Reset");
        c.press(c.rig.START_PRESSED);
        c.run(1500);
        sorted_ok(c, 0, 1);
    }},
    {"T10 guard door opened while running: stop in the same scan, Reset needed", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        feed(c, {0});
        c.press(c.rig.START_PRESSED);
        c.run(300);
        c.rig.GUARD_OPEN = true;
        c.scan();
        c.check(!c.rig.CONVEYOR, "conveyor must be off in the scan the guard opens");
        c.check(c.rig.FAULT == 2, "fault code 2 expected");
        c.check(c.rig.RED, "red lamp should be on");
        c.run(100);
        c.rig.GUARD_OPEN = false;
        c.run(100);
        c.check(!c.rig.CONVEYOR, "conveyor must not restart when the guard closes");
        c.press(c.rig.START_PRESSED);
        c.check(!c.rig.CONVEYOR, "Start must be ignored until the fault is reset");
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(c.rig.FAULT == 0, "Reset should clear the fault once the guard is closed");
        c.press(c.rig.START_PRESSED, 20, 10);
        c.check(c.rig.CONVEYOR, "conveyor should run after Reset and Start");
    }},
    {"T11 Start is ignored while the guard door is open", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        c.rig.GUARD_OPEN = true;
        c.run(50);
        c.rig.START_PRESSED = true;
        bool moved = c.run_watch_motion(20);
        c.rig.START_PRESSED = false;
        moved = c.run_watch_motion(100) || moved;
        c.check(!moved, "machine moved with the guard door open");
        c.check(c.rig.FAULT == 2, "fault code 2 expected while the guard is open");
        c.check(c.rig.RED, "red lamp should be on");
    }},
    {"T12 a pusher that never reaches its end position stops the line", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        c.rig.INJ_PUSHER_STUCK = true;
        feed(c, {1});
        c.press(c.rig.START_PRESSED);
        c.check(c.run_until([&] { return (bool)c.rig.PUSHER; }, 1500), "pusher never extended for the tall box");
        c.check(c.run_until([&] { return c.rig.FAULT != 0; }, 120), "no fault within 1.2 s of the extend command");
        c.check(c.rig.FAULT == 3, "fault code 3 expected");
        c.check(!c.rig.CONVEYOR, "conveyor must be off after a pusher fault");
        c.check(!c.rig.PUSHER, "pusher valve must be off after a pusher fault");
        c.check(c.rig.RED, "red lamp should be on");
    }},
    {"T13 a jammed box stops the line; clear, Reset and Start resume", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        c.rig.INJ_STICK_NEXT_BOX = true;
        feed(c, {0});
        c.press(c.rig.START_PRESSED);
        c.run(820);
        c.check(c.rig.FAULT == 4, "fault code 4 expected: a box has blocked PE_Low for over 4 s of running");
        c.check(!c.rig.CONVEYOR, "conveyor must be off after a jam");
        c.check(c.rig.RED, "red lamp should be on");
        c.press(c.rig.CLEAR_STUCK, 1, 50);
        c.press(c.rig.RESET_PRESSED, 20, 10);
        c.check(c.rig.FAULT == 0, "Reset should clear the jam fault");
        c.press(c.rig.START_PRESSED, 20, 10);
        c.check(c.rig.CONVEYOR, "conveyor should run after clearing, Reset and Start");
    }},
    {"T14 both pusher end sensors on at once is a sensor fault", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        c.press(c.rig.START_PRESSED);
        c.run(100);
        c.rig.INJ_SENSOR_BOTH = true;
        c.run(30);
        c.check(c.rig.FAULT == 5, "fault code 5 expected within 0.3 s");
        c.check(!c.rig.CONVEYOR, "conveyor must be off after a sensor fault");
        c.check(c.rig.RED, "red lamp should be on");
    }},
    {"T15 Reset is refused while the e-stop is still pressed", [](Ctx& c) {
        c.run(20);  // power-up: let the program see its first scans with nothing pressed
        c.press(c.rig.START_PRESSED);
        c.run(100);
        c.rig.ESTOP_PRESSED = true;
        c.run(50);
        c.press(c.rig.RESET_PRESSED, 20, 50);
        c.check(c.rig.FAULT == 1, "fault code 1 must stay while the e-stop is pressed");
        c.check(c.rig.RED, "red lamp should stay on");
        c.press(c.rig.START_PRESSED);
        c.check(!c.rig.CONVEYOR, "Start must be ignored while the e-stop is pressed");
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
        std::printf("scan,start,stop,reset,estop,guard_open,conveyor,pusher,green,amber,red,fault,"
                    "pe_entry,pe_low,pe_high,pe_pusher,retracted,extended,laneA,laneB,pusher_pos,boxes\n");
        all[n - 1].body(*c);
        std::fprintf(stderr, "%s: %s\n", all[n - 1].name, c->fail.empty() ? "PASS" : c->fail.c_str());
        return c->fail.empty() ? 0 : 1;
    }
    int passed = 0;
    std::printf("STruC++ sorting-station bench\n\n");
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
