# Can Claude program a PLC?

A reproducible benchmark in four levels, each harder than the last. Claude gets the documents a controls engineer would get and writes the PLC program in IEC 61131-3 Structured Text. Each program is compiled with [STruC++](https://github.com/Autonomy-Logic/STruCpp), the open-source compiler behind OpenPLC v4, and run scan by scan, every 10 ms, against a simulated machine. Acceptance tests that were frozen before Claude saw anything decide the score.

## Result

| Level | What Claude got | Tests | First try, 5 attempts | Program length | Time per program | Cost per program |
|---|---|---|---|---|---|---|
| 1. Sorting station | A clean spec, 11 inputs, 6 outputs | 15 | **5 of 5 at 15/15** | 204 to 275 lines | 85 to 130 s | $0.20 to $0.29 |
| 2. Packaging cell | A clean spec, 55 I/O, a robot | 34 | **5 of 5 at 34/34** | 535 to 602 lines | 304 to 373 s | $0.78 to $0.94 |
| 3. Brownfield change | 740 lines of someone else's code, no spec, a change request | 44 | **5 of 5 at 44/44** | 775 to 794 lines | 175 to 225 s | $0.47 to $0.70 |
| 4. Messy project pack | 5 documents that contradict each other | 39 | **5 of 5 at 39/39** | 524 to 593 lines | 298 to 381 s | $0.76 to $0.88 |

20 programs, every acceptance test passed on the first try. No fix round was used at any level. Model: Claude Opus 5.5 (`claude-opus-5-5`), run headless through Claude Code with every tool switched off.

Stress tests, added after the runs and not part of the score: 39,000 random boxes through the 20 programs, with 5,468 stops, e-stops and guard openings thrown in, 240 runs out of 240 with zero violations.

Scoreboards: [Level 1](results/scoreboard.md), [Level 2](results/level2/scoreboard.md), [Level 3](results/level3/scoreboard.md), [Level 4](results/level4/scoreboard.md). Every program Claude wrote is in `results/.../attempt_0N/round_0.st`, with its full answer next to it. The exact prompts are in `results/levelN/prompt_round0.md` (Level 1: `spec/SPEC.md` plus the hand-in line in `harness/run_claude.py`).

## The levels

### Level 1: sorting station

A belt carries boxes past a two-beam height check. Tall boxes are pushed into lane B by a single-acting pneumatic cylinder; short boxes ride on into lane A. Several boxes sit between the height check and the pusher at once, the belt moves 2 mm per scan and a push only lands within ±50 mm, five latched faults have priorities and reset conditions, and a push interrupted by an e-stop must complete after Reset and Start before the belt moves. Spec: [spec/SPEC.md](spec/SPEC.md).

### Level 2: packaging cell

Several machines that have to coordinate, 55 I/O (33 inputs, 22 outputs): two infeeds merging onto one line, a four-zone zero-pressure accumulation conveyor where boxes must never touch, a barcode scanner, a sorter with two pushers, a lane to a palletising robot with a handshake (lane 1 must never move while the robot is in the zone), a chute and a reject bin with full sensors, a 3 s start-up horn, a controlled stop, manual jog and nine latched faults. Spec: [level2/spec/SPEC.md](level2/spec/SPEC.md).

### Level 3: brownfield change

Claude gets a working 740-line legacy program for the Level 2 cell, written the way old plant code looks (cryptic tags, copy-pasted zone blocks, a revision history back to 2011, comments that no longer match the code, dead code, HMI diagnostics), and no spec: the program is the documentation. The change request ECR-0417 adds a checkweigher on Zone 3: every box must be weighed, underweight boxes go to the reject bin whatever their barcode says, a new counter and a new fault 10. The 34 Level 2 tests are rerun as regression tests, plus 10 tests for the change. Every attempt kept 738 of the 740 original lines untouched. Documents: [level3/spec/CHANGE_REQUEST.md](level3/spec/CHANGE_REQUEST.md), [level3/legacy/cell_legacy.st](level3/legacy/cell_legacy.st).

### Level 4: messy project pack

The Level 2 cell again, but the requirements arrive the way they do on a real project: a customer spec (URS v1.2) whose code template comments are out of date, an I/O list (rev C), pre-FAT meeting minutes, an email from the customer's project manager and an email from a maintenance technician. The URS states which document wins. Seven traps, each with one answer that can be defended from the documents alone:

| # | Trap | Correct behaviour |
|---|---|---|
| 1 | I/O list rev C: the pick-position eye is wired normally closed | Invert it |
| 2 | I/O list rev C: the lane 2 level switch is wired normally closed | Invert it |
| 3 | Reroute hold: 15 s (URS), 10 s (minutes), 12 s (project manager's later email) | 12 s |
| 4 | Minutes: a new product family with barcode 3 goes to lane 2 | Code 3 to lane 2 |
| 5 | Project manager: slower gripper, robot timeout 10 s | A 9 s pick is not a fault |
| 6 | Maintenance technician asks for a 5 s horn; he has no authority | Horn stays 3 s |
| 7 | Minutes: jam time 6 s on the zone eyes only | Zones 6 s, other eyes 4 s |

All five programs resolved all seven traps. Documents: [level4/pack/](level4/pack/).

## How it was run

1. **Frozen first.** Each level's documents, plant model, tests, reference program and run scripts were committed and tagged before any run of that level: `v1.0-frozen` (Level 1), `v2.0-frozen` (Levels 2 and 3), `v3.0-frozen` (Level 4). None of the frozen files changed afterwards; for example `git diff v3.0-frozen HEAD -- level4/pack level4/sim level4/tests/bench.cpp` is empty. (The commit under `v1.0-frozen` says "not frozen" because it was committed as a draft, reviewed, and then tagged unchanged.)
2. **Every test is passable.** A reference program, never shown to Claude, passes 100% at every level: 15/15, 34/34, 44/44 and 39/39. The Level 3 legacy program also passes all 34 Level 2 tests, so it really is the cell as it runs today.
3. **Tests checked against planted bugs.** Classic bugs are planted in the reference and the tests must notice: Level 1 catches 10 of 12, Level 2 16 of 20, Level 3 9 of 10, Level 4 11 of 11 (at least one per trap). Every miss is explained in [Notes on the planted bugs](#notes-on-the-planted-bugs).
4. **Independent fairness reviews.** Before each freeze, separate Claude reviewers read the documents against the tests and the plant (not the references), looking for anything a careful engineer could fail without having done anything wrong. Their findings were fixed before the freeze; the commit history shows each fix.
5. **Isolated model.** Claude ran headless through Claude Code with every tool switched off: no file access, no compiler, no web, no MCP servers, no skills, no settings, an empty temporary working directory and a one-line system prompt ("You are an experienced PLC programmer. Follow the requested output format exactly."). It never saw a simulator, a test or a reference program. [results/isolation_check.txt](results/isolation_check.txt) and [results/ladder_isolation_check.txt](results/ladder_isolation_check.txt) are the model's own reports of its context, made with the exact run commands (account email redacted). For Levels 2 to 4 the output-token limit was raised (`CLAUDE_CODE_MAX_OUTPUT_TOKENS=64000`) so long programs are not cut off.
6. **First try is the score.** Round 0 gets the documents only. Up to 3 fix rounds were allowed (failing test names and messages, or compiler errors). None was needed.
7. **Disclosure.** The machines, documents, tests and harness were built with Claude Code as well, in a separate session and reviewed by hand. The model that wrote the 20 programs saw none of it.
8. **Added later, not scored.** The stress tests (`soak`) and the demo traces used for the video were written after the runs.

### Notes on the planted bugs

- Level 1, 2 missed: a Reset accepted during an e-stop is undone in the next scan because the e-stop fault latches again every scan, and a jam timer that also runs while the belt is stopped only matters if a single push lasts over 3 s.
- Level 2, 4 missed: Box_Ready ignoring Robot_Pick_Done makes no difference because the next box never reaches the pick position before the robot has left; a Reset accepted with the robot still in the zone re-latches fault 9 in the next scan; pushing into lane 1 without waiting for a clear entry, and treating Zone 4 as empty as soon as its box leaves the eye, are timing hazards that the natural box spacing on this line never produces.
- Level 3, 1 missed: the same Zone 4 timing hazard.

## Limits

It works on simulated machines whose documents someone wrote down with care. A real line is a different job:

1. On real projects a lot of the behaviour lives in an operator's head, not in a document.
2. Most lines have no simulator, so the first real test of the code is the machine itself.
3. Real physics is dirty: belts slip, photo-eyes flicker on shrink-wrap, cylinders slow down as seals wear.
4. A full line has thousands of I/O, many controllers from different vendors, fieldbuses, MES and SCADA links.
5. On a real machine the e-stop runs through safety-rated hardware (a safety relay or a safety PLC) and an engineer signs for it. The e-stop logic here is the standard PLC side only.

Also: one model, open Structured Text on an open-source compiler (not Siemens TIA Portal or Rockwell Studio 5000), and five attempts per level.

## What is in the repo

| Path | What it is |
|---|---|
| `spec/`, `sim/`, `tests/`, `reference/` | Level 1: spec, plant model, 15 tests, reference program |
| `level2/` | Level 2: `spec/SPEC.md`, `sim/cell_plant.st`, `tests/bench.cpp` (34 tests), `tests/soak.cpp`, reference |
| `level3/` | Level 3: `spec/CHANGE_REQUEST.md`, `legacy/cell_legacy.st`, plant with checkweigher, 44 tests, soak, reference |
| `level4/` | Level 4: `pack/` (the five documents), plant, 39 tests, soak, reference |
| `harness/run_tests.py`, `run_claude.py`, `mutants.py`, `score.py`, `soak.py`, `check_isolation.py` | Level 1 harness (frozen at `v1.0-frozen`) |
| `harness/ladder.py`, `ladder_claude.py`, `ladder_mutants.py`, `ladder_score.py`, `ladder_soak.py`, `ladder_isolation.py` | Harness for Levels 2 and 3 |
| `harness/level4.py` | Registers Level 4 with the same harness (test, mutants, soak, prompt, run) |
| `results/` | Claude's programs and answers, per-test results, scoreboards, stress tests, isolation checks, prompts, frozen hashes, demo traces |

## Reproduce

Tested on Windows 11 with STruC++ v0.8.1 and w64devkit 2.11.0 (GCC 16.2), Python 3.

1. Get [STruC++](https://github.com/Autonomy-Logic/STruCpp) and a GCC toolchain with C++17.
2. Point the harness at them with the `STRUCPP` (path to `strucpp.exe`) and `GPP_DIR` (folder holding `g++.exe`) environment variables, or install them under `~/plc_tools`. On Linux or macOS, change `g++.exe` and `bench.exe` in `harness/run_tests.py` and `harness/ladder.py`.
3. Score a program (from `harness/`):
   ```
   python run_tests.py ../results/attempt_03/round_0.st
   python ladder.py 2 ../results/level2/attempt_01/round_0.st
   python ladder.py 3 ../results/level3/attempt_01/round_0.st
   python level4.py test ../results/level4/attempt_04/round_0.st
   ```
4. Planted bugs: `python mutants.py`, `python ladder_mutants.py 2`, `python ladder_mutants.py 3`, `python level4.py mutants`
5. Stress tests: `python soak.py PROGRAM.st`, `python ladder_soak.py 2 PROGRAM.st`, `python level4.py soak PROGRAM.st`
6. Run the benchmark yourself (needs the Claude Code CLI, logged in): `python run_claude.py`, `python ladder_claude.py 2`, `python ladder_claude.py 3`, `python level4.py run`

### Frozen hashes

`results/frozen_hashes.txt` (Level 1) was computed on a Windows checkout, where `tests/bench.cpp` had CRLF line endings; on an LF checkout that file hashes to `8b19a09b95e0e70f18490628108ba1a38429cbca305f07feaa98c13d15bbed58`. `results/frozen_hashes_v2.txt` and `results/frozen_hashes_v3.txt` were computed from the committed files (`git show TAG:path`, LF line endings). The git tags are the authoritative record.

## Write a spec it fails

The machines are open. Fork the repo, write a harder level and the tests that go with it, and run it. If you find one Claude fails, open an issue with the documents and the results.

## Licence

MIT, see [LICENSE](LICENSE). STruC++ is GPL-3.0 and is not included in this repo.
