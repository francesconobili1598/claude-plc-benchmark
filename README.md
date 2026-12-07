# Can Claude program a PLC?

A small, reproducible benchmark. Claude gets the functional spec of a box sorting station and writes the PLC program in IEC 61131-3 Structured Text. The program is compiled with [STruC++](https://github.com/Autonomy-Logic/STruCpp), the open-source compiler behind OpenPLC v4, and run scan by scan against a simulated station. 15 acceptance tests, frozen before Claude saw anything, decide the score.

## Result

| | |
|---|---|
| Model | Claude Opus 5.5 (`claude-opus-5-5`), run headless through Claude Code |
| First-try score | **15/15 in 5 of 5 independent attempts**, no fix rounds used |
| Program length | 204 to 275 lines |
| Time per program | 85 to 130 s (mean 101 s) |
| Cost per program | $0.20 to $0.29 at list price (mean $0.23) |
| Soak test (added after the run, not scored) | 12,000 random boxes with 1,490 stops, e-stops and guard openings: zero boxes in the wrong lane |

Details: [results/scoreboard.md](results/scoreboard.md) and [results/soak.md](results/soak.md). Claude's five programs are in `results/attempt_0N/round_0.st`, with its full answers next to them.

## The station

```
 boxes in ->  [PE_Entry]      [PE_Low + PE_High]            [pusher]  [PE_Pusher]          -> lane A (end of belt)
 x (mm):  0       300                800                     1250..1550    1500                 2200
                                                              |
                                                              v lane B
```

A belt carries boxes past a height check. Tall boxes are pushed into lane B by a single-acting pneumatic cylinder, short boxes ride on into lane A. The program has 11 inputs and 6 outputs: three photo-eyes plus a two-beam height check, the pusher's end sensors, Start, a normally closed Stop, Reset, the e-stop circuit status and a guard door switch, the conveyor, the pusher valve, a three-lamp stack light and a fault code.

What makes it more than a toy:

- Several boxes can sit between the height check and the pusher, so the program has to track them in order.
- The belt moves 2 mm per 10 ms scan and a push only lands within ±50 mm, so the conveyor has to stop in the same scan the box arrives.
- Five latched faults (e-stop, guard, pusher timeout, jam, sensor plausibility) with priorities and reset conditions.
- Tracking has to survive stops, e-stops and guard openings: a push interrupted by an e-stop must complete after Reset and Start, before the belt moves.

The full spec is [spec/SPEC.md](spec/SPEC.md). It is the only thing Claude saw.

## What is in the repo

| Path | What it is |
|---|---|
| `spec/SPEC.md` | The functional spec handed to Claude, including the fixed function block interface |
| `sim/sorter_plant.st` | Plant model in Structured Text: belt, boxes, photo-eyes, pusher stroke and spring return, fault injection, plus the rig that wires the plant to the program |
| `tests/bench.cpp` | The 15 acceptance tests (T01 to T15), driven scan by scan with a 10 ms IEC clock |
| `reference/sorter_reference.st` | A reference program written to prove every test can be passed. Never shown to Claude |
| `harness/run_tests.py` | Compiles a program with STruC++ and g++, runs the tests, prints the score |
| `harness/run_claude.py` | Runs the benchmark: 5 independent attempts, each with up to 3 fix rounds |
| `harness/mutants.py` | Mutation check: plants 12 classic bugs in the reference and confirms the tests notice |
| `harness/check_isolation.py` | Asks the headless Claude to report everything in its context |
| `harness/score.py` | Writes `results/scoreboard.md` |
| `harness/soak.py`, `tests/soak.cpp` | Soak test, added after the run, not scored |
| `tests/demo.cpp` | The trace replayed in the video (one run with an e-stop mid-push), not scored |
| `results/` | Claude's programs and answers, per-test results, scoreboard, soak, isolation check, frozen hashes, demo trace |

## How it was run

1. **Frozen first.** Spec, plant model, tests, reference program, mutation check and run scripts were committed and tagged `v1.0-frozen` before any benchmark run. None of them changed afterwards: `git diff v1.0-frozen HEAD -- spec sim reference tests/bench.cpp harness/run_tests.py harness/run_claude.py` is empty. (The commit under the tag says "not frozen" because it was committed as a draft, reviewed, and then tagged unchanged.)
2. **Tests checked against planted bugs.** `harness/mutants.py` breaks the reference program in 12 classic ways. The tests catch 10. The other 2 make no observable difference on this station: a Reset accepted during an e-stop is undone in the next scan because the e-stop fault latches again every scan, and a jam timer that also runs while the belt is stopped only matters if a single push lasts over 3 s.
3. **Isolated model.** Claude ran headless through Claude Code with every tool switched off: no file access, no compiler, no web, no MCP servers, no skills, no settings, an empty temporary working directory and a one-line system prompt ("You are an experienced PLC programmer. Follow the requested output format exactly."). It never saw the simulator, the tests or the reference. [results/isolation_check.txt](results/isolation_check.txt) is the model's own report of its context, made with the exact same command (account email redacted).
4. **First try is the score.** Round 0 gets the spec only. Up to 3 fix rounds were allowed (failing test names and messages, or compiler errors). None was needed.
5. **Disclosure.** The station, tests and harness were built with Claude Code as well, in a separate session and reviewed by hand. The model that wrote the five programs saw none of it.
6. **Added later, not scored.** The soak test and the demo trace were written after the run, to look for problems the 15 tests might miss and to make the video.

### Frozen hashes

`results/frozen_hashes.txt` holds SHA-256 hashes of the spec, the plant and the tests. They were computed on a Windows checkout, where `tests/bench.cpp` had CRLF line endings. On a checkout with LF line endings `tests/bench.cpp` hashes to `8b19a09b95e0e70f18490628108ba1a38429cbca305f07feaa98c13d15bbed58`. The git tag is the authoritative record.

## Reproduce

Tested on Windows 11 with STruC++ v0.8.1 and w64devkit 2.11.0 (GCC 16.2), Python 3.

1. Get [STruC++](https://github.com/Autonomy-Logic/STruCpp) and a GCC toolchain with C++17.
2. Point the harness at them with the `STRUCPP` (path to `strucpp.exe`) and `GPP_DIR` (folder holding `g++.exe`) environment variables, or install them under `~/plc_tools`. On Linux or macOS, change `g++.exe` and `bench.exe` in `harness/run_tests.py`.
3. Score a program:
   ```
   cd harness
   python run_tests.py ../results/attempt_03/round_0.st
   ```
4. Check the tests against the planted bugs: `python mutants.py`
5. Soak test: `python soak.py ../results/attempt_01/round_0.st` (any number of programs)
6. Run the benchmark yourself (needs the Claude Code CLI, logged in): `python run_claude.py --attempts 5`, then `python score.py`

## Limits

- It is a simulated machine with a clean spec. Real projects bring messy specs, real hardware, I/O mapping, HMIs and commissioning on site.
- 15 tests and a soak test show the program does what the spec asks in the situations they cover. They do not prove it has no bugs.
- On a real machine the e-stop runs through safety-rated hardware (a safety relay or a safety PLC), whoever writes the standard PLC code. The e-stop logic here is the standard PLC side only.
- One model, one spec, five attempts.

## Write a spec it fails

The station is open. Fork the repo, write a harder spec and the tests that go with it, and run `harness/run_claude.py`. If you find one Claude fails, open an issue with the spec and the results.

## Licence

MIT, see [LICENSE](LICENSE). STruC++ is GPL-3.0 and is not included in this repo.
