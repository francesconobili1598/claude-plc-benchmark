"""Level 4 (the messy project pack): registers the level with the Level 2/3 harness without changing it.

The machine, simulator and method are those of Level 2. What Claude gets instead of one clean spec is the
project pack in level4/pack/: five documents, concatenated in order into one prompt.

Usage:
  python level4.py test PROGRAM.st [--trace N]   run the Level 4 tests
  python level4.py mutants                       mutation check on the Level 4 reference
  python level4.py soak PROGRAM.st [...]         soak test (not scored)
  python level4.py prompt                        write results/level4/prompt_round0.md
  python level4.py run [--attempts 5] [--rounds 3] [--workers 3]   the benchmark run
"""

import argparse
import concurrent.futures as cf
import glob
import json
import os
from concurrent.futures import ThreadPoolExecutor

import ladder
import ladder_claude
import ladder_mutants
import ladder_soak

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PACK = os.path.join(ROOT, "level4", "pack")

ladder.LEVELS[4] = {"dir": os.path.join(ROOT, "level4"), "plant": "sim/cell_plant.st", "bench": "tests/bench.cpp",
                    "spec": "pack", "fb": "CellControl", "reference": "reference/cell_reference.st"}

INTRO = ("You are the controls engineer on this project. Below is the project pack for the PLC program of the "
         "packaging cell PC-2: every document the customer and the team have produced so far, in the order they "
         "were issued. Write the PLC program in IEC 61131-3 Structured Text that meets the requirements as they "
         "stand today.")


def document():
    parts = [INTRO]
    for p in sorted(glob.glob(os.path.join(PACK, "*.md"))):
        name = os.path.basename(p)
        parts.append(f"=== Document: {name} ===\n\n" + open(p, encoding="utf-8").read().strip())
    return "\n\n".join(parts).strip()


MUTANTS = [
    ("trap 1: PE_Pick read as wired NO", "pick := NOT PE_Pick;", "pick := PE_Pick;"),
    ("trap 2: Lane2_Full read as wired NO", "l2full := NOT Lane2_Full;", "l2full := Lane2_Full;"),
    ("trap 3: reroute hold 15 s (URS)", "t_hold(IN := running AND lane_full, PT := T#12s);", "t_hold(IN := running AND lane_full, PT := T#15s);"),
    ("trap 3: reroute hold 10 s (minutes)", "t_hold(IN := running AND lane_full, PT := T#12s);", "t_hold(IN := running AND lane_full, PT := T#10s);"),
    ("trap 4: barcode 3 treated as a no read", "    IF z4_dest = 3 THEN\n        z4_dest := 2;", "    IF z4_dest = 3 THEN\n        z4_dest := 0;"),
    ("trap 5: robot timeout 8 s (URS)", "t_robot(IN := Robot_In_Zone, PT := T#10s);", "t_robot(IN := Robot_In_Zone, PT := T#8s);"),
    ("trap 6: horn 5 s (technician)", "t_horn(IN := state = 1, PT := T#3s);", "t_horn(IN := state = 1, PT := T#5s);"),
    ("trap 7: zone jam 4 s (URS)", "t_jam_z2(IN := PE_Zone2 AND Zone2_Run, PT := T#6s);", "t_jam_z2(IN := PE_Zone2 AND Zone2_Run, PT := T#4s);"),
    ("trap 7: infeed jam 6 s too", "t_jam_ia(IN := PE_InfeedA AND InfeedA_Run, PT := T#4s);", "t_jam_ia(IN := PE_InfeedA AND InfeedA_Run, PT := T#6s);"),
    ("Level 2 classic: merge always prefers infeed A", "merging := 3 - last_merged;", "merging := 1;"),
    ("Level 2 classic: lane 1 runs with the robot in the zone", "Lane1_Run := running AND NOT Robot_In_Zone;", "Lane1_Run := running;"),
]


def run_benchmark(attempts, rounds, model, workers):
    doc = document()
    os.makedirs(os.path.join(ROOT, "results", "level4"), exist_ok=True)
    with cf.ThreadPoolExecutor(max_workers=workers) as ex:
        futs = {ex.submit(ladder_claude.attempt, 4, n, rounds, model, doc): n for n in range(1, attempts + 1)}
        for fut in cf.as_completed(futs):
            rows = fut.result()
            with open(os.path.join(ROOT, "results", "level4", "runs.jsonl"), "a", encoding="utf-8") as f:
                for row in rows:
                    f.write(json.dumps({k: v for k, v in row.items() if k != "log_tail"}) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["test", "mutants", "soak", "prompt", "run"])
    ap.add_argument("programs", nargs="*")
    ap.add_argument("--trace", type=int)
    ap.add_argument("--attempts", type=int, default=5)
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--model", default="opus")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--boxes", type=int, default=150)
    a = ap.parse_args()
    if a.cmd == "test":
        if a.trace:
            built, log, out = ladder.build_and_run(4, open(a.programs[0], encoding="utf-8").read(),
                                                   extra_args=("--trace", str(a.trace)))
            print(out if built else "BUILD FAILED\n" + log)
            return
        r = ladder.run(4, a.programs[0])
        if not r["compiled"]:
            print("BUILD FAILED\n" + r["log"])
        for t in r["tests"]:
            print(("PASS " if t["pass"] else "FAIL ") + t["name"] + ("" if t["pass"] else "  | " + t["detail"]))
        print(f"\n{r['passed']}/{r['total']} passed")
    elif a.cmd == "mutants":
        ref = open(ladder.path(4, "reference"), encoding="utf-8").read()
        with ThreadPoolExecutor(max_workers=4) as ex:
            res = list(ex.map(lambda m: ladder_mutants.one(4, ref, *m), MUTANTS))
        for line, _ in res:
            print(line)
        print(f"\n{sum(c for _, c in res)}/{len(res)} mutants caught")
    elif a.cmd == "soak":
        with ThreadPoolExecutor(max_workers=4) as ex:
            res = list(ex.map(lambda p: (p, ladder_soak.soak(4, p, a.seeds, a.boxes)), a.programs))
        for prog, lines in res:
            print(f"## {prog}: {sum(' PASS ' in l for l in lines)}/{len(lines)} runs passed")
            for l in lines:
                print("- " + l)
            print()
    elif a.cmd == "prompt":
        os.makedirs(os.path.join(ROOT, "results", "level4"), exist_ok=True)
        p = ladder_claude.first_prompt(document())
        open(os.path.join(ROOT, "results", "level4", "prompt_round0.md"), "w", encoding="utf-8", newline="\n").write(p)
        print(f"{len(p)} chars")
    elif a.cmd == "run":
        run_benchmark(a.attempts, a.rounds, a.model, a.workers)


if __name__ == "__main__":
    main()
