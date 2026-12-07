"""Mutation check for Levels 2 and 3: break the reference program in classic ways and confirm the tests notice.

Usage: python ladder_mutants.py LEVEL
Each mutant is one text substitution in the level's reference program. A mutant that passes every
test means the suite has a blind spot.
"""

import os
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

import ladder

MUTANTS = {2: [
    ("merge always prefers infeed A", "merging := 3 - last_merged;", "merging := 1;"),
    ("a zone releases when the next eye is clear, not when the next zone is empty",
     "AND NOT rel[n] AND NOT occ[n + 1] THEN", "AND NOT rel[n] AND NOT z_now[n + 1] THEN"),
    ("no warning horn before start", "    ELSIF t_horn.Q THEN\n        state := 2;", "    ELSE\n        state := 2;"),
    ("Stop lets the conveyors run on while stopping", "running := state = 2;", "running := (state = 2) OR (state = 3);"),
    ("sorter not paused for lane 1 boxes", "        p1_wait := TRUE;", "        p1_wait := FALSE;"),
    ("lane 1 runs with the robot in the zone", "Lane1_Run := running AND NOT Robot_In_Zone;", "Lane1_Run := running;"),
    ("Box_Ready ignores Robot_Pick_Done", "AND PE_Pick AND NOT Robot_Pick_Done;", "AND PE_Pick;"),
    ("no 15 s reroute: a box waits for a full lane forever", "t_hold(IN := running AND lane_full, PT := T#15s);",
     "t_hold(IN := FALSE, PT := T#15s);"),
    ("reroute at Zone 4 not counted", "    Count_Rerouted := Count_Rerouted + 1;\n    lane_full := FALSE;",
     "    lane_full := FALSE;"),
    ("Zone 4 counted empty as soon as the box leaves its eye", "    rel[4] := FALSE;\n    z4_leaving := TRUE;",
     "    rel[4] := FALSE;\n    occ[4] := FALSE;"),
    ("jam timer runs while the zone is stopped", "t_jam_z1(IN := PE_Zone1 AND Zone1_Run", "t_jam_z1(IN := PE_Zone1"),
    ("pusher valves not dropped on a fault", "    Pusher1_Extend := FALSE;\n    Pusher2_Extend := FALSE;\n    Lane1_Run := FALSE;",
     "    Lane1_Run := FALSE;"),
    ("no robot timeout", "t_robot(IN := Robot_In_Zone, PT := T#8s);", "t_robot(IN := FALSE, PT := T#8s);"),
    ("push into lane 1 without waiting for a clear entry", "ELSIF NOT PE_Lane1_Entry AND NOT Robot_In_Zone AND Pusher1_Retracted THEN",
     "ELSIF NOT Robot_In_Zone AND Pusher1_Retracted THEN"),
    ("Count_Reject never counts", "    Count_Reject := Count_Reject + 1;", "    Count_Reject := Count_Reject;"),
    ("jog also works in automatic", "IF (state = 5) AND (Fault_Code = 0) AND Jog_PB THEN", "IF (Fault_Code = 0) AND Jog_PB THEN"),
    ("no no-read timeout", "t_noread(IN := PE_Zone4 AND NOT z4_known, PT := T#500ms);", "t_noread(IN := FALSE, PT := T#500ms);"),
    ("full reject bin ignored", "avail := NOT Reject_Full;", "avail := TRUE;"),
    ("scan results only taken while running", "IF Scan_Done THEN", "IF Scan_Done AND running THEN"),
    ("Reset accepted with the robot still in the zone", "AND NOT Robot_Fault AND NOT Robot_In_Zone", "AND NOT Robot_Fault"),
], 3: [
    ("boxes not held at Zone 3 for weighing", "AND NOT M_Z4_Occ AND M_Z3_Weighed THEN", "AND NOT M_Z4_Occ THEN"),
    ("weight result not carried to Zone 4", "    M_Z4_Under := M_Z3_Under;", "    M_Z4_Under := FALSE;"),
    ("no checkweigher fault", "T_Scale(IN := M_Auto_Run AND PE_Zone3 AND NOT Zone3_Run AND NOT M_Z3_Weighed, PT := T#2s);",
     "T_Scale(IN := FALSE, PT := T#2s);"),
    ("weight results only taken while running", "IF Weigh_Done THEN", "IF Weigh_Done AND M_Auto_Run THEN"),
    ("weight result applied to the box waiting at Zone 4, not the box being weighed",
     "    M_Z3_Under := NOT Weight_OK;", "    M_Z3_Under := NOT Weight_OK;\n    M_Z4_Under := NOT Weight_OK;"),
    ("Count_Underweight never counts", "        Count_Underweight := Count_Underweight + 1;", "        Count_Underweight := Count_Underweight;"),
    ("underweight boxes also counted as rerouted", "        Count_Underweight := Count_Underweight + 1;",
     "        Count_Underweight := Count_Underweight + 1;\n        Count_Rerouted := Count_Rerouted + 1;"),
    ("regression: merge always prefers infeed A", "R_Merge := 3 - R_MergeLast;", "R_Merge := 1;"),
    ("regression: lane 1 runs with the robot in the zone", "Lane1_Run := M_Auto_Run AND NOT Robot_In_Zone;", "Lane1_Run := M_Auto_Run;"),
    ("regression: Zone 4 counted empty as soon as the box leaves its eye",
     "    M_Z4_Rel := FALSE;\n    M_Z4_Out := TRUE;", "    M_Z4_Rel := FALSE;\n    M_Z4_Occ := FALSE;"),
]}


def one(level, ref, name, old, new):
    assert old in ref, name
    with tempfile.NamedTemporaryFile("w", suffix=".st", delete=False, encoding="utf-8") as f:
        f.write(ref.replace(old, new, 1))
        path = f.name
    try:
        r = ladder.run(level, path)
    finally:
        os.remove(path)
    if not r["compiled"]:
        return f"BUILD FAIL  {name}", False
    failed = [t["name"].split()[0] for t in r["tests"] if not t["pass"]]
    return (f"{'CAUGHT' if failed else 'MISSED'}  {name}: {', '.join(failed) or 'all passed'}"), bool(failed)


def main():
    level = int(sys.argv[1])
    ref = open(ladder.path(level, "reference"), encoding="utf-8").read()
    with ThreadPoolExecutor(max_workers=4) as ex:
        res = list(ex.map(lambda m: one(level, ref, *m), MUTANTS[level]))
    for line, _ in res:
        print(line)
    print(f"\n{sum(c for _, c in res)}/{len(res)} mutants caught")


if __name__ == "__main__":
    main()
