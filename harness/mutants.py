"""Mutation check: break the reference program in classic ways and confirm the tests notice.

Usage: python mutants.py
Each mutant is one text substitution in reference/sorter_reference.st. A mutant that passes
all 15 tests means the suite has a blind spot.
"""

import os
import tempfile

import run_tests

HERE = os.path.dirname(os.path.abspath(__file__))
REF = os.path.join(os.path.dirname(HERE), "reference", "sorter_reference.st")

MUTANTS = [
    ("Start held at power-up counts as a press",
     "    start_prev := TRUE;   (* a Start held at power-up is not a press *)", "    start_prev := FALSE;"),
    ("Stop button wired as normally open",
     "IF Fault_Code <> 0 OR NOT Stop_PB THEN", "IF Fault_Code <> 0 OR Stop_PB THEN"),
    ("pending push forgotten after any stop",
     "IF NOT running THEN\n    push_step := 0;\nEND_IF;", "IF NOT running THEN\n    push_step := 0;\n    push_pending := FALSE;\nEND_IF;"),
    ("belt restarts before the pusher is home",
     "belt := running AND NOT push_pending AND Pusher_Retracted;", "belt := running AND NOT (push_pending AND push_step = 0);"),
    ("Reset accepted while the e-stop is pressed",
     "    IF EStop_OK AND Guard_Closed AND NOT (Pusher_Extended AND Pusher_Retracted) THEN",
     "    IF TRUE THEN"),
    ("guard fault not latched",
     "ELSIF NOT Guard_Closed THEN\n    IF Fault_Code = 0 THEN\n        Fault_Code := 2;\n    END_IF;\nEND_IF;",
     "ELSIF NOT Guard_Closed THEN\n    IF Fault_Code = 0 THEN\n        Fault_Code := 2;\n    END_IF;\nELSIF Fault_Code = 2 THEN\n    Fault_Code := 0;\nEND_IF;"),
    ("jam timer runs while the belt is stopped",
     "t_jam_low(IN := belt AND PE_Low, PT := T#3s);", "t_jam_low(IN := running AND PE_Low, PT := T#3s);"),
    ("no jam detection",
     "IF (t_jam_entry.Q OR t_jam_low.Q OR t_jam_pusher.Q) AND Fault_Code = 0 THEN", "IF FALSE THEN"),
    ("no pusher timeout",
     "IF (t_extend.Q OR t_retract.Q) AND Fault_Code = 0 THEN", "IF FALSE THEN"),
    ("no sensor plausibility check",
     "IF t_sensor.Q AND Fault_Code = 0 THEN", "IF FALSE THEN"),
    ("height read at the pusher instead of tracked",
     "        IF fifo[head] THEN", "        IF PE_High THEN"),
    ("outputs stay on for one scan after a fault",
     "Conveyor_Run := belt;", "Conveyor_Run := belt OR Conveyor_Run AND (Fault_Code <> 0);"),
]


def main():
    ref = open(REF, encoding="utf-8").read()
    blind = 0
    for name, old, new in MUTANTS:
        assert old in ref, name
        with tempfile.NamedTemporaryFile("w", suffix=".st", delete=False, encoding="utf-8") as f:
            f.write(ref.replace(old, new, 1))
            path = f.name
        try:
            r = run_tests.run(path)
        finally:
            os.remove(path)
        failed = [t["name"].split()[0] for t in r["tests"] if not t["pass"]]
        if not r["compiled"]:
            print(f"BUILD FAIL  {name}")
            continue
        if not failed:
            blind += 1
        print(f"{'CAUGHT' if failed else 'MISSED'}  {name}: {', '.join(failed) or 'all 15 passed'}")
    print(f"\n{len(MUTANTS) - blind}/{len(MUTANTS)} mutants caught")


if __name__ == "__main__":
    main()
