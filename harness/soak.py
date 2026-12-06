"""Soak test runner (added after the freeze, NOT part of the score).

Usage: python soak.py [--seeds 3] [--boxes 200] PROGRAM.st [PROGRAM.st ...]
Builds each program with the plant and tests/soak.cpp, runs every seed, writes results/soak.md.
"""

import argparse
import os
import subprocess
import tempfile

from run_tests import GPP_DIR, PLANT, ROOT, RUNTIME, STRUCPP

SOAK = os.path.join(ROOT, "tests", "soak.cpp")


def build(program_path, tmp):
    program = open(program_path, encoding="utf-8").read()
    plant = open(PLANT, encoding="utf-8").read()
    with open(os.path.join(tmp, "source.st"), "w", encoding="utf-8", newline="\n") as f:
        f.write(program.rstrip() + "\n\n" + plant)
    env = dict(os.environ, PATH=GPP_DIR + os.pathsep + os.environ.get("PATH", ""))
    subprocess.run([STRUCPP, "source.st", "-o", "source.cpp"], cwd=tmp, env=env, check=True, capture_output=True)
    subprocess.run([os.path.join(GPP_DIR, "g++.exe"), "-std=c++17", "-O2", "-I", RUNTIME, "-I", tmp,
                    "source.cpp", SOAK, "-o", "soak.exe"], cwd=tmp, env=env, check=True, capture_output=True)
    return os.path.join(tmp, "soak.exe")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("programs", nargs="+")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--boxes", type=int, default=200)
    a = ap.parse_args()
    lines = ["# Soak test (after the freeze, not scored)", "",
             f"{a.seeds} seeds x 4 scenarios x {a.boxes} random boxes per program; gaps 50 to 400 mm.", ""]
    for prog in a.programs:
        name = os.path.relpath(prog, ROOT).replace("\\", "/")
        with tempfile.TemporaryDirectory(prefix="plcsoak-") as tmp:
            exe = build(prog, tmp)
            rows = []
            for seed in range(1, a.seeds + 1):
                out = subprocess.run([exe, str(seed), str(a.boxes)], capture_output=True, text=True).stdout
                rows += [f"seed {seed} {l}" for l in out.splitlines() if l.strip()]
        fails = [r for r in rows if " FAIL " in r]
        lines.append(f"## {name}: {len(rows) - len(fails)}/{len(rows)} runs passed")
        lines += [f"- {r}" for r in rows]
        lines.append("")
        print(f"{name}: {len(rows) - len(fails)}/{len(rows)} passed")
        for r in fails:
            print("   " + r)
    open(os.path.join(ROOT, "results", "soak.md"), "w", encoding="utf-8").write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
