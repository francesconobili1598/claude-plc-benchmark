"""Soak test runner for Levels 2 and 3 (NOT part of the score).

Usage: python ladder_soak.py LEVEL [--seeds 3] [--boxes 200] PROGRAM.st [PROGRAM.st ...]
Builds each program with the level's plant and tests/soak.cpp and runs every seed.
"""

import argparse
import os
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

import ladder


def soak(level, program_path, seeds, boxes):
    program = open(program_path, encoding="utf-8").read()
    plant = open(ladder.path(level, "plant"), encoding="utf-8").read()
    soak_cpp = os.path.join(ladder.LEVELS[level]["dir"], "tests", "soak.cpp")
    env = dict(os.environ, PATH=ladder.GPP_DIR + os.pathsep + os.environ.get("PATH", ""))
    with tempfile.TemporaryDirectory(prefix="plcsoak-") as tmp:
        with open(os.path.join(tmp, "source.st"), "w", encoding="utf-8", newline="\n") as f:
            f.write(program.rstrip() + "\n\n" + plant)
        p = subprocess.run([ladder.STRUCPP, "source.st", "-o", "source.cpp"], cwd=tmp, env=env,
                           capture_output=True, text=True, encoding="utf-8", errors="replace")
        if p.returncode != 0:
            return [f"BUILD FAILED (strucpp): {p.stdout[-500:]}{p.stderr[-500:]}"]
        p = subprocess.run([os.path.join(ladder.GPP_DIR, "g++.exe"), "-std=c++17", "-O2", "-I", ladder.RUNTIME,
                            "-I", tmp, "source.cpp", soak_cpp, "-o", "soak.exe"], cwd=tmp, env=env,
                           capture_output=True, text=True, encoding="utf-8", errors="replace")
        if p.returncode != 0:
            return [f"BUILD FAILED (g++): {p.stderr[-800:]}"]
        lines = []
        for s in range(1, seeds + 1):
            p = subprocess.run([os.path.join(tmp, "soak.exe"), str(s), str(boxes)], cwd=tmp, capture_output=True,
                               text=True, encoding="utf-8", errors="replace", timeout=3600)
            lines += [f"seed {s} {l}" for l in p.stdout.splitlines()]
        return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("level", type=int)
    ap.add_argument("programs", nargs="+")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--boxes", type=int, default=200)
    a = ap.parse_args()
    with ThreadPoolExecutor(max_workers=4) as ex:
        res = list(ex.map(lambda p: (p, soak(a.level, p, a.seeds, a.boxes)), a.programs))
    for prog, lines in res:
        ok = sum(" PASS " in l for l in lines)
        print(f"## {prog}: {ok}/{len(lines)} runs passed")
        for l in lines:
            print("- " + l)
        print()


if __name__ == "__main__":
    main()
