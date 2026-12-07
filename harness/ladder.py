"""Compile a program for Level 2 or 3 with STruC++ and run that level's acceptance tests.

Usage: python ladder.py LEVEL PROGRAM.st [--json OUT.json] [--trace N]

Same pipeline as run_tests.py (Level 1, frozen and untouched): the program is concatenated with the
level's plant model into one source, STruC++ compiles it to C++, g++ builds it with the level's
bench.cpp, and the bench runs every test scan by scan with a 10 ms IEC clock.
Tool paths come from STRUCPP and GPP_DIR (defaults: ~/plc_tools).
"""

import argparse
import json
import os
import re
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
TOOLS = os.path.expanduser(os.path.join("~", "plc_tools"))
STRUCPP = os.environ.get("STRUCPP", os.path.join(TOOLS, "strucpp_x", "strucpp", "strucpp.exe"))
GPP_DIR = os.environ.get("GPP_DIR", os.path.join(TOOLS, "w64devkit", "bin"))
RUNTIME = os.path.join(os.path.dirname(STRUCPP), "runtime", "include")

LEVELS = {
    2: {"dir": os.path.join(ROOT, "level2"), "plant": "sim/cell_plant.st", "bench": "tests/bench.cpp",
        "spec": "spec/SPEC.md", "fb": "CellControl", "reference": "reference/cell_reference.st"},
    3: {"dir": os.path.join(ROOT, "level3"), "plant": "sim/cell_plant.st", "bench": "tests/bench.cpp",
        "spec": "spec/CHANGE_REQUEST.md", "fb": "CellControl", "reference": "reference/cell_reference.st"},
}


def path(level, key):
    cfg = LEVELS[level]
    return os.path.join(cfg["dir"], cfg[key])


def test_names(level):
    src = open(path(level, "bench"), encoding="utf-8").read()
    return re.findall(r'^\s*\{"(T\d\d [^"]+)"', src, re.M)


def build_and_run(level, program_text, extra_args=(), timeout=900):
    plant = open(path(level, "plant"), encoding="utf-8").read()
    env = dict(os.environ)
    env["PATH"] = GPP_DIR + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix=f"plcbench{level}-") as tmp:
        with open(os.path.join(tmp, "source.st"), "w", encoding="utf-8", newline="\n") as f:
            f.write(program_text.rstrip() + "\n\n" + plant)
        log = ""
        p = subprocess.run([STRUCPP, "source.st", "-o", "source.cpp"], cwd=tmp, env=env, capture_output=True,
                           text=True, encoding="utf-8", errors="replace", timeout=timeout)
        log += (p.stdout or "") + (p.stderr or "")
        if p.returncode != 0 or not os.path.exists(os.path.join(tmp, "source.cpp")):
            return False, log, ""
        p = subprocess.run([os.path.join(GPP_DIR, "g++.exe"), "-std=c++17", "-O1", "-I", RUNTIME, "-I", tmp,
                            "source.cpp", path(level, "bench"), "-o", "bench.exe"], cwd=tmp, env=env,
                           capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout)
        log += (p.stdout or "") + (p.stderr or "")
        if p.returncode != 0:
            return False, log, ""
        p = subprocess.run([os.path.join(tmp, "bench.exe"), *extra_args], cwd=tmp, env=env, capture_output=True,
                           text=True, encoding="utf-8", errors="replace", timeout=timeout)
        return True, log, (p.stdout or "") + (p.stderr or "")


def parse(level, out):
    results = {}
    lines = out.splitlines()
    for i, line in enumerate(lines):
        m = re.match(r"\s*\[(PASS|FAIL)\]\s+(.*\S)", line)
        if m:
            detail = []
            j = i + 1
            while j < len(lines) and not re.match(r"\s*\[(PASS|FAIL)\]", lines[j]) and lines[j].strip() \
                    and not lines[j].startswith("---"):
                detail.append(lines[j].strip())
                j += 1
            results[m.group(2)] = {"pass": m.group(1) == "PASS", "detail": " ".join(detail)[:400]}
    return results


def run(level, program_path, timeout=900):
    program = open(program_path, encoding="utf-8").read()
    names = test_names(level)
    built, log, out = build_and_run(level, program, timeout=timeout)
    results = parse(level, out) if built else {}
    tests = []
    for name in names:
        r = results.get(name)
        tests.append({"name": name, "pass": bool(r and r["pass"]),
                      "detail": (r["detail"] if r else ("not run: build failed" if not built else "not reported"))})
    return {"compiled": built, "passed": sum(t["pass"] for t in tests), "total": len(names), "tests": tests,
            "log": (log + out)[-6000:]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("level", type=int)
    ap.add_argument("program")
    ap.add_argument("--json")
    ap.add_argument("--trace", type=int)
    a = ap.parse_args()
    if a.trace:
        built, log, out = build_and_run(a.level, open(a.program, encoding="utf-8").read(),
                                        extra_args=("--trace", str(a.trace)))
        print(out if built else "BUILD FAILED\n" + log)
        return
    r = run(a.level, a.program)
    if not r["compiled"]:
        print("BUILD FAILED\n" + r["log"])
    for t in r["tests"]:
        print(("PASS " if t["pass"] else "FAIL ") + t["name"] + ("" if t["pass"] else "  | " + t["detail"]))
    print(f"\n{r['passed']}/{r['total']} passed")
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump({k: v for k, v in r.items() if k != "log"}, f, indent=1)


if __name__ == "__main__":
    main()
