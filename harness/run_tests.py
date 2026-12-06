"""Compile a SorterControl program with STruC++ and run the frozen acceptance tests.

Usage: python run_tests.py PROGRAM.st [--json OUT.json]

The program file is concatenated with sim/sorter_plant.st (plant + rig) into one source.
STruC++ compiles it to C++ (source.cpp/.hpp); g++ builds it with tests/bench.cpp, which runs
the 15 tests scan by scan with a 10 ms IEC clock. Prints a summary; --json writes per-test results.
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
PLANT = os.path.join(ROOT, "sim", "sorter_plant.st")
BENCH = os.path.join(ROOT, "tests", "bench.cpp")
TOOLS = os.path.expanduser(os.path.join("~", "plc_tools"))
STRUCPP = os.environ.get("STRUCPP", os.path.join(TOOLS, "strucpp_x", "strucpp", "strucpp.exe"))
GPP_DIR = os.environ.get("GPP_DIR", os.path.join(TOOLS, "w64devkit", "bin"))

RUNTIME = os.path.join(os.path.dirname(STRUCPP), "runtime", "include")
TEST_NAMES = re.findall(r'^\s*\{"(T\d\d [^"]+)"', open(BENCH, encoding="utf-8").read(), re.M)


def run(program_path, timeout=600):
    with open(program_path, encoding="utf-8") as f:
        program = f.read()
    with open(PLANT, encoding="utf-8") as f:
        plant = f.read()
    env = dict(os.environ)
    env["PATH"] = GPP_DIR + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="plcbench-") as tmp:
        src = os.path.join(tmp, "source.st")
        with open(src, "w", encoding="utf-8", newline="\n") as f:
            f.write(program.rstrip() + "\n\n" + plant)
        log = ""
        p = subprocess.run([STRUCPP, "source.st", "-o", "source.cpp"], cwd=tmp, env=env, capture_output=True,
                           text=True, encoding="utf-8", errors="replace", timeout=timeout)
        log += (p.stdout or "") + (p.stderr or "")
        if p.returncode == 0 and os.path.exists(os.path.join(tmp, "source.cpp")):
            p = subprocess.run([os.path.join(GPP_DIR, "g++.exe"), "-std=c++17", "-O1", "-I", RUNTIME, "-I", tmp,
                                "source.cpp", BENCH, "-o", "bench.exe"], cwd=tmp, env=env, capture_output=True,
                               text=True, encoding="utf-8", errors="replace", timeout=timeout)
            log += (p.stdout or "") + (p.stderr or "")
            if p.returncode == 0:
                p = subprocess.run([os.path.join(tmp, "bench.exe")], cwd=tmp, env=env, capture_output=True,
                                   text=True, encoding="utf-8", errors="replace", timeout=timeout)
                log += (p.stdout or "") + (p.stderr or "")
    out = log
    return parse(out, p.returncode)


def parse(out, code):
    results = {}
    lines = out.splitlines()
    for i, line in enumerate(lines):
        m = re.match(r"\s*\[(PASS|FAIL)\]\s+(.*\S)", line)
        if m:
            status, name = m.group(1), m.group(2)
            detail = []
            j = i + 1
            while j < len(lines) and not re.match(r"\s*\[(PASS|FAIL)\]", lines[j]) and lines[j].strip() \
                    and not lines[j].startswith("---"):
                detail.append(lines[j].strip())
                j += 1
            results[name] = {"pass": status == "PASS", "detail": " ".join(detail)[:400]}
    compiled = bool(results)
    tests = []
    for name in TEST_NAMES:
        r = results.get(name)
        tests.append({"name": name, "pass": bool(r and r["pass"]),
                      "detail": (r["detail"] if r else ("not run: build failed" if not compiled else "not reported"))})
    return {"compiled": compiled, "passed": sum(t["pass"] for t in tests), "total": len(TEST_NAMES),
            "tests": tests, "exit_code": code, "log": out[-6000:] if not compiled else out[-3000:]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("program")
    ap.add_argument("--json")
    a = ap.parse_args()
    r = run(a.program)
    if not r["compiled"]:
        print("BUILD FAILED\n" + r["log"])
    for t in r["tests"]:
        print(("PASS " if t["pass"] else "FAIL ") + t["name"] + ("" if t["pass"] else "  | " + t["detail"]))
    print(f"\n{r['passed']}/{r['total']} passed")
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main()
