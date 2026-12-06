"""Run the benchmark: Claude writes SorterControl from spec/SPEC.md, the frozen tests score it.

Each attempt is independent:
  round 0      Claude gets the spec only and hands in a program (the first-try score).
  rounds 1..3  Claude gets its last program plus a commissioning report: the names and messages of
               the failing tests, or the compiler errors. It hands in a corrected program.
               Stops early at 15/15.

Claude runs headless through Claude Code with every tool disabled (no file access, no compiler,
no web), a neutral system prompt and an empty working directory, so it never sees the tests,
the plant model or the reference program. Checked with check_isolation.py.

Usage: python run_claude.py [--attempts 5] [--rounds 3] [--model opus] [--workers 3]
Results: results/attempt_NN/round_R.st, results/attempt_NN/round_R.json, results/runs.jsonl
"""

import argparse
import concurrent.futures as cf
import json
import os
import re
import shutil
import subprocess
import tempfile
import time

import run_tests

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SPEC = os.path.join(ROOT, "spec", "SPEC.md")
RESULTS = os.path.join(ROOT, "results")
SYSTEM = "You are an experienced PLC programmer. Follow the requested output format exactly."

HANDIN = ("Reply with the complete program in a single code block that starts with ```st and contains "
          "FUNCTION_BLOCK SorterControl with exactly the interface in the specification, plus any helper "
          "types or function blocks it needs. Nothing after the code block.")


def call_claude(text, model):
    exe = shutil.which("claude") or shutil.which("claude.exe")
    # --tools "" drops the built-in tools; --strict-mcp-config drops every MCP server (including
    # claude.ai connectors); --disable-slash-commands drops skills; --setting-sources "" drops settings.
    cmd = [exe, "-p", "--tools", "", "--strict-mcp-config", "--disable-slash-commands",
           "--setting-sources", "", "--no-session-persistence",
           "--model", model, "--output-format", "json", "--system-prompt", SYSTEM]
    t0 = time.time()
    with tempfile.TemporaryDirectory() as tmp:  # neutral working directory: no project files around
        p = subprocess.run(cmd, input=text, capture_output=True, text=True, encoding="utf-8", cwd=tmp,
                           timeout=1800)
    d = json.loads(p.stdout)
    if d.get("is_error"):
        raise RuntimeError(d.get("result"))
    d["_wall_s"] = round(time.time() - t0, 1)
    return d


def extract_st(result):
    blocks = re.findall(r"```[a-zA-Z]*\s*\n(.*?)```", result, re.S)
    blocks = [b for b in blocks if re.search(r"FUNCTION_BLOCK\s+SorterControl", b, re.I)]
    return blocks[-1].strip() + "\n" if blocks else None


def first_prompt(spec):
    return spec.strip() + "\n\n" + HANDIN


def fix_prompt(spec, program, report):
    return (spec.strip() + "\n\n"
            "You handed in the program below. The machine builder ran their commissioning tests on it.\n\n"
            "Your program:\n```st\n" + program.strip() + "\n```\n\n"
            "Commissioning report:\n" + report.strip() + "\n\n"
            "Fix the program so it meets the specification. " + HANDIN)


def report_for(r):
    if not r["compiled"]:
        log = r["log"]
        lines = [l for l in log.splitlines() if l.strip()]
        return "The program did not compile. Compiler output:\n" + "\n".join(lines[:60])[:4000]
    failed = [t for t in r["tests"] if not t["pass"]]
    head = f"{r['passed']} of {r['total']} tests passed. Failed tests:\n"
    return head + "\n".join(f"- {t['name']}: {t['detail']}" for t in failed)


def usage_of(d):
    u = d.get("usage", {}) or {}
    return {"input_tokens": u.get("input_tokens", 0) + u.get("cache_read_input_tokens", 0)
            + u.get("cache_creation_input_tokens", 0),
            "output_tokens": u.get("output_tokens", 0),
            "cost_usd": d.get("total_cost_usd"), "wall_s": d.get("_wall_s"),
            "model": next(iter((d.get("modelUsage") or {}).keys()), None)}


def attempt(n, rounds, model, spec):
    out_dir = os.path.join(RESULTS, f"attempt_{n:02d}")
    os.makedirs(out_dir, exist_ok=True)
    rows = []
    program, report = None, None
    for rnd in range(rounds + 1):
        st_path = os.path.join(out_dir, f"round_{rnd}.st")
        js_path = os.path.join(out_dir, f"round_{rnd}.json")
        if os.path.exists(js_path):  # resume
            row = json.load(open(js_path, encoding="utf-8"))
            program = open(st_path, encoding="utf-8").read() if os.path.exists(st_path) else program
        else:
            prompt = first_prompt(spec) if rnd == 0 else fix_prompt(spec, program, report)
            d = call_claude(prompt, model)
            st = extract_st(d.get("result", ""))
            with open(os.path.join(out_dir, f"round_{rnd}_answer.md"), "w", encoding="utf-8") as f:
                f.write(d.get("result", ""))
            row = {"attempt": n, "round": rnd, **usage_of(d)}
            if st is None:
                row.update({"compiled": False, "passed": 0, "total": 15, "tests": [], "note": "no code block"})
            else:
                program = st
                with open(st_path, "w", encoding="utf-8", newline="\n") as f:
                    f.write(st)
                r = run_tests.run(st_path)
                row.update({k: r[k] for k in ("compiled", "passed", "total", "tests")})
                row["log_tail"] = r["log"][-1500:]
            with open(js_path, "w", encoding="utf-8") as f:
                json.dump(row, f, indent=1)
        rows.append(row)
        print(f"attempt {n:02d} round {rnd}: {row['passed']}/{row['total']}"
              f"{'' if row.get('compiled') else ' (did not compile)'}", flush=True)
        if row["passed"] == row["total"] or program is None:
            break
        report = report_for({**row, "log": row.get("log_tail", "")})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--attempts", type=int, default=5)
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--model", default="opus")
    ap.add_argument("--workers", type=int, default=3)
    a = ap.parse_args()
    spec = open(SPEC, encoding="utf-8").read()
    os.makedirs(RESULTS, exist_ok=True)
    with cf.ThreadPoolExecutor(max_workers=a.workers) as ex:
        futs = {ex.submit(attempt, n, a.rounds, a.model, spec): n for n in range(1, a.attempts + 1)}
        for fut in cf.as_completed(futs):
            rows = fut.result()
            with open(os.path.join(RESULTS, "runs.jsonl"), "a", encoding="utf-8") as f:
                for row in rows:
                    f.write(json.dumps({k: v for k, v in row.items() if k != "log_tail"}) + "\n")


if __name__ == "__main__":
    main()
