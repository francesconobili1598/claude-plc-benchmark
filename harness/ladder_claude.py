"""Run the benchmark for Level 2 or 3: Claude writes (L2) or modifies (L3) CellControl, the frozen tests score it.

Same method as run_claude.py (Level 1, frozen and untouched):
  round 0      Claude gets the document only (L2: the spec; L3: the change request with the legacy
               program inside) and hands in a program. This is the first-try score.
  rounds 1..3  Claude gets its last program plus a commissioning report: the names and messages of
               the failing tests, or the compiler errors. It hands in a corrected program.
               Stops early when every test passes.

Claude runs headless through Claude Code with the exact same isolation as Level 1 (call_claude from
run_claude.py): every tool disabled, no MCP servers, no skills, no settings, an empty working directory
and the same one-line system prompt. It never sees the tests, the plant model or the reference programs.
The only addition: CLAUDE_CODE_MAX_OUTPUT_TOKENS is raised so a long program is not cut off mid-answer.

Usage: python ladder_claude.py LEVEL [--attempts 5] [--rounds 3] [--model opus] [--workers 3]
Results: results/levelN/attempt_NN/round_R.st, round_R.json, round_R_answer.md, results/levelN/runs.jsonl
"""

import argparse
import concurrent.futures as cf
import json
import os
import re

import ladder
import run_claude

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
os.environ.setdefault("CLAUDE_CODE_MAX_OUTPUT_TOKENS", "64000")

HANDIN = ("Reply with the complete program in a single code block that starts with ```st and contains "
          "FUNCTION_BLOCK CellControl with exactly the interface required, plus any helper types or function "
          "blocks it needs. Nothing after the code block.")


def document(level):
    text = open(ladder.path(level, "spec"), encoding="utf-8").read()
    if level == 3:
        legacy = open(os.path.join(ROOT, "level3", "legacy", "cell_legacy.st"), encoding="utf-8").read()
        text = text.replace("{{LEGACY_PROGRAM}}", legacy.strip())
    return text.strip()


def extract_st(result):
    blocks = re.findall(r"```[a-zA-Z]*\s*\n(.*?)```", result, re.S)
    blocks = [b for b in blocks if re.search(r"FUNCTION_BLOCK\s+CellControl", b, re.I)]
    return blocks[-1].strip() + "\n" if blocks else None


def first_prompt(doc):
    return doc + "\n\n" + HANDIN


def fix_prompt(doc, program, report):
    return (doc + "\n\n"
            "You handed in the program below. The machine builder ran their commissioning tests on it.\n\n"
            "Your program:\n```st\n" + program.strip() + "\n```\n\n"
            "Commissioning report:\n" + report.strip() + "\n\n"
            "Fix the program so it meets the requirements. " + HANDIN)


def attempt(level, n, rounds, model, doc):
    out_dir = os.path.join(ROOT, "results", f"level{level}", f"attempt_{n:02d}")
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
            prompt = first_prompt(doc) if rnd == 0 else fix_prompt(doc, program, report)
            d = run_claude.call_claude(prompt, model)
            st = extract_st(d.get("result", ""))
            with open(os.path.join(out_dir, f"round_{rnd}_answer.md"), "w", encoding="utf-8") as f:
                f.write(d.get("result", ""))
            row = {"level": level, "attempt": n, "round": rnd, **run_claude.usage_of(d),
                   "stop_reason": d.get("stop_reason")}
            if st is None:
                row.update({"compiled": False, "passed": 0, "total": len(ladder.test_names(level)), "tests": [],
                            "note": "no code block"})
            else:
                program = st
                with open(st_path, "w", encoding="utf-8", newline="\n") as f:
                    f.write(st)
                r = ladder.run(level, st_path)
                row.update({k: r[k] for k in ("compiled", "passed", "total", "tests")})
                row["log_tail"] = r["log"][-1500:]
            with open(js_path, "w", encoding="utf-8") as f:
                json.dump(row, f, indent=1)
        rows.append(row)
        print(f"level {level} attempt {n:02d} round {rnd}: {row['passed']}/{row['total']}"
              f"{'' if row.get('compiled') else ' (did not compile)'}", flush=True)
        if row["passed"] == row["total"] or program is None:
            break
        report = run_claude.report_for({**row, "log": row.get("log_tail", "")})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("level", type=int)
    ap.add_argument("--attempts", type=int, default=5)
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--model", default="opus")
    ap.add_argument("--workers", type=int, default=3)
    a = ap.parse_args()
    doc = document(a.level)
    os.makedirs(os.path.join(ROOT, "results", f"level{a.level}"), exist_ok=True)
    with cf.ThreadPoolExecutor(max_workers=a.workers) as ex:
        futs = {ex.submit(attempt, a.level, n, a.rounds, a.model, doc): n for n in range(1, a.attempts + 1)}
        for fut in cf.as_completed(futs):
            rows = fut.result()
            with open(os.path.join(ROOT, "results", f"level{a.level}", "runs.jsonl"), "a", encoding="utf-8") as f:
                for row in rows:
                    f.write(json.dumps({k: v for k, v in row.items() if k != "log_tail"}) + "\n")


if __name__ == "__main__":
    main()
