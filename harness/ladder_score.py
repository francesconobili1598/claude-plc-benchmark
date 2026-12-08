"""Summarise Level 2 or 3: first-try scores, fix rounds, which tests fail, tokens, cost, program length.

Usage: python ladder_score.py LEVEL   (reads results/levelN/attempt_*/round_*.json, writes results/levelN/scoreboard.md)
"""

import glob
import json
import os
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def load(level):
    att = {}
    for p in sorted(glob.glob(os.path.join(ROOT, "results", f"level{level}", "attempt_*", "round_*.json"))):
        r = json.load(open(p, encoding="utf-8"))
        st = p[:-5] + ".st"
        r["lines"] = sum(1 for _ in open(st, encoding="utf-8")) if os.path.exists(st) else 0
        att.setdefault(r["attempt"], []).append(r)
    for rows in att.values():
        rows.sort(key=lambda r: r["round"])
    return att


def main():
    level = int(sys.argv[1])
    att = load(level)
    if not att:
        print("no results")
        return
    total = next(iter(att.values()))[0]["total"]
    lines = [f"# Scoreboard, Level {level}", "",
             "| Attempt | First try | After fix rounds | Rounds used | Lines (first try) | Output tokens (all rounds) | Cost (list price) | Wall time |",
             "|---|---|---|---|---|---|---|---|"]
    first_fail, final_fail = Counter(), Counter()
    firsts, finals = [], []
    for n, rows in sorted(att.items()):
        f, last = rows[0], rows[-1]
        firsts.append(f["passed"])
        finals.append(last["passed"])
        out_tok = sum(r.get("output_tokens") or 0 for r in rows)
        cost = sum(r.get("cost_usd") or 0 for r in rows)
        wall = sum(r.get("wall_s") or 0 for r in rows)
        lines.append(f"| {n} | {f['passed']}/{f['total']}{'' if f.get('compiled') else ' (no compile)'} | "
                     f"{last['passed']}/{last['total']}{'' if last.get('compiled') else ' (no compile)'} | {len(rows) - 1} | "
                     f"{f['lines']} | {out_tok:,} | ${cost:.2f} | {wall/60:.1f} min |")
        for t in f.get("tests", []):
            if not t["pass"]:
                first_fail[t["name"]] += 1
        for t in last.get("tests", []):
            if not t["pass"]:
                final_fail[t["name"]] += 1
    k = len(att)
    lines += ["", f"First try: mean {sum(firsts)/k:.1f}/{total}, min {min(firsts)}, max {max(firsts)}; "
                  f"{sum(1 for x in firsts if x == total)}/{k} perfect.",
              f"After fix rounds: mean {sum(finals)/k:.1f}/{total}; {sum(1 for x in finals if x == total)}/{k} perfect.", "",
              f"## Tests failed on the first try (attempts out of {k})", ""]
    lines += [f"- {c}x {name}" for name, c in first_fail.most_common()] or ["- none"]
    lines += ["", "## Tests still failing after the fix rounds", ""]
    lines += [f"- {c}x {name}" for name, c in final_fail.most_common()] or ["- none"]
    lines += ["", "## Per round", ""]
    for n, rows in sorted(att.items()):
        lines.append(f"- attempt {n}: " + " -> ".join(f"{r['passed']}" for r in rows))
    out = "\n".join(lines) + "\n"
    open(os.path.join(ROOT, "results", f"level{level}", "scoreboard.md"), "w", encoding="utf-8").write(out)
    print(out)


if __name__ == "__main__":
    main()
