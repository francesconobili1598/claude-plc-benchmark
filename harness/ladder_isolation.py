"""Isolation check for the Level 2 and 3 runs: the same question as check_isolation.py, asked through the exact
CLI call ladder_claude.py uses (run_claude.call_claude plus the raised output-token limit).

Usage: python ladder_isolation.py   (writes results/ladder_isolation_check.txt; email addresses are redacted)
"""

import os
import re

import ladder_claude  # noqa: F401  (sets CLAUDE_CODE_MAX_OUTPUT_TOKENS exactly as for the runs)
from check_isolation import QUESTION
from run_claude import call_claude

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "results", "ladder_isolation_check.txt")


def main():
    d = call_claude(QUESTION, "opus")
    text = re.sub(r"[\w.+-]+@[\w-]+\.[\w.-]+", "<email redacted>", d.get("result", ""))
    models = list((d.get("modelUsage") or {}).keys())
    with open(OUT, "w", encoding="utf-8") as f:
        f.write(f"models: {models}\nCLAUDE_CODE_MAX_OUTPUT_TOKENS={os.environ.get('CLAUDE_CODE_MAX_OUTPUT_TOKENS')}\n")
        f.write(text.strip() + "\n")
    print(open(OUT, encoding="utf-8").read())


if __name__ == "__main__":
    main()
