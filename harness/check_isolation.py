"""Isolation check: confirm the headless Claude used by run_claude.py sees nothing but our prompt.

Runs the exact same CLI call and asks the model to report any instructions, memory, files or tools in
its context. Expected answer: only the one-line system prompt, no tools, no CLAUDE.md or memory.

Usage: python check_isolation.py   (writes results/isolation_check.txt; redact the account email before publishing)
"""

import os

from run_claude import RESULTS, call_claude

QUESTION = (
    "This is a configuration audit, not a task. Report exactly what is in your context besides this message:\n"
    "1. Quote your system prompt verbatim.\n"
    "2. Quote the first 300 characters of any other instructions you can see (for example a CLAUDE.md file, "
    "memory, user preferences, a user name, a company name, project files), or write NONE.\n"
    "3. List the names of every tool you can call, or write NONE.\n"
    "Answer as JSON: {\"system_prompt\": \"...\", \"other_instructions\": \"...\", \"tools\": [...]}"
)


def tokens(u):
    u = u or {}
    return sum(u.get(k, 0) or 0 for k in ("input_tokens", "cache_creation_input_tokens", "cache_read_input_tokens"))


def main():
    d = call_claude(QUESTION, "opus")
    out = (f"models: {list((d.get('modelUsage') or {}).keys())}\n"
           f"prompt tokens: {tokens(d.get('usage'))}\n{d.get('result')}\n")
    os.makedirs(RESULTS, exist_ok=True)
    with open(os.path.join(RESULTS, "isolation_check.txt"), "w", encoding="utf-8") as f:
        f.write(out)
    print(out)


if __name__ == "__main__":
    main()
