#!/usr/bin/env python3
"""Write the proof case of a new Design tool.

    gen.py                         # every new tool without a case (not in backlog.txt)
    gen.py VERB [VERB...]          # these tools (also removes them from backlog.txt once their case passes)
    gen.py VERB --skeleton         # only the skeleton, no agent
    options: --sock PATH           # running app the agent proves its case against (default $ORCA_CAD_MCP)

Without --skeleton a headless coding agent (`claude -p`) completes the case from the tool's table row and the existing
cases. The agent's word is not taken: this script runs the case itself and reports PASS or FAIL. A FAIL is kept — it is
either a case to finish or a real bug in the tool, and the gate stays red until one of the two is fixed.
"""
import os
import re
import subprocess
import sys

import proof

HERE = proof.HERE
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))

PROMPT = """You are adding the proof case for the Design tool '{verb}' of this CAD application.
Its row in src/slic3r/GUI/CAD/DesignOffer.hpp is:
{row}
Read scripts/CAD/proof/proof.py (the contract is in its docstring) and two or three files in scripts/CAD/proof/cases/.
Then complete scripts/CAD/proof/cases/{verb}.py: fixture(app, w) builds a model that depends on a sketch whose width is w,
apply(app) uses the tool the way a user does (app.verb / app.view / app.click_world / app.confirm), never by creating the
feature through a kernel-level call that the GUI does not use. Find out how the tool is driven by reading
src/slic3r/GUI/CAD/DesignPanel.cpp and McpControl.cpp. Run it with:
    python3 scripts/CAD/proof/proof.py {sock} --only {verb}
Edit only that case file. Never weaken or skip an invariant, and never change application code: if the tool really breaks
an invariant, leave the case as it is and say which invariant fails and why."""


def offer_row(verb):
    with open(proof.OFFER, encoding="utf-8") as f:
        for line in f:
            if re.match(r'\s*\{"%s",' % re.escape(verb), line):
                return line.strip()
    raise SystemExit("no tool '%s' in DesignOffer.hpp" % verb)


def skeleton(verb):
    path = os.path.join(HERE, "cases", verb + ".py")
    if not os.path.exists(path):
        row = offer_row(verb)
        with open(path, "w") as f:
            f.write('"""%s (generated skeleton)."""\nVERBS = ["%s"]\n\n\n'
                    'def fixture(app, w):\n    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})\n'
                    '    app.verb("extrude")\n    app.confirm()\n\n\n'
                    'def apply(app):\n    app.verb("%s")\n    app.confirm()\n' % (row.split('"')[3], verb, verb))
    return path


def drop_from_backlog(verb):
    p = os.path.join(HERE, "backlog.txt")
    with open(p) as f:
        lines = f.readlines()
    with open(p, "w") as f:
        f.writelines(line for line in lines if line.strip() != verb)


def main(argv):
    sock = os.environ.get("ORCA_CAD_MCP", "/tmp/orca-cad-mcp.sock")
    if "--sock" in argv:
        i = argv.index("--sock")
        sock = argv[i + 1]
        del argv[i:i + 2]
    only_skeleton = "--skeleton" in argv
    verbs = [a for a in argv if not a.startswith("--")] or proof.coverage(verbose=False)[0]
    bad = 0
    for verb in verbs:
        existed = os.path.exists(os.path.join(HERE, "cases", verb + ".py"))
        path = skeleton(verb)
        if only_skeleton:
            print("skeleton %s" % os.path.relpath(path, ROOT))
            continue
        if not existed:
            subprocess.run(["claude", "-p", PROMPT.format(verb=verb, row=offer_row(verb), sock=sock),
                            "--allowedTools", "Read,Grep,Glob,Edit(scripts/CAD/proof/cases/%s.py)," % verb
                            + "Bash(python3 scripts/CAD/proof/proof.py:*)"], cwd=ROOT, timeout=1800, check=False)
        ok = subprocess.run([sys.executable, os.path.join(HERE, "proof.py"), sock, "--only", verb], check=False).returncode == 0
        bad += not ok
        if ok:
            drop_from_backlog(verb)
        print("%s %s" % ("PROVED" if ok else "NOT PROVED", verb))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
