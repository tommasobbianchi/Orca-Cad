#!/usr/bin/env python3
"""A sketch dimension typed as a variable stays bound to it: change the variable and the body follows.

Rig check (proofrig.sh --keep) and last step of proof/gate.sh. Fresh app only: it opens a sketch.
Display and socket: env ORCA_PROOF_DISPLAY (number, default 12) and ORCA_CAD_MCP (default /tmp/proof.sock).
Negative test: ORCA_DIMVAR_SABOTAGE=1 skips the variable change, so "changing the variable moves the body"
must print FAIL and the script must exit 1 (proves the check can reject a body that does not follow).
Invariant: width typed as `altezza` -> commit -> extrude -> altezza 40 -> 60 => the body's width goes 40 -> 60.
"""
import os, sys, time, json, importlib.util

sys.argv = ["x", "--display", ":" + os.environ.get("ORCA_PROOF_DISPLAY", "12"),
            "--sock", os.environ.get("ORCA_CAD_MCP", "/tmp/proof.sock"), "--attach", "--trace", "/tmp/dimvar-trace.log"]
here = __file__.rsplit("/", 1)[0]
spec = importlib.util.spec_from_file_location("ce", here + "/check-gui-click-edit.py")
ce = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ce)


def body_extent():
    """x extent of the first body, from describe_scene."""
    b = ce.call("describe_scene")["bodies"][0]
    bb = b.get("bbox") or b
    lo, hi = bb.get("min") or bb.get("lo"), bb.get("max") or bb.get("hi")
    return hi[0] - lo[0]


fails = []

def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name, detail)
    if not ok:
        fails.append(name)


ce.win()
ce.call("screenshot", path="/tmp/dimvar-view.png")   # brings the Design tab to the front (a fresh app starts on Home)
for attempt in range(7):   # earlier gate cases may leave a card or sketch open: close it, start from an empty document
    try:
        ce.call("sketch_cancel")
    except RuntimeError:
        pass
    try:
        ce.call("new_document", discard_changes=True)
        break
    except RuntimeError:
        if attempt == 6:
            raise
        ce.key("Escape", 0.6)
ce.call("screenshot", path="/tmp/dimvar-view.png"); time.sleep(1)   # new_document can leave another tab in front
ce.call("set_variable", name="altezza", expr="40")
ce.call("sketch_begin", plane="XY"); time.sleep(1)
ce.key("Escape", 0.6)          # drops the tool sketch_begin leaves active; with none active it leaves the sketch instead
try:
    ce.call("sketch_describe")
except RuntimeError:           # it left: open the sketch again (R outside a sketch would open the Revolve card)
    ce.call("sketch_begin", plane="XY"); time.sleep(1)
ce.key("R", 0.8)
ce.click(500, 820); ce.click(780, 980); time.sleep(2)   # low left of the canvas: clear of the help panel a proof case can leave mid-view
ce.typ("altezza", 0.4); ce.key("Return", 1.0)          # width field
ce.key("Return", 1.0); ce.key("Escape", 0.8)           # height field: keep the drawn value
lines = [e for e in ce.call("sketch_describe")["entities"] if e["type"] == "line"]
check("the rectangle tool drew 4 lines", len(lines) == 4, f"{len(lines)} lines")
if len(lines) != 4:
    print("RESULT FAIL " + ",".join(fails)); sys.exit(1)
idx = ce.call("sketch_commit")["sketch_index"]
check("sketch committed", idx >= 0, f"sketch_index {idx}")
if idx < 0:
    print("RESULT FAIL " + ",".join(fails)); sys.exit(1)
dims = ce.call("sketch_dimensions", sketch=idx)["dimensions"]
bound = [d for d in dims if d["expr"] == "altezza"]
check("commit keeps the binding", len(bound) == 1, json.dumps(dims)[:200])

ce.call("extrude", sketch=idx, distance=10)
w0 = body_extent()
check("body width follows the typed value", abs(w0 - 40) < 1e-3, f"{w0}")
if not os.environ.get("ORCA_DIMVAR_SABOTAGE"):
    ce.call("set_variable", name="altezza", expr="60")
w1 = body_extent()
check("changing the variable moves the body", abs(w1 - 60) < 1e-3, f"{w1}")

print("RESULT", "FAIL " + ",".join(fails) if fails else "ok")
sys.exit(1 if fails else 0)
