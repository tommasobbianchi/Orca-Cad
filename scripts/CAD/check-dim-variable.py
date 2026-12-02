#!/usr/bin/env python3
"""A sketch dimension typed as a variable stays bound to it: change the variable and the body follows.

Rig check (proofrig.sh --keep). Fresh app only: it opens a sketch.
Invariant: width typed as `altezza` -> commit -> extrude -> altezza 40 -> 60 => the body's width goes 40 -> 60.
"""
import sys, time, json, importlib.util

sys.argv = ["x", "--display", ":12", "--sock", "/tmp/proof.sock", "--attach", "--trace", "/tmp/dimvar-trace.log"]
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
ce.call("set_variable", name="altezza", expr="40")
ce.call("sketch_begin", plane="XY"); time.sleep(1)
ce.key("Escape", 0.6); ce.key("R", 0.8)
ce.click(1030, 540); ce.click(1300, 640); time.sleep(2)
ce.typ("altezza", 0.4); ce.key("Return", 1.0)          # width field
ce.key("Return", 1.0); ce.key("Escape", 0.8)           # height field: keep the drawn value
ce.call("sketch_commit")
dims = ce.call("sketch_dimensions", sketch=0)["dimensions"]
bound = [d for d in dims if d["expr"] == "altezza"]
check("commit keeps the binding", len(bound) == 1, json.dumps(dims)[:200])

ce.call("extrude", sketch=0, distance=10)
w0 = body_extent()
check("body width follows the typed value", abs(w0 - 40) < 1e-3, f"{w0}")
ce.call("set_variable", name="altezza", expr="60")
w1 = body_extent()
check("changing the variable moves the body", abs(w1 - 60) < 1e-3, f"{w1}")

print("RESULT", "FAIL " + ",".join(fails) if fails else "ok")
sys.exit(1 if fails else 0)
