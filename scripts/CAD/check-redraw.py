#!/usr/bin/env python3
"""An agent can change one feature without recreating the part, and a wipe has to be asked for.

Rig check against a running app: argv[1] or env ORCA_CAD_MCP is its socket, started with ORCA_CAD_MCP_UI=1 and showing the
Design tab. It also reads the bridge and the Assistant's system prompt from this tree. Exit 1 on any FAIL.
"""
import json
import math
import os
import re
import socket
import subprocess
import sys
import tempfile

SOCK = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("ORCA_CAD_MCP", "/tmp/orca-cad-mcp.sock")
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
RULE = "never recreate"
fails = []


def raw(method, params=None):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(90)
        s.connect(SOCK)
        s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}) + "\n").encode())
        buf = b""
        while b"\n" not in buf:
            chunk = s.recv(1 << 20)
            if not chunk:
                break
            buf += chunk
    return json.loads(buf)


def call(method, **params):
    reply = raw(method, params)
    if "error" in reply:
        raise RuntimeError(f"{method}: {reply['error'].get('message')}")
    return reply["result"]


def refusal(method, **params):
    """The message of a refused call, or None when it was carried out."""
    reply = raw(method, params)
    if "error" in reply:
        return str(reply["error"].get("message"))
    return None if reply["result"].get("ok", True) else str(reply["result"].get("error"))


def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name, "" if ok else detail)
    if not ok:
        fails.append(name)


def types():
    return [f["type"] for f in call("describe_scene")["features"]]


def volume():
    return call("mass_properties", body=0)["volume"]


def plate_with_hole():
    """Sketch, extrude, circle sketch dimensioned 6, cut. Features 0..3."""
    call("new_document", fresh=True, discard_changes=True)
    call("sketch_begin", plane="XY")
    call("sketch_add", rect=[0, 0, 40, 20])
    call("sketch_commit")
    call("extrude", sketch=0, distance=10)
    call("sketch_begin", plane="XY")
    call("sketch_add", entities=[{"type": "circle", "center": [20, 10], "radius": 3}], infer=False)
    call("sketch_constrain", constraints=[{"type": "diameter", "a": 0, "value": 6}])
    call("sketch_commit")
    call("extrude", sketch=2, distance=10, boolean="subtract")


def holed(d):
    return 40 * 20 * 10 - 10 * math.pi * d * d / 4


# --- the values of a feature can be read -------------------------------------------------------
plate_with_hole()
extrude = call("list_fields", feature=1)
check("list_fields gives an extrude's current distance", (extrude.get("values") or {}).get("distance") == 10, extrude)
sketch = call("list_fields", feature=2)
dims = [(d.get("field"), d.get("kind"), d.get("value")) for d in sketch.get("dimensions") or []]
check("list_fields gives a sketch's dimensions with their values", dims == [("dim:0", "diameter", 6)], sketch)

# --- one value changes in place ----------------------------------------------------------------
before = types()
call("set_feature_expr", feature=2, field="dim:0", expr="8")
check("set_feature_expr changes the hole to 8 in place", types() == before and abs(volume() - holed(8)) < 1e-6 * holed(8),
      (types(), volume()))

# --- a typed value replaces the dimension, it does not add one ----------------------------------
plate_with_hole()
call("sketch_edit", sketch=2)
call("sketch_select", entities=[0])
call("sketch_set_value", value=8)
call("sketch_commit")
dims = [(d["kind"], d["value"]) for d in call("sketch_dimensions", sketch=2)["dimensions"]]
check("sketch_set_value leaves one diameter of 8", dims == [("diameter", 8)], dims)
check("the cut follows the typed diameter", abs(volume() - holed(8)) < 1e-6 * holed(8), volume())

# --- a wipe must be asked for ------------------------------------------------------------------
plate_with_hole()
before, vol = types(), volume()
why = refusal("new_document")
check("new_document on a design is refused without discard_changes", why is not None and "discard_changes" in why, why)
check("the refused new_document changes nothing", types() == before and abs(volume() - vol) < 1e-9, types())
why = refusal("new_document", fresh=True)
check("fresh alone is not consent to discard", why is not None and types() == before, why)
call("batch", commands=[{"command": "set_variable", "params": {"name": "w", "expr": "1"}}])
why = refusal("batch", commands=[{"command": "new_document", "params": {}}])
check("new_document inside batch is refused too", types() == before, (why, types()))
check("with discard_changes the design is cleared", call("new_document", discard_changes=True)["ok"] and types() == [])
check("an empty design needs no discard_changes", refusal("new_document") is None)

call("new_document", fresh=True, discard_changes=True)
call("sketch_begin", plane="XY")
call("sketch_add", rect=[0, 0, 10, 10])
call("sketch_commit")
call("extrude", sketch=0, distance=5)
call("extrude", sketch=0, distance=8, boolean="add")
before = types()
why = refusal("ui.tree", event="delete", row=0)
check("deleting a sketch that takes the whole design is refused", why is not None and "discard_changes" in why, (why, types()))
check("the refused delete changes nothing", types() == before, types())
call("ui.tree", event="delete", row=2)
check("deleting one feature of three is an ordinary delete", types() == before[:2], types())

# --- undo is not a way to start over -----------------------------------------------------------
def boxes(n):
    call("new_document", fresh=True, discard_changes=True)
    for i in range(n):
        call("primitive", shape="box", at=[15 * i, 0, 0], width=10, depth=10, height=5, boolean="new")


def bodies():
    return len(call("inspect_design", measure=False)["bodies"])


def depth():
    return call("inspect_design", measure=False)["undo_depth"]


boxes(6)
full, n, step = types(), len(types()), len(types()) // 6
# the reset loop of a client script: undo until one body is left, reading in between and ignoring the replies
why, done = None, 0
for _ in range(30):
    if bodies() <= 1:
        break
    why = refusal("undo")
    if why:
        break
    done += 1
check("two undos in a row pass and the third is refused, however little it removes",
      why is not None and done == 2 and len(types()) == n - 2 * step, (done, len(types()), why))
check("the refusal says what to do instead and how to restore", why is not None and all(
    w in why for w in ("fillet", "set_feature_expr", "rebuild", "redo 2 times", "discard_changes")), why)
check("asking again is refused again", refusal("undo") is not None and len(types()) == n - 2 * step, types())
call("redo")
call("redo")
check("redo brings back what the run removed", types() == full, types())

boxes(8)
call("undo")
call("undo")
call("redo")
call("undo")
call("undo")
check("a redo starts the count again", len(types()) == 5 * step, types())
call("primitive", shape="box", at=[200, 0, 0], width=10, depth=10, height=5, boolean="new")
call("undo")
call("undo")
check("a new change starts the count again", len(types()) == 4 * step and refusal("undo") is not None, types())
for _ in range(3):
    call("undo", discard_changes=True)
check("with discard_changes the user's undos go through", len(types()) == step, types())

boxes(6)
d = depth()
why = refusal("batch", commands=[{"command": "undo", "params": {}}] * 3)
check("a third undo inside batch is refused", why is not None, (why, types()))
check("the refused batch leaves design and undo history as they were", types() == full and depth() == d, (types(), depth(), d))
call("batch", commands=[{"command": "undo", "params": {}}] * 2)
check("two undos inside batch pass", len(types()) == n - 2 * step, types())
check("and the next one counts them", refusal("undo") is not None, types())

boxes(1)
call("undo")
for _ in range(3):
    r = call("undo")
check("with nothing to undo the reply stays a normal did:false", r["ok"] and r["did"] is False, r)

boxes(1)
call("nut_trap", designation="M3", x=0, y=0, plane="XY", bolt=True)
grown = len(types())
reply = raw("undo")
check("one undo of one step that added several features is never refused",
      grown - step >= 3 and "error" not in reply and len(types()) == step, (grown, len(types()), reply.get("error")))

# --- a refused fillet says what to try -----------------------------------------------------------
boxes(1)
before = types()
for verb, size in (("fillet", "radius"), ("chamfer", "distance")):
    why = refusal(verb, body=0, where={"extreme": "max_z", "kind": "line"}, **{size: 50})
    check(f"a refused {verb} says to use a smaller {size} and keep the part",
          why is not None and "smaller " + size in why and "rebuild" in why, why)
    check(f"the refused {verb} changes nothing", types() == before, types())

# --- the agent is told to edit ------------------------------------------------------------------
tools = {t["name"]: t.get("summary", "") for t in call("describe_tools")["tools"]}
check("set_feature_expr says it sets a value", "set" in tools["set_feature_expr"].lower().split("bind")[0], tools["set_feature_expr"])
check("list_fields says it gives values", "value" in tools["list_fields"].lower(), tools["list_fields"])
check("sketch_set_value says a circle takes its diameter", "diameter" in tools["sketch_set_value"], tools["sketch_set_value"])
check("new_document says it is no way to change something", "discard_changes" in tools["new_document"], tools["new_document"])

bridge = os.path.join(ROOT, "resources", "cad", "orca_cad_mcp_bridge.py")
with tempfile.TemporaryDirectory() as home:
    out = subprocess.run([sys.executable, bridge, SOCK], input='{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}\n',
                         capture_output=True, text=True, timeout=60, env=dict(os.environ, HOME=home)).stdout
instructions = json.loads(out)["result"].get("instructions", "")
check("the bridge's instructions carry the edit rule", RULE in instructions, instructions)

source = open(os.path.join(ROOT, "src", "slic3r", "GUI", "CAD", "LlmAgent.cpp")).read()
prompt = re.search(r'const char\* kSystemPrompt =\s*((?:"(?:[^"\\]|\\.)*"\s*)+);', source).group(1)
prompt = "".join(re.findall(r'"((?:[^"\\]|\\.)*)"', prompt))
check("the Assistant's system prompt carries the edit rule", RULE in prompt, prompt)
named = set(re.findall(r"\b[a-z]+_[a-z_]+\b", prompt + " " + instructions)) - {"discard_changes"}
check("every command the rule names exists", named <= set(tools), sorted(named - set(tools)))

print(f"{len(fails)} failed")
sys.exit(1 if fails else 0)
