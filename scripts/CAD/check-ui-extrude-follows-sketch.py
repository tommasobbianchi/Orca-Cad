#!/usr/bin/env python3
"""Draw a rectangle, CLICK it in the view, extrude, chamfer, then edit the sketch: the solid must follow.
Needs a running app with the Design tab (ORCA_CAD_MCP_UI=1).   check-ui-extrude-follows-sketch.py [socket]"""
import json, socket, sys, time

SOCK = sys.argv[1] if len(sys.argv) > 1 else "/tmp/orca-cad-mcp.sock"


def call(method, **params):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(90)
    s.connect(SOCK)
    s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params}) + "\n").encode())
    buf = b""
    while b"\n" not in buf:
        d = s.recv(65536)
        if not d:
            break
        buf += d
    s.close()
    r = json.loads(buf.decode())
    if "error" in r:
        raise RuntimeError("%s: %s" % (method, r["error"]))
    return r["result"]


fails = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        fails.append(msg)


def size():
    b = call("inspect_design")["bodies"][0]
    lo, hi = b["bbox"]["min"], b["bbox"]["max"]
    return [round(hi[i] - lo[i], 3) for i in range(3)], b["volume"]


try:
    call("sketch_cancel")
except RuntimeError:
    pass
call("new_document", discard_changes=True)
call("sketch_begin", plane="XY")
call("sketch_add", rect=[-85, -45, 85, 45])
call("sketch_commit")
call("screenshot", path="/tmp/loop-0.png", view="top", fit=True)
time.sleep(1.0)
c = call("ui.inspect")["canvas"]
call("ui.click", at=[c["width"] / 2 + 17, c["height"] / 2 + 11])   # inside the region, off the origin marker
time.sleep(0.8)
call("ui.key", key="E", mods=["shift"])
time.sleep(0.8)
call("ui.card", confirm=True)
time.sleep(1.0)
s, v = size()
check(s[:2] == [170, 90], "extruded the clicked region: %s" % s)
call("chamfer", edge=3)   # a long top edge
s, v0 = size()
check(len(call("describe_scene")["features"]) == 3, "sketch + extrude + chamfer")

call("sketch_edit", sketch=0)
ents = call("sketch_describe")["entities"]
width_line = next(e["index"] for e in ents if e["type"] == "line" and abs(e["p0"][0] - e["p1"][0]) > 100)
call("sketch_select", entities=[width_line])
call("sketch_set_value", value=150)
call("sketch_commit")
time.sleep(1.0)
d = call("describe_scene")
s, v1 = size()
check(s[0] == 150 and s[1] == 90, "the solid follows the edited sketch: %s" % s)
check(not d["error"] and [f["type"] for f in d["features"]] == ["Sketch", "Extrude", "Chamfer"], "chamfer survived: %r" % d["error"])
check(v1 < v0, "volume shrank %.0f -> %.0f" % (v0, v1))
call("screenshot", path="/tmp/loop-1.png", view="iso", fit=True)

# Two shapes in one sketch: extruding the clicked one leaves the other on screen and clickable, and only it follows.
call("new_document", discard_changes=True)
call("sketch_begin", plane="XY")
call("sketch_add", rect=[-80, -30, -20, 30])
call("sketch_add", type="circle", center=[50, 0], radius=25)
call("sketch_commit")
call("screenshot", path="/tmp/loop-2.png", view="top", fit=True)
time.sleep(1.0)
c = call("ui.inspect")["canvas"]


def click_extrude(fx):
    call("ui.click", at=[c["width"] * fx, c["height"] / 2 + 11])
    time.sleep(0.8)
    call("ui.key", key="E", mods=["shift"])
    time.sleep(0.8)
    call("ui.card", confirm=True)
    time.sleep(1.0)


click_extrude(float(sys.argv[2]) if len(sys.argv) > 2 else 0.40)
d = call("describe_scene")
check(len(d["bodies"]) == 1 and size()[0][:2] == [60, 60], "first shape extruded: %s" % size()[0])
click_extrude(float(sys.argv[3]) if len(sys.argv) > 3 else 0.62)
d = call("describe_scene")
check(len(d["bodies"]) == 2, "the other shape was still clickable: %d bodies" % len(d["bodies"]))
call("sketch_edit", sketch=0)
ci = next(e["index"] for e in call("sketch_describe")["entities"] if e["type"] == "circle")
call("sketch_select", entities=[ci])
call("sketch_set_value", value=20)
call("sketch_commit")
time.sleep(1.0)
b = call("inspect_design")["bodies"]
sizes = sorted(round(x["bbox"]["max"][0] - x["bbox"]["min"][0]) for x in b)
check(sizes in ([40, 60], [20, 60]), "only the edited circle's solid changed: %s" % sizes)
call("screenshot", path="/tmp/loop-4.png", view="iso", fit=True)
print("FAILED" if fails else "ALL OK")
sys.exit(1 if fails else 0)
