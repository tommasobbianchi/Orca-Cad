#!/usr/bin/env python3
"""Face push/pull goes where the user sends it:  check-push-pull.py <mcp socket>

Dragging the arrow into the body cuts, so does a negative typed on the number beside it or set on the card, choosing Cut turns a positive number inwards, and a Cut
that reaches material on the outward side is left alone."""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "proof"))
import proof  # noqa: E402

JOIN, CUT = 1, 2


def volume(app):
    return sum(b["volume"] for b in app.call("inspect_design")["bodies"])


def pixel(app, x, y, z):
    o = app.call("describe_scene")["modeling_origin"]
    p = app.call("ui.worldToScreen", point=[o[0] + x, o[1] + y, o[2] + z])
    return [p["x"], p["y"]]


def box(app):
    """A 60 x 40 x 30 box with its +X side face picked and the Extrude card open."""
    app.new()
    app.sketch({"rect": [-30, -20, 30, 20]})
    app.call("extrude", sketch=0, distance=30, mode="new")
    app.view("iso")
    app.click_world(30, 0, 15)
    app.verb("extrude")


def channel(app):
    """A floor with a wall at each end; the card open on the inner face of the left wall."""
    app.new()
    for n, (rect, height) in enumerate((([-30, -20, 30, 20], 5), ([-30, -20, -20, 20], 20), ([20, -20, 30, 20], 20))):
        app.sketch({"rect": rect})
        app.call("extrude", sketch=2 * n, distance=height, boolean="union" if n else "new")
    app.view("iso")
    app.click_world(-20, 0, 17)
    app.verb("extrude")


def run(app, name, setup, act, expected, tolerance=1.0):
    setup(app)
    before = volume(app)
    act(app)
    try:
        app.confirm()
    except RuntimeError:
        pass   # an Enter meant for a value field already committed the card: the volume says what happened
    got = volume(app)
    ok = abs(got - expected(before)) < tolerance
    print("%s push/pull %s: volume %.0f -> %.0f, expected %.0f" % ("PASS" if ok else "FAIL", name, before, got, expected(before)))
    return ok


def drag_in(app):
    app.call("ui.card", set={"distance": 10})
    time.sleep(0.8)
    app.call("ui.drag", **{"from": pixel(app, 40, 0, 15), "to": pixel(app, 22, 0, 15), "steps": 8, "step_ms": 40})
    time.sleep(0.8)


def type_on_number(app):
    app.call("ui.card", set={"distance": 10})
    time.sleep(0.8)
    base, tip = pixel(app, 30, 0, 15), pixel(app, 40, 0, 15)
    length = ((tip[0] - base[0]) ** 2 + (tip[1] - base[1]) ** 2) ** 0.5
    # the number sits 21 px past the arrow tip, where the arrow itself cannot be hit
    app.call("ui.click", at=[tip[i] + (tip[i] - base[i]) / length * 21 for i in (0, 1)])
    time.sleep(0.8)
    app.call("ui.text", text="-6")
    app.call("ui.key", key="Enter")
    time.sleep(0.8)


def negative(app):
    app.call("ui.card", set={"distance": -5})


def choose_cut(app):
    app.call("ui.card", set={"distance": 5})
    app.call("ui.card", set={"extrude_mode": CUT})


def cut_across(app):
    app.call("ui.card", set={"distance": 45})
    app.call("ui.card", set={"extrude_mode": CUT})


def main():
    app = proof.App(sys.argv[1])
    slab = 40 * 30   # area of the picked face
    results = [
        # the drag ends 8 mm inside the face
        run(app, "arrow dragged inwards", box, drag_in, lambda v: v - 8 * slab, 0.5 * slab),   # a mouse drag: +/- 0.5 mm
        run(app, "negative typed on the number by the arrow", box, type_on_number, lambda v: v - 6 * slab),
        run(app, "negative distance", box, negative, lambda v: v - 5 * slab),
        run(app, "Cut chosen on a positive distance", box, choose_cut, lambda v: v - 5 * slab),
        run(app, "outward Cut that reaches material", channel, cut_across, lambda v: v - 5 * 40 * 15),
    ]
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
