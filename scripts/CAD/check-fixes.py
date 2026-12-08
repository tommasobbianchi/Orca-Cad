#!/usr/bin/env python3
"""Fixed bugs that need the running app:  check-fixes.py <mcp socket>

Each check failed before its fix."""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "proof"))
import proof  # noqa: E402

FAILED = []


def check(ok, what, got=""):
    print("%s %s %s" % ("PASS" if ok else "FAIL", what, "" if ok else got))
    if not ok:
        FAILED.append(what)


def attempt(app, method, **params):
    try:
        return app.call(method, **params)
    except RuntimeError as e:
        return {"ok": False, "error": str(e)}


def bodies(app):
    return [(round(b["volume"], 1), b["faces"]) for b in app.call("inspect_design")["bodies"]]


def reserved_variable_names(app):
    app.new()
    for kw in (dict(name="floor", expr="1.5"), dict(name="2x", expr="3"), dict(variables={"in": "3", "ok_name": "1"})):
        r = attempt(app, "set_variable", **kw)
        check(r.get("ok") is False, "variables: %s is refused" % (kw.get("name") or "in"), r)
    r = attempt(app, "set_variable", name="wall", expr="floor*2")
    check(r.get("ok") is False, "variables: an expression cannot read the refused name", r)
    check(attempt(app, "set_variable", name="floor_h", expr="1.5").get("ok") is True, "variables: a good name is taken")


def slit_through_a_bore_skin(app):
    """A slit sketched ON the top face, cut down through the skin over a chamfered bore, leaves one body."""
    app.new()
    corners = [(0, 60), (18, 68), (18, 77), (0, 85)]
    app.sketch({"entities": [{"type": "line", "p0": corners[i], "p1": corners[(i + 1) % 4]} for i in range(4)]})
    app.call("extrude", sketch=0, distance=7, boolean="new")
    app.call("plane", offset=18, base=2)
    bore = app.sketch({"type": "circle", "center": [72.5, 3.5], "radius": 2.9}, plane="datum:0")
    app.call("extrude", sketch=bore, distance=12, boolean="subtract", flip=True)
    mouth = max((e for e in app.call("query_topology", body=0)["edges"] if e.get("kind") == "circle"), key=lambda e: e["center"][0])
    app.call("chamfer", body=0, edge=mouth["id"], distance=0.6)
    before = bodies(app)
    app.call("plane", offset=7, base=0)
    slit = app.sketch({"rect": [6, 72, 18, 73]}, plane="datum:1")
    app.call("extrude", sketch=slit, distance=3.5, boolean="subtract", flip=True)
    after = bodies(app)
    check(len(after) == 1 and after[0][0] < before[0][0] - 7, "slit: one body, the strip is gone", "%s -> %s" % (before, after))


def sealed_cavity_corners(app):
    """The cavity of a tie rod adds no corner note: the part prints the same corners as before it."""
    app.new()
    app.sketch({"rect": [-60, -15, 60, 15]})
    app.call("extrude", sketch=0, distance=20, boolean="new")

    def corners():
        notes = app.call("analyze_printability", body=0)["notes"]
        kinds = ("vertical_edge", "inside_vertical_edge", "base_corner")
        return sorted((n["kind"], len(n.get("tris", []))) for n in notes if n["kind"] in kinds)

    before = corners()
    end = next(f for f in app.call("query_topology", body=0)["faces"] if abs(f.get("normal", [0])[0]) > 0.99)
    app.call("tie_rod", body=0, face=end["id"])
    after = corners()
    check(before == [("vertical_edge", 8)] and after == before, "print check: a sealed cavity adds no corner note", "%s -> %s" % (before, after))


def pixel(app, x, y, z):
    o = app.call("describe_scene")["modeling_origin"]
    p = app.call("ui.worldToScreen", point=[o[0] + x, o[1] + y, o[2] + z])
    return p["x"], p["y"]


def plate(app, half_x, half_y, view):
    app.new()
    app.sketch({"rect": [-half_x, -half_y, half_x, half_y]})
    app.call("extrude", sketch=0, distance=5, boolean="new")
    app.view(view)


def fitted(app, what, ends):
    """After a fit, no part of a wide model lies under the left panel or the Select box, and it fills what is left."""
    canvas = app.call("ui.inspect")["canvas"]
    left, right = canvas.get("covered_left", 440), canvas.get("covered_right", 0)   # 440: the panel's default width
    free = canvas["width"] - left - right
    lo, hi = sorted(pixel(app, *p)[0] for p in ends)
    check(lo >= left and hi <= canvas["width"] - right and hi - lo >= 0.6 * free, "fit view: %s" % what,
          "covered %s left %s right of %s, model from x=%.0f to %.0f" % (left, right, canvas["width"], lo, hi))
    return left


def fit_view_clears_the_panels(app):
    plate(app, 300, 10, "top")
    check(fitted(app, "top view, the model is clear of the panels", [(-300, 0, 5), (300, 0, 5)]) > 0, "fit view: the sidebar is open")
    # the magnifier in the canvas corner ("Fit camera to scene or selected object") is its own code path
    app.call("ui.click", at=[app.call("ui.inspect")["canvas"]["width"] - 150, 203], hold_ms=300)
    time.sleep(1.0)
    fitted(app, "the fit button, the model is clear of the panels", [(-300, 0, 5), (300, 0, 5)])
    plate(app, 10, 300, "left")
    fitted(app, "left view, the model is clear of the panels", [(-10, -300, 5), (-10, 300, 5)])
    app.key("Tab", "shift")
    try:
        plate(app, 300, 10, "top")
        check(fitted(app, "sidebar collapsed, the model uses the width", [(-300, 0, 5), (300, 0, 5)]) == 0, "fit view: the sidebar collapsed")
    finally:
        app.key("Tab", "shift")
    plate(app, 20, 20, "top")
    width = app.call("ui.inspect")["canvas"]["width"]
    x = pixel(app, 0, 0, 5)[0]
    check(abs(x - width / 2) < 2, "fit view: a model that is under no panel stays centred", "centre at x=%.0f of %s" % (x, width))


def silhouette_edge_from_both_sides(app):
    """The outline of a body is picked from just outside it as from just inside, and nothing further out."""
    plate(app, 30, 20, "top")
    x, y = pixel(app, 0, 20, 5)

    def at(dy):   # + is into the body
        c = app.call("ui.candidates", at=[round(x), round(y) + dy])["candidates"]
        return c[0]["kind"] if c else None
    got = {dy: at(dy) for dy in (-20, -4, -1, 4, 30)}
    check(got == {-20: None, -4: "edge", -1: "edge", 4: "edge", 30: "face"}, "picking: a silhouette edge from both sides", got)
    x, y = pixel(app, 0, 0, 5)
    app.call("ui.drag", **{"from": [x + 25, y + 25], "to": [x - 25, y - 25], "mods": ["shift"]})   # right to left: crossing
    time.sleep(0.5)
    kind = app.call("ui.inspect")["solid_selection"]["kind"]
    check(kind == 1, "picking: a crossing band inside one face takes the body", "selection kind %s" % kind)


def main(argv):
    app = proof.App(argv[1])
    for case in (reserved_variable_names, slit_through_a_bore_skin, sealed_cavity_corners, fit_view_clears_the_panels,
                 silhouette_edge_from_both_sides):
        try:
            case(app)
        except Exception as e:  # a broken case must not hide the others
            check(False, case.__name__, repr(e))
    return 1 if FAILED else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
