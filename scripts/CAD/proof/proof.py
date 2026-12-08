#!/usr/bin/env python3
"""Proof harness: one case file per Design tool, run through the GUI path, checked against invariants every tool must keep.

    proof.py --coverage                  # no app needed: every tool of DesignOffer.hpp has a case or is in backlog.txt
    proof.py [socket] [--only NAME ...]  # run the cases against a running app (ORCA_CAD_MCP_UI=1)

A case (cases/<name>.py) only says HOW to use the tool:
    VERBS = ["fillet"]            # DesignOffer ids this case proves
    def fixture(app, w): ...      # the model the tool starts from; `w` is the sketch width the user later changes
    def apply(app): ...           # use the tool the way the GUI does
    EDIT = True                   # False: the tool reads nothing from the sketch
    SUPPRESS_LAST = False         # True: what shows the tool's effect is a feature made after it
Optional: def check(app, before, after) -> str | None   # tool-specific outcome, returns what is wrong
          def observe(app) -> list of number lists         # what the tool makes that is no solid (compared like bodies)

A tool used inside a sketch sets SKETCH = True: see prove_sketch for its contract and invariants.
A tool that only changes what is displayed (visibility, camera) sets VIEW = True: see prove_view.

The invariants (no expected numbers needed):
    builds     the tool adds a feature, no document error, and changes the model
    follows    editing the sketch afterwards == building from scratch with the new value
    undo       undo/redo restore exactly
    reload     save + reopen is identical AND still follows a sketch edit
    suppress   suppressing the tool's feature gives back the model before it
"""
import glob
import importlib.util
import json
import os
import re
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OFFER = os.path.join(HERE, "..", "..", "..", "src", "slic3r", "GUI", "CAD", "DesignOffer.hpp")

BACKLOG_MAX = 22   # tools without a case when this was last lowered: lower it with every case written, never raise it


class App:
    def __init__(self, sock):
        self.sock = sock
        self.observe = None   # set from the case being proved

    def call(self, method, **params):
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(90)
        s.connect(self.sock)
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
            raise RuntimeError("%s: %s" % (method, r["error"].get("message", r["error"])))
        return r["result"]

    # ---- building blocks for fixtures and cases ----------------------------------------------------------------
    def new(self):
        self.call("screenshot", path="/tmp/proof-view.png")   # opening a project leaves the Prepare tab in front: back to Design
        for attempt in range(7):   # close whatever card or sketch a previous step left open
            try:
                self.call("sketch_cancel")
            except RuntimeError:
                pass
            try:
                self.call("new_document", discard_changes=True)
                return
            except RuntimeError:
                if attempt == 6:
                    raise
                self.call("ui.key", key="Escape")
                time.sleep(0.6)

    def sketch(self, *shapes, plane="XY"):
        self.call("sketch_begin", plane=plane)
        for sh in shapes:
            self.call("sketch_add", **sh)
        return self.call("sketch_commit")["sketch_index"]

    def view(self, view="top"):
        self.call("screenshot", path="/tmp/proof-view.png", view=view, fit=True)
        time.sleep(0.8)

    def click(self, fx=0.5, fy=0.5, dx=17, dy=11):
        c = self.call("ui.inspect")["canvas"]
        self.call("ui.click", at=[c["width"] * fx + dx, c["height"] * fy + dy])
        time.sleep(0.6)

    def click_world(self, x, y, z):
        """Click the point given in sketch/model millimetres (relative to the modeling origin)."""
        o = self.call("describe_scene")["modeling_origin"]
        p = self.call("ui.worldToScreen", point=[o[0] + x, o[1] + y, o[2] + z])
        self.call("ui.click", at=[p["x"], p["y"]])
        time.sleep(0.6)

    def key(self, key, *mods):
        self.call("ui.key", key=key, mods=list(mods))
        time.sleep(0.8)

    def verb(self, verb):
        self.call("run_verb", verb=verb)
        time.sleep(0.8)

    def confirm(self, **fields):
        if fields:
            self.call("ui.card", set=fields)
        r = self.call("ui.card", confirm=True)
        time.sleep(0.8)
        if not r.get("ok"):
            raise RuntimeError("the card's Confirm was refused: %s" % r.get("card"))

    def set_width(self, w, sketch=0):
        """The user's edit: reopen the sketch, retype the length of its horizontal line (or the circle), confirm."""
        self.call("sketch_edit", sketch=sketch)
        ents = self.call("sketch_describe")["entities"]
        lines = [e for e in ents if e["type"] == "line" and abs(e["p0"][1] - e["p1"][1]) < 1e-6 and not e.get("construction")]
        target = lines[0] if lines else next(e for e in ents if e["type"] == "circle")
        self.call("sketch_select", entities=[target["index"]])
        self.call("sketch_set_value", value=w)
        self.call("sketch_commit")
        time.sleep(0.8)

    # ---- observation -------------------------------------------------------------------------------------------
    def measure(self):
        d = self.call("inspect_design")
        bodies = sorted(
            [round(b.get("volume", 0.0), 1), round(b.get("surface_area", 0.0), 1), b.get("faces", 0)]
            + [round(x, 2) for x in b.get("bbox", {}).get("min", [])] + [round(x, 2) for x in b.get("bbox", {}).get("max", [])]
            for b in d["bodies"])
        features = [f["type"] for f in d["features"]]
        if self.observe:
            bodies += self.observe(self)
        return {"error": d.get("error", ""), "features": features, "bodies": bodies}


def same(a, b):
    if len(a["bodies"]) != len(b["bodies"]):
        return False
    return all(len(x) == len(y) and all(abs(p - q) <= 0.2 + 1e-4 * abs(p) for p, q in zip(x, y))
               for x, y in zip(a["bodies"], b["bodies"]))


def short(m):
    return "bodies=%s%s" % ([[b[0], b[2]] for b in m["bodies"]], " error=%r" % m["error"] if m["error"] else "")


class Failed(Exception):
    pass


def need(cond, what):
    if not cond:
        raise Failed(what)


def sketch_state(app):
    """What the open sketch holds, rounded so a save/reload compares equal."""
    d = app.call("sketch_describe")

    def num(v):
        return [num(x) for x in v] if isinstance(v, list) else round(v, 3) if isinstance(v, float) else v
    return {"entities": [{k: num(v) for k, v in e.items()} for e in d["entities"]], "constraints": d.get("constraint_list", [])}


def committed_state(app, sketch=0):
    app.call("sketch_edit", sketch=sketch)
    s = sketch_state(app)
    app.call("sketch_cancel")
    return s


def prove_sketch(app, case):
    """A tool used inside a sketch.  SKETCH = True; SHAPES = [sketch_add arguments]; apply(app); check(before, after).
        acts     the tool changes the sketch the way check() says
        commits  leaving the sketch keeps exactly that
        undo     undo removes the sketch, redo brings it back as it was
        reload   save + reopen holds exactly that"""
    done = []
    app.new()
    app.call("sketch_begin", plane="XY")
    for sh in getattr(case, "SHAPES", []):
        app.call("sketch_add", **sh)
    app.view("top")
    before = sketch_state(app)
    case.apply(app)
    after = sketch_state(app)
    need(after != before, "acts: the sketch did not change")
    why = case.check(before, after)
    need(not why, "acts: %s (%s)" % (why, [e["type"] for e in after["entities"]]))
    done.append("acts")

    app.call("sketch_commit")
    time.sleep(0.8)
    need(app.measure()["features"] == ["Sketch"], "commits: features %s" % app.measure()["features"])
    kept = committed_state(app)
    why = case.check(before, kept)
    need(not why, "commits: after leaving the sketch, %s" % why)
    done.append("commits")

    app.call("undo")
    need(not app.measure()["features"], "undo: the sketch is still there (%s)" % app.measure()["features"])
    app.call("redo")
    need(committed_state(app) == kept, "undo: redo does not give the sketch back")
    done.append("undo")

    path = "/tmp/proof-%d.3mf" % os.getpid()
    app.call("save", path=path)
    app.new()
    app.call("open", path=path, discard=True)
    for _ in range(40):
        time.sleep(0.5)
        if app.measure()["features"]:
            break
    need(committed_state(app) == kept, "reload: the reopened sketch differs")
    done.append("reload")
    return done


def prove_view(app, case):
    """A display-only tool.  VIEW = True; fixture(app); apply(app); shows(app) -> what is on screen; check(before, after).
        acts       what is on screen changes the way check() says
        untouched  features, bodies, document error and the undo history are exactly as before
        again      the same use from the same start gives the same screen"""
    def run():
        app.new()
        case.fixture(app)
        seen = case.shows(app)
        doc, depth = app.measure(), app.call("inspect_design")["undo_depth"]
        case.apply(app)
        after = case.shows(app)
        now = app.measure()
        need(now == doc, "untouched: the document changed, %s -> %s" % (short(doc), short(now)))
        need(app.call("inspect_design")["undo_depth"] == depth, "untouched: the tool left an undo step")
        return seen, after

    before, after = run()
    need(before != after, "acts: nothing on screen changed (%s)" % (after,))
    why = case.check(before, after)
    need(not why, "acts: %s" % why)
    need(run()[1] == after, "again: a second run shows something else")
    return ["acts", "untouched", "again"]


def prove(app, case, w1=60, w2=90):
    if getattr(case, "VIEW", False):
        app.observe = None
        return prove_view(app, case)
    if getattr(case, "SKETCH", False):
        app.observe = None
        return prove_sketch(app, case)
    done = []
    edit = getattr(case, "EDIT", True)
    app.observe = getattr(case, "observe", None)

    def build(w):
        app.new()
        case.fixture(app, w)
        before = app.measure()
        case.apply(app)
        return before, app.measure()

    before, m1 = build(w1)
    need(len(m1["features"]) > len(before["features"]), "builds: the tool added no feature (%s)" % m1["features"])
    need(not m1["error"], "builds: %s" % m1["error"])
    need(not same(before, m1) or getattr(case, "SAME_SHAPE_OK", False), "builds: the model did not change (%s)" % short(m1))
    if hasattr(case, "check"):
        why = case.check(app, before, m1)
        need(not why, "outcome: %s" % why)
    done.append("builds")
    own = len(before["features"])
    if getattr(case, "SUPPRESS_LAST", False):
        own = len(m1["features"]) - 1   # the tool's own feature draws nothing by itself

    if edit:
        app.set_width(w2)
        edited = app.measure()
        need(not edited["error"], "follows: after the sketch edit: %s" % edited["error"])
        _, fresh = build(w2)
        need(not same(m1, fresh), "follows: the case is blind, width %s and %s give the same model" % (w1, w2))
        need(same(edited, fresh), "follows: edited %s, built from scratch %s" % (short(edited), short(fresh)))
        done.append("follows")
        build(w1)
        app.set_width(w2)
    top = app.measure()

    app.call("undo")
    undone = app.measure()
    app.call("redo")
    need(same(app.measure(), top), "undo: redo does not give the model back")
    need(same(undone, m1 if edit else before), "undo: got %s" % short(undone))
    done.append("undo")

    path = "/tmp/proof-%d.3mf" % os.getpid()
    app.call("save", path=path)
    app.new()
    app.call("open", path=path, discard=True)
    for _ in range(40):
        time.sleep(0.5)
        if len(app.measure()["features"]) >= len(top["features"]):
            break
    again = app.measure()
    need(same(again, top) and not again["error"], "reload: %s, was %s" % (short(again), short(top)))
    if edit:
        app.set_width(w1)
        need(same(app.measure(), m1), "reload: after reopening, the sketch edit no longer drives the model: %s" % short(app.measure()))
    done.append("reload")

    now = app.measure()
    app.call("suppress", feature=own, suppressed=True)
    off = app.measure()
    app.call("suppress", feature=own, suppressed=False)
    need(same(app.measure(), now), "suppress: restoring does not give the model back")
    need(not same(off, now) or getattr(case, "SAME_SHAPE_OK", False), "suppress: nothing changed")
    done.append("suppress")
    return done


def load_cases():
    out = {}
    for path in sorted(glob.glob(os.path.join(HERE, "cases", "*.py"))):
        name = os.path.basename(path)[:-3]
        if name.startswith("_"):
            continue
        spec = importlib.util.spec_from_file_location("case_" + name, path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        out[name] = mod
    return out


def gui_verbs():
    with open(OFFER, encoding="utf-8") as f:
        return re.findall(r'^\s*\{"([a-z0-9_]+)",\s*L_CONTEXT', f.read(), re.M)


def coverage(verbose=True):
    verbs = gui_verbs()
    covered = {v for c in load_cases().values() for v in c.VERBS}
    with open(os.path.join(HERE, "backlog.txt")) as f:
        backlog = {line.strip() for line in f if line.strip() and not line.startswith("#")}
    new = [v for v in verbs if v not in covered and v not in backlog]
    stale = sorted(backlog & covered | backlog - set(verbs))
    if verbose:
        print("tools %d, proved by a case %d, backlog %d" % (len(verbs), len(covered & set(verbs)), len(backlog)))
        for v in new:
            print("FAIL no case for the new tool '%s' (run: gen.py %s)" % (v, v))
        for v in stale:
            print("FAIL '%s' is covered or gone: remove it from backlog.txt" % v)
        if len(backlog) > BACKLOG_MAX:
            print("FAIL backlog.txt grew to %d (at most %d): write the case instead" % (len(backlog), BACKLOG_MAX))
    return new, stale


def main(argv):
    if "--coverage" in argv:
        new, stale = coverage()
        with open(os.path.join(HERE, "backlog.txt")) as f:
            grown = sum(1 for line in f if line.strip() and not line.startswith("#")) > BACKLOG_MAX
        return 1 if new or stale or grown else 0
    only = argv[argv.index("--only") + 1:] if "--only" in argv else []
    args = argv[:argv.index("--only")] if "--only" in argv else argv
    app = App(args[0] if args else os.environ.get("ORCA_CAD_MCP", "/tmp/orca-cad-mcp.sock"))
    fails = 0
    for name, case in load_cases().items():
        if only and name not in only:
            continue
        try:
            print("PASS %-18s %s" % (name, " ".join(prove(app, case))), flush=True)
        except Exception as e:   # a case that cannot run is a failure of the build, not of the run
            fails += 1
            print("FAIL %-18s %s" % (name, str(e)[:300]), flush=True)
    print("%d failed" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
