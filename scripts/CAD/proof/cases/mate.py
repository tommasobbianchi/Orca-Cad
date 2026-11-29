"""Mate, fastened: a small body is driven onto a connector on the +X face of the plate, which follows the sketch width."""
VERBS = ["mate"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("extrude")
    app.confirm()
    app.sketch({"rect": [60, -8, 76, 8]})
    app.call("extrude", sketch=2, distance=6, mode="new")
    app.call("coordsys", type="face_and_direction", body=0, face=1)   # A: +X face of the plate
    app.call("coordsys", type="face_and_direction", body=1, face=0)   # B: on the small body


def apply(app):
    app.view("iso")
    app.verb("mate")
    app.confirm(mate_a=0, mate_b=1)


def check(app, before, after):
    moved = [b for b in after["bodies"] if b not in before["bodies"]]
    if len(after["bodies"]) != 2 or len(moved) != 1:
        return "a mate must move exactly one of the two bodies, moved %d" % len(moved)
