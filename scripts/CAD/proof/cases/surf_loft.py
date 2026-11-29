"""Loft between two profiles on two planes, picked in the list."""
VERBS = ["surf_loft"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("plane")
    app.confirm(plane_offset=40)
    app.call("sketch_begin", plane="datum:0")
    app.call("sketch_add", rect=[-10, -10, 10, 10])
    app.call("sketch_commit")


def apply(app):
    app.verb("surf_loft")
    app.call("ui.card", check=[0, 2])
    app.confirm()
