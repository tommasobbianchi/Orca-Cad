"""Paste the copied extrude: a second body from the same sketch."""
VERBS = ["paste"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=10, mode="new")
    app.call("ui.tree", event="copy", row=1)


def apply(app):
    app.verb("paste")


def check(app, before, after):
    if after["features"] != before["features"] + before["features"][1:]:
        return "features %s -> %s" % (before["features"], after["features"])
    return None if len(after["bodies"]) == 2 else "%d bodies, want 2" % len(after["bodies"])
