"""A rib from an open line, onto the body under it."""
VERBS = ["rib"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=5)
    app.sketch({"entities": [{"type": "line", "p0": [-20, 0], "p1": [20, 0]}]}, plane="XZ")


def apply(app):
    app.view("iso")
    app.verb("rib")
    app.confirm()
