"""Sweep a profile along a path drawn in a second sketch."""
VERBS = ["sweep"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -5, w / 2, 5]})
    app.sketch({"entities": [{"type": "line", "p0": [0, 0], "p1": [0, 40]}]}, plane="XZ")


def apply(app):
    app.view("front")
    app.verb("sweep")
    app.click_world(0, 0, 25)   # the path
    app.confirm()
