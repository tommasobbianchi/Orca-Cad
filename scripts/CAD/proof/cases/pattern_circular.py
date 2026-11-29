"""Circular pattern of a body that stands off the axis."""
VERBS = ["pattern_circular"]


def fixture(app, w):
    app.sketch({"rect": [100 - w / 2, -5, 100 + w / 2, 5]})
    app.call("extrude", sketch=0, distance=10)


def apply(app):
    app.view("iso")
    app.verb("pattern_circular")
    app.confirm()
