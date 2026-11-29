"""Revolve the sketch into a surface."""
VERBS = ['surf_revolve']


def fixture(app, w):
    app.sketch({"rect": [60 - w / 2, 5, 60 + w / 2, 25]},
               {"entities": [{"type": "line", "p0": [0, 0], "p1": [0, 40]}]}, plane="XZ")   # the second line is the axis


def apply(app):
    app.view("front")
    app.verb("surf_revolve")
    app.click_world(0, 0, 33)   # the axis line
    app.confirm()
